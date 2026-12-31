"""Rectangular chassis planning in SE(2); missing LiDAR sectors remain unknown."""
import heapq
import math
import time
import cv2
import numpy as np
from navigation import Grid, ray_cells, wrap


class FootprintGrid(Grid):
    def __init__(self, cfg):
        super().__init__(cfg)
        self.pose = (0., 0., 0.)
        self.masks = {}
        self.clear_observations=np.zeros_like(self.free,dtype=np.uint8)
        # World-coordinate bounds of measured hits inside each occupied cell.
        # Cells created without hit geometry retain the conservative cell test.
        self.hit_bounds=np.full((*self.free.shape,4),np.nan)

    def offsets(self, angles):
        # A half-cell diagonal covers occupancy quantization at all headings.
        q = self.res/math.sqrt(2)
        half_l, half_w = self.cfg['body_length_m']/2, self.cfg['body_width_m']/2
        margin = self.cfg['margin_m']
        size = math.ceil((math.hypot(half_l, half_w)+margin+q)/self.res)
        yy, xx = np.mgrid[-size:size+1, -size:size+1]
        inner = np.zeros(xx.shape, bool)
        outer = np.zeros(xx.shape, bool)
        for angle in angles:
            co, si = math.cos(angle), math.sin(angle)
            x, y = (xx*co+yy*si)*self.res, (-xx*si+yy*co)*self.res
            inner |= (abs(x) <= half_l+q) & (abs(y) <= half_w+q)
            outer |= (abs(x) <= half_l+margin+q) & (abs(y) <= half_w+margin+q)
        return (xx[inner], yy[inner]), (xx[outer], yy[outer])

    def state_masks(self, heading, turn=0):
        key = heading, turn
        if key not in self.masks:
            angles = [heading*math.pi/4 + turn*math.pi/4*t/9 for t in range(10)] if turn else [heading*math.pi/4]
            self.masks[key] = self.offsets(angles)
        return self.masks[key]

    def masks_clear(self, cell, masks):
        inner, outer = masks
        ix, iy = inner[0]+cell[0], inner[1]+cell[1]
        ox, oy = outer[0]+cell[0], outer[1]+cell[1]
        if (ix.min() < 0 or iy.min() < 0 or ix.max() >= self.n or iy.max() >= self.n
                or ox.min() < 0 or oy.min() < 0 or ox.max() >= self.n or oy.max() >= self.n):
            return False
        # Unknown space under the actual chassis is blocked. The extra clearance
        # margin checks observed obstacles, rather than inventing a blind-sector wall.
        return bool(self.free[iy, ix].all() and not self.occupied[oy, ox].any())

    def pose_clear(self, pose):
        x, y, yaw = pose
        q = self.res/math.sqrt(2)
        hl, hw = self.cfg['body_length_m']/2, self.cfg['body_width_m']/2
        margin = self.cfg['margin_m']
        radius = math.hypot(hl+margin, hw+margin)+q
        lo = self.cell(x-radius, y-radius)
        hi = self.cell(x+radius, y+radius)
        # Only inspect actual footprint cells; bounding-circle corners may leave the map.
        xs = np.arange(lo[0], hi[0]+1)
        ys = np.arange(lo[1], hi[1]+1)
        xx, yy = np.meshgrid(xs, ys)
        wx = self.origin+(xx+.5)*self.res-x
        wy = self.origin+(yy+.5)*self.res-y
        co, si = math.cos(yaw), math.sin(yaw)
        bx, by = co*wx+si*wy, -si*wx+co*wy
        inner = (abs(bx) <= hl+q) & (abs(by) <= hw+q)
        outer = (abs(bx) <= hl+margin+q) & (abs(by) <= hw+margin+q)
        inside = (xx >= 0) & (yy >= 0) & (xx < self.n) & (yy < self.n)
        if (outer & ~inside).any():
            return False
        if not self.free[yy[inner], xx[inner]].all():return False
        ox,oy=xx[outer],yy[outer]
        occupied=self.occupied[oy,ox]
        if not occupied.any():return True
        bounds=self.hit_bounds[oy[occupied],ox[occupied]]
        if not np.isfinite(bounds).all():return False
        cx=(bounds[:,0]+bounds[:,2])/2-x
        cy=(bounds[:,1]+bounds[:,3])/2-y
        hx=(bounds[:,2]-bounds[:,0])/2
        hy=(bounds[:,3]-bounds[:,1])/2
        # A rotated bounding box encloses every actual return in the cell.
        # Margin remains in force; quantization padding is unnecessary here.
        bx=co*cx+si*cy;by=-si*cx+co*cy
        ex=abs(co)*hx+abs(si)*hy;ey=abs(si)*hx+abs(co)*hy
        return not bool(((abs(bx)<=hl+margin+ex)&(abs(by)<=hw+margin+ey)).any())

    def poses_clear(self, poses, extra_m=0.):
        """`pose_clear` for every row of (x, y, yaw), computed together."""
        poses = np.asarray(poses, float).reshape(-1, 3)
        q = self.res/math.sqrt(2)
        hl, hw = self.cfg['body_length_m']/2, self.cfg['body_width_m']/2
        margin = self.cfg['margin_m']+extra_m
        radius = math.hypot(hl+margin, hw+margin)+q
        x, y, co, si = poses[:, 0], poses[:, 1], np.cos(poses[:, 2]), np.sin(poses[:, 2])
        lo = self.cell(x.min()-radius, y.min()-radius)
        hi = self.cell(x.max()+radius, y.max()+radius)
        xx, yy = np.meshgrid(np.arange(lo[0], hi[0]+1), np.arange(lo[1], hi[1]+1))
        inside = (xx >= 0) & (yy >= 0) & (xx < self.n) & (yy < self.n)
        cx, cy = xx.clip(0, self.n-1), yy.clip(0, self.n-1)
        # Only cells that could block matter; usually there are none.
        matter = ~inside | ~self.free[cy, cx] | self.occupied[cy, cx]
        result = np.ones(len(poses), bool)
        if not matter.any():
            return result
        xx, yy, cx, cy, inside = (a[matter] for a in (xx, yy, cx, cy, inside))
        wx = self.origin+(xx+.5)*self.res-x[:, None]
        wy = self.origin+(yy+.5)*self.res-y[:, None]
        co, si = co[:, None], si[:, None]
        bx, by = abs(co*wx+si*wy), abs(-si*wx+co*wy)
        inner = (bx <= hl+q) & (by <= hw+q)
        outer = (bx <= hl+margin+q) & (by <= hw+margin+q)
        occupied = self.occupied[cy, cx] & inside
        bounds = self.hit_bounds[cy, cx]
        known = np.isfinite(bounds).all(axis=1)
        blocked = outer & (~inside | occupied & ~known) | inner & inside & ~self.free[cy, cx]
        b = np.where(known[:, None], bounds, 0.)
        cx, cy = (b[:, 0]+b[:, 2])/2-x[:, None], (b[:, 1]+b[:, 3])/2-y[:, None]
        hx, hy = (b[:, 2]-b[:, 0])/2, (b[:, 3]-b[:, 1])/2
        near = ((abs(co*cx+si*cy) <= hl+margin+abs(co)*hx+abs(si)*hy)
                & (abs(-si*cx+co*cy) <= hw+margin+abs(si)*hx+abs(co)*hy))
        blocked |= outer & occupied & known & near
        return ~blocked.any(axis=1)

    def update(self, pose, scan):
        self.pose = pose
        x, y, yaw = pose
        co, si = math.cos(yaw), math.sin(yaw)
        lx, ly = self.cfg['lidar_x_m'], self.cfg['lidar_y_m']
        start = self.cell(x+co*lx-si*ly, y+si*lx+co*ly)
        if min(x, y) < -2. or max(x, y) > self.origin + self.n * self.res + 2.:
            raise RuntimeError('Rover outside configured map')
        # Shoved or slid a little over the edge: rays from out there still show the course,
        # and without the map it could never drive back in.
        seen_free=np.zeros_like(self.free)
        hits=np.zeros_like(self.free)
        scan_bounds={}
        for px, py in scan.points:
            wx,wy=x+co*px-si*py,y+si*px+co*py
            end = self.cell(wx,wy)
            if self.inside(end):
                b=scan_bounds.get(end)
                scan_bounds[end]=(wx,wy,wx,wy) if b is None else (min(b[0],wx),min(b[1],wy),max(b[2],wx),max(b[3],wy))
            for cell in ray_cells(start, end):
                if self.inside(cell):
                    if cell == end:
                        hits[cell[1], cell[0]] = True
                    else:
                        seen_free[cell[1], cell[0]] = True
        # Refresh measured geometry per revolution; unioning all past hit bounds
        # makes noise permanently thicken walls in narrow passages. Unobserved
        # occupied cells still retain their last measured bounds.
        for (cx,cy),bounds in scan_bounds.items():self.hit_bounds[cy,cx]=bounds
        # A hit wins over crossing rays within the same revolution. Clear an old
        # hit only after three consecutive revolutions explicitly see through it;
        # unseen/blind cells never age into free space. Count scans, not rays.
        clear=seen_free & ~hits
        self.clear_observations[~clear]=0
        self.clear_observations[clear]=np.minimum(self.clear_observations[clear]+1,3)
        cleared=self.clear_observations>=3
        self.occupied[cleared]=False
        self.hit_bounds[cleared]=np.nan
        self.occupied[hits]=True
        self.free[clear]=True
        # The chassis itself certifies only its present rectangular footprint.
        radius = math.hypot(self.cfg['body_length_m'], self.cfg['body_width_m'])/2+self.res
        lo, hi = self.cell(x-radius, y-radius), self.cell(x+radius, y+radius)
        for cy in range(max(0, lo[1]), min(self.n, hi[1]+1)):
            for cx in range(max(0, lo[0]), min(self.n, hi[0]+1)):
                wx, wy = self.world((cx, cy))
                bx, by = co*(wx-x)+si*(wy-y), -si*(wx-x)+co*(wy-y)
                if (abs(bx) <= self.cfg['body_length_m']/2+self.res/math.sqrt(2)
                        and abs(by) <= self.cfg['body_width_m']/2+self.res/math.sqrt(2)):
                    self.free[cy, cx] = True
        self.inflate()

    def allowed_for_masks(self, masks, bounds=None):
        x0,y0,x1,y1 = bounds or (0,0,self.n,self.n)
        blocked = np.zeros((y1-y0,x1-x0), dtype=bool)
        for source, (dx, dy) in ((~self.free,masks[0]),(self.occupied,masks[1])):
            size = int(max(abs(dx).max(),abs(dy).max()))
            kernel = np.zeros((2*size+1,2*size+1),np.uint8)
            kernel[size+dy,size+dx] = 1
            padded = np.pad(source,size,constant_values=True).astype(np.uint8)
            spread = cv2.dilate(padded,kernel)[size:-size,size:-size]
            blocked |= spread[y0:y1,x0:x1].astype(bool)
        return ~blocked

    def distance_field(self, passable, goal):
        """Cells of travel from everywhere to `goal`, going around what is not passable."""
        w = passable.shape[1]+2
        free = np.pad(passable,1,constant_values=False).ravel().tolist()
        dist = [math.inf]*len(free)
        start = (goal[1]+1)*w+goal[0]+1
        dist[start] = 0.
        queue = [(0.,start)]
        pop, push, diagonal = heapq.heappop, heapq.heappush, math.sqrt(2)
        while queue:
            d,c = pop(queue)
            if d > dist[c]:
                continue
            d1,d2 = d+1.,d+diagonal
            for side in (1,-1,w,-w):
                m = c+side
                if free[m] and d1 < dist[m]:
                    dist[m] = d1
                    push(queue,(d1,m))
            for a,b in ((1,w),(-1,w),(1,-w),(-1,-w)):
                m = c+a+b
                if free[m] and free[c+a] and free[c+b] and d2 < dist[m]:
                    dist[m] = d2
                    push(queue,(d2,m))
        return np.array(dist).reshape(-1,w)[1:-1,1:-1]

    def inflate(self):
        self.allowed = self.allowed_for_masks(self.offsets([self.pose[2]]))

    ROOMY_M = .08

    def plan_roomy(self, pose, goal, budget_s=.09):
        """Complete route with extra clearance, or [] when there is none.

        A route at the exact minimum clearance makes the live collision check
        flip between clear and blocked, so the rover crawls past the obstacle."""
        cfg, masks = self.cfg, self.masks
        self.cfg = dict(cfg, margin_m=cfg['margin_m'] + self.ROOMY_M)
        self.masks = self.__dict__.setdefault('roomy_masks', {})
        try:
            path = self.plan(pose, goal, budget_s)
        finally:
            self.cfg, self.masks = cfg, masks
        return path if getattr(self, 'plan_reason', '') in ('DIRECT_ROUTE', 'ROUTE_READY') else []

    def plan(self, pose, goal, budget_s=.12):
        self.plan_reason='SEARCHING'
        start,finish = self.cell(*pose[:2]),self.cell(*goal)
        if not self.inside(finish):
            self.plan_reason='GOAL_OUTSIDE_MAP'
            raise ValueError('Goal outside map bounds')
        if not self.pose_clear(pose):
            self.plan_reason='CURRENT_FOOTPRINT_NOT_CLEAR'
            return []
        def straight_prefix(reason):
            # Move out of a tight turning position without cutting a corner.
            # Only accept forward observed travel that makes goal progress.
            endpoint=None
            for d in np.arange(self.res/2,.5+self.res/4,self.res/2):
                p=(pose[0]+d*math.cos(pose[2]),pose[1]+d*math.sin(pose[2]),pose[2])
                if not self.pose_clear(p):break
                if math.dist(p[:2],goal)<math.dist(pose[:2],goal)-.10:endpoint=p[:2]
            if endpoint:
                self.plan_reason='STRAIGHT_CLEARANCE_PREFIX'
                return [tuple(pose[:2]),tuple(endpoint)]
            if (self.cfg.get('navigation_allow_reverse',False)
                    and abs(wrap(math.atan2(goal[1]-pose[1],goal[0]-pose[0])-pose[2]))>math.radians(40)):
                # A tight pickup station may permit retreat but no in-place
                # sweep. Back out only through observed space, to a position
                # where the full turn toward the destination can fit.
                for d in np.arange(self.res/2,.5+self.res/4,self.res/2):
                    p=(pose[0]-d*math.cos(pose[2]),pose[1]-d*math.sin(pose[2]),pose[2])
                    if not self.pose_clear(p):break
                    if d<.15:continue
                    bearing=math.atan2(goal[1]-p[1],goal[0]-p[0])
                    delta=wrap(bearing-p[2])
                    if abs(delta)>math.pi/2:delta=wrap(delta+math.pi)
                    steps=max(1,math.ceil(abs(delta)/math.radians(5)))
                    if all(self.pose_clear((p[0],p[1],p[2]+delta*i/steps)) for i in range(steps+1)):
                        self.plan_reason='REVERSE_CLEARANCE_PREFIX'
                        return [tuple(pose[:2]),tuple(p[:2])]
            self.plan_reason=reason
            return []
        # Prefer a continuously checked segment to cell-centre steering jitter.
        distance=math.dist(pose[:2],goal)
        bearing=math.atan2(goal[1]-pose[1],goal[0]-pose[0])
        turn=wrap(bearing-pose[2])
        if self.cfg.get('navigation_allow_reverse',False) and abs(turn)>math.pi/2:
            bearing=wrap(bearing+math.pi)
            turn=wrap(bearing-pose[2])
        if abs(turn)<=math.radians(40):
            angles=max(1,math.ceil(abs(turn)/math.radians(5)))
            aligned=all(self.pose_clear((pose[0],pose[1],pose[2]+turn*i/angles))
                        for i in range(angles+1))
            steps=max(1,math.ceil(distance/(self.res/2)))
            if aligned and all(self.pose_clear((pose[0]+(goal[0]-pose[0])*i/steps,
                                               pose[1]+(goal[1]-pose[1])*i/steps,bearing))
                               for i in range(steps+1)):
                self.plan_reason='DIRECT_ROUTE'
                return [tuple(pose[:2]),tuple(goal)]
        nearest=round(pose[2]/(math.pi/4))%8
        roots=[]
        for heading in (nearest,(nearest-1)%8,(nearest+1)%8):
            if not self.masks_clear(start,self.state_masks(heading)):
                continue
            delta=wrap(heading*math.pi/4-pose[2])
            steps=max(1,math.ceil(abs(delta)/math.radians(5)))
            if all(self.pose_clear((pose[0],pose[1],pose[2]+delta*i/steps)) for i in range(steps+1)):
                roots.append(((*start,heading),abs(delta)/(math.pi/4)*.15))
        if not roots:
            return straight_prefix('NO_SAFE_START_HEADING')
        root=roots[0][0]
        deadline=time.perf_counter()+budget_s
        pad=math.ceil(1./self.res)
        near=(max(0,min(start[0],finish[0])-pad),max(0,min(start[1],finish[1])-pad),
              min(self.n,max(start[0],finish[0])+pad+1),min(self.n,max(start[1],finish[1])+pad+1))
        full=(0,0,self.n,self.n)
        # Distances that already go around obstacles lead the search straight to the
        # route. The plain distance explores every dead end and runs out of time.
        headings={(h,0):self.allowed_for_masks(self.state_masks(h),full) for h in range(8)}
        field=self.distance_field(np.logical_or.reduce(list(headings.values())),finish)*self.res
        guided=math.isfinite(field[start[1],start[0]])
        directions=((1,0),(1,1),(0,1),(-1,1),(-1,0),(-1,-1),(0,-1),(1,-1))
        heuristic=lambda state:math.hypot(state[0]-finish[0],state[1]-finish[1])*self.res
        best_node=root
        best_parents={root:None}
        best_distance=heuristic(root)
        def reconstruct(node,parents):
            path=[]
            while node is not None:
                point=self.world(node[:2])
                if not path or point!=path[-1]:path.append(point)
                node=parents[node]
            return list(reversed(path))
        def partial(reason='NO_CONNECTED_OBSERVED_ROUTE'):
            if (heuristic(root)-best_distance)>=.25:
                self.plan_reason='OBSERVED_PREFIX'
                return reconstruct(best_node,best_parents)
            return straight_prefix(reason)
        # Vectorized clearance maps replace thousands of repeated footprint-array
        # queries. Search near the route first, then widen while budget remains.
        if guided:
            field=field.tolist()
            ahead=lambda state:field[state[1]][state[0]]
        else:ahead=heuristic
        for bounds in (full,) if guided or near==full else (near,full):
            x0,y0,x1,y1=bounds
            clearance=dict(headings) if bounds==full else {}
            def clear(x,y,h,turn=0):
                if not x0<=x<x1 or not y0<=y<y1:
                    return False
                key=(h,0) if not turn else ((h if turn>0 else (h-1)%8),1)
                if key not in clearance:
                    clearance[key]=self.allowed_for_masks(self.state_masks(*key),bounds)
                return bool(clearance[key][y-y0,x-x0])
            costs={node:cost for node,cost in roots}
            parents={node:None for node,_ in roots}
            queue=[(cost+ahead(node),cost,node) for node,cost in roots]
            heapq.heapify(queue)
            expanded=0
            while queue:
                expanded+=1
                if expanded%32==0 and time.perf_counter()>deadline:
                    return partial('SEARCH_BUDGET_NO_PROGRESS')
                _,cost,node=heapq.heappop(queue)
                if cost!=costs[node]:
                    continue
                x,y,h=node
                if (x,y)==finish:
                    self.plan_reason='ROUTE_READY'
                    return reconstruct(node,parents)
                if heuristic(node)<best_distance:
                    best_node,best_parents,best_distance=node,parents,heuristic(node)
                neighbors=[]
                dx,dy=directions[h]
                nx,ny=x+dx,y+dy
                if clear(nx,ny,h) and (not dx or not dy or clear(nx,y,h) and clear(x,ny,h)):
                    neighbors.append(((nx,ny,h),math.hypot(dx,dy)*self.res))
                if self.cfg.get('navigation_allow_reverse',False):
                    nx,ny=x-dx,y-dy
                    if clear(nx,ny,h) and (not dx or not dy or clear(nx,y,h) and clear(x,ny,h)):
                        neighbors.append(((nx,ny,h),1.15*math.hypot(dx,dy)*self.res))
                for turn in (-1,1):
                    if clear(x,y,h,turn):neighbors.append(((x,y,(h+turn)%8),.15))
                for nxt,increment in neighbors:
                    nc=cost+increment
                    if nc<costs.get(nxt,math.inf):
                        costs[nxt]=nc;parents[nxt]=node
                        heapq.heappush(queue,(nc+ahead(nxt),nc,nxt))
            if time.perf_counter()>deadline:
                break
        return partial()

    def footprint_obstacles(self, pose):
        """Report measured occupied geometry near the current chassis."""
        x,y,yaw=pose;co,si=math.cos(yaw),math.sin(yaw)
        radius=math.hypot(self.cfg['body_length_m']/2,self.cfg['body_width_m']/2)+self.cfg['margin_m']+self.res
        lo,hi=self.cell(x-radius,y-radius),self.cell(x+radius,y+radius)
        result=[]
        for cy in range(max(0,lo[1]),min(self.n,hi[1]+1)):
            for cx in range(max(0,lo[0]),min(self.n,hi[0]+1)):
                if not self.occupied[cy,cx]:continue
                b=self.hit_bounds[cy,cx]
                if not np.isfinite(b).all():continue
                wx,wy=(b[0]+b[2])/2-x,(b[1]+b[3])/2-y
                hx,hy=(b[2]-b[0])/2,(b[3]-b[1])/2
                bx,by=co*wx+si*wy,-si*wx+co*wy
                ex,ey=abs(co)*hx+abs(si)*hy,abs(si)*hx+abs(co)*hy
                gap=max(abs(bx)-self.cfg['body_length_m']/2-ex,abs(by)-self.cfg['body_width_m']/2-ey)
                if gap<=self.cfg['margin_m']:
                    result.append({'body_x_m':float(bx),'body_y_m':float(by),'clearance_m':float(gap)})
        return sorted(result,key=lambda p:p['clearance_m'])[:12]

    def trajectory_clear(self, pose, left, right, scan, cfg, measured_v=0., measured_w=0.):
        if left == right == 0:
            return True
        # Use the commissioned PWM/speed scale, a configurable reserve and half
        # a PWM count of quantization. Scaling every tiny command to full speed
        # makes slowing for a corner ineffective and causes stop/start motion.
        quantum=cfg['max_wheel_mps']/cfg['lidar_drive_max_pwm']/2
        def bound(wheel):
            return math.copysign(min(cfg['max_wheel_mps'],abs(wheel)*cfg['navigation_speed_reserve']+quantum),wheel) if wheel else 0.
        l,r=bound(left),bound(right)
        v,w=(l+r)/2,(r-l)/cfg['track_width_m']
        motions=[(v,w)]
        # Also cover continued measured motion while the new lower effort takes
        # effect; measured yaw matters during a transition out of a pivot.
        if abs(measured_v)>.005 or abs(measured_w)>.01:
            motions.append((measured_v,measured_w))
        co, si = math.cos(pose[2]), math.sin(pose[2])
        obstacles = np.asarray(scan.points, dtype=float)
        if len(obstacles):
            obstacles = obstacles @ np.array([[co, si], [-si, co]]) + pose[:2]
        hl = cfg['body_length_m']/2+cfg['margin_m']
        hw = cfg['body_width_m']/2+cfg['margin_m']
        for speed, yaw_rate in motions:
            x, y, yaw = pose
            braking = max(abs(speed)/cfg['braking_mps2'], .12 if yaw_rate else 0.)
            horizon = cfg['reaction_s']+braking
            poses = []
            for i in range(math.ceil(horizon/.04)+1):
                poses.append((x, y, yaw))
                t = i*.04
                factor = 1. if t <= cfg['reaction_s'] else max(0., 1-(t-cfg['reaction_s'])/max(braking, .001))
                dv, dw = speed*factor*.04, yaw_rate*factor*.04
                x += dv*math.cos(yaw+dw/2)
                y += dv*math.sin(yaw+dw/2)
                yaw = wrap(yaw+dw)
            if not self.poses_clear(poses).all():
                return False
            if len(obstacles):
                px, py, a = (v[:, None] for v in np.array(poses).T)
                dx, dy, c, s = obstacles[:, 0]-px, obstacles[:, 1]-py, np.cos(a), np.sin(a)
                if ((abs(c*dx+s*dy) <= hl) & (abs(-s*dx+c*dy) <= hw)).any():
                    return False
        return True
