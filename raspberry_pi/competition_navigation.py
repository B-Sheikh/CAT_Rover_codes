"""Arena-frame mapping/navigation driven by an external EKF pose estimate."""
import bisect
import math
from collections import defaultdict
from dataclasses import replace
from ground_scan import classify_returns,crater_traversal_allowed
from footprint_navigation import FootprintGrid,ray_cells
from motion_control import SmoothFollower,forward_wheels
from navigation import collision_free
from virtual_boundary import check_boundary,footprint_margin


class ArenaObstacleMapper:
    def __init__(self,cfg,grid=None):
        self.cfg=cfg;self.grid=grid or FootprintGrid(cfg);self.evidence=defaultdict(int)
        if cfg.get('competition_mode'):
            # Arena coordinates begin at the surveyed lower-left corner; the
            # local LiDAR map's default centred origin would clip the arena.
            self.grid.origin=0.
        self.driven=None         # ground the rover has stood on: nothing fixed can be there
        self.kinds={};self.clear_evidence=defaultdict(int);self.swath_evidence=defaultdict(int);self.wall_exclusion_m=max(.10,cfg['margin_m']);self.latest_scan=None
        self.last_scan_received=None
        self.open_space=bool(cfg.get('open_space_mode'));self.last_hit={};self.hit_scans=defaultdict(int)
        self.arena_cells = None
        # Places the LiDAR cannot show: craters are below its level beam. It cannot correct
        # the distance to them either, so allow for error in the position estimate.
        self.craters=[(x,cfg['arena_height_m']-y,size/2+.08) for x,y,size in cfg['dig_mission']['craters']]
        self.holes=[];self.piles=[];self.work_spot=self.leaving=None;self.keepout=None;self.cross_soft=False
        if cfg.get('competition_mode'):
            # Rulebook start zone is known empty at run start; all other cells stay unknown.
            from arena_frame import rulebook_to_internal
            zone=cfg['arena_zones_rulebook']['start']
            _,ya=rulebook_to_internal(0.,zone['y_min'],cfg['arena_height_m'])
            _,yb=rulebook_to_internal(0.,zone['y_max'],cfg['arena_height_m'])
            import numpy as np
            lower = np.arange(self.grid.n) * self.grid.res
            upper = (np.arange(self.grid.n) + 1) * self.grid.res
            self.arena_cells = ((upper[:, None] <= cfg['arena_height_m'])
                                & (upper[None, :] <= cfg['arena_width_m']))
            self.grid.occupied[~self.arena_cells] = True
            x0, x1 = zone['x_min'], zone['x_max']
            y0, y1 = sorted((ya, yb))
            self.grid.free[:] = (self.arena_cells
                                 & ((lower >= y0) & (upper <= y1))[:, None]
                                 & ((lower >= x0) & (upper <= x1))[None, :])
            if self.open_space:
                # Operator-cleared open ground: free until the LiDAR sees something.
                self.grid.free[:] = self.arena_cells
            self._apply_keepouts((-9.,-9.,0.))
            self.grid.inflate()

    SOFT_M=.18       # radius kept clear around earlier dig holes and the pile
    PILE_M=.35       # LiDAR returns this close to the pile are sand, not an obstacle

    def set_work_spot(self,spot):self.work_spot=tuple(spot);self.cross_soft=False

    def allow_crossing_soft(self):
        """Boxed in by its own shallow holes or pile: crossing one beats standing still."""
        changed=not self.cross_soft and bool(self.holes or self.piles)
        self.cross_soft=True
        return changed

    def leave_work_spot(self,point,*,hole,mark=True):
        """Remember a new hole or pile; the rover may still turn beside it to leave."""
        marks=self.holes if hole else self.piles
        if mark and all(math.dist(point,p)>.20 for p in marks):marks.append(tuple(point))
        self.leaving=tuple(point);self.work_spot=None

    def _apply_keepouts(self,pose):
        """Mark craters, old holes and the pile as occupied, whatever rays pass over them."""
        if self.leaving and math.dist(pose[:2],self.leaving)>1.2:self.leaving=None
        open_marks=[p for p in (self.work_spot,self.leaving) if p]
        areas=self.craters+[(*p,self.SOFT_M) for p in (() if self.cross_soft else self.holes+self.piles)
                            if all(math.dist(p,q)>.35 for q in open_marks)]
        key=tuple(areas)
        if self.keepout is None or self.keepout[0]!=key:
            import numpy as np
            grid=self.grid;edge=grid.origin+np.arange(grid.n)*grid.res;mid=edge+grid.res/2
            mask=np.zeros_like(grid.occupied)
            for x,y,radius in areas:
                mask|=np.hypot(mid[None,:]-x,mid[:,None]-y)<=radius+.02
            if self.keepout is not None:
                # A place no longer kept clear is open again until the LiDAR says otherwise.
                old=self.keepout[1]&~mask
                grid.occupied[old]=False;grid.hit_bounds[old]=math.nan
            rows,cols=np.nonzero(mask)
            bounds=np.stack((edge[cols],edge[rows],edge[cols]+grid.res,edge[rows]+grid.res),1)
            self.keepout=key,mask,rows,cols,bounds
        _,_,rows,cols,bounds=self.keepout
        self.grid.occupied[rows,cols]=True
        self.grid.hit_bounds[rows,cols]=bounds

    def _mark_driven(self,pose):
        """People walk behind the rover; where it has driven, a return is not a fixed obstacle."""
        import numpy as np
        grid=self.grid
        if self.driven is None:self.driven=np.zeros_like(grid.occupied)
        half_l,half_w=self.cfg['body_length_m']/2-.03,self.cfg['body_width_m']/2-.03
        size=math.ceil(math.hypot(half_l,half_w)/grid.res)+1;cx,cy=grid.cell(*pose[:2])
        x0,x1=max(0,cx-size),min(grid.n,cx+size+1);y0,y1=max(0,cy-size),min(grid.n,cy+size+1)
        dx=grid.origin+(np.arange(x0,x1)+.5)*grid.res-pose[0];dy=(grid.origin+(np.arange(y0,y1)+.5)*grid.res-pose[1])[:,None]
        co,si=math.cos(pose[2]),math.sin(pose[2])
        self.driven[y0:y1,x0:x1]|=(abs(co*dx+si*dy)<=half_l)&(abs(-si*dx+co*dy)<=half_w)
        wrong=self.driven&grid.occupied
        if wrong.any():
            grid.occupied[wrong]=False;grid.hit_bounds[wrong]=math.nan
            for y,x in np.argwhere(wrong):self.hit_scans.pop((int(x),int(y)),None);self.last_hit.pop((int(x),int(y)),None)

    def look_again(self):
        """Forget every obstacle seen so far; three more scans put the real ones back."""
        seen=[c for c in self.hit_scans if self.grid.inside(c)]
        for cx,cy in seen:self.grid.occupied[cy,cx]=False;self.grid.hit_bounds[cy,cx]=math.nan
        self.hit_scans.clear();self.last_hit.clear()
        if self.arena_cells is not None:self.grid.occupied[~self.arena_cells]=True
        self._apply_keepouts(self.grid.pose);self.grid.inflate()

    SEEN_FRESH_M=2.

    def restore(self,obstacles,holes,piles,pose=None):
        """Start from a saved map. Rays that pass through a moved object clear it again.

        Around `pose` the LiDAR sees for itself, so nothing old is taken over there."""
        for cx,cy,*bounds in obstacles:
            if pose is not None and math.dist(self.grid.world((cx,cy)),pose[:2])<self.SEEN_FRESH_M:continue
            if self.grid.inside((cx,cy)) and self.arena_cells[cy,cx]:
                self.grid.occupied[cy,cx]=True
                self.grid.hit_bounds[cy,cx]=bounds
                self.hit_scans[(cx,cy)]=max(3,self.hit_scans[(cx,cy)])
        self.holes=list(holes);self.piles=list(piles)
        self._apply_keepouts(self.grid.pose)
        self.grid.inflate()

    def update(self,ekf,scan):
        if scan.received==self.last_scan_received:return []
        self.last_scan_received=scan.received
        world_returns=[];outside=[]
        pitched = self.cfg['lidar_mode'] == 'pitched'
        pitch = math.radians(self.cfg['assumed_samples']['lidar_pitch_deg']) if pitched else 0.
        mount_x = self.cfg['lidar_x_m']
        return_times = scan.return_times
        pose_cache = {}
        poses = self._pose_lookup(ekf)
        for i,point in enumerate(scan.points):
            stamp=return_times[i] if len(return_times)==len(scan.points) else scan.received
            # LiDAR motion is stamped at the start of the revolution, so its returns run up
            # to a whole turn (0.2 s) later. Dropping those blinds one side of the rover.
            if stamp > ekf.stamp + .30:
                continue
            stamp = round(stamp * 100) / 100
            if stamp not in pose_cache:
                try:
                    pose_cache[stamp] = poses(stamp)
                except ValueError:
                    pose_cache[stamp] = None
            pose = pose_cache[stamp]
            if pose is None:
                continue
            x,y,yaw=pose;co,si=math.cos(yaw),math.sin(yaw)
            forward = (point[0] - mount_x) * math.cos(pitch)
            px, py = mount_x + forward, point[1]
            wx = x + co * px - si * py
            wy = y + si * px + co * py
            if any(math.dist((wx,wy),p)<self.PILE_M for p in self.piles):continue
            if self.open_space:
                # There are no walls. Keep every return for the live collision check,
                # including people and tag stands beside the virtual boundary.
                (world_returns if self.grid.inside(self.grid.cell(wx, wy))
                 and self.arena_cells[self.grid.cell(wx, wy)[::-1]] else outside).append((wx, wy, (forward, py)))
                continue
            # Arena perimeter returns are never obstacles, landmarks, or free-space evidence.
            if not (0.<=wx<=self.cfg['arena_width_m'] and 0.<=wy<=self.cfg['arena_height_m']):continue
            if min(wx,wy,self.cfg['arena_width_m']-wx,self.cfg['arena_height_m']-wy)<self.wall_exclusion_m:continue
            world_returns.append((wx, wy, (forward, py)))
        latest=tuple(ekf.state[:3]);co,si=math.cos(latest[2]),math.sin(latest[2])
        deskewed=tuple((co*(wx-latest[0])+si*(wy-latest[1]),-si*(wx-latest[0])+co*(wy-latest[1]))
                       for wx,wy,_ in world_returns)
        scan=replace(scan,points=deskewed)
        if pitched:
            classified = classify_returns(tuple(item[2] for item in world_returns),
                mount_height_m=self.cfg['assumed_samples']['lidar_mount_height_m'], nose_down_rad=pitch)
            if not any(item.kind == 'ground' for item in classified):
                self.latest_scan = None
                self.evidence.clear()
                self.clear_evidence.clear()
                self.swath_evidence.clear()
                return classified
            self.grid.pose = latest
            ground_cells, hazards, live_obstacles = set(), {}, []
            for item, (wx, wy, _) in zip(classified, world_returns):
                cell = self.grid.cell(wx, wy)
                if not self.grid.inside(cell):
                    continue
                if item.kind in ('rock', 'crater'):
                    hazards[cell] = item.kind
                    live_obstacles.append((co*(wx-latest[0])+si*(wy-latest[1]),
                                           -si*(wx-latest[0])+co*(wy-latest[1])))
                elif item.kind == 'ground':
                    ground_cells.add(cell)
            ground_cells.difference_update(hazards)
            for cell in list(self.clear_evidence):
                if cell not in ground_cells:
                    del self.clear_evidence[cell]
            for cx, cy in ground_cells:
                cell = cx, cy
                self.clear_evidence[cell] += 1
                if self.clear_evidence[cell] >= 3:
                    self.grid.occupied[cy, cx] = False
                    self.grid.free[cy, cx] = True
                    self.kinds.pop(cell, None)
            for cell in list(self.evidence):
                if cell not in hazards:
                    del self.evidence[cell]
            for (cx, cy), kind in hazards.items():
                cell = cx, cy
                self.evidence[cell] = self.evidence[cell] + 1 if self.kinds.get(cell) == kind else 1
                self.kinds[cell] = kind
                if self.evidence[cell] >= 3:
                    self.grid.occupied[cy, cx] = True
                    self.grid.free[cy, cx] = False
            # A tilted planar LiDAR only returns ground along one line ahead; the
            # ground between the rover and that line is never "hit". A ground
            # return at some bearing means the tilted plane was unobstructed all
            # the way to that point, so mark the cells on that ray free after three
            # consecutive scans. Occupied cells are never cleared here.
            swath=set();start_cell=self.grid.cell(latest[0],latest[1])
            ground_returns=[(wx,wy) for item,(wx,wy,_) in zip(classified,world_returns)
                            if item.kind=='ground' and self.grid.cell(wx, wy) not in hazards]
            for wx,wy in ground_returns[::2]:
                end_cell=self.grid.cell(wx,wy)
                for cell in ray_cells(start_cell,end_cell):
                    if cell!=end_cell and self.grid.inside(cell):swath.add(cell)
            for cell in swath:
                self.swath_evidence[cell]+=1
                cx,cy=cell
                if self.swath_evidence[cell]>=3 and not self.grid.occupied[cy,cx]:self.grid.free[cy,cx]=True
            for key in list(self.swath_evidence):
                if key not in swath:del self.swath_evidence[key]
            if self.arena_cells is not None:
                self.grid.occupied[~self.arena_cells] = True
                self.grid.free[~self.arena_cells] = False
            self.grid.inflate()
            self.latest_scan = replace(scan, points=tuple(live_obstacles))
            return classified
        else:
            self.grid.update(latest,scan)
            if self.open_space:
                # With no background, rays never see through a place that was vacated.
                # Obstacles are static: one seen in three revolutions stays for the
                # whole mission unless rays later pass through it. Fewer hits are
                # noise and are forgotten after 10 s.
                for cell in {self.grid.cell(wx,wy) for wx,wy,_ in world_returns}:
                    self.last_hit[cell]=scan.received
                    self.hit_scans[cell]+=1
                for cell in [c for c,t in self.last_hit.items() if scan.received-t>10.]:
                    del self.last_hit[cell]
                    if self.hit_scans[cell]>=3:continue
                    del self.hit_scans[cell]
                    self.grid.occupied[cell[1],cell[0]]=False
                    self.grid.hit_bounds[cell[1],cell[0]]=math.nan
                self.grid.occupied[~self.arena_cells]=True
                self.grid.free[~self.arena_cells]=False
                self.grid.free[self.arena_cells]=True
                self._mark_driven(latest)
                self._apply_keepouts(latest)
                self.grid.inflate()
                scan=replace(scan,points=scan.points+tuple(
                    (co*(wx-latest[0])+si*(wy-latest[1]),-si*(wx-latest[0])+co*(wy-latest[1])) for wx,wy,_ in outside))
            self.latest_scan=scan
            return []

    @staticmethod
    def _pose_lookup(ekf):
        """Pose at any time in the revolution, interpolated between encoder packets."""
        if not hasattr(ekf,'trajectory'):return lambda stamp:ekf.pose_at(min(stamp,ekf.stamp))
        times,poses=ekf.trajectory()
        def lookup(stamp):
            if stamp<times[0]:raise ValueError('Pose timestamp is outside retained EKF history')
            i=bisect.bisect_right(times,stamp)
            if i==len(times):
                if i<2:return poses[-1]
                i-=1
            a,b=poses[i-1],poses[i]
            part=(stamp-times[i-1])/(times[i]-times[i-1])
            turn=math.remainder(b[2]-a[2],math.tau)
            return a[0]+part*(b[0]-a[0]),a[1]+part*(b[1]-a[1]),a[2]+part*turn
        return lookup

    def can_traverse_crater_zone(self):
        return crater_traversal_allowed(self.cfg['lidar_mode'])


class CompetitionNavigator:
    def __init__(self,cfg):
        self.cfg=cfg;self.mapper=ArenaObstacleMapper(cfg);self.follower=SmoothFollower();self.path=[];self.goal=None
        self.used_dig_cells=set()
        known=self.cfg.get('pivot_centres') or {}
        self.pivot_centre={side:tuple(known.get(name,(0.,0.))) for side,name in ((1,'left'),(-1,'right'))};self.pivot_learned=set()
        self.swing_side=self.turn_side=0;self.last_plan=0.;self.tight_until=-math.inf

    def target_cell_clear(self,goal):
        cell=self.mapper.grid.cell(*goal)
        return (self.mapper.grid.inside(cell) and bool(self.mapper.grid.allowed[cell[1],cell[0]])
                and bool(self.mapper.grid.free[cell[1],cell[0]])
                and not bool(self.mapper.grid.occupied[cell[1],cell[0]]))

    def dig_site_available(self,goal):
        cell=self.mapper.grid.cell(*goal)
        rule_y=self.cfg['arena_height_m']-goal[1]
        x_min=self.cfg['arena_zones_rulebook']['excavation_x_min']
        if not (goal[0]>=x_min and 0.<=rule_y<=self.cfg['arena_height_m']):return False
        return self.target_cell_clear(goal) and cell not in self.used_dig_cells

    def mark_dig_site_used(self,goal):
        self.used_dig_cells.add(self.mapper.grid.cell(*goal))

    def next_observed_dig_site(self,reference):
        """Select the nearest known free excavation cell; no rock map is preloaded."""
        import numpy as np
        grid=self.mapper.grid
        candidates=np.argwhere(grid.free & grid.allowed & ~grid.occupied)
        xmin=self.cfg['arena_zones_rulebook']['excavation_x_min']
        valid=[]
        for cy,cx in candidates:
            cell=(int(cx),int(cy))
            if cell in self.used_dig_cells:continue
            point=grid.world(cell)
            if point[0]<xmin:continue
            valid.append(point)
        return min(valid,key=lambda p:math.dist(p,reference)) if valid else None

    def station_clear(self, pose, goal):
        scan = self.mapper.latest_scan
        half_length = self.cfg['body_length_m'] / 2 + self.cfg['margin_m']
        half_width = self.cfg['body_width_m'] / 2 + self.cfg['margin_m']
        return (self.target_cell_clear(goal) and self.mapper.grid.pose_clear(pose)
                and scan is not None and not any(abs(x) <= half_length and abs(y) <= half_width
                                                 for x, y in scan.points))

    def _motion_clear(self, pose, left, right, measured_v, measured_w):
        scan = self.mapper.latest_scan
        return scan is not None and collision_free(
            pose, left, right, scan, self.mapper.grid, self.cfg, measured_v, measured_w)

    def _inside_boundary(self,ekf,pose,left,right):
        if not self.mapper.open_space:return True
        try:check_boundary(pose,left,right,(0.,0.),self.cfg,getattr(ekf,'position_std',0.))
        except RuntimeError:return False
        return True

    def run_in(self,pose,goal,now,measured_v=0.,measured_w=0.):
        """Drive straight at a point the rover will stop short of, so nothing is planned onto it."""
        current=tuple(pose.state[:3]);self.goal=tuple(goal);self.path=[current[:2],tuple(goal)]
        self.last_plan=-math.inf
        return self._follow(pose,current,now,measured_v,measured_w)

    def step(self,pose,scan,goal,now,measured_v=0.,measured_w=0.):
        self.mapper.update(pose, scan)
        new_goal=tuple(goal)
        if new_goal != self.goal:
            self.path = []
            self.last_plan = self.tight_until = -math.inf
        self.goal=new_goal
        current=tuple(pose.state[:3]);x0,x1=current[0],self.goal[0]
        if not self.mapper.open_space and self.cfg['lidar_mode']=='level' and min(x0,x1)<7.5 and max(x0,x1)>2.0:
            return (0.,0.),'CRATER_TRAVERSAL_BLOCKED'
        if now-self.last_plan>=.5:
            grid=self.mapper.grid
            # One search per control cycle keeps the 300 ms motor watchdog fed.
            if now>=self.tight_until:
                path=grid.plan_roomy(current,self.goal[:2])
                if path:self.path=path;self.last_plan=now
                else:
                    self.tight_until=now+2.
                    if not self.path:return (0.,0.),'PLANNING'
            else:
                self.path=grid.plan(current,self.goal[:2]);self.last_plan=now
        if self.cfg.get('forward_only') and not self.mapper.grid.pose_clear(current):
            # Inside the safety margin of the edge no route can start. Swing back in.
            left,right=self._swing(pose,current,measured_v,measured_w)
            self.follower.commit(0.,0.,self.cfg)
            return (left,right),'SWING_CLEAR' if left or right else 'NO_SAFE_PATH'
        if len(self.path) < 2:
            # Aim the forward scan at a frontier only when the footprint can turn there.
            bearing = math.atan2(self.goal[1]-current[1], self.goal[0]-current[0])
            speeds, state = self.align(pose, scan, bearing, measured_v, measured_w)
            if self.cfg.get('forward_only') and state == 'ALIGN_BLOCKED':
                speeds = self._swing(pose, current, measured_v, measured_w)
                self.follower.commit(0., 0., self.cfg)
                return speeds, 'SWING_CLEAR' if any(speeds) else 'NO_SAFE_PATH'
            self.follower.commit(*speeds, self.cfg)
            return speeds, 'SCAN_TOWARD_GOAL' if state == 'ALIGN' else 'NO_SAFE_PATH'
        return self._follow(pose,current,now,measured_v,measured_w)

    def _follow(self,pose,current,now,measured_v,measured_w):
        left,right=self.follower.command(current,self.path,self.cfg,now,math.dist(current[:2],self.goal[:2]))
        swing=self._turn(pose,current,measured_v,measured_w)
        if swing is not None:
            self.follower.commit(0.,0.,self.cfg);self.follower.aligning=False
            return swing,'TURN'
        # Slow down where cruise would not leave stopping room, instead of stopping
        # dead at an obstacle or tripping the virtual boundary.
        for scale in (1.,.75,.5,.3):
            l,r=left*scale,right*scale
            if self._inside_boundary(pose,current,l,r) and self._motion_clear(current,l,r,measured_v,measured_w):
                left,right=l,r
                break
        else:
            left,right=self._swing(pose,current,measured_v,measured_w)
            if left==right==0.:
                self.follower.commit(0.,0.,self.cfg);return (0.,0.),'BLOCKED'
            self.follower.commit(0.,0.,self.cfg);return (left,right),'SWING_CLEAR'
        self.swing_side=0
        # Without this the follower never remembers its speed, so every call restarts
        # from zero and the rover crawls at ~0.012 m/s (accel * 50 ms) instead of cruise.
        self.follower.commit(left,right,self.cfg)
        return (left,right),'FOLLOW'

    SWING_MPS=.20
    # Turning on the spot shares the work between both sides. The outer side alone could not
    # drag the rover round on a real floor (31 Dec 2026). It needs working reverse.
    pivot=False
    PIVOT_SHARE=.6

    def watch_pivot(self,pose,side):
        """Learn from each turn on the spot which point of the rover really stays in place.

        A side that is weaker in one direction moves that point well away from the middle."""
        if not self.pivot:return
        watched=getattr(self,'_watched',None)
        if watched and side==watched['side']:
            watched['turned']+=math.remainder(pose[2]-watched['last'][2],math.tau);watched['last']=pose
            if abs(watched['turned'])<math.radians(100):return
        if watched and watched['side'] and math.radians(40)<=abs(watched['turned'])<math.radians(200):
            (x,y,yaw),(u,v,_),a=watched['from'],watched['last'],watched['turned']
            dx=math.cos(yaw)*(u-x)+math.sin(yaw)*(v-y);dy=-math.sin(yaw)*(u-x)+math.cos(yaw)*(v-y)
            p,q=1-math.cos(a),math.sin(a);size=p*p+q*q
            found=(p*dx-q*dy)/size,(q*dx+p*dy)/size
            scale=min(1.,.35/max(1e-6,math.hypot(*found)))
            old=self.pivot_centre[watched['side']]
            share=.5 if watched['side'] in self.pivot_learned else 1.
            self.pivot_centre[watched['side']]=tuple(o+share*(f*scale-o) for o,f in zip(old,found))
            self.pivot_learned.add(watched['side'])
        self._watched={'side':side,'from':pose,'last':pose,'turned':0.}

    def turn_wheels(self,side,speed):
        if self.pivot:return -side*speed*self.PIVOT_SHARE,side*speed*self.PIVOT_SHARE
        return (0.,speed) if side>0 else (speed,0.)

    def _turn(self,ekf,current,measured_v,measured_w):
        """A large forward-only turn, started toward the side with room for all of it.

        Turning around a stopped side moves the rover sideways. The shorter turn can
        end against an edge that it cannot back away from."""
        if not self.cfg.get('forward_only'):return None
        target=next((p for p in self.path[1:] if math.dist(p,current[:2])>=.5),self.path[-1])
        error=math.remainder(math.atan2(target[1]-current[1],target[0]-current[0])-current[2],math.tau)
        # Finish a turn once started. Replanning on the way otherwise ends it early,
        # and the rest becomes a wide creeping curve into whatever is beside the rover.
        if abs(error)<math.radians(12 if self.turn_side else 55):
            self.turn_side=0
            return None
        if not self.turn_side:
            radius=self.cfg['track_width_m']/2
            ahead=(target[0]-current[0])*math.cos(current[2])+(target[1]-current[1])*math.sin(current[2])
            aside=-(target[0]-current[0])*math.sin(current[2])+(target[1]-current[1])*math.cos(current[2])
            if not self.pivot and math.hypot(ahead,aside-math.copysign(radius,aside))<radius+.10:
                return None  # inside the turning circle: the follower drives past it first
            shorter=1 if error>=0 else -1
            seen=self._seen(current)
            room={side:self._swing_room(current,side,abs(error) if side==shorter else math.tau-abs(error),seen)
                  -getattr(ekf,'position_std',0.) for side in (1,-1)}
            self.turn_side=shorter if room[shorter]>=.05 or room[shorter]>=room[-shorter]-.03 else -shorter
        for side in (self.turn_side,-self.turn_side):
            for speed in (self.SWING_MPS,self.SWING_MPS/2):
                wheels=self.turn_wheels(side,speed)
                if (self._inside_boundary(ekf,current,*wheels)
                        and self._motion_clear(current,*wheels,measured_v,measured_w)):
                    self.turn_side=side
                    return wheels
        return None

    def _seen_near(self,spot):return self._seen(self.mapper.grid.pose,spot)

    def _seen(self,pose,around=None):
        """Current returns and confirmed static obstacles, in arena coordinates."""
        import numpy as np
        x,y,yaw=pose;co,si=math.cos(yaw),math.sin(yaw)
        scan=self.mapper.latest_scan
        points=[(x+co*px-si*py,y+si*px+co*py) for px,py in (scan.points if scan else ())]
        points+=[self.mapper.grid.world(c) for c,n in self.mapper.hit_scans.items()
                 if n>=3 and self.mapper.grid.occupied[c[1],c[0]]]
        if self.mapper.keepout:
            points+=[self.mapper.grid.world(c) for c in zip(self.mapper.keepout[3],self.mapper.keepout[2])]
        points=np.array(points,float).reshape(-1,2)
        x,y=around or (x,y)
        return points[np.hypot(points[:,0]-x,points[:,1]-y)<2.]

    def _gap(self,pose,seen):
        """Distance from the chassis to the nearest seen point."""
        import numpy as np
        if not len(seen):return math.inf
        co,si=math.cos(pose[2]),math.sin(pose[2]);dx,dy=seen[:,0]-pose[0],seen[:,1]-pose[1]
        return float(np.maximum(abs(co*dx+si*dy)-self.cfg['body_length_m']/2,
                                abs(-si*dx+co*dy)-self.cfg['body_width_m']/2).min())

    def _swing_room(self,pose,side,angle,seen):
        """Smallest clearance over the whole turn, allowing for wide skid-steer turns."""
        x,y,yaw=pose;radius=side*self.pivot_centre[side][1] if self.pivot else .65*self.cfg['track_width_m'];room=math.inf
        steps=max(1,math.ceil(angle/.15))
        for i in range(1,steps+1):
            a=angle*i/steps
            heading=yaw+side*a
            px=x+side*radius*(math.sin(heading)-math.sin(yaw))
            py=y-side*radius*(math.cos(heading)-math.cos(yaw))
            room=min(room,footprint_margin((px,py,heading),self.cfg),self._gap((px,py,heading),seen))
        return room

    def _swing(self,ekf,current,measured_v,measured_w):
        """Forward-only escape: turn around whichever side has room, and keep to it."""
        if not self.cfg.get('forward_only'):return 0.,0.
        bearing=math.atan2(self.goal[1]-current[1],self.goal[0]-current[0])
        nearer=1 if math.sin(bearing-current[2])>=0 else -1
        first=self.swing_side or nearer
        at_edge=not self.mapper.grid.pose_clear(current)
        for side in (first,-first,0):
            for speed in (.16,.08):
                left,right=self.turn_wheels(side,speed) if side else (speed,speed)
                clear=(self._leaves_edge(current,left,right) if at_edge else
                       self._inside_boundary(ekf,current,left,right)
                       and self._motion_clear(current,left,right,measured_v,measured_w))
                if clear:
                    self.swing_side=side
                    return left,right
        self.swing_side=0
        return 0.,0.

    def _leaves_edge(self,pose,left,right):
        """True if moving away from the virtual edge touches nothing the LiDAR has seen.

        For a rover already within the edge margin, where the map calls every pose blocked."""
        if self.mapper.latest_scan is None or not self.mapper.open_space:return False
        x,y,yaw=pose;seen=self._seen(pose)
        v,w=(left+right)/2,(right-left)/self.cfg['track_width_m']
        here=footprint_margin(pose,self.cfg);lowest=min(0.,here)-.03
        for _ in range(24):
            x+=v*math.cos(yaw+w*.025)*.05;y+=v*math.sin(yaw+w*.025)*.05;yaw+=w*.05
            if footprint_margin((x,y,yaw),self.cfg)<lowest:return False
            if self._gap((x,y,yaw),seen)<=self.cfg['margin_m']:return False
        return True

    def align(self,pose,scan,target_yaw,measured_v=0.,measured_w=0.):
        current=tuple(pose.state[:3]);error=math.atan2(math.sin(target_yaw-current[2]),math.cos(target_yaw-current[2]))
        if abs(error)<math.radians(8):return (0.,0.),'ALIGNED'
        effort=min(max(.06,.4*self.cfg['max_yaw_radps']*self.cfg['track_width_m']),abs(error)*self.cfg['track_width_m']/.80)
        left,right=forward_wheels(*((-effort,effort) if error>0 else (effort,-effort)),self.cfg)
        if not self._motion_clear(current,left,right,measured_v,measured_w):
            return (0.,0.),'ALIGN_BLOCKED'
        return (left,right),'ALIGN'
