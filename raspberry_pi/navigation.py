"""Conservative 2-D scan mapping, A* and short-horizon collision checks.

Unknown space is blocked. If the goal is not yet connected to known free space,
the planner selects a reachable intermediate point closer to the goal. This is
not complete maze exploration or SLAM. Odometry drift limits the map lifetime.
"""
import heapq
import math
import numpy as np
from config import body_radius


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def ray_cells(a, b):
    x,y = a; xx,yy = b
    dx,dy = abs(xx-x), -abs(yy-y)
    sx,sy = (1 if x<xx else -1), (1 if y<yy else -1)
    err = dx+dy
    while True:
        yield x,y
        if x == xx and y == yy:
            break
        e2 = 2*err
        if e2 >= dy:
            err += dy; x += sx
        if e2 <= dx:
            err += dx; y += sy


class Grid:
    def __init__(self, cfg):
        self.cfg = cfg
        self.res = cfg['grid_resolution_m']
        self.n = int(math.ceil(cfg['map_size_m']/self.res))
        self.origin = -self.n*self.res/2
        self.free = np.zeros((self.n,self.n), dtype=bool)
        self.occupied = np.zeros_like(self.free)
        self.allowed = np.zeros_like(self.free)

    def cell(self, x, y):
        return math.floor((x-self.origin)/self.res), math.floor((y-self.origin)/self.res)

    def world(self, p):
        return self.origin+(p[0]+0.5)*self.res, self.origin+(p[1]+0.5)*self.res

    def inside(self, p):
        return 0 <= p[0] < self.n and 0 <= p[1] < self.n

    def clear(self, p):
        return self.inside(p) and bool(self.allowed[p[1],p[0]])

    def update(self, pose, scan):
        x,y,a = pose; co,si = math.cos(a),math.sin(a)
        lx,ly = self.cfg['lidar_x_m'],self.cfg['lidar_y_m']
        start = self.cell(x+co*lx-si*ly, y+si*lx+co*ly)
        if not self.inside(start):
            raise RuntimeError('Rover outside configured map')
        ends = set()
        for px,py in scan.points:
            end = self.cell(x+co*px-si*py, y+si*px+co*py)
            line = list(ray_cells(start, end))
            for cx,cy in line[:-1]:
                if self.inside((cx,cy)):
                    self.free[cy,cx] = True
            if self.inside(end):
                ends.add(end)
        # Static obstacles persist for this mission; no accidental clearing by a later noisy ray.
        for cx,cy in ends:
            self.occupied[cy,cx] = True
        # Scanner cannot observe inside the chassis. Only certify the physically occupied footprint.
        radius = math.hypot(self.cfg['body_length_m'],self.cfg['body_width_m'])/2
        cx,cy = self.cell(x,y); cells=math.ceil(radius/self.res)
        for dy in range(-cells,cells+1):
            for dx in range(-cells,cells+1):
                if math.hypot(dx,dy)*self.res <= radius and self.inside((cx+dx,cy+dy)):
                    self.free[cy+dy,cx+dx] = True
        self.inflate()

    def inflate(self):
        blocked = ~self.free | self.occupied
        # Include half-cell diagonal so occupancy quantization does not shrink the body.
        cruise = self.cfg['cruise_mps']
        stopping = cruise*self.cfg['reaction_s'] + cruise*cruise/(2*self.cfg['braking_mps2'])
        radius = body_radius(self.cfg) + stopping + self.res/math.sqrt(2)
        cells = math.ceil(radius/self.res)
        padded = np.pad(blocked, cells, constant_values=True)
        expanded = np.zeros_like(blocked)
        for dy in range(-cells,cells+1):
            for dx in range(-cells,cells+1):
                if math.hypot(dx,dy)*self.res <= radius:
                    expanded |= padded[cells+dy:cells+dy+self.n,cells+dx:cells+dx+self.n]
        self.allowed = ~expanded

    def plan(self, pose, goal):
        start, finish = self.cell(*pose[:2]), self.cell(*goal)
        if not self.inside(finish):
            raise ValueError('Goal outside map bounds')
        if not self.clear(start):
            return []
        costs, parents = {start:0.0}, {start:None}
        h = lambda p: math.hypot(p[0]-finish[0],p[1]-finish[1])
        queue = [(h(start),0.0,start)]
        nearest = start
        while queue:
            _, cost, p = heapq.heappop(queue)
            if cost != costs[p]:
                continue
            if h(p) < h(nearest):
                nearest = p
            if p == finish:
                nearest = finish; break
            for dx,dy in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
                q = p[0]+dx,p[1]+dy
                if not self.clear(q):
                    continue
                if dx and dy and (not self.clear((p[0]+dx,p[1])) or not self.clear((p[0],p[1]+dy))):
                    continue
                nc = cost+math.hypot(dx,dy)
                if nc < costs.get(q,math.inf):
                    costs[q]=nc;parents[q]=p
                    heapq.heappush(queue,(nc+h(q),nc,q))
        if nearest == start or (nearest != finish and (h(start)-h(nearest))*self.res < 0.25):
            return []
        path = []
        while nearest is not None:
            path.append(self.world(nearest));nearest=parents[nearest]
        return list(reversed(path))


def follow(pose, path, cfg):
    if len(path) < 2:
        return 0.0,0.0
    # Walk a short distance along the path; avoid long shortcuts around corners.
    target = path[1]
    for point in path[1:]:
        target = point
        if math.dist(point,pose[:2]) >= 0.20:
            break
    err = wrap(math.atan2(target[1]-pose[1],target[0]-pose[0])-pose[2])
    w = max(-cfg['max_yaw_radps'],min(cfg['max_yaw_radps'],1.5*err))
    v = cfg['cruise_mps']*max(0, math.cos(err)) if abs(err)<0.55 else 0.0
    l,r = v-w*cfg['track_width_m']/2, v+w*cfg['track_width_m']/2
    scale = max(1,abs(l)/cfg['max_wheel_mps'],abs(r)/cfg['max_wheel_mps'])
    return l/scale,r/scale


def collision_free(pose, l, r, scan, grid, cfg, measured_v=0.0, measured_w=0.0):
    """Check live obstacles plus inflated map over reaction + braking distance.

    Circular body encloses all corners during pivoting. Distance margin also
    covers measured translation from the previous command while changing turn.
    """
    if hasattr(grid, 'trajectory_clear'):
        return grid.trajectory_clear(pose, l, r, scan, cfg, measured_v, measured_w)
    v,w = (l+r)/2,(r-l)/cfg['track_width_m']
    speed = max(abs(v),abs(measured_v))
    travel = speed*cfg['reaction_s']+speed*speed/(2*cfg['braking_mps2'])
    if any(math.hypot(x,y) <= body_radius(cfg)+travel for x,y in scan.points):
        return False
    x,y,a = pose
    horizon = max(0.5,cfg['reaction_s']+speed/cfg['braking_mps2'])
    for _ in range(math.ceil(horizon/0.04)):
        x += v*math.cos(a+w*0.02)*0.04
        y += v*math.sin(a+w*0.02)*0.04
        a += w*0.04
        if not grid.clear(grid.cell(x,y)):
            return False
    return True
