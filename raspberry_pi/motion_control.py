"""Continuous LiDAR path following with bounded acceleration and turn hysteresis."""
import math
from navigation import wrap


def clamp(value, low, high):
    return max(low, min(high, value))


def forward_wheels(left, right, cfg):
    """With `forward_only`, keep the turn rate but swing around the slower side."""
    lowest = min(left, right, 0.) if cfg.get('forward_only') else 0.
    return left-lowest, right-lowest


class SmoothFollower:
    def __init__(self):
        self.reset()

    def reset(self, now=None):
        self.v = self.w = 0.
        self.last = now
        self.aligning = False
        self.reversing = False

    def commit(self, left, right, cfg):
        """Remember the command accepted by the collision checker, including vetoes."""
        self.v = (left+right)/2
        self.w = (right-left)/cfg['track_width_m']

    def command(self, pose, path, cfg, now, distance):
        if len(path) < 2:
            self.reset(now)
            return 0., 0.
        elapsed = .05 if self.last is None else now-self.last
        # A long interruption starts from zero rather than reviving old motion.
        if elapsed > .3:
            self.reset()
            elapsed = .05
        dt = clamp(elapsed, 0., .20)
        self.last = now
        smooth_turns = bool(cfg.get('navigation_smooth_turns', False))
        # A longer pursuit window and milder heading correction damp lateral
        # pose noise instead of making the wheels chase every scan-to-scan wiggle.
        lookahead = min(.85 if smooth_turns else .60, cfg['navigation_lookahead_m']+.35*abs(self.v))
        corner_distance = None
        corner_tolerance = max(.02, min(.04, .75*cfg['grid_resolution_m']))
        corner_angle = math.radians(55 if smooth_turns else 35)
        for i in range(1, len(path)-1):
            before = math.atan2(path[i][1]-path[i-1][1], path[i][0]-path[i-1][0])
            after = math.atan2(path[i+1][1]-path[i][1], path[i+1][0]-path[i][0])
            if abs(wrap(after-before)) > corner_angle and math.dist(pose[:2],path[i]) > corner_tolerance:
                corner_distance = math.dist(pose[:2],path[i])
                if not smooth_turns:
                    path = path[:i+1]
                break
        remaining = lookahead
        previous = pose[:2]
        target = path[-1]
        for point in path[1:]:
            length = math.dist(previous, point)
            if length > 1e-9 and remaining <= length:
                fraction = remaining/length
                target = (previous[0]+fraction*(point[0]-previous[0]),
                          previous[1]+fraction*(point[1]-previous[1]))
                break
            remaining -= length
            previous = point
        error = wrap(math.atan2(target[1]-pose[1], target[0]-pose[0])-pose[2])
        if cfg.get('navigation_allow_reverse',False):
            if self.reversing and abs(error)<math.radians(80):self.reversing=False
            elif not self.reversing and abs(error)>math.radians(100):self.reversing=True
        else:self.reversing=False
        if self.reversing:error=wrap(error+math.pi)
        # Separate entry/exit angles prevent scan noise toggling pivot/arc modes.
        # In smooth-turn mode prefer rolling arcs over sharp sand-digging pivots.
        enter_align = math.radians(115 if smooth_turns else 75)
        exit_align = math.radians(55 if smooth_turns else 40)
        if self.aligning:
            if abs(error) < exit_align:
                self.aligning = False
        elif abs(error) > enter_align:
            self.aligning = True
        forward_only = cfg.get('forward_only', False)
        if forward_only and self.aligning:
            # Swinging around one side cannot reach a target inside that circle:
            # its distance from the stopped side never changes. Drive past it first.
            dx, dy = target[0]-pose[0], target[1]-pose[1]
            ahead = dx*math.cos(pose[2])+dy*math.sin(pose[2])
            aside = -dx*math.sin(pose[2])+dy*math.cos(pose[2])
            radius = cfg['track_width_m']/2
            if math.hypot(ahead, aside-math.copysign(radius, aside)) < radius+.10:
                self.aligning = False
                error = 0.
        corrected = math.copysign(max(0., abs(error)-math.radians(2)), error)
        alignment = max(.35, max(0., math.cos(error))**1.5) if smooth_turns else max(0., math.cos(error))**2
        approach = min(1., distance/.45)
        corner_floor = .5 if smooth_turns else .4
        corner_scale = 1. if corner_distance is None else clamp(corner_distance/(.45 if smooth_turns else .30), corner_floor, 1.)
        target_v = 0. if self.aligning else cfg['cruise_mps']*alignment*approach*corner_scale
        if self.reversing:target_v=-target_v
        if self.aligning:
            desired_w = (1.2 if smooth_turns else 1.5)*corrected
        else:
            # Pursuit curvature follows arcs; the heading term helps at low speed.
            desired_w = (2*abs(target_v)*math.sin(corrected)/lookahead
                         + .55*corrected*(1-alignment))
        target_w = cfg['max_yaw_radps']*math.tanh(desired_w/cfg['max_yaw_radps'])
        if self.aligning and forward_only:
            target_v = abs(target_w)*cfg['track_width_m']/2
        ratio = cfg.get('navigation_min_inner_ratio', 0.)
        if not self.aligning and ratio:
            limit = 2*abs(target_v)*(1-ratio)/((1+ratio)*cfg['track_width_m'])
            target_w = clamp(target_w, -limit, limit)
        # Shape the bounded target rather than clipping the ramped output.
        # This also keeps transitions out of alignment pivots gradual.
        alpha = dt/(cfg['navigation_turn_smoothing_s']+dt) if dt else 0.
        filtered_w = self.w+alpha*(target_w-self.w)
        v = self.v+clamp(target_v-self.v, -cfg['navigation_accel_mps2']*dt,
                        cfg['navigation_accel_mps2']*dt)
        w = self.w+clamp(filtered_w-self.w, -cfg['navigation_yaw_accel_radps2']*dt,
                        cfg['navigation_yaw_accel_radps2']*dt)
        left, right = v-w*cfg['track_width_m']/2, v+w*cfg['track_width_m']/2
        left, right = forward_wheels(left, right, cfg)
        scale = max(1., abs(left)/cfg['max_wheel_mps'], abs(right)/cfg['max_wheel_mps'])
        # Every resulting command must still pass the caller's swept-body check.
        return left/scale, right/scale


def remaining_path(pose, path, resolution, max_deviation=.35):
    """Trim travelled segments without sending the rover back to an old root."""
    if len(path)<2:
        return []
    best=None
    for i,(a,b) in enumerate(zip(path,path[1:])):
        dx,dy=b[0]-a[0],b[1]-a[1]
        length=dx*dx+dy*dy
        t=clamp(((pose[0]-a[0])*dx+(pose[1]-a[1])*dy)/length,0.,1.) if length else 0.
        point=(a[0]+t*dx,a[1]+t*dy)
        distance=math.dist(pose[:2],point)
        if best is None or distance<best[0]:best=(distance,i)
    if best is None or best[0]>max(2*resolution,max_deviation):
        return []
    rest=list(path[best[1]+1:])
    while len(rest)>1 and math.dist(pose[:2],rest[0])<.75*resolution:
        rest.pop(0)
    return [tuple(pose[:2])]+rest


def soften_path(pose,path,grid,lookahead):
    """Replace nearby lattice corners only when their shortcut is observed clear."""
    if len(path)<3:return path
    travelled=0.;indices=[]
    for i in range(1,len(path)):
        travelled+=math.dist(path[i-1],path[i])
        if travelled>1.5*lookahead:break
        if i>=2:indices.append(i)
    # Bound the extra work per scan. The live rollout checks the resulting arc.
    for i in indices[::-1][:4]:
        candidate=[tuple(pose[:2])]+list(path[i:])
        if observed_path_clear(pose,candidate,grid):return candidate
    return path


def smooth_path(pose, path, grid, lookahead=None, *, iterations=2):
    """Shortcut lattice staircases and apply Chaikin corner cutting when clear.

    Reduces sharp 90-degree turns into rolling arcs that sink less in dry sand.
    Every candidate path is verified against the current observed obstacle grid;
    if rounding cuts close to an obstacle, the original clear path is returned.
    """
    if len(path) < 3:
        return list(path)
    # Phase 1: greedy line-of-sight shortcutting.
    pts = [tuple(p) for p in path]
    short = [pts[0]]
    idx = 0
    while idx < len(pts) - 1:
        chosen = idx + 1
        for far in range(len(pts) - 1, idx + 1, -1):
            heading = math.atan2(pts[idx][1] - pts[max(0, idx - 1)][1],
                                 pts[idx][0] - pts[max(0, idx - 1)][0]) if idx > 0 else pose[2]
            if observed_path_clear((pts[idx][0], pts[idx][1], heading), [pts[idx], pts[far]], grid):
                chosen = far
                break
        short.append(pts[chosen])
        idx = chosen
    if len(short) < 3:
        return short if observed_path_clear(pose, short, grid) else list(path)
    # Phase 2: Chaikin corner rounding, keeping exact start and goal endpoints.
    rounded = short
    for _ in range(max(0, iterations)):
        nxt = [rounded[0]]
        for a, b in zip(rounded, rounded[1:]):
            if math.dist(a, b) < max(0.08, grid.res * 0.8):
                nxt.append(b)
                continue
            nxt.append((0.75 * a[0] + 0.25 * b[0], 0.75 * a[1] + 0.25 * b[1]))
            nxt.append((0.25 * a[0] + 0.75 * b[0], 0.25 * a[1] + 0.75 * b[1]))
        nxt.append(rounded[-1])
        dedup = [nxt[0]]
        for p in nxt[1:]:
            if math.dist(p, dedup[-1]) > 0.02:
                dedup.append(p)
        if dedup[-1] != rounded[-1]:
            dedup.append(rounded[-1])
        if observed_path_clear(pose, dedup, grid):
            rounded = dedup
        else:
            break
    if observed_path_clear(pose, rounded, grid):
        return rounded
    return short if observed_path_clear(pose, short, grid) else list(path)


def observed_path_clear(pose,path,grid):
    """Recheck a cached path against the current grid, including corner sweeps."""
    if len(path)<2:
        return False
    rectangle=getattr(grid,'pose_clear',None)
    def clear(p):
        return rectangle(p) if rectangle else grid.clear(grid.cell(*p[:2]))
    if not clear(pose):return False
    x,y,yaw=pose
    for target in path[1:]:
        distance=math.dist((x,y),target)
        if distance<1e-9:continue
        bearing=math.atan2(target[1]-y,target[0]-x)
        if getattr(grid,'cfg',{}).get('navigation_allow_reverse',False) and abs(wrap(bearing-yaw))>math.pi/2:
            bearing=wrap(bearing+math.pi)
        delta=wrap(bearing-yaw)
        turns=max(1,math.ceil(abs(delta)/math.radians(5))) if rectangle else 1
        if not all(clear((x,y,yaw+delta*i/turns)) for i in range(turns+1)):
            return False
        steps=max(1,math.ceil(distance/(grid.res/2)))
        if not all(clear((x+(target[0]-x)*i/steps,y+(target[1]-y)*i/steps,bearing))
                   for i in range(steps+1)):
            return False
        x,y=target;yaw=bearing
    return True
