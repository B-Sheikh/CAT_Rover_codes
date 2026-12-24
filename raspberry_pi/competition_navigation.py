"""Arena-frame mapping/navigation driven by an external EKF pose estimate."""
import bisect
import math
from collections import defaultdict
from dataclasses import replace
from ground_scan import classify_returns,crater_traversal_allowed
from footprint_navigation import FootprintGrid,ray_cells
from motion_control import SmoothFollower
from navigation import collision_free
from virtual_boundary import check_boundary


class ArenaObstacleMapper:
    def __init__(self,cfg,grid=None):
        self.cfg=cfg;self.grid=grid or FootprintGrid(cfg);self.evidence=defaultdict(int)
        if cfg.get('competition_mode'):
            # Arena coordinates begin at the surveyed lower-left corner; the
            # local LiDAR map's default centred origin would clip the arena.
            self.grid.origin=0.
        self.kinds={};self.clear_evidence=defaultdict(int);self.swath_evidence=defaultdict(int);self.wall_exclusion_m=max(.10,cfg['margin_m']);self.latest_scan=None
        self.last_scan_received=None
        self.open_space=bool(cfg.get('open_space_mode'));self.last_hit={};self.hit_scans=defaultdict(int)
        self.arena_cells = None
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
            # A revolution can finish just after the most recent encoder update.
            if stamp > ekf.stamp + .10:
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
        self.last_plan=0.;self.tight_until=-math.inf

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
        if len(self.path) < 2:
            # Aim the forward scan at a frontier only when the footprint can turn there.
            bearing = math.atan2(self.goal[1]-current[1], self.goal[0]-current[0])
            speeds, state = self.align(pose, scan, bearing, measured_v, measured_w)
            self.follower.commit(*speeds, self.cfg)
            return speeds, 'SCAN_TOWARD_GOAL' if state == 'ALIGN' else 'NO_SAFE_PATH'
        left,right=self.follower.command(current,self.path,self.cfg,now,math.dist(current[:2],self.goal[:2]))
        # Slow down where cruise would not leave stopping room, instead of stopping
        # dead at an obstacle or tripping the virtual boundary.
        for scale in (1.,.75,.5,.3):
            l,r=left*scale,right*scale
            if self._inside_boundary(pose,current,l,r) and self._motion_clear(current,l,r,measured_v,measured_w):
                left,right=l,r
                break
        else:
            self.follower.commit(0.,0.,self.cfg);return (0.,0.),'BLOCKED'
        # Without this the follower never remembers its speed, so every call restarts
        # from zero and the rover crawls at ~0.012 m/s (accel * 50 ms) instead of cruise.
        self.follower.commit(left,right,self.cfg)
        return (left,right),'FOLLOW'

    def align(self,pose,scan,target_yaw,measured_v=0.,measured_w=0.):
        current=tuple(pose.state[:3]);error=math.atan2(math.sin(target_yaw-current[2]),math.cos(target_yaw-current[2]))
        if abs(error)<math.radians(8):return (0.,0.),'ALIGNED'
        effort=min(max(.06,.4*self.cfg['max_yaw_radps']*self.cfg['track_width_m']),abs(error)*self.cfg['track_width_m']/.80)
        left,right=(-effort,effort) if error>0 else (effort,-effort)
        if not self._motion_clear(current,left,right,measured_v,measured_w):
            return (0.,0.),'ALIGN_BLOCKED'
        return (left,right),'ALIGN'
