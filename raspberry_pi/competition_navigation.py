"""Arena-frame mapping/navigation driven by an external EKF pose estimate."""
import math
from collections import defaultdict
from dataclasses import replace
from ground_scan import classify_returns,crater_traversal_allowed
from footprint_navigation import FootprintGrid,ray_cells
from motion_control import SmoothFollower
from navigation import collision_free


class ArenaObstacleMapper:
    def __init__(self,cfg,grid=None):
        self.cfg=cfg;self.grid=grid or FootprintGrid(cfg);self.evidence=defaultdict(int)
        self.kinds={};self.clear_evidence=defaultdict(int);self.swath_evidence=defaultdict(int);self.wall_exclusion_m=max(.10,cfg['margin_m']);self.latest_scan=None
        self.last_scan_received=None
        if cfg.get('competition_mode'):
            # Rulebook start zone is known empty at run start; all other cells stay unknown.
            from arena_frame import rulebook_to_internal
            zone=cfg['arena_zones_rulebook']['start']
            _,ya=rulebook_to_internal(0.,zone['y_min'],cfg['arena_height_m'])
            _,yb=rulebook_to_internal(0.,zone['y_max'],cfg['arena_height_m'])
            x0,x1=zone['x_min'],zone['x_max'];y0,y1=sorted((ya,yb))
            for cy in range(max(0,self.grid.cell(0.,y0)[1]),min(self.grid.n,self.grid.cell(0.,y1)[1]+1)):
                for cx in range(max(0,self.grid.cell(x0,0.)[0]),min(self.grid.n,self.grid.cell(x1,0.)[0]+1)):
                    self.grid.free[cy,cx]=True
            self.grid.inflate()

    def update(self,ekf,scan):
        if scan.received==self.last_scan_received:return []
        self.last_scan_received=scan.received
        kept=[];world_returns=[]
        for i,point in enumerate(scan.points):
            stamp=scan.return_times[i] if len(scan.return_times)==len(scan.points) else scan.received
            try:pose=ekf.pose_at(stamp)
            except ValueError:continue
            x,y,yaw=pose;co,si=math.cos(yaw),math.sin(yaw)
            wx=x+co*point[0]-si*point[1];wy=y+si*point[0]+co*point[1]
            # Arena perimeter returns are never obstacles, landmarks, or free-space evidence.
            if not (0.<=wx<=self.cfg['arena_width_m'] and 0.<=wy<=self.cfg['arena_height_m']):continue
            if min(wx,wy,self.cfg['arena_width_m']-wx,self.cfg['arena_height_m']-wy)<self.wall_exclusion_m:continue
            kept.append(point);world_returns.append((wx,wy,point,pose))
        latest=tuple(ekf.state[:3]);co,si=math.cos(latest[2]),math.sin(latest[2])
        deskewed=tuple((co*(wx-latest[0])+si*(wy-latest[1]),-si*(wx-latest[0])+co*(wy-latest[1]))
                       for wx,wy,_,_ in world_returns)
        scan=replace(scan,points=deskewed,return_times=())
        if self.cfg['lidar_mode']=='pitched':
            classified=classify_returns(tuple(x[2] for x in world_returns),mount_height_m=self.cfg['assumed_samples']['lidar_mount_height_m'],
                nose_down_rad=math.radians(self.cfg['assumed_samples']['lidar_pitch_deg']))
            seen=set();confirmed_local=[]
            for item,(wx,wy,_,_) in zip(classified,world_returns):
                cx,cy=self.grid.cell(wx,wy);cell=(cx,cy);seen.add(cell)
                if not self.grid.inside(cell):continue
                if item.kind=='ground':
                    self.clear_evidence[cell]+=1
                    if self.clear_evidence[cell]>=3:self.grid.occupied[cy,cx]=False;self.grid.free[cy,cx]=True
                    self.evidence[(cell,'rock')]=0;self.evidence[(cell,'crater')]=0
                elif item.kind in ('rock','crater'):
                    self.clear_evidence[cell]=0
                    self.evidence[(cell,item.kind)]+=1
                    other='crater' if item.kind=='rock' else 'rock'
                    self.evidence[(cell,other)]=0
                    if self.evidence[(cell,item.kind)]>=3:
                        self.grid.occupied[cy,cx]=True;self.grid.free[cy,cx]=False;self.kinds[cell]=item.kind
                        confirmed_local.append((co*(wx-latest[0])+si*(wy-latest[1]),-si*(wx-latest[0])+co*(wy-latest[1])))
                else:
                    self.clear_evidence[cell]=0
                    self.evidence[(cell,'rock')]=0;self.evidence[(cell,'crater')]=0
            for key in list(self.clear_evidence):
                if key not in seen:self.clear_evidence[key]=0
            # A tilted planar LiDAR only returns ground along one line ahead; the
            # ground between the rover and that line is never "hit". A ground
            # return at some bearing means the tilted plane was unobstructed all
            # the way to that point, so mark the cells on that ray free after three
            # consecutive scans. Occupied cells are never cleared here.
            swath=set();start_cell=self.grid.cell(latest[0],latest[1])
            ground_returns=[(wx,wy) for item,(wx,wy,_,_) in zip(classified,world_returns) if item.kind=='ground']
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
            # The tilted LiDAR never sees beside or behind the rover, so the cells it
            # would sweep while pivoting would stay "unknown" and block every turn
            # (e.g. turning around at the dig site). The ground under and immediately
            # around the body is where it just drove: certify that disc as free unless
            # an obstacle is already recorded there.
            g=self.grid;rx,ry=latest[0],latest[1]
            reach=math.hypot(self.cfg['body_length_m']/2,self.cfg['body_width_m']/2)+1.5*g.res
            lo=g.cell(rx-reach,ry-reach);hi=g.cell(rx+reach,ry+reach)
            for cy in range(max(0,lo[1]),min(g.ny,hi[1]+1)):
                for cx in range(max(0,lo[0]),min(g.nx,hi[0]+1)):
                    px,py=g.world((cx,cy))
                    if math.hypot(px-rx,py-ry)<=reach and not g.occupied[cy,cx]:g.free[cy,cx]=True
            for key in list(self.evidence):
                if key[0] not in seen:self.evidence[key]=0
            self.grid.inflate()
            self.latest_scan=replace(scan,points=tuple(confirmed_local))
            return classified
        else:
            self.grid.update(latest,scan)
            self.latest_scan=scan
            return []

    def can_traverse_crater_zone(self):
        return crater_traversal_allowed(self.cfg['lidar_mode'])


class CompetitionNavigator:
    def __init__(self,cfg):
        self.cfg=cfg;self.mapper=ArenaObstacleMapper(cfg);self.follower=SmoothFollower();self.path=[];self.goal=None
        self.used_dig_cells=set()
        self.last_plan=0.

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

    def step(self,pose,scan,goal,now):
        self.mapper.update(pose,scan)
        new_goal=tuple(goal)
        if self.goal is not None and new_goal!=self.goal:self.path=[]
        self.goal=new_goal
        current=tuple(pose.state[:3]);x0,x1=current[0],self.goal[0]
        if self.cfg['lidar_mode']=='level' and min(x0,x1)<7.5 and max(x0,x1)>2.0:
            return (0.,0.),'CRATER_TRAVERSAL_BLOCKED'
        if not self.path or now-self.last_plan>=.5:
            self.path=self.mapper.grid.plan(current,self.goal[:2]);self.last_plan=now
        left,right=self.follower.command(current,self.path,self.cfg,now,math.dist(current[:2],self.goal[:2]))
        safe_scan=self.mapper.latest_scan
        if safe_scan is None or not collision_free(current,left,right,safe_scan,self.mapper.grid,self.cfg):
            self.follower.commit(0.,0.,self.cfg);return (0.,0.),'BLOCKED'
        # Without this the follower never remembers its speed, so every call restarts
        # from zero and the rover crawls at ~0.012 m/s (accel * 50 ms) instead of cruise.
        self.follower.commit(left,right,self.cfg)
        return (left,right),'FOLLOW' if self.path else 'NO_SAFE_PATH'

    def align(self,pose,scan,target_yaw):
        current=tuple(pose.state[:3]);error=math.atan2(math.sin(target_yaw-current[2]),math.cos(target_yaw-current[2]))
        if abs(error)<math.radians(8):return (0.,0.),'ALIGNED'
        effort=min(.06,abs(error)*self.cfg['track_width_m']/.30)
        left,right=(-effort,effort) if error>0 else (effort,-effort)
        safe=self.mapper.latest_scan
        if safe is None or not collision_free(current,left,right,safe,self.mapper.grid,self.cfg):return (0.,0.),'ALIGN_BLOCKED'
        return (left,right),'ALIGN'
