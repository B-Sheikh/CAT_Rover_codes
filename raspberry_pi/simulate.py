"""Deterministic ideal 2-D simulation; never opens a hardware port."""
import json
import math
from pathlib import Path
from lidar import convert_scan,scan_usable
from navigation import Grid,follow,collision_free


def scene_scan(pose,cfg,now,obstacles):
    x,y,a=pose;raw=[]
    # Enclosed, flat 5m x 5m room (-2..3 m on each axis), within A1M8 range.
    for degrees in range(360):
        angle=a+math.radians(degrees);dx,dy=math.cos(angle),math.sin(angle)
        distances=[]
        for bound in (-2.0,3.0):
            if abs(dx)>1e-9:
                t=(bound-x)/dx
                if t>0 and -2<=y+t*dy<=3:distances.append(t)
            if abs(dy)>1e-9:
                t=(bound-y)/dy
                if t>0 and -2<=x+t*dx<=3:distances.append(t)
        for ox,oy,radius in obstacles:
            vx,vy=x-ox,y-oy;b=vx*dx+vy*dy;disc=b*b-(vx*vx+vy*vy-radius*radius)
            if disc>=0:
                t=-b-math.sqrt(disc)
                if t>0:distances.append(t)
        distance=min(distances,default=6)
        raw.append((15,degrees,distance*1000))
    return convert_scan(raw,cfg,now)


def run(obstacles=((1.0,0.0,0.20),),steps=6000,goals=((2.0,0.0),(2.0,2.0),(0.0,2.0))):
    cfg=json.loads(Path(__file__).with_name('config.example.json').read_text())
    cfg['lidar_angle_sign']=1
    grid=Grid(cfg);pose=(0.0,0.0,0.0);station=0;goal=goals[station];dt=0.05
    min_clearance=math.inf;distance=0
    for step in range(steps):
        now=step*dt;scan=scene_scan(pose,cfg,now,obstacles)
        if not scan_usable(scan,cfg,now):raise AssertionError('Synthetic scan invalid')
        grid.update(pose,scan)
        if math.dist(pose[:2],goal)<=cfg['goal_tolerance_m']:
            station+=1
            if station==len(goals):
                return {'reached':True,'stations_reached':station,'seconds':now,'pose':pose,'min_clearance_m':min_clearance,'distance_m':distance}
            goal=goals[station]
        path=grid.plan(pose,goal);l,r=follow(pose,path,cfg)
        if not collision_free(pose,l,r,scan,grid,cfg):l=r=0
        v,w=(l+r)/2,(r-l)/cfg['track_width_m']
        x,y,a=pose;pose=(x+v*math.cos(a+w*dt/2)*dt,y+v*math.sin(a+w*dt/2)*dt,a+w*dt)
        distance+=abs(v)*dt
        for ox,oy,radius in obstacles:
            clearance=math.hypot(pose[0]-ox,pose[1]-oy)-radius
            min_clearance=min(min_clearance,clearance)
            if clearance<math.hypot(cfg['body_length_m'],cfg['body_width_m'])/2:
                raise AssertionError('Collision in simulation')
    return {'reached':False,'pose':pose,'min_clearance_m':min_clearance,'distance_m':distance}


if __name__=='__main__':
    result=run();print(json.dumps(result,indent=2));raise SystemExit(0 if result['reached'] else 1)
