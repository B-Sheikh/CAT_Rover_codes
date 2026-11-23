"""Stop, scan, save, plan, move briefly, register scans, repeat. No global SLAM."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
from datetime import datetime
import math
from pathlib import Path
import signal
import time
import json
from health import explain
from checkpoint_mapping import build_checkpoint
from config import load_config
from dashboard import Dashboard
from lidar import Lidar, scan_usable
from navigation import Grid, follow, collision_free, wrap
from odometry import Odometry
from protocol import delta32
from serial_link import SerialLink, controller_link


class CheckpointMission:
    STEP_M=0.10
    STEP_RAD=0.12
    STEP_SECONDS=1.0
    SETTLE_SECONDS=0.5

    def __init__(self,cfg,directory):
        self.cfg=cfg;self.directory=directory;self.grid=Grid(cfg)
        self.previous=None;self.path=[];self.checkpoint=None;self.map_view=None
        self.state='PAUSED';self.error='';self.index=0;self.number=0
        self.enabled=False;self.future=None;self.worker=ThreadPoolExecutor(max_workers=1)
        self.counts=None;self.still_since=None;self.started=None
        self.progress_time=None;self.progress_pose=(0,0);self.step_start=None
        self.step_counts=None;self.scan=None;self.processing_counts=None

    def fail(self,message):
        self.error=str(message);self.enabled=False;self.state='FAULT';self.path=[]
        self.discard()

    def discard(self):
        if self.future:self.future.cancel()
        self.future=None

    def action(self,action,now):
        if action in ('stop','manual'):
            self.enabled=False;self.discard();self.path=[]
            if not self.error:self.state='PAUSED'
        elif action=='auto' and not self.error and self.state!='COMPLETE':
            if self.enabled:return
            self.discard()
            self.enabled=True;self.state='SETTLE';self.still_since=now
            self.progress_time=now
        elif action=='continue' and self.state=='STATION' and self.enabled:
            self.index+=1
            if self.index==len(self.cfg['waypoints']):self.state='COMPLETE'
            else:
                self.state='SETTLE';self.started=now;self.progress_time=now
                self.still_since=now

    def tick(self,pkt,scan,odom,now,red_ok=True):
        changed=self.counts is not None and pkt.counts!=self.counts
        self.counts=pkt.counts
        if self.still_since is None or changed:self.still_since=now
        # A map cannot be safely resumed after unregistered manual movement.
        if pkt.mode!=2 or not self.enabled:
            if changed and self.previous:
                self.fail('Motion outside checkpoint AUTO; restart at the known origin before AUTO')
            if self.future:self.discard()
            if self.enabled and self.state not in ('COMPLETE','STATION'):
                self.state='WAIT_CONTROLLER_AUTO'
            self.started=None;self.progress_time=now
            return 0.0,0.0
        if self.error or self.state=='COMPLETE':return 0.0,0.0
        if pkt.fault:raise RuntimeError(f'ESP32 fault {pkt.fault}; use radio STOP and inspect')
        if not scan_usable(scan,self.cfg,now):raise RuntimeError('LiDAR stale or incomplete')
        if self.started is None:self.started=now
        if self.progress_time is None:self.progress_time=now
        if math.dist(odom.pose[:2],self.progress_pose)>0.08:
            self.progress_time=now;self.progress_pose=odom.pose[:2]
        if self.state=='STATION':
            self.started=now;self.progress_time=now
            return 0.0,0.0
        if now-self.started>self.cfg['mission_timeout_s']:raise RuntimeError('Station travel time limit')
        if now-self.progress_time>self.cfg['no_progress_timeout_s']:raise RuntimeError('No progress; inspect route')
        goal=self.cfg['waypoints'][self.index]
        if self.state in ('PAUSED','SETTLE','WAIT_CONTROLLER_AUTO'):
            self.state='SETTLE'
            if now-self.still_since>=self.SETTLE_SECONDS and scan.received>=self.still_since+self.SETTLE_SECONDS:
                self.scan=scan;self.processing_counts=pkt.counts
                self.number+=1;self.processing_started=now
                self.future=self.worker.submit(build_checkpoint,self.cfg,self.previous,scan,
                    odom.pose,self.grid,goal,self.directory,self.number)
                self.state='MATCH_AND_PLAN'
            return 0.0,0.0
        if self.state=='MATCH_AND_PLAN':
            if pkt.counts!=self.processing_counts:
                raise RuntimeError('Encoders changed during stopped scan processing')
            if now-self.processing_started>8:raise RuntimeError('Scan processing exceeded 8 seconds')
            if not self.future.done():return 0.0,0.0
            self.grid,pose,self.path,self.checkpoint=self.future.result();self.future=None
            odom.pose=pose;self.previous=(self.scan,pose)
            cells=self.grid.free.astype('uint8');cells[self.grid.occupied]=2
            self.map_view={'n':self.grid.n,'resolution':self.grid.res,'origin':self.grid.origin,'cells':cells.ravel().tolist()}
            if math.dist(pose[:2],goal)<=self.cfg['goal_tolerance_m']:
                if self.index==len(self.cfg['waypoints'])-1 and not red_ok:
                    self.state='SETTLE';self.still_since=now;return 0.0,0.0
                self.state='STATION'
                if not self.cfg['operator_confirm_stations']:self.action('continue',now)
                return 0.0,0.0
            if len(self.path)<2:raise RuntimeError('No known-clear path wide enough for the configured rover')
            self.step_start=(now,pose);self.step_counts=pkt.counts;self.state='MOVE'
            return 0.0,0.0
        if self.state=='MOVE':
            wheel_travel=max(abs(delta32(a,b))*s for a,b,s in zip(pkt.counts,self.step_counts,odom.scale))
            if (wheel_travel>=self.STEP_M or abs(wrap(odom.pose[2]-self.step_start[1][2]))>=self.STEP_RAD
                    or now-self.step_start[0]>=self.STEP_SECONDS):
                self.state='SETTLE';self.still_since=now;return 0.0,0.0
            l,r=follow(odom.pose,self.path,self.cfg)
            scale=min(1.0,math.dist(odom.pose[:2],goal)/0.45);l*=scale;r*=scale
            if not collision_free(odom.pose,l,r,scan,self.grid,self.cfg,odom.v):
                # Shorten a safe trajectory near path corners, never relax clearance.
                for factor in (0.5,0.25):
                    if collision_free(odom.pose,l*factor,r*factor,scan,self.grid,self.cfg,odom.v):
                        return l*factor,r*factor
                # Stop and observe again; the progress timeout bounds repeated vetoes.
                self.state='SETTLE';self.still_since=now;return 0.0,0.0
            return l,r
        return 0.0,0.0

    def close(self):
        self.discard();self.worker.shutdown(wait=True,cancel_futures=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config',default='config.json')
    parser.add_argument('--port',type=int,default=8080)
    parser.add_argument('--maps',default='maps')
    parser.add_argument('--gazebo',action='store_true',help='Gazebo transport only; opens no hardware ports')
    args=parser.parse_args();cfg=load_config(args.config)
    if not args.gazebo and any(cfg[k]=='SIMULATION_ONLY' for k in ('controller_port','lidar_port')):
        parser.error('Simulation config requires --gazebo; use measured hardware config for ESP32.')
    if args.gazebo and (cfg['camera']!='none' or cfg['require_red_at_goal']):
        parser.error('Gazebo adapter supports LiDAR navigation only; use camera none and require_red_at_goal false.')
    directory=Path(args.maps)/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    running=True
    def stop(*_):
        nonlocal running
        running=False
    signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop)
    with ExitStack() as stack:
        dashboard=Dashboard(args.port);stack.callback(dashboard.close)
        mission=CheckpointMission(cfg,directory);stack.callback(mission.close)
        try:
            if args.gazebo:
                from gazebo_io import GazeboIO
                link=GazeboIO(cfg)
            else:link=controller_link(cfg, single_factory=SerialLink)
            stack.callback(link.close)
            open_error=''
        except Exception as exc:
            link=None;open_error=f'Cannot open controller_port: {exc}. Fix config/permission/cable and restart application.'
        if args.gazebo:
            if link is None:raise RuntimeError(open_error)
            from gazebo_io import GazeboLidar
            lidar=GazeboLidar(link)
        else:lidar=Lidar(cfg)
        stack.callback(lidar.close)
        camera=None
        if cfg['camera']!='none' and not args.gazebo:
            from camera import Camera
            camera=Camera(cfg);stack.callback(camera.close)
        odom=Odometry(cfg);last_ms=None;epoch=None;entry=0
        requested=0;pending=0;last_request=0;last_publish=0;pkt=None
        notice='';lidar_error='';stationary_since=time.monotonic();last_counts=None
        directory.mkdir(parents=True,exist_ok=True)
        status_log=stack.enter_context(open(directory/'status.jsonl','a',encoding='utf-8',buffering=1))
        print(f'Dashboard: http://127.0.0.1:{args.port}; maps: {directory.resolve()}')
        print('Radio CH5 STOP, CH6 ARM, centered sticks; then CH5 high to permit dashboard selection.')
        try:
            while running:
                now=time.monotonic();l=r=0.0;scan=None;link_ok=False
                try:
                    if link is None:raise RuntimeError(open_error)
                    pkt=link.get()
                    if pkt is None or now-pkt.received>cfg['telemetry_max_age_s']:
                        raise RuntimeError('Waiting for fresh ESP32 telemetry')
                    link_ok=True
                    if last_counts!=pkt.counts:stationary_since=now;last_counts=pkt.counts
                except Exception as exc:
                    link_ok=False
                    # Startup without telemetry is not a localization failure yet.
                    if last_ms is not None:mission.fail(exc)
                    serial_error=str(exc)
                else:serial_error=''
                if link_ok and pkt.ms!=last_ms:
                    try:odom.update(pkt)
                    except Exception as exc:mission.fail(exc)
                    last_ms=pkt.ms
                action=dashboard.poll()
                if action:
                    if action=='reset':
                        if not link_ok or pkt.mode!=0 or now-stationary_since<1.0:
                            notice='Reset rejected: need fresh STOP telemetry and unchanged encoders for one second.'
                        else:
                            mission.close()
                            directory=Path(args.maps)/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
                            mission=CheckpointMission(cfg,directory);stack.callback(mission.close)
                            odom=Odometry(cfg);odom.update(pkt);last_ms=pkt.ms
                            requested=0;pending=0;epoch=None;notice='Origin reset by operator. New map; click AUTO only at known start.'
                    elif action=='auto' and (not cfg['hardware_confirmed'] or not link_ok):
                        notice='AUTO request rejected: confirm Pi hardware configuration and fresh controller telemetry. Manual remains available.'
                    else:
                        mission.action(action,now)
                        notice='AUTO remains latched: '+mission.error if action=='auto' and mission.error else ''
                        if action in ('stop','manual') or (action=='auto' and mission.enabled):
                            requested={'stop':0,'manual':1,'auto':2}[action];pending=requested
                if link_ok:
                    try:
                        if pending is not None and now-last_request>0.2:
                            link.request_mode(pkt,pending);last_request=now
                            # Request is retried until actual mode confirms it. Physical switches still win.
                        if pending is not None and pkt.mode==pending and pkt.received>last_request:
                            pending=None
                        if epoch!=pkt.epoch:
                            epoch=pkt.epoch;entry=now
                            if mission.enabled and mission.state not in ('STATION','COMPLETE'):
                                mission.discard();mission.state='SETTLE';mission.still_since=now
                        try:scan=lidar.get();lidar_error=''
                        except Exception as exc:
                            lidar_error=str(exc)
                            if mission.enabled and pkt.mode==2:raise
                        red_ok=not cfg['require_red_at_goal']
                        if camera:
                            latest=camera.latest
                            if mission.enabled and pkt.mode==2 and (camera.error or not latest or now-latest[0]>1):
                                raise RuntimeError('Camera unavailable/stale')
                            red_ok=red_ok or bool(latest and now-latest[0]<0.5 and 'red' in latest[1]
                                and abs(latest[1]['red']['bearing_rad'])<math.radians(20))
                        l,r=mission.tick(pkt,scan,odom,now,red_ok)
                        if now-entry<0.4 or requested!=2 or pending is not None:l=r=0.0
                        if pkt.mode==2:link.send(pkt,l,r)
                    except Exception as exc:
                        l=r=0.0
                        mission.fail(exc)
                        try:
                            if pkt.mode==2:link.send(pkt)
                        except Exception:pass
                if now-last_publish>0.25:
                    status={'backend':'GAZEBO (simulated radio, no physical hardware)' if args.gazebo else 'ESP32 USB',
                        'state':('KEYBOARD_USB' if pkt.mode==3 else 'MANUAL_RC') if link_ok and pkt.mode in (1,3) else mission.state,
                        'autonomous_state':mission.state,
                        'error':('AUTO inhibited: '+mission.error if mission.error and link_ok and pkt.mode==1 else mission.error) or serial_error,'notice':notice,
                        'mode_name':('STOP','MANUAL','AUTO','KEYBOARD')[pkt.mode] if pkt else None,
                        'mode_request':requested,'request_pending':pending is not None,
                        'telemetry_fresh':link_ok,'fault':pkt.fault if pkt else None,
                        'pose':odom.pose,'wheel_command_mps':[l,r],
                        'station':cfg['waypoint_names'][min(mission.index,len(cfg['waypoints'])-1)],
                        'checkpoint':mission.checkpoint,'path':mission.path,'map':mission.map_view,
                        'maps_directory':str(directory.resolve()),
                        'health':explain(cfg,pkt,scan,now,serial_error,lidar_error)}
                    dashboard.publish(status)
                    status_log.write(json.dumps({k:v for k,v in status.items() if k not in ('map','checkpoint','path')})+'\n')
                    last_publish=now
                time.sleep(max(0,0.05-(time.monotonic()-now)))
        finally:
            # Stop AUTO before waiting for workers. Manual is controlled by the physical radio.
            if pkt and link:
                try:link.send(pkt);link.request_mode(pkt,0)
                except Exception:pass


if __name__=='__main__':main()
