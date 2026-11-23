"""Run on Pi: python main.py --config config.json [--monitor]."""
import argparse
import json
import math
import signal
import time
from contextlib import ExitStack
from config import load_config
from lidar import Lidar, scan_usable
from navigation import Grid, follow, collision_free
from odometry import Odometry
from serial_link import SerialLink, controller_link
from stations import StationConfirmation


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config',default='config.json')
    parser.add_argument('--monitor',action='store_true',help='Always send zero AUTO speed')
    parser.add_argument('--log',default='mission.jsonl')
    args=parser.parse_args()
    cfg=load_config(args.config)
    if not args.monitor and not cfg['hardware_confirmed']:
        raise SystemExit('Calibrate and confirm config.json hardware_confirmed before AUTO use.')
    running=True
    def shutdown(*_):
        nonlocal running
        running=False
    signal.signal(signal.SIGINT,shutdown);signal.signal(signal.SIGTERM,shutdown)
    with ExitStack() as stack:
        link=controller_link(cfg, single_factory=SerialLink);stack.callback(link.close)
        lidar=Lidar(cfg);stack.callback(lidar.close)
        camera=None
        if cfg['camera']!='none':
            from camera import Camera
            camera=Camera(cfg);stack.callback(camera.close)
        log=stack.enter_context(open(args.log,'a',buffering=1))
        odom=Odometry(cfg);grid=Grid(cfg)
        last_scan=None;path=[];last_plan=0;last_print=0;last_ms=None
        epoch=None;entry_time=0;mission_start=None;progress_time=0
        progress_pose=(0.0,0.0);waypoint=0;completed=False
        started=time.monotonic()
        confirmations=StationConfirmation();station_waiting=False;last_loop=started
        print('Waiting for sensors. CH5 STOP, CH6 ARM, centered sticks, then CH5 AUTO.')
        try:
            while running:
                now=time.monotonic();pkt=link.get();scan=lidar.get()
                loop_dt=now-last_loop;last_loop=now
                if mission_start is not None and (station_waiting or (pkt and pkt.mode!=2)):
                    mission_start+=loop_dt
                if pkt is None:
                    if now-started>5:raise RuntimeError('No ESP32 telemetry')
                    time.sleep(0.05);continue
                if now-pkt.received>cfg['telemetry_max_age_s']:
                    raise RuntimeError('Stale ESP32 telemetry')
                if pkt.ms!=last_ms:
                    odom.update(pkt);last_ms=pkt.ms
                if camera and (camera.error or (camera.latest and now-camera.latest[0]>1.0)):
                    raise RuntimeError(f'Camera failed/stale: {camera.error}')
                usable=scan_usable(scan,cfg,now)
                if usable and scan.received!=last_scan:
                    grid.update(odom.pose,scan);last_scan=scan.received
                l=r=0.0;state='MONITOR' if args.monitor else 'WAIT_RC'
                if pkt.mode!=2:
                    epoch=None;path=[]
                    # Manual driving updates odometry. It does not advance mission waypoints.
                    progress_time=now;progress_pose=odom.pose[:2]
                elif epoch!=pkt.epoch:
                    epoch=pkt.epoch;entry_time=now;path=[];progress_time=now
                    progress_pose=odom.pose[:2];state='AUTO_ZERO_HANDSHAKE'
                elif now-entry_time<0.4:
                    state='AUTO_ZERO_HANDSHAKE'
                elif not args.monitor and not completed:
                    if not usable:raise RuntimeError('LiDAR stale, incomplete or insufficient returns')
                    if camera and (not camera.latest or now-camera.latest[0]>1.0):
                        raise RuntimeError('Camera not delivering fresh frames')
                    if pkt.fault:raise RuntimeError(f'ESP32 fault {pkt.fault}')
                    if mission_start is None:mission_start=now
                    if now-mission_start>cfg['mission_timeout_s']:
                        raise RuntimeError('Mission timeout; inspect/relocalize before restarting')
                    goal=cfg['waypoints'][waypoint]
                    distance=math.dist(odom.pose[:2],goal)
                    if distance<=cfg['goal_tolerance_m']:
                        is_last=waypoint==len(cfg['waypoints'])-1
                        red_ok=not cfg['require_red_at_goal'] or (
                            camera and camera.latest and now-camera.latest[0]<0.5
                            and 'red' in camera.latest[1]
                            and abs(camera.latest[1]['red']['bearing_rad'])<math.radians(20))
                        if not is_last or red_ok:
                            if cfg['operator_confirm_stations']:
                                if not station_waiting:
                                    confirmations.request(waypoint,cfg['waypoint_names'][waypoint])
                                    station_waiting=True
                                proceed=confirmations.poll(waypoint)
                            else:proceed=True
                            if not proceed:
                                state='STATION_WAIT';progress_time=now
                            else:
                                station_waiting=False
                                waypoint+=1;path=[];progress_time=now;mission_start=now
                                if waypoint==len(cfg['waypoints']):completed=True
                                state='COMPLETE' if completed else 'WAYPOINT_REACHED'
                        else:state='WAIT_RED_CONFIRMATION'
                    else:
                        if station_waiting:
                            # Manual repositioning during a station hold requires restarting the mission.
                            raise RuntimeError('Moved away from waiting station; restart from known origin')
                        if now-last_plan>0.3 or not path:
                            path=grid.plan(odom.pose,goal);last_plan=now
                        l,r=follow(odom.pose,path,cfg)
                        # Ramp speed down on final approach.
                        scale=min(1.0,distance/0.45);l*=scale;r*=scale
                        if not collision_free(odom.pose,l,r,scan,grid,cfg,odom.v):
                            l=r=0.0;state='BLOCKED'
                        else:state='FOLLOW' if path else 'NO_PATH'
                    if math.dist(odom.pose[:2],progress_pose)>0.10:
                        progress_pose=odom.pose[:2];progress_time=now
                    if not completed and now-progress_time>cfg['no_progress_timeout_s']:
                        raise RuntimeError('No translational progress; use MANUAL and inspect course')
                elif completed:state='COMPLETE'
                # Only this loop transmits. A stalled planner cannot be kept alive by a heartbeat thread.
                if pkt.mode==2:link.send(pkt,l,r)
                if now-last_print>0.5:
                    row={'t':now,'state':state,'station':cfg['waypoint_names'][min(waypoint,len(cfg['waypoints'])-1)],'mode':pkt.mode,'fault':pkt.fault,'rc':pkt.rc,
                         'pose':odom.pose,'counts':pkt.counts,'wheel_command_mps':[l,r],
                         'scan_ok':usable,'scan_points':len(scan.points) if scan else 0,
                         'camera':camera.latest[1] if camera and camera.latest else None}
                    line=json.dumps(row);print(line);log.write(line+'\n');last_print=now
                if completed:
                    link.send(pkt);print('Waypoints complete; select STOP before restarting.');break
                time.sleep(max(0,0.05-(time.monotonic()-now)))
        finally:
            # Stop before shutting down workers, including exception and SIGTERM paths.
            pkt=link.latest
            if pkt:
                try:link.send(pkt)
                except Exception:pass


if __name__=='__main__':
    main()
