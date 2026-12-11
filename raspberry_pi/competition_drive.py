"""Gated hands-free competition entry point for the dual ESP32 rover."""
import argparse
from contextlib import ExitStack
import json
import signal
import time
from datetime import datetime,timezone
from time import perf_counter_ns
from pathlib import Path

from apriltag_localizer import AprilTagLocalizer
from camera_capture import NewestCamera
from competition_runtime import CompetitionRuntime
from config import autonomy_ready,load_config
from dashboard import Dashboard
from dual_serial_link import DualSerialLink
from hands_free_mission import USBRecoveryPolicy
from lidar import Lidar


def _telemetry_record(packet):
    if packet is None:return None
    return {
        'controller_role':packet.controller_role,'esp32_ms':packet.ms,
        'encoder_source_role':2 if packet.controller_role==0 else packet.controller_role,
        'epoch':packet.epoch,'mode':packet.mode,'fault':packet.fault,
        'encoder_counts':packet.counts,'receiver_channels':packet.rc,
        'wheel_output_pwm':packet.wheel_output_pwm,
        'front_enable_bits':packet.front_enable_bits,
        'implements_enabled':packet.implements_enabled,
        'implements_armed':packet.implements_armed,
        'implement_limits':packet.implement_limits,
        'boom_output_pwm':packet.boom_output_pwm,
        'bucket_output_pwm':packet.bucket_output_pwm,
        'imu_yaw_rate_radps':getattr(packet,'imu_yaw_rate_radps',None),
        'imu_valid':getattr(packet,'imu_valid',None),
        'imu_age_ms':getattr(packet,'imu_age_ms',None),
        'hx711_raw':getattr(packet,'hx711_raw',None),
        'hx711_samples':getattr(packet,'hx711_samples',None),
        'hx711_noise_raw':getattr(packet,'hx711_noise_raw',None),
        'hx711_age_ms':getattr(packet,'hx711_age_ms',None),
        'hx711_valid':getattr(packet,'hx711_valid',None),
        'age_s':max(0.,time.monotonic()-packet.received),
    }


def _obstacle_record(runtime):
    if runtime is None:return []
    mapper=runtime.navigator.mapper
    grid=mapper.grid
    result=[]
    for (cx,cy),kind in mapper.kinds.items():
        if not grid.inside((cx,cy)):continue
        x,y=grid.world((cx,cy))
        result.append({'x_m':x,'y_m':y,'kind':kind})
    return result


def _log_row(now,state,output,runtime,link,lidar,frame,tags,*,error=None):
    wheel=link.latest if link and link.latest else None
    arm=link.previous[1] if link and link.previous else None
    pose=output.get('pose') if output else (tuple(runtime.ekf.state) if runtime else None)
    scan=lidar.latest if lidar else None
    pose_xy=pose[:2] if pose else None
    goal=None
    if runtime and runtime.mission.index<len(runtime.mission.stops):
        stop=runtime.mission.stops[runtime.mission.index]
        goal={'name':stop.name,'kind':stop.kind,'x_rulebook_m':stop.x_rulebook,
              'y_rulebook_m':stop.y_rulebook}
    transformed_scan=[]
    if scan and pose and len(pose)>=3:
        import math
        x,y,yaw=pose;co,si=math.cos(yaw),math.sin(yaw)
        transformed_scan=[(x+co*px-si*py,y+si*px+co*py) for px,py in scan.points]
    return {
        'time_monotonic_s':now,'time_utc':datetime.now(timezone.utc).isoformat(),
        'state':state,'error':error,'pose_arena_m_rad':pose,
        'pose_std_m':output.get('pose_std_m') if output else (runtime.ekf.position_std if runtime else None),
        'mission_index':runtime.mission.index if runtime else None,
        'mission_goal':goal,
        'wheel_command_mps':output.get('wheel_mps') if output else [0.,0.],
        'actuator_command':output.get('actuators') if output else [0,0],
        'telemetry':{'wheel':_telemetry_record(wheel),'excavator':_telemetry_record(arm)},
        'lidar':{'age_s':max(0.,now-scan.received) if scan else None,
                 'point_count':len(scan.points) if scan else 0,
                 'max_gap_deg':scan.max_gap_deg if scan else None,
                 'arena_returns_xy_m':transformed_scan},
        'obstacles_confirmed':_obstacle_record(runtime),
        'camera_age_s':max(0.,now-frame[0]) if frame else None,
        'camera_error':getattr(getattr(runtime,'tags',None),'error',None),
        'tag_observations':tags or [],
        'timings_ms':output.get('timings_ms',{}) if output else {},
    }


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config',default=str(Path(__file__).with_name('config.dual.example.json')))
    parser.add_argument('--log',default='competition_run.jsonl')
    args=parser.parse_args()
    cfg=load_config(args.config)
    if not cfg.get('competition_mode'):
        raise SystemExit('Competition mode is disabled in this configuration.')
    if not autonomy_ready(cfg):
        raise SystemExit('Competition start inhibited: confirm hardware and all measured calibration fields first.')
    samples=cfg['assumed_samples']
    if samples.get('camera_mount')!='fixed_rear':
        raise SystemExit('Competition launcher requires fixed_rear camera; pan-servo angle feedback is not integrated.')
    resolution=(samples.get('webcam_width_px'),samples.get('webcam_height_px'))
    if any(type(v) is not int or v<=0 for v in resolution):
        raise SystemExit('Set measured webcam_width_px and webcam_height_px before launch.')
    capture_latency=samples.get('camera_latency_s')
    if not isinstance(capture_latency,(int,float)) or capture_latency<0:
        raise SystemExit('Set camera_latency_s from the camera latency test before launch.')
    exposure=samples.get('camera_exposure')
    if not isinstance(exposure,(int,float)):
        raise SystemExit('Set a measured manual camera_exposure before launch.')
    calibration_path=samples.get('camera_calibration_path')
    if calibration_path in (None,'','MEASURE'):
        raise SystemExit('Set camera_calibration_path to the measured calibration file.')

    running=True
    def stop(*_):
        nonlocal running
        running=False
    signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop)
    camera=None;lidar=None;link=None;dashboard=None;runtime=None
    recovery=USBRecoveryPolicy()
    log_path=Path(args.log);log_path.parent.mkdir(parents=True,exist_ok=True)
    try:
        calibration=json.loads(Path(calibration_path).read_text(encoding='utf-8'))
        calibration['arena_height_m']=cfg['arena_height_m']
        tagger=AprilTagLocalizer(calibration,samples['tag_size_m'],samples['tag_map'],
             samples['camera_mount'],samples['camera_extrinsics'],max_range_m=samples['tag_max_range_m'])
        camera=NewestCamera(device=cfg['camera_device'],width=resolution[0],height=resolution[1],
             fps=samples.get('webcam_fps',30),calibration_path=calibration_path,
             autofocus=False,exposure=exposure,latency_s=capture_latency)
        lidar=Lidar(cfg)
        link=DualSerialLink(cfg['controller_port'],cfg['excavator_port'])
        runtime=CompetitionRuntime(cfg,tagger)
        dashboard=Dashboard(port=cfg.get('dashboard_port',8080),page_name='competition_dashboard.html',
                            allowed_commands={'start','stop'},image_provider=camera.get_jpeg)
        started=time.monotonic();last_camera_stamp=None;mode_requested=False;mission_declared=False
        start_requested=False
        last_wheel_ms=None
        last_log=started-1.;last_state=None
        with log_path.open('a',encoding='utf-8',buffering=1) as log:
            while running:
                now=time.monotonic();packet=link.get()
                if packet is None:
                    if now-started>5:raise RuntimeError('No telemetry from both ESP32 controllers')
                    time.sleep(.02);continue
                if not mode_requested:
                    link.request_competition_mode(packet);mode_requested=True
                wheel_board,arm=link.previous
                # link.latest combines role-1 IMU and role-2 encoder counts.
                wheels=link.latest
                if wheel_board.mode!=2 or arm.mode!=3:
                    if wheel_board.fault&4 or arm.fault&4:
                        raise RuntimeError('Firmware rejected AUTO/USB arming; check encoder calibration and controller setup')
                    if now-started>5:
                        raise RuntimeError('Timed out waiting for both ESP32 competition mode acknowledgements')
                    dashboard.publish({'state':'WAIT_CONTROLLER_MODE_ACK','pose':tuple(runtime.ekf.state),
                         'pose_std_m':runtime.ekf.position_std,'wheel_mps':(0.,0.),'actuators':(0,0)})
                    action=dashboard.poll()
                    if action=='start':start_requested=True
                    if action=='stop':
                        link.request_mode(packet,0);running=False
                    time.sleep(.01)
                    continue
                if wheels.ms==last_wheel_ms:
                    time.sleep(.002)
                    continue
                last_wheel_ms=wheels.ms
                frame=None;tags=[]
                action=dashboard.poll()
                stop_requested=action=='stop'
                if action=='stop':
                    running=False
                    output={'state':'OPERATOR_STOP','wheel_mps':(0.,0.),'actuators':(0,0),
                            'pose':tuple(runtime.ekf.state),'pose_std_m':runtime.ekf.position_std,'timings_ms':{}}
                elif (action=='start' or start_requested) and not mission_declared:
                    # The button is clicked only after the required spoken
                    # declaration. Pose and start-zone membership are then
                    # verified onboard from the approved marker map.
                    runtime.declare_hands_free(now);mission_declared=True;start_requested=False
                if stop_requested:
                    scan=None
                elif not mission_declared:
                    output={'state':'WAITING_FOR_START_BUTTON','wheel_mps':(0.,0.),'actuators':(0,0),
                            'pose':tuple(runtime.ekf.state),'pose_std_m':runtime.ekf.position_std,'timings_ms':{}}
                    scan=None
                else:
                    frame=camera.get();tag_started=perf_counter_ns()
                    if frame and frame[0]!=last_camera_stamp:
                        last_camera_stamp=frame[0]
                        tags=tagger.detect(frame[1],frame[0])
                    tag_ms=(perf_counter_ns()-tag_started)/1e6
                    lidar_started=perf_counter_ns()
                    scan=lidar.get()
                    lidar_read_ms=(perf_counter_ns()-lidar_started)/1e6
                    output=runtime.step(wheels,arm,scan,now=now,tag_observations=tags,
                                        inside_start_zone=True)
                    output['timings_ms']['tag_detection']=tag_ms
                    output['timings_ms']['lidar_fetch']=lidar_read_ms
                scan=lidar.latest
                goal=None
                if runtime.mission.index<len(runtime.mission.stops):
                    current_stop=runtime.mission.stops[runtime.mission.index]
                    goal={'name':current_stop.name,'kind':current_stop.kind,
                          'x_rulebook_m':current_stop.x_rulebook,'y_rulebook_m':current_stop.y_rulebook}
                dashboard.publish({'state':output['state'],'pose':output['pose'],
                     'pose_std_m':output['pose_std_m'],'wheel_mps':output['wheel_mps'],
                     'actuators':output['actuators'],'timings_ms':output['timings_ms'],
                     'mission_index':runtime.mission.index,'mission_goal':goal,
                     'telemetry':{'wheel':_telemetry_record(wheels),'excavator':_telemetry_record(arm)},
                     'lidar':{'age_s':max(0.,now-scan.received) if scan else None,
                              'point_count':len(scan.points) if scan else 0,
                              'max_gap_deg':scan.max_gap_deg if scan else None,
                              'points_xy_m':scan.points if scan else []},
                     'camera_age_s':max(0.,now-frame[0]) if frame else None,
                     'camera_error':camera.error,'lidar_error':str(lidar.error) if lidar.error else None,
                     'tag_observations':tags or []})
                left,right=output['wheel_mps'];boom,bucket=output['actuators']
                send_started=perf_counter_ns()
                link.send_competition(packet,left,right,boom,bucket)
                output['timings_ms']['usb_command_write']=(perf_counter_ns()-send_started)/1e6
                # Full diagnostic snapshot at 1 Hz; state transitions are also
                # recorded immediately so short faults cannot fall between ticks.
                if now-last_log>=1. or output['state']!=last_state:
                    row=_log_row(now,output['state'],output,runtime,link,lidar,frame,tags)
                    row['camera_error']=camera.error
                    log.write(json.dumps(row,allow_nan=False)+'\n');log.flush()
                    last_log=now;last_state=output['state']
                if output['state'].startswith('FAULT:') or output['state'] in ('FAULT','COMPLETE'):
                    running=False
                time.sleep(.01)
    except Exception as exc:
        mission_id='competition-'+str(int(time.monotonic()))
        mission_state=runtime.status if runtime is not None else 'STARTUP'
        pose_std=runtime.ekf.position_std if runtime is not None else float('inf')
        recovery.lost(mission_state,mission_id,pose_std_m=pose_std,robot_stopped=False)
        recovery.state='FAILED';recovery.reason='No reconnect or automatic re-arm after competition link/runtime failure'
        message=f'COMPETITION FAILURE: {exc}; stop requested to both controllers; no USB reconnect or automatic re-arm.'
        print(message,flush=True)
        if dashboard:
            dashboard.publish({'state':'FAULT_USB_OR_RUNTIME','error':message})
        with log_path.open('a',encoding='utf-8',buffering=1) as log:
            log.write(json.dumps({'time':time.monotonic(),'state':'FAULT_USB_OR_RUNTIME',
                                  'error':str(exc),'recovery':recovery.state,
                                  'automatic_rearm':False,
                                  'last_snapshot':_log_row(time.monotonic(),'FAULT_USB_OR_RUNTIME',None,
                                                           runtime,link,lidar,None,[],error=str(exc))},
                             allow_nan=False)+'\n')
        raise
    finally:
        # Close independently so a failed USB close cannot leak the camera or UI.
        for device in (link,lidar,camera,dashboard):
            if device:
                try:device.close()
                except Exception:pass


if __name__=='__main__':main()
