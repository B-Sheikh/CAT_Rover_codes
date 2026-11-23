"""Offline checkpoint mission, ideal LiDAR/actuation and 3% encoder scale error."""
from concurrent.futures import Future
import json
import math
from pathlib import Path
import tempfile
from checkpoint_drive import CheckpointMission
from odometry import Odometry
from protocol import Telemetry
from simulate import scene_scan


class ImmediateWorker:
    def submit(self,fn,*args):
        result=Future()
        try:result.set_result(fn(*args))
        except Exception as exc:result.set_exception(exc)
        return result
    def shutdown(self,**kwargs):pass


def run():
    cfg=json.loads(Path(__file__).with_name('config.example.json').read_text())
    cfg.update(lidar_angle_sign=1,operator_confirm_stations=False,mission_timeout_s=600,no_progress_timeout_s=60)
    obstacles=[(1.0,0.0,.20)];pose=(0.,0.,0.);counts=[0.]*4;dt=.05
    odom=Odometry(cfg);minimum=math.inf;max_pose_error=0.;corrections=[]
    with tempfile.TemporaryDirectory() as directory:
        mission=CheckpointMission(cfg,directory);mission.worker.shutdown();mission.worker=ImmediateWorker()
        mission.action('auto',0)
        try:
            for step in range(20000):
                now=step*dt
                pkt=Telemetry(step*50,1,2,0,tuple(round(n)&0xffffffff for n in counts),(1500,)*4,now)
                odom.update(pkt)
                scan=scene_scan(pose,cfg,now,obstacles)
                try:l,r=mission.tick(pkt,scan,odom,now)
                except RuntimeError as exc:
                    raise RuntimeError(f'{exc}; checkpoint={mission.number}, true={pose}, estimated={odom.pose}, time={now}') from exc
                if mission.checkpoint and mission.checkpoint['match']:
                    corrections.append(mission.checkpoint['match']['translation_correction_m'])
                max_pose_error=max(max_pose_error,math.dist(odom.pose[:2],pose[:2]))
                if mission.state=='COMPLETE':
                    return {'reached':True,'stations_reached':mission.index,'checkpoints':mission.number,
                        'simulated_seconds':now,'encoder_scale_error_percent':3,
                        'max_pose_error_m':max_pose_error,'max_checkpoint_correction_m':max(corrections,default=0),
                        'min_obstacle_surface_distance_from_center_m':minimum,
                        'assumptions':'Ideal 2D scans and instantaneous motion; not hardware validation.'}
                v,w=(l+r)/2,(r-l)/cfg['track_width_m'];x,y,a=pose
                pose=(x+v*math.cos(a+w*dt/2)*dt,y+v*math.sin(a+w*dt/2)*dt,a+w*dt)
                for i,speed in enumerate((l,l,r,r)):counts[i]+=speed*dt*1.03/odom.scale[i]
                for ox,oy,radius in obstacles:
                    clearance=math.hypot(pose[0]-ox,pose[1]-oy)-radius;minimum=min(minimum,clearance)
                    if clearance<math.hypot(cfg['body_length_m'],cfg['body_width_m'])/2:
                        raise AssertionError('Simulated body collision')
            raise AssertionError('Did not complete checkpoint mission')
        finally:mission.close()


if __name__=='__main__':print(json.dumps(run(),indent=2))
