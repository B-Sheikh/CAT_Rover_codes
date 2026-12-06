"""Measured full turn between pickup and travel; no motor writes here."""
import math
from navigation import wrap,collision_free
from lidar_navigation import wheel_pwm

class FullRotation:
    def __init__(self):
        self.started=None;self.last_yaw=None;self.angle=0.;self.progress=0.
        self.origin=None;self.state='ROTATE_AFTER_PICKUP';self.complete=False

    def step(self,pose,scan,grid,cfg,now,measured_v=0.,measured_w=0.):
        if self.complete:return (0,0)
        if self.started is None:
            self.started=self.progress=now;self.origin=pose[:2];self.last_yaw=pose[2]
        self.angle+=wrap(pose[2]-self.last_yaw);self.last_yaw=pose[2]
        if self.angle<-.15:raise RuntimeError('Full rotation moved in the wrong direction')
        if math.dist(self.origin,pose[:2])>.10:raise RuntimeError('Full rotation drift exceeded 10 cm; inspect traction')
        if self.angle>=2*math.pi-1e-6:
            self.complete=True;self.state='ROTATION_COMPLETE';return (0,0)
        if now-self.started>30:raise RuntimeError('Full rotation timed out; rover stopped')
        # Entire circle must fit, not only the next small command.
        if not hasattr(grid,'pose_clear') or not all(grid.pose_clear((pose[0],pose[1],pose[2]+i*math.pi/36)) for i in range(73)):
            self.state='WAIT_ROTATION_CLEARANCE';self.progress=now;return (0,0)
        speed=max(cfg.get('navigation_min_pivot_pwm',0)*cfg['max_wheel_mps']/cfg['lidar_drive_max_pwm'],
                  cfg['max_yaw_radps']*cfg['track_width_m']/2*.75)
        speed=min(speed,cfg['max_wheel_mps'])
        if not collision_free(pose,-speed,speed,scan,grid,cfg,measured_v,measured_w):
            self.state='WAIT_ROTATION_CLEARANCE';self.progress=now;return (0,0)
        if abs(measured_w)>.03:self.progress=now
        if now-self.progress>5:raise RuntimeError('Full rotation made no heading progress; rover stopped')
        self.state='ROTATE_AFTER_PICKUP'
        return wheel_pwm(-speed,speed,cfg)


class PickupDeparture:
    """Checked short reverse, neutral settle, then a measured left revolution."""
    def __init__(self):
        self.rotation=FullRotation()
        self.origin=None;self.started=None;self.settle_since=None
        self.state='REVERSE_AFTER_PICKUP';self.reverse_distance=0.
        self.reverse_done=False

    @property
    def angle(self):return self.rotation.angle

    @property
    def complete(self):return self.rotation.complete

    def step(self,pose,scan,grid,cfg,now,measured_v=0.,measured_w=0.):
        if self.reverse_done:
            pwm=self.rotation.step(pose,scan,grid,cfg,now,measured_v,measured_w)
            self.state=self.rotation.state
            return pwm
        if self.origin is None:self.origin=pose;self.started=now
        x,y,yaw=self.origin;co,si=math.cos(yaw),math.sin(yaw)
        dx,dy=pose[0]-x,pose[1]-y
        self.reverse_distance=-(co*dx+si*dy)
        if abs(-si*dx+co*dy)>.04 or abs(wrap(pose[2]-yaw))>math.radians(5):
            raise RuntimeError('Pickup reverse deviated from its checked corridor; rover stopped')
        if self.reverse_distance>.15:
            raise RuntimeError('Pickup reverse exceeded 15 cm; rover stopped')
        if now-self.started>15:raise RuntimeError('Pickup reverse timed out; rear corridor may be blocked')
        target=cfg.get('post_pickup_reverse_m',.12)
        if self.reverse_distance>=target-.005 or self.settle_since is not None:
            if self.settle_since is None:self.settle_since=now
            self.state='SETTLE_BEFORE_ROTATION'
            if now-self.settle_since>=.5 and abs(measured_v)<=.01 and abs(measured_w)<=.03:
                if self.reverse_distance<.10:
                    self.settle_since=None
                else:self.reverse_done=True
            return (0,0)
        # Certify the whole remaining short rear corridor from measured origin,
        # retaining static obstacles and rejecting unknown cells.
        remaining=max(0.,target-self.reverse_distance)
        steps=max(1,math.ceil(remaining/(grid.res/2)))
        if not all(grid.pose_clear((pose[0]-remaining*co*i/steps,
                                    pose[1]-remaining*si*i/steps,yaw)) for i in range(steps+1)):
            self.state='WAIT_REVERSE_CLEARANCE';return (0,0)
        speed=min(.125,max(.08,remaining*1.2))
        if not collision_free(pose,-speed,-speed,scan,grid,cfg,measured_v,measured_w):
            self.state='WAIT_REVERSE_CLEARANCE';return (0,0)
        self.state='REVERSE_AFTER_PICKUP'
        return wheel_pwm(-speed,-speed,cfg)
