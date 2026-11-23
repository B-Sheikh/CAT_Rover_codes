"""Gazebo Harmonic only: real simulated LiDAR + measured joint positions.

No hardware ports and no ground-truth pose input. Does not emulate ESP32 PI,
electrical faults or RC firmware; use physical bench tests for those.
"""
import math
import threading
import time
from lidar import convert_scan
from protocol import Telemetry


def joint_counts(message,counts_per_rev):
    joints={j.name.split('::')[-1]:j.axis1.position for j in message.joint}
    names=('fl_joint','rl_joint','fr_joint','rr_joint')
    if not all(n in joints and math.isfinite(joints[n]) for n in names):
        raise ValueError('Missing/nonfinite Gazebo wheel joints')
    return tuple(round(joints[n]*c/(2*math.pi))&0xffffffff for n,c in zip(names,counts_per_rev))


def scan_from_message(message,cfg,now):
    # Gazebo angles are CCW. The hardware scanner sign is deliberately unused.
    local=dict(cfg,lidar_angle_sign=1)
    raw=[]
    for i,distance in enumerate(message.ranges):
        if math.isfinite(distance) and message.range_min<=distance<message.range_max:
            raw.append((15,math.degrees(message.angle_min+i*message.angle_step),distance*1000))
    return convert_scan(raw,local,now-0.1)


class GazeboIO:
    def __init__(self,cfg):
        from gz.transport13 import Node
        from gz.msgs10.laserscan_pb2 import LaserScan
        from gz.msgs10.model_pb2 import Model
        from gz.msgs10.twist_pb2 import Twist
        from gz.msgs10.int32_v_pb2 import Int32_V
        self.cfg=cfg;self.Twist=Twist;self.node=Node();self.lock=threading.Lock()
        self.latest=None;self.scan=None;self.error=None
        self.mode=0;self.epoch=1;self.requested=0;self.rc=(1500,1500,1000,1000)
        self.rc_time=0;self.stop_seen=False;self.armed=False
        self.target=(0.,0.);self.command_time=0.;self.zero_seen=False
        self.pub=self.node.advertise('/cat/cmd_requested',Twist)
        if not self.pub:raise RuntimeError('Cannot advertise Gazebo command topic')
        for kind,topic,callback in ((LaserScan,'/cat/scan',self.on_scan),
                (Model,'/cat/joints',self.on_joints),(Int32_V,'/cat/rc',self.on_rc)):
            if not self.node.subscribe(kind,topic,callback):raise RuntimeError(f'Cannot subscribe {topic}')

    def on_rc(self,msg):
        values=tuple(msg.data)
        if len(values)!=4 or any(v<900 or v>2100 for v in values):return
        with self.lock:self.rc=values;self.rc_time=time.monotonic()

    def on_scan(self,msg):
        try:scan=scan_from_message(msg,self.cfg,time.monotonic())
        except Exception as exc:
            with self.lock:self.error=str(exc)
            return
        with self.lock:self.scan=scan

    def on_joints(self,msg):
        try:counts=joint_counts(msg,self.cfg['counts_per_rev'])
        except Exception as exc:
            with self.lock:self.error=str(exc)
            return
        now=time.monotonic();ms=(msg.header.stamp.sec*1000+msg.header.stamp.nsec//1000000)&0xffffffff
        with self.lock:
            old=self.mode;fault=0;requested=0
            neutral=abs(self.rc[0]-1500)<50 and abs(self.rc[1]-1500)<50
            if now-self.rc_time>.3 or self.rc[3]<1700:
                fault=2;self.armed=False;self.stop_seen=False
            elif self.rc[2]<1250:
                self.stop_seen=True;self.armed=False
            else:
                requested=1 if self.rc[2]<=1750 else self.requested
                if not self.armed and self.stop_seen and neutral:self.armed=True
                if not self.armed or (requested!=old and not neutral):requested=0
            self.mode=requested
            if old!=self.mode:
                self.epoch+=1;self.zero_seen=False;self.target=(0.,0.)
            self.latest=Telemetry(ms,self.epoch,self.mode,fault,counts,self.rc,now)

    def get(self):
        with self.lock:
            if self.error:raise RuntimeError(self.error)
            pkt=self.latest
            left=right=0.
            if pkt and time.monotonic()-pkt.received<.3 and not pkt.fault:
                if pkt.mode==2 and time.monotonic()-self.command_time<.3:left,right=self.target
                elif pkt.mode==1:
                    steer=self.stick(self.rc[0]);throttle=self.stick(self.rc[1])
                    left,right=throttle+steer,throttle-steer
                    scale=max(1,abs(left),abs(right));left=.15*left/scale;right=.15*right/scale
            self.publish(left,right)
            return pkt

    @staticmethod
    def stick(value):
        value-=1500
        return 0 if abs(value)<50 else max(-1,min(1,(value-math.copysign(50,value))/450))

    def get_scan(self):
        with self.lock:
            if self.error:raise RuntimeError(self.error)
            return self.scan

    def request_mode(self,pkt,mode):
        with self.lock:
            if mode not in (0,1,2):raise ValueError('Invalid mode')
            self.requested=mode;self.target=(0.,0.);self.publish(0,0)

    def send(self,pkt,left_mps=0,right_mps=0):
        with self.lock:
            if not all(math.isfinite(v) and abs(v)<=.3 for v in (left_mps,right_mps)):
                raise ValueError('Invalid simulated speed')
            if pkt.epoch!=self.epoch or self.mode!=2:return
            if not self.zero_seen:
                if left_mps or right_mps:return
                self.zero_seen=True
            self.target=(left_mps,right_mps);self.command_time=time.monotonic()
            self.publish(*self.target)

    def publish(self,left,right):
        message=self.Twist();message.linear.x=(left+right)/2
        message.angular.z=(right-left)/self.cfg['track_width_m']
        if not self.pub.publish(message):raise RuntimeError('Gazebo publish failed')

    def close(self):
        with self.lock:self.target=(0.,0.);self.publish(0,0)


class GazeboLidar:
    def __init__(self,io):self.io=io
    def get(self):return self.io.get_scan()
    def close(self):pass
