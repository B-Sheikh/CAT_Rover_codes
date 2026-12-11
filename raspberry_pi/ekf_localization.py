"""Encoder and gyro EKF with one-second delayed-tag correction history."""
from collections import deque
import math


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def _inverse3(m):
    a,b,c=m[0];d,e,f=m[1];g,h,i=m[2]
    det=a*(e*i-f*h)-b*(d*i-f*g)+c*(d*h-e*g)
    if abs(det)<1e-15: raise ValueError('Singular pose covariance')
    return [[(e*i-f*h)/det,(c*h-b*i)/det,(b*f-c*e)/det],
            [(f*g-d*i)/det,(a*i-c*g)/det,(c*d-a*f)/det],
            [(d*h-e*g)/det,(b*g-a*h)/det,(a*e-b*d)/det]]


class EncoderGyroEKF:
    """State [x,y,yaw,gyro_bias]; all distances are metres, angles radians."""
    def __init__(self, *, wheel_diameter_m, counts_per_rev, track_width_m,
                 history_s=1.0, initial_pose=(0.,0.,0.), process_noise=(.002,.002,.00005,1e-6),
                 tag_gate=16.27):
        if wheel_diameter_m<=0 or counts_per_rev<=0 or track_width_m<=0:
            raise ValueError('Wheel calibration must be positive')
        self.wheel_m=math.pi*wheel_diameter_m/counts_per_rev
        self.track=track_width_m;self.history_s=history_s;self.q=process_noise;self.tag_gate=tag_gate
        self.state=[initial_pose[0],initial_pose[1],wrap(initial_pose[2]),0.]
        self.P=[[.25,0,0,0],[0,.25,0,0],[0,0,.25,0],[0,0,0,.05]]
        self.still=[];self.stamp=None;self.events=deque();self.rejected_tags=0;self.slip_m=0.
        self.slip_detected=False

    def calibrate_gyro_bias(self, rates, *, still):
        if not still: raise ValueError('Gyro bias calibration requires a stationary rover')
        values=[float(v) for v in rates]
        if len(values)<20 or any(not math.isfinite(v) for v in values):
            raise ValueError('Need at least 20 finite still gyro samples')
        mean=sum(values)/len(values)
        variance=sum((v-mean)**2 for v in values)/(len(values)-1)
        if variance>.01: raise ValueError('Rover moved during gyro bias calibration')
        self.state[3]=mean
        self.P[3][3]=max(variance/len(values),1e-8)
        return mean

    def predict_counts(self, stamp, left_delta, right_delta, gyro_rate_radps, *,
                       ekf_distance_m=None, slip_limit_m=.04):
        if not math.isfinite(stamp) or not math.isfinite(gyro_rate_radps):
            raise ValueError('Non-finite sensor timestamp or gyro sample')
        dl=left_delta*self.wheel_m;dr=right_delta*self.wheel_m
        ds=(dl+dr)/2; wheel_dyaw=(dr-dl)/self.track
        if self.stamp is None:
            self.stamp=stamp
            self.events.append((stamp,'anchor',(tuple(self.state),[r[:] for r in self.P])))
            return tuple(self.state)
        dt=stamp-self.stamp
        if not 0<dt<=.5: raise ValueError('Encoder/gyro sample gap outside 0..0.5 s')
        gyro_dyaw=(gyro_rate_radps-self.state[3])*dt
        dyaw=.5*(gyro_dyaw+wheel_dyaw)
        mid=self.state[2]+dyaw/2
        self.state[0]+=ds*math.cos(mid);self.state[1]+=ds*math.sin(mid)
        self.state[2]=wrap(self.state[2]+dyaw)
        self._propagate_covariance(ds,mid,dt)
        self.stamp=stamp
        self.slip_m=(abs(ds-ekf_distance_m) if ekf_distance_m is not None
                     else self.track*.5*abs(gyro_dyaw-wheel_dyaw))
        self.slip_detected=self.slip_m>slip_limit_m
        self.events.append((stamp,'predict',(ds,dyaw,dt,mid)))
        self._trim(stamp)
        return tuple(self.state)

    def _propagate_covariance(self, ds, mid, dt):
        f=[[1,0,-ds*math.sin(mid),0],[0,1,ds*math.cos(mid),0],
           [0,0,1,-dt],[0,0,0,1]]
        fp=[[sum(f[r][k]*self.P[k][c] for k in range(4)) for c in range(4)] for r in range(4)]
        p=[[sum(fp[r][k]*f[c][k] for k in range(4)) for c in range(4)] for r in range(4)]
        for i,q in enumerate(self.q):p[i][i]+=q*(abs(ds) if i<2 else max(dt,0.))
        self.P=p

    def initialize_from_tag(self, stamp, pose, std=(.05,.05,.04)):
        """Seed the pose from the FIRST tag fix. The start pose is random, so a
        gated correction against a guessed (0,0,0) start could never succeed.
        Only valid while the rover is still in the start zone, turning in place:
        yaw is shifted by the rotation since capture, position is taken as-is."""
        if len(pose)!=3 or len(std)!=3 or any(not math.isfinite(float(v)) for v in (*pose,*std)):
            raise ValueError('Tag pose and standard deviations must be three finite values')
        if any(v<=0 for v in std): raise ValueError('Tag uncertainties must be positive')
        if self.stamp is None or not self.events or stamp<self.events[0][0] or stamp>self.stamp:
            return False
        idx=max(i for i,e in enumerate(self.events) if e[0]<=stamp)
        yaw_then=self._state_at(idx)[0][2]
        turned=wrap(self.state[2]-yaw_then)
        self.state[0]=float(pose[0]);self.state[1]=float(pose[1]);self.state[2]=wrap(pose[2]+turned)
        bias_var=self.P[3][3]
        self.P=[[std[0]**2,0,0,0],[0,std[1]**2,0,0],[0,0,std[2]**2,0],[0,0,0,bias_var]]
        self.events=deque([(self.stamp,'anchor',(tuple(self.state),[r[:] for r in self.P]))])
        return True

    def correct_tag(self, stamp, pose, std=(.05,.05,.04)):
        if len(pose)!=3 or len(std)!=3 or any(not math.isfinite(float(v)) for v in (*pose,*std)):
            raise ValueError('Tag pose and standard deviations must be three finite values')
        if any(v<=0 for v in std): raise ValueError('Tag uncertainties must be positive')
        if not self.events or stamp<self.events[0][0] or stamp>self.stamp:
            self.rejected_tags+=1;return False
        states=list(self.events)
        # Apply at the first retained state at or after capture, so a floating
        # timestamp just below an exact sample does not move a future fix back
        # one entire EKF interval.
        idx=next((i for i,event in enumerate(states) if event[0]>=stamp),len(states)-1)
        x,p=self._state_at(idx)
        residual=[pose[0]-x[0],pose[1]-x[1],wrap(pose[2]-x[2])]
        innovation=[[p[r][c]+(std[r]**2 if r==c else 0) for c in range(3)] for r in range(3)]
        inv=_inverse3(innovation)
        mahal=sum(residual[r]*inv[r][c]*residual[c] for r in range(3) for c in range(3))
        if mahal>self.tag_gate:
            self.rejected_tags+=1;return False
        k=[[sum(p[r][c]*inv[c][j] for c in range(3)) for j in range(3)] for r in range(4)]
        for r in range(4): x[r]+=sum(k[r][c]*residual[c] for c in range(3))
        x[2]=wrap(x[2])
        old_p=p
        p=[[old_p[r][c]-sum(k[r][j]*old_p[j][c] for j in range(3)) for c in range(4)] for r in range(4)]
        # Rebuild forward from the corrected event. Later wheel/gyro increments replay.
        observation=(tuple(pose),tuple(std))
        prior=states[idx]
        base_prediction=(prior[2] if prior[1]=='predict' else
                         (prior[2][3] if prior[1]=='fix' and len(prior[2])>3 else None))
        rebuilt=[]
        for i,(t,kind,data) in enumerate(states):
            if i<idx: rebuilt.append((t,kind,data));continue
            if i==idx:
                rebuilt.append((t,'fix',(tuple(x),p,observation,base_prediction)));continue
            if kind=='predict':
                ds,dyaw,dt,mid=data;x[0]+=ds*math.cos(mid);x[1]+=ds*math.sin(mid);x[2]=wrap(x[2]+dyaw)
                self._propagate_local(p,ds,mid,dt)
                rebuilt.append((t,kind,data))
            elif kind=='fix' and len(data)>2:
                later_pose,later_std=data[2]
                base_prediction=data[3] if len(data)>3 else None
                if base_prediction is not None:
                    ds,dyaw,dt,mid=base_prediction
                    x[0]+=ds*math.cos(mid);x[1]+=ds*math.sin(mid);x[2]=wrap(x[2]+dyaw)
                    self._propagate_local(p,ds,mid,dt)
                updated=self._measurement_update(x,p,later_pose,later_std)
                if updated is not None:x,p=updated
                rebuilt.append((t,'fix',(tuple(x),[r[:] for r in p],data[2],base_prediction)))
        self.events=deque(rebuilt)
        self.state=x;self.P=p
        return True

    def _measurement_update(self,x,p,pose,std):
        residual=[pose[0]-x[0],pose[1]-x[1],wrap(pose[2]-x[2])]
        innovation=[[p[r][c]+(std[r]**2 if r==c else 0) for c in range(3)] for r in range(3)]
        inv=_inverse3(innovation)
        mahal=sum(residual[r]*inv[r][c]*residual[c] for r in range(3) for c in range(3))
        if mahal>self.tag_gate:return None
        k=[[sum(p[r][c]*inv[c][j] for c in range(3)) for j in range(3)] for r in range(4)]
        updated=list(x)
        for r in range(4):updated[r]+=sum(k[r][c]*residual[c] for c in range(3))
        updated[2]=wrap(updated[2]);old_p=p
        new_p=[[old_p[r][c]-sum(k[r][j]*old_p[j][c] for j in range(3)) for c in range(4)] for r in range(4)]
        return updated,new_p

    def _state_at(self,idx):
        x=list(self.state);p=[row[:] for row in self.P]
        # Stored events contain increments, so reconstruct from the oldest fixed anchor.
        x=[0.,0.,0.,0.];p=[[0.]*4 for _ in range(4)]
        first=self.events[0]
        if first[1] in ('anchor','fix'): x=list(first[2][0]);p=[r[:] for r in first[2][1]];start=1
        else: start=0
        for i,event in enumerate(self.events):
            if i>idx:break
            t,kind,data=event
            if kind=='fix':x=list(data[0]);p=[r[:] for r in data[1]]
            elif kind=='predict':
                ds,dyaw,dt,mid=data;x[0]+=ds*math.cos(mid);x[1]+=ds*math.sin(mid);x[2]=wrap(x[2]+dyaw)
                self._propagate_local(p,ds,mid,dt)
        return x,p

    def _propagate_local(self,p,ds,mid,dt):
        f=[[1,0,-ds*math.sin(mid),0],[0,1,ds*math.cos(mid),0],[0,0,1,-dt],[0,0,0,1]]
        fp=[[sum(f[r][k]*p[k][c] for k in range(4)) for c in range(4)] for r in range(4)]
        for r in range(4):
            for c in range(4):p[r][c]=sum(fp[r][k]*f[c][k] for k in range(4))
        for i,q in enumerate(self.q):p[i][i]+=q*(abs(ds) if i<2 else max(dt,0.))

    def _trim(self,now):
        cut=0
        while cut+1<len(self.events) and now-self.events[cut+1][0]>self.history_s:cut+=1
        if cut:
            x,p=self._state_at(cut)
            stamp=self.events[cut][0]
            self.events=deque([(stamp,'anchor',(tuple(x),[r[:] for r in p]))]+list(self.events)[cut+1:])

    @property
    def position_std(self): return math.sqrt(max(self.P[0][0],self.P[1][1],0.))

    def speed_scale(self):
        # Mission travel/drop gates own uncertainty policy; don't stop a tag-free trip here.
        return 1.

    def pose_at(self,stamp):
        if not self.events or stamp<self.events[0][0] or stamp>self.stamp:
            raise ValueError('Pose timestamp is outside retained EKF history')
        events=list(self.events);idx=max(i for i,e in enumerate(events) if e[0]<=stamp)
        return tuple(self._state_at(idx)[0][:3])
