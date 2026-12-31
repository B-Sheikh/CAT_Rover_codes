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
                 tag_gate=16.27, gyro_weight=.5):
        if wheel_diameter_m<=0 or counts_per_rev<=0 or track_width_m<=0:
            raise ValueError('Wheel calibration must be positive')
        self.wheel_m=math.pi*wheel_diameter_m/counts_per_rev
        # Skid-steer wheels slip sideways in turns; use a high gyro weight there.
        if not 0<=gyro_weight<=1: raise ValueError('Gyro weight must be 0..1')
        self.gyro_weight=gyro_weight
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
                       ekf_distance_m=None, slip_limit_m=.04, side_m=0.):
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
        gyro_dyaw = (gyro_rate_radps - self.state[3]) * dt
        prediction = ds, wheel_dyaw, gyro_rate_radps, dt, side_m
        self._apply_prediction(self.state, self.P, prediction)
        self.stamp = stamp
        self.slip_m = (abs(ds - ekf_distance_m) if ekf_distance_m is not None
                       else self.track * .5 * abs(gyro_dyaw - wheel_dyaw))
        self.slip_detected = self.slip_m > slip_limit_m
        self.events.append((stamp, 'predict', prediction))
        self._trim(stamp)
        return tuple(self.state)

    def _apply_prediction(self, state, covariance, prediction):
        ds, wheel_yaw, gyro_rate, dt, side = prediction
        dyaw = (1 - self.gyro_weight) * wheel_yaw + self.gyro_weight * (gyro_rate - state[3]) * dt
        midpoint = state[2] + dyaw / 2
        # Turning on the spot, and a push, also move the rover sideways (left positive).
        state[0] += ds * math.cos(midpoint) - side * math.sin(midpoint)
        state[1] += ds * math.sin(midpoint) + side * math.cos(midpoint)
        state[2] = wrap(state[2] + dyaw)
        self._propagate_local(covariance, ds, midpoint, dt)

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

    def moved_unseen(self, forward, left, turn, *, std=(.05, .05, .03)):
        """Carry the pose over a gap whose total motion was measured afterwards."""
        x, y, yaw, bias = self.state
        co, si = math.cos(yaw), math.sin(yaw)
        self.state = [x + co*forward - si*left, y + si*forward + co*left, wrap(yaw + turn), bias]
        for i, value in enumerate(std):
            self.P[i][i] += value**2
        self.events = deque([(self.stamp, 'anchor', (tuple(self.state), [r[:] for r in self.P]))])

    def correct_tag(self, stamp, pose, std=(.05,.05,.04)):
        if len(pose)!=3 or len(std)!=3 or any(not math.isfinite(float(v)) for v in (*pose,*std)):
            raise ValueError('Tag pose and standard deviations must be three finite values')
        if any(v<=0 for v in std): raise ValueError('Tag uncertainties must be positive')
        return self._correct(stamp, tuple(pose), tuple(std))

    def correct_landmark(self, stamp, landmark, seen, std):
        """Fuse a tag centre: known (x,y) and where it was seen, (forward,left).

        Unlike a small tag's orientation, its distance and direction stay
        accurate at range. std is (distance_m, bearing_rad)."""
        values = (*landmark, *seen, *std)
        if len(values) != 6 or any(not math.isfinite(float(v)) for v in values) or min(std) <= 0:
            raise ValueError('Landmark observation must be finite with positive uncertainty')
        return self._correct(stamp, (tuple(landmark), tuple(seen)), tuple(std))

    def correct_scan(self, stamp, pose, noise, anchor):
        """Fuse a pose measured against the static LiDAR map.

        noise is the 3x3 scan-matching covariance. anchor is the (position, yaw)
        variance of the map itself: matching the same landmarks again can never
        make the pose more certain than they were when placed."""
        rows = tuple(tuple(float(v) + (anchor[0] if r == c < 2 else anchor[1] if r == c else 0.)
                           for c, v in enumerate(row)) for r, row in enumerate(noise))
        values = (*pose, *anchor, *(v for row in rows for v in row))
        if len(pose) != 3 or len(rows) != 3 or any(not math.isfinite(v) for v in values):
            raise ValueError('Scan fix must be finite')
        return self._correct(stamp, tuple(pose), (*rows, tuple(anchor)))

    def _correct(self, stamp, pose, std):
        if not self.events or stamp<self.events[0][0] or stamp>self.stamp:
            self.rejected_tags+=1;return False
        states=list(self.events)
        # Apply at the first retained state at or after capture, so a floating
        # timestamp just below an exact sample does not move a future fix back
        # one entire EKF interval.
        idx=next((i for i,event in enumerate(states) if event[0]>=stamp),len(states)-1)
        x, p = self._state_at(idx)
        updated = self._measurement_update(x, p, pose, std)
        if updated is None:
            self.rejected_tags += 1
            return False
        x, p = updated
        stamp, kind, prior = states[idx]
        prediction = prior if kind == 'predict' else prior[3] if kind == 'fix' else None
        fixes = prior[2] if kind == 'fix' else ()
        fixes += ((tuple(pose), tuple(std)),)
        rebuilt = states[:idx]
        rebuilt.append((stamp, 'fix', (tuple(x), [row[:] for row in p], fixes, prediction)))
        # Replay raw motion so corrections to yaw and gyro bias also correct
        # the direction of the distance travelled since the image was captured.
        for stamp, kind, data in states[idx+1:]:
            if kind == 'predict':
                self._apply_prediction(x, p, data)
                rebuilt.append((stamp, kind, data))
            elif kind == 'fix':
                fixes, prediction = data[2:]
                if prediction is not None:
                    self._apply_prediction(x, p, prediction)
                for later_pose, later_std in fixes:
                    updated = self._measurement_update(x, p, later_pose, later_std)
                    if updated is not None:
                        x, p = updated
                rebuilt.append((stamp, kind, (tuple(x), [row[:] for row in p], fixes, prediction)))
        self.events = deque(rebuilt)
        self.state, self.P = x, p
        return True

    def _landmark_update(self, x, p, observation, std):
        (lx, ly), (fx, fy) = observation
        dx, dy = lx - x[0], ly - x[1]
        distance = math.hypot(dx, dy)
        if distance < .2:
            return None
        residual = [math.hypot(fx, fy) - distance,
                    wrap(math.atan2(fy, fx) - (math.atan2(dy, dx) - x[2]))]
        h = [[-dx/distance, -dy/distance, 0., 0.], [dy/distance**2, -dx/distance**2, -1., 0.]]
        ph = [[sum(p[r][k]*row[k] for k in range(4)) for row in h] for r in range(4)]
        s = [[sum(h[a][k]*ph[k][b] for k in range(4)) + (std[a]**2 if a == b else 0.) for b in range(2)]
             for a in range(2)]
        det = s[0][0]*s[1][1] - s[0][1]*s[1][0]
        inv = [[s[1][1]/det, -s[0][1]/det], [-s[1][0]/det, s[0][0]/det]]
        if sum(residual[a]*inv[a][b]*residual[b] for a in range(2) for b in range(2)) > 13.82:
            return None
        gain = [[sum(ph[r][a]*inv[a][b] for a in range(2)) for b in range(2)] for r in range(4)]
        updated = [x[r] + sum(gain[r][b]*residual[b] for b in range(2)) for r in range(4)]
        updated[2] = wrap(updated[2])
        return updated, [[p[r][c] - sum(gain[r][b]*ph[c][b] for b in range(2)) for c in range(4)] for r in range(4)]

    def _measurement_update(self,x,p,pose,std):
        if len(std)==2:return self._landmark_update(x,p,pose,std)
        residual=[pose[0]-x[0],pose[1]-x[1],wrap(pose[2]-x[2])]
        scan=len(std)==4
        innovation=[[p[r][c]+(std[r][c] if scan else std[r]**2 if r==c else 0) for c in range(3)] for r in range(3)]
        inv=_inverse3(innovation)
        mahal=sum(residual[r]*inv[r][c]*residual[c] for r in range(3) for c in range(3))
        if mahal>self.tag_gate:return None
        k=[[sum(p[r][c]*inv[c][j] for c in range(3)) for j in range(3)] for r in range(4)]
        updated=list(x)
        for r in range(4):updated[r]+=sum(k[r][c]*residual[c] for c in range(3))
        updated[2]=wrap(updated[2]);old_p=p
        new_p=[[old_p[r][c]-sum(k[r][j]*old_p[j][c] for j in range(3)) for c in range(4)] for r in range(4)]
        if scan:
            for i,floor in enumerate((std[3][0],std[3][0],std[3][1])):
                new_p[i][i]+=max(0.,min(old_p[i][i],floor)-new_p[i][i])
        return updated,new_p

    def _state_at(self, idx):
        # Begin at the newest fixed event at or before the requested prediction.
        events = list(self.events)
        anchor = next(i for i in range(idx, -1, -1) if events[i][1] in ('anchor', 'fix'))
        state, covariance = events[anchor][2][:2]
        x, p = list(state), [row[:] for row in covariance]
        for _, _, prediction in events[anchor+1:idx+1]:
            self._apply_prediction(x, p, prediction)
        return x, p

    def _propagate_local(self,p,ds,mid,dt):
        f=[[1,0,-ds*math.sin(mid),0],[0,1,ds*math.cos(mid),0],[0,0,1,-dt*self.gyro_weight],[0,0,0,1]]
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

    def trajectory(self):
        """Every retained time and pose, replayed once, for undoing scan motion."""
        times, poses = [], []
        x = p = None
        for stamp, kind, data in self.events:
            if kind == 'predict':
                self._apply_prediction(x, p, data)
            else:
                x, p = list(data[0]), [row[:] for row in data[1]]
            times.append(stamp)
            poses.append(tuple(x[:3]))
        return times, poses

    def snapshot_at(self, stamp):
        """Exact retained time at or before stamp, with its pose and 3x3 covariance."""
        index = max((i for i, event in enumerate(self.events) if event[0] <= stamp), default=0)
        x, p = self._state_at(index)
        return self.events[index][0], tuple(x[:3]), [row[:3] for row in p[:3]]
