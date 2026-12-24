"""Initial AprilTag lock, capture-time EKF correction and uncertainty policy."""
import math


class LocalizationManager:
    def __init__(self,ekf,*,lock_std_m=.10,slow_std_m=.10,stop_std_m=.25,lock_samples=5,lock_timeout_s=30.,start_zone=None):
        self.ekf=ekf;self.lock_std=lock_std_m;self.slow_std=slow_std_m;self.stop_std=stop_std_m
        self.lock_samples=lock_samples;self.lock_timeout=lock_timeout_s
        self.started=None;self.initialized=False;self.start_zone=start_zone;self.locked=False;self.stable=[];self.last_tag=None;self.failure='';self.last_lock_stamp=None

    def observe_tag(self,observation):
        if not self.initialized:
            x,y=observation['pose'][:2]
            if self.start_zone is not None:
                x0,x1,y0,y1=self.start_zone
                if not (x0 <= x <= x1 and y0 <= y <= y1):return False
            if not self.ekf.initialize_from_tag(observation['stamp'],observation['pose'],observation['std']):return False
            self.initialized=True
            # Initialization resets history to the latest prediction. Count the
            # accepted seed once instead of correcting against discarded history.
            self.last_tag=observation['stamp']
            self.last_lock_stamp=observation['stamp']
            self.stable=[observation['pose']]
            return True
        if self.locked and 'landmark' in observation:
            # Orientation only helps close up; distance and direction always do.
            ok=self.ekf.correct_landmark(observation['stamp'],observation['landmark'],
                                         observation['seen'],observation['landmark_std'])
            if observation['side_px']>=55 and observation['std'][2]<=.03:
                ok=self.ekf.correct_tag(observation['stamp'],observation['pose'],observation['std']) or ok
            if ok:self.last_tag=observation['stamp']
            return ok
        ok=self.ekf.correct_tag(observation['stamp'],observation['pose'],observation['std'])
        if ok:
            self.last_tag=observation['stamp']
            if observation['stamp']!=self.last_lock_stamp:
                self.last_lock_stamp=observation['stamp'];self.stable.append(observation['pose']);self.stable=self.stable[-self.lock_samples:]
            if len(self.stable)==self.lock_samples:
                first = self.stable[0]
                spread = max(math.dist(p[:2], first[:2]) for p in self.stable)
                yaw_spread = max(abs(math.remainder(p[2] - first[2], math.tau)) for p in self.stable)
                if spread < self.lock_std and yaw_spread < math.radians(12):
                    self.locked = True
        return ok

    def initial_lock(self,now,*,inside_start_zone,tag_seen):
        if self.started is None:self.started=now
        if not inside_start_zone:
            self.failure='Initial tag acquisition is allowed only in the starting zone';return (0.,0.),self.failure
        if self.locked and self.ekf.position_std<self.lock_std:return (0.,0.),'LOCKED'
        if now-self.started>self.lock_timeout:
            self.failure='AprilTag localization lock timed out';return (0.,0.),self.failure
        # Slow in-place search, explicitly limited to initial setup in start zone.
        return ((-.04,.04) if not tag_seen else (0.,0.)), 'SEARCH_TAGS'

    def drive_scale(self,now):
        if not self.locked:return 0.
        # No tag-age slowdown: the rover must keep full cruise speed between
        # start-zone tag fixes or two cycles will not fit in the 10 min prelim.
        return 1.

