"""Timed dig/dump controller with scale verification and fail-closed transitions."""
from enum import Enum

TRAVEL_STD_LIMIT_M = 2.5
DUMP_STD_LIMIT_M = 0.10


class DigState(str,Enum):
    SELF_CHECK='SELF_CHECK';APPROACH='APPROACH';ALIGN='ALIGN';BUCKET_POSITIONING='BUCKET_POSITIONING'
    PENETRATION='PENETRATION';SCOOP='SCOOP';LOAD_VERIFICATION='LOAD_VERIFICATION';LIFT='LIFT'
    TRANSPORT='TRANSPORT';DUMP_POSITIONING='DUMP_POSITIONING';DUMP='DUMP';EMPTY_VERIFICATION='EMPTY_VERIFICATION'
    RESET='RESET';RECOVERY='RECOVERY';FAULT='FAULT'


class ExcavationSequencer:
    """One cycle. Timing values and load limits must be commissioned per rover."""
    def __init__(self, timings_s, *, load_min_kg, empty_max_kg, require_scale=True):
        required={s.value for s in DigState}
        if set(timings_s)-required:raise ValueError('Unknown actuator timing state')
        self.timing=timings_s;self.load_min=load_min_kg;self.empty_max=empty_max_kg
        self.require_scale=bool(require_scale)
        self.state=DigState.SELF_CHECK;self.entered=None;self.failure='';self.completed=False
        self.weight=0.;self.tare=0.;self.commands=(0,0,0,0);self.estimates={};self.operation='dig'

    def begin(self,operation):
        ready=(self.state==DigState.SELF_CHECK or
               (operation=='dump' and self.state==DigState.TRANSPORT and self.operation=='dig'))
        if operation not in ('dig','dump') or not ready:
            raise RuntimeError('Sequencer cannot begin a new task from its current state')
        self.operation=operation;self.completed=False;self.failure='';self.entered=None
        self.state=DigState.SELF_CHECK

    def _enter(self,state,now):
        self.state=DigState(state);self.entered=now

    def tick(self, now, *, self_check_ok, pose_std_m, cell_allowed, tags_fresh,
             scale_kg=None, scale_stable=False, timer_expired=False, stop=False):
        # A dump already underway may finish its empty-load check and reset;
        # no new digging, travel or actuator phase may start after the limit.
        if stop or (timer_expired and self.state not in
                    (DigState.DUMP,DigState.EMPTY_VERIFICATION,DigState.RESET)):
            self.commands=(0,0,0,0);return self.state,self.commands
        if self.entered is None:self.entered=now
        if self.state in (DigState.BUCKET_POSITIONING,DigState.PENETRATION,DigState.SCOOP,DigState.LIFT,DigState.DUMP):
            self.estimates[self.state.value]=now-self.entered
        if self.state==DigState.SELF_CHECK:
            if not self_check_ok:self._fault('Self check failed')
            elif pose_std_m>(TRAVEL_STD_LIMIT_M if self.operation=='dig' else DUMP_STD_LIMIT_M):
                self._fault('Pose uncertainty too high to begin dig cycle')
            elif self.require_scale and (scale_kg is None or not scale_stable):self._fault('HX711 reading unavailable or unstable')
            else:
                if self.operation=='dig':self.tare=0. if scale_kg is None else scale_kg
                self._enter(DigState.DUMP_POSITIONING if self.operation=='dump' else DigState.APPROACH,now)
        elif self.state==DigState.APPROACH:
            if not cell_allowed:self._fault('Excavation cell is blocked, unknown, or already used')
            else:self._timed(DigState.ALIGN,now)
        elif self.state==DigState.ALIGN:self._timed(DigState.BUCKET_POSITIONING,now)
        elif self.state==DigState.BUCKET_POSITIONING:self._timed(DigState.PENETRATION,now)
        elif self.state==DigState.PENETRATION:self._timed(DigState.SCOOP,now)
        elif self.state==DigState.SCOOP:self._timed(DigState.LOAD_VERIFICATION,now)
        elif self.state==DigState.LOAD_VERIFICATION:
            if not self.require_scale:self._enter(DigState.LIFT,now)
            elif scale_kg is None or not scale_stable:self._fault('Load cell unstable during verification')
            elif scale_kg-self.tare<self.load_min:self._enter(DigState.RECOVERY,now)
            else:self.weight=scale_kg-self.tare;self._enter(DigState.LIFT,now)
        elif self.state==DigState.LIFT:self._timed(DigState.TRANSPORT,now)
        elif self.state==DigState.TRANSPORT:
            if pose_std_m>TRAVEL_STD_LIMIT_M:self._fault('Localization uncertainty exceeds transport limit')
            else:self.completed=True
        elif self.state==DigState.DUMP_POSITIONING:
            if not tags_fresh:self._fault('Dump requires a fresh AprilTag pose')
            else:self._enter(DigState.DUMP,now)
        elif self.state==DigState.DUMP:self._timed(DigState.EMPTY_VERIFICATION,now,allow_expired=True)
        elif self.state==DigState.EMPTY_VERIFICATION:
            if not self.require_scale:self._enter(DigState.RESET,now)
            elif scale_kg is None or not scale_stable:self._fault('Empty load reading unstable')
            elif scale_kg-self.tare>self.empty_max:self._fault('HX711 did not verify empty bucket')
            else:self._enter(DigState.RESET,now)
        elif self.state==DigState.RESET:
            self._timed(DigState.SELF_CHECK,now);self.completed=True
        elif self.state==DigState.RECOVERY:self._fault('Timed recovery exhausted; skip this cell')
        self.commands=self._command_for(now)
        return self.state,self.commands

    def _timed(self,next_state,now,allow_expired=False):
        duration=self.timing.get(self.state.value)
        if duration is None:self._fault(f'Missing measured timing for {self.state.value}')
        elif now-self.entered>=duration:self._enter(next_state,now)

    def _command_for(self,now):
        if self.state in (DigState.BUCKET_POSITIONING,DigState.PENETRATION,DigState.SCOOP,DigState.LIFT,DigState.DUMP):
            direction=-1 if self.state in (DigState.PENETRATION,DigState.SCOOP,DigState.DUMP) else 1
            return (0,0,0,direction*120)
        return (0,0,0,0)

    def _fault(self,message):
        self.failure=message;self.state=DigState.FAULT;self.commands=(0,0,0,0)
