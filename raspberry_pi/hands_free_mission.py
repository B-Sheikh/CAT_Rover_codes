"""Absolute arena-frame mission sequencer and conservative link recovery policy."""
from dataclasses import dataclass
from arena_frame import rulebook_to_internal
import math


def wrap(a):return math.atan2(math.sin(a),math.cos(a))

TRAVEL_STD_LIMIT_M=2.5
DUMP_STD_LIMIT_M=.10


@dataclass(frozen=True)
class MissionStop:
    kind: str
    x_rulebook: float
    y_rulebook: float
    name: str=''
    yaw_clockwise_rad: float | None=None


def validate_stops(stops):
    awaiting_drop=False
    for stop in stops:
        if stop.kind not in ('waypoint','pickup','drop'):raise ValueError(f'Unknown mission stop kind: {stop.kind}')
        if stop.kind=='waypoint':continue
        if stop.kind=='pickup':
            if awaiting_drop:raise ValueError('Pickup must be followed by drop')
            awaiting_drop=True
        else:
            if not awaiting_drop:raise ValueError('Drop stops must alternate with pickup')
            awaiting_drop=False
    if awaiting_drop:raise ValueError('Mission cannot end with a pickup')
    return True


class HandsFreeMission:
    def __init__(self, stops, *, arena_height_m=5., run_limit_s=600., movement_deadline_s=300.):
        self.stops=tuple(stops);validate_stops(self.stops);self.height=arena_height_m
        self.run_limit=run_limit_s;self.move_deadline=movement_deadline_s
        self.index=0;self.started=None;self.declared=False;self.failed='';self.finished=False
        self.last_progress=None;self.moved=False;self.state='WAIT_DECLARATION'
        self.active_task_index=None

    def declare_start(self,now):
        if self.declared:raise RuntimeError('Mission already declared')
        self.declared=True;self.started=now;self.last_progress=now;self.state='TRAVEL'

    @property
    def goal_internal(self):
        if self.index>=len(self.stops):return None
        s=self.stops[self.index]
        from arena_frame import heading_rulebook_to_internal
        point=rulebook_to_internal(s.x_rulebook,s.y_rulebook,self.height)
        return (*point,heading_rulebook_to_internal(s.yaw_clockwise_rad)) if s.yaw_clockwise_rad is not None else point

    def tick(self,now,pose,*,pose_std_m,tag_fresh,lidar_mode,obstacle_clear,
             sequencer=None,scale_kg=None,scale_stable=False,stop=False):
        if stop:return self._fail('Stopped by judge/operator')
        if not self.declared:return self.state,(0.,0.,0,0)
        if now-self.started>=self.run_limit:
            if sequencer and sequencer.state.value in ('DUMP','EMPTY_VERIFICATION','RESET'):
                pass
            else:return self._fail('Competition timer expired')
        if not self.moved and now-self.started>self.move_deadline:return self._fail('Did not move before five-minute deadline')
        stop_data=self.stops[self.index] if self.index<len(self.stops) else None
        if stop_data is None:
            self.finished=True;self.state='COMPLETE';return self.state,(0.,0.,0,0)
        goal=self.goal_internal
        distance=math.hypot(pose[0]-goal[0],pose[1]-goal[1])
        uncertainty_limit=(DUMP_STD_LIMIT_M if stop_data.kind=='drop' and distance<1.0
                           else TRAVEL_STD_LIMIT_M)
        if pose_std_m>uncertainty_limit:
            return self._fail(f'Pose uncertainty exceeds {uncertainty_limit:.2f} m limit')
        if lidar_mode=='level' and min(pose[0],goal[0])<7.5 and max(pose[0],goal[0])>2.0:
            return self._fail('Crater traversal blocked in level LiDAR mode')
        if distance<.20 and not obstacle_clear:return self._fail('Mission stop is unknown, blocked, outside its zone, or already used')
        if distance<.20 and len(goal)>2 and abs(wrap(goal[2]-pose[2]))>math.radians(8):
            self.state='ALIGN';return self.state,(0.,0.,0,0)
        if distance<.20:
            if stop_data.kind=='waypoint':self.index+=1
            elif sequencer:
                self.state='EXCAVATION' if stop_data.kind=='pickup' else 'DUMP'
                if self.active_task_index!=self.index:
                    sequencer.begin('dig' if stop_data.kind=='pickup' else 'dump')
                    self.active_task_index=self.index
                state,cmd=sequencer.tick(now,self_check_ok=True,pose_std_m=pose_std_m,
                     cell_allowed=obstacle_clear,tags_fresh=tag_fresh,scale_kg=scale_kg,scale_stable=scale_stable,
                     timer_expired=(now-self.started>=self.run_limit and
                                    not (sequencer.state.value in ('DUMP','EMPTY_VERIFICATION','RESET'))))
                if sequencer.state.value=='FAULT':return self._fail(sequencer.failure)
                if sequencer.completed:self.index+=1;sequencer.completed=False;self.active_task_index=None
                return self.state,cmd
        self.state='TRAVEL';return self.state,(0.,0.,0,0)

    def note_motion(self,now,distance_m):
        if distance_m>.02:self.moved=True;self.last_progress=now

    def _fail(self,reason):
        self.failed=reason;self.state='FAULT';return self.state,(0.,0.,0,0)


class USBRecoveryPolicy:
    """Never re-arm silently; resume only an unchanged, explicitly safe state."""
    SAFE_STATES={'TRAVEL'}
    def __init__(self):self.state='CONNECTED';self.mission_state=None;self.mission_id=None
    def lost(self,mission_state,mission_id,*,pose_std_m,robot_stopped):
        self.state='STOP_RECONNECT'
        self.mission_state=mission_state;self.mission_id=mission_id
        self.safe=(robot_stopped and pose_std_m<=.10 and mission_state in self.SAFE_STATES)
        self.reason='';return 'STOP'
    def reconnected(self,mission_state,mission_id,*,operator_rearm=False):
        if not operator_rearm:
            self.state='FAILED';self.reason='Manual re-arm required after USB loss';return 'FAIL'
        if not self.safe or mission_state!=self.mission_state or mission_id!=self.mission_id:
            self.state='FAILED';self.reason='Mission state changed or cannot be proven safe';return 'FAIL'
        self.state='REARM_REQUIRED';return 'SAFE_TO_RESUME'
