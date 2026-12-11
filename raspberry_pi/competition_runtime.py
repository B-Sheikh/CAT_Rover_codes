"""Hardware-facing competition fusion loop; the sample profile is gated off."""
import math,time
from clock_sync import ClockOffset
from config import autonomy_ready
from ekf_localization import EncoderGyroEKF
from excavation_sequencer import ExcavationSequencer
from hands_free_mission import HandsFreeMission,MissionStop,TRAVEL_STD_LIMIT_M
from localization_manager import LocalizationManager
from protocol import delta32
from competition_navigation import CompetitionNavigator


class ImmediateRuntimeFault(RuntimeError):
    """Sensor/mission conditions that cannot safely recover by waiting."""


class CompetitionRuntime:
    def __init__(self,cfg,tag_localizer,*,clock=time.monotonic):
        if not cfg.get('competition_mode') or not autonomy_ready(cfg):
            raise RuntimeError('Competition runtime inhibited: hardware/measurement gate is not confirmed or LiDAR is level')
        self.cfg=cfg;self.clock=clock;self.tags=tag_localizer
        self.slip_limit_m=cfg['assumed_samples'].get('slip_threshold_m',.04)
        self.ekf=EncoderGyroEKF(wheel_diameter_m=cfg['wheel_diameter_m'][0],
            counts_per_rev=cfg['counts_per_rev'][0],track_width_m=cfg['track_width_m'])
        from arena_frame import rulebook_to_internal
        zone=cfg['arena_zones_rulebook']['start']
        _,y_top=rulebook_to_internal(0.,zone['y_min'],cfg['arena_height_m'])
        _,y_bot=rulebook_to_internal(0.,zone['y_max'],cfg['arena_height_m'])
        self.localization=LocalizationManager(self.ekf,start_zone=(zone['x_min'],zone['x_max'],min(y_top,y_bot),max(y_top,y_bot)))
        samples=cfg['assumed_samples'];stops=[MissionStop(s['kind'],s['x'],s['y'],s.get('name',''),s.get('heading_cw_rad'))
                                                    for s in samples['mission_stops_rulebook']]
        tag_range=samples.get('tag_max_range_m')
        reacquisition=samples.get('tag_reacquisition_waypoint_rulebook',[1.5,2.4])
        if isinstance(tag_range,(int,float)) and 0<tag_range<3.5:
            expanded=[]
            for stop in stops:
                if stop.kind=='drop' and (not expanded or expanded[-1].kind!='waypoint'):
                    expanded.append(MissionStop('waypoint',float(reacquisition[0]),float(reacquisition[1]),
                                                 'AprilTag reacquisition'))
                expanded.append(stop)
            stops=expanded
        self.mission=HandsFreeMission(stops,arena_height_m=cfg['arena_height_m'],
            run_limit_s=cfg['competition_run_limit_s'],movement_deadline_s=300.)
        self.dig=ExcavationSequencer(samples['actuator_times_s'],load_min_kg=samples['load_min_kg'],
                                     empty_max_kg=samples['empty_max_kg'],
                                     require_scale=samples.get('require_hx711',True))
        self.navigator=CompetitionNavigator(cfg);self.clock_offset=ClockOffset();self.previous_counts=None
        self.last_telemetry_time=None;self.stage_ms={};self.last_log=0.;self.status='WAIT_INITIAL_TAG_LOCK'
        self.previous_pose=None;self.encoder_travel_m=0.
        self.gyro_bias_samples=[];self.gyro_bias_ready=False
        self.tag_search_phase=None;self.tag_search_return_yaw=None;self.tag_search_started=None
        self.drop_tag_valid_until=0.
        self.bad_loops=0

    def declare_hands_free(self,now=None):
        """Call only at the externally announced hands-free handover."""
        self.mission.declare_start(self.clock() if now is None else now)

    def _pose_update(self,wheel,now):
        if (wheel is None or not wheel.imu_valid or wheel.imu_yaw_rate_radps is None
                or wheel.imu_age_ms is None or wheel.imu_age_ms>50):
            raise RuntimeError('Fresh IMU telemetry is required')
        self.clock_offset.observe_arrival(wheel.ms,wheel.received)
        stamp=self.clock_offset.to_pi_time(wheel.ms)
        if self.previous_counts is None:
            self.previous_counts=wheel.counts;self.last_telemetry_time=stamp;self.previous_esp_ms=wheel.ms
            if abs(wheel.imu_yaw_rate_radps)<.05:self.gyro_bias_samples.append(wheel.imu_yaw_rate_radps)
            self.ekf.predict_counts(stamp,0,0,wheel.imu_yaw_rate_radps);return
        delta=[delta32(n,o) for n,o in zip(wheel.counts,self.previous_counts)]
        sample_dt=delta32(wheel.ms,self.previous_esp_ms)/1000.
        if not 0<sample_dt<=.5:raise ImmediateRuntimeFault('Wheel telemetry clock gap exceeds 0.5 s or is invalid')
        stamp=max(stamp,self.last_telemetry_time+sample_dt)
        self.previous_esp_ms=wheel.ms
        self.previous_counts=wheel.counts
        left=(delta[0]+delta[1])/2;right=(delta[2]+delta[3])/2
        if not self.gyro_bias_ready:
            if abs(left)>0 or abs(right)>0 or abs(wheel.imu_yaw_rate_radps)>=.05:
                self.gyro_bias_samples.clear()
            else:
                self.gyro_bias_samples.append(wheel.imu_yaw_rate_radps)
                if len(self.gyro_bias_samples)>=20:
                    self.ekf.calibrate_gyro_bias(self.gyro_bias_samples[-20:],still=True)
                    self.gyro_bias_ready=True
        self.encoder_travel_m+=abs((left+right)/2)*self.ekf.wheel_m
        self.ekf.predict_counts(stamp,left,right,wheel.imu_yaw_rate_radps,
                                slip_limit_m=self.slip_limit_m)
        if self.ekf.slip_detected:
            raise ImmediateRuntimeFault(f'Wheel/gyro slip estimate {self.ekf.slip_m:.3f} m exceeds limit')
        self.last_telemetry_time=stamp

    def step(self,wheel,excavator,scan,*,now=None,tag_observations=(),inside_start_zone=False):
        started=self.clock() if now is None else now;self.stage_ms={};stage=time.perf_counter_ns()
        try:
            if wheel is None:raise RuntimeError('Wheel telemetry unavailable')
            wheel_age=started-wheel.received
            if not math.isfinite(wheel_age) or not -.05<=wheel_age<=.20:
                raise ImmediateRuntimeFault('Wheel telemetry timestamp is stale or in the future')
            previous_travel=self.encoder_travel_m
            self._pose_update(wheel,started)
            if not self.gyro_bias_ready:
                return self._success(self._stop('CALIBRATING_STATIONARY_GYRO_BIAS'))
            for obs in tag_observations:self.localization.observe_tag(obs)
            self.stage_ms['fusion']=(time.perf_counter_ns()-stage)/1e6
            if not self.localization.locked:
                wheels,self.status=self.localization.initial_lock(started,inside_start_zone=inside_start_zone,tag_seen=bool(tag_observations))
                return self._success({'state':self.status,'wheel_mps':wheels,'actuators':(0,0),'pose':tuple(self.ekf.state),
                        'pose_std_m':self.ekf.position_std,'timings_ms':dict(self.stage_ms)})
            if not self.mission.declared:return self._success(self._stop('WAIT_HANDS_FREE_DECLARATION'))
            if scan is None:
                return self._success(self._stop('STALE_LIDAR'))
            scan_age=started-scan.received
            if not math.isfinite(scan_age) or not 0.<=scan_age<=self.cfg['lidar_max_age_s']:
                return self._success(self._stop('STALE_OR_FUTURE_LIDAR'))
            mission_started=time.perf_counter_ns();goal=self.mission.goal_internal
            index_before=self.mission.index
            stop_before=(self.mission.stops[index_before]
                         if index_before<len(self.mission.stops) else None)
            # A fixed rear camera cannot see start-zone tags while returning.
            # Stop within the measured tag range, turn to view them, then return
            # to the route heading before permitting the dump sequence.
            if (stop_before and stop_before.kind=='drop'
                    and self.cfg['assumed_samples']['camera_mount']=='fixed_rear'):
                from arena_frame import rulebook_to_internal
                tag_points=[rulebook_to_internal(t['x_rulebook'],t['y_rulebook'],self.cfg['arena_height_m'])
                            for t in self.cfg['assumed_samples']['tag_map']]
                tag_distance=min((math.dist(self.ekf.state[:2],p) for p in tag_points),default=math.inf)
                fresh_now=(self.localization.last_tag is not None and started-self.localization.last_tag<.5)
                if (self.tag_search_phase is None and not fresh_now and started>=self.drop_tag_valid_until and
                        tag_distance<=self.cfg['assumed_samples']['tag_max_range_m']):
                    self.tag_search_phase='LOOK';self.tag_search_return_yaw=self.ekf.state[2]
                    self.tag_search_started=started
                if self.tag_search_phase:
                    if started-self.tag_search_started>30.:
                        return self._success(self._stop('FAULT: Fixed-rear tag reacquisition timed out'))
                    if (self.ekf.position_std>TRAVEL_STD_LIMIT_M or
                            math.sqrt(max(0.,self.ekf.P[2][2]))>math.radians(15)):
                        return self._success(self._stop('FAULT: Pose uncertainty too high for fixed-rear tag search'))
                    if fresh_now and self.tag_search_phase=='LOOK':self.tag_search_phase='RESTORE'
                    target=(self.tag_search_return_yaw+math.pi) if self.tag_search_phase=='LOOK' else self.tag_search_return_yaw
                    target=math.atan2(math.sin(target),math.cos(target))
                    self.navigator.mapper.update(self.ekf,scan)
                    nav_started=time.perf_counter_ns()
                    wheel_cmd,nav_state=self.navigator.align(self.ekf,scan,target)
                    self.stage_ms['tag_search_navigation']=(time.perf_counter_ns()-nav_started)/1e6
                    if nav_state not in ('ALIGN','ALIGNED'):
                        return self._success(self._stop(f'FIXED_REAR_TAG_SEARCH_{nav_state}'))
                    if self.tag_search_phase=='LOOK' and nav_state=='ALIGNED':
                        self.status='WAITING_FOR_REAR_TAG_FIX';wheel_cmd=(0.,0.)
                    elif self.tag_search_phase=='RESTORE' and nav_state=='ALIGNED':
                        self.tag_search_phase=None;self.drop_tag_valid_until=started+25.
                    else:
                        self.status='FIXED_REAR_TAG_LOOK' if self.tag_search_phase=='LOOK' else 'FIXED_REAR_TAG_RETURN'
                        # Alignment uses opposite wheel speeds, so it rotates in
                        # place. Keep it at the configured low pivot limit rather
                        # than applying the translational pose-uncertainty speed scale.
                        scale=1.
                        return self._success({'state':self.status,'wheel_mps':tuple(v*scale for v in wheel_cmd),
                                'actuators':(0,0),'pose':tuple(self.ekf.state),
                                'pose_std_m':self.ekf.position_std,'timings_ms':dict(self.stage_ms)})
                    if self.tag_search_phase=='LOOK':
                        return self._success({'state':self.status,'wheel_mps':(0.,0.),'actuators':(0,0),
                                'pose':tuple(self.ekf.state),'pose_std_m':self.ekf.position_std,
                                'timings_ms':dict(self.stage_ms)})
            if (goal is not None and stop_before and stop_before.kind=='pickup'
                    and not self.navigator.dig_site_available(goal[:2])
                    and self.ekf.state[0]>=self.cfg['arena_zones_rulebook']['excavation_x_min']-.5):
                alternative=self.navigator.next_observed_dig_site(tuple(self.ekf.state[:2]))
                if alternative is not None:
                    stops=list(self.mission.stops)
                    stops[index_before]=MissionStop('pickup',alternative[0],
                         self.cfg['arena_height_m']-alternative[1],stop_before.name,
                         stop_before.yaw_clockwise_rad)
                    self.mission.stops=tuple(stops);stop_before=stops[index_before]
                    goal=self.mission.goal_internal
            if goal is None:
                obstacle_clear=True
            elif stop_before and stop_before.kind=='pickup':
                obstacle_clear=self.navigator.dig_site_available(goal[:2])
            else:
                obstacle_clear=self.navigator.target_cell_clear(goal[:2])
            tag_fresh=(self.localization.last_tag is not None and started-self.localization.last_tag<.5)
            tag_fresh=tag_fresh or (started<self.drop_tag_valid_until and self.ekf.position_std<=.10)
            seq_state,seq_cmd=self.mission.tick(started,tuple(self.ekf.state[:3]),pose_std_m=self.ekf.position_std,
                tag_fresh=tag_fresh,
                lidar_mode=self.cfg['lidar_mode'],obstacle_clear=obstacle_clear,sequencer=self.dig,
                scale_kg=(excavator.hx711_raw*samplescale(self.cfg) if excavator and excavator.hx711_valid else None),
                scale_stable=bool(excavator and excavator.hx711_valid and excavator.hx711_samples>=5
                                  and excavator.hx711_age_ms is not None and excavator.hx711_age_ms<=100
                                  and excavator.hx711_noise_raw<2000))
            if (stop_before and stop_before.kind=='pickup'
                    and self.mission.index>index_before):
                self.navigator.mark_dig_site_used(goal[:2])
            self.stage_ms['mission_sequence']=(time.perf_counter_ns()-mission_started)/1e6
            if seq_state in ('FAULT','COMPLETE'):return self._success(self._stop(seq_state))
            if seq_state=='ALIGN' and goal is not None and len(goal)>2:
                nav_started=time.perf_counter_ns()
                wheel_cmd,nav_state=self.navigator.align(self.ekf,scan,goal[2])
                self.stage_ms['navigation']=(time.perf_counter_ns()-nav_started)/1e6
                if nav_state not in ('ALIGN','ALIGNED'):return self._success(self._stop(nav_state))
                scale=self.localization.drive_scale(started)
                self.status=nav_state
                return self._success({'state':nav_state,'wheel_mps':tuple(v*scale for v in wheel_cmd),'actuators':(0,0),
                        'pose':tuple(self.ekf.state),'pose_std_m':self.ekf.position_std,'timings_ms':dict(self.stage_ms)})
            if seq_state=='TRAVEL' and goal is not None:
                nav_started=time.perf_counter_ns()
                wheel_cmd,nav_state=self.navigator.step(self.ekf,scan,goal[:2],started)
                self.stage_ms['navigation']=(time.perf_counter_ns()-nav_started)/1e6
                if (nav_state=='NO_SAFE_PATH' and stop_before and stop_before.kind=='pickup'
                        and self.ekf.state[0]>=self.cfg['arena_zones_rulebook']['excavation_x_min']-.5):
                    alternative=self.navigator.next_observed_dig_site(tuple(self.ekf.state[:2]))
                    if alternative is not None:
                        stops=list(self.mission.stops)
                        stops[index_before]=MissionStop('pickup',alternative[0],
                             self.cfg['arena_height_m']-alternative[1],stop_before.name,
                             stop_before.yaw_clockwise_rad)
                        self.mission.stops=tuple(stops)
                        self.navigator.path=[]
                        return self._success(self._stop('RESELECTING_DIG_SITE'))
                scale=self.localization.drive_scale(started)
                if nav_state!='FOLLOW' or scale<=0:return self._success(self._stop(nav_state))
                self.mission.note_motion(started,self.encoder_travel_m-previous_travel)
                self.status=nav_state
                return self._success({'state':self.status,'wheel_mps':tuple(v*scale for v in wheel_cmd),'actuators':(0,0),
                        'pose':tuple(self.ekf.state),'pose_std_m':self.ekf.position_std,'timings_ms':dict(self.stage_ms)})
            self.status=seq_state
            return self._success({'state':seq_state,'wheel_mps':(0.,0.),'actuators':tuple(seq_cmd[2:]),
                    'pose':tuple(self.ekf.state),'pose_std_m':self.ekf.position_std,'timings_ms':dict(self.stage_ms)})
        except ImmediateRuntimeFault as exc:
            self.bad_loops=0
            return self._stop(f'FAULT: {exc}')
        except Exception as exc:
            self.bad_loops+=1
            if self.bad_loops<15:return self._stop(f'HOLD: {exc}')
            return self._stop(f'FAULT: {exc}')

    def _success(self,output):
        self.bad_loops=0
        return output

    def _stop(self,state):
        self.status=state
        return {'state':state,'wheel_mps':(0.,0.),'actuators':(0,0),'pose':tuple(self.ekf.state),
                'pose_std_m':self.ekf.position_std,'timings_ms':dict(self.stage_ms)}


def samplescale(cfg):
    return cfg['assumed_samples']['hx711_scale_kg_per_count']
