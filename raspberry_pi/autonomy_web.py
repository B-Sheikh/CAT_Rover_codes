"""Browser LiDAR missions sharing the keyboard controller's sole USB owner."""
import math
from pathlib import Path
import secrets
import threading
import time


def scan_diagnostics(scan, cfg, now):
    result = {'lidar_port': cfg['lidar_port'], 'lidar_baud': cfg['lidar_baud'],
              'scan_points': len(scan.points) if scan else 0,
              'scan_age_s': max(0., now-scan.received) if scan else None,
              'latest_scan_received': scan.received if scan else None,
              'scan_max_gap_deg': scan.max_gap_deg if scan else None,
              'required_points': cfg['lidar_min_points'],
              'maximum_age_s': cfg['lidar_max_age_s'],
              'coverage_check_enabled': False,
              'frame_points': scan.frame_points if scan else (),
              'body_length_m': cfg['body_length_m'], 'body_width_m': cfg['body_width_m']}
    if scan:
        result['scan_preview'] = scan.points[::max(1, math.ceil(len(scan.points)/720))]
        result['preview_range_m'] = cfg['lidar_max_m']
    return result


def planning_view(cfg, map_id, revision=0):
    """A grey coordinate canvas exists before the first usable LiDAR return."""
    n=math.ceil(cfg['map_size_m']/cfg['grid_resolution_m'])
    return {'state':'WAIT_SCAN','error':'Waiting for LiDAR positioning features; you can set a destination now',
            'ready':False,'localized':False,'revision':revision,'map_id':map_id,
            'pose':(0.,0.,0.),'goal':None,'reachable':False,'goal_reachable':False,
            'path':[],'pwm':(0,0),'complete':False,'map_version':f'{map_id}:planning',
            'body_length_m':cfg['body_length_m'],'body_width_m':cfg['body_width_m'],
            'map':{'n':n,'origin':-n*cfg['grid_resolution_m']/2,
                   'resolution':cfg['grid_resolution_m'],'cells':[0]*(n*n),'allowed':[0]*(n*n)}}


class MappingWorker:
    """Only this worker touches the mapper; it never writes to the motor link."""
    def __init__(self, cfg):
        self.cfg = cfg
        self.lock = threading.Lock()
        self.done = threading.Event()
        self.revision = 0
        self.reset_requested = False
        self.goal = None
        self.running = False
        self.map_id=secrets.token_hex(8)
        self.snapshot=planning_view(cfg,self.map_id)
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def command(self, *, goal=None, running=False, reset=False):
        with self.lock:
            self.goal, self.running = goal, running
            self.reset_requested |= reset
            self.revision += 1
            return self.revision

    def get(self):
        with self.lock:
            return dict(self.snapshot)

    def _run(self):
        lidar = None
        try:
            import numpy as np
            from lidar import Lidar, scan_usable
            from lidar_navigation import LidarMission, ScanTrackingError
            cfg = dict(self.cfg, operator_confirm_stations=False)
            lidar = Lidar(cfg)
            mission = LidarMission(cfg)
            version = -1
            fault = ''
            map_id = self.map_id
            view = planning_view(cfg,map_id)
            last_attempt = None
            map_number = 0
            map_time = -math.inf
            map_view = view['map']
            while not self.done.is_set():
                began = time.monotonic()
                with self.lock:
                    revision, goal, running = self.revision, self.goal, self.running
                    reset = self.reset_requested
                    self.reset_requested = False
                if reset:
                    mission = LidarMission(cfg)
                    map_id = secrets.token_hex(8)
                    fault = ''
                    view = planning_view(cfg,map_id,revision)
                    last_attempt = None
                    map_view = view['map']
                    map_time = -math.inf
                if revision != version:
                    new_goal=tuple(goal or (0.,0.))
                    if tuple(mission.cfg['waypoints'][0])!=new_goal:
                        mission.path=[]
                    mission.cfg = dict(cfg, waypoints=[new_goal], waypoint_names=['Destination'])
                    mission.waypoint = 0
                    mission.complete = mission.waiting = False
                    mission.started = mission.progress_time = None
                    mission.motion.reset()
                    version = revision
                scan = None
                try:
                    scan = lidar.get()
                    if fault:
                        raise RuntimeError(fault)
                    if not scan_usable(scan, cfg, began):
                        mission.motion.reset()
                        feature_wait=scan is not None and 0<=began-scan.received<=cfg['lidar_max_age_s']
                        message=('LiDAR positioning needs external landmarks; destination can be saved while waiting'
                                 if feature_wait else 'Waiting for fresh LiDAR scans; destination can be saved while waiting')
                        view.update(state='WAIT_FEATURES' if feature_wait else 'WAIT_SCAN', error=message,
                                    pwm=(0, 0), reachable=False,
                                    ready=False, revision=version, map_id=map_id,
                                    **scan_diagnostics(scan, cfg, time.monotonic()))
                        with self.lock:
                            if version == self.revision:
                                self.snapshot = dict(view)
                        self.done.wait(.05)
                        continue
                    attempt = (scan.received, version)
                    if attempt == last_attempt:
                        self.done.wait(.01)
                        continue
                    last_attempt = attempt
                    pwm = mission.step(scan, began, drive=running and goal is not None)
                    now = time.monotonic()
                    if not scan_usable(scan, cfg, now):
                        raise ScanTrackingError('Scan expired during navigation processing')
                    reachable = False
                    preview = mission.path
                    goal_reachable = False
                    if goal is not None:
                        if not running:
                            preview = mission.plan_to_goal(goal)
                        goal_reachable = (math.dist(mission.odom.pose[:2], goal) <= cfg['goal_tolerance_m']
                                     or bool(preview) and math.dist(preview[-1], goal) <= cfg['goal_tolerance_m'])
                        reachable = goal_reachable or bool(preview)
                    if running and not reachable and not mission.complete:
                        pwm=(0,0)
                        mission.motion.reset()
                        mission.state='WAIT_ROUTE'
                    # Publish control results per new scan. Build the large display
                    # arrays at 5 Hz; they are never used to authorize wheel motion.
                    if map_view is None or now-map_time >= .20:
                        cells = np.zeros(mission.grid.free.shape, dtype=np.uint8)
                        cells[mission.grid.free] = 1
                        cells[mission.grid.occupied] = 2
                        map_view = {'n': mission.grid.n, 'origin': mission.grid.origin,
                                    'resolution': mission.grid.res, 'cells': cells.ravel().tolist(),
                                    'allowed': mission.grid.allowed.ravel().astype(int).tolist()}
                        map_number += 1
                        map_time = now
                    route_messages={
                        'CURRENT_FOOTPRINT_NOT_CLEAR':'Current chassis footprint has occupied or unobserved cells',
                        'NO_SAFE_START_HEADING':'No observed swept turn fits from the current heading',
                        'SEARCH_BUDGET_NO_PROGRESS':'Planning time budget reached; retrying',
                        'NO_CONNECTED_OBSERVED_ROUTE':'No connected observed path is available yet'}
                    route_message=route_messages.get(mission.route_reason,'Waiting for connected observed space') if not reachable else ''
                    route_error='Waiting for an observed route: '+route_message if running and not reachable else ''
                    result = {'state': mission.state, 'error': route_error, 'ready': True,
                              'localized':True, 'route_reason':mission.route_reason, 'route_message':route_message, 'revision': version,
                              'map_id': map_id, 'pose': mission.odom.pose, 'goal': goal,
                              'reachable': reachable, 'goal_reachable':goal_reachable, 'path': preview, 'pwm': pwm,
                              'complete': mission.complete, 'computed': time.monotonic(),
                              'scan_received': scan.received, 'scan_points': len(scan.points),
                              'scan_match': mission.odom.match,
                              'cruise_mps': cfg['cruise_mps'],
                              'command_velocity': {'linear_mps': mission.motion.v, 'yaw_radps': mission.motion.w},
                              'processing_s': time.monotonic()-began,
                              'map_version': f'{map_id}:{map_number}', 'map_computed': map_time,
                              'map': map_view}
                except Exception as exc:
                    mission.motion.reset()
                    previous = mission.odom.previous
                    initial_wait=isinstance(exc,ScanTrackingError) and previous is None
                    retry = initial_wait or (isinstance(exc, ScanTrackingError) and scan is not None and previous is not None
                             and 0 <= scan.received-previous.received <= cfg['lidar_tracking_max_gap_s'])
                    fault = '' if retry else str(exc)
                    # A rejected pose never drives. One noisy revolution can be
                    # retried against the last accepted scan while its gap is valid.
                    # The USB supervisor holds zero during bounded tracking recovery.
                    result = dict(view, state='WAIT_LOCALIZATION' if initial_wait else 'TRACKING_HOLD' if retry else 'FAULT',
                                  error=('Waiting for usable LiDAR positioning features: '+str(exc)) if initial_wait else str(exc),
                                  localized=previous is not None,
                                  ready=False, reachable=False, pwm=(0, 0), path=[],
                                  revision=version, map_id=map_id)
                result['processing_s'] = time.monotonic()-began
                result.update(scan_diagnostics(scan, cfg, time.monotonic()))
                view = result
                with self.lock:
                    # A stop/new goal/reset can overtake a slow mapping computation.
                    if version == self.revision:
                        self.snapshot = result
                self.done.wait(max(0, .05-(time.monotonic()-began)))
        except Exception as exc:
            with self.lock:
                self.snapshot = dict(self.snapshot,state='FAULT',error=str(exc),ready=False)
        finally:
            if lidar:
                lidar.close()

    def close(self):
        self.done.set()
        self.thread.join(timeout=2)


class RoverControl:
    """Serialize operator input and choose exactly one source of wheel commands."""
    def __init__(self, keyboard, config_path, worker_factory=MappingWorker):
        self.keyboard = keyboard
        self.config_path = Path(config_path)
        self.worker_factory = worker_factory
        self.worker = None
        self.cfg = None
        self.lock = threading.RLock()
        self.sequences = {}
        self.active = False
        self.owner = None
        self.last_input = 0.
        self.goal = None
        self.revision = None
        self.drive = None
        self.packet = None
        self.auto_error = ''
        self.stopped_at = None
        self.last_packet = None
        self.hold_since = None
        self.hold_reason = ''
        self.route_wait_since=None
        self.route_wait_reason=''
        self.origin_reference_valid=False
        self.map_reset_pending=False
        self.work_points = {}
        self.selected_work_point = None

    def _fresh(self, snapshot, now):
        return (snapshot.get('ready') and 0 <= now-snapshot.get('computed', 0) <= self.cfg['lidar_max_age_s']
                and 0 <= now-snapshot.get('scan_received', 0) <= self.cfg['lidar_max_age_s'])

    def halt(self, reason):
        self.active = False
        self.owner = None
        self.drive = None
        self.auto_error = reason
        self.hold_since = None
        self.hold_reason = ''
        self.route_wait_since=None
        self.route_wait_reason=''
        if self.worker:
            self.revision = self.worker.command(goal=self.goal)

    def accept(self, data):
        with self.lock:
            if not isinstance(data, dict):
                raise ValueError('Expected an input object')
            now = time.monotonic()
            session, seq, stamp = (data.get(k) for k in ('session', 'seq', 'stamp'))
            if (not isinstance(session, str) or not 1 <= len(session) <= 64
                    or type(seq) is not int or not 0 <= seq <= 0xffffffff
                    or type(stamp) not in (int, float) or not math.isfinite(stamp)
                    or not 0 <= now-stamp <= .25):
                raise ValueError('Invalid or expired operator input')
            if seq <= self.sequences.get(session, -1):
                raise ValueError('Out-of-order operator input')
            if session not in self.sequences and len(self.sequences) >= 128:
                raise ValueError('Too many browser sessions; restart application')
            self.sequences[session] = seq
            op = data.get('op')
            if op == 'stop':
                self.halt('Stopped by operator')
                self.keyboard.accept(data)
                return
            if not isinstance(op, str) or not op.startswith('auto_'):
                if self.active:
                    raise ValueError('Stop autonomous navigation before arming keyboard')
                self.keyboard.accept(data)
                return
            if op not in ('auto_map', 'auto_goal', 'auto_start', 'auto_heartbeat', 'auto_reset',
                          'auto_save_point', 'auto_select_point'):
                raise ValueError('Unknown autonomous action')
            if self.active and self.owner != session:
                raise ValueError('Another browser owns autonomous navigation')
            if op == 'auto_heartbeat':
                if self.active:
                    self.last_input = now
                return
            if self.keyboard.owner=='__startup__':
                self.keyboard.disarm('Keyboard standby yielded to autonomous controls')
                self.keyboard.startup_pending=False
            if self.active or self.keyboard.armed:
                raise ValueError('Stop all motion before changing map or destination')
            if op == 'auto_map':
                reconnect=self.worker is not None and self.worker.get().get('state')=='FAULT'
                if reconnect:
                    if (self.packet is None or self.packet.mode!=0 or not 0<=now-self.packet.received<=.25
                            or self.stopped_at is None or now-self.stopped_at<1.):
                        raise ValueError('Keep the rover stopped for one second before reconnecting LiDAR')
                    self.worker.close()
                    self.worker=None
                    self.goal=None
                    self.work_points.clear()
                    self.selected_work_point = None
                    self.map_reset_pending=False
                    self.auto_error='LiDAR reconnected at the stopped origin; select a destination'
                if self.worker is None:
                    try:
                        from config import load_config
                        self.cfg = load_config(self.config_path)
                        self.worker = self.worker_factory(self.cfg)
                        self.revision = 0
                        self.origin_reference_valid=bool(self.packet and self.packet.mode==0
                                                        and 0<=now-self.packet.received<=.25)
                    except (OSError, ValueError, ImportError) as exc:
                        raise ValueError(f'Cannot start mapping: {exc}') from exc
                return
            if self.worker is None:
                raise ValueError('Connect LiDAR first')
            if self.packet is None or not 0 <= now-self.packet.received <= .25 or self.packet.mode != 0:
                raise ValueError('Wait for fresh ESP32 STOP telemetry')
            if op == 'auto_reset':
                if self.stopped_at is None or now-self.stopped_at < 1.:
                    raise ValueError('Keep the rover stopped for one second before resetting the map')
                self.goal = None
                self.work_points.clear()
                self.selected_work_point = None
                self.revision = self.worker.command(reset=True)
                self.origin_reference_valid=True
                self.map_reset_pending=True
                self.auto_error = ''
                return
            snapshot = self.worker.get()
            now = max(now, time.monotonic())
            if self.map_reset_pending:
                if snapshot.get('revision')!=self.revision:
                    raise ValueError('Wait for the map reset to finish')
                self.map_reset_pending=False
            if data.get('map_id') != snapshot.get('map_id'):
                raise ValueError('Map changed; select destination again')
            if op in ('auto_save_point', 'auto_select_point'):
                kind = data.get('kind')
                if kind not in ('pickup', 'drop'):
                    raise ValueError('Choose excavation or drop point')
                if op == 'auto_save_point':
                    if self.goal is None:
                        raise ValueError('Select a destination on the map first')
                    self.work_points[kind] = tuple(self.goal)
                    self.selected_work_point = kind
                    self.auto_error = 'Excavation point saved' if kind == 'pickup' else 'Drop point saved'
                    return
                if kind not in self.work_points:
                    raise ValueError('Save this work point first')
                self.goal = self.work_points[kind]
                grid = snapshot['map']
                cx = math.floor((self.goal[0]-grid['origin'])/grid['resolution'])
                cy = math.floor((self.goal[1]-grid['origin'])/grid['resolution'])
                if (not 0 <= cx < grid['n'] or not 0 <= cy < grid['n']
                        or grid['cells'][cy*grid['n']+cx] == 2):
                    self.goal = None
                    raise ValueError('Work point is blocked or outside the map')
                self.selected_work_point = kind
                self.revision = self.worker.command(goal=self.goal)
                self.auto_error = ''
                return
            if op == 'auto_goal':
                x, y = data.get('x'), data.get('y')
                if any(type(v) not in (int, float) or not math.isfinite(v) for v in (x, y)):
                    raise ValueError('Destination needs finite coordinates in metres')
                if data.get('frame') == 'relative':
                    if self._fresh(snapshot,now) and self.origin_reference_valid:
                        px,py,yaw=snapshot['pose']
                    elif not snapshot.get('localized',snapshot.get('ready',False)) and self.origin_reference_valid:
                        px,py,yaw=0.,0.,0.
                    else:
                        raise ValueError('Current position is unverified; reset the map while stopped or select a map-coordinate destination')
                    x, y = px+math.cos(yaw)*x-math.sin(yaw)*y, py+math.sin(yaw)*x+math.cos(yaw)*y
                elif data.get('frame') != 'map':
                    raise ValueError('Invalid destination coordinate frame')
                grid = snapshot['map']
                cx = math.floor((x-grid['origin'])/grid['resolution'])
                cy = math.floor((y-grid['origin'])/grid['resolution'])
                if not (0 <= cx < grid['n'] and 0 <= cy < grid['n']):
                    raise ValueError('Destination is outside the displayed map bounds')
                if grid['cells'][cy*grid['n']+cx]==2:
                    raise ValueError('Destination is inside a mapped obstacle')
                self.goal = (x, y)
                self.selected_work_point = None
                self.revision = self.worker.command(goal=self.goal)
                self.auto_error = ''
                return
            if not self.origin_reference_valid:
                raise ValueError('Map origin is unverified; reset the map while stopped before starting')
            if not self._fresh(snapshot,now):
                raise ValueError(snapshot.get('error') or 'Destination saved; waiting for reliable LiDAR localization')
            if not self.cfg['hardware_confirmed']:
                raise ValueError('Verify physical settings and set hardware_confirmed in the Pi configuration')
            if self.goal is None or snapshot.get('revision') != self.revision:
                raise ValueError('Select a destination and wait for planning to acknowledge it')
            if self.packet.fault & ~2:
                raise ValueError('ESP32 fault prevents navigation')
            from lidar_navigation import UsbDrive
            self.drive = UsbDrive()
            self.active, self.owner, self.last_input = True, session, now
            self.revision = self.worker.command(goal=self.goal, running=True)
            self.auto_error = ''
            self.hold_since = None
            self.hold_reason = ''
            self.route_wait_since=None
            self.route_wait_reason=''

    def tick(self, link, pkt, now):
        with self.lock:
            from protocol import delta32
            self.packet = pkt
            if pkt and pkt.mode == 0 and (self.last_packet is None or self.last_packet.mode == 0):
                if self.stopped_at is None:
                    self.stopped_at = now
            else:
                self.stopped_at = None
            restarted = pkt and self.last_packet and delta32(pkt.ms, self.last_packet.ms) < 0
            self.last_packet = pkt
            if restarted and self.worker:
                self.halt('ESP32 restarted; reset the map from a stationary position')
                self.revision = self.worker.command(reset=True)
                self.goal = None
            snapshot = self.worker.get() if self.worker else {}
            if self.worker and pkt and pkt.mode!=0 and not snapshot.get('localized',snapshot.get('ready',False)):
                self.origin_reference_valid=False
            if restarted:
                self.origin_reference_valid=bool(pkt and pkt.mode==0)
                self.map_reset_pending=True
            # The worker may publish after the caller sampled the loop start time.
            now = max(now, time.monotonic())
            if self.active:
                try:
                    if now-self.last_input > .75:
                        raise RuntimeError('Browser heartbeat lost; restart navigation explicitly')
                    if snapshot.get('state') == 'FAULT':
                        raise RuntimeError(snapshot.get('error', 'LiDAR tracking failed'))
                    # Await the worker acknowledging this start, with no nonzero output.
                    pwm = (0, 0)
                    if snapshot.get('revision') == self.revision:
                        if not self._fresh(snapshot, now):
                            self.hold_reason = (snapshot.get('error') if snapshot.get('state')!='WAIT_ROUTE' else '') or 'Waiting for a fresh LiDAR pose'
                            if self.hold_since is None:
                                self.hold_since = now
                            if now-self.hold_since > self.cfg['navigation_hold_timeout_s']:
                                age = now-snapshot.get('scan_received', now)
                                raise RuntimeError(f'{self.hold_reason}; stopped after recovery timeout '
                                                   f'(last trusted scan {age:.2f}s old)')
                            # Never reuse an expired nonzero command. Keep validating
                            # mode/epoch/USB via UsbDrive while holding zero output.
                            pwm = (0, 0)
                        elif snapshot.get('complete'):
                            self.halt('Destination reached')
                            if self.selected_work_point:
                                label = 'Excavation' if self.selected_work_point == 'pickup' else 'Drop'
                                self.auto_error = f'{label} point reached. Rover stopped. Use Keyboard controls for boom and bucket.'
                        elif snapshot.get('state')=='WAIT_ROUTE':
                            self.hold_since=None
                            self.hold_reason=''
                            self.route_wait_reason=snapshot.get('error') or 'Waiting for an observed route'
                            if self.route_wait_since is None:self.route_wait_since=now
                            if now-self.route_wait_since>self.cfg['navigation_route_wait_timeout_s']:
                                reason=snapshot.get('route_reason','NO_OBSERVED_ROUTE')
                                raise RuntimeError(f'No observed route after {self.cfg["navigation_route_wait_timeout_s"]:g}s '
                                                   f'({reason}). Destination retained; select a clear route or reset the map.')
                            pwm=(0,0)
                        else:
                            self.hold_since = None
                            self.hold_reason = ''
                            self.route_wait_since=None
                            self.route_wait_reason=''
                            pwm = snapshot['pwm']
                    elif self.drive.started is not None and now-self.drive.started > .5:
                        raise RuntimeError('Navigation worker did not acknowledge start')
                    if self.active:
                        self.drive.tick(link, pkt, now, pwm)
                except (RuntimeError, ValueError) as exc:
                    self.halt(str(exc))
            if self.active:
                # Keyboard tick would send a STOP. Only navigation writes in this branch.
                self.keyboard.packet = pkt
                status = {'state': 'NAVIGATION_HOLD' if self.hold_since is not None else 'WAIT_ROUTE' if self.route_wait_since is not None else 'AUTONOMOUS',
                          'armed': False, 'ready': False,
                          'mode_name': ('STOP', 'MANUAL', 'AUTO', 'KEYBOARD')[pkt.mode],
                          'telemetry_fresh': True, 'error': '', 'wheel_pwm': list(pwm) if self.drive.ready_at is not None and now >= self.drive.ready_at else [0, 0]}
            else:
                status = self.keyboard.tick(link, pkt, now)
            status['autonomy'] = dict(snapshot, active=self.active, selected_goal=self.goal,
                                      notice=self.auto_error, navigation_hold=self.hold_since is not None or self.route_wait_since is not None,
                                      hold_reason=self.hold_reason or self.route_wait_reason,
                                      waiting_for_route=self.route_wait_since is not None and self.hold_since is None,
                                      route_wait_s=now-self.route_wait_since if self.route_wait_since is not None else 0.,
                                      origin_reference_valid=self.origin_reference_valid,
                                      can_set_relative=self.origin_reference_valid and (self._fresh(snapshot,now)
                                          or not snapshot.get('localized',snapshot.get('ready',False))) if self.cfg else False,
                                      maximum_age_s=self.cfg['lidar_max_age_s'] if self.cfg else None,
                                      selection_pending=snapshot.get('revision') != self.revision,
                                      configured=self.config_path.exists(),
                                      hardware_confirmed=bool(self.cfg and self.cfg['hardware_confirmed']))
            status['autonomy']['work_points'] = dict(self.work_points)
            status['autonomy']['selected_work_point'] = self.selected_work_point
            if snapshot.get('latest_scan_received') is not None:
                status['autonomy']['scan_age_s'] = max(0., now-snapshot['latest_scan_received'])
            if snapshot.get('scan_received') is not None:
                status['autonomy']['trusted_scan_age_s'] = max(0., now-snapshot['scan_received'])
            if snapshot.get('computed') is not None:
                status['autonomy']['result_age_s'] = max(0., now-snapshot['computed'])
            if self.goal is None:
                goal_status='NONE'
            elif not self.origin_reference_valid:
                goal_status='WAIT_ORIGIN'
            elif not self._fresh(snapshot,now):
                goal_status='WAIT_LOCALIZATION'
            elif snapshot.get('revision')!=self.revision:
                goal_status='PLANNING'
            else:
                goal_status='READY' if snapshot.get('reachable') else 'WAIT_ROUTE'
            status['autonomy']['goal_status']=goal_status
            return status

    def disarm(self, reason):
        with self.lock:
            self.halt(reason)
            self.keyboard.disarm(reason)

    def close(self):
        if self.worker:
            self.worker.close()
