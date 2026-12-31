"""Full task: start at the tags, dig, carry to the berm, drop, repeat, return.

Every leg is driven in the tag-anchored arena frame. At both work spots the rover
stops with the bucket, not its own centre, over the spot. The boom and bucket have
no position or load sensors: each step is a direction held for a set time.
"""
import json
import math
import os
import time
from pathlib import Path

from arena_frame import internal_to_rulebook, rulebook_to_internal
from camera_mission import MissionCommand
from camera_navigation import LateData
from competition_arena import BERM_DEPTH_M, BERM_WIDTH_M, inside_rect, numbers
from excavation_cycle import ExcavationCycle
from forward_route import ForwardRoute
from lidar_navigation import TrackingGapError
from tag_search import STEP_RAD, TagSearch, turn_circle
from virtual_boundary import footprint_margin

# The dashboard keys: K lowers the boom, J closes the bucket, I raises, L opens.
DIG_STEPS = (('lower', 'k'), ('close', 'j'), ('raise', 'i'))
DROP_STEPS = (('open', 'l'),)
RUN_UP_M = .70          # straight run toward a work spot before the bucket reaches it
BUCKET_TOLERANCE_M = .22
HOLE_SPACING_M = .55
EXIT_ROOM_M = .25, .10   # clearance while turning around to leave: wanted, then accepted
MAX_CRATERS = 20
PAUSE_S = 2.5               # late sensor data: wait this long, standing still, before giving up
LOOK_S, PICTURES = 3., 8     # at every stop of the start circle
KNOWN_STEP_RAD = math.radians(100)  # with the position known there is nothing to stop for
MISSES = 15                 # failed tries at one work spot
UNFIXED_M = .8              # corridor: distance driven without anything fixing the position along it


def validate_dig_settings(cfg, settings):
    """Return checked settings, or raise with the value the operator must fix."""
    keys = set(cfg['dig_mission'])
    if not isinstance(settings, dict) or set(settings) - keys:
        raise ValueError('Unknown dig-and-drop setting')
    s = dict(cfg['dig_mission'], **settings)
    if not numbers((s['reach_m'],), 1) or not cfg['body_length_m'] / 2 - cfg['lidar_x_m'] <= s['reach_m'] <= 1.5:
        raise ValueError(f'Bucket distance must be {cfg["body_length_m"]/2 - cfg["lidar_x_m"]:.2f}..1.5 m, measured from the LiDAR centre')
    for name in ('lower_s', 'close_s', 'raise_s', 'open_s'):
        if not numbers((s[name],), 1) or not .1 <= s[name] <= 15:
            raise ValueError(f'{name[:-2].capitalize()} time must be 0.1..15 seconds')
    if type(s['rounds']) is not int or not 0 <= s['rounds'] <= 50:
        raise ValueError('Rounds must be a whole number from 1 to 50, or 0 for as many as the time allows')
    width, height = cfg['arena_width_m'], cfg['arena_height_m']
    # The rover drives straight at each spot, so it must fit there itself.
    room = math.hypot(cfg['body_length_m'], cfg['body_width_m']) / 2 + cfg['margin_m']
    zones = cfg['arena_zones_rulebook']
    if not numbers(s['dig_xy'], 2) or not (zones['excavation_x_min'] + .15 <= s['dig_xy'][0] <= width - room
                                           and room <= s['dig_xy'][1] <= height - room):
        raise ValueError(f'The dig spot must be inside the excavation zone and {room:.2f} m from the arena edge')
    x, y = s['berm_xy'] if numbers(s['berm_xy'], 2) else (math.nan, math.nan)
    dx, dy = BERM_WIDTH_M / 2, BERM_DEPTH_M / 2
    if not all(inside_rect(p, zones['construction']) for p in ((x-dx, y-dy), (x+dx, y+dy))):
        raise ValueError('The 1.25 x 0.90 m berm target around the drop spot must fit in the construction zone')
    craters = s['craters']
    if not isinstance(craters, list) or len(craters) > MAX_CRATERS:
        raise ValueError(f'Enter at most {MAX_CRATERS} craters')
    for crater in craters:
        if not numbers(crater, 3) or not (0 <= crater[0] <= width and 0 <= crater[1] <= height and 0 < crater[2] <= 2):
            raise ValueError('Each crater needs X, Y and a diameter in metres, inside the arena')
        for name, spot in (('dig', s['dig_xy']), ('drop', s['berm_xy'])):
            if math.dist(spot, crater[:2]) < crater[2] / 2 + .30:
                raise ValueError(f'The {name} spot is too close to the crater at ({crater[0]:g}, {crater[1]:g})')
    s['craters'] = [list(map(float, c)) for c in craters]
    return s


def save_dig_settings(path, settings):
    """Remember the entered values in the Pi configuration."""
    path = Path(path)
    raw = json.loads(path.read_text())
    if (raw.get('corridor_practice') or {}).get('active'):
        # Practice spots must not replace the competition ones; the rest is about the rover.
        raw['corridor_practice'].update({k: settings[k] for k in ('dig_xy', 'berm_xy')})
        kept = raw.get('dig_mission') or {}
        settings = {k: v for k, v in settings.items() if k not in ('dig_xy', 'berm_xy', 'craters')}
        raw['dig_mission'] = dict(kept, **settings)
    elif raw.get('dig_mission') == settings:
        return
    else:
        raw['dig_mission'] = settings
    partial = path.with_suffix('.partial')
    partial.write_text(json.dumps(raw, indent=2) + '\n')
    os.replace(partial, path)


class DigMission:
    """`dig=False` rehearses the same drive without boom or bucket commands."""

    def __init__(self, cfg, now, *, duration_s=None, dig=True):
        self.cfg, self.dig = cfg, dig
        self.settings = validate_dig_settings(cfg, cfg['dig_mission'])
        maximum = cfg['competition_run_limit_s']
        self.duration_s = maximum if duration_s is None else duration_s
        if not numbers((self.duration_s,), 1) or not 0 < self.duration_s <= maximum:
            raise ValueError(f'Enter a time limit greater than zero and at most {maximum:g} seconds')
        self.deadline = now + self.duration_s
        # Entered from the LiDAR; the rover is steered by its turning centre.
        self.reach = self.settings['reach_m'] + cfg['lidar_x_m']
        self.berm = self._internal(self.settings['berm_xy'])
        self.dig_spot = self._internal(self.settings['dig_xy'])
        self.round_limit = self.settings['rounds'] or None      # None: as many as the time allows
        self.rounds = 0
        self.round_began, self.shortest_round = now, math.inf
        self.finished = False
        self.state = 'WAIT_TAG_LOCK'
        self.search = None          # the full turn at the start, looking for the tags
        # Turning on the spot needs less force and room than swinging around one side. It uses
        # the reverse that the keys already use; all travel stays forward-only as configured.
        self.pivot = not cfg['forward_only'] or cfg['keyboard_reverse']
        self.circle_done = cfg['camera_drive'] != 'usb_pwm' or not cfg['lidar_odometry']
        self.look_since = now
        self.lost_turns = self.stuck_wheels = 0
        self.late_since = None
        self.pictures = set()
        self.locked_at = None
        self.home = None
        self.leg = 'excavation'
        self.route = None
        self.spot = self.dig_spot
        self.drops = []             # where the bucket really was, for the operator and tests
        self._new_leg('excavation', now)

    def _internal(self, point):
        return rulebook_to_internal(*point, self.cfg['arena_height_m'])

    @property
    def goal(self):
        if self.leg == 'start':
            return self.home[:2]
        return self.spot

    @property
    def route_progress(self):
        legs = ('excavation', 'dump', 'start')
        return {'leg': self.leg, 'leg_number': legs.index(self.leg) + 1, 'leg_count': 3, 'complete': self.finished}

    def bucket(self, pose):
        return pose[0] + self.reach * math.cos(pose[2]), pose[1] + self.reach * math.sin(pose[2])

    def _new_leg(self, leg, now):
        self.leg = leg
        self.approach = None
        self.closing = False        # on the straight run to the work spot
        self.rejected = []          # approach directions that turned out to be blocked
        self.candidates = None
        self.exit_check = None      # search for a way back out of the work spot
        self.exit_proven = False
        self.misses = 0
        self.cycle = None
        self.worked_at = None
        self._restart_progress(now)

    def _restart_progress(self, now):
        self.best_distance, self.last_progress = math.inf, now
        self.still_since = self.stuck_since = self.arrived_at = None

    # ---- choosing where to stand ----

    def _dig_spots(self, nav):
        """The configured spot first, then ever further places not dug yet."""
        width, height = self.cfg['arena_width_m'], self.cfg['arena_height_m']
        room = math.hypot(self.cfg['body_length_m'], self.cfg['body_width_m']) / 2 + self.cfg['margin_m']
        left = self.cfg['arena_zones_rulebook']['excavation_x_min'] + .15
        steps = range(-24, 25)
        spots = [(self.dig_spot[0] + i*.15, self.dig_spot[1] + j*.15) for i in steps for j in steps]
        holes = nav.navigator.mapper.holes
        spots = [p for p in spots if left <= p[0] <= width - room and room <= p[1] <= height - room
                 and all(math.dist(p, hole) >= HOLE_SPACING_M for hole in holes)]
        return sorted(spots, key=lambda p: math.dist(p, self.dig_spot))

    @staticmethod
    def _clear_ground(grid, spot, radius):
        lo, hi = grid.cell(spot[0]-radius, spot[1]-radius), grid.cell(spot[0]+radius, spot[1]+radius)
        return not grid.occupied[max(0, lo[1]):hi[1]+1, max(0, lo[0]):hi[0]+1].any()

    def _run_poses(self, direction):
        co, si = math.cos(direction), math.sin(direction)
        return [(self.spot[0] - back*co, self.spot[1] - back*si, direction)
                for back in (self.reach + RUN_UP_M * i / 7 for i in range(8))]

    def _run_clear(self, nav, direction):
        return bool(nav.navigator.mapper.grid.poses_clear(self._run_poses(direction)).all())

    def _choose_approach(self, nav, pose, room):
        """Direction from which to drive at the spot and still have room to turn and leave."""
        navigator, options = nav.navigator, []
        after = self.berm if self.leg == 'excavation' else self.dig_spot
        for i in range(24):
            direction = math.remainder(i * math.tau / 24, math.tau)
            poses = self._run_poses(direction)
            if (direction in self.rejected or min(footprint_margin(p, self.cfg) for p in poses) < .10
                    or not self._run_clear(nav, direction)):
                continue
            stage = poses[-1]
            travel = math.atan2(stage[1]-pose[1], stage[0]-pose[0]) if math.dist(stage[:2], pose[:2]) > .2 else pose[2]
            turn = abs(math.remainder(direction - travel, math.tau))
            options.append((math.dist(stage[:2], pose[:2]) + .8*turn, direction))
        seen = navigator._seen_near(self.spot)
        for _, direction in sorted(options):
            stop = self._run_poses(direction)[0]
            leave = math.remainder(math.atan2(after[1]-stop[1], after[0]-stop[0]) - direction, math.tau)
            if max(navigator._swing_room(stop, side, leave*side % math.tau, seen) for side in (1, -1)) >= room:
                return direction
        return None

    def _check_exit(self, nav):
        """Without reverse, never drive in before a complete way out has been found.

        The start area is the target: old holes and the pile block the work spots themselves."""
        self.exit_check = ForwardRoute(nav.navigator).plan(self._run_poses(self.approach)[0], self.home, extra_m=.03, progress_m=1.2)

    def _choose(self, nav, pose, now):
        """Work through candidate places a few per cycle, to keep the motor watchdog fed."""
        if self.leg == 'dump':
            nav.navigator.mapper.set_work_spot(self.spot)
            self.approach = next((a for a in (self._choose_approach(nav, pose, room) for room in EXIT_ROOM_M)
                                  if a is not None), None)
            if self.approach is None and now - self.last_progress > self.cfg['navigation_route_wait_timeout_s']:
                if not self.rejected or self.misses >= 4:
                    raise RuntimeError('No clear approach to the drop spot')
                # A direction may have failed from where the rover stood then. Look again
                # from here; every retry counts as a miss, so this ends.
                self.misses += 1
                self.rejected = []
                nav.navigator.mapper.allow_crossing_soft()
                self._restart_progress(now)
            return
        if self.candidates is None:
            self.candidates = [(room, spot) for spots in [self._dig_spots(nav)] for room in EXIT_ROOM_M for spot in spots]
        begin = time.perf_counter()
        while self.candidates and time.perf_counter() - begin < .03:
            room, self.spot = self.candidates[0]
            if self._clear_ground(nav.navigator.mapper.grid, self.spot, .30):
                self.approach = self._choose_approach(nav, pose, room)
                if self.approach is not None:
                    nav.navigator.mapper.set_work_spot(self.spot)
                    return
            self.candidates.pop(0)
            self.rejected = []
        if not self.candidates and self.rounds and self.round_limit is None:
            self._new_leg('start', now)     # everything reachable is dug: finish at the start
        elif not self.candidates and self.misses < MISSES:
            self._missed(now, 'no clear place to dig', nav)
            nav.navigator.mapper.look_again()
            self.candidates = None
        elif not self.candidates:
            raise RuntimeError('No clear, undug place with room to turn is left in the excavation zone')

    # ---- control ----

    def tick(self, nav, packet, now, *, drive_ready):
        if self.finished:
            return MissionCommand()
        if now >= self.deadline:
            self.finished, self.state = True, 'TIME_LIMIT_REACHED'
            return MissionCommand()
        nav.navigator.pivot = self.pivot
        nav.hold_map = self.cycle is not None   # the moving boom is not an obstacle
        try:
            observed = nav.observe(packet, now)
            self.late_since = None
        except LateData as exc:
            self.late_since = self.late_since or now
            if now - self.late_since > PAUSE_S:
                raise
            if self.cycle is not None:
                return self._work(nav, packet, now)     # timed steps, and the wheels are at zero
            self.state = 'PAUSED_LATE_SENSOR_DATA'
            return MissionCommand()
        except TrackingGapError:
            near = self.home is None or math.dist(nav.ekf.state[:2], self.home[:2]) < 1.2
            if self.lost_turns >= 3 or not near or self.cycle is not None:
                raise
            # Still beside the tags, so the rover can simply look again from here.
            self.lost_turns += 1
            self.locked_at = None
            if self.circle_done:
                self.circle_done, self.search, self.home, self.route = False, None, None, None
                self.approach, self.exit_check, self.closing = None, None, False
            if self.search is not None:
                self.search.mover.job = None
                if nav.localization.locked or self.search.seen:
                    self.search.total = 0.      # the tags may be behind it by now
            nav.start_over(now)
            self.look_since = now
            self.state = 'LOOKING_AGAIN'
            return MissionCommand()
        if self.cycle is not None:
            return self._work(nav, packet, now)
        self.state = observed
        if self.search is not None and self.search.mover.job and observed not in ('WAIT_TAG_LOCK', 'LOCALIZED_STOPPED'):
            self.search.mover.began = max(self.search.mover.began, now - 4.)   # standing still for the LiDAR
        if not self.circle_done and observed in ('WAIT_TAG_LOCK', 'LOCALIZED_STOPPED'):
            return self._full_turn(nav, now, drive_ready, observed == 'LOCALIZED_STOPPED')
        if observed != 'LOCALIZED_STOPPED':
            return MissionCommand()
        pose = tuple(nav.ekf.state[:3])
        if self.home is None:
            self.home, self.last_progress = pose, now
            self.round_began = now
        if not drive_ready:
            self.state = 'ARMING'
            return MissionCommand()
        if self.dig and not packet.implements_enabled:
            raise RuntimeError('The excavator ESP32 is not accepting commands')
        if packet.implements_armed or packet.boom_output_pwm or packet.bucket_output_pwm:
            self.state = 'WAIT_EXCAVATOR_DISARM'
            return MissionCommand()
        if self.cfg['corridor_practice']['active'] and nav.motion is not None and nav.motion.odom.unfixed > UNFIXED_M:
            raise RuntimeError('Between bare walls the LiDAR cannot tell how far the rover has driven. '
                               'Put a few large boxes along the sides and start again')
        limit = self.cfg['zone_tour_position_std_limit_m']
        if nav.ekf.position_std > limit:
            raise RuntimeError(f'Mission stopped: position uncertainty exceeded {limit:g} m')
        if self.leg == 'start':
            return self._return(nav, pose, now)
        return self._drive_to_spot(nav, pose, now)

    @property
    def may_reverse(self):
        return self.pivot       # only ever to turn on the spot

    def wheels_stuck(self, now):
        """The wheels did not move at full power. Stop, plan again and retry a few times."""
        self.stuck_wheels += 1
        if self.stuck_wheels > 3 or self.cycle is not None:
            return False
        self.route = None
        if self.search is not None and self.search.mover.job:
            self.search.mover.began = now
        return True

    def _another_round(self, now):
        if self.round_limit is not None:
            return self.rounds < self.round_limit
        # Another drop counts, being back at the start does not: go on while a round can still fit.
        return self.deadline - now > self.shortest_round

    def _full_turn(self, nav, now, drive_ready, locked):
        """One full circle first: stop and look until the tags fix the position, then finish it."""
        if not drive_ready:
            self.state = 'ARMING'
            return MissionCommand()
        odom, points = nav.motion.odom, nav.scan.points
        if self.search is None:
            nav.localization.lock_timeout = now - nav.started_at + 150.
            self.search = TagSearch(self.cfg, pivot=self.pivot)
            self.search.begin_turn(odom.pose, points, now)
        search = self.search
        self.state = (f'TURNING_360_{min(360, round(math.degrees(search.total)))}_DEGREES_DONE_'
                      + ('POSITION_FIXED' if locked else 'LOOKING_FOR_TAGS'))
        if search.mover.job:
            wheels = search.step(odom.pose, (odom.v, odom.w), points, now)
            self.look_since = now
            self.pictures = set()
            return MissionCommand() if wheels is None else MissionCommand(wheels=wheels)
        self.pictures.add(nav.last_detection)
        looked = now - self.look_since
        # The first pictures after a turn are blurred: always wait for several sharp ones.
        ready = looked > LOOK_S and len(self.pictures) >= PICTURES or looked > 3 * LOOK_S
        if locked:
            nav.navigator.watch_pivot(tuple(nav.ekf.state[:3]), search.side)
            if self.locked_at is None:
                self.locked_at = now
            if now - self.locked_at < 1.5 or nav.visible_tag_ids(now) and not ready:
                return MissionCommand()     # stay on the tag a little: every picture improves the fix
            left = math.tau - search.total
            if left < math.radians(8) or not self._circle_inside(nav.ekf.state, search.side):
                self.circle_done = True
            else:
                search.begin_turn(odom.pose, points, now, min(KNOWN_STEP_RAD, left))
            return MissionCommand()
        # A tag in view needs a few still pictures; without one, turn on sooner.
        seen = bool(nav.visible_tag_ids(now))
        search.seen = search.seen or seen
        if looked > 8. if seen else ready:
            search.begin_turn(odom.pose, points, now)
        return MissionCommand()

    def _circle_inside(self, pose, side):
        """Once the position is known, never finish the turn across the arena edge."""
        x, y, radius = turn_circle(self.cfg, side, self.pivot)
        centre = pose[0] + x*math.cos(pose[2]) - y*math.sin(pose[2]), pose[1] + x*math.sin(pose[2]) + y*math.cos(pose[2])
        return all(radius <= c <= size - radius for c, size in
                   zip(centre, (self.cfg['arena_width_m'], self.cfg['arena_height_m'])))

    def _return(self, nav, pose, now):
        if math.dist(pose[:2], self.home[:2]) > self.cfg['goal_tolerance_m'] and self.arrived_at is None:
            return self._go(nav, pose, self.home[:2], now, 'RETURN_START')
        self.arrived_at = self.arrived_at or now
        self.state = 'START_SETTLING'
        if self._settled(nav, now):
            self.finished, self.state = True, 'MISSION_COMPLETE'
        return MissionCommand()

    def _drive_to_spot(self, nav, pose, now):
        name = 'EXCAVATION' if self.leg == 'excavation' else 'DUMP'
        if self.arrived_at is not None:
            self.state = f'{name}_SETTLING'
            if not self._settled(nav, now):
                return MissionCommand()
            if math.dist(self.bucket(pose), self.spot) <= BUCKET_TOLERANCE_M:
                self.stop_pose = pose
                self.worked_at = now
                steps = DIG_STEPS if self.leg == 'excavation' else DROP_STEPS
                self.cycle = ExcavationCycle([(step, key, self.settings[f'{step}_s']) for step, key in steps])
                self.state = f'{name}_ARM_EXCAVATOR'
                return MissionCommand(implements=self.dig)
            self._missed(now, 'the bucket did not line up', nav)
        if self.approach is None:
            self._choose(nav, pose, now)
            if self.approach is None:
                self.state = f'{name}_CHOOSING_APPROACH'
                return MissionCommand()
            self._check_exit(nav)
        if self.exit_check is not None:
            self.state = f'{name}_CHECKING_WAY_OUT'
            try:
                next(self.exit_check)
                return MissionCommand()
            except StopIteration as done:
                self.exit_check, self.exit_proven = None, bool(done.value)
            if not self.exit_proven:
                self.rejected.append(self.approach)
                self.approach, self.closing = None, False
                return MissionCommand()
        if not self.closing:
            stage = self._run_poses(self.approach)[-1][:2]
            if not self._run_clear(nav, self.approach):
                self.approach = None      # the LiDAR has since seen something there
                self.state = f'{name}_CHOOSING_APPROACH'
                return MissionCommand()
            if (math.dist(pose[:2], stage) > .25
                    or abs(math.remainder(pose[2] - self.approach, math.tau)) > math.radians(20)):
                return self._go(nav, pose, stage, now, f'TRAVEL_{name}', yaw=self.approach)
            # The LiDAR has now seen the place from close by: look again before driving in.
            self.closing = True
            self._check_exit(nav)
            self._restart_progress(now)
        remaining = math.dist(pose[:2], self.spot) - self.reach
        if remaining <= .04:
            self.arrived_at = now
            self.state = f'{name}_SETTLING'
            return MissionCommand()
        command = self._go(nav, pose, self.spot, now, f'APPROACH_{name}', run_in=True)
        slow = max(.5, min(1., remaining / .3))
        return MissionCommand(wheels=tuple(v * slow for v in command.wheels))

    def _go(self, nav, pose, goal, now, label, *, yaw=None, run_in=False):
        distance = math.dist(pose[:2], goal)
        if distance < self.best_distance - .04:
            self.best_distance, self.last_progress = distance, now
        if run_in:
            wheels, detail = nav.navigator.run_in(nav.ekf, goal, now, *nav.measured_motion)
        else:
            if self.route is None:
                self.route = ForwardRoute(nav.navigator)
            wheels, detail = self.route.step(nav.ekf, goal, yaw, now, *nav.measured_motion)
        self.state = f'{label}_{detail}'
        if any(wheels) or detail == 'PLANNING':
            self.stuck_since = None if any(wheels) else self.stuck_since
        elif self.stuck_since is None:
            self.stuck_since = now
        if (self.stuck_since is not None and now - self.stuck_since > 3.
                and nav.navigator.mapper.allow_crossing_soft()):
            self.stuck_since = now
        late = now - self.last_progress > self.cfg['no_progress_timeout_s']
        if late or self.stuck_since is not None and now - self.stuck_since > 5.:
            if self.leg == 'start':
                if late:
                    raise RuntimeError('No progress toward the start within the configured timeout')
            else:
                self._missed(now, 'the way there is blocked', nav)
                return MissionCommand()
        return MissionCommand(wheels=wheels)

    def _missed(self, now, why, nav):
        """Drive around and try another direction; the time limit ends it, not a few bad tries."""
        self.misses += 1
        if self.misses > MISSES:
            raise RuntimeError(f'Could not reach the {"dig" if self.leg == "excavation" else "drop"} spot: {why}')
        if self.approach is not None:
            self.rejected.append(self.approach)
        if self.misses % 3 == 0:
            # Perhaps something moved, or the map is wrong: look at everything afresh.
            nav.navigator.mapper.look_again()
            nav.navigator.mapper.allow_crossing_soft()
            self.rejected = []
        self.approach, self.closing = None, False
        self._restart_progress(now)

    def _settled(self, nav, now):
        if now - self.arrived_at > self.cfg['navigation_route_wait_timeout_s']:
            raise RuntimeError('The rover did not come to rest')
        if not nav.stationary:
            self.still_since = None
            return False
        self.still_since = self.still_since or now
        return now - self.still_since >= .4

    def _work(self, nav, packet, now):
        """Run the timed boom and bucket steps with the wheels held at zero."""
        name = 'EXCAVATION' if self.leg == 'excavation' else 'DUMP'
        if packet.wheel_output_pwm and any(packet.wheel_output_pwm):
            raise RuntimeError('Wheel outputs must be zero while the boom or bucket moves')
        if math.dist(nav.ekf.state[:2], self.stop_pose[:2]) > .30:
            raise RuntimeError('The rover was pushed out of place while the boom or bucket moved')
        if self.dig:
            (boom, bucket), done = self.cycle.tick(packet, now)
            self.state = f'{name}_{self.cycle.state}'
            if not done:
                return MissionCommand(boom=boom, bucket=bucket, implements=True)
        else:
            self.state = f'{name}_REHEARSAL_STOP'
            if now - self.worked_at < 1.:
                return MissionCommand()
        bucket = self.bucket(self.stop_pose)
        self.drops.append((self.leg, internal_to_rulebook(*bucket, self.cfg['arena_height_m'])))
        nav.hold_map = False
        nav.navigator.follower.reset(now)
        nav.navigator.mapper.leave_work_spot(bucket, hole=self.leg == 'excavation' and self.dig,
                                             mark=not self.cfg['corridor_practice']['active'])  # a floor keeps no holes or piles
        if self.leg == 'excavation':
            self._new_leg('dump', now)
            self.spot = self.berm
        else:
            self.rounds += 1
            self.shortest_round = min(self.shortest_round, now - self.round_began)
            self.round_began = now
            self._new_leg('excavation' if self._another_round(now) else 'start', now)
        self.route = None
        nav.save_map()
        self.state = f'TRAVEL_{self.leg.upper()}'
        return MissionCommand()
