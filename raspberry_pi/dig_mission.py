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
from excavation_cycle import ExcavationCycle, ExcavatorTrouble
from forward_route import AIMED_NOW, ForwardRoute, aims_at, run_poses
from keep_going import CannotGoOn, GetFree, unseen
from lidar_navigation import TrackingGapError
from tag_search import STEP_RAD, NoTagFound, TagSearch, TooClose, WheelsWeak, turn_circle
from virtual_boundary import footprint_margin

# The dashboard keys as the rover moves (tried 31 Dec 2026): I lowers the boom, K raises it,
# J closes the bucket, L opens it.
DIG_STEPS = (('lower', 'i'), ('close', 'j'), ('raise', 'k'))
DROP_STEPS = (('open', 'l'),)
RUN_UP_M = .70          # straight run toward a work spot before the bucket reaches it
BUCKET_TOLERANCE_M = .22
HOLE_SPACING_M = .55
EXIT_ROOM_M = .25, .10   # clearance while turning around to leave: wanted, then accepted
MAX_CRATERS = 20
LOST_S = 25.                # look for the lost position this long before searching for the tags again
PUT_M = .5                  # with an unknown position, stay this near to the starting place
STUCK_REST_S, STUCK_MOST = 4., 12   # motors that cannot move the rover must cool down
LOOK_S, PICTURES = 3., 8     # at every stop of the start circle
KNOWN_STEP_RAD = math.radians(100)  # with the position known there is nothing to stop for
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
        self.stuck_wheels = 0
        self.stuck_pose = None
        self.rest_until = -math.inf
        self.trouble = ''           # what it is working its way out of, for the operator
        self.lost_since = None      # looking for its own position on the way
        self.free = None            # getting out of a tight place
        self.freed = 0
        self.put_at = None          # (LiDAR odometry, place) where the first circle began
        self.arm_tries = 0
        self.arm_failed = False     # keep driving the course even if the bucket does not work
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
        self.chosen = None
        self.rejected = []          # approach directions that turned out to be blocked
        self.candidates = None
        self.exit_check = None      # search for a way back out of the work spot
        self.exit_proven = False
        self.misses = 0
        self.berm_at = 0            # other drop places tried in the same zone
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
                self._missed(now, 'no clear approach to the drop spot', nav)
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
        if not self.candidates and self.rounds and nav.navigator.mapper.holes:
            # Every spot has been dug once: the sand is loose there, so begin again.
            nav.navigator.mapper.holes.clear()
            self.candidates = None
        elif not self.candidates:
            self._missed(now, 'no clear place to dig', nav)
            nav.navigator.mapper.look_again()
            self.candidates = None

    # ---- control ----

    def tick(self, nav, packet, now, *, drive_ready):
        if self.finished:
            return MissionCommand()
        if now >= self.deadline:
            self.finished, self.state = True, 'TIME_LIMIT_REACHED'
            return MissionCommand()
        nav.navigator.pivot = self.pivot
        nav.keep_looking = True
        if self.circle_done and getattr(nav, 'course', None) and nav.localization.locked:
            nav.freeze_course()     # from here on the course does not move any more
        nav.hold_map = self.cycle is not None   # the moving boom is not an obstacle
        try:
            if self.lost_since is not None and not self._found(nav, packet, now):
                return self._work(nav, packet, now) if self.cycle is not None and drive_ready else MissionCommand()
            observed = nav.observe(packet, now)
        except LateData as exc:
            self.trouble = str(exc)
            if self.cycle is not None and drive_ready:
                return self._work(nav, packet, now)     # timed steps, and the wheels are at zero
            self.state = 'PAUSED_LATE_SENSOR_DATA'
            return MissionCommand()
        except TrackingGapError as exc:
            self.trouble = str(exc)
            if not nav.localization.locked and nav.motion.odom.landmarks.count < 30:
                self._look_around(nav, now)     # nothing mapped yet: simply look again from here
            else:
                self.lost_since = now           # keep the map and the tags seen so far
                self.route = self.free = None
                if self.search is not None:
                    self.search.mover.job = None
                self.state = 'FINDING_POSITION_AGAIN'
                if self.cycle is not None and drive_ready:
                    return self._work(nav, packet, now)
            return MissionCommand()
        if self.cycle is not None and not drive_ready:
            self.cycle.interrupted(now)
            self.state = 'ARMING'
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
        if packet.implements_armed or packet.boom_output_pwm or packet.bucket_output_pwm:
            self.state = 'WAIT_EXCAVATOR_DISARM'
            return MissionCommand()
        if self.cfg['corridor_practice']['active'] and nav.motion is not None and nav.motion.odom.unfixed > UNFIXED_M:
            raise CannotGoOn('Between bare walls the LiDAR cannot tell how far the rover has driven. '
                               'Put a few large boxes along the sides and start again')
        if now < self.rest_until:
            self.state = 'MOTORS_RESTING_BEFORE_NEXT_TRY'
            return MissionCommand()
        if self.free is not None:
            return self._get_free(nav, pose, now)
        if footprint_margin(pose, self.cfg) < -.02:
            self._make_room('outside the course edge')
            return self._get_free(nav, pose, now)
        if self.leg == 'start':
            return self._return(nav, pose, now)
        return self._drive_to_spot(nav, pose, now, packet)

    @property
    def may_reverse(self):
        return self.pivot       # only ever to turn on the spot

    def wheels_stuck(self, now, nav=None):
        """The wheels did not move at full power. Rest the motors, then try another way."""
        if self.cycle is not None:
            return False
        pose = nav.motion.odom.pose if nav is not None and nav.motion is not None else None
        if pose and self.stuck_pose and math.dist(pose[:2], self.stuck_pose[:2]) > .25:
            self.stuck_wheels = 0       # it did get further since
        self.stuck_pose = pose
        self.stuck_wheels += 1
        if self.stuck_wheels > STUCK_MOST:
            return False                # full power into blocked motors only burns them
        self.trouble = 'the wheels did not move'
        self.rest_until = now + (STUCK_REST_S if self.stuck_wheels > 1 else .5)
        self.route = self.free = None
        if self.search is not None and self.search.mover.job:
            self.search.mover.began = self.rest_until
        elif self.stuck_wheels > 1 and self.home is not None:
            self._make_room('the wheels are stuck')
        return True

    # ---- getting out of trouble ----

    def _look_around(self, nav, now, *, anywhere=False):
        """Forget the position and turn a full circle for the tags once more."""
        self.locked_at = self.free = self.lost_since = None
        if self.circle_done:
            self.circle_done, self.search, self.route = False, None, None
            self.approach, self.chosen, self.exit_check, self.closing = None, None, None, False
        if self.search is not None:
            self.search.mover.job = None
            if nav.localization.locked or self.search.seen:
                self.search.total = 0.      # the tags may be behind it by now
        nav.start_over(now, anywhere=anywhere)
        self.look_since = now
        self.state = 'LOOKING_AGAIN'

    def _found(self, nav, packet, now):
        """Lost on the way: stand still and look for the own place on the LiDAR map."""
        self.state = 'FINDING_POSITION_AGAIN'
        if nav.find_again(packet, now):
            self.lost_since, self.trouble = None, ''
            self._restart_progress(now)
            return True
        # Around a lowered boom the view differs, but the timed steps can finish meanwhile.
        if now - self.lost_since > LOST_S and self.cycle is None:
            self._look_around(nav, now, anywhere=True)
        return False

    def _make_room(self, why):
        self.trouble = why
        self.freed += 1
        self.route = None
        self.free = GetFree(self.cfg, pivot=self.pivot, attempt=self.freed // 2)

    def _get_free(self, nav, pose, now):
        self.state = 'MAKING_ROOM'
        located = nav.localization.locked
        width, height = self.cfg['arena_width_m'], self.cfg['arena_height_m']
        keep = math.hypot(self.cfg['body_width_m'], self.cfg['body_length_m']) / 2 + .05
        craters = nav.navigator.mapper.craters
        edge = (lambda x, y: min(x, y, width - x, height - y)) if located else None
        ground = (lambda x, y: all(math.dist((x, y), c[:2]) > c[2] + keep or
                                   math.dist((x, y), c[:2]) > math.dist(pose[:2], c[:2]) for c in craters)) if located else None
        hidden = (lambda doubt, fenced: unseen(pose, [(x, y, r - .08) for x, y, r in craters], (width, height) if fenced else None, doubt)) if located else None
        if not located and self.home is None:
            # Somewhere in the start area, course edge unknown: stay near the place it was put.
            odom, here = nav.motion.odom, nav.motion.odom.pose
            if self.put_at is None or self.put_at[0] is not odom:
                self.put_at = odom, here[:2]
            origin = self.put_at[1]
            ground = lambda x, y: math.dist((x, y), origin) < max(PUT_M, math.dist(here[:2], origin) - .02)
        wheels = self.free.step(pose if located else nav.motion.odom.pose, nav.measured_motion if located else
                                (nav.motion.odom.v, nav.motion.odom.w), nav.scan.points, now, edge=edge, ground=ground, hidden=hidden)
        if wheels is None:
            self.free, self.route = None, None
            self._restart_progress(now)
            return MissionCommand()
        return MissionCommand(wheels=wheels)

    def carry_on(self, reason, now):
        """Something unexpected went wrong. Drop the plan of the moment, keep the task."""
        self.trouble = reason
        self.route = self.free = None
        self.exit_check = None
        if self.approach is not None and not self.closing:
            self.approach = None
        if self.cycle is not None:
            self.cycle.interrupted(now)
        if self.search is not None:
            self.search.mover.job = None
            self.look_since = now
        return True

    @property
    def berth(self):
        """The drop spot, or another place in the same zone after it could not be reached."""
        if not self.berm_at:
            return self.berm
        zone = self.cfg['arena_zones_rulebook']['construction']
        places = []
        for i in range(-6, 7):
            for j in range(-6, 7):
                x, y = self.settings['berm_xy'][0] + .15*i, self.settings['berm_xy'][1] + .15*j
                dx, dy = BERM_WIDTH_M / 2 - .3, BERM_DEPTH_M / 2 - .2
                if all(inside_rect(p, zone) for p in ((x - dx, y - dy), (x + dx, y + dy))):
                    places.append((math.hypot(i, j), x, y))
        places = [p for p in sorted(places) if p[0] >= 2.] or [(0., *self.settings['berm_xy'])]
        return self._internal(places[(self.berm_at - 1) * 3 % len(places)][1:])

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
            self.put_at = odom, odom.pose[:2]
            self.search = TagSearch(self.cfg, pivot=self.pivot)
            self.search.begin_turn(odom.pose, points, now)
        if now < self.rest_until:
            self.state = 'MOTORS_RESTING_BEFORE_NEXT_TRY'
            return MissionCommand()
        search = self.search
        self.state = (f'TURNING_360_{min(360, round(math.degrees(search.total)))}_DEGREES_DONE_'
                      + ('POSITION_FIXED' if locked else 'LOOKING_FOR_TAGS'))
        if search.mover.job:
            self.look_since = now
            try:
                wheels = search.step(odom.pose, (odom.v, odom.w), points, now)
            except (TooClose, WheelsWeak) as exc:
                search.mover.job = None
                if locked:
                    self.circle_done = True     # the position is known; the rest is a bonus
                    return MissionCommand()
                self._make_room(str(exc))
                if isinstance(exc, WheelsWeak):
                    self.rest_until = now + STUCK_REST_S
                return MissionCommand()
            self.pictures = set()
            return MissionCommand() if wheels is None else MissionCommand(wheels=wheels)
        if self.free is not None:
            command = self._get_free(nav, tuple(nav.ekf.state[:3]), now)
            self.look_since, self.pictures = now, set()
            return command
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
        if looked > 8. or nav.tags_noted(now) if seen else ready:
            try:
                search.begin_turn(odom.pose, points, now)
            except NoTagFound as exc:
                if nav.one_tag_must_do():
                    self.circle_done = True
                    return MissionCommand()
                # Another place shows another side of whatever hides the tags.
                self.search = TagSearch(self.cfg, pivot=self.pivot)
                self.search.side = -search.side
                self._make_room(str(exc))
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

    def _drive_to_spot(self, nav, pose, now, packet):
        name = 'EXCAVATION' if self.leg == 'excavation' else 'DUMP'
        if self.arrived_at is not None:
            self.state = f'{name}_SETTLING'
            if not self._settled(nav, now):
                return MissionCommand()
            if math.dist(self.bucket(pose), self.spot) <= BUCKET_TOLERANCE_M:
                self.stop_pose = pose
                self.worked_at = now
                self.arm_tries = 0
                self.arm_failed = self.dig and not packet.implements_enabled
                steps = DIG_STEPS if self.leg == 'excavation' else DROP_STEPS
                self.cycle = ExcavationCycle([(step, key, self.settings[f'{step}_s']) for step, key in steps])
                self.state = f'{name}_ARM_EXCAVATOR'
                return MissionCommand(implements=self.dig and not self.arm_failed)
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
                self.rejected.append(self.approach if self.chosen is None else self.chosen)
                self.approach, self.chosen, self.closing = None, None, False
                return MissionCommand()
        if not self.closing:
            stage = self._run_poses(self.approach)[-1][:2]
            if not self._run_clear(nav, self.approach):
                self.approach = None      # the LiDAR has since seen something there
                self.state = f'{name}_CHOOSING_APPROACH'
                return MissionCommand()
            target = (*self.spot, self.reach, self.approach)
            if not (aims_at(pose, target, AIMED_NOW)
                    and nav.navigator.mapper.grid.poses_clear(run_poses(pose, target)).all()):
                return self._go(nav, pose, stage, now, f'TRAVEL_{name}', yaw=self.approach, target=target)
            self.chosen = self.approach     # what to rule out if this fails
            self.approach = math.atan2(self.spot[1] - pose[1], self.spot[0] - pose[0])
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

    def _go(self, nav, pose, goal, now, label, *, yaw=None, run_in=False, target=None):
        distance = math.dist(pose[:2], goal)
        if distance < self.best_distance - .04:
            self.best_distance, self.last_progress = distance, now
        if run_in:
            wheels, detail = nav.navigator.run_in(nav.ekf, goal, now, *nav.measured_motion)
        else:
            if self.route is None:
                self.route = ForwardRoute(nav.navigator)
            wheels, detail = self.route.step(nav.ekf, goal, yaw, now, *nav.measured_motion, spot=target)
        self.state = f'{label}_{detail}'
        if any(wheels) and now - self.last_progress < 1.:
            self.trouble = ''
        if any(wheels) or detail == 'PLANNING':
            self.stuck_since = None if any(wheels) else self.stuck_since
        elif self.stuck_since is None:
            self.stuck_since = now
        if (self.stuck_since is not None and now - self.stuck_since > 3.
                and nav.navigator.mapper.allow_crossing_soft()):
            self.stuck_since = now
        late = now - self.last_progress > self.cfg['no_progress_timeout_s']
        if late or self.stuck_since is not None and now - self.stuck_since > 5.:
            self._missed(now, 'the way there is blocked', nav)
            return MissionCommand()
        return MissionCommand(wheels=wheels)

    def _missed(self, now, why, nav):
        """Drive around and try another direction; the time limit ends it, not a few bad tries."""
        self.misses += 1
        self.trouble = why
        if self.approach is not None:
            self.rejected.append(self.approach if self.chosen is None else self.chosen)
        if self.leg == 'start' and self.misses > 14:
            self.arrived_at = now       # the work is done; the start itself is occupied
            return
        if self.misses % 3 == 0:
            # Perhaps something moved, or the map is wrong: look at everything afresh.
            nav.navigator.mapper.look_again()
            nav.navigator.mapper.allow_crossing_soft()
            self.rejected = []
        if self.leg == 'dump' and self.misses % 6 == 0:
            self.berm_at += 1
            self.spot = self.berth
        self.approach, self.chosen, self.closing = None, None, False
        self._restart_progress(now)
        if self.misses % 2 == 0 or not nav.navigator.mapper.grid.pose_clear(tuple(nav.ekf.state[:3])):
            self._make_room(why)

    def _settled(self, nav, now):
        if now - self.arrived_at > self.cfg['navigation_route_wait_timeout_s']:
            return True     # no motor power for so long: only the measurement is restless
        if not nav.stationary:
            self.still_since = None
            return False
        self.still_since = self.still_since or now
        return now - self.still_since >= .4

    def _work(self, nav, packet, now):
        """Run the timed boom and bucket steps with the wheels held at zero."""
        name = 'EXCAVATION' if self.leg == 'excavation' else 'DUMP'
        if packet.wheel_output_pwm and any(packet.wheel_output_pwm):
            return MissionCommand()     # wait until the wheels are really off
        if self.dig and not self.arm_failed:
            try:
                (boom, bucket), done = self.cycle.tick(packet, now)
            except ExcavatorTrouble as exc:
                self.trouble = str(exc)
                self.arm_tries += 1
                self.cycle.interrupted(now)
                self.arm_failed = self.arm_tries > 6
                return MissionCommand()
            self.state = f'{name}_{self.cycle.state}'
            if not done:
                return MissionCommand(boom=boom, bucket=bucket, implements=True)
        else:
            self.state = f'{name}_REHEARSAL_STOP' if not self.dig else f'{name}_BUCKET_NOT_ANSWERING'
            if now - self.worked_at < 1.:
                return MissionCommand()
        bucket = self.bucket(self.stop_pose)
        self.trouble, self.freed = '', 0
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
