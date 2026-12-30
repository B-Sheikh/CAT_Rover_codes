"""Resolve the surveyed work points and sequence a repeatable excavation mission."""
from dataclasses import dataclass
import math

from arena_frame import heading_rulebook_to_internal, internal_to_rulebook, rulebook_to_internal
from competition_arena import berm_bounds, inside_rect, numbers
from excavation_cycle import ExcavationCycle, validate_drop_recipe, validate_recipe


EXCAVATION_POINT_RULEBOOK = (8.0, 2.5)
DROP_POINT_RULEBOOK = (1.0, 4.0)
TEST_EXCAVATION_POINT_RULEBOOK = (3.15, 1.0)
TEST_DROP_POINT_RULEBOOK = (0.6, 2.8)


def work_points(cfg):
    """Use the configured fixed competition stations in arena coordinates."""
    tags = cfg['assumed_samples']['tag_map']
    if len(tags) != 2 or {tag['id'] for tag in tags} != {0, 1}:
        raise ValueError('Configure exactly AprilTags 0 and 1 at the start corner')
    width, height = cfg['arena_width_m'], cfg['arena_height_m']
    margin = math.hypot(cfg['body_length_m'], cfg['body_width_m']) / 2 + cfg['margin_m']
    zones = cfg['arena_zones_rulebook']
    sections = {'excavation': {'x_min': zones['excavation_x_min'], 'x_max': width, 'y_min': 0., 'y_max': height},
                'drop': zones['construction']}
    test_mode = cfg.get('camera_test_mode', False)
    goals_xy = ({'excavation': TEST_EXCAVATION_POINT_RULEBOOK, 'drop': TEST_DROP_POINT_RULEBOOK}
                if test_mode else
                {'excavation': EXCAVATION_POINT_RULEBOOK, 'drop': DROP_POINT_RULEBOOK})
    goals = {}
    for name, point in goals_xy.items():
        if not (margin <= point[0] <= width - margin and margin <= point[1] <= height - margin):
            raise ValueError(f'Configured {name} point is outside the arena boundary')
        if not inside_rect(point, sections[name]):
            raise ValueError(f'Configured {name} point is outside its assigned competition zone')
        goals[name] = rulebook_to_internal(*point, height)
    if math.dist(*goals.values()) <= 2 * max(cfg['goal_tolerance_m'], cfg['grid_resolution_m']):
        raise ValueError('Excavation and drop need distinct arrival areas')
    return goals


@dataclass(frozen=True)
class MissionCommand:
    wheels: tuple = (0., 0.)
    boom: int = 0
    bucket: int = 0
    implements: bool = False


class CameraMission:
    def __init__(self, cfg, now, *, round_limit=1, duration_s=None):
        self.cfg = cfg
        self.goals = work_points(cfg)
        recipe = cfg['competition_recipe']
        self.recipes = {'excavation': validate_recipe(recipe), 'drop': validate_drop_recipe(recipe)}
        if not self.recipes['drop']:
            raise ValueError('Verify and configure an open-bucket step for unloading')
        self.headings = {}
        for name in self.goals:
            heading = recipe.get(f'{name}_heading_clockwise_deg')
            if heading is not None:
                if type(heading) not in (int, float) or not math.isfinite(heading) or abs(heading) > 360:
                    raise ValueError(f'{name} heading must be in clockwise degrees')
                self.headings[name] = heading_rulebook_to_internal(math.radians(heading))
        self.berm = berm_bounds(cfg)
        self.dump_offset = cfg['competition_dump_offset_m']
        if not numbers(self.dump_offset, 2) or 'drop' not in self.headings:
            raise ValueError('Enter the measured discharge offset and drop heading')
        if not self._allowed_station((*self.goals['drop'], self.headings['drop']), 'drop'):
            raise ValueError('The drop goal and heading place the measured discharge outside the berm target')
        if round_limit is not None and (type(round_limit) is not int or round_limit < 1):
            raise ValueError('Enter a positive whole number of rounds or None for continuous cycling')
        max_duration = cfg['competition_run_limit_s']
        if duration_s is None:
            duration_s = max_duration
        if type(duration_s) not in (int, float) or not 0 < duration_s <= max_duration:
            raise ValueError(f'Enter a time limit greater than zero and at most {max_duration:g} seconds')
        self.round_limit = round_limit
        self.deadline = now + duration_s
        self.leg = 'excavation'
        self.state = 'WAIT_TAG_LOCK'
        self.rounds = 0
        self.finished = False
        self.home = None
        self.cycle = None
        self.still_since = None
        self.best_distance = math.inf
        self.last_progress = now
        self.waiting_since = None
        self.next_leg = 'excavation'
        self.pan_servo_enabled = bool(cfg['assumed_samples'].get('pan_servo_enabled'))
        self.startup_spin = not self.pan_servo_enabled
        self.spin_origin = None
        self.spin_previous_yaw = None
        self.spin_start_yaw = None
        self.spin_segment = 0
        self.spin_progress = 0.0
        self.active_excavation_goal = self.goals['excavation']
        self.dig_unsettled_since = None
        self.post_raise_until = None
        self.pending_advance = None

    @property
    def goal(self):
        if self.leg == 'tags':
            return self.home[:2]
        if self.leg == 'excavation':
            return self.active_excavation_goal
        return self.goals[self.leg]

    def _allowed_station(self, pose, leg):
        x, y, yaw = pose
        zones = self.cfg['arena_zones_rulebook']
        if leg == 'excavation':
            return x >= zones['excavation_x_min']
        if not inside_rect(internal_to_rulebook(x, y, self.cfg['arena_height_m']), zones['construction']):
            return False
        forward, left = self.dump_offset
        discharge = (x + math.cos(yaw)*forward - math.sin(yaw)*left,
                     y + math.sin(yaw)*forward + math.cos(yaw)*left)
        return inside_rect(discharge, self.berm)

    def _advance(self, leg, nav, now):
        self.leg = leg
        self.best_distance = math.inf
        self.last_progress = now
        self.waiting_since = None
        self.still_since = None
        self.dig_unsettled_since = None
        self.post_raise_until = None
        self.pending_advance = None
        self.cycle = None
        if leg == 'excavation' and self.rounds >= 1:
            picker = getattr(nav.navigator, 'next_observed_dig_site', None)
            candidate = picker(self.goals['excavation']) if callable(picker) else None
            xmin = self.cfg['arena_zones_rulebook']['excavation_x_min'] + self.cfg['goal_tolerance_m']
            if candidate is not None and candidate[0] >= xmin:
                self.active_excavation_goal = candidate
            else:
                margin = math.hypot(self.cfg['body_length_m'], self.cfg['body_width_m']) / 2 + self.cfg['margin_m']
                width, height = self.cfg['arena_width_m'], self.cfg['arena_height_m']
                step = max(2 * self.cfg['goal_tolerance_m'], 0.45)
                gx, gy = self.active_excavation_goal
                alt_y = gy + step if gy + step <= height - margin else gy - step
                if margin <= alt_y <= height - margin:
                    self.active_excavation_goal = (max(gx, xmin), alt_y)
                else:
                    alt_x = gx - step if gx - step >= xmin else min(width - margin, gx + step)
                    self.active_excavation_goal = (alt_x, gy)
            self.goals['excavation'] = self.active_excavation_goal
        nav.navigator.follower.reset(now)
        self.state = f'TRAVEL_{leg.upper()}'

    def tick(self, nav, packet, now, *, drive_ready):
        if self.finished:
            return MissionCommand()
        if now >= self.deadline:
            self.finished = True
            self.state = 'TIME_LIMIT_REACHED'
            return MissionCommand()
        self.state = nav.observe(packet, now)
        if self.state == 'RELOCALIZING_CAMERA':
            # Keep the rover stopped without penalizing route progress while the camera sweeps.
            self.last_progress = now
            self.waiting_since = None
            return MissionCommand()
        if self.state != 'LOCALIZED_STOPPED':
            return MissionCommand()
        if self.home is None:
            self.home = tuple(nav.ekf.state[:3])
            self.last_progress = now
        if not drive_ready:
            self.state = 'ARMING'
            return MissionCommand()

        navigator = nav.navigator
        pose = tuple(nav.ekf.state[:3])
        if self.post_raise_until is not None:
            if now < self.post_raise_until:
                self.state = f'{self.leg.upper()}_CLEAR_SETTLE'
                return MissionCommand()
            pending = self.pending_advance
            self.post_raise_until = None
            self.pending_advance = None
            if pending is not None:
                self._advance(pending, nav, now)
                return MissionCommand()
        if self.startup_spin:
            if self.spin_origin is None:
                self.spin_origin = pose[:2]
                self.spin_previous_yaw = pose[2]
                self.spin_start_yaw = pose[2]
                self.state = 'STARTUP_SPIN'
            else:
                self.spin_progress += math.atan2(
                    math.sin(pose[2] - self.spin_previous_yaw),
                    math.cos(pose[2] - self.spin_previous_yaw))
                self.spin_previous_yaw = pose[2]
            drift = math.dist(pose[:2], self.spin_origin)
            if drift > .10 or nav.ekf.position_std > .15:
                raise RuntimeError('Startup spin stopped: localization drift or uncertainty exceeded limit')
            if self.spin_progress >= math.tau - math.radians(8):
                self.startup_spin = False
                self.state = 'STARTUP_SPIN_COMPLETE'
                self.best_distance = math.inf
                self.last_progress = now
                navigator.follower.reset(now)
            else:
                step = math.radians(30)
                target_yaw = self.spin_start_yaw + min(math.tau, (self.spin_segment + 1) * step)
                wheels, turn_state = navigator.align(
                    nav.ekf, nav.scan, target_yaw, *nav.measured_motion, allow_arc=False)
                if turn_state == 'ALIGN_BLOCKED':
                    raise RuntimeError('Startup spin stopped: LiDAR reported an uncleared chassis sweep')
                if turn_state == 'ALIGNED':
                    self.spin_segment += 1
                self.state = 'STARTUP_SPIN' if turn_state == 'ALIGN' else 'STARTUP_SPIN_SETTLING'
                return MissionCommand(wheels=wheels)

        distance = math.dist(pose[:2], self.goal)
        if self.cycle is not None:
            if (distance > self.cfg['goal_tolerance_m'] or not self._allowed_station(pose, self.leg)
                    or not navigator.station_clear(pose, self.goal)
                    or nav.ekf.position_std > .15):
                raise RuntimeError('Lost verified stationary pose during the implement sequence')
            if not nav.stationary:
                # Allow brief chassis vibration while digging or opening the bucket.
                if self.dig_unsettled_since is None:
                    self.dig_unsettled_since = now
                elif now - self.dig_unsettled_since > .75:
                    raise RuntimeError('Lost verified stationary pose during the implement sequence')
            else:
                self.dig_unsettled_since = None
            (boom, bucket), done = self.cycle.tick(packet, now)
            if not done:
                self.state = f'{self.leg.upper()}_{self.cycle.state}'
                return MissionCommand(boom=boom, bucket=bucket, implements=True)
            if self.leg == 'drop':
                self.rounds += 1
                if self.round_limit is not None and self.rounds >= self.round_limit:
                    self.finished = True
                    self.state = 'ROUNDS_COMPLETE'
                    return MissionCommand()
                next_leg = 'excavation'
            else:
                navigator.mark_dig_site_used(self.goal)
                next_leg = 'drop'
            self.next_leg = next_leg
            # Get a new absolute fix after unloading when drift is building.
            revisit_tags = next_leg == 'excavation' and nav.ekf.position_std > .12
            if revisit_tags and self.pan_servo_enabled and callable(getattr(nav, 'request_tag_validation', None)):
                nav.request_tag_validation('post_drop_validation')
                target_leg = next_leg
            else:
                target_leg = 'tags' if revisit_tags else next_leg
            if self.leg == 'excavation':
                self.cycle = None
                self.pending_advance = target_leg
                self.post_raise_until = now + .25
                self.state = 'EXCAVATION_CLEAR_SETTLE'
                return MissionCommand()
            self._advance(target_leg, nav, now)
            return MissionCommand()

        if packet.implements_armed or packet.boom_output_pwm or packet.bucket_output_pwm:
            self.state = 'WAIT_EXCAVATOR_DISARM'
            return MissionCommand()
        if distance > self.cfg['goal_tolerance_m']:
            self.still_since = None
            if distance < self.best_distance - .04:
                self.best_distance, self.last_progress = distance, now
            if now - self.last_progress > self.cfg['no_progress_timeout_s']:
                raise RuntimeError(f'No progress toward {self.leg} within the configured timeout')
            wheels, detail = navigator.step(nav.ekf, nav.scan, self.goal, now, *nav.measured_motion)
            self.state = f'{self.leg.upper()}_{detail}'
            return MissionCommand(wheels=wheels)

        self.waiting_since = now if self.waiting_since is None else self.waiting_since
        if now - self.waiting_since > self.cfg['navigation_route_wait_timeout_s']:
            raise RuntimeError(f'Could not align, settle, or verify clearance at {self.leg}')
        heading = self.home[2] if self.leg == 'tags' else self.headings.get(self.leg)
        if heading is not None:
            wheels, state = navigator.align(
                nav.ekf, nav.scan, heading, *nav.measured_motion, allow_arc=False)
            if state != 'ALIGNED':
                self.still_since = None
                self.state = f'{self.leg.upper()}_{state}'
                return MissionCommand(wheels=wheels)
        if not nav.stationary:
            self.still_since = None
        elif self.still_since is None:
            self.still_since = now
        if self.still_since is None or now - self.still_since < .3:
            self.state = f'{self.leg.upper()}_SETTLING'
            return MissionCommand()
        if self.leg == 'tags':
            if (nav.localization.last_tag is not None and nav.localization.last_tag >= self.still_since
                    and nav.ekf.position_std <= .10):
                self._advance(self.next_leg, nav, now)
            else:
                self.state = 'WAIT_TAG_REACQUISITION'
            return MissionCommand()
        if (not self._allowed_station(pose, self.leg) or not navigator.station_clear(pose, self.goal)
                or nav.ekf.position_std > .15):
            self.state = f'{self.leg.upper()}_WAIT_CLEARANCE'
            return MissionCommand()
        self.cycle = ExcavationCycle(self.recipes[self.leg])
        self.state = f'{self.leg.upper()}_ARM_EXCAVATOR'
        return MissionCommand(implements=True)
