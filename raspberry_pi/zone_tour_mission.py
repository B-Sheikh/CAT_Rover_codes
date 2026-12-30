"""AprilTag-localized, wheel-only route: start, excavation, dump, start."""
import math

from arena_frame import rulebook_to_internal
from competition_arena import validate_zones


def zone_tour_points_rulebook(cfg):
    """Choose safe interior centres from the measured arena zone boundaries."""
    validate_zones(cfg)
    width, height = cfg['arena_width_m'], cfg['arena_height_m']
    margin = math.hypot(cfg['body_length_m'], cfg['body_width_m']) / 2 + cfg['margin_m']
    zones = cfg['arena_zones_rulebook']
    # Without reverse the rover turns around here by swinging one track width sideways.
    turning = cfg['track_width_m'] if cfg.get('forward_only') else 0.
    excavation = {'x_min': zones['excavation_x_min'], 'x_max': width - turning,
                  'y_min': 0., 'y_max': height}
    dump = zones['construction']

    def safe_centre(bounds, name):
        x_min, x_max = bounds['x_min'] + margin, bounds['x_max'] - margin
        y_min, y_max = bounds['y_min'] + margin, bounds['y_max'] - margin
        if x_min >= x_max or y_min >= y_max:
            # Larger chassis (up to 1.5 x 0.75 m) may exceed the conservative diagonal
            # margin inside a 1.5 m band; fall back to the zone centre only when the
            # narrower side of the chassis still fits with the safety margin.
            narrow = min(cfg['body_length_m'], cfg['body_width_m']) / 2 + cfg['margin_m']
            if (bounds['x_max'] - bounds['x_min'] <= 2 * narrow
                    or bounds['y_max'] - bounds['y_min'] <= 2 * narrow):
                raise ValueError(f'{name} zone has no room for the rover footprint and margin')
            return ((bounds['x_min'] + bounds['x_max']) / 2, (bounds['y_min'] + bounds['y_max']) / 2)
        return ((x_min+x_max)/2, (y_min+y_max)/2)

    return {'excavation': safe_centre(excavation, 'Excavation'),
            'dump': safe_centre(dump, 'Dump')}


class ZoneTourMission:
    """Visit both surveyed zones and return to the AprilTag-localized start pose."""
    legs = ('excavation', 'dump', 'start')

    def __init__(self, cfg, now, *, duration_s=None):
        self.cfg = cfg
        self.points_rulebook = zone_tour_points_rulebook(cfg)
        self.goals = {name: rulebook_to_internal(x, y, cfg['arena_height_m'])
                      for name, (x, y) in self.points_rulebook.items()}
        maximum = cfg['competition_run_limit_s']
        self.duration_s = maximum if duration_s is None else duration_s
        if type(self.duration_s) not in (int, float) or not 0 < self.duration_s <= maximum:
            raise ValueError(f'Enter a time limit greater than zero and at most {maximum:g} seconds')
        self.deadline = now + self.duration_s
        self.home = None
        self.leg_index = 0
        self.state = 'WAIT_TAG_LOCK'
        self.finished = False
        self.rounds = 0
        self.round_limit = None
        self.best_distance = math.inf
        self.last_progress = now
        self.waiting_since = None
        self.still_since = None

    @property
    def leg(self):
        return self.legs[self.leg_index]

    @property
    def goal(self):
        return self.home[:2] if self.leg == 'start' else self.goals[self.leg]

    @property
    def route_progress(self):
        return {'leg': self.leg, 'leg_number': self.leg_index + 1,
                'leg_count': len(self.legs), 'complete': self.finished}

    def tick(self, nav, packet, now, *, drive_ready):
        from camera_mission import MissionCommand

        if self.finished:
            return MissionCommand()
        if now >= self.deadline:
            self.finished = True
            self.state = 'TIME_LIMIT_REACHED'
            return MissionCommand()
        self.state = nav.observe(packet, now)
        if self.state == 'RELOCALIZING_CAMERA':
            self.last_progress = now
            self.waiting_since = None
            return MissionCommand()
        if self.state != 'LOCALIZED_STOPPED':
            return MissionCommand()
        pose = tuple(nav.ekf.state[:3])
        if self.home is None:
            self.home = pose
            self.last_progress = now
        if not drive_ready:
            self.state = 'ARMING'
            return MissionCommand()
        limit = self.cfg['zone_tour_position_std_limit_m']
        if nav.ekf.position_std > limit:
            raise RuntimeError(f'Zone tour stopped: AprilTag pose uncertainty exceeded {limit:g} m')

        distance = math.dist(pose[:2], self.goal)
        if distance > self.cfg['goal_tolerance_m']:
            self.waiting_since = self.still_since = None
            if distance < self.best_distance - .04:
                self.best_distance, self.last_progress = distance, now
            if now - self.last_progress > self.cfg['no_progress_timeout_s']:
                raise RuntimeError(f'No progress toward the {self.leg} zone within the configured timeout')
            wheels, detail = nav.navigator.step(nav.ekf, nav.scan, self.goal, now,
                                                *nav.measured_motion)
            label = 'RETURN_START' if self.leg == 'start' else f'TRAVEL_{self.leg.upper()}'
            self.state = f'{label}_{detail}'
            return MissionCommand(wheels=wheels)

        self.waiting_since = now if self.waiting_since is None else self.waiting_since
        if now - self.waiting_since > self.cfg['navigation_route_wait_timeout_s']:
            raise RuntimeError(f'Could not verify clearance at the {self.leg} zone')
        if not nav.stationary:
            self.still_since = None
            self.state = f'{self.leg.upper()}_SETTLING'
            return MissionCommand()
        if self.still_since is None:
            self.still_since = now
        if now - self.still_since < .3:
            self.state = f'{self.leg.upper()}_SETTLING'
            return MissionCommand()
        if not nav.navigator.station_clear(pose, self.goal):
            self.state = f'{self.leg.upper()}_WAIT_CLEARANCE'
            return MissionCommand()

        if self.leg_index + 1 == len(self.legs):
            self.finished = True
            self.state = 'ROUTE_COMPLETE'
            return MissionCommand()
        if callable(getattr(nav, 'request_tag_validation', None)):
            nav.request_tag_validation(f'zone_{self.leg}_validation')
        self.leg_index += 1
        self.best_distance = math.inf
        self.last_progress = now
        self.waiting_since = self.still_since = None
        nav.navigator.follower.reset(now)
        self.state = 'RETURN_START' if self.leg == 'start' else f'TRAVEL_{self.leg.upper()}'
        return MissionCommand()
