"""The rover as measured: 40 x 34 cm, LiDAR over the front axle, as many rounds as the time allows."""
import json
import os
from pathlib import Path
import math
import sys
import unittest

import numpy as np
from unittest.mock import patch

sys.path[:0] = [str(Path(__file__).resolve().parents[1] / 'raspberry_pi')]
import test_open_space_navigation as open_space
from test_dig_mission import landmarks
from config import load_config
from lidar import convert_scan
from practice_arena import choose
from test_corridor_practice import CorridorWorld
from test_dig_mission import BODY_BLOCKS, DigWorld
from test_rough_start import approximate
from test_wheel_board_only import OPEN_CAST as landmarks_open

AHEAD = .14     # LiDAR ahead of the turning centre
SHAPE = dict(body_length_m=.40, body_width_m=.34, lidar_x_m=AHEAD, lidar_frame_masks=[[-.23, -.22, AHEAD, .22]])
CAMERA_MOUNT = dict(x_m=.0914 + AHEAD, y_m=.0703, z_m=.5645, roll_rad=-1.7385, pitch_rad=-.1042, yaw_rad=-1.5373)


def measured(case, world, sign):
    change = patch.dict(open_space.MOUNT, CAMERA_MOUNT)
    change.start()
    case.addCleanup(change.stop)
    raw = json.loads(world.path.read_text())
    raw.update(SHAPE, margin_m=float(os.environ.get('MARGIN', .08)))
    raw['pivot_centres'] = {'left': [-.05, -.12], 'right': [-.10, -.26]}
    raw['turn_pwm_per_radps'] = float(os.environ.get('TURN', 270))
    raw['camera_drive_max_pwm'] = int(os.environ.get('CEILING', 255))
    raw['dig_mission']['rounds'] = int(os.environ.get('ROUNDS', 0))
    raw['assumed_samples']['camera_extrinsics'] = dict(CAMERA_MOUNT)
    for tag in raw['assumed_samples']['tag_map']:
        tag['z_m'] = .41
    world.path.write_text(json.dumps(raw))
    approximate(world, sign)


def stiff_floor(world):
    """As on the real floor: one side alone does not turn the rover."""
    def friction(side):
        mine, other = world.wheels.pwm[side], world.wheels.pwm[1 - side]
        return 260 if not other else 100 if mine * other < 0 else 75
    world.friction = friction


def weak_right_reverse(world):
    """Log of 31 Dec 2026: at -200 the right side hardly moves backwards."""
    world.drive_speed = lambda side, pwm: -max(0, -pwm - 150) * .0012 if side == 1 and pwm < 0 else None


def as_logged(world):
    """Speed and turning as fitted to the mission logs of 31 Dec 2026, turning far less than expected."""
    def speeds(side, _):
        left, right = (p if abs(p) >= 45 else 0 for p in world.wheels.pwm)
        turn = .0015 * (right - left)
        ahead = .00176 * (left + right) / 2
        if left * right < 0:        # on the spot, about a point beside the middle
            ahead = turn * (-.12 if turn > 0 else -.26)
        half = turn * world.cfg['track_width_m'] / .7 / 2
        return ahead + (half if side else -half)
    world.drive_speed = speeds


def scaled(world, factor):
    """Change what the motors do; `factor(side, seconds since the start)` multiplies the speed."""
    drive, start = world.drive_speed, world.clock[0]
    world.drive_speed = lambda side, pwm: drive(side, pwm) * factor(side, world.clock[0] - start)


def weak_battery(world):
    """The battery sags: 40% less speed after five minutes."""
    scaled(world, lambda side, t: 1 - .4 * min(1., t / 300))


def weak_side(world):
    """The right side gives a fifth less."""
    scaled(world, lambda side, t: .8 if side else 1.)


def slipping(world):
    """Loose sand: grip comes and goes on each side."""
    scaled(world, lambda side, t: .8 + .25 * math.sin(t * (.9 if side else 1.3)))


def bumped(world, every=47., turn=.30):
    """A rock under a wheel turns the rover by 17 degrees within half a second, now and then."""
    step, start = world.step, world.clock[0]

    def moved():
        t = (world.clock[0] - start) % every
        if every - .5 < t and max(map(abs, world.wheels.pwm)) > 50:
            x, y, yaw = world.pose
            world.pose = x, y, yaw + turn / 10
        return step()
    world.step = moved


def tags_rarely_seen(world):
    """Glare: after the first fix the tags are recognised only one second in fifteen."""
    sense, start = world.sense, world.clock[0]

    def dim():
        sense()
        nav = world.control.camera_nav
        if nav and nav.localization.locked and (world.clock[0] - start) % 15 > 1:
            nav.tags = []
    world.sense = dim


def far_walls(world):
    """A big hall: nothing around the arena within the LiDAR's range, only rocks and tag boards."""
    def open_hall(origin, headings, obstacles, *rest):
        far = landmarks_open(origin, headings, tuple(obstacles) + ((.5, 5.1, .2), (-.1, 4.5, .2)), 99.)
        return np.where(far <= 8., far, np.inf)
    change = patch.object(landmarks, 'cast', open_hall)
    change.start()
    world.case.addCleanup(change.stop)


def noisy_lidar(world):
    """Ranges as unsteady as the real LiDAR's: 3 cm instead of 1."""
    noise = world.noise
    world.noise = type('Noise', (), {'normal': lambda self, mean, sigma, size=None: noise.normal(mean, 3 * sigma, size)})()


def sparse_lidar(world, share=None):
    """Returns lost at random until a scan holds as few as the real one's 40 to 110."""
    share = share or float(os.environ.get('SHARE', .65))
    convert, luck = landmarks.convert_scan, np.random.default_rng(11)

    def thin(raw, cfg, start, stamps):
        keep = [i for i in range(len(raw)) if luck.random() < share]
        return convert([raw[i] for i in keep], cfg, start, [stamps[i] for i in keep])
    change = patch.object(landmarks, 'convert_scan', thin)
    change.start()
    world.case.addCleanup(change.stop)


def person_behind(world):
    """Somebody follows the rover, standing where it was a moment ago."""
    cast, trail = landmarks.cast, [world.pose]

    def seen(origin, headings, obstacles, *rest):
        if math.dist(world.pose[:2], trail[-1][:2]) > .05:
            trail.append(world.pose)
        spot = next((p for p in reversed(trail) if math.dist(p[:2], world.pose[:2]) > .75), None)
        return cast(origin, headings, tuple(obstacles) + (((*spot[:2], .2),) if spot else ()), *rest)
    change = patch.object(landmarks, 'cast', seen)
    change.start()
    world.case.addCleanup(change.stop)


def carried_to_the_railing(world, spot=(2.1, 2.43, .02)):
    """As in the second run of 31 Dec 2026: it ends up 10 cm from the railing, inside its margin."""
    step, done, going, drive = world.step, [], [], world.drive_speed
    world.drive_speed = lambda side, pwm: 0. if going and not done else drive(side, pwm)

    def moved():
        result = step()
        mission = world.control.camera_mission
        if not done and mission and (going or mission.state.startswith('TRAVEL_EXCAVATION')):
            going.append(True)
            if world.control.camera_speed:      # it does not follow its commands meanwhile
                world.control.camera_speed.reset()
            x, y, yaw = world.pose
            gap = math.dist((x, y), spot[:2])
            facing = math.atan2(spot[1] - y, spot[0] - x) if gap > .03 else spot[2]
            turn = math.remainder(facing - yaw, math.tau)
            if abs(turn) > .02:         # as wheels would: turn, drive, turn
                world.pose = x, y, yaw + math.copysign(min(.015, abs(turn)), turn)
            elif gap > .03:
                world.pose = x + .012*math.cos(yaw), y + .012*math.sin(yaw), yaw
            else:
                done.append(True)
        return result
    world.step = moved


def busy_computer(world, every=9., late=.8):
    """As when the Pi was overloaded: scans and pictures stop arriving for a moment."""
    sense, start = world.sense, world.clock[0]

    def slow():
        scan, picture = world.current, world.camera.get.return_value
        sense()
        if (world.clock[0] - start) % every > every - late and scan is not None:
            world.current = world.lidar.get.return_value = scan
            world.camera.get.return_value = picture
    world.sense = slow


def sticking_wheels(world, begin=70., seconds=3.6):
    """Nothing moves for a few seconds, whatever the power."""
    usual, start = world.friction, world.clock[0]
    world.friction = lambda side: 999 if begin < world.clock[0] - start < begin + seconds else usual(side)


class MeasuredRoverTests(unittest.TestCase):
    def play(self, world, name, *troubles):
        sign, seconds = float(os.environ.get('SIGN', 1)), float(os.environ.get('SECONDS', 300))
        measured(self, world, sign)
        stiff_floor(world)
        for trouble in troubles:
            trouble(world)
        world.start('dig', duration_s=seconds)
        begin, spent, last = world.clock[0], {}, None
        while world.control.camera_active and world.clock[0] - begin < seconds + 5:
            world.step()
            mission = world.control.camera_mission
            state = (mission.state if mission else '').split('_DEGREES')[0].rstrip('0123456789_')
            spent[state] = spent.get(state, 0) + .05
            if mission and mission.rounds != last:
                last = mission.rounds
                print(f'\n{name}: round {last} done at {world.clock[0]-begin:.0f} s', end='', flush=True)
        world.report(f'measured {name} {sign:+g}, {len(world.heaps)} drops')
        if 'SPENT' in os.environ:
            print('spent', {k: round(v) for k, v in sorted(spent.items(), key=lambda kv: -kv[1]) if v >= 1})
        self.assertIn(world.control.camera_notice, ('MISSION_COMPLETE', 'TIME_LIMIT_REACHED'))
        self.assertGreater(min(world.clearance, world.lowest_margin, world.crater_gap), 0.)
        self.assertGreaterEqual(len(world.heaps), int(os.environ.get('LEAST', 2)))
        spots = world.cfg['dig_mission']
        for x, y in world.digs:
            self.assertGreaterEqual(x, world.cfg['arena_zones_rulebook']['excavation_x_min'])
        for heap in world.heaps:
            self.assertLess(math.dist(heap, spots['berm_xy']), .45)

    def test_corridor(self):
        self.play(CorridorWorld(self, start=(1.6, 1.6, float(os.environ.get('HEADING', 0.)))), 'corridor')

    def test_arena(self):
        self.play(DigWorld(self, start=(1.4, 4., float(os.environ.get('HEADING', 0.)))), 'arena')

    def test_late_sensors_only_pause_it(self):
        world = CorridorWorld(self)
        self.play(world, 'overloaded', busy_computer)
        logs = sorted((Path(world.path).parent / 'mission_logs').glob('*.jsonl'))
        lines = [json.loads(line) for line in logs[-1].read_text().splitlines()]
        self.assertIn('PAUSED_LATE_SENSOR_DATA', {line['state'] for line in lines})
        self.assertEqual((lines[-1]['state'], lines[-1]['reason']), ('ENDED', world.control.camera_notice))

    def test_sticking_wheels_are_retried(self):
        self.play(CorridorWorld(self), 'sticking', sticking_wheels)

    def test_weak_right_reverse(self):
        world = CorridorWorld(self)
        self.play(world, 'weak right reverse', weak_right_reverse)

    def test_as_logged(self):
        self.play(CorridorWorld(self), 'as logged', as_logged)

    def test_person_walking_behind(self):
        world = CorridorWorld(self)
        world.case = self
        self.play(world, 'person behind', as_logged, person_behind)

    def test_gets_away_from_the_railing(self):
        world = CorridorWorld(self)
        self.play(world, 'railing', as_logged, carried_to_the_railing)
        self.assertLess(world.lowest_margin, .12)       # it really was there

    def test_bare_walls(self):
        world = CorridorWorld(self, boxes=())
        # Whether it finishes depends on the walls; it must get going, and stop before it is lost.
        try:
            self.play(world, 'bare walls')
        except AssertionError:
            self.assertIn('Between bare walls', world.control.camera_notice)
            self.assertGreaterEqual(len(world.digs), 1)
        self.assertLess(world.worst_error, .9)
        self.assertGreater(world.lowest_margin, 0.)

    def test_own_parts_are_masked_and_the_ground_around_is_not(self):
        cfg = dict(json.loads((Path(__file__).resolve().parents[1] / 'raspberry_pi/config.example.json').read_text()),
                   lidar_self_mask_enabled=True, lidar_angle_sign=-1, lidar_yaw_deg=0, lidar_y_m=0., margin_m=.05, **SHAPE)
        own = [(15, -(a + b) / 2 % 360, r * 1000) for a, b, r in BODY_BLOCKS]
        around = [(15, 0., 150.), (15, 90., 260.), (15, 180., 420.), (15, 270., 260.)]
        scan = convert_scan(own + around, cfg, 0.)
        self.assertEqual((len(scan.points), len(scan.frame_points)), (len(around), len(own)))


if __name__ == '__main__':
    unittest.main()
