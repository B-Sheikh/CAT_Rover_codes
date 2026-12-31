"""Closed-loop 9 x 5 m open-ground tour with rendered AprilTags and simulated motors."""
from dataclasses import replace
import json
import math
from pathlib import Path
import random
import sys
import tempfile
import unittest
from unittest.mock import patch

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'raspberry_pi'), str(ROOT / 'scripts')]
from apriltag_localizer import transform
from autonomy_web import RoverControl
from commission import encoder_calibration, mount_from_views, rpy_from_matrix
from config import camera_navigation_blockers, load_config
from dual_serial_link import DualSerialLink
from keyboard_drive import KeyboardControl
from lidar import Scan
from protocol import Telemetry
from virtual_boundary import check_boundary, footprint_margin
from wheel_speed import WheelSpeedPwm

FX = 560.
CAMERA = {'resolution': [640, 480], 'camera_matrix': [[FX, 0, 320], [0, FX, 240], [0, 0, 1]], 'distortion': [0.] * 5}
REAR = np.array([[0, 0, -1], [1, 0, 0], [0, -1, 0]], float)
MOUNT = dict(zip(('x_m', 'y_m', 'z_m', 'roll_rad', 'pitch_rad', 'yaw_rad'), (-.25, 0., .35, *rpy_from_matrix(REAR))))
DICTIONARY = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)


def open_config(folder):
    cfg = json.loads((ROOT / 'raspberry_pi/config.dual.example.json').read_text())
    calibration = Path(folder) / 'camera.json'
    calibration.write_text(json.dumps(CAMERA))
    cfg.update(competition_mode=True, camera='usb', open_space_mode=True, camera_drive='usb_pwm', lidar_mode='level', encoder_sign=[-1] * 4,
               calibration_confirmed=True, hardware_confirmed=True, measurement_status='CONFIRMED',
               camera_position_std_limit_m=.4, zone_tour_position_std_limit_m=.4)
    cfg['assumed_samples'].update(imu_confirmed=True, camera_mount='fixed_rear', camera_extrinsics=MOUNT,
        webcam_width_px=640, webcam_height_px=480, camera_calibration_path=str(calibration), camera_latency_s=.08,
        camera_exposure=None, tag_size_m=.2, tag_max_range_m=3.7, tag_map=[
            {'id': 0, 'x_rulebook': .5, 'y_rulebook': 0., 'z_m': .3, 'roll_rad': math.pi/2, 'pitch_rad': 0., 'yaw_internal_rad': 0.},
            {'id': 1, 'x_rulebook': 0., 'y_rulebook': .5, 'z_m': .3, 'roll_rad': math.pi/2, 'pitch_rad': 0., 'yaw_internal_rad': math.pi/2}])
    path = Path(folder) / 'config.json'
    path.write_text(json.dumps(cfg))
    return path


def render(pose, cfg, seed=1):
    """Draw each visible tag through the pinhole model, with blur and noise."""
    image = np.full((480, 640), 120, np.uint8)
    world_camera = transform((*pose[:2], 0.), (0., 0., pose[2])) @ transform(
        [MOUNT[k] for k in ('x_m', 'y_m', 'z_m')], [MOUNT[k] for k in ('roll_rad', 'pitch_rad', 'yaw_rad')])
    size = cfg['assumed_samples']['tag_size_m']
    for tag in cfg['assumed_samples']['tag_map']:
        world_tag = transform((tag['x_rulebook'], cfg['arena_height_m'] - tag['y_rulebook'], tag['z_m']),
                              (tag['roll_rad'], tag['pitch_rad'], tag['yaw_internal_rad']))
        if (np.linalg.inv(world_tag) @ world_camera)[2, 3] <= .1:
            continue
        h = size / 2 * 1.25  # one module of white border
        corners = world_tag @ np.array([[-h, h, h, -h], [h, h, -h, -h], [0] * 4, [1] * 4], float)
        seen = np.linalg.inv(world_camera) @ corners
        if seen[2].min() < .2:
            continue
        pixels = (np.array(CAMERA['camera_matrix']) @ seen[:3] / seen[2])[:2].T
        if pixels.min() < -200 or pixels[:, 0].max() > 840 or pixels[:, 1].max() > 680:
            continue
        marker = np.pad(cv2.aruco.generateImageMarker(DICTIONARY, tag['id'], 256), 32, constant_values=255)
        source = np.array([[0, 0], [320, 0], [320, 320], [0, 320]], np.float32) - .5
        warp = cv2.getPerspectiveTransform(source, pixels.astype(np.float32))
        mask = cv2.warpPerspective(np.full((320, 320), 255, np.uint8), warp, (640, 480))
        image = np.where(mask > 127, cv2.warpPerspective(marker, warp, (640, 480), flags=cv2.INTER_AREA), image)
    image = cv2.GaussianBlur(image, (3, 3), .7).astype(np.int16) + np.random.default_rng(seed).integers(-4, 5, (480, 640))
    return image.clip(0, 255).astype(np.uint8)


class Board:
    """One ESP32 role. A deaf board reports telemetry but ignores every command."""
    def __init__(self, role, now, deaf=False):
        self.deaf, self.pwm = deaf, (0, 0)
        self.last_command = now
        self.latest = Telemetry(1000, 1, 0, 2, (0,) * 4, (0,) * 4, now, role == 2, False, 0, 0, 0, role,
            (0,) * 4 if role == 1 else None, imu_valid=role == 2, imu_yaw_rate_radps=0. if role == 2 else None,
            imu_age_ms=1 if role == 2 else None)

    def get(self):
        return self.latest

    def request_mode(self, packet, mode):
        if not self.deaf and mode != self.latest.mode:
            self.latest = replace(self.latest, mode=mode, fault=0 if mode else 2, epoch=self.latest.epoch + 1)
            self.pwm, self.last_command = (0, 0), self.clock[0]

    def send_keyboard(self, packet, left=0, right=0, boom=0, bucket=0, implements=False):
        if not self.deaf and self.latest.mode == 3:
            self.pwm, self.last_command = (left, right), self.clock[0]

    def close(self):
        pass


class World:
    """20 Hz truth model: stiction, wheel slip, gyro bias/noise, camera delay, open ground."""
    def __init__(self, case, start=(1.4, 4.3, 0.), deaf=True, obstacle=None):
        self.clock = [100.]
        self.pose, self.speed, self.travel = start, [0., 0.], [0., 0.]
        self.obstacle, self.random, self.frames, self.ticks = obstacle, random.Random(4), [], 0
        self.lowest_margin, self.worst_error = math.inf, 0.
        folder = tempfile.TemporaryDirectory()
        case.addCleanup(folder.cleanup)
        self.path = open_config(folder.name)
        self.cfg = load_config(self.path)
        for target in (patch('time.monotonic', lambda: self.clock[0]), patch('camera_navigation.threading.Thread'),
                       patch('camera_capture.NewestCamera'), patch('lidar.Lidar')):
            made = target.start()
            case.addCleanup(target.stop)
            if target.attribute == 'NewestCamera':
                self.camera = made.return_value
            if target.attribute == 'Lidar':
                self.lidar = made.return_value
        self.camera.error = None
        self.wheels, self.excavator = Board(1, 100.), Board(2, 100., deaf)
        self.wheels.clock = self.excavator.clock = self.clock
        boards = iter((self.wheels, self.excavator))
        self.link = DualSerialLink('/w', '/a', link_factory=lambda _: next(boards), clock=lambda: self.clock[0])
        self.control = RoverControl(KeyboardControl(), self.path)
        self.sense()

    def yaw_rate(self):
        return .7 * (self.speed[1] - self.speed[0]) / self.cfg['track_width_m']

    def sense(self):
        now = self.clock[0]
        self.frames.append((now, self.pose))
        if self.ticks % 2:
            return
        ms = round(now * 1000)
        encoder = lambda metres: round(-metres / (math.pi * .12) * 600) & 0xffffffff
        counts = (encoder(self.travel[0]),) * 2 + (encoder(self.travel[1]),) * 2
        # What the rover really turned, whoever turned it; the encoders cannot tell.
        turned = math.remainder(self.pose[2] - getattr(self, 'gyro_yaw', self.pose[2]), math.tau)
        self.gyro_yaw = self.pose[2]
        rate = turned / .1 + .01 + self.random.gauss(0, .004)
        left, right = self.wheels.pwm
        self.wheels.latest = replace(self.wheels.latest, ms=ms, received=now, wheel_output_pwm=(left, left, right, right))
        self.excavator.latest = replace(self.excavator.latest, ms=ms, received=now, counts=counts, imu_yaw_rate_radps=rate)
        points = ()
        if self.obstacle:
            x, y, yaw = self.pose
            dx, dy = self.obstacle[0] - x, self.obstacle[1] - y
            points = tuple((math.cos(yaw)*dx + math.sin(yaw)*dy + ox, -math.sin(yaw)*dx + math.cos(yaw)*dy + oy)
                           for ox in (-.05, 0., .05) for oy in (-.1, 0., .1))
        self.lidar.get.return_value = Scan(points, now - .05, 360., (), (now - .05,) * len(points))
        stamp, pose = self.frames[max(0, len(self.frames) - 3)]
        self.camera.get.return_value = (stamp, None)
        nav = self.control.camera_nav
        if nav:
            nearest = min(math.dist(pose[:2], (t['x_rulebook'], self.cfg['arena_height_m'] - t['y_rulebook']))
                          for t in self.cfg['assumed_samples']['tag_map'])
            nav.tags = nav.tagger.detect(render(pose, self.cfg, self.ticks), stamp) if nearest < 4.2 else []
            nav.last_detection = stamp

    def drive_speed(self, side, pwm):
        return None

    def friction(self, side):
        """PWM below which the wheels of a side stand still."""
        return 75

    def step(self):
        self.ticks += 1
        self.clock[0] += .05
        for i, pwm in enumerate(self.wheels.pwm):
            goal = self.drive_speed(i, pwm)
            if goal is None:
                goal = math.copysign(max(0, abs(pwm) - self.friction(i)) * .0045, pwm)
            self.speed[i] += (goal - self.speed[i]) * .4
        x, y, yaw = self.pose
        slip = 1 - abs(self.random.gauss(0, .015))
        # Skid steering: the chassis turns less than the wheel speeds suggest.
        v, w = sum(self.speed) / 2 * slip, self.yaw_rate()
        self.pose = (x + v*math.cos(yaw + w*.025)*.05, y + v*math.sin(yaw + w*.025)*.05, yaw + w*.05)
        self.travel = [d + s*.05 for d, s in zip(self.travel, self.speed)]
        self.sense()
        status = self.control.tick(self.link, self.link.get(), self.clock[0])
        self.lowest_margin = min(self.lowest_margin, footprint_margin(self.pose, self.cfg))
        nav = self.control.camera_nav
        if nav and nav.localization.locked:
            self.worst_error = max(self.worst_error, math.dist(nav.ekf.state[:2], self.pose[:2]))
        return status

    def start(self):
        self.step()
        self.control.accept({'op': 'camera_start', 'session': 'test', 'seq': 1, 'stamp': self.clock[0]})

    def run(self, seconds):
        self.start()
        for _ in range(round(seconds / .05)):
            self.step()
            if not self.control.camera_active:
                break
        return self.control.camera_notice


class OpenSpaceTests(unittest.TestCase):
    def test_full_tour_with_deaf_excavator_board_stays_inside_boundary(self):
        world = World(self)
        self.assertEqual(camera_navigation_blockers(world.cfg, route_only=True), [])
        result = world.run(420)
        print(f'\ntour: {result}, {world.clock[0]-100:.0f} s, lowest boundary margin {world.lowest_margin:.2f} m, '
              f'worst localization error {world.worst_error:.2f} m, final pose {[round(v, 2) for v in world.pose]}')
        self.assertEqual(result, 'ROUTE_COMPLETE')
        self.assertGreater(world.lowest_margin, 0.)
        self.assertLess(world.worst_error, .30)
        self.assertLess(math.dist(world.pose[:2], (1.4, 4.3)), .4)
        for _ in range(4):
            world.step()
        self.assertEqual(world.wheels.pwm, (0, 0))

    def test_obstacle_on_open_ground_is_not_touched(self):
        world = World(self, obstacle=(3., 3.3))
        nearest, furthest = [math.inf], [0.]
        original = world.step
        def step():
            status = original()
            nearest[0] = min(nearest[0], math.dist(world.pose[:2], world.obstacle))
            furthest[0] = max(furthest[0], world.pose[0])
            return status
        world.step = step
        result = world.run(60)
        print(f'\nobstacle: {result or "still driving"}, furthest x={furthest[0]:.2f}, nearest centre distance {nearest[0]:.2f} m')
        self.assertGreater(nearest[0], .32)
        self.assertGreater(furthest[0], 3.5, 'Rover should drive around an isolated obstacle')

    def test_wrong_encoder_sign_stops_instead_of_running_away(self):
        world = World(self)
        world.cfg['encoder_sign'] = [1] * 4
        raw = json.loads(world.path.read_text())
        raw['encoder_sign'] = [1] * 4
        world.path.write_text(json.dumps(raw))
        self.assertRegex(world.run(60), 'backwards|slip|Virtual boundary')
        self.assertLess(world.pose[0], 2.2)

    def test_boundary_vetoes_crossing_but_allows_leaving_the_edge(self):
        cfg = load_config(ROOT / 'raspberry_pi/config.dual.example.json')
        self.assertAlmostEqual(footprint_margin((1., 1., 0.), cfg), min(1 - cfg['body_length_m']/2, 1 - cfg['body_width_m']/2))
        near = (9 - cfg['body_length_m']/2 - .05, 2.5, 0.)
        with self.assertRaisesRegex(RuntimeError, 'would cross'):
            check_boundary(near, .12, .12, (0., 0.), cfg)
        check_boundary(near, -.12, -.12, (0., 0.), cfg)
        with self.assertRaisesRegex(RuntimeError, 'would cross'):
            check_boundary(near, 0., 0., (.12, 0.), cfg)
        with self.assertRaisesRegex(RuntimeError, 'uncertainty'):
            check_boundary((9., 2.5, 0.), 0., 0., (0., 0.), cfg)

    def test_speed_control_raises_pwm_and_reports_dead_encoders(self):
        cfg = load_config(ROOT / 'raspberry_pi/config.dual.example.json')
        drive = WheelSpeedPwm(cfg)
        first = drive.step((.12, .12), (0., 0.), 0.)
        for i in range(1, 30):
            output = drive.step((.12, .12), (0., 0.), i * .05)
        self.assertGreater(output[0], first[0] + 20)
        self.assertLessEqual(output[0], cfg['camera_drive_max_pwm'])
        self.assertEqual(drive.step((0., 0.), (0., 0.), 1.5), (0, 0))
        with self.assertRaisesRegex(RuntimeError, 'no movement'):
            for i in range(70):
                drive.step((.12, .12), (0., 0.), 2 + i * .05)

    def test_commissioning_maths_recovers_signs_scale_and_camera_mount(self):
        self.assertEqual(encoder_calibration((0, 5, 0, 0xffffffff), (0xfffff9c8, 0xfffff9cd, 1592, 1591), 1., [.12] * 4),
                         ([-1, -1, 1, 1], [600.2] * 4))
        with self.assertRaisesRegex(ValueError, 'Too few'):
            encoder_calibration((0,) * 4, (1592, 1592, 0, 1592), 1., [.12] * 4)
        with tempfile.TemporaryDirectory() as folder:
            cfg = load_config(open_config(folder))
        pose = (1.5, 4.4, .05)
        from apriltag_localizer import AprilTagDecoder
        corners = AprilTagDecoder([1]).detect(render(pose, cfg))[1]
        found = mount_from_views([corners], pose, next(t for t in cfg['assumed_samples']['tag_map'] if t['id'] == 1),
                                 .2, CAMERA, 5.)
        for key in ('x_m', 'y_m', 'z_m'):
            self.assertAlmostEqual(found[key], MOUNT[key], delta=.08)
        self.assertLess(abs(math.remainder(found['yaw_rad'] - MOUNT['yaw_rad'], math.tau)), .05)


if __name__ == '__main__':
    unittest.main()
