"""Few LiDAR returns must not stop the rover. Scans as recorded when it stopped, 31 Dec 2026."""
from dataclasses import replace
import json
import math
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path[:0] = [str(Path(__file__).resolve().parents[1] / 'raspberry_pi')]
from config import load_config
from course_fix import map_direction
from lidar import Scan
from lidar_navigation import LidarOdometry
from lidar_wheels import LidarWheels, lidar_motion_config
from protocol import Telemetry

ROOT = Path(__file__).resolve().parents[1]
RUNS = json.loads((ROOT / 'tests/data/thin_scans_31dec.json').read_text())


def wheels():
    cfg = load_config(ROOT / 'raspberry_pi/config.dual.example.json')
    cfg.update(open_space_mode=True, forward_only=True, lidar_odometry=True, lidar_max_m=8., max_yaw_radps=max(cfg['max_yaw_radps'], .8))
    return LidarWheels(lidar_motion_config(cfg))


def packet(now, on):
    return Telemetry(round(now * 1000), 1, 3, 0, (0,) * 4, (0,) * 4, now, wheel_output_pwm=(80, 80, -80, -80) if on else (0,) * 4)


class RecordedRuns(unittest.TestCase):
    def play(self, rows, change=lambda i, points: points, parked=0):
        tracker, missed, longest, row = wheels(), 0, 0, 0
        for i in range(parked):     # as `_collecting` does before the first move
            points = change(i, tuple((x / 100, y / 100) for x, y in zip(rows[i % 2][2][::2], rows[i % 2][2][1::2])))
            tracker.odom.gather(Scan(points, 90. + .14 * i, 0., (), ()))
        for i, (t, on, flat) in enumerate(rows):
            points = change(i, tuple((x / 100, y / 100) for x, y in zip(flat[::2], flat[1::2])))
            now = 100. + t + .1
            if on:
                tracker.powered_at = now
            if on == 2:                 # as logged: 0 off, 1 turning on the spot, 2 driving
                tracker.driven_at = now
            tracker.odom.on_the_spot = now - tracker.driven_at > .4
            scan = Scan(points, 100. + t, 0., (), ())
            try:
                if len(points) < tracker.least:
                    tracker.odom.moving = now - tracker.powered_at <= .5
                    tracker.odom.tries += 1
                    if not tracker.odom.bridge(scan):
                        raise RuntimeError('few')
                else:
                    tracker.odom.track(scan, now, tracker.powered_at, steady=True)
                row = 0
            except RuntimeError:
                missed += 1
                if tracker.odom.previous is not None:
                    row += 1
                    longest = max(longest, row)      # revolutions in a row, after the start
        return tracker, missed, longest

    def test_the_runs_that_stopped_are_tracked_without_a_miss(self):
        for name, rows in RUNS.items():
            with self.subTest(run=name):
                _, missed, _ = self.play(rows)
                self.assertEqual(missed, 0)

    def test_half_of_the_returns_missing(self):
        luck = np.random.default_rng(3)
        for name, rows in RUNS.items():
            # Only the circle: while driving the rover brakes on such scans, as it should, which
            # a recording cannot show (it moves on). `starved_lidar` missions cover that.
            rows = rows[:next((i for i, row in enumerate(rows) if row[1] == 2), len(rows))]
            with self.subTest(run=name):
                whole, _, _ = self.play(rows)
                half, _, longest = self.play(rows, lambda i, p: tuple(q for q in p if luck.random() < .5), parked=20)
                self.assertLessEqual(longest, 3)
                self.assertLess(math.dist(whole.odom.pose[:2], half.odom.pose[:2]), .15)
                self.assertLess(abs(math.remainder(whole.odom.pose[2] - half.odom.pose[2], math.tau)), math.radians(8))

    def test_walls_are_found_on_the_whole_map(self):
        for name, expected in (('214844', 2.), ('215049', 87.), ('215216', 4.)):
            tracker, _, _ = self.play(RUNS[name])
            marks = tracker.odom.landmarks
            found = math.degrees(map_direction(marks.xy[:marks.count]))
            self.assertLess(abs((found - expected + 45) % 90 - 45), 5., name)


class StandingAndTurning(unittest.TestCase):
    """A room with two walls, 40 returns per revolution."""
    def scan(self, stamp, yaw=0., count=40, at=(0., 0.)):
        luck = np.random.default_rng(int(stamp * 100))
        walls = np.r_[np.c_[luck.uniform(-2, 3, 200), np.full(200, 2.)], np.c_[np.full(200, -1.8), luck.uniform(-2, 2, 200)]]
        p = walls[luck.permutation(400)[:count]] + luck.normal(0, .01, (count, 2)) - at
        c, s = math.cos(yaw), math.sin(yaw)
        return Scan(tuple(map(tuple, p @ np.array([[c, -s], [s, c]]))), stamp, 0., (), ())

    def started(self):
        tracker = wheels()
        for i in range(26):
            tracker.update(packet(100.1 + i * .14, False), self.scan(100. + i * .14), 100.1 + i * .14)
        self.assertTrue(tracker.started, 'starts within four seconds')
        return tracker, 100. + 26 * .14

    def test_the_first_move_waits_for_landmarks(self):
        tracker = wheels()
        for i in range(12):
            if tracker.update(packet(100.1 + i * .14, False), self.scan(100. + i * .14, count=25), 100.1 + i * .14):
                self.fail('started with almost no landmarks') if tracker.odom.landmarks.count < 12 else None
        for i in range(12, 40):
            tracker.update(packet(100.1 + i * .14, False), self.scan(100. + i * .14, count=25), 100.1 + i * .14)
        self.assertTrue(tracker.started, 'and never waits for good')

    def test_empty_scans_while_parked_do_not_lose_the_place(self):
        tracker, t = self.started()
        for i in range(20):
            tracker.update(packet(t + .1, False), self.scan(t, count=3), t + .1)
            t += .14
        self.assertIsNotNone(tracker.update(packet(t + .1, False), self.scan(t), t + .1))
        self.assertLess(math.hypot(*tracker.odom.pose[:2]), .03)

    def test_a_short_gap_during_a_turn_is_bridged(self):
        tracker, t = self.started()
        yaw = 0.
        for i in range(30):
            yaw += .25 * .14
            got = tracker.update(packet(t + .1, True), self.scan(t, yaw, count=2 if i in (15, 16) else 40), t + .1)
            t += .14
            self.assertIsNotNone(got, i)
        self.assertAlmostEqual(tracker.odom.pose[2], yaw, delta=.05)

    def test_never_creeps_on_without_seeing_anything(self):
        tracker, t = self.started()
        for i in range(8):          # driving straight ahead
            tracker.update(replace(packet(t + .1, True), wheel_output_pwm=(80,) * 4), self.scan(t), t + .1)
            t += .14
        on = moved = 0
        for i in range(27):         # and then blind; a missing pose stops the motors
            got = tracker.update(replace(packet(t + .1, True), wheel_output_pwm=(80 * on,) * 4), self.scan(t, count=2), t + .1)
            on = int(got is not None)
            moved += on
            t += .14
        self.assertLessEqual(moved, 2)

    def test_carried_elsewhere_is_still_noticed(self):
        tracker, t = self.started()
        for i in range(10):
            tracker.odom.moving = False
            tracker.odom.tries = 5
            self.assertFalse(tracker.odom.bridge(self.scan(t, yaw=.6, at=(.8, .7))))
            t += .14


if __name__ == '__main__':
    unittest.main()
