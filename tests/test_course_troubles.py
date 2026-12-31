"""Whatever happens on the course, the rover has to go on digging and dropping."""
import math
import os
import unittest

import numpy as np

import course_troubles as troubles
import test_measured_rover as rover
from keep_going import FindAgain, GetFree
from lidar_wheels import LidarWheels
from static_map import StaticMap, to_world
from test_dig_mission import DigWorld


def play(case, trouble, *, seconds=150, rounds='1', heading=0., driven_only=False):
    os.environ['ROUNDS'] = rounds
    case.addCleanup(os.environ.pop, 'ROUNDS', None)
    world = DigWorld(case, start=(1.4, 4.1, heading))
    rover.measured(case, world, 1)
    rover.stiff_floor(world)
    world.case = case
    rover.as_logged(world)
    if trouble:
        trouble(world)
    rover.sparse_lidar(world, .65)
    world.start('dig', duration_s=600)
    mission = world.control.camera_mission
    begin = world.clock[0]
    while world.control.camera_active and world.clock[0] - begin < 420 and not mission.rounds:
        world.step()
    print(f'\n{trouble.__name__ if trouble else "nothing"}: round after {world.clock[0]-begin:.0f} s, '
          f'{world.control.camera_notice}, rock {world.clearance:.2f} m, crater {world.crater_gap:.2f} m', flush=True)
    case.assertEqual(mission.rounds, 1, world.control.camera_notice or mission.state)
    if not driven_only:
        case.assertEqual(len(world.heaps), 1)
    case.assertGreater(world.crater_gap, 0.)
    case.assertGreater(world.clearance, 0.)
    return world


class CourseTests(unittest.TestCase):
    """One simulated round with each fault."""


def _add(trouble):
    def test(self):
        play(self, trouble, driven_only=trouble is troubles.bucket_dead)
    setattr(CourseTests, f'test_{trouble.__name__}', test)


for _trouble in (*troubles.ALL, troubles.big_hall):
    _add(_trouble)


def _unplugged(self):
    # No bucket for one round: the round after it must dig again.
    world = play(self, troubles.excavator_unplugged, rounds='3', driven_only=True)
    begin = world.clock[0]
    while world.control.camera_active and world.clock[0] - begin < 250 and not world.heaps:
        world.step()
    self.assertTrue(world.heaps, 'it digs again once the board is back')


CourseTests.test_excavator_unplugged = _unplugged


class StopTests(unittest.TestCase):
    def test_radio_stop_ends_the_mission(self):
        from dataclasses import replace
        world = DigWorld(self)
        world.start('dig', duration_s=600)
        for _ in range(100):
            world.step()
        self.assertTrue(world.control.camera_active)
        troubles.main_loop(world)
        for board in (world.wheels, world.arm):
            troubles.MainLoopLink.stop(board)
            board.latest = replace(board.latest, rc=(1500, 1500, 1000, 1000))
        for _ in range(40):
            world.step()
        self.assertFalse(world.control.camera_active)
        self.assertEqual(world.wheels.pwm, (0, 0))

    def test_operator_stop_ends_the_mission(self):
        world = DigWorld(self)
        world.start('dig', duration_s=600)
        for _ in range(100):
            world.step()
        world.send_command('camera_stop')
        for _ in range(60):
            world.step()
        self.assertFalse(world.control.camera_active)
        self.assertEqual(world.wheels.pwm, (0, 0))


class PartTests(unittest.TestCase):
    def room(self):
        points = [(x, y) for x in np.arange(0, 6, .05) for y in (0., 4.)] + [(x, y) for y in np.arange(0, 4, .05) for x in (0., 6.)]
        points += [(2. + .15*math.cos(a), 1. + .15*math.sin(a)) for a in np.arange(0, 6.2, .3)]
        points += [(x, 3.2) for x in np.arange(4., 5., .05)]
        return np.array(points)

    def test_finds_itself_after_being_carried(self):
        from types import SimpleNamespace
        world, known = self.room(), StaticMap()
        for i in range(4):
            known.add(world - (1., 1.), (0., 0., 0.), stamp=i)
        known.xy[:known.count] += 0
        truth = (1.7, .6, 2.1)
        co, si = math.cos(truth[2]), math.sin(truth[2])
        body = ((world - (1., 1.)) - truth[:2]) @ np.array([[co, -si], [si, co]])
        finder, pose = FindAgain(known, (0., 0., 0.)), None
        rng = np.random.default_rng(3)
        for i in range(4000):
            some = body[rng.random(len(body)) < .15]
            pose = finder.look(SimpleNamespace(points=(some + rng.normal(0, .01, some.shape)).tolist(), received=i // 3))
            if pose:
                break
        self.assertIsNotNone(pose)
        self.assertLess(math.dist(pose[:2], truth[:2]), .06)
        self.assertLess(abs(math.remainder(pose[2] - truth[2], math.tau)), .05)

    def test_gets_free_toward_open_ground(self):
        cfg = {'body_length_m': .4, 'body_width_m': .34, 'track_width_m': .3}
        free = GetFree(cfg, pivot=True)
        wall = [(.36, y) for y in np.arange(-.2, .21, .03)]     # right in front, nothing elsewhere
        pose, now = (0., 0., 0.), 0.
        for i in range(400):
            co, si = math.cos(pose[2]), math.sin(pose[2])
            points = [((x-pose[0])*co + (y-pose[1])*si, -(x-pose[0])*si + (y-pose[1])*co) for x, y in wall]
            wheels = free.step(pose, (0., 0.), points, now)
            if wheels is None:
                break
            v, w = sum(wheels)/2, (wheels[1]-wheels[0])/.3
            pose, now = (pose[0]+v*math.cos(pose[2])*.05, pose[1]+v*math.sin(pose[2])*.05, pose[2]+w*.05), now+.05
        self.assertGreater(math.hypot(*pose[:2]), .4)

    def test_sideways_motion_is_reported(self):
        from types import SimpleNamespace
        wheels = LidarWheels.__new__(LidarWheels)
        wheels.odom, wheels.held = SimpleNamespace(pose=(0., .2, 0.)), (0., 0., 0.)
        wheels.still_m, wheels.still_rad, wheels.travel, wheels.aside, wheels.stamp = .01, .01, [0., 0.], 0., None
        wheels.cfg = {'track_width_m': .3}
        wheels._advance(1.)
        self.assertAlmostEqual(wheels.aside, .2)


class GetFreeTests(unittest.TestCase):
    """A rover between rocks, seen through thin and noisy scans: out, and never into a rock."""
    CFG = {'body_length_m': .4, 'body_width_m': .34, 'track_width_m': .3}

    def drive(self, pose, rocks, tries=6, seed=0, centre=(0., 0.)):
        import math
        import numpy as np
        import test_wheel_board_only as room
        from keep_going import GetFree
        luck, pose, start = np.random.default_rng(seed), list(pose), pose
        beams, nearest, now = np.arange(240) / 240 * math.tau, math.inf, 0.
        for attempt in range(tries):
            job = GetFree(self.CFG, pivot=True, attempt=attempt // 2)
            motion, points = (0., 0.), []
            for tick in range(600):
                now += .05
                if tick % 2 == 0:
                    x, y = pose[0] + .14*math.cos(pose[2]), pose[1] + .14*math.sin(pose[2])
                    seen = room.cast_room((x, y), beams + pose[2], rocks, 8.) + luck.normal(0., .03, 240)
                    points = [(.14 + r*math.cos(b), r*math.sin(b)) for r, b in zip(seen, beams)
                              if math.isfinite(r) and r > .12 and luck.random() < .35]
                wheels = job.step(tuple(pose), motion, points, now)
                if wheels is None:
                    break
                v, w = sum(wheels) / 2, (wheels[1] - wheels[0]) / .3
                motion = v, w
                turn = w * .05
                cx, cy = centre
                co, si = math.cos(pose[2]), math.sin(pose[2])
                mx, my = v*.05 + cx - cx*math.cos(turn) + cy*math.sin(turn), cy - cx*math.sin(turn) - cy*math.cos(turn)
                pose = [pose[0] + co*mx - si*my, pose[1] + si*mx + co*my, pose[2] + turn]
                co, si = math.cos(pose[2]), math.sin(pose[2])
                for ox, oy, radius in rocks:
                    dx, dy = ox - pose[0], oy - pose[1]
                    nearest = min(nearest, math.hypot(max(0., abs(dx*co + dy*si) - .2), max(0., abs(-dx*si + dy*co) - .17)) - radius)
        return math.dist(pose[:2], start[:2]), nearest

    def test_leaves_the_place_between_two_rocks(self):
        import test_dig_mission as dig
        for seed in range(4):
            moved, nearest = self.drive((6.98, .95, 16.2), dig.OBSTACLES + ((6.2, 1.3, .15), (3., 1.8, .15)), seed=seed)
            self.assertGreater(moved, .2)
            self.assertGreater(nearest, 0.)

    def test_repeated_tries_do_not_creep_into_a_rock(self):
        import test_dig_mission as dig
        for seed in range(4):
            for centre in ((0., 0.), (.05, .03)):
                _, nearest = self.drive((2.37, 4.28, 6.6), dig.OBSTACLES, seed=seed, centre=centre)
                self.assertGreater(nearest, 0.)

    def test_never_turns_into_a_crater_or_over_the_edge(self):
        import math
        from keep_going import GetFree, unseen
        from tag_search import sweep_clear
        # Beside a crater rim (true radius .4) that the LiDAR does not show.
        for angle in range(0, 360, 15):
            pose = (5. - .72, 2.5, math.radians(angle))
            hidden = lambda doubt, fenced, pose=pose: unseen(pose, [(5., 2.5, .4)], (9., 5.) if fenced else None, doubt)
            plan = GetFree(self.CFG, pivot=True)._choose(pose, [], lambda x, y: min(x, y, 9-x, 5-y), None, hidden)
            self.assertIsNotNone(plan)
            end = pose[0] + plan[1]*math.cos(plan[0]), pose[1] + plan[1]*math.sin(plan[0])
            self.assertGreater(math.dist(end, (5., 2.5)), .4 + .2)
        rim = unseen((4.28, 2.5, 0.), [(5., 2.5, .4)], (9., 5.), 0.)
        self.assertAlmostEqual(min(x for x, _ in rim), .32, 2)
        above = unseen((2., 4.7, math.pi/2), [], (9., 5.), 0.)
        self.assertAlmostEqual(min(x for x, _ in above), .3, 2)
        self.assertTrue(sweep_clear(above, self.CFG, .5, .015))

    def test_a_small_rock_seen_now_and_then_is_remembered(self):
        import math
        from tag_search import Mover, TooClose
        mover, motion = Mover(self.CFG, pivot=True), (0., .4)
        mover.begin('turn', 2., (0., 0., 0.), 0.)
        with self.assertRaises(TooClose):
            for i in range(60):     # the rock at (0, .29) is in every fourth scan only
                yaw = i * .02
                rock = [(.29*math.sin(yaw), .29*math.cos(yaw))] if i % 4 == 0 else []
                mover.step((0., 0., yaw), motion, rock + [(2., .5)], i * .1)
        mover = Mover(self.CFG, pivot=True)
        mover.begin('turn', 1., (0., 0., 0.), 0.)
        for i in range(40):         # single strays at changing places do not stop it
            stray = [(.28*math.cos(i*2.4), .28*math.sin(i*2.4))] if i in (3, 11, 20) else []
            mover.step((0., 0., i * .02), motion, stray + [(2., .5)], i * .1)

    def test_comes_back_from_beside_and_over_the_edge(self):
        import math
        from keep_going import GetFree, unseen
        inside = lambda x, y: min(x, y, 9-x, 5-y)
        for y in (4.62, 4.75, 4.88, 4.96, 5.05):
            for angle in range(0, 360, 15):
                pose = 6.2, y, math.radians(angle)
                hidden = lambda doubt, fenced: unseen(pose, [], (9., 5.) if fenced else None, doubt)
                plan = GetFree(self.CFG, pivot=True)._choose(pose, [], inside, None, hidden)
                self.assertIsNotNone(plan, (y, angle))
                end = pose[0] + plan[1]*math.cos(plan[0]), pose[1] + plan[1]*math.sin(plan[0])
                self.assertGreater(inside(*end), min(.34, inside(*pose[:2]) + .05), (y, angle))

    def test_a_short_turn_needs_less_room_than_a_full_circle(self):
        from tag_search import sweep_clear, turn_room
        side = [(.1, .23), (.0, .23)]
        self.assertFalse(turn_room(side, self.CFG, 1, True))
        self.assertTrue(sweep_clear(side, self.CFG, -.1, .015))
        self.assertFalse(sweep_clear(side, self.CFG, 1.2, .015))


if __name__ == '__main__':
    unittest.main()
