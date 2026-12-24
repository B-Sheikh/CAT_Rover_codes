import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'raspberry_pi'))
from config import load_config, camera_navigation_blockers
from competition_arena import inside_rect
from zone_tour_mission import ZoneTourMission, zone_tour_points_rulebook


ROOT = Path(__file__).resolve().parents[1]


class FakeFollower:
    def reset(self, now):
        pass


class FakeNavigator:
    def __init__(self, nav):
        self.nav = nav
        self.follower = FakeFollower()

    def step(self, ekf, scan, goal, now, measured_v, measured_w):
        ekf.state = (*goal, 0.)
        return (.08, .08), 'FOLLOW'

    def station_clear(self, pose, goal):
        return True


class FakeNav:
    def __init__(self):
        self.ekf = SimpleNamespace(state=(1., 4., 0.), position_std=.05)
        self.navigator = FakeNavigator(self)
        self.stationary = True
        self.scan = object()
        self.measured_motion = (0., 0.)

    def observe(self, packet, now):
        return 'LOCALIZED_STOPPED'


class ZoneTourMissionTests(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config(ROOT / 'raspberry_pi/config.dual.example.json')

    def test_zone_centres_are_inside_the_surveyed_areas(self):
        points = zone_tour_points_rulebook(self.cfg)
        zones = self.cfg['arena_zones_rulebook']
        self.assertGreaterEqual(points['excavation'][0], zones['excavation_x_min'])
        self.assertLessEqual(points['excavation'][0], self.cfg['arena_width_m'])
        self.assertTrue(inside_rect(points['dump'], zones['construction']))

    def test_route_is_excavation_dump_then_captured_start_without_actuator_commands(self):
        mission = ZoneTourMission(self.cfg, 0.)
        nav = FakeNav()
        packet = SimpleNamespace()
        cmd = mission.tick(nav, packet, 0., drive_ready=False)
        self.assertEqual(cmd.wheels, (0., 0.))
        self.assertFalse(cmd.implements)

        for now in (.1, .2, .51, .6, .7, 1.01, 1.1, 1.2, 1.51):
            command = mission.tick(nav, packet, now, drive_ready=True)
            self.assertFalse(command.implements)
            self.assertEqual((command.boom, command.bucket), (0, 0))
        self.assertTrue(mission.finished)
        self.assertEqual(mission.state, 'ROUTE_COMPLETE')
        self.assertEqual(mission.route_progress['leg'], 'start')
        self.assertEqual(mission.goal, (1., 4.))

    def test_route_preflight_does_not_require_discharge_or_excavation_recipe(self):
        blockers = camera_navigation_blockers(self.cfg, route_only=True)
        self.assertFalse(any('discharge' in reason for reason in blockers))
        self.assertFalse(any('recipe' in reason for reason in blockers))
        self.assertFalse(any('berm target' in reason for reason in blockers))


if __name__ == '__main__':
    unittest.main()
