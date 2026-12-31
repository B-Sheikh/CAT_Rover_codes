"""The course is laid onto the LiDAR map once, from the tags; the gyro keeps the direction."""
import math
from pathlib import Path
import random
import sys
from types import SimpleNamespace
import unittest

sys.path[:0] = [str(Path(__file__).resolve().parents[1] / 'raspberry_pi')]
from course_fix import CourseFix, compose, inverse
from gyro_heading import GyroHeading

TAGS = [{'id': 0, 'x_rulebook': .5, 'y_rulebook': 0.}, {'id': 1, 'x_rulebook': 0., 'y_rulebook': .5}]
CFG = dict(arena_width_m=9., arena_height_m=5., assumed_samples={'tag_map': TAGS})
DIG = 8.3, 1.4, 0.
START = 1.4, 3.9, .6         # where the rover's own map begins, on the course


def fix(places, *, walls=0., noise=.02, facing=0., seed=1):
    """Course as the rover works it out, with the tags really standing at `places`."""
    rnd, course = random.Random(seed), CourseFix(CFG)
    rover = START
    for tag, place in places.items():
        for _ in range(6):
            x, y, _ = compose(inverse(rover), (*place, 0.))
            course.see((0., 0., 0.), [dict(id=tag, distance_m=math.dist(place, rover[:2]), pose=(0., 0., rover[2] + facing),
                                           seen=(x + rnd.gauss(0, noise), y + rnd.gauss(0, noise)))])
    if walls is not None:
        for quarter in range(3):
            course.wall((walls - rover[2] + quarter * math.pi / 2) % (math.pi / 2), True)
    return course


def dig_error(frame):
    """How far from the digging place the rover would really stop."""
    x, y, _ = compose(START, compose(inverse(frame), DIG))
    return math.dist((x, y), DIG[:2])


class CourseFixTests(unittest.TestCase):
    def test_tags_as_planned(self):
        course = fix({0: (.5, 5.), 1: (0., 4.5)})
        self.assertLess(dig_error(course.both()), .1)
        self.assertFalse(course.exchanged)

    def test_tags_on_each_others_side(self):
        """Runs of 31 Dec 2026: the course came out turned by 90 degrees."""
        course = fix({1: (.5, 5.), 0: (0., 4.5)}, facing=math.pi / 2)
        self.assertLess(dig_error(course.both()), .1)
        self.assertTrue(course.exchanged)

    def test_one_tag_beside_its_place(self):
        """A tag 20 cm off may shift the course by as much, but must not turn it."""
        for places in ({0: (.5, 5.), 1: (0., 4.7)}, {0: (.7, 5.), 1: (0., 4.5)}, {0: (.5, 5.), 1: (.15, 4.35)}):
            self.assertLess(dig_error(fix(places).both()), .3, places)

    def test_without_walls_the_tag_line_gives_the_direction(self):
        self.assertLess(dig_error(fix({0: (.5, 5.), 1: (0., 4.5)}, walls=None, noise=.005).both()), .25)

    def test_course_not_along_the_walls(self):
        course = fix({0: (.5, 5.), 1: (0., 4.5)}, walls=math.radians(40), noise=.005)
        self.assertLess(dig_error(course.both()), .3)

    def test_one_tag_alone(self):
        for tag, place in ((0, (.5, 5.)), (1, (0., 4.5))):
            for facing in (-.35, .35):
                course = fix({tag: place}, facing=facing)
                self.assertIsNone(course.both())
                self.assertLess(dig_error(course.single()), .15)

    def test_nonsense_spacing_is_refused(self):
        self.assertIsNone(fix({0: (3., 5.), 1: (0., 4.5)}).both())

    def test_tag_seen_again_moves_the_map(self):
        course = fix({0: (.5, 5.), 1: (0., 4.5)}, noise=0.)
        frame = course.both()
        self.assertIsNone(course.seen_again(frame))
        moved = course.seen_again((frame[0] + .3, frame[1] - .2, frame[2]))
        self.assertAlmostEqual(moved[0], frame[0], 3)
        self.assertAlmostEqual(moved[1], frame[1], 3)


class GyroHeadingTests(unittest.TestCase):
    def run_gyro(self, sign, *, lidar_noise=.01, sensor=1.05, offset=.02):
        """Rest, then turn by 1.5 rad in steps. Gives the gyro and the time."""
        rnd, gyro, now, angle, last, seen = random.Random(2), GyroHeading(), 0., 0., 0., 0.
        for i in range(900):
            now += .02
            turning = i > 150 and (i // 50) % 2 == 1
            rate = .25 if turning else 0.
            angle += rate * .02
            gyro.feed(SimpleNamespace(imu_valid=True, imu_age_ms=2, received=now,
                imu_yaw_rate_radps=sign * sensor * rate + offset + rnd.gauss(0, .004)), now, now if turning else now - 1.5)
            if i % 7 == 6:
                measured = angle + rnd.gauss(0, lidar_noise)
                gyro.compare(last, now, measured - seen)
                last, seen = now, measured
        return gyro, now, angle

    def test_learns_direction_scale_and_offset(self):
        for sign in (1, -1):
            gyro, now, angle = self.run_gyro(sign)
            self.assertIsNotNone(gyro.scale)
            self.assertAlmostEqual(gyro.scale * sign * 1.05, 1., delta=.04)
            self.assertAlmostEqual(gyro.offset, .02, delta=.004)

    def test_a_dead_gyro_is_never_used(self):
        gyro, now, _ = self.run_gyro(1, sensor=0.)
        self.assertIsNone(gyro.scale)
        self.assertIsNone(gyro.turn(now - .2, now))

    def test_missing_values_give_no_turn(self):
        gyro, now, _ = self.run_gyro(1)
        self.assertIsNotNone(gyro.turn(now - .3, now - .1))
        self.assertIsNone(gyro.turn(now, now + 2.))

    def test_given_up_when_the_lidar_keeps_disagreeing(self):
        gyro, now, _ = self.run_gyro(1)
        for _ in range(6):
            gyro.disagrees()
        self.assertIsNone(gyro.turn(now - .2, now))


if __name__ == '__main__':
    unittest.main()
