"""Things that can go wrong on the competition course, for the measured-rover simulator.

Each function changes a DigWorld before the start. Times are seconds after the start."""
import math
from dataclasses import replace
from unittest.mock import patch

import numpy as np

import test_static_landmarks as landmarks
from dual_serial_link import DualSerialLink


def since(world, start=None):
    start = world.clock[0] if start is None else start
    return lambda: world.clock[0] - start


class MainLoopLink:
    """What keyboard_drive.main does around the link: on trouble tell the control, close, open again."""
    def __init__(self, world, down=lambda: False, single=lambda: False):
        self.single, self.alone = single, False
        self.world, self.down, self.reopen_at, self.lost = world, down, 0., 0
        self.inner = world.link

    def __getattr__(self, name):
        return getattr(self.inner, name)

    def get(self):
        now, world = self.world.clock[0], self.world
        if self.down():
            for board in (world.wheels, world.arm):     # the boards stop by their own watchdog
                if board.latest.mode:
                    self.stop(board)
            if self.inner is not None:
                self.trouble('ESP32 telemetry lost')
            self.reopen_at = now + .5
        if self.inner is not None and self.single() != self.alone:
            for board in (world.wheels, world.arm):
                self.stop(board)
            self.trouble('An ESP32 was unplugged or plugged in')
            self.reopen_at = now + 3.5      # finding out which board is where
        if self.inner is None:
            if now < self.reopen_at:
                return None
            self.alone = self.single()
            if self.alone:
                self.inner = world.wheels
                return self.inner.get()
            boards = iter((world.wheels, world.arm))
            self.inner = DualSerialLink('/w', '/a', link_factory=lambda _: next(boards), clock=lambda: world.clock[0])
        try:
            return self.inner.get()
        except RuntimeError as exc:
            self.trouble(str(exc))
            return None

    @staticmethod
    def stop(board):
        board.latest = replace(board.latest, mode=0, fault=2, epoch=board.latest.epoch + 1, implements_armed=False,
                               boom_output_pwm=0, bucket_output_pwm=0)
        board.pwm = 0, 0

    def trouble(self, reason):
        self.lost += 1
        self.world.control.link_lost(reason)
        self.inner, self.reopen_at = None, self.world.clock[0] + .5


def main_loop(world, down=lambda: False, single=lambda: False):
    world.link = MainLoopLink(world, down, single)
    tick = world.control.tick
    world.control.tick = lambda link, pkt, now: tick(link if link.inner is not None else None, pkt, now)


def usb_pulled(world):
    """Both ESP32 cables lose contact for 6 s, three times."""
    t = since(world)
    main_loop(world, lambda: any(a < t() < a + 6. for a in (25., 95., 170.)))


def excavator_unplugged(world):
    """The excavator board is gone from second 65 to 150."""
    t = since(world)
    main_loop(world, single=lambda: 65. < t() < 150.)


def watchdog_trips(world):
    """The Pi is late every 35 s: a board stops itself, as on 31 Dec 2026."""
    main_loop(world)
    step, t, done = world.step, since(world), []

    def trip():
        if t() // 35 > len(done):
            done.append(1)
            for board in (world.wheels, world.arm):
                MainLoopLink.stop(board)
        return step()
    world.step = trip


def lidar_gap(world, *spans, moved=(0., 0., 0.)):
    sense, t, done = world.sense, since(world), []

    def blind():
        old = world.current if hasattr(world, 'current') else None
        for i, (a, b) in enumerate(spans):
            if t() > (a + b) / 2 and i >= len(done):
                done.append(1)
                x, y, yaw = world.pose
                co, si = math.cos(yaw), math.sin(yaw)
                world.pose = x + co*moved[0] - si*moved[1], y + si*moved[0] + co*moved[1], yaw + moved[2]
        sense()
        if any(a < t() < b for a, b in spans) and old is not None:
            world.current = world.lidar.get.return_value = old
    world.sense = blind


def lidar_pulled(world):
    """The LiDAR drops out for 8 s, twice; the rover stands where it stood."""
    lidar_gap(world, (60., 68.), (140., 148.))


def carried_away(world):
    """While the LiDAR is out somebody moves the rover 45 cm and turns it by 50 degrees."""
    lidar_gap(world, (62., 68.), (150., 156.), moved=(-.35, .28, .87))


def camera_dies(world):
    """No picture any more from second 45 on."""
    sense, t = world.sense, since(world)

    def dark():
        sense()
        nav = world.control.camera_nav
        if t() > 45. and nav:
            world.camera.get.return_value = (world.dark_since, None)
            nav.tags = []
        else:
            world.dark_since = world.clock[0]
    world.sense = dark


def bucket_dead(world):
    """The excavator board reports, but does nothing."""
    world.arm.failed = True


def bucket_slow_to_arm(world):
    """The excavator board drops out in the middle of every second movement."""
    move, state = world.arm.move, {'n': 0, 'on': False}

    def stutter(dt):
        move(dt)
        on = bool(world.arm.latest.boom_output_pwm or world.arm.latest.bucket_output_pwm)
        if on and not state['on']:
            state['n'] += 1
        state['on'] = on
        if on and state['n'] % 4 == 2:
            state['n'] += 1
            world.arm.latest = replace(world.arm.latest, implements_armed=False, boom_output_pwm=0, bucket_output_pwm=0)
    world.arm.move = stutter


def pushed_at_work(world):
    """Digging pulls the rover 35 cm to the side."""
    step, state = world.step, {'n': 0}

    def pull():
        if world.arm.boom < .5 and state['n'] < 35:
            state['n'] += 1
            x, y, yaw = world.pose
            world.pose = x - .01*math.sin(yaw), y + .01*math.cos(yaw), yaw
        elif world.arm.boom > .9:
            state['n'] = 0
        return step()
    world.step = pull


def tags_hidden(world):
    """Somebody stands in front of the tags for the first 75 s."""
    sense, t = world.sense, since(world)

    def hide():
        sense()
        nav = world.control.camera_nav
        if nav and t() < 75.:
            nav.tags = []
    world.sense = hide


def tags_swapped(world):
    """Tag 0 and tag 1 were put up on each other's side."""
    import test_open_space_navigation as open_space
    render = open_space.render

    def other(pose, cfg, *rest):
        samples = cfg['assumed_samples']
        tags = {t['id']: t for t in samples['tag_map']}
        if set(tags) >= {0, 1}:
            tags = [dict(tags[1 - i] if i in (0, 1) else tags[i], id=i) for i in tags]
            cfg = dict(cfg, assumed_samples=dict(samples, tag_map=tags))
        return render(pose, cfg, *rest)
    change = patch.object(open_space, 'render', other)
    change.start()
    world.case.addCleanup(change.stop)


def rock(world, x, y, radius=.15, at=0.):
    """One more rock, X and Y as on the drawing."""
    place = x, world.cfg['arena_height_m'] - y, radius
    if not at:
        world.obstacles = (*world.obstacles, place)
        return
    step, t, done = world.step, since(world), []

    def appear():
        if t() > at and not done and math.dist(world.pose[:2], place[:2]) > .8:
            done.append(1)
            world.obstacles = (*world.obstacles, place)
        return step()
    world.step = appear


def rock_on_the_line(world):
    """A rock no one mapped, exactly on the straight line between the two places."""
    rock(world, 5.4, 3.0)


def rocks_appear(world):
    """Two more turn up on the way during the second round."""
    rock(world, 6.2, 3.7, at=150.)
    rock(world, 3.0, 3.2, at=150.)


def dig_spot_taken(world):
    rock(world, *world.cfg['dig_mission']['dig_xy'])


def drop_spot_taken(world):
    rock(world, *world.cfg['dig_mission']['berm_xy'])


def tight_start(world):
    """Something stands 33 cm in front of the rover's middle: no room for the first turn."""
    x, y, yaw = world.pose
    rock(world, x + .36*math.cos(yaw), world.cfg['arena_height_m'] - y - .36*math.sin(yaw), .06)


def shoved_out(world):
    """Somebody shoves the rover sideways until half of it is over the edge."""
    step, t, state = world.step, since(world), {'way': 0}

    def shove():
        x, y, yaw = world.pose
        height = world.cfg['arena_height_m']
        if not state['way'] and t() > 70. and 5.8 < x < 6.3:
            state['way'] = 1 if y > height / 2 else -1
        if state['way'] in (1, -1):
            world.pose = x, y + .05*state['way'], yaw
            if not .10 < y < height - .10:
                state['way'] = 2
                print('SHOVED OUT', world.pose, flush=True)
        elif state['way'] == 2 and world.lowest_margin < 0:
            world.lowest_margin = math.inf      # not its own doing
        return step()
    world.step = shove


def big_hall(world, room=(-3.5, -3.5, 12.5, 8.5)):
    """The walls of the hall stand 3.5 m outside the course."""
    import test_wheel_board_only as rooms
    change = patch.object(rooms, 'ROOM', room)
    change.start()
    world.case.addCleanup(change.stop)


def long_range(world):
    """The LiDAR is allowed its full 12 m."""
    import json
    from config import load_config
    raw = json.loads(world.path.read_text())
    raw['lidar_max_m'] = 12.
    world.path.write_text(json.dumps(raw))
    world.cfg = load_config(world.path)


def wheels_jam(world):
    """Sand blocks the wheels completely for 25 s."""
    usual, t = world.friction, since(world)
    world.friction = lambda side: 999 if 75. < t() < 100. else usual(side)
    drive = world.drive_speed
    world.drive_speed = lambda side, pwm: 0. if 75. < t() < 100. else drive(side, pwm)


def program_errors(world):
    """An unexpected error in the program itself every 30 s."""
    t, count = since(world), []

    def prepare():
        nav = world.control.camera_nav
        observe = nav.observe

        def broken(packet, now):
            if t() // 30 > len(count):
                count.append(1)
                raise (ValueError, ZeroDivisionError, RuntimeError)[len(count) % 3]('made-up program error')
            return observe(packet, now)
        nav.observe = broken
    start = world.start

    def begin(*args, **kwargs):
        start(*args, **kwargs)
        prepare()
    world.start = begin


ALL = (usb_pulled, watchdog_trips, lidar_pulled, carried_away, camera_dies, bucket_dead, bucket_slow_to_arm,
       pushed_at_work, tags_hidden, tags_swapped, rock_on_the_line, rocks_appear, dig_spot_taken, drop_spot_taken,
       tight_start, shoved_out, wheels_jam, program_errors)


def few_walls(world):
    """As in the room of 31 Dec 2026: one long wall beside the course, short pieces elsewhere, 60 returns."""
    import test_wheel_board_only as rooms
    pieces = [((-2.5, 6.9), (2.2, 6.9)), ((-2.5, 6.9), (-2.5, .2)), ((9.9, .8), (9.9, 4.9)), ((5.6, 5.3), (5.8, 5.7)),
              ((6.7, 5.95), (7.1, 5.95)), ((-2.5, -.4), (3., -.4))]

    def cast(origin, headings, obstacles, *rest):
        origin = np.atleast_2d(origin)
        c, s = np.cos(headings), np.sin(headings)
        best = rooms.OPEN_CAST(origin, headings, tuple(obstacles) + ((.5, 5.1, .1), (-.1, 4.5, .1)), 99.)
        for (ax, ay), (bx, by) in pieces:
            ex, ey, px, py = bx - ax, by - ay, ax - origin[:, 0], ay - origin[:, 1]
            with np.errstate(divide='ignore', invalid='ignore'):
                across = c * ey - s * ex
                far, along = (px * ey - py * ex) / across, (px * s - py * c) / across
            hit = np.isfinite(far) & (far > 0) & (along >= 0) & (along <= 1)
            best = np.where(hit & (far < best), far, best)
        return np.where(best <= 8., best, np.inf)
    change = patch.object(landmarks, 'cast', cast)
    change.start()
    world.case.addCleanup(change.stop)


def no_gyro(world):
    """The excavator board sends no valid gyro values."""
    sense = world.sense

    def blind():
        sense()
        world.excavator.latest = replace(world.excavator.latest, imu_valid=False)
    world.sense = blind


def gyro_reversed(world):
    """The board is mounted upside down, and reads 8% too much."""
    sense = world.sense

    def turned_over():
        before = world.excavator.latest
        sense()
        if world.excavator.latest is not before:
            world.excavator.latest = replace(world.excavator.latest, imu_yaw_rate_radps=-1.08 * world.excavator.latest.imu_yaw_rate_radps)
    world.sense = turned_over


def gyro_shaking(world, noise=.12, wander=.0004):
    """The motors shake the board: single gyro values are off by 7 deg/s, and its offset wanders."""
    import random
    sense, rnd, start = world.sense, random.Random(9), since(world)

    def shaken():
        before = world.excavator.latest
        sense()
        now = world.excavator.latest
        if now is not before:
            rough = noise if any(world.wheels.pwm) else .003
            world.excavator.latest = replace(now, imu_yaw_rate_radps=now.imu_yaw_rate_radps + rnd.gauss(0, rough) + wander * start() / 6)
    world.sense = shaken


def starved_lidar(world, most=48, every=9., gap=1.2):
    """Runs of 31 Dec 2026: at most some 50 returns, and for moments hardly any at all."""
    convert, luck, passed = landmarks.convert_scan, np.random.default_rng(5), since(world)

    def starved(raw, cfg, start, stamps):
        count = int(luck.integers(0, 10)) if passed() % every < gap else int(luck.integers(int(.7 * most), most + 1))
        keep = sorted(luck.permutation(len(raw))[:count])
        return convert([raw[i] for i in keep], cfg, start, [stamps[i] for i in keep])
    change = patch.object(landmarks, 'convert_scan', starved)
    change.start()
    world.case.addCleanup(change.stop)


def gyro_dies_with_motors(world):
    """Firmware up to 31 Dec 2026: the gyro was gone from the first motor start on."""
    sense, gone = world.sense, []

    def dying():
        sense()
        if any(world.wheels.pwm):
            gone.append(1)
        if gone:
            world.excavator.latest = replace(world.excavator.latest, imu_valid=False)
    world.sense = dying
