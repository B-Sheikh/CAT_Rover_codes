#!/usr/bin/env python3
"""Measure what AprilTag navigation needs, and save it to the Pi configuration.

  encoders    push the rover forward by hand; finds encoder signs and scale
  intrinsics  show a checkerboard to the webcam; calibrates the lens
  mount       park at a measured pose facing away from a tag; finds the camera mount
  confirm     final checklist; enables the AprilTag mission

No command here moves a motor. `encoders` reads the running dashboard. Close the
Full autonomy tab before `intrinsics` or `mount`, because they need the webcam.
"""
import argparse
import json
import math
from pathlib import Path
import shutil
import sys
import time
from urllib.request import urlopen

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'raspberry_pi'))
WIDTH, HEIGHT = 640, 480


def save(path, changes, samples=None):
    data = json.loads(path.read_text())
    data.update(changes)
    data.setdefault('assumed_samples', {}).update(samples or {})
    shutil.copy2(path, path.with_suffix('.json.bak'))
    temporary = path.with_suffix('.json.tmp')
    temporary.write_text(json.dumps(data, indent=2) + '\n')
    temporary.replace(path)
    print(f'Saved {path} (previous version: {path.with_suffix(".json.bak").name})')


def encoder_calibration(before, after, distance_m, diameters):
    """Signs and x2 counts per wheel turn from a straight forward push."""
    from protocol import delta32
    deltas = [delta32(b, a) for a, b in zip(before, after)]
    if any(abs(d) < 50 for d in deltas):
        raise ValueError(f'Too few counts {deltas} (FL, RL, FR, RR). Check that encoder and its 3.3 V level shifter')
    counts = [abs(d) * math.pi * diameter / distance_m for d, diameter in zip(deltas, diameters)]
    if max(counts) > 1.15 * min(counts):
        raise ValueError(f'Wheels disagree by more than 15%: {[round(c) for c in counts]}. '
                         'Push straight without slipping, and check the noisy encoder')
    return [1 if d > 0 else -1 for d in deltas], [round(c, 1) for c in counts]


def rpy_from_matrix(r):
    return (math.atan2(r[2][1], r[2][2]), math.asin(max(-1., min(1., -r[2][0]))), math.atan2(r[1][0], r[0][0]))


def mount_from_views(views, robot_pose, tag, tag_size, calibration, arena_height):
    """Camera-to-robot transform from corner images of one tag at a known rover pose."""
    import cv2
    import numpy as np
    from apriltag_localizer import transform
    from arena_frame import rulebook_to_internal
    h = tag_size / 2
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float32)
    corners = np.median(np.asarray(views, float).reshape(-1, 4, 2), axis=0)
    ok, rvec, tvec = cv2.solvePnP(obj, corners, np.asarray(calibration['camera_matrix'], float),
                                  np.asarray(calibration['distortion'], float), flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        raise ValueError('Could not solve the tag pose')
    camera_tag = np.eye(4)
    camera_tag[:3, :3] = cv2.Rodrigues(rvec)[0]
    camera_tag[:3, 3] = tvec.ravel()
    x, y = rulebook_to_internal(tag['x_rulebook'], tag['y_rulebook'], arena_height)
    world_tag = transform((x, y, tag['z_m']), (tag['roll_rad'], tag['pitch_rad'], tag['yaw_internal_rad']))
    world_robot = transform((*robot_pose[:2], 0.), (0., 0., robot_pose[2]))
    mount = np.linalg.inv(world_robot) @ world_tag @ np.linalg.inv(camera_tag)
    roll, pitch, yaw = rpy_from_matrix(mount[:3, :3])
    return dict(zip(('x_m', 'y_m', 'z_m', 'roll_rad', 'pitch_rad', 'yaw_rad'),
                    (round(float(v), 5) for v in (*mount[:3, 3], roll, pitch, yaw))))


def counts_from_dashboard(port):
    with urlopen(f'http://127.0.0.1:{port}/status', timeout=3) as reply:
        status = json.load(reply)
    if not status.get('telemetry_fresh') or not status.get('counts'):
        raise SystemExit('The dashboard has no fresh ESP32 telemetry')
    if status.get('armed') or status.get('mode_name') != 'STOP':
        raise SystemExit('Disarm the rover before pushing it by hand')
    return status['counts']


def encoders(args, cfg):
    input('Turn motor power OFF. Mark the floor at a wheel, then press Enter. ')
    before = counts_from_dashboard(args.port)
    input(f'Push the rover straight FORWARD exactly {args.distance} m, then press Enter. ')
    signs, counts = encoder_calibration(before, counts_from_dashboard(args.port), args.distance, cfg['wheel_diameter_m'])
    print(f'FL, RL, FR, RR signs {signs}, counts per turn {counts}')
    save(args.config, {'encoder_sign': signs, 'counts_per_rev': counts, 'calibration_confirmed': True})


def frames(cfg, seconds):
    from camera_capture import NewestCamera
    camera = NewestCamera(device=cfg['camera_device'], width=WIDTH, height=HEIGHT, fps=30, require_calibration=False)
    last, end = None, time.monotonic() + seconds
    try:
        while time.monotonic() < end:
            frame = camera.get()
            if frame is None or frame[0] == last:
                if camera.error:
                    raise SystemExit(f'Webcam: {camera.error}. Close the Full autonomy tab and retry')
                time.sleep(.01)
                continue
            last = frame[0]
            yield frame[1]
    finally:
        camera.close()


def intrinsics(args, cfg):
    import cv2
    import numpy as np
    cols, rows = args.corners
    grid = np.zeros((cols * rows, 3), np.float32)
    grid[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * args.square
    views = []
    print(f'Move and tilt the board through the whole picture. Collecting {args.views} views (up to 3 minutes).')
    for image in frames(cfg, 180):
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        found, points = cv2.findChessboardCorners(gray, (cols, rows), flags=cv2.CALIB_CB_FAST_CHECK
                                                  | cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
        if not found or any(np.abs(points - old).mean() < 25 for old in views):
            continue
        views.append(cv2.cornerSubPix(gray, points, (7, 7), (-1, -1),
                                      (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, .001)))
        print(f'  view {len(views)}/{args.views}')
        if len(views) == args.views:
            break
    if len(views) < args.views:
        raise SystemExit(f'Only {len(views)} different views. Check --corners (inner corners) and lighting')
    rms, matrix, distortion, _, _ = cv2.calibrateCamera([grid] * len(views), views, (WIDTH, HEIGHT), None, None)
    print(f'Reprojection error {rms:.2f} px, focal length {matrix[0, 0]:.0f} px')
    if rms > 1.:
        raise SystemExit('Error above 1 px: keep the board flat and still, then repeat. Nothing was saved')
    target = args.config.with_name('camera_calibration.json')
    target.write_text(json.dumps({'resolution': [WIDTH, HEIGHT], 'camera_matrix': matrix.tolist(),
        'distortion': distortion.ravel().tolist(), 'rms_reprojection_px': rms, 'views': len(views)}, indent=2))
    save(args.config, {}, {'camera_calibration_path': str(target), 'webcam_width_px': WIDTH, 'webcam_height_px': HEIGHT})


def mount(args, cfg):
    from apriltag_localizer import AprilTagDecoder
    from arena_frame import rulebook_to_internal
    from camera_capture import load_calibration
    samples = cfg['assumed_samples']
    calibration = load_calibration(samples['camera_calibration_path'], (WIDTH, HEIGHT))
    tag = next(t for t in samples['tag_map'] if t['id'] == args.tag)
    decoder, views = AprilTagDecoder([args.tag]), []
    for image in frames(cfg, 20):
        found = decoder.detect(image)
        if args.tag in found:
            views.append(found[args.tag])
        if len(views) == 40:
            break
    if len(views) < 40:
        raise SystemExit(f'Tag {args.tag} was seen in only {len(views)} frames')
    pose = (*rulebook_to_internal(args.x, args.y, cfg['arena_height_m']), -math.radians(args.heading))
    result = mount_from_views(views, pose, tag, samples['tag_size_m'], calibration, cfg['arena_height_m'])
    print('Camera on rover (forward x, left y, up z):', result)
    if abs(result['x_m']) > .6 or abs(result['y_m']) > .5 or not 0 < result['z_m'] < 1.2:
        raise SystemExit('That is not on the rover. Recheck the rover pose, tag position and tag size. Nothing was saved')
    # Below about 30 px per side a tag pose gets noisy.
    reach = round(calibration['camera_matrix'][0][0] * samples['tag_size_m'] / 30, 2)
    print(f'Tags will be used up to {reach} m')
    save(args.config, {}, {'camera_mount': 'fixed_rear', 'camera_extrinsics': result, 'tag_max_range_m': reach})


def confirm(args, cfg):
    from config import camera_navigation_blockers
    remaining = [b for b in camera_navigation_blockers(cfg, route_only=True) if 'measurement_status' not in b]
    if remaining:
        raise SystemExit('Not ready:\n - ' + '\n - '.join(remaining))
    for item in (f'The {cfg["arena_width_m"]:g} x {cfg["arena_height_m"]:g} m area is flat, empty and measured',
                 'Tags 0 and 1 are at the positions shown in the dashboard',
                 'Rover length, width and track width in the configuration are measured',
                 'W drives forward and A/D steer correctly', 'The motor power cutoff works and someone holds it'):
        if input(f'{item} (yes/no): ').strip().lower() != 'yes':
            raise SystemExit('Not confirmed. Nothing was saved')
    save(args.config, {'measurement_status': 'CONFIRMED'})


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--config', type=Path, default=ROOT / 'raspberry_pi/config.dual.json')
    commands = parser.add_subparsers(dest='command', required=True)
    sub = commands.add_parser('encoders')
    sub.add_argument('--distance', type=float, default=1.)
    sub.add_argument('--port', type=int, default=8080)
    sub = commands.add_parser('intrinsics')
    sub.add_argument('--corners', type=int, nargs=2, default=(9, 6), help='inner corners across and down')
    sub.add_argument('--square', type=float, default=.025, help='square size in metres')
    sub.add_argument('--views', type=int, default=20)
    sub = commands.add_parser('mount')
    sub.add_argument('--tag', type=int, choices=(0, 1), default=1)
    sub.add_argument('--x', type=float, required=True, help='rover centre X from the start corner, metres')
    sub.add_argument('--y', type=float, required=True, help='rover centre Y from the start corner, metres')
    sub.add_argument('--heading', type=float, default=0., help='clockwise degrees; 0 points along +X')
    commands.add_parser('confirm')
    args = parser.parse_args()
    from config import load_config
    globals()[args.command](args, load_config(args.config))


if __name__ == '__main__':
    main()
