"""Camera setup from one still view of a tag and a tape measure; the rover does not move.

A tag stands squarely in front of the camera, on the rover's middle line, at a measured
distance. Its size in the picture gives the lens, its place in the picture the direction
of the camera. Position errors come straight from the tape: a centimetre stays a centimetre.
"""
import math

import numpy as np

from camera_autocal import HEIGHT, WIDTH
from competition_arena import numbers

FRAMES = 8


def camera_axes(facing, pan, tilt, roll):
    """Camera x right, y down, z forward, in the rover frame (x ahead, y left, z up)."""
    yaw = facing + pan
    ahead = np.array([math.cos(yaw) * math.cos(tilt), math.sin(yaw) * math.cos(tilt), -math.sin(tilt)])
    right = np.array([math.sin(yaw), -math.cos(yaw), 0.])
    down = np.cross(ahead, right)
    c, s = math.cos(roll), math.sin(roll)
    return np.column_stack((c * right + s * down, c * down - s * right, ahead))


def solve(corners, tag_size, tag_height, measured):
    """`measured`: x_m, y_m, z_m of the lens, distance_m from lens to tag, faces 'front' or 'rear'."""
    names = {'x_m': (-.6, .6, 'Lens ahead of the LiDAR centre'), 'y_m': (-.5, .5, 'Lens left of the middle'),
             'z_m': (.03, 1.2, 'Lens height'), 'distance_m': (.6, 3., 'Distance from lens to tag')}
    for key, (low, high, label) in names.items():
        if not numbers((measured.get(key),), 1) or not low <= measured[key] <= high:
            raise ValueError(f'{label} must be {low:g}..{high:g} m')
    if measured.get('faces') not in ('front', 'rear'):
        raise ValueError('Choose whether the camera faces the front or the rear')
    seen = np.mean(np.asarray(corners, float).reshape(-1, 4, 2), axis=0)
    side = float(np.mean(np.linalg.norm(seen - np.roll(seen, 1, axis=0), axis=1)))
    if side < 45:
        raise ValueError(f'The tag is only {side:.0f} pixels wide. Put it closer, about 1 to 1.5 m away')
    facing = 0. if measured['faces'] == 'front' else math.pi
    sign = 1. if measured['faces'] == 'front' else -1.
    lens = np.array([measured['x_m'], measured['y_m'], measured['z_m']])
    centre = np.array([measured['x_m'] + sign * measured['distance_m'], 0., tag_height])
    h = tag_size / 2

    def picture(x):
        focal, pan, tilt, roll, turned = x
        toward = facing + turned
        right = np.array([math.sin(toward), -math.cos(toward), 0.])
        points = centre + np.outer((-h, h, h, -h), right) + np.outer((h, h, -h, -h), (0., 0., 1.))
        view = (points - lens) @ camera_axes(facing, pan, tilt, roll)
        return (focal * view[:, :2] / np.maximum(view[:, 2:], .05) + (WIDTH / 2, HEIGHT / 2)).ravel()

    x = np.array([side * measured['distance_m'] / tag_size, 0., 0., 0., 0.])
    step, damping = np.array([.1, 1e-5, 1e-5, 1e-5, 1e-4]), 1e-6
    # A nearly square view hardly shows how the tag itself is turned: prefer straight.
    prior = np.array([0., 0., 0., 0., 1 / .3])
    for _ in range(40):
        error = seen.ravel() - picture(x)
        jacobian = np.column_stack([(picture(x + step * (np.arange(5) == i)) - picture(x)) / step[i] for i in range(5)])
        change = np.linalg.solve(jacobian.T @ jacobian + np.diag(prior**2 + damping), jacobian.T @ error - prior**2 * x)
        x = x + change
        if np.abs(change / (1000., 1, 1, 1, 1)).max() < 1e-8:
            break
    rms = float(np.sqrt(np.mean((seen.ravel() - picture(x))**2) * 2))
    focal, pan, tilt, roll, _ = map(float, x)
    if not np.isfinite(x).all() or rms > 2.5:
        raise ValueError('The tag does not look upright and square to the camera. Straighten it and try again')
    if not 380 <= focal <= 950:
        raise ValueError(f'These measurements give an impossible lens ({focal:.0f} pixels; a webcam has about 500 to 700). '
                         'Check the distance and the black tag width')
    if abs(pan) > math.radians(20) or abs(tilt) > math.radians(30) or abs(roll) > math.radians(12):
        raise ValueError(f'The camera would point {math.degrees(pan):.0f} degrees sideways and {math.degrees(tilt):.0f} down. '
                         'Put the tag on the rover\'s middle line and check the lens and tag heights')
    from camera_autocal import rpy_from_matrix
    mount = dict(zip(('x_m', 'y_m', 'z_m', 'roll_rad', 'pitch_rad', 'yaw_rad'),
                     (round(float(v), 5) for v in (*lens, *rpy_from_matrix(camera_axes(facing, pan, tilt, roll))))))
    return {'camera_matrix': [[focal, 0., WIDTH / 2], [0., focal, HEIGHT / 2], [0, 0, 1]], 'distortion': [0.] * 5,
            'camera_extrinsics': mount, 'camera_facing_deg': round(math.degrees(facing + pan), 1),
            'tag_max_range_m': round(min(4., focal * tag_size / 30), 2),
            'rms_reprojection_px': round(rms, 3), 'stops': 1, 'accuracy': {'method': 'one picture and tape measure'}}
