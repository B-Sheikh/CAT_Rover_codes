"""Software fence around the configured arena, for open ground without walls.

This depends on the AprilTag/encoder pose. It is not a substitute for the motor
power cutoff: a wrong tag survey or camera mount moves the fence with it.
"""
import math


MOST_DOUBT_M = .20


def footprint_margin(pose, cfg):
    """Smallest distance from a chassis corner to the fence; negative is outside."""
    x, y, yaw = pose
    co, si = math.cos(yaw), math.sin(yaw)
    half_l, half_w = cfg['body_length_m'] / 2, cfg['body_width_m'] / 2
    margins = []
    for bx, by in ((half_l, half_w), (half_l, -half_w), (-half_l, half_w), (-half_l, -half_w)):
        wx, wy = x + co*bx - si*by, y + si*bx + co*by
        margins += [wx, wy, cfg['arena_width_m'] - wx, cfg['arena_height_m'] - wy]
    return min(margins)


def _comes_back(pose, left, right, cfg, now):
    """Outside, only a motion that leads back in is allowed: driving inwards or turning on the spot."""
    v, w = (left + right) / 2, (right - left) / cfg['track_width_m']
    if abs(v) < .01:
        return abs(w) > .01
    x, y, yaw = pose
    ahead = footprint_margin((x + v*math.cos(yaw + w*.25)*.5, y + v*math.sin(yaw + w*.25)*.5, yaw + w*.5), cfg)
    return ahead > now + .1 * abs(v)


def check_boundary(pose, left_mps, right_mps, measured, cfg, position_std=0.):
    """Raise if the chassis is outside, or could not stop inside, the fence."""
    # A pose this uncertain says little about the edge; standing still would not improve it.
    allowance = min(position_std, MOST_DOUBT_M)
    here = footprint_margin(pose, cfg) - allowance
    if here < 0 and not _comes_back(pose, left_mps, right_mps, cfg, here + allowance):
        raise RuntimeError(f'Virtual boundary: rover is within {allowance:.2f} m position uncertainty of, '
                           f'or beyond, the {cfg["arena_width_m"]:g} x {cfg["arena_height_m"]:g} m limit')
    commanded = (left_mps + right_mps) / 2, (right_mps - left_mps) / cfg['track_width_m']
    for v, w in (commanded, measured):
        x, y, yaw = pose
        travel_s = cfg['reaction_s'] + abs(v) / (2 * cfg['braking_mps2'])
        for _ in range(math.ceil(travel_s / .05)):
            x += v * math.cos(yaw + w*.025) * .05
            y += v * math.sin(yaw + w*.025) * .05
            yaw += w * .05
            margin = footprint_margin((x, y, yaw), cfg) - allowance
            if margin < 0 and margin < here and here >= 0:
                raise RuntimeError('Virtual boundary: stopped because the rover would cross the '
                                   f'{cfg["arena_width_m"]:g} x {cfg["arena_height_m"]:g} m limit')
