"""A smaller course for practising in a corridor. The competition settings stay as they are.

Standing at the start and looking along the corridor, x runs forward from the start line
and y runs from the left side to the right. Tag 0 stands on the left side facing across,
tag 1 on the start line facing along the corridor, as in the arena's start corner.
"""
import json
import os
from pathlib import Path

from competition_arena import BERM_DEPTH_M, numbers

LENGTH_M, WIDTH_M = (5.5, 9.), (2.6, 5.)
MIN_POINTS = 40             # an open side and end return few LiDAR points; each match is still checked


def corridor(length, width):
    """Settings that replace the arena ones for a clear floor of this size."""
    if (not numbers((length, width), 2) or not LENGTH_M[0] <= length <= LENGTH_M[1]
            or not WIDTH_M[0] <= width <= WIDTH_M[1]):
        raise ValueError(f'The corridor must be {LENGTH_M[0]:g}..{LENGTH_M[1]:g} m long and '
                         f'{WIDTH_M[0]:g}..{WIDTH_M[1]:g} m wide, measured as clear floor')
    split = round(width / 2, 3)
    return {'arena_width_m': float(length), 'arena_height_m': float(width),
            'arena_zones_rulebook': {'start': {'x_min': 0., 'x_max': 2.2, 'y_min': 0., 'y_max': split},
                                     'construction': {'x_min': .5, 'x_max': 2.6, 'y_min': split, 'y_max': float(width)},
                                     'excavation_x_min': round(length - 1.8, 3)}}


def default_spots(length, width):
    return {'dig_xy': [round(length - 1.1, 2), round(width / 2, 2)],
            'berm_xy': [1.6, round(max(width / 2 + BERM_DEPTH_M / 2 + .05, width - 1.2), 2)]}


def overlay(cfg):
    """The configuration the rover drives with."""
    practice = cfg['corridor_practice']
    if not isinstance(practice, dict) or set(practice) != {'active', 'length_m', 'width_m', 'dig_xy', 'berm_xy'}:
        raise ValueError('corridor_practice is incomplete')
    if not practice['active']:
        return cfg
    size = corridor(practice['length_m'], practice['width_m'])
    return dict(cfg, **size, lidar_min_points=min(cfg['lidar_min_points'], MIN_POINTS),
                dig_mission=dict(cfg['dig_mission'], dig_xy=practice['dig_xy'], berm_xy=practice['berm_xy'], craters=[]))


def choose(path, practice, length=None, width=None):
    """Switch between the competition arena and the corridor in the Pi configuration."""
    from config import load_config
    path = Path(path)
    old = load_config(path)['corridor_practice']
    new = dict(old, active=bool(practice))
    if practice:
        length = old['length_m'] if length is None else length
        width = old['width_m'] if width is None else width
        corridor(length, width)
        if (length, width) != (old['length_m'], old['width_m']):
            new.update(default_spots(length, width))
        new.update(length_m=float(length), width_m=float(width))
    raw = json.loads(path.read_text())
    raw['corridor_practice'] = new
    partial = path.with_suffix('.partial')
    partial.write_text(json.dumps(raw, indent=2) + '\n')
    os.replace(partial, path)


def map_name(practice):
    return 'saved_map_corridor.json' if practice else 'saved_map.json'
