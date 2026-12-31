"""LiDAR map kept between runs, in the arena frame fixed by the AprilTags.

A saved map is only a claim about the surroundings. It is used after the tags have
fixed the pose and several fresh scans agree with it; otherwise it is dropped.
"""
import json
import math
import os
from pathlib import Path

import numpy as np

from static_map import StaticMap, wrap

FORMAT = 1
PREPARE = 64                    # landmarks per control cycle; all at once takes a second
NEEDED, TRIES = 3, 12           # agreeing scans, scans examined
AGREE_M, AGREE_RAD = .30, .12   # against the tag pose
FILE_NAME = 'saved_map.json'


def survey_key(cfg):
    """Anything that moves the arena frame makes an old map meaningless."""
    s = cfg['assumed_samples']
    return json.dumps([cfg['arena_width_m'], cfg['arena_height_m'], cfg['grid_resolution_m'], s['tag_size_m'],
                       [[t['id'], t['x_rulebook'], t['y_rulebook'], t['z_m']] for t in s['tag_map']]])


def snapshot(cfg, landmarks, mapper):
    """Plain copy, taken on the control thread so it cannot change while writing."""
    n, grid = landmarks.count, mapper.grid
    rows = np.column_stack((landmarks.xy[:n], landmarks.var[:n], landmarks.point_var[:n], landmarks.hits[:n]))
    cells = []
    for cell, scans in mapper.hit_scans.items():
        bounds = grid.hit_bounds[cell[1], cell[0]]
        if scans >= 3 and grid.occupied[cell[1], cell[0]] and np.isfinite(bounds).all():
            cells.append([*cell, *(round(float(v), 3) for v in bounds)])
    return {'format': FORMAT, 'survey': survey_key(cfg), 'landmarks': rows, 'obstacles': cells,
            'holes': [list(p) for p in mapper.holes], 'piles': [list(p) for p in mapper.piles]}


def write(path, data):
    path = Path(path)
    data = dict(data, landmarks=[[round(v, 7) for v in row] for row in data['landmarks'].tolist()])
    partial = path.with_suffix('.partial')
    partial.write_text(json.dumps(data))
    os.replace(partial, path)


def read(path, cfg):
    """The saved map, or None with the reason it cannot be used."""
    try:
        data = json.loads(Path(path).read_text())
        if data['format'] != FORMAT:
            return None, 'Saved map has an older format; mapping again'
        if data['survey'] != survey_key(cfg):
            return None, 'Arena or tag measurements changed since the map was saved; mapping again'
        rows = np.array(data['landmarks'], float).reshape(-1, 6)[:StaticMap.MAX_POINTS]
        if not np.isfinite(rows).all():
            raise ValueError('not finite')
        data['landmarks'] = rows
        data['obstacles'] = [(int(c[0]), int(c[1]), *map(float, c[2:6])) for c in data['obstacles']]
        for name in ('holes', 'piles'):
            data[name] = [(float(x), float(y)) for x, y in data[name]]
        return data, ''
    except FileNotFoundError:
        return None, 'No saved map yet; mapping during this run'
    except (OSError, ValueError, KeyError, TypeError, IndexError):
        return None, 'Saved map is unreadable; mapping again'


def landmarks_from(data):
    result = StaticMap()
    for row in data['landmarks']:
        cell = math.floor(row[0] / result.CELL), math.floor(row[1] / result.CELL)
        if cell in result.cells:
            continue
        i = result.count
        result.cells[cell] = i
        result.xy[i], result.var[i], result.point_var[i], result.hits[i] = row[:2], row[2:4], row[4], row[5]
        result.count += 1
    result.dirty[:result.count] = True
    result.revision = 1
    return result


class SavedMapCheck:
    """Compare a saved map with fresh scans while the rover stands at the tags."""
    def __init__(self, path, cfg):
        self.data, self.message = read(path, cfg)
        self.landmarks = landmarks_from(self.data) if self.data else None
        self.agreed = self.tried = 0
        self.last_scan = None

    @property
    def pending(self):
        return self.landmarks is not None

    def prepare(self):
        """Some of the slow part, once per control cycle. True when it is finished."""
        return self.landmarks is None or self.landmarks._refresh_normals(PREPARE)

    def examine(self, ekf, scan):
        """Returns the landmarks once trusted. `pending` turns False when decided."""
        if not self.prepare():
            return None
        if scan.received == self.last_scan or not scan.points:
            return None
        self.last_scan = scan.received
        self.tried += 1
        pose = tuple(ekf.state[:3])
        match = self.landmarks.match(np.asarray(scan.points, float), pose, np.diag((.12**2, .12**2, .05**2)))
        if (match and math.dist(match['pose'][:2], pose[:2]) < AGREE_M
                and abs(wrap(match['pose'][2] - pose[2])) < AGREE_RAD):
            self.agreed += 1
        found = self.landmarks
        if self.agreed >= NEEDED:
            self.landmarks = None
            self.message = f'Using the saved map ({found.count} LiDAR landmarks)'
            return found
        if self.tried >= TRIES:
            self.landmarks = None
            self.message = 'Saved map does not match these surroundings; mapping again'
        return None
