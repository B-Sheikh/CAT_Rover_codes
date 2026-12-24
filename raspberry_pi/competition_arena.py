"""Rulebook arena geometry and setup measurements for the Pi dashboard."""
import math


BERM_WIDTH_M = 1.25
BERM_DEPTH_M = .90
MARKER_BORDER_M = .020
MARKER_LABEL_M = .010
MARKER_HEIGHT_LIMIT_M = .60
MARKER_SIDE_LIMIT_M = .25
DEFAULT_TAG_SIZE_M = .16
# IDs 0 and 1 sit on the two walls meeting at the start corner. Keep the
# black-square centres 0.5 m along each wall so the marker boards stay in-bounds.
TAG_LAYOUT = (
    (0, 'top', .50, 0., .40),
    (1, 'left', 0., .50, .40),
)


def numbers(values, size):
    return (isinstance(values, (list, tuple)) and len(values) == size
            and all(type(value) in (int, float) and -1e6 < value < 1e6 for value in values))


def inside_rect(point, rect):
    return (rect['x_min'] <= point[0] <= rect['x_max']
            and rect['y_min'] <= point[1] <= rect['y_max'])


def validate_zones(cfg):
    width, height = cfg['arena_width_m'], cfg['arena_height_m']
    if not numbers((width, height), 2) or not (0 < width <= cfg['map_size_m'] and 0 < height <= cfg['map_size_m']):
        raise ValueError('Arena dimensions must be positive and fit the occupancy map')
    zones = cfg['arena_zones_rulebook']
    for name in ('start', 'construction'):
        bounds = zones[name]
        x0, x1, y0, y1 = (bounds[key] for key in ('x_min', 'x_max', 'y_min', 'y_max'))
        if not numbers((x0, x1, y0, y1), 4) or not (0 <= x0 < x1 <= width and 0 <= y0 < y1 <= height):
            raise ValueError(f'The {name} zone must fit inside the arena')
    dig_x = zones['excavation_x_min']
    construction = zones['construction']
    if (not numbers((dig_x,), 1) or not max(zones['start']['x_max'], construction['x_max']) < dig_x < width
            or zones['start']['y_max'] > construction['y_min']
            or construction['x_max'] - construction['x_min'] < BERM_WIDTH_M
            or construction['y_max'] - construction['y_min'] < BERM_DEPTH_M):
        raise ValueError('Check the excavation boundary and room for the berm inside the construction zone')


def reference_setup(cfg):
    """Populate the UI with the proposed layout and any already saved measurements."""
    samples = cfg['assumed_samples']
    by_id = {tag['id']: tag for tag in samples['tag_map']}
    tags = {}
    for tag_id, wall, x, y, z in TAG_LAYOUT:
        measured = by_id.get(tag_id, {})
        tags[str(tag_id)] = {
            'wall': wall,
            'xyz': [measured.get('x_rulebook', x), measured.get('y_rulebook', y), measured.get('z_m', z)]
        }
    return {'tags': tags, 'tag_size_m': samples.get('tag_size_m') or DEFAULT_TAG_SIZE_M,
            'berm_center_xy': cfg['competition_berm_center_rulebook'],
            'dump_offset_m': cfg['competition_dump_offset_m'],
            'dump_heading_deg': cfg['competition_recipe'].get('drop_heading_clockwise_deg')}


def validate_marker_positions(cfg, tags, tag_size):
    if (not numbers((tag_size,), 1) or tag_size <= 0
            or tag_size + 2 * MARKER_BORDER_M + MARKER_LABEL_M > MARKER_SIDE_LIMIT_M + 1e-9):
        raise ValueError('Black tag, white border and ID label must fit within 250 mm')
    if len(tags) != 2 or {tag['id'] for tag in tags} != {tag[0] for tag in TAG_LAYOUT}:
        raise ValueError('Survey AprilTags 0 and 1 on the two start-corner walls')
    start = cfg['arena_zones_rulebook']['start']
    half_side = tag_size / 2 + MARKER_BORDER_M
    for tag in tags:
        tag_id = tag['id']
        wall = TAG_LAYOUT[tag_id][1]
        x, y, z = (tag[key] for key in ('x_rulebook', 'y_rulebook', 'z_m'))
        if not numbers((x, y, z), 3) or not half_side <= z <= MARKER_HEIGHT_LIMIT_M - half_side - MARKER_LABEL_M:
            raise ValueError(f'Tag {tag_id}: the whole marker must sit below 0.60 m and above the sand')
        along, across, end = (x, y, start['x_max']) if wall == 'top' else (y, x, start['y_max'])
        if not (0 <= across <= .10 and half_side <= along <= end - half_side):
            raise ValueError(f'Tag {tag_id}: measure the centre on the designated {wall} starting-zone wall')
        expected_yaw = 0. if wall == 'top' else math.pi / 2
        if (not numbers((tag['roll_rad'], tag['pitch_rad'], tag['yaw_internal_rad']), 3)
                or abs(math.remainder(tag['roll_rad'] - math.pi / 2, math.tau)) > .15
                or abs(math.remainder(tag['pitch_rad'], math.tau)) > .15
                or abs(math.remainder(tag['yaw_internal_rad'] - expected_yaw, math.tau)) > .15):
            raise ValueError(f'Tag {tag_id}: mount upright and face the marker into the arena')


def berm_bounds(cfg):
    centre = cfg['competition_berm_center_rulebook']
    if not numbers(centre, 2):
        raise ValueError('Enter the measured centre of the judge-marked berm target')
    x, y = centre
    dx, dy = BERM_WIDTH_M / 2, BERM_DEPTH_M / 2
    construction = cfg['arena_zones_rulebook']['construction']
    if not all(inside_rect(point, construction) for point in ((x-dx, y-dy), (x+dx, y+dy))):
        raise ValueError('The 1.25 × 0.90 m berm target must fit within the construction zone')
    bounds = {'x_min': x-dx, 'x_max': x+dx,
              'y_min': cfg['arena_height_m']-y-dy, 'y_max': cfg['arena_height_m']-y+dy}
    return bounds


def apply_tag_survey(cfg, survey):
    """Apply measured start-corner tag positions for the route-only mission."""
    if not isinstance(survey, dict) or survey.get('verified') is not True:
        raise ValueError('Confirm the arena and AprilTag measurements before starting')
    raw = survey.get('tags')
    expected = {str(tag_id) for tag_id, *_ in TAG_LAYOUT}
    if not isinstance(raw, dict) or set(raw) != expected:
        raise ValueError('Enter measured XYZ coordinates for AprilTags 0 and 1')
    tags = []
    for tag_id, wall, *_ in TAG_LAYOUT:
        xyz = raw[str(tag_id)]
        if not numbers(xyz, 3):
            raise ValueError(f'Enter measured X, Y and Z coordinates for tag {tag_id}')
        x, y, z = xyz
        tags.append({'id': tag_id, 'x_rulebook': x, 'y_rulebook': y, 'z_m': z,
                     'roll_rad': math.pi/2, 'pitch_rad': 0.,
                     'yaw_internal_rad': 0. if wall == 'top' else math.pi/2})
    tag_size = survey.get('tag_size_m')
    validate_marker_positions(cfg, tags, tag_size)
    return dict(cfg, assumed_samples=dict(cfg['assumed_samples'], tag_map=tags,
                                           tag_size_m=tag_size))


def apply_survey(cfg, survey):
    """Use the operator's measured setup for this mission only."""
    if not isinstance(survey, dict) or survey.get('verified') is not True:
        raise ValueError('Confirm the arena, tag placements and discharge measurements before starting')
    raw = survey.get('tags')
    if not isinstance(raw, dict) or set(raw) != {str(row[0]) for row in TAG_LAYOUT}:
        raise ValueError('Enter measured XYZ coordinates for tags 0 and 1')
    tags = []
    for tag_id, wall, *_ in TAG_LAYOUT:
        xyz = raw[str(tag_id)]
        if not numbers(xyz, 3):
            raise ValueError(f'Enter measured X, Y and Z coordinates for tag {tag_id}')
        x, y, z = xyz
        tags.append({'id': tag_id, 'x_rulebook': x, 'y_rulebook': y, 'z_m': z,
                     'roll_rad': math.pi/2, 'pitch_rad': 0.,
                     'yaw_internal_rad': 0. if wall == 'top' else math.pi/2})
    tag_size = survey.get('tag_size_m')
    validate_marker_positions(cfg, tags, tag_size)
    offset = survey.get('dump_offset_m')
    heading = survey.get('dump_heading_deg')
    if not numbers(offset, 2) or not numbers((heading,), 1) or abs(heading) > 360:
        raise ValueError('Enter the measured forward/left discharge offset and clockwise drop heading')
    result = dict(cfg, assumed_samples=dict(cfg['assumed_samples'], tag_map=tags, tag_size_m=tag_size),
                  competition_berm_center_rulebook=survey.get('berm_center_xy'),
                  competition_dump_offset_m=offset,
                  competition_recipe=dict(cfg['competition_recipe'], drop_heading_clockwise_deg=heading))
    berm_bounds(result)
    return result
