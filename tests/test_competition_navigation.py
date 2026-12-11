"""Competition profile wiring between config and arena mapper."""
import sys
from pathlib import Path
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'raspberry_pi'))
from arena_frame import rulebook_to_internal
from competition_navigation import ArenaObstacleMapper
from config import autonomy_ready, load_config


ROOT = Path(__file__).resolve().parents[1]


class CompetitionProfileTests(unittest.TestCase):
    def test_dual_example_loads_with_competition_fields_and_stays_inhibited(self):
        cfg = load_config(ROOT / 'raspberry_pi' / 'config.dual.example.json')
        self.assertFalse(cfg['competition_mode'])
        self.assertFalse(autonomy_ready(cfg))
        self.assertEqual(cfg['measurement_status'], 'MEASURE')

    def test_competition_mapper_initializes_start_zone_on_square_grid(self):
        cfg = load_config(ROOT / 'raspberry_pi' / 'config.dual.example.json')
        cfg['competition_mode'] = True
        cfg['lidar_mode'] = 'pitched'
        mapper = ArenaObstacleMapper(cfg)
        x, y = rulebook_to_internal(1.0, 2.5, cfg['arena_height_m'])
        cell = mapper.grid.cell(x, y)
        self.assertTrue(mapper.grid.free[cell[1], cell[0]])


if __name__ == '__main__':
    unittest.main()
