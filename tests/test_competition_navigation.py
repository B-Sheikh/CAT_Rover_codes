"""Competition profile wiring between config and arena mapper."""
import sys
import json
import tempfile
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

    def commissioned_config(self, directory):
        cfg = load_config(ROOT / 'raspberry_pi' / 'config.dual.example.json')
        cfg.update(hardware_confirmed=True, calibration_confirmed=True,
                   measurement_status='CONFIRMED', lidar_mode='pitched',
                   competition_mode=True, controller_layout='dual')
        samples = cfg['assumed_samples']
        samples.update(imu_confirmed=True, camera_mount='fixed_rear',
                       webcam_width_px=640, webcam_height_px=480,
                       camera_latency_s=.1, camera_exposure=10,
                       camera_calibration_path=str(Path(directory) / 'camera.json'),
                       camera_extrinsics={'x_m':.05,'y_m':0.,'z_m':.2,
                                          'roll_rad':0.,'pitch_rad':0.,'yaw_rad':0.},
                       tag_size_m=.16, tag_max_range_m=2.,
                       tag_map=[{'id':1,'x_rulebook':.2,'y_rulebook':.4,'z_m':.5,
                                 'roll_rad':0.,'pitch_rad':0.,'yaw_internal_rad':0.}],
                       lidar_mount_height_m=.5, lidar_pitch_deg=15.,
                       slip_threshold_m=.04,
                       mission_stops_rulebook=[{'kind':'pickup','x':8.,'y':1.},
                                               {'kind':'drop','x':1.9,'y':4.2}],
                       actuator_times_s={key:1. for key in
                           ('APPROACH','ALIGN','BUCKET_POSITIONING','PENETRATION',
                            'SCOOP','LIFT','DUMP','RESET')},
                       require_hx711=True, hx711_scale_kg_per_count=.001,
                       load_min_kg=1., empty_max_kg=.1)
        calibration={'resolution':[640,480],
                     'camera_matrix':[[500,0,320],[0,500,240],[0,0,1]],
                     'distortion':[0,0,0,0,0]}
        Path(samples['camera_calibration_path']).write_text(json.dumps(calibration))
        return cfg

    def test_autonomy_gate_checks_calibration_file_and_load_cell_requirement(self):
        with tempfile.TemporaryDirectory() as directory:
            cfg=self.commissioned_config(directory)
            self.assertTrue(autonomy_ready(cfg))
            cfg['assumed_samples']['require_hx711']=False
            self.assertFalse(autonomy_ready(cfg))

    def test_autonomy_gate_rejects_malformed_or_mismatched_camera_calibration(self):
        with tempfile.TemporaryDirectory() as directory:
            cfg=self.commissioned_config(directory)
            path=Path(cfg['assumed_samples']['camera_calibration_path'])
            path.write_text('{"resolution":[320,240]}')
            self.assertFalse(autonomy_ready(cfg))

    def test_autonomy_gate_rejects_out_of_arena_mission_and_unbounded_slip(self):
        with tempfile.TemporaryDirectory() as directory:
            cfg=self.commissioned_config(directory)
            cfg['assumed_samples']['mission_stops_rulebook'][0]['x']=10.
            self.assertFalse(autonomy_ready(cfg))
            cfg=self.commissioned_config(directory)
            cfg['assumed_samples']['slip_threshold_m']=.5
            self.assertFalse(autonomy_ready(cfg))

    def test_autonomy_gate_requires_valid_tag_reacquisition_waypoint(self):
        with tempfile.TemporaryDirectory() as directory:
            cfg=self.commissioned_config(directory)
            cfg['assumed_samples']['tag_reacquisition_waypoint_rulebook']=[10.,2.]
            self.assertFalse(autonomy_ready(cfg))


if __name__ == '__main__':
    unittest.main()
