"""Synthetic unit fixtures only; these are never benchmark result data."""
import json
import math
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/warehouse_benchmark'))
from warehouse_benchmark.metrics import Accumulator, CollisionEpisodes, errors, world_to_map
from warehouse_benchmark.assets import make_world, instrument_robot
from warehouse_benchmark.analyze import completeness, paired_differences, summarize, wilson


class AnalysisTests(unittest.TestCase):
    def test_invalid_pairs_do_not_become_zero_degradation(self):
        base = dict(seed=11, valid=True, success=True, localization_valid=True, collision_count=0,
                    travel_time_s=30, path_length_m=12, position_rmse_m=0.1, heading_rmse_rad=0.2)
        invalid = dict(base, valid=False)
        pair = paired_differences({'baseline': [base], 'noise': [invalid]})[0]
        self.assertFalse(pair['valid_pair'])
        self.assertIsNone(pair['mission_success_delta'])
        self.assertIsNone(pair['position_rmse_m_delta'])
        failed = dict(base, success=False, localization_valid=False, collision_count=1)
        pair = paired_differences({'baseline': [base], 'noise': [failed]})[0]
        self.assertEqual(pair['mission_success_delta'], -1)
        self.assertEqual(pair['collision_count_delta'], 1)
        self.assertIsNone(pair['travel_time_s_delta'])
        self.assertIsNone(pair['position_rmse_m_delta'])

    def test_attempt_without_result_is_incomplete(self):
        config = dict(conditions=[dict(name='baseline')], seeds=[11, 22])
        rows = [dict(condition='baseline', seed=11, result_recorded=True),
                dict(condition='baseline', seed=22, result_recorded=False)]
        report = completeness(config, rows)
        self.assertFalse(report['complete'])
        self.assertEqual(report['recorded_trials'], 1)
        rows[1]['result_recorded'] = True
        self.assertTrue(completeness(config, rows)['complete'])

    def test_failure_denominator_independent_of_localization(self):
        good = dict(valid=True, success=True, localization_valid=True, collision_count=0,
                    travel_time_s=30, path_length_m=12, position_rmse_m=0.1, heading_rmse_rad=0.2)
        failed = dict(good, success=False, localization_valid=False, collision_count=1,
                      travel_time_s=4, path_length_m=1, position_rmse_m=0.0)
        invalid = dict(good, valid=False, success=False)
        row = summarize({'fixture': [good, failed, invalid]})[0]
        self.assertEqual(row['mission_success_rate'], 0.5)
        self.assertAlmostEqual(row['end_to_end_success_rate'], 1/3)
        self.assertEqual(row['invalid'], 1)
        self.assertEqual(row['collision_count_mean'], 0.5)
        self.assertEqual(row['travel_time_s_mean'], 30)
        self.assertEqual(row['path_length_m_mean'], 12)
        self.assertEqual(row['position_rmse_m_mean'], 0.1)
        self.assertEqual(row['localization_valid'], 1)

    def test_no_valid_data_never_becomes_zero_error(self):
        row = summarize({'fixture': [dict(valid=False, localization_valid=False)]})[0]
        self.assertIsNone(row['mission_success_rate'])
        self.assertIsNone(row['position_rmse_m_mean'])

    def test_success_interval_remains_uncertain_with_five_successes(self):
        lower, upper = wilson(5, 5)
        self.assertLess(lower, 0.6)
        self.assertAlmostEqual(upper, 1.0)


class MetricsTests(unittest.TestCase):
    def test_wrapped_heading_error(self):
        p, h = errors((0, 0, math.pi-0.01), (0, 0, -math.pi+0.01))
        self.assertAlmostEqual(p, 0)
        self.assertAlmostEqual(h, -0.02)

    def test_fixed_alignment(self):
        x, y, a = world_to_map(1, 3, math.pi/2, [1, 2, math.pi/2])
        self.assertAlmostEqual(x, 1)
        self.assertAlmostEqual(y, 0)
        self.assertAlmostEqual(a, 0)

    def test_path_is_truth_and_missing_tf_is_not_zero_error(self):
        acc = Accumulator()
        acc.add((0, 0, 0), (1, 0, 0))
        acc.add((3, 4, 0))
        self.assertEqual(acc.result()['path_length_m'], 5)
        self.assertEqual(acc.result()['localization_coverage'], 0.5)
        self.assertEqual(acc.result()['position_rmse_m'], 1)

    def test_contact_episode_debounce(self):
        counter = CollisionEpisodes()
        for t, hit in [(0, True), (0.1, True), (0.2, False), (0.4, True), (1.0, True)]:
            counter.update(t, hit)
        self.assertEqual(counter.count, 2)


class AssetsTests(unittest.TestCase):
    def test_traction_changes_only_driven_wheel_coefficients(self):
        wheel = '<link name="{}"><collision name="wheel"><surface><friction><ode><mu>1</mu><mu2>1</mu2><slip1>0.035</slip1></ode></friction></surface></collision></link>'
        fixture = '<sdf><model>' + ''.join(wheel.format(n) for n in ('wheel_left_link', 'wheel_right_link')) + '<link name="scan"><sensor type="gpu_lidar"><noise><stddev>0.01</stddev></noise></sensor></link></model></sdf>'
        with tempfile.TemporaryDirectory() as d, patch('subprocess.check_output', return_value=fixture):
            a, b = Path(d)/'nominal', Path(d)/'slip'
            instrument_robot('fixture', a, .01)
            instrument_robot('fixture', b, .01, .02)
            base, slip = ET.parse(a), ET.parse(b)
            self.assertEqual([n.text for n in slip.findall('.//mu')], ['0.02', '0.02'])
            for key in ('mu', 'mu2'):
                for n in slip.findall('.//' + key):
                    n.text = '1'
            self.assertEqual(ET.tostring(base.getroot()), ET.tostring(slip.getroot()))
            for invalid in (0, -1, 1.1, float('nan'), float('inf')):
                with self.assertRaises(ValueError):
                    instrument_robot('fixture', b, .01, invalid)

    def test_world_repeats_and_density_is_nested(self):
        layout = ROOT / 'src/warehouse_benchmark/worlds/layout.json'
        with tempfile.TemporaryDirectory() as d:
            a, b, c = [Path(d) / n for n in ('a.sdf', 'b.sdf', 'c.sdf')]
            three = make_world(layout, a, 3, 11)
            six = make_world(layout, b, 6, 11)
            make_world(layout, c, 3, 11)
            self.assertEqual(a.read_bytes(), c.read_bytes())
            self.assertEqual(three, six[:3])
            self.assertEqual(len(ET.parse(b).findall('.//model')), 14)
            with self.assertRaises(ValueError):
                make_world(layout, a, 7, 11)

    def test_instrumentation_preserves_geometry_and_keeps_truth_off_tf(self):
        fixture = '''<sdf version="1.9"><model name="turtlebot3_waffle"><link name="base">
          <collision name="body"><geometry><box><size>1 2 3</size></box></geometry></collision>
          <sensor type="gpu_lidar" name="scan"><ray><noise><stddev>0.01</stddev></noise></ray></sensor>
          <sensor type="depth" name="camera"/></link></model></sdf>'''
        with tempfile.TemporaryDirectory() as d, patch('subprocess.check_output', return_value=fixture):
            out = Path(d) / 'robot.sdf'
            instrument_robot('fixture.xacro', out, 0.1)
            tree = ET.parse(out)
            self.assertEqual(tree.find('.//noise/stddev').text, '0.1')
            self.assertEqual(tree.find('.//box/size').text, '1 2 3')
            self.assertIsNone(tree.find(".//sensor[@type='depth']"))
            self.assertIsNotNone(tree.find(".//sensor[@type='contact']"))
            self.assertEqual(tree.find(".//sensor[@type='contact']/contact/topic").text, '/benchmark/contacts')
            self.assertIsNone(tree.find('.//plugin/tf_topic'))
            with self.assertRaises(ValueError):
                instrument_robot('fixture', out, float('nan'))

    def test_goals_and_spawn_clear_static_obstacles(self):
        share = ROOT / 'src/warehouse_benchmark'
        layout = json.loads((share / 'worlds/layout.json').read_text())
        mission = json.loads((share / 'config/mission.json').read_text())
        ox, oy, _ = mission['map_origin_world']
        for goal in mission['goals']:
            x, y, _ = goal['pose']
            for bx, by, w, d, _ in layout['boxes']:
                dx, dy = max(abs(x+ox-bx)-w/2, 0), max(abs(y+oy-by)-d/2, 0)
                self.assertGreater(math.hypot(dx, dy), 0.3)


if __name__ == '__main__':
    unittest.main()
