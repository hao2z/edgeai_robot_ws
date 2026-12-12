"""Local-only result/preview checks. Never invokes a real motion request."""
import contextlib
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from scripts.deployment import remote_motion_test as tool


class RemoteMotionResultsTest(unittest.TestCase):
    def test_preview_does_not_connect_or_consume_credentials(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            config = root / 'hosts.json'
            config.write_text(json.dumps({'robot2': {'username': 'grumpy'}}))
            connection = Mock(side_effect=AssertionError('Preview must not connect'))
            args = ['remote_motion_test.py', '--robots', 'robot2', '--config', str(config), '--run-id', 'preview-test']
            with patch.object(tool, 'ROOT', root), patch.object(tool.sys, 'argv', args), \
                    patch.object(tool.sys, 'stdin', None), \
                    patch.dict(tool.sys.modules, {'robot_ssh': SimpleNamespace(connect=connection)}), \
                    contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(tool.main(), 0)
            connection.assert_not_called()
            self.assertTrue((root / 'runtime/real-motion/preview-test/preview.json').is_file())

    def test_summary_keeps_rotation_units_and_direction(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'motion.csv'
            path.write_text('elapsed_s,phase,setpoint_rad/s,measured_rad/s,odom_x_m,odom_y_m\n'
                            '0,forward,0.15,0,0,0\n'
                            '1,forward,0.15,0.14,0.01,0\n'
                            '4,reverse,-0.15,-0.13,0,0\n')
            result = tool.summarize(path)
            self.assertEqual(result['samples'], 3)
            self.assertEqual(result['unit'], 'rad/s')
            self.assertAlmostEqual(result['phases']['forward']['settled_mean'], .14)
            self.assertLess(result['phases']['reverse']['mean'], 0)
            self.assertAlmostEqual(result['max_translation_from_first_sample_m'], .01)

    def test_preview_accepts_user_speed_and_duration_without_test_caps(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            config = root / 'hosts.json'
            config.write_text(json.dumps({'robot2': {'username': 'grumpy'}}))
            args = ['remote_motion_test.py', '--robots', 'robot2', '--config', str(config),
                    '--mode', 'translate', '--speed', '0.3', '--seconds', '20', '--pause', '0']
            with patch.object(tool, 'ROOT', root), patch.object(tool.sys, 'argv', args), \
                    patch.object(tool.sys, 'stdin', None), contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(tool.main(), 0)

    def test_report_distinguishes_completion_from_speed_tracking(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)
            (path / 'request.json').write_text(json.dumps({'robot': 'robot2', 'username': 'grumpy', 'mode': 'translate'}))
            (path / 'result.json').write_text(json.dumps({'phase': 'completed', 'exit_code': 0}))
            (path / 'motion.csv').write_text(
                'elapsed_s,phase,setpoint_m/s,measured_m/s,odom_x_m,odom_y_m\n'
                '0,forward,0.1,0.08,0,0\n1,forward,0.1,0.08,0.08,0\n'
                '3,stop,0,0,0.08,0\n4,final_stop,0,0,0.02,0\n')
            output = io.StringIO()
            with contextlib.redirect_stdout(output):
                tool.report(path)
            self.assertIn('已完成', output.getvalue())
            self.assertIn('-20.0%', output.getvalue())
            self.assertIn('0.020 m', output.getvalue())
            self.assertTrue((path / 'summary.json').is_file())


if __name__ == '__main__':
    unittest.main()
