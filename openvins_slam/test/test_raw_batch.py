"""Exercise the RAW batch CLI with a stand-in for ros2 launch."""

from datetime import datetime, timedelta
import importlib.util
import os
from pathlib import Path
import signal
import subprocess
import sys
from tempfile import TemporaryDirectory
from textwrap import dedent
import time
import unittest
from unittest.mock import patch


SCRIPT = Path(__file__).resolve().parents[1] / 'scripts' / 'batch_slam_from_raw.py'
TUM_ROW = '1.000000000 0 0 0 0 0 0 1\n'
FAKE_ROS2 = dedent('''\
    import sys
    import time
    from pathlib import Path

    assert sys.argv[1:4] == ['launch', 'openvins_slam', 'slam_from_raw.launch.py']
    args = dict(arg.split(':=', 1) for arg in sys.argv[4:])
    assert args['batch_mode'] == 'true'
    config = Path(args['config'])
    mode = config.read_text().strip()
    if mode != 'missing':
        raw_name = Path(args['in_raw']).name
        trajectory = Path(args['outdir']) / f'openvins_{raw_name}_{config.stem}_trajectory.txt'
        trajectory.write_text('1.000000000 0 0 0 0 0 0 1\\n')
    print(f"cache={args.get('cache')} cameras={args.get('cameras')}", flush=True)
    print(f'stdout {config.name}', flush=True)
    print(f'stderr {config.name}', file=sys.stderr, flush=True)
    if mode == 'interrupt':
        time.sleep(15)
    if mode == 'failure':
        sys.exit(7)
    ''')


class RawBatchTest(unittest.TestCase):
    def setUp(self):
        temporary = TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        root = Path(temporary.name)
        self.in_raw = root / 'raw data'
        self.in_raw.mkdir()
        self.config_dir = root / 'config files'
        self.config_dir.mkdir()
        self.outdir = root / 'results' / 'batch output'
        self.logdir = self.outdir / 'log'
        fake_ros2 = root / 'ros2'
        fake_ros2.write_text(f'#!{sys.executable}\n' + FAKE_ROS2)
        fake_ros2.chmod(0o755)
        self.env = dict(os.environ, PATH=f'{root}{os.pathsep}{os.environ["PATH"]}')
        self.args = [
            '--in-raw', f'{self.in_raw}/', '--config-dir', str(self.config_dir),
            '--outdir', str(self.outdir),
        ]

    def write_config(self, name, mode='success'):
        (self.config_dir / name).write_text(mode)

    def run_batch(self, *extra_args):
        return subprocess.run(
            [sys.executable, str(SCRIPT), *self.args, *extra_args], env=self.env,
            capture_output=True, text=True, timeout=10,
        )

    def test_runs_top_level_yaml_in_order_and_pairs_trajectory_with_log(self):
        self.write_config('b slow.yml')
        self.write_config('a fast.yaml')
        self.write_config('notes.txt')
        (self.config_dir / 'nested').mkdir()
        self.write_config('nested/ignored.yaml')
        cameras = self.in_raw / 'camera calib.yaml'
        cameras.touch()

        result = self.run_batch('--cache', 'false', '--cameras', str(cameras))

        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertLess(result.stdout.index('stdout a fast.yaml'), result.stdout.index('stdout b slow.yml'))
        self.assertIn('stderr a fast.yaml', result.stdout)
        trajectories = sorted(self.outdir.glob('*.txt'))
        self.assertEqual(len(trajectories), 2)
        self.assertEqual(len(list(self.logdir.glob('*.log'))), 2)
        self.assertEqual(set(self.outdir.iterdir()), {self.logdir, *trajectories})
        for trajectory, config in zip(trajectories, ('a fast.yaml', 'b slow.yml')):
            self.assertRegex(trajectory.name, rf'^raw data_{Path(config).stem}_\d{{14}}\.txt$')
            self.assertEqual(trajectory.read_text(), TUM_ROW)
            log = (self.logdir / trajectory.with_suffix('.log').name).read_text()
            self.assertIn(f'cache=false cameras={cameras}', log)
            self.assertIn(f'stdout {config}', log)
            self.assertIn(f'stderr {config}', log)
            self.assertIn(f'Saved {trajectory}', log)

    def test_continues_after_nonzero_exit_and_missing_trajectory(self):
        self.write_config('a_failure.yaml', 'failure')
        self.write_config('b_missing.yaml', 'missing')
        self.write_config('c_success.yaml')

        result = self.run_batch()

        self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
        trajectories = list(self.outdir.glob('*.txt'))
        self.assertEqual(len(trajectories), 1)
        self.assertTrue(trajectories[0].name.startswith('raw data_c_success_'))
        self.assertEqual(set(self.outdir.iterdir()), {self.logdir, *trajectories})
        for name in ('a_failure', 'b_missing', 'c_success'):
            log, = self.logdir.glob(f'raw data_{name}_*.log')
            self.assertIn(f'stderr {name}.yaml', log.read_text())

    def test_empty_config_directory_is_an_input_error(self):
        result = self.run_batch()

        self.assertEqual(result.returncode, 2)
        self.assertIn(str(self.config_dir), result.stderr)
        self.assertFalse(self.outdir.exists())

    def test_missing_explicit_calibration_is_an_input_error(self):
        self.write_config('config.yaml')
        cameras = self.in_raw / 'missing.yaml'

        result = self.run_batch('--cameras', str(cameras))

        self.assertEqual(result.returncode, 2)
        self.assertIn(str(cameras), result.stderr)
        self.assertFalse(self.outdir.exists())

    def test_same_second_rerun_preserves_earlier_files(self):
        self.write_config('config.yaml')
        self.logdir.mkdir(parents=True)
        old_output = self.outdir / 'raw data_config_20261126120000.txt'
        old_log = self.logdir / old_output.with_suffix('.log').name
        old_output.write_text('earlier trajectory')
        old_log.write_text('earlier log')
        spec = importlib.util.spec_from_file_location('raw_batch', SCRIPT)
        batch = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(batch)
        now = datetime(2026, 11, 26, 12, 0, 0)

        with patch.dict(os.environ, self.env), patch.object(batch, 'datetime') as clock:
            clock.now.side_effect = [now, now + timedelta(seconds=1)]
            self.assertEqual(batch.main(self.args), 0)

        self.assertEqual(old_output.read_text(), 'earlier trajectory')
        self.assertEqual(old_log.read_text(), 'earlier log')
        self.assertEqual((self.outdir / 'raw data_config_20261126120001.txt').read_text(), TUM_ROW)
        self.assertTrue((self.logdir / 'raw data_config_20261126120001.log').is_file())

    def test_interrupt_keeps_streamed_log_and_skips_later_configs(self):
        self.write_config('a_running.yaml', 'interrupt')
        self.write_config('b_pending.yaml')

        with subprocess.Popen(
            [sys.executable, str(SCRIPT), *self.args], env=self.env,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
        ) as batch:
            try:
                deadline = time.monotonic() + 5
                while time.monotonic() < deadline and batch.poll() is None:
                    logs = list(self.logdir.glob('raw data_a_running_*.log'))
                    if logs and 'stderr a_running.yaml' in logs[0].read_text():
                        break
                    time.sleep(0.02)
                else:
                    self.fail('The running child did not stream its log')
                batch.send_signal(signal.SIGINT)
                stdout, _ = batch.communicate(timeout=10)
                self.assertEqual(batch.returncode, 130, stdout)
                self.assertIn('stderr a_running.yaml', stdout)
            finally:
                if batch.poll() is None:
                    batch.kill()

        self.assertEqual(set(self.outdir.iterdir()), {self.logdir})
        log, = self.logdir.glob('*.log')
        self.assertIn('stderr a_running.yaml', log.read_text())
