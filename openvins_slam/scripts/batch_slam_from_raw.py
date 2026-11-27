#!/usr/bin/env python3
"""Run RAW offline SLAM serially with all YAML configs in a directory."""

import argparse
from contextlib import suppress
from datetime import datetime
import os
from pathlib import Path
import signal
import subprocess
import sys
from tempfile import TemporaryDirectory
import time


def _absolute_path(value):
    if not value.strip():
        raise argparse.ArgumentTypeError('expected a nonempty path')
    try:
        return Path(value).expanduser().absolute()
    except RuntimeError as error:
        raise argparse.ArgumentTypeError(str(error)) from error


def _reserve_run(outdir, logdir, raw_name, config_name):
    while True:
        now = datetime.now()
        name = f'{raw_name}_{config_name}_{now:%Y%m%d%H%M%S}'
        trajectory = outdir / f'{name}.txt'
        log_path = logdir / f'{name}.log'
        # Use the log as the reservation even if another run has yet to publish its trajectory.
        if not os.path.lexists(trajectory):
            try:
                return trajectory, log_path, log_path.open('xb')
            except FileExistsError:
                pass
        time.sleep(1 - now.microsecond / 1_000_000)


def _tee(log, data):
    log.write(data)
    log.flush()
    sys.stdout.buffer.write(data)
    sys.stdout.buffer.flush()


def _report(log, message):
    _tee(log, f'{message}\n'.encode(errors='backslashreplace'))


def _stop_launch(process):
    with suppress(ProcessLookupError):
        os.killpg(process.pid, signal.SIGINT)
    try:
        # Let launch finish its own SIGTERM and SIGKILL timers first.
        output, _ = process.communicate(timeout=12)
    except (subprocess.TimeoutExpired, KeyboardInterrupt):
        with suppress(ProcessLookupError):
            os.killpg(process.pid, signal.SIGKILL)
        output, _ = process.communicate()
    return output


def _stream_launch(command, environment, log):
    with subprocess.Popen(
        command, env=environment, start_new_session=True,
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
    ) as process:
        try:
            while chunk := process.stdout.read1(65536):
                _tee(log, chunk)
            return process.wait()
        except (KeyboardInterrupt, OSError):
            tail = _stop_launch(process)
            if tail:
                with suppress(OSError):
                    _tee(log, tail)
            raise


def _run_config(args, config, logdir):
    raw_name = args.in_raw.name
    trajectory, log_path, log = _reserve_run(args.outdir, logdir, raw_name, config.stem)
    with log:
        try:
            _report(log, f'Running {config}')
            with TemporaryDirectory(prefix='.raw-batch-', dir=args.outdir) as temporary:
                command = [
                    'ros2', 'launch', 'openvins_slam', 'slam_from_raw.launch.py',
                    f'config:={config}', f'in_raw:={args.in_raw}', f'outdir:={temporary}',
                    'batch_mode:=true',
                ]
                if args.cameras is not None:
                    command.append(f'cameras:={args.cameras}')
                if args.cache is not None:
                    command.append(f'cache:={args.cache}')
                environment = dict(os.environ, ROS_LOG_DIR=f'{temporary}/ros-log', TMPDIR=temporary)
                status = _stream_launch(command, environment, log)
                if status:
                    raise RuntimeError(f'ros2 launch exited with status {status}')

                # Match the default filename from raw_output_paths().
                staged = Path(temporary) / f'openvins_{raw_name}_{config.stem}_trajectory.txt'
                if not staged.is_file() or staged.stat().st_size == 0:
                    raise RuntimeError('calculation produced no TUM trajectory')
                if os.path.lexists(trajectory):
                    raise FileExistsError(f'trajectory already exists at {trajectory}')
                staged.replace(trajectory)
        except (OSError, RuntimeError) as error:
            _report(log, f'Failed {config.name} ({error})\nLog written to {log_path}')
            return False
        except KeyboardInterrupt:
            _report(log, f'Interrupted {config.name}\nLog written to {log_path}')
            raise
        _report(log, f'Saved {trajectory}')
    return True


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--in-raw', type=_absolute_path, required=True, help='RAW dataset directory')
    parser.add_argument('--config-dir', type=_absolute_path, required=True, help='directory of .yaml and .yml configs')
    parser.add_argument('--outdir', type=_absolute_path, required=True, help='trajectory and log output directory')
    parser.add_argument('--cameras', type=_absolute_path, help='calibration file (defaults to RAW calibration lookup)')
    parser.add_argument('--cache', choices=('true', 'false'), help='preload compressed images (defaults to YAML or true)')
    args = parser.parse_args(argv)

    try:
        if args.in_raw.name in ('', '..') or not args.in_raw.is_dir():
            parser.error(f'invalid RAW input directory {args.in_raw}')
        if args.cameras is not None and not args.cameras.is_file():
            parser.error(f'calibration file does not exist {args.cameras}')
        configs = sorted(path for path in args.config_dir.iterdir()
                         if path.suffix in ('.yaml', '.yml') and path.is_file())
        if not configs:
            parser.error(f'no .yaml or .yml files in {args.config_dir}')
        logdir = args.outdir / 'log'
        logdir.mkdir(parents=True, exist_ok=True)
    except OSError as error:
        parser.error(str(error))

    failures = 0
    try:
        for config in configs:
            try:
                if not _run_config(args, config, logdir):
                    failures += 1
            except OSError as error:
                print(f'Failed {config.name} ({error})', file=sys.stderr, flush=True)
                failures += 1
    except KeyboardInterrupt:
        print('RAW batch interrupted.', file=sys.stderr, flush=True)
        return 130

    print(f'RAW batch finished with {len(configs) - failures} succeeded, {failures} failed.', flush=True)
    return int(failures > 0)


if __name__ == '__main__':
    sys.exit(main())
