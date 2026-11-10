#!/usr/bin/env python3
"""Reproduce the fixed-material slip, partial retreat, preload and pickup demo.

Default is a retained Gazebo GUI. Append --headless for an automated trial,
--no-recovery for the matched baseline. Explicit trailing arguments override
preset values through argparse; all resolved values are recorded per run.
"""
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
PRESET = [
    '--case', 'D', '--scene', 'recover-pickup', '--target-depth', '0.6',
    '--angle-deg', '0', '--entry-height-fraction', '0.5',
    '--shaft-mu', '0.10', '--cutting-force', '165', '--ground-mu', '0.2',
    '--speed', '0.5', '--retry-speed', '0.1', '--max-push', '1',
    '--recovery-action', 'boom', '--recovery-step', '1000',
    '--recovery-cap', '3000', '--recovery-attempts', '3',
]

if __name__ == '__main__':
    python = str(ROOT/'.venv/bin/python')
    os.execv(python, [python, str(ROOT/'spear_handling/insertion_experiment.py'),
                     *PRESET, *sys.argv[1:]])
