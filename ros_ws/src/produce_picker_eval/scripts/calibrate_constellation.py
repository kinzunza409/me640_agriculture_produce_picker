#!/usr/bin/env python3
"""
Thin CLI wrapper — see produce_picker_eval/calibrate_constellation.py for the logic.

Run from the package root after `source install/setup.bash`, or directly
before a colcon build (this adds the sibling source directory to sys.path
as a dev-time fallback).
"""

import pathlib
import sys

try:
    from produce_picker_eval.calibrate_constellation import main
except ImportError:
    sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
    from produce_picker_eval.calibrate_constellation import main

if __name__ == '__main__':
    main()
