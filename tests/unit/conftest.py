"""Portable source paths for the full test suite inside the ROS image.

Several legacy tests prepend scripts/run. Load the source package first so
the executable scripts/run/odd_monitor.py cannot shadow odd_monitor.policy.
This does not change any production import or vehicle behavior.
"""
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT/'src'), str(ROOT/'scripts/run')]
import odd_monitor  # noqa: E402,F401
