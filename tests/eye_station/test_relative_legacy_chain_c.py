"""Compatibility entry. Old-controller equality was not a physical-axis oracle.
Historical implementation is in backups/relative_v4_rejected_20261212.
"""
from pathlib import Path
import runpy
runpy.run_path(str(Path(__file__).with_name('test_relative_motion_c.py')),run_name='__main__')
