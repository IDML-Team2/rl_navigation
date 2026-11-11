"""Training simulator. Uses core.py from the ROS package imdl_rl_nav, so the
simulator and the robot compute observations and actions with the SAME code."""

import os
import sys

_PKG = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                    '..', '..', 'imdl_nav_ws', 'src', 'imdl_rl_nav')
sys.path.insert(0, os.path.normpath(_PKG))

from imdl_rl_nav import core  # noqa: E402,F401
