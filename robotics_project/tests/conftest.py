"""Pytest configuration: make the project root importable.

Adds ``robotics_project/`` (the parent of this ``tests/`` directory) to ``sys.path``
so that ``import config``, ``import kinematics...`` etc. resolve when pytest is run
from anywhere.
"""

import os
import sys

_PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _PROJECT_ROOT not in sys.path:
    sys.path.insert(0, _PROJECT_ROOT)
