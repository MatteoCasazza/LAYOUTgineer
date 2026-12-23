"""Compatibility alias for layoutgineer.kinematics.dual_robot_assembly."""
import importlib as _importlib
import sys as _sys

_implementation = _importlib.import_module("layoutgineer.kinematics.dual_robot_assembly")
_sys.modules[__name__] = _implementation
