"""Compatibility alias for layoutgineer.benchmarks.dual_robot_assembly.geometry."""
import importlib as _importlib
import sys as _sys

_implementation = _importlib.import_module("layoutgineer.benchmarks.dual_robot_assembly.geometry")
_sys.modules[__name__] = _implementation
