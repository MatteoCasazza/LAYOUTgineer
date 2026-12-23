"""Compatibility alias for layoutgineer.benchmarks.dual_robot_assembly.domain."""
import importlib as _importlib
import sys as _sys

_implementation = _importlib.import_module("layoutgineer.benchmarks.dual_robot_assembly.domain")
_sys.modules[__name__] = _implementation
