"""Compatibility alias for layoutgineer.benchmarks.industrial_kitting.waypoints."""
import importlib as _importlib
import sys as _sys

_implementation = _importlib.import_module("layoutgineer.benchmarks.industrial_kitting.waypoints")
_sys.modules[__name__] = _implementation
