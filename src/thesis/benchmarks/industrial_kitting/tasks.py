"""Compatibility alias for layoutgineer.benchmarks.industrial_kitting.tasks."""
import importlib as _importlib
import sys as _sys

_implementation = _importlib.import_module("layoutgineer.benchmarks.industrial_kitting.tasks")
_sys.modules[__name__] = _implementation
