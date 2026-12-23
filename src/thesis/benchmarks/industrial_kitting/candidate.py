"""Compatibility alias for layoutgineer.benchmarks.industrial_kitting.candidate."""
import importlib as _importlib
import sys as _sys

_implementation = _importlib.import_module("layoutgineer.benchmarks.industrial_kitting.candidate")
_sys.modules[__name__] = _implementation
