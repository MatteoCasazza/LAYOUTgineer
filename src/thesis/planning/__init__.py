"""Compatibility alias for layoutgineer.planning."""
import importlib as _importlib
import sys as _sys

_implementation = _importlib.import_module("layoutgineer.planning")
_sys.modules[__name__] = _implementation
