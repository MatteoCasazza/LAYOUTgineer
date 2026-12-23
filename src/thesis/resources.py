"""Compatibility alias for layoutgineer.resources."""
import importlib as _importlib
import sys as _sys

_implementation = _importlib.import_module("layoutgineer.resources")
_sys.modules[__name__] = _implementation
