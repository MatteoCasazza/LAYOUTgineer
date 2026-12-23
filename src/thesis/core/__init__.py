"""Compatibility alias for layoutgineer.core."""
import importlib as _importlib
import sys as _sys

_implementation = _importlib.import_module("layoutgineer.core")
_sys.modules[__name__] = _implementation
