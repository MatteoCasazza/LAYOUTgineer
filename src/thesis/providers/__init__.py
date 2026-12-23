"""Compatibility alias for layoutgineer.providers."""
import importlib as _importlib
import sys as _sys

_implementation = _importlib.import_module("layoutgineer.providers")
_sys.modules[__name__] = _implementation
