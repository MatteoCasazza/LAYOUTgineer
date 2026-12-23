"""Compatibility alias for layoutgineer.providers.images."""
import importlib as _importlib
import sys as _sys

_implementation = _importlib.import_module("layoutgineer.providers.images")
_sys.modules[__name__] = _implementation
