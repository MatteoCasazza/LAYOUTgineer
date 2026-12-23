"""Compatibility alias for layoutgineer.geometry.planar."""
import importlib as _importlib
import sys as _sys

_implementation = _importlib.import_module("layoutgineer.geometry.planar")
_sys.modules[__name__] = _implementation
