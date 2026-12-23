"""Compatibility alias for layoutgineer.core.results."""
import importlib as _importlib
import sys as _sys

_implementation = _importlib.import_module("layoutgineer.core.results")
_sys.modules[__name__] = _implementation
