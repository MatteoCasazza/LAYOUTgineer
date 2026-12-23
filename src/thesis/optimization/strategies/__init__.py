"""Compatibility alias for layoutgineer.optimization.strategies."""
import importlib as _importlib
import sys as _sys

_implementation = _importlib.import_module("layoutgineer.optimization.strategies")
_sys.modules[__name__] = _implementation
