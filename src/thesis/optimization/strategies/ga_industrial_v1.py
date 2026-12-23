"""Compatibility alias for layoutgineer.optimization.strategies.ga_industrial_v1."""
import importlib as _importlib
import sys as _sys

_implementation = _importlib.import_module("layoutgineer.optimization.strategies.ga_industrial_v1")
_sys.modules[__name__] = _implementation
