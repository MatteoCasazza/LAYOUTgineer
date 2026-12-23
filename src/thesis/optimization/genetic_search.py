"""Compatibility module alias; implementation: thesis.optimization.strategies.genetic."""
import importlib as _importlib
import sys as _sys

_implementation = _importlib.import_module("thesis.optimization.strategies.genetic")
_sys.modules[__name__] = _implementation
