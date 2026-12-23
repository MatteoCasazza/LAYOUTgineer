"""Compatibility module alias; implementation: thesis.optimization.strategies.vlm."""
import importlib as _importlib
import sys as _sys

_implementation = _importlib.import_module("thesis.optimization.strategies.vlm")
_sys.modules[__name__] = _implementation
