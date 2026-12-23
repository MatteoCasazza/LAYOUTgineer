"""Compatibility module alias; implementation: thesis.benchmarks.case2_static_scene."""
import importlib as _importlib
import sys as _sys

_implementation = _importlib.import_module("thesis.benchmarks.case2_static_scene")
_sys.modules[__name__] = _implementation
