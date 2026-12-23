"""Compatibility module alias; implementation: thesis.benchmarks.industrial_kitting.search_space."""
import importlib as _importlib
import sys as _sys

_implementation = _importlib.import_module("thesis.benchmarks.industrial_kitting.search_space")
_sys.modules[__name__] = _implementation
