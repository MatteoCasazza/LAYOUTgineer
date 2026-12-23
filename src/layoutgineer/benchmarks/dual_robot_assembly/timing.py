"""Compatibility module alias; implementation: thesis.benchmarks.case2_timing_profile."""
import importlib as _importlib
import sys as _sys

_implementation = _importlib.import_module("thesis.benchmarks.case2_timing_profile")
_sys.modules[__name__] = _implementation
