"""Compatibility module alias; implementation: thesis.benchmarks.case2_domain."""
import importlib as _importlib
import sys as _sys

_implementation = _importlib.import_module("thesis.benchmarks.case2_domain")
_sys.modules[__name__] = _implementation
