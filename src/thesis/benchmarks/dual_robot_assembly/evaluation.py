"""Compatibility module alias; implementation: thesis.benchmarks.case2_evaluator."""
import importlib as _importlib
import sys as _sys

_implementation = _importlib.import_module("thesis.benchmarks.case2_evaluator")
_sys.modules[__name__] = _implementation
