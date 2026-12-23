"""Compatibility module alias; implementation: thesis.benchmarks.dual_robot_assembly.cycle_candidate."""
import importlib as _importlib
import sys as _sys

_implementation = _importlib.import_module("thesis.benchmarks.dual_robot_assembly.cycle_candidate")
_sys.modules[__name__] = _implementation
