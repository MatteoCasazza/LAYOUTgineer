"""Compatibility module alias; implementation: thesis.planning.dual_robot_assembly.detour_v1."""
import importlib as _importlib
import sys as _sys

_implementation = _importlib.import_module("thesis.planning.dual_robot_assembly.detour_v1")
_sys.modules[__name__] = _implementation
