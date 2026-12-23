"""Compatibility module alias; implementation: thesis.providers.images."""
import importlib as _importlib
import sys as _sys

_implementation = _importlib.import_module("thesis.providers.images")
_sys.modules[__name__] = _implementation
