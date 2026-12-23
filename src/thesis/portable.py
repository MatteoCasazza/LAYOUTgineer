"""Compatibility alias for layoutgineer.portable."""
import importlib as _importlib
import sys as _sys

_implementation = _importlib.import_module("layoutgineer.portable")
_sys.modules[__name__] = _implementation
