"""Compatibility alias for layoutgineer.core.interfaces."""
import importlib as _importlib
import sys as _sys

_implementation = _importlib.import_module("layoutgineer.core.interfaces")
_sys.modules[__name__] = _implementation
