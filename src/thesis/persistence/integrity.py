"""Compatibility alias for layoutgineer.persistence.integrity."""
import importlib as _importlib
import sys as _sys

_implementation = _importlib.import_module("layoutgineer.persistence.integrity")
_sys.modules[__name__] = _implementation
