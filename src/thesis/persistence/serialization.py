"""Compatibility alias for layoutgineer.persistence.serialization."""
import importlib as _importlib
import sys as _sys

_implementation = _importlib.import_module("layoutgineer.persistence.serialization")
_sys.modules[__name__] = _implementation
