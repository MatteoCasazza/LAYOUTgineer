"""Compatibility alias for layoutgineer.persistence.atomic_io."""
import importlib as _importlib
import sys as _sys

_implementation = _importlib.import_module("layoutgineer.persistence.atomic_io")
_sys.modules[__name__] = _implementation
