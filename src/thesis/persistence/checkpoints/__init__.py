"""Compatibility alias for layoutgineer.persistence.checkpoints."""
import importlib as _importlib
import sys as _sys

_implementation = _importlib.import_module("layoutgineer.persistence.checkpoints")
_sys.modules[__name__] = _implementation
