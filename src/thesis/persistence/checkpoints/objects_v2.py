"""Compatibility alias for layoutgineer.persistence.checkpoints.objects_v2."""
import importlib as _importlib
import sys as _sys

_implementation = _importlib.import_module("layoutgineer.persistence.checkpoints.objects_v2")
_sys.modules[__name__] = _implementation
