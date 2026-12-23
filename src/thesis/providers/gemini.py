"""Compatibility alias for layoutgineer.providers.gemini."""
import importlib as _importlib
import sys as _sys

_implementation = _importlib.import_module("layoutgineer.providers.gemini")
_sys.modules[__name__] = _implementation
