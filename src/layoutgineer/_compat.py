"""One module object per implementation across current/historical namespaces.

Physical layoutgineer modules take priority. Remaining versioned owners keep
literal source bytes and paths under thesis; the bridge never copies code.
"""
import importlib
from importlib.abc import Loader, MetaPathFinder
from importlib.machinery import ModuleSpec
from importlib.util import find_spec
from pathlib import Path
import sys

ROOT = Path(__file__).parent


class _AliasLoader(Loader):
    def __init__(self, target):self.target=target
    def create_module(self, spec):return importlib.import_module(self.target)
    def exec_module(self, module):pass


class _AliasFinder(MetaPathFinder):
    def find_spec(self, fullname, path=None, target=None):
        if fullname.startswith('layoutgineer.'):
            relative=fullname.split('.')[1:]
            physical=ROOT.joinpath(*relative)
            if physical.with_suffix('.py').is_file() or physical.is_dir():return None
            implementation='thesis.'+'.'.join(relative)
        elif fullname.startswith('thesis.'):
            relative=fullname.split('.')[1:]
            physical=ROOT.joinpath(*relative)
            if not (physical.with_suffix('.py').is_file() or physical.is_dir()):return None
            implementation='layoutgineer.'+'.'.join(relative)
        else:return None
        try:spec=find_spec(implementation)
        except (ModuleNotFoundError,AttributeError,ValueError):return None
        if spec is None:return None
        return ModuleSpec(fullname,_AliasLoader(implementation),
                          is_package=spec.submodule_search_locations is not None)


def extend_legacy_path(paths, name):
    """Keep unmigrated children reachable without loading duplicate modules."""
    relative=name.removeprefix('layoutgineer.').split('.')
    historical=ROOT.parent/'thesis'
    for component in relative:historical=historical/component
    if historical.is_dir() and str(historical) not in paths:paths.append(str(historical))


def install_aliases():
    if not any(isinstance(finder,_AliasFinder) for finder in sys.meta_path):
        sys.meta_path.insert(0,_AliasFinder())
