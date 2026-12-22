"""Simulation input boundary; legacy defaults are retained unless opted in."""
import os
from pathlib import Path
from thesis.resources import ResourceManager
from thesis.proposers.rcp_resources import selected_contract, PORTABLE


def fanuc_sources(urdf=None, archive=None):
    if selected_contract() != PORTABLE:
        return (Path(urdf or Path.home()/'Downloads/fanuc_crx_10ia_l.urdf'),
                Path(archive or Path.home()/'Downloads/visual.zip'))
    env = dict(os.environ)
    if urdf is not None:env['LAYOUTGINEER_FANUC_URDF'] = str(Path(urdf).resolve())
    if archive is not None:env['LAYOUTGINEER_FANUC_VISUAL_ZIP'] = str(Path(archive).resolve())
    manager = ResourceManager(environ=env)
    return tuple(manager.resource('fanuc/'+name).path for name in ('fanuc_crx_10ia_l.urdf','visual.zip'))


def cad_python(explicit=None):
    if explicit:return Path(explicit)
    if selected_contract() == PORTABLE:return ResourceManager().cad_interpreter()
    return Path.home()/'miniconda3/envs/thesis-cad/python.exe'
