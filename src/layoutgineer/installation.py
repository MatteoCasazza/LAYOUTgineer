"""Explicit, hash-verified compatibility runtime in a NEW installed Windows venv.

No import/install side effect. Base/editable environments are refused. Asset
bytes stay local and outside wheels; existing differing files are never replaced.
The legacy source-root layout preserves literals rather than bypassing pins.
"""
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
from . import __version__
from .resources import DEFAULTS,ResourceManager,ResourceError


class InstallationError(ValueError):pass


def _digest(path):return hashlib.sha256(path.read_bytes()).hexdigest()


def _installation_paths():
    if os.name!='nt':raise InstallationError('The compatibility runtime is qualified only on Windows')
    if sys.prefix==sys.base_prefix:raise InstallationError('Use a NEW dedicated venv; base/original environments are never modified')
    import thesis
    package=Path(thesis.__file__).resolve().parent;current=Path(__file__).resolve().parent
    prefix=Path(sys.prefix).resolve();root=package.parents[1]
    if not package.is_relative_to(prefix) or not current.is_relative_to(prefix) or not root.is_relative_to(prefix):
        raise InstallationError('Install the wheel into a dedicated venv; editable/source runtime preparation is refused')
    return root,package,current


def _write_exact(path,data):
    if path.exists():
        if path.read_bytes()!=data:raise InstallationError('Existing runtime file differs and will not be overwritten: '+str(path))
        return
    path.parent.mkdir(parents=True,exist_ok=True)
    with path.open('xb') as stream:stream.write(data)


def _junction(link,target):
    if link.exists():
        if link.resolve()!=target.resolve():raise InstallationError('Existing source link differs: '+str(link))
        return
    if any(c in str(link)+str(target) for c in '*?[]\r\n'):raise InstallationError('Unsupported wildcard/control character in runtime path')
    link.parent.mkdir(parents=True,exist_ok=True)
    quote=lambda value:"'"+str(value).replace("'","''")+"'"
    command='New-Item -ItemType Junction -Path '+quote(link)+' -Target '+quote(target)+' | Out-Null'
    try:
        subprocess.run(['powershell.exe','-NoProfile','-NonInteractive','-WindowStyle','Hidden','-Command',command],
                       check=True,capture_output=True,text=True,creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
    except (OSError,subprocess.CalledProcessError) as exc:
        raise InstallationError('Cannot create source junction inside the new venv; Windows/NTFS support is required') from exc
    if not link.is_dir() or link.resolve()!=target.resolve():raise InstallationError('Runtime source junction was not created correctly')


def prepare_runtime(source_root,*,config=None):
    root,legacy,current=_installation_paths();source_root=Path(source_root).resolve()
    if source_root==root or source_root.is_relative_to(root):
        raise InstallationError('Runtime source and target must be separate; use an explicit qualified asset workspace')
    metadata=current/'_data';resource_manifest=metadata/'resources.manifest.json';support_manifest=metadata/'runtime_support.manifest.json'
    if not resource_manifest.is_file() or not support_manifest.is_file():raise InstallationError('Wheel support metadata is missing')
    manager=ResourceManager(project_root=source_root,config_file=Path(config).resolve() if config else None,manifest=resource_manifest)
    entries=json.loads(resource_manifest.read_text('utf-8'))['resources']
    # Verify the full declared input closure before writing anything.
    receipts={row['id']:manager.resource(row['id']) for row in entries}
    support=json.loads(support_manifest.read_text('utf-8'))['files']
    for row in support:
        relative=Path(row['path'])
        if relative.is_absolute() or '..' in relative.parts:raise InstallationError('Invalid packaged support path')
        source=current/'_runtime'/relative
        if not source.is_file() or _digest(source)!=row['sha256']:raise InstallationError('Packaged runtime support integrity failure: '+row['path'])
    destinations=[]
    prefix=Path(sys.prefix).resolve()
    for row in entries:
        category=row['category'];relative=Path(row['relative_path'])
        if category=='config':target=legacy/'configs'/relative
        elif category in ('robots','meshes'):target=legacy/'models/robots'/relative
        else:target=root/DEFAULTS[category]/relative
        if not target.resolve().is_relative_to(prefix):raise InstallationError('Resource target escapes the NEW environment')
        if target.exists() and _digest(target)!=row['sha256']:raise InstallationError('Existing resource differs: '+row['id'])
        destinations.append((row,target))
    # The links point only to code inside this same new installation, never a repo.
    _junction(root/'src/thesis',legacy);_junction(root/'src/layoutgineer',current)
    for row,target in destinations:
        if target.exists():continue
        target.parent.mkdir(parents=True,exist_ok=True)
        with target.open('xb') as stream:
            with receipts[row['id']].path.open('rb') as source:shutil.copyfileobj(source,stream)
        if _digest(target)!=row['sha256']:raise InstallationError('Copied resource integrity failure: '+row['id'])
    for row in support:_write_exact(root/row['path'],(current/'_runtime'/row['path']).read_bytes())
    _write_exact(root/'config/resources.manifest.json',resource_manifest.read_bytes())
    _write_exact(root/'config/runtime_support.manifest.json',support_manifest.read_bytes())
    cfg={'schema':1}
    try:cfg['cad_python']=str(manager.cad_interpreter())
    except ResourceError:pass  # No guessed named Conda environment; CAD stays unavailable.
    config_path=root/'config/resources.installed.local.json'
    _write_exact(config_path,(json.dumps(cfg,indent=2)+'\n').encode())
    installed=ResourceManager(project_root=root,config_file=config_path)
    validated=installed.validate()
    if any(row['status']!='verified' for row in validated):raise InstallationError('Installed resource closure did not verify')
    receipt=dict(schema='layoutgineer_installed_runtime_v1',package_version=__version__,resource_count=len(entries),
                 resource_manifest_sha256=_digest(resource_manifest),support_manifest_sha256=_digest(support_manifest),
                 support_count=len(support),runtime_root=str(root),resource_config=str(config_path),
                 asset_redistribution=False,scientific_execution_qualified=False)
    _write_exact(root/'config/installed_runtime_receipt.json',(json.dumps(receipt,indent=2)+'\n').encode())
    return receipt
