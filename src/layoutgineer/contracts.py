"""Draft current source/input identity, deliberately NOT a campaign authorization."""
import hashlib
import importlib.metadata
import sys
import struct
import json
from pathlib import Path
from . import __version__
from .persistence.serialization import canonical_json_bytes

SCHEMA='layoutgineer_research_contract_v1_draft'


def plan_contract(configuration,manifest):
    import thesis
    values=configuration['values'];entries=json.loads(Path(manifest).read_text('utf-8'))['resources']
    group='case1' if values['benchmark']=='industrial-kitting' else 'case2'
    sources={}
    for namespace,directory in [('layoutgineer',Path(__file__).parent),('thesis',Path(thesis.__file__).parent)]:
        for path in sorted(directory.rglob('*.py')):
            if namespace=='layoutgineer' and path.relative_to(directory).parts[0]=='_runtime':continue
            sources[namespace+'/'+path.relative_to(directory).as_posix()]=hashlib.sha256(path.read_bytes()).hexdigest()
    support=Path(__file__).parent/'_data/runtime_support.manifest.json'
    if not support.is_file():support=Path(__file__).resolve().parents[2]/'config/runtime_support.manifest.json'
    support_rows=json.loads(support.read_text('utf-8'))['files']
    versions={}
    for name in ('numpy','scipy','pydantic','pybullet','google-genai'):
        try:versions[name]=importlib.metadata.version(name)
        except importlib.metadata.PackageNotFoundError:versions[name]=None
    identity=dict(schema=SCHEMA,package_version=__version__,namespace='layoutgineer',
                  **{k:values[k] for k in ('benchmark','method','seed','budget','protocol','provider')},
                  source_sha256=sources,runtime_support_reference_sha256={r['path']:r['sha256'] for r in support_rows},
                  environment=dict(python=list(sys.version_info[:3]),implementation=sys.implementation.name,platform=sys.platform,bits=8*struct.calcsize('P'),distributions=versions),
                  resource_reference_sha256={r['id']:r['sha256'] for r in entries if group in r['groups']})
    return dict(schema=SCHEMA,identity=identity,identity_sha256=hashlib.sha256(canonical_json_bytes(identity)).hexdigest(),
                execution_qualified=False,historical_resume_compatible=False,
                status='draft; separate scientific execution qualification required',
                locators={k:values[k] for k in ('output','resource_root','resource_config')})
