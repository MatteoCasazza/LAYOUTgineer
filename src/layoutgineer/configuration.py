"""Current configuration v1; never edits versioned historical protocols."""
import json
from pathlib import Path
import os

SCHEMA='layoutgineer_run_config_v1'
DEFAULTS=dict(benchmark='industrial-kitting',method='random',seed=None,budget=None,
              protocol=None,output=None,resource_config=None,resource_root=None,provider={})
ENVIRONMENT=dict(benchmark='LAYOUTGINEER_BENCHMARK',method='LAYOUTGINEER_METHOD',
                 seed='LAYOUTGINEER_SEED',budget='LAYOUTGINEER_BUDGET',
                 protocol='LAYOUTGINEER_PROTOCOL',output='LAYOUTGINEER_OUTPUT',
                 resource_config='LAYOUTGINEER_RESOURCE_CONFIG',resource_root='LAYOUTGINEER_ROOT')


def _constant(value):raise ValueError('Non-finite configuration value')


def _unique(pairs):
    value={}
    for key,item in pairs:
        if key in value:raise ValueError('Duplicate configuration key: '+key)
        value[key]=item
    return value


def load_configuration(path=None,*,environ=None,overrides=None,require_experiment=False):
    env=dict(os.environ if environ is None else environ);values=dict(DEFAULTS);values['provider']={}
    origins={k:'default' for k in values};anchor=Path.cwd()
    if path:
        path=Path(path).resolve();anchor=path.parent
        data=json.loads(path.read_text('utf-8-sig'),parse_constant=_constant,object_pairs_hook=_unique)
        if not isinstance(data,dict) or data.get('schema')!=SCHEMA or set(data)-set(DEFAULTS)-{'schema'}:
            raise ValueError('Unsupported current configuration schema/keys')
        for key,value in data.items():
            if key=='schema':continue
            values[key]=value;origins[key]='file'
    for key,variable in ENVIRONMENT.items():
        if variable in env:
            value=env[variable]
            if key in ('seed','budget'):
                try:value=int(value)
                except ValueError:raise ValueError(variable+' must be an integer') from None
            values[key]=value;origins[key]='environment'
    for key,value in dict(overrides or {}).items():
        if key not in values:raise ValueError('Unknown configuration override: '+key)
        if value is not None:values[key]=value;origins[key]='cli'
    if values['benchmark'] not in ('industrial-kitting','dual-robot-assembly'):raise ValueError('Unsupported benchmark')
    if values['method'] not in ('random','ga','vlm','gaindustrial'):raise ValueError('Unsupported method')
    if values['method']=='gaindustrial' and values['benchmark']!='dual-robot-assembly':raise ValueError('GAIndustrial is Case2-specific')
    if values['seed'] is not None and type(values['seed']) is not int:raise ValueError('seed must be an integer')
    if values['budget'] is not None and (type(values['budget']) is not int or values['budget']<1):raise ValueError('budget must be a positive integer')
    if values['protocol'] is not None and (not isinstance(values['protocol'],str) or not values['protocol']):raise ValueError('protocol must be explicit text')
    if require_experiment and any(values[k] is None for k in ('seed','budget','protocol','output')):
        raise ValueError('Experiment planning requires explicit seed, budget, protocol and output')
    provider=values['provider']
    if not isinstance(provider,dict) or set(provider)-{'name','model','temperature','api_max_attempts','api_retry_seconds','key_environment'}:
        raise ValueError('Unsupported provider keys; credentials must never be in configuration')
    json.dumps(provider,allow_nan=False)
    for key in ('output','resource_config','resource_root'):
        value=values[key]
        if value is None:continue
        if not isinstance(value,str) or not value:raise ValueError(key+' must be a path string')
        resolved=Path(value).expanduser()
        if not resolved.is_absolute():
            if origins[key]=='environment':raise ValueError(ENVIRONMENT[key]+' must be absolute')
            resolved=(anchor if origins[key]=='file' else Path.cwd())/resolved
        values[key]=str(resolved.resolve())
    return dict(schema=SCHEMA,values=values,origins=origins)
