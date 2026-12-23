"""Offline CLI. No command starts a campaign, physics, recovery or provider request."""
import argparse
import json
import os
from pathlib import Path
import random
from . import __version__

BENCHMARKS = (
    {"id":"industrial-kitting","name":"Industrial Kitting",
     "qualification":"offline domain and one native reference layout"},
    {"id":"dual-robot-assembly","name":"Dual-Robot Assembly",
     "qualification":"offline contracts and native subsystems; complete cycle unqualified"},
)


def resource_manifest():
    packaged=Path(__file__).parent/'_data/resources.manifest.json'
    if packaged.is_file():return packaged
    checkout=Path(__file__).resolve().parents[2]/'config/resources.manifest.json'
    if checkout.is_file():return checkout
    raise FileNotFoundError('Resource manifest is missing from package/checkout')


def _emit(value,path=None):
    text=json.dumps(value,indent=2,allow_nan=False)+'\n'
    if path:
        with Path(path).open('x',encoding='utf-8') as stream:stream.write(text)
    else:print(text,end='')


def _problem():
    from .benchmarks.industrial_kitting.tasks import build_industrial_kitting_benchmark_definition
    return build_industrial_kitting_benchmark_definition()


def _candidate(value):
    return value['candidate'] if isinstance(value,dict) and value.get('fixture_only') is True and 'candidate' in value else value


def main(argv=None):
    parser=argparse.ArgumentParser(prog='layoutgineer',description=__doc__)
    parser.add_argument('--version',action='version',version=__version__)
    commands=parser.add_subparsers(dest='command',required=True)
    commands.add_parser('benchmarks',help='List benchmarks and actual qualification scope')
    resources=commands.add_parser('resources',help='Verify external asset identities without simulation')
    resources.add_argument('action',choices=['check','prepare-runtime'])
    resources.add_argument('--source-root',type=Path)
    resources.add_argument('--config',type=Path);resources.add_argument('--group',choices=['case1','case2'])
    candidate=commands.add_parser('candidate',help='One offline input; no optimizer or feasibility claim')
    candidate.add_argument('action',choices=['sample','reference']);candidate.add_argument('--benchmark',choices=['industrial-kitting','dual-robot-assembly'],required=True)
    candidate.add_argument('--seed',type=int);candidate.add_argument('--output',type=Path)
    layout=commands.add_parser('validate-layout',help='Schema/domain only; no IK, collision or cycle evaluation')
    layout.add_argument('layout',type=Path);layout.add_argument('--benchmark',choices=['industrial-kitting','dual-robot-assembly'],required=True)
    results=commands.add_parser('inspect-result',help='Read selected result fields; no replay or reconstruction')
    results.add_argument('result',type=Path)
    example=commands.add_parser('example',help='Synthetic installed checkpoint example without physics/API')
    example.add_argument('--output',type=Path,required=True)
    plan=commands.add_parser('plan',help='Write an explicitly NON-executable new-contract proposal')
    plan.add_argument('--config',type=Path)
    for key in ('benchmark','method','protocol','output','resource-config','resource-root'):plan.add_argument('--'+key)
    plan.add_argument('--seed',type=int);plan.add_argument('--budget',type=int)
    args=parser.parse_args(argv)
    try:
        if args.command=='benchmarks':_emit({'benchmarks':BENCHMARKS});return 0
        if args.command=='resources':
            if args.action=='prepare-runtime':
                if args.source_root is None:raise ValueError('prepare-runtime requires an explicit --source-root')
                from .installation import prepare_runtime
                _emit(prepare_runtime(args.source_root,config=args.config));return 0
            from .resources import ResourceManager
            manager=ResourceManager(config_file=args.config.resolve() if args.config else None,manifest=resource_manifest().resolve())
            rows=manager.validate(args.group);_emit({'resources':rows})
            return 0 if all(row['status']=='verified' for row in rows) else 1
        if args.command=='candidate':
            if args.benchmark=='industrial-kitting':
                if args.action!='sample' or args.seed is None:raise ValueError('Kitting sample requires explicit --seed')
                from .benchmarks.industrial_kitting.sampling import sample_candidate_in_table_bounds
                value=sample_candidate_in_table_bounds(_problem(),random.Random(args.seed))
            else:
                if args.action!='reference':raise ValueError('Case2 exposes only its existing reference input, not a new sampler')
                from importlib.resources import files
                value=json.loads((files('thesis.configs')/'case2_cycle_nominal_candidate_v2.json').read_text('utf-8'))
            _emit(dict(fixture_only=True,candidate=value,seed=args.seed,scope='offline input, not feasibility or scientific result'),args.output);return 0
        if args.command=='validate-layout':
            if args.benchmark=='dual-robot-assembly' and os.environ.get('LAYOUTGINEER_RCP_CONTRACT')!='fanuc_resources_v1':
                raise ValueError('Case2 CLI requires LAYOUTGINEER_RCP_CONTRACT=fanuc_resources_v1 and explicit resources; no Downloads fallback')
            value=_candidate(json.loads(args.layout.read_text('utf-8-sig')))
            if args.benchmark=='industrial-kitting':
                from .benchmarks.industrial_kitting.domain import validate_layout_domain
                result=validate_layout_domain(_problem(),value);valid=result['in_domain']
            elif value.get('schema')=='case2_cycle_candidate_v2':
                from .benchmarks.dual_robot_assembly.cycle_candidate import validate
                _,_,result=validate(value);valid=result['in_domain']
            else:
                from .benchmarks.dual_robot_assembly.domain import validate_case2_candidate
                result=validate_case2_candidate(value);valid=result['in_domain'] and result['validation_complete']
            _emit(dict(scope='schema/domain only; no IK, collision, motion or cycle evaluation',result=result));return 0 if valid else 1
        if args.command=='inspect-result':
            value=json.loads(args.result.read_text('utf-8-sig'));container=value.get('optimization_result',value)
            fields=('benchmark','method','seed','budget','evaluation_status','complete','M','A','J','objective','best_objective','makespan_s','cycle_time_s','workcell_area_m2','fixture_only')
            _emit(dict(scope='read-only selected fields; no replay or reinterpretation',fields={k:container[k] for k in fields if k in container}));return 0
        if args.command=='example':
            from .examples import offline_checkpoint
            _emit(offline_checkpoint(args.output));return 0
        if args.command=='plan':
            from .configuration import load_configuration
            from .contracts import plan_contract
            overrides={key:getattr(args,key) for key in ('benchmark','method','protocol','output','resource_config','resource_root','seed','budget')}
            config=load_configuration(args.config,overrides=overrides,require_experiment=True)
            proposal=plan_contract(config,resource_manifest());_emit(proposal,config['values']['output']);return 0
    except ModuleNotFoundError as exc:
        parser.exit(2,'Missing optional dependency '+str(exc.name)+'; install the documented core/simulation/vlm extra in your chosen environment; nothing was installed automatically\n')
    except (ValueError,OSError,KeyError,TypeError) as exc:parser.exit(2,str(exc)+'\n')


if __name__=='__main__':raise SystemExit(main())
