"""Read-only scientific-owner/preservation audit; only NEW report output is written."""
import argparse
import ast
import hashlib
import json
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[2]


def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--output',type=Path,required=True);parser.add_argument('--resource-config',type=Path,default=ROOT/'config/resources.phase4b.local.json');args=parser.parse_args()
    output=args.output.resolve()
    if not output.is_relative_to(ROOT/'outputs/phase4d'):parser.error('Use a NEW dedicated Phase4D output')
    output.mkdir(parents=True,exist_ok=False)
    before_path=ROOT/'docs/architecture/phase4d/dependencies_before.json'
    if not before_path.is_file():before_path=ROOT/'outputs/phase4d/before_dependency_map/dependencies.json'
    before=json.loads(before_path.read_text('utf-8'))
    unchanged=[];unexpected=[]
    for row in before['files']:
        name=row['path']
        keep=name.startswith(('src/thesis/proposers/','src/thesis/evaluator/','src/thesis/simulation/','src/thesis/persistence/','src/thesis/configs/'))
        keep=keep or name.startswith('src/thesis/experiments/') and name not in (
            'src/thesis/experiments/industrial_kitting_experiment.py','src/thesis/experiments/ga_industrial_case2_v1.py')
        if keep:
            ok=sha(ROOT/name)==row['sha256'];unchanged.append(dict(path=name,matched=ok,sha256=sha(ROOT/name)))
            if not ok:unexpected.append(name)
    original=ROOT.parent/'thesis'
    imported=json.loads((ROOT/'docs/migration/import_provenance.json').read_text('utf-8'))['imported']
    added=json.loads((ROOT/'docs/migration/dependency_additions.json').read_text('utf-8'))['added']
    actual=[];expected=[];mismatches=[]
    for row in imported+added:
        path=original/row['path'];wanted=row.get('source_sha256',row.get('sha256'));observed=sha(path) if path.is_file() else None
        actual.append([row['path'],observed]);expected.append([row['path'],wanted])
        if wanted!=observed:mismatches.append(row['path'])
    aggregate=lambda rows:hashlib.sha256(json.dumps(sorted(rows),separators=(',',':')).encode()).hexdigest()
    sys.path.insert(0,str(ROOT/'src'))
    from thesis.resources import ResourceManager
    manager=ResourceManager(config_file=args.resource_config.resolve(),environ={})
    resources=json.loads((ROOT/'config/resources.manifest.json').read_text('utf-8'))['resources']
    failed=[]
    for row in resources:
        try:resource=manager.resource(row['id'])
        except Exception as exc:failed.append(dict(id=row['id'],error=type(exc).__name__));continue
        if sha(resource.path)!=row['sha256']:failed.append(dict(id=row['id'],error='hash_mismatch'))
    changed=subprocess.check_output(['git','-C',str(ROOT),'diff','--name-only','54c23e8','--','config','assets','results','src/thesis/configs'],text=True).splitlines()
    constants=[]
    for row in json.loads((ROOT/'docs/architecture/phase4d/module_map.json').read_text('utf-8')):
        if row['kind']!='relocated':continue
        old=subprocess.check_output(['git','-C',str(ROOT),'show','54c23e8:'+row['old']]).decode('utf-8-sig')
        def assignments(source):
            values={}
            for node in ast.parse(source).body:
                if isinstance(node,ast.Assign):
                    for target in node.targets:
                        if isinstance(target,ast.Name):values[target.id]=ast.dump(node.value,include_attributes=False)
            return values
        before_values=assignments(old);after_values=assignments((ROOT/row['new']).read_text('utf-8-sig'))
        if row['new']=='src/thesis/benchmarks/industrial_kitting/domain.py':
            helper=assignments((ROOT/'src/thesis/geometry/planar.py').read_text('utf-8'))
            after_values.update({k:helper[k] for k in ('YAW_MIN_RAD','YAW_MAX_RAD')})
        deltas=sorted(k for k in set(before_values)|set(after_values) if before_values.get(k)!=after_values.get(k))
        constants.append(dict(old=row['old'],new=row['new'],changed_assignments=deltas))
    pin_source=ROOT/'src/thesis/benchmarks/case2_reachability_preflight_v1.py'
    pin_node=next(n for n in ast.parse(pin_source.read_text('utf-8-sig')).body if isinstance(n,ast.Assign) and any(isinstance(t,ast.Name) and t.id=='MODEL_PINS' for t in n.targets))
    pins=ast.literal_eval(pin_node.value)
    pinned_owners=[dict(path=name,expected_sha256=digest,actual_sha256=sha(ROOT/name),matched=sha(ROOT/name)==digest) for name,digest in pins.items()]
    report=dict(baseline='54c23e8',implementation_commit=subprocess.check_output(['git','-C',str(ROOT),'rev-parse','HEAD'],text=True).strip(),
        pinned_owners=pinned_owners,unchanged_scientific_owners=unchanged,unexpected_scientific_source_changes=unexpected,relocated_module_constant_checks=constants,
        original_preservation=dict(count=len(actual),matched=len(actual)-len(mismatches),mismatches=mismatches,
            expected_aggregate_sha256=aggregate(expected),actual_aggregate_sha256=aggregate(actual)),
        resources=dict(count=len(resources),failed=failed),changed_tracked_configuration_assets_results=changed)
    (output/'audit.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    print(json.dumps(dict(unchanged_owners=len(unchanged),unexpected=unexpected,original_count=len(actual),original_mismatches=mismatches,resource_failures=failed,changed_config_assets_results=changed)))
    return 0 if not unexpected and not mismatches and not failed and not changed and all(not row['changed_assignments'] for row in constants) and all(row['matched'] for row in pinned_owners) else 1


if __name__=='__main__':raise SystemExit(main())
