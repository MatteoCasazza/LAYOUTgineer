"""Read source contracts and preservation hashes; write only NEW audit output."""
import argparse
import ast
import hashlib
import json
from pathlib import Path
import subprocess

ROOT=Path(__file__).resolve().parents[2]
BASELINE='77829ee'
ALLOWED={
    'src/thesis/optimization/random_checkpoint.py':{'encode_rng','restore_rng'},
    'src/thesis/benchmarks/case2_cycle_checkpoint.py':{'identity','write'},
    'src/thesis/benchmarks/case2_cycle_checkpoint_v2.py':{'_encode','file_sha','_atomic','_object_path','_verify','_put'},
    'scripts/case2/journal_windows_v2.py':{'encode','atomic_json','read_status'},
    'scripts/case2/pilot_v1.py':{'code_hashes'},
    'scripts/industrial_kitting/run_industrial_kitting_experiment.py':{'atomic_write_json'},
}


def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()


def definitions(source):
    return {node.name:ast.dump(node,include_attributes=False)
            for node in ast.parse(source).body if isinstance(node,(ast.FunctionDef,ast.ClassDef))}


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args(argv);output=args.output.resolve()
    if not output.is_relative_to(ROOT/'outputs/phase4c2'):parser.error('Use a NEW dedicated Phase4C2 output')
    output.mkdir(parents=True,exist_ok=False)
    inventory=[];ast_checks=[]
    for relative,allowed in ALLOWED.items():
        path=ROOT/relative;old=subprocess.check_output(['git','-C',str(ROOT),'show',BASELINE+':'+relative])
        before=definitions(old.decode('utf-8-sig'));after=definitions(path.read_text('utf-8-sig'))
        changed=sorted(name for name in set(before)|set(after) if before.get(name)!=after.get(name))
        ast_checks.append(dict(path=relative,changed_definitions=changed,allowed=sorted(allowed),
            unexpected=sorted(set(changed)-allowed),baseline_sha256=hashlib.sha256(old).hexdigest(),current_sha256=sha(path)))
    io_names={'dump','dumps','loads','fsync','replace','link','write_bytes','write_text','getstate','setstate'}
    for directory in ('src','scripts'):
        for path in sorted((ROOT/directory).rglob('*.py')):
            source=path.read_text('utf-8-sig');tree=ast.parse(source)
            for node in ast.walk(tree):
                if not isinstance(node,(ast.FunctionDef,ast.AsyncFunctionDef)):continue
                calls=[]
                for call in ast.walk(node):
                    if not isinstance(call,ast.Call):continue
                    name=call.func.id if isinstance(call.func,ast.Name) else call.func.attr if isinstance(call.func,ast.Attribute) else ''
                    if name in io_names:calls.append(dict(name=name,line=call.lineno))
                if calls:inventory.append(dict(path=path.relative_to(ROOT).as_posix(),function=node.name,
                    line=node.lineno,end_line=node.end_lineno,source_sha256=sha(path),calls=calls))
    preservation=[];original=ROOT.parent/'thesis'
    imported=json.loads((ROOT/'docs/migration/import_provenance.json').read_text('utf-8'))['imported']
    added=json.loads((ROOT/'docs/migration/dependency_additions.json').read_text('utf-8'))['added']
    for row in imported+added:
        path=original/row['path'];expected=row.get('source_sha256',row.get('sha256'))
        actual=sha(path) if path.is_file() else None
        preservation.append(dict(path=row['path'],expected_sha256=expected,observed_sha256=actual,matched=actual==expected))
    report=dict(baseline=BASELINE,implementation_commit=subprocess.check_output(['git','-C',str(ROOT),'rev-parse','HEAD'],text=True).strip(),
        ast_checks=ast_checks,unexpected_definition_changes=any(row['unexpected'] for row in ast_checks),
        original_preservation=dict(checked=len(preservation),matched=sum(row['matched'] for row in preservation),files=preservation),
        inventory=inventory,inventory_scope='AST IO-call index; classification requires function-body review, not a proof of dynamic closure')
    (output/'audit.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    print(json.dumps(dict(output=str(output),ast_ok=not report['unexpected_definition_changes'],
        original_checked=len(preservation),original_matched=sum(row['matched'] for row in preservation),indexed_functions=len(inventory))))
    return 0 if not report['unexpected_definition_changes'] and all(row['matched'] for row in preservation) else 1


if __name__=='__main__':raise SystemExit(main())
