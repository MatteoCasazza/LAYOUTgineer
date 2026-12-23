"""Read-only Phase4E preservation and namespace audit; writes one new report."""
import argparse,ast,hashlib,json,subprocess
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def gitbytes(ref,path):return subprocess.check_output(['git','show',ref+':'+path],cwd=ROOT)
def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);p.add_argument('--native-receipt',type=Path,required=True);a=p.parse_args();out=a.output.resolve()
    if not out.is_relative_to(ROOT/'outputs/phase4e'):p.error('Use a new dedicated Phase4E output')
    out.mkdir(parents=True,exist_ok=False)
    imported=json.loads((ROOT/'docs/migration/import_provenance.json').read_text('utf-8'))['imported']
    added=json.loads((ROOT/'docs/migration/dependency_additions.json').read_text('utf-8'))['added']
    original=[]
    for r in imported+added:
        f=ROOT.parent/'thesis'/r['path'];expected=r.get('source_sha256',r.get('sha256'))
        original.append(dict(path=r['path'],matched=f.is_file() and sha(f)==expected))
    mapping=json.loads((ROOT/'config/namespace_migration.manifest.json').read_text('utf-8'))['modules'];moves=[]
    for r in mapping:
        old=gitbytes('d70e097',r['old']);new=(ROOT/r['new']).read_bytes()
        def bodies(data):
            tree=ast.parse(data.decode('utf-8-sig'))
            return {n.name:ast.dump(n,include_attributes=False) for n in tree.body if isinstance(n,(ast.FunctionDef,ast.AsyncFunctionDef,ast.ClassDef))}
        moves.append(dict(old=r['old'],new=r['new'],before_hash_matches=hashlib.sha256(old).hexdigest()==r['before_sha256'],current_hash_matches=sha(ROOT/r['new'])==r['current_sha256'],named_bodies_equal=bodies(old)==bodies(new)))
    node=next(n for n in ast.parse((ROOT/'src/thesis/benchmarks/case2_reachability_preflight_v1.py').read_text('utf-8-sig')).body if isinstance(n,ast.Assign) and any(isinstance(t,ast.Name) and t.id=='MODEL_PINS' for t in n.targets))
    pins=[dict(path=f,matched=sha(ROOT/f)==h,sha256=sha(ROOT/f)) for f,h in ast.literal_eval(node.value).items()]
    freeze={}
    for line in (ROOT/'docs/industrial_kitting/freeze.md').read_text('utf-8').splitlines():
        fields=line.split(chr(96))
        if line.startswith('| ') and len(fields)==5 and len(fields[3])==64:freeze[fields[1]]=fields[3]
    mismatches=[f for f,h in freeze.items() if not (ROOT/f).is_file() or sha(ROOT/f)!=h]
    inherited=[]
    for f in mismatches:
        inherited.append(dict(path=f,unchanged_since_phase4d=(ROOT/f).read_bytes()==gitbytes('0d27fc3',f)))
    changed=subprocess.check_output(['git','diff','--name-only','0d27fc3','--','src/thesis/evaluator','src/thesis/simulation','src/thesis/proposers','src/thesis/configs','assets','results','docs/industrial_kitting/freeze.md','config/resources.manifest.json'],cwd=ROOT,text=True).splitlines()
    from_source=a.native_receipt.resolve()
    source=json.loads(from_source.read_text('utf-8'));clone=Path(source['clone'])
    actual=json.loads((clone/'outputs/native/N06/case1_evaluation.json').read_text('utf-8'))['actual']
    reference=json.loads((clone/'results/industrial_kitting/final_v1_ga_seed7_budget100.json').read_text('utf-8'))['optimization_result']['best_evaluation']
    report=dict(baseline='0d27fc3',current_commit=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),original_count=len(original),original_checks=original,moves=moves,pinned_owners=pins,protected_scientific_path_changes=changed,historical_freeze=dict(total=len(freeze),matched=len(freeze)-len(mismatches),mismatches=inherited),source_case1_full_reference_equal=actual==reference)
    (out/'audit.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    passed=all(r['matched'] for r in original+pins) and all(all(r[k] for k in ('before_hash_matches','current_hash_matches','named_bodies_equal')) for r in moves) and not changed and len(freeze)==48 and len(mismatches)==13 and all(r['unchanged_since_phase4d'] for r in inherited) and actual==reference
    print(json.dumps(dict(passed=passed,original_count=len(original),moves=len(moves),pinned=len(pins),historical_mismatches=len(mismatches),protected_changes=changed,source_case1_full_equal=actual==reference)));return 0 if passed else 1
if __name__=='__main__':raise SystemExit(main())
