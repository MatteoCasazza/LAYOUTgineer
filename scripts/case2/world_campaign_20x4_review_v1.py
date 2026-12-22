"""WN10 normalized v2 campaign: fresh history, technical review in three sections."""
import argparse,copy,json,sys
from pathlib import Path
from contextlib import contextmanager
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[2];sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
import world_campaign_20x4_core_v1 as old
import smoke_world_normalized_v2 as smoke
from thesis.experiments import world_campaign_four_normalized_v1 as model
VERSION='case2_normalized_20x4_review_v1'
DEFAULT=ROOT/'results/case2/wf20';SEED=1707
_BASE_HASHCODE=old.hashcode
_BASE_VERIFY=old.verify
sha,unseal,read,fp=old.sha,old.unseal,old.read,old.fp

def readiness():
 # Historical verifier must run under its original globals, never the new campaign scope.
 smoke.verify(smoke.DEFAULT);s=smoke.status(smoke.DEFAULT)
 if not s['ready_for_new_campaign']:raise ValueError('WN2_smoke_not_ready')
 files={str(p.relative_to(smoke.DEFAULT)):sha(p) for p in smoke.DEFAULT.rglob('*') if p.is_file()}
 return dict(source_root=str(smoke.DEFAULT.resolve()),files_sha256=files,ready=True,strict_selectors=6,decoded=6,gate_admitted=6,imported_proposals=0,meaning='Read-only readiness evidence; no selectors, candidates, incumbents or results enter campaign prompts or population.')

def hashcode():
 h=_BASE_HASHCODE();h[str(Path(__file__).resolve())]=sha(Path(__file__));return h

@contextmanager
def scope():
 with patch.multiple(old,model=model,VERSION=VERSION,SEED=SEED,DEFAULT=DEFAULT,PROTECTED=old.PROTECTED+('wc10','wn2s1'),hashcode=hashcode,review=review_inner):yield

def prepare(root,technical=False):
 root=Path(root).resolve();evidence=readiness();base_put=old.put
 def final_put(path,value):
  if Path(path)==root/'manifest.json':
   base_put(root/'readiness.json',evidence)
   value=copy.deepcopy(value);value['artifact_sha256']['readiness.json']=sha(root/'readiness.json')
   value['first_iteration_review']='Three separate sections: integrity, strict selector validity, physical entries. All16 terminal and integrity PASS required. No minimum selector/physical/completion count or J threshold; invalid proposals remain consumed.'
   value['source_smoke']='WN2 readiness only; no historical proposals/incumbents/results imported'
  return base_put(path,value)
 with scope(),patch.object(old,'put',final_put):return old.prepare(root,technical=technical)

def verify(root):
 if unseal(Path(root)/'readiness.json')!=readiness():raise ValueError('source_readiness_changed')
 with scope():return _BASE_VERIFY(root)

def status(root):
 with scope():return old.status(root)

def review_inner(root):
 root=Path(root);_BASE_VERIFY(root);s=old.status(root);checks={};selectors={};entries={}
 for method in old.METHODS:
  rr=[r for r in old.rows(root,method) if r['generation']==0]
  checks[method+'_terminal']=len(rr)==old.BATCHES[method]
  entries[method]=dict(physical_entries=len(list(old.directory(root,method,0).glob('slot_*/physical_started.json'))),complete=sum(r['complete'] for r in rr),best_J=min((r['J'] for r in rr if r['complete']),default=None))
  if method in ('base','rcp'):
   d=old.directory(root,method,0);f=unseal(d/'feedback.json');checks[method+'_own_empty_initial_history']=f['best_cumulative'] is None and not f['outcomes'] and not f['observed_selectors']
   ledger=unseal(d/'ledger.json') if (d/'ledger.json').exists() else {};ll=ledger.get('slots',[])
   valid=sum(x.get('error') is None and x.get('source_present',True) for x in ll)
   selectors[method]=dict(planned=4,received=ledger.get('received'),JSON_received=bool(ledger.get('JSON_received')),strict_valid=valid,invalid=sum(x.get('error') is not None for x in ll),batch_processable=bool(ledger.get('processable')),decoded=sum(unseal(old.directory(root,method,0,r['index'])/'encoding.json').get('candidate') is not None for r in rr),status='ALL_VALID' if valid==4 else 'PARTIAL' if valid else 'NONE_VALID')
  else:
   selectors[method]=dict(planned=old.BATCHES[method],received=len(rr),strict_valid=sum(r.get('genotype') is not None for r in rr),status='ALGORITHM_PROPOSALS')
 checks['fixed_Base_RCP_difference_only']=model.strict.strip_rcp((old.directory(root,'rcp',0)/'prompt.txt').read_text(encoding='utf-8'))==(old.directory(root,'base',0)/'prompt.txt').read_text(encoding='utf-8')
 checks['no_unknown_operations']=not s['unknown_invocations'] and not s['halt']
 checks['sealed_API_errors_require_explicit_recovery']=not any(r['category']=='infrastructure_error' for method in old.METHODS for r in old.rows(root,method) if r['generation']==0)
 terminal=all(v for k,v in checks.items() if k.endswith('_terminal'))
 value=dict(version=VERSION,review=('PASS' if all(checks.values()) else 'FAIL') if terminal else 'PENDING',integrity=dict(status='PASS' if all(checks.values()) else 'FAIL',checks=checks),selector_validity=selectors,physical_entries=entries,scope='Technical integrity/accounting. Selector validity and physical admission are reported, not feasibility thresholds. PASS does not mean four valid selectors or a feasible cycle.',first_iteration_summary_sha256={r['slot_id']:sha(old.directory(root,method,0,r['index'])/'summary.json') for method in old.METHODS for r in old.rows(root,method) if r['generation']==0})
 if terminal:
  if (root/'review.json').exists():
   if unseal(root/'review.json')!=value:raise ValueError('review_is_immutable')
  else:old.put(root/'review.json',value)
 return value

def review(root):
 verify(root)
 with scope():return review_inner(root)

def resume(root,method,**kw):
 verify(root)
 with scope():return old.resume(root,method,**kw)

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('mode',choices=('prepare','verify','status','review','resume'));p.add_argument('--root',type=Path,default=DEFAULT);p.add_argument('--method',choices=old.METHODS);p.add_argument('--through',type=int,default=19);p.add_argument('--execute',action='store_true');a=p.parse_args()
 with old.physical.source.previous.prior.previous.frozen.integrity_cache():
  if a.mode=='prepare':prepare(a.root);v=status(a.root)
  elif a.mode=='review':v=review(a.root)
  elif a.mode in ('verify','status'):verify(a.root);v=status(a.root)
  else:v=resume(a.root,a.method,through=a.through,execute=a.execute)
 print(json.dumps(v,indent=2))
if __name__=='__main__':main()
