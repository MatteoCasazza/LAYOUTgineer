"""Read-only consolidation and lossless snapshots of the opt-in 20x4 protocol.

No API, evaluator, IK or simulator imports. A snapshot never prunes the source.
"""
import argparse,collections,csv,hashlib,json,math,shutil
from pathlib import Path

VERSION='case2_normalized_20x4_GA_selection_v2'
METHODS=('random','ga','base','rcp')
M0=88.982300522;A0=1.286034758

def fingerprint(v):return hashlib.sha256(json.dumps(v,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def read(p):return json.loads(Path(p).read_bytes())
def sealed(p):
 v=read(p)
 if not {'payload','sha256'}<=set(v) or fingerprint(v['payload'])!=v['sha256']:raise ValueError('invalid_seal:'+str(p))
 return v['payload']
def inside(root,name):
 p=(root/name).resolve()
 if not p.is_relative_to(root.resolve()):raise ValueError('path_outside_root')
 return p

def complete_proof(output,row):
 paths=list((output/'evaluation').glob('0000_*/compact_000.json'))
 if len(paths)!=1:raise ValueError('complete_native_compact_required')
 p=paths[0];meta=sealed(p)['metadata'];replay=meta.get('continuous_replay') or {}
 rp=p.parent/'continuous_replay/compact.json';cp=p.parent/'checkpoint_v2/manifest.json'
 if meta.get('evaluation_status')!='pass' or not meta.get('simulation_complete') or not meta.get('validation_complete'):raise ValueError('native_complete_required')
 if replay.get('status')!='pass' or replay.get('scene_count')!=1 or replay.get('initial_state_calls')!=1 or replay.get('search_calls')!=0 or replay.get('IK_calls')!=0:raise ValueError('continuous_replay_proof')
 if sha(rp)!=replay['compact_sha256'] or meta['input_candidate_sha256']!=row['candidate_sha256']:raise ValueError('replay_candidate_binding')
 if fingerprint(meta['input_candidate'])!=row['candidate_sha256'] or any(meta.get(k)!=row[k] for k in ('M','A','J')):raise ValueError('native_score_binding')
 header=sealed(cp)
 if header['state']!=replay['state']:raise ValueError('replay_final_state')
 if any(t not in header['completed_action_ids'] for t in ('P1','P2','P3','P4','P5','P6','P7')):raise ValueError('incomplete_inventory_history')
 return dict(compact_sha256=sha(p),replay_sha256=sha(rp),checkpoint_sha256=sha(cp))


def collect(root):
 root=Path(root).resolve();m=sealed(root/'manifest.json')
 if m['version']!=VERSION or m['N']!=20 or m['planned']!=320 or m['batches']!=dict.fromkeys(METHODS,4):raise ValueError('wrong_protocol')
 for n,h in m['artifact_sha256'].items():
  if sha(inside(root,n))!=h:raise ValueError('frozen_artifact_changed')
 # Check journal chains/status using the exact common implementation, without recovery.
 import sys
 sys.path.insert(0,str(Path(__file__).resolve().parent))
 from journal_windows_v2 import Journal
 for p in root.rglob('progress.jsonl'):
  if p.with_name('journal_pending.json').exists():raise ValueError('journal_recovery_required')
  _,_,last=Journal._prefix(None,p.read_bytes())
  if last!=read(p.with_name('status.json'))['last_progress']:raise ValueError('journal_changed')
 for p in root.glob('*/generation_*/context.json'):
  c=sealed(p)
  for name,h in c['artifacts'].items():
   if sha(inside(p.parent,name))!=h:raise ValueError('context_changed')
 for p in root.glob('*/generation_*/api_sessions/session_*/attempt_*_receipt.json'):
  for name,h in sealed(p)['artifacts'].items():
   if sha(inside(p.parent,name))!=h:raise ValueError('API_receipt_binding')
 rows=[]
 for method in METHODS:
  for p in sorted((root/method).glob('generation_*/slot_*/summary.json')):
   r=sealed(p);g,i=r['generation'],r['index']
   if not 0<=g<20 or not 0<=i<4 or r['method']!=method or r['slot_id']!=f'{method}/g{g}/s{i}':raise ValueError('slot_identity')
   for name,h in r['artifacts'].items():
    if sha(inside(p.parent,name))!=h:raise ValueError('slot_artifact_changed')
   e=sealed(p.parent/'encoding.json')
   for key in ('candidate','genotype'):
    if e.get(key) is not None and fingerprint(e[key])!=e[key+'_sha256']:raise ValueError('encoding_hash')
   if r['candidate_sha256']!=e.get('candidate_sha256'):raise ValueError('summary_candidate_binding')
   if r['complete']:
    complete_proof(p.parent,r)
    if not r['continuous_replay_PASS'] or not math.isclose(r['J'],.5*r['M']/M0+.5*r['A']/A0,rel_tol=0,abs_tol=1e-12):raise ValueError('complete_score')
   elif any(r.get(k) is not None for k in ('M','A','J')):raise ValueError('incomplete_metrics')
   rows.append(r)
 if len({r['slot_id'] for r in rows})!=len(rows):raise ValueError('duplicate_slot')
 curves=[];summary=[]
 for method in METHODS:
  own=sorted((r for r in rows if r['method']==method),key=lambda r:(r['generation'],r['index']))
  for g in range(20):
   rr=[r for r in own if r['generation']==g];cc=[r for r in rr if r['complete']];prior=[r for r in own if r['generation']<=g and r['complete']]
   a=min(cc,key=lambda r:(r['J'],r['index'])) if cc else None;b=min(prior,key=lambda r:(r['J'],r['generation'],r['index'])) if prior else None
   # No future extrapolation: a later unstarted iteration has no plotted incumbent.
   curves.append(dict(method=method,iteration=g+1,sealed=len(rr),complete=len(cc),best_iteration_J=a['J'] if a else None,best_cumulative_J=b['J'] if b and rr else None,best_cumulative_id=b['slot_id'] if b and rr else None))
  receipts=[sealed(p) for p in (root/method).glob('generation_*/api_sessions/session_*/attempt_*_receipt.json')]
  responses=[read(p) for p in (root/method).glob('generation_*/api_sessions/session_*/attempt_*_response.json')]
  backoff=sum(sealed(p)['elapsed_s'] for p in (root/method).glob('generation_*/api_sessions/session_*/backoff_*_finish.json'))
  logical=len(list((root/method).glob('generation_*/api_reserved.json')))
  consumed=sum(sealed(p)['count'] for p in (root/method).glob('generation_*/reserved.json')) if method in ('base','rcp') else len(list((root/method).glob('generation_*/slot_*/raw.json')))
  pending_api=4 if any(not d.with_name('api.json').exists() for d in (root/method).glob('generation_*/api_sessions')) else 0
  wall=sum(sealed(p)['wall_s'] for p in root.glob('invocations/*/finish.json') if sealed(p.with_name('start.json'))['method']==method)
  cc=[r for r in own if r['complete']];summary.append(dict(method=method,planned=80,consumed=consumed,sealed=len(own),pending_consumed=consumed-len(own),pending_unconsumed_API_slots=pending_api,unconsumed=80-consumed,overflow_proposals_consumed=sum(len(sealed(p).get('extra_entries',[])) for p in (root/method).glob('generation_*/ledger.json')),distinct_candidates=len({r['candidate_sha256'] for r in own if r['candidate_sha256']}),physical_entries=len(list((root/method).glob('generation_*/slot_*/physical_started.json'))),controller_wall_s=wall,API_logical=logical,API_attempts=len(receipts),API_sessions=len(list((root/method).glob('generation_*/api_sessions/session_*'))),API_wall_s=sum(r['wall_s'] for r in receipts),API_backoff_s=backoff,HTTP_statuses=dict(collections.Counter(str(r['status_code']) for r in receipts)),API_tokens=dict(collections.Counter({k:sum((r.get('sdk_response',{}).get('usage_metadata') or {}).get(k,0) or 0 for r in responses) for k in ('prompt_token_count','candidates_token_count','total_token_count')})),complete=len(cc),complete_rate_planned=len(cc)/80,best_J=min((r['J'] for r in cc),default=None),categories=dict(collections.Counter(r['category'] for r in own)),native_wall_s=sum(r.get('native_wall_s') or 0 for r in own),native_wall_unknown=sum(r.get('native_wall_s') is None for r in own)))
 return m,rows,curves,summary

def export(root,out,*,plots=True):
 root=Path(root).resolve();out=Path(out).resolve()
 if out.exists() or out.is_relative_to(root) or root.is_relative_to(out):raise ValueError('fresh_separate_output_required')
 m,rows,curves,summary=collect(root);out.mkdir(parents=True)
 for name,values in [('slots',rows),('iterations',curves),('summary',summary)]:
  (out/(name+'.json')).write_text(json.dumps(values,indent=2)+'\n',encoding='utf-8')
  if values:
   keys=list(dict.fromkeys(k for r in values for k in r))
   with (out/(name+'.csv')).open('w',newline='',encoding='utf-8') as f:
    w=csv.DictWriter(f,fieldnames=keys);w.writeheader();w.writerows({k:json.dumps(v,sort_keys=True) if isinstance(v,(dict,list)) else v for k,v in r.items()} for r in values)
 if plots:
  import os
  os.environ['MPLCONFIGDIR']=str(out/'mplconfig')
  import matplotlib
  matplotlib.use('Agg')
  import matplotlib.pyplot as plt
  labels=['Random',m['GA']['label'],'VLM Base','VLM+RCP'];colors=['#555555','#218c37','#477db0','#cc637a']
  fig,ax=plt.subplots(figsize=(9,5))
  for method,label,color in zip(METHODS,labels,colors):
   cc=[r for r in curves if r['method']==method];ax.step([r['iteration'] for r in cc],[r['best_cumulative_J'] if r['best_cumulative_J'] is not None else float('nan') for r in cc],where='post',label=label,color=color,marker='o',markersize=3)
  ax.set(xlabel='Iteration (four proposals per method)',ylabel='Cumulative best verified J',xticks=range(1,21),xlim=(.5,20.5));ax.legend();ax.grid(alpha=.2);fig.tight_layout();fig.savefig(out/'01_best_J_by_iteration.png',dpi=240);plt.close(fig)
  fig,ax=plt.subplots(figsize=(9,5));bars=ax.bar(labels,[100*r['complete_rate_planned'] for r in summary],color=colors)
  for b,r in zip(bars,summary):ax.text(b.get_x()+b.get_width()/2,b.get_height()+1,f"{r['complete']}/80",ha='center')
  ax.set(ylim=(0,105),ylabel='Verified complete / all 80 planned slots (%)');fig.text(.5,.01,'Partial campaign: pending slots remain visible; not a terminal success-rate estimate.',ha='center',fontsize=9);fig.tight_layout(rect=(0,.05,1,1));fig.savefig(out/'02_complete_rate.png',dpi=240);plt.close(fig)
 record=dict(version='case2_20x4_GA_selection_analysis_v2',source_root=str(root),manifest_sha256=sha(root/'manifest.json'),summary_sha256={r['slot_id']:sha(root/r['method']/f"generation_{r['generation']:03d}"/f"slot_{r['index']:03d}"/'summary.json') for r in rows},tool_sha256=sha(Path(__file__)),new_API_calls=0,new_physical_evaluations=0)
 (out/'provenance.json').write_text(json.dumps(record,indent=2)+'\n')
 return record

def snapshot(root,out):
 root=Path(root).resolve();out=Path(out).resolve();collect(root)
 if out.exists() or out.is_relative_to(root) or root.is_relative_to(out):raise ValueError('fresh_separate_snapshot_required')
 if any(not p.with_name('finish.json').exists() for p in root.glob('invocations/*/start.json')):raise ValueError('uncertain_or_active_invocation')
 before={p.relative_to(root).as_posix():sha(p) for p in root.rglob('*') if p.is_file()}
 shutil.copytree(root,out/'data')
 if before!={p.relative_to(root).as_posix():sha(p) for p in root.rglob('*') if p.is_file()}:raise ValueError('source_changed_during_snapshot')
 receipt=dict(version='case2_20x4_GA_selection_lossless_snapshot_v2',source_root=str(root),files_sha256=before,source_pruned=False,source_modified=False)
 (out/'snapshot.json').write_text(json.dumps(receipt,indent=2)+'\n')
 verify_snapshot(out);return receipt

def verify_snapshot(out):
 out=Path(out);r=read(out/'snapshot.json')
 actual={p.relative_to(out/'data').as_posix():sha(p) for p in (out/'data').rglob('*') if p.is_file()}
 if actual!=r['files_sha256']:raise ValueError('snapshot_integrity')
 collect(out/'data');return dict(status='PASS',files=len(actual),source_pruned=False)

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('mode',choices=['verify','export','snapshot','verify-snapshot']);p.add_argument('--root',required=True,type=Path);p.add_argument('--out',type=Path);p.add_argument('--no-plots',action='store_true');a=p.parse_args()
 if a.mode=='verify':m,rr,_,ss=collect(a.root);v=dict(status='PASS',planned=m['planned'],sealed=len(rr),methods=ss)
 elif a.mode=='verify-snapshot':v=verify_snapshot(a.root)
 else:
  if a.out is None:p.error('--out required')
  v=export(a.root,a.out,plots=not a.no_plots) if a.mode=='export' else snapshot(a.root,a.out)
 print(json.dumps(v,indent=2))
if __name__=='__main__':main()
