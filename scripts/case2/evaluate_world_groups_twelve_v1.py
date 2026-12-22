"""WT3/WT3R: twelve fixed cold starts, no Gemini or imported motion evidence."""
import argparse,copy,csv,difflib,hashlib,json,subprocess,sys,time,traceback
from pathlib import Path
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
import world_target_groups_RCP_smoke_v3 as source
import evaluate_rcp_card_v4_slot4_v1 as engine
import seven_pregrasp_protocol_v3 as common
from journal_windows_v2 import Journal,atomic_json
api,pilot=engine.api,engine.pilot
sha,read,unseal=source.sha,source.read,source.unseal
fingerprint=engine.fingerprint
VERSION='case2_WT3_WT3R_twelve_cold_v1'
DEFAULT=ROOT/'results/case2/wte1'
SOURCES={'base':ROOT/'results/case2/wt3','rcp':ROOT/'results/case2/wt3r'}
ORDER=[dict(index=i,method=m,source_slot=s) for i,(m,s) in enumerate((m,s) for m in ('base','rcp') for s in range(6))]
MAX_WALL_S=28800.

def snapshot():return {m:source.previous.prior.previous.frozen.inventory(p) for m,p in SOURCES.items()}

def hashes():
 pins={**engine.hashes(),**pilot.code_hashes(),**source.hashes()}
 for p in (Path(__file__),Path(common.__file__),ROOT/'src/thesis/benchmarks/seven_pregrasp_preflight_v3.py'):
  pins[str(p.resolve())]=sha(p)
 return pins

def physical_inputs():
 definition=pilot.model.load_case2_domain_definition()
 pins=dict(definition.input_sha256)
 for folder in (ROOT/'assets/case2',ROOT/'src/thesis/models/robots/ur5e_hande'):
  for p in folder.rglob('*'):
   if p.is_file() and p.suffix.lower() not in ('.pyc',):pins[str(p.resolve())]=sha(p)
 return pins

def historical_integrity(method):
 module=source.base_runner if method=='base' else source
 root=SOURCES[method];frozen=unseal(root/'manifest.json')['code_sha256'];current=module.hashes()
 drift={p:dict(historical=frozen.get(p),current=current.get(p)) for p in set(frozen)|set(current) if frozen.get(p)!=current.get(p)}
 if set(drift)-source.HISTORICAL_CASE1_DRIFT:raise ValueError('unexpected_historical_code_drift')
 # Only read-only artifact/receipt/journal verification in this context. Never resume a source.
 with patch.object(module,'hashes',lambda:copy.deepcopy(frozen)):module.verify(root)
 return dict(artifacts_and_journals='PASS',code_identity='CHANGED_CASE1_DEPENDENCIES' if drift else 'PASS',code_drift=drift)

def historical_matches():
 inv=unseal(ROOT/'results/case2/wt1/source_inventory.json');out={}
 for name in ('s5','s5c1','sv2','wg1','wg1b1'):
  for relative,h in inv[name].items():
   if not relative.endswith('summary.json'):continue
   p=ROOT/'results/case2'/name/relative
   if sha(p)!=h:raise ValueError('historical_summary_changed:'+str(p))
   raw=read(p);row=raw.get('payload',raw);key=row.get('candidate_sha256')
   if key:out.setdefault(key,[]).append(dict(root=name,path=relative,slot_id=row.get('slot_id'),summary_sha256=h))
 return out

def source_audit():
 histories=historical_matches();rows=[];integrity={m:historical_integrity(m) for m in SOURCES};seen={};seen_genes={};http={}
 for method,root in SOURCES.items():
  d=root/method/'generation_000';apirow=read(d/'api.json');raw=read(d/apirow['response']);ledger=unseal(d/'batch_ledger.json')['ledger'];own=unseal(root/'origin.json')['VLM'][method];reference=own['incumbent']['decoded_world_selector']['layout']
  if raw['text'] is None or json.loads(raw['text'])!=ledger['raw_envelope']:raise ValueError('raw_JSON_binding')
  if source.grouped.ledger(raw['text'],own['incumbent'],finish_reasons=apirow['finish_reason'])!=ledger:raise ValueError('strict_parser_ledger_binding')
  receipts=[unseal(p) for p in sorted(d.glob('http_*.json'))]
  if [x['status_code'] for x in receipts]!=[200] or apirow['finish_reason']!=['STOP'] or not ledger['processable']:raise ValueError('successful_complete_batch_required')
  http[method]=dict(statuses=[x['status_code'] for x in receipts],finish_reason=apirow['finish_reason'],raw_response_sha256=sha(d/apirow['response']),SDK_payload_sha256=sha(root/'SDK_request.json'),HTTP_payload_sha256=sha(root/'offline_HTTP_body.json'),receipt_sha256=sha(d/'api.json'))
  for i in range(6):
   folder=root/method/'slots'/f's{i:02d}';s=unseal(folder/'summary.json');e=unseal(folder/'encoding.json');request=ledger['adapter_output'][i];candidate=e['candidate'];key=fingerprint(candidate)
   if s['raw_request']!=request or e['raw_request']!=request or e['candidate_sha256']!=key or s['candidate_sha256']!=key:raise ValueError('raw_candidate_binding')
   if e['genotype_sha256']!=fingerprint(e['genotype']) or e['decoded']['candidate']!=candidate:raise ValueError('genotype_decoded_binding')
   if not s['admitted'] or not e['decoded']['admitted'] or s['category']!='preflight_admitted_not_evaluated' or not e['decoded']['domain']['in_domain'] or e['decoded']['preflight']['decision']!='not_excluded':raise ValueError('all_twelve_admitted_required')
   own_duplicate=next((x['slot_id'] for x in own['history'] if x.get('candidate_sha256')==key),None)
   internal=next((x['source_slot_id'] for x in rows if x['method']==method and x['candidate_sha256']==key),None)
   if internal!=s['duplicate_of'] or own_duplicate!=s['source_context_duplicate_of']:raise ValueError('duplicate_binding')
   detail=dict(index=len(rows),method=method,source_slot=i,source_slot_id=s['slot_id'],candidate=candidate,candidate_sha256=key,genotype=e['genotype'],genotype_sha256=e['genotype_sha256'],raw_request=request,admitted=True,domain=e['decoded']['domain'],preflight=e['decoded']['preflight'],order_id=e['genotype']['order_id'],order=[a['id'] for a in candidate['schedule']['actions']],duplicate_within_batch=internal,duplicate_across_twelve=seen.get(key),duplicate_genotype_across_twelve=seen_genes.get(e['genotype_sha256']),duplicate_own_history=own_duplicate,historical_matches=histories.get(key,[]),summary_sha256=sha(folder/'summary.json'),encoding_sha256=sha(folder/'encoding.json'),source_manifest_sha256=sha(root/'manifest.json'))
   if i<3:
    desired=copy.deepcopy(reference);n=request['source'];desired[n]['x']+=request['dx_m'];desired[n]['y']+=request['dy_m'];desired[n]['yaw']=(desired[n]['yaw']+request['dyaw_rad']+3.141592653589793)%(2*3.141592653589793)-3.141592653589793
    errors=source.grouped.strict.errors(candidate['layout'],desired)
    if desired!=e['desired_layout'] or errors!=e['target_errors'] or errors!=s['target_errors']:raise ValueError('world_target_binding')
    others=[x for x in errors['sources'] if x['resource']!=n]
    detail.update(desired_pose=desired[n],actual_pose=candidate['layout'][n],world_errors=errors,target_match=e['target_match'],other_source_max_XY_m=max(x['XY_m'] for x in others),other_source_max_yaw_rad=max(abs(x['dyaw_rad']) for x in others))
   rows.append(detail);seen.setdefault(key,s['slot_id']);seen_genes.setdefault(e['genotype_sha256'],s['slot_id'])
 return dict(version=VERSION,read_only=True,integrity=integrity,HTTP=http,records=rows,distinct_candidates=len(seen),historical_match_scope='Sealed summaries in s5/s5c1/sv2/wg1/wg1b1 pinned by wt1 inventory, own method history, and both new batches. Not an assertion about all other project roots.',no_API_IK_or_physics=True)

def case1_audit():
 details=[]
 for name in sorted(source.HISTORICAL_CASE1_DRIFT):
  p=ROOT/name;delta=subprocess.check_output(['git','diff','--',name],stderr=subprocess.DEVNULL).decode('utf-8');head=subprocess.check_output(['git','show','HEAD:'+name])
  details.append(dict(path=name,current_sha256=sha(p),WT3_sha256=unseal(SOURCES['base']/'manifest.json')['code_sha256'][name],WT3R_sha256=unseal(SOURCES['rcp']/'manifest.json')['code_sha256'][name],HEAD_blob_content_sha256=hashlib.sha256(head).hexdigest(),diff_against_HEAD=delta,origin='Uncommitted local Case1 visual/RCP V2 additions; author/time and exact historical file bytes not established by these artifacts',runtime_role='Transitive import: case2_vlm_protocol_v1 imports PILOT_PROTOCOL. New V2 registration executes on module import; physical evaluator does not call Case1 planning/evaluation.' if name.endswith('industrial_kitting_protocol.py') else 'Not imported or executed by this diagnostic physical native entry; included transitively in inherited provenance/code hash lists',loaded_in_preparation=any(getattr(m,'__file__',None) and Path(m.__file__).resolve()==p.resolve() for m in list(sys.modules.values()))))
 return dict(files=details,interpretation='Current modifications add opt-in Case1 V2 configuration, dispatch, visual/RCP and provenance; not a demonstrated Case2 physical runtime defect. Current bytes are pinned in the new protocol, not overwritten.',Case2_native_entry='evaluate_rcp_card_v4_slot4_v1.native -> HandoffCase2Evaluator.evaluate -> GeneralCycleSession; common seven_pregrasp_protocol_v3.binding applies preflight v3')

def prepare(root,*,technical=False):
 root=Path(root).resolve()
 if root.exists():raise ValueError('fresh_root_required')
 engine.shared.frozen.campaign.legacy.common.base.check_branch()
 audit=source_audit();case1=case1_audit();protected=snapshot();contract=pilot.validator_contract()
 if [contract[k]['max_wall_time_s'] for k in ('edge','task','candidate')]!=[120,600,1800]:raise ValueError('budgets_changed')
 root.mkdir(parents=True);(root/'slots').mkdir();(root/'journal').mkdir();api.seal(root/'source_audit.json',audit);api.seal(root/'Case1_audit.json',case1);api.seal(root/'source_inventory.json',protected);records=[]
 for r in audit['records']:
  i=r['index'];child=root/f'e{i:02d}';(child/'candidates').mkdir(parents=True);cp=child/'candidates/0000.json';atomic_json(cp,r['candidate'])
  cm=dict(schema=VERSION+'_single',count=1,planning_seed=7,candidates=[dict(index=0,path='candidates/0000.json',sha256=r['candidate_sha256'],file_sha256=sha(cp))],validator=contract,reachability_preflight=common.reach.contract())
  atomic_json(child/'manifest.json',cm);atomic_json(child/'results.json',dict(schema='case2_pilot_results_v1',rows=[],sha256=fingerprint([])));atomic_json(child/'state.json',dict(schema='case2_pilot_state_v1',next_index=0,consumed=0,active=None,finished=False))
  canonical,decisions,inserted=engine.HandoffHomePolicy().compile(r['candidate']);api.seal(child/'handoff_plan.json',dict(input_sha256=r['candidate_sha256'],execution_sha256=fingerprint(canonical),schedule=canonical['schedule'],decisions=decisions,inserted_actions=sorted(inserted),scope='Action plan only, no imported motion or joints; actual parking must be searched and replayed'))
  records.append(dict(index=i,source_slot=i,method=r['method'],original_slot=r['source_slot'],source_slot_id=r['source_slot_id'],child=child.name,candidate_sha256=r['candidate_sha256'],candidate_file_sha256=sha(cp),manifest_sha256=sha(child/'manifest.json'),handoff_plan_sha256=sha(child/'handoff_plan.json')))
 m=dict(version=VERSION,technical_fake_only=technical,records=records,execution_order=ORDER,source_roots={k:str(v) for k,v in SOURCES.items()},source_proposals=12,new_proposals=0,diagnostic_evaluation_slots=12,maximum_physical_entries=12,maximum_Gemini_calls=0,code_sha256=hashes(),physical_input_sha256=physical_inputs(),validator=contract,preflight=common.reach.contract(),evaluator='HandoffCase2Evaluator',handoff_policy=engine.HandoffHomePolicy().descriptor(),planning_seed=7,objective=dict(M0=pilot.model.M0,A0=pilot.model.A0,weights=[.5,.5],clamping=False,only_complete_continuous_replay_PASS=True),artifacts={n:sha(root/n) for n in ('source_audit.json','Case1_audit.json','source_inventory.json')},cost_limit=dict(allocated_candidate_search_s=21600,maximum_wall_s=MAX_WALL_S,wall_semantics='Cooperative cumulative actual controller wall including export, across resumes; stop before next candidate when exhausted. In-flight candidate may exceed; not a hard eight-hour deadline.',API_calls=0),initialization='Exactly one cold native call per sealed source slot, including duplicates. Fresh scene, clock zero, resume=False, no trajectory/checkpoint/joints imported. Diagnostic results excluded from historical best.',resume_policy='Skip sealed slots. Recover durable child result without evaluation. Uncertain started native calls become infrastructure_error and are never retried; halt for explicit review. Infrastructure errors halt remaining slots; never replace a slot.')
 api.seal(root/'manifest.json',m);Journal(root/'journal').write('preregistered',event_key='prepared',slots=12,execution_order=ORDER);atomic_json(root/'progress.json',status(root));verify(root);return m

def status(root):
 root=Path(root);m=unseal(root/'manifest.json');rows=[unseal(root/'slots'/str(i)/'result.json') for i in range(12) if (root/'slots'/str(i)/'result.json').exists()];done={r['source_slot'] for r in rows};starts=list(root.glob('invocations/*/finish.json'));wall=sum(unseal(p)['wall_s'] for p in starts)
 return dict(version=VERSION,planned=12,consumed=len(rows),pending=[i for i in range(12) if i not in done],physical_entries=sum((root/'slots'/str(i)/'native_started.json').exists() for i in range(12)),complete_cycles=sum(r.get('complete_cycle_PASS',False) for r in rows),best_J=min((r['J'] for r in rows if r.get('complete_cycle_PASS') and r.get('J') is not None),default=None),wall_s=wall,unknown_invocations=[str(p.parent) for p in root.glob('invocations/*/start.json') if not p.with_name('finish.json').exists()],halt=unseal(root/'halt.json') if (root/'halt.json').exists() else None,rows=rows,Gemini_calls=0,native_wall_s=sum(r.get('native_wall_s',0.) for r in rows),native_wall_records=sum('native_wall_s' in r for r in rows),wall_scope='Operational invocation wall including integrity/lock and export overhead; unknown invocations explicitly listed, never assigned zero cost',stop_reason='halt' if (root/'halt.json').exists() else 'cooperative_wall_limit' if wall>=m['cost_limit']['maximum_wall_s'] else 'operator_CANCEL' if (root/'CANCEL').exists() else None)

def verify(root):
 root=Path(root);m=unseal(root/'manifest.json')
 if m['version']!=VERSION or m['code_sha256']!=hashes() or m['execution_order']!=ORDER:raise ValueError('code_protocol_integrity')
 if fingerprint(m['physical_input_sha256'])!=fingerprint(physical_inputs()) or fingerprint(m['validator'])!=fingerprint(pilot.validator_contract()) or fingerprint(m['preflight'])!=fingerprint(common.reach.contract()):raise ValueError('physical_inputs_or_budget_changed')
 if snapshot()!=unseal(root/'source_inventory.json'):raise ValueError('historical_source_changed')
 for n,h in m['artifacts'].items():
  if sha(root/n)!=h:raise ValueError('audit_changed')
 source_rows=unseal(root/'source_audit.json')['records']
 for rec in m['records']:
  i=rec['index'];child=root/rec['child'];candidate=read(child/'candidates/0000.json')
  if sha(child/'manifest.json')!=rec['manifest_sha256'] or sha(child/'candidates/0000.json')!=rec['candidate_file_sha256'] or fingerprint(candidate)!=rec['candidate_sha256'] or candidate!=source_rows[i]['candidate'] or sha(child/'handoff_plan.json')!=rec['handoff_plan_sha256']:raise ValueError('candidate_integrity')
  p=root/'slots'/str(i)/'result.json'
  if p.exists():
   row=unseal(p)
   if row['candidate_sha256']!=rec['candidate_sha256'] or row['source_slot']!=i:raise ValueError('result_identity')
   if not row.get('complete_cycle_PASS') and any(row.get(k) is not None for k in ('M','A','J')):raise ValueError('incomplete_scored')
   for n,h in row['artifact_sha256'].items():
    if sha(root/n)!=h:raise ValueError('physical_evidence_changed')
 for log in root.rglob('progress.jsonl'):
  if log.with_name('journal_pending.json').exists():raise ValueError('journal_recovery_required')
  _,_,last=Journal._prefix(None,log.read_bytes())
  if last!=read(log.with_name('status.json'))['last_progress']:raise ValueError('journal_integrity')
  for line in log.read_text().splitlines():
   event=json.loads(line)
   if event['kind']=='slot_closed' and event.get('summary_sha256') and sha(root/'slots'/str(event['source_slot'])/'result.json')!=event['summary_sha256']:raise ValueError('journal_slot_binding')
 if (root/'report.json').exists() and unseal(root/'report.json')!=status(root):raise ValueError('final_report_changed')
 return m

def _extract(child):return engine.extract(child)

def run(root,*,technical=False,evaluate=None,fault=None,clock=time.perf_counter):
 began=clock();root=Path(root).resolve();m=unseal(root/'manifest.json')
 if technical!=m['technical_fake_only'] or technical!=(evaluate is not None):raise ValueError('fake_live_separation')
 with api.lock(root),source.previous.prior.previous.frozen.integrity_cache(),common.binding():
  for pending in root.rglob('journal_pending.json'):Journal(pending.parent).recover()
  m=verify(root);journal=Journal(root/'journal')
  keys={json.loads(line).get('event_key') for line in (root/'journal/progress.jsonl').read_text().splitlines()}
  for result_path in root.glob('slots/*/result.json'):
   row=unseal(result_path);i=row['source_slot']
   if f'closed_{i}' not in keys:journal.write('slot_closed',event_key=f'closed_{i}',source_slot=i,method=row['method'],category=row['category'],summary_sha256=sha(result_path))
  state=status(root)
  if not state['pending'] or state['halt']:return state
  # An unknown process lifetime is not silently assigned zero wall or restarted.
  if state['unknown_invocations']:
   for i in state['pending']:
    d=root/'slots'/str(i);rec=m['records'][i]
    if (d/'started.json').exists():
     child=root/rec['child'];value=_extract(child) if list(child.glob('0000_*/compact_*.json')) else dict(category='infrastructure_error',reason='uncertain_native_call_not_repeated',checkpoint=engine.checkpoint_info(child))
     _seal(root,rec,value)
   api.seal(root/'halt.json',dict(reason='unknown_previous_invocation_wall_or_native_outcome',no_automatic_retry=True));atomic_json(root/'progress.json',status(root));return status(root)
  invocation=root/'invocations'/str(time.time_ns());invocation.mkdir(parents=True);api.seal(invocation/'start.json',dict(started_unix_s=time.time()))
  try:
   for rec in m['records']:
    i=rec['index'];d=root/'slots'/str(i);child=root/rec['child']
    if (d/'result.json').exists():continue
    if state['wall_s']+clock()-began>=m['cost_limit']['maximum_wall_s'] or (root/'CANCEL').exists():break
    d.mkdir(exist_ok=True)
    if (d/'started.json').exists():
     if list(child.glob('0000_*/compact_*.json')) or list(child.glob('0000_*/abandoned.json')):value=_extract(child)
     else:value=dict(category='infrastructure_error',reason='uncertain_native_call_not_repeated',checkpoint=engine.checkpoint_info(child))
    else:
     api.seal(d/'started.json',dict(candidate_sha256=rec['candidate_sha256'],cold_start=True,clock_start=0.,resume=False));journal.write('slot_start',event_key=f'start_{i}',source_slot=i,method=rec['method'],original_slot=rec['original_slot']);print(json.dumps(dict(event='slot_start',index=i,method=rec['method'],slot=rec['original_slot'])),flush=True);calls=0
     def native(candidate,cp,resume,j,stop):
      nonlocal calls
      if calls or resume or cp.exists() or candidate!=read(child/'candidates/0000.json'):raise ValueError('one_cold_native_call_required')
      calls+=1;api.seal(d/'native_started.json',dict(candidate_sha256=rec['candidate_sha256'],resume=False,trajectory_reference=None,checkpoint_path=str(cp)));tick=clock();answer=(evaluate or engine.native)(candidate,cp,False,j,stop);api.seal(d/'native_receipt.json',dict(native_wall_s=clock()-tick,calls=1));return answer
     def verified(p):
      if Path(p).resolve()!=child:raise ValueError('wrong_child')
      verify(root);return read(child/'manifest.json')
     tick=clock()
     try:
      with patch.object(pilot,'verified',verified),patch.object(pilot.model,'objective',engine.score):pilot.run(child,resume=False,evaluate=native,stop=lambda:(root/'CANCEL').exists())
      if fault:fault('after_native',i)
      value=_extract(child)
     except Exception as exc:
      if fault and str(exc)=='injected_crash':raise
      value=dict(category='infrastructure_error',reason='diagnostic_controller_exception',exception_type=type(exc).__name__,message=str(exc),checkpoint=engine.checkpoint_info(child))
     value['controller_wall_s']=clock()-tick
    _seal(root,rec,value)
    if fault:fault('after_seal',i)
    row=unseal(d/'result.json');journal.write('slot_closed',event_key=f'closed_{i}',source_slot=i,method=rec['method'],category=row['category'],summary_sha256=sha(d/'result.json'));atomic_json(root/'progress.json',status(root));print(json.dumps(dict(event='slot_closed',index=i,method=rec['method'],slot=rec['original_slot'],category=row['category'],task=row.get('task_reached'),first_stop=row.get('first_stop'),wall_s=row.get('controller_wall_s'),J=row.get('J'))),flush=True)
    if row['category']=='infrastructure_error':api.seal(root/'halt.json',dict(reason='infrastructure_error',source_slot=i,no_automatic_retry=True));break
  finally:api.seal(invocation/'finish.json',dict(wall_s=clock()-began));atomic_json(root/'progress.json',status(root))
  result=status(root)
  if not result['pending'] and not (root/'report.json').exists():api.seal(root/'report.json',result)
  verify(root);return result

def _seal(root,rec,value):
 d=root/'slots'/str(rec['index']);d.mkdir(exist_ok=True)
 if not value.get('complete_cycle_PASS'):value.update(M=None,A=None,J=None)
 if value.get('first_stop'):
  stop=value['first_stop'];stop.setdefault('waypoint',stop.get('phase'))
  if not stop['waypoint']:stop['missing_waypoint']='Absent from recorded first stop; immutable native queries retained'
 value.update(source_slot=rec['index'],method=rec['method'],original_slot=rec['original_slot'],source_slot_id=rec['source_slot_id'],candidate_sha256=rec['candidate_sha256'],terminal_for_this_protocol=True,artifact_sha256={str((root/rec['child']/n).relative_to(root)):h for n,h in source.previous.prior.previous.frozen.inventory(root/rec['child']).items()})
 if (d/'native_receipt.json').exists():value.update(unseal(d/'native_receipt.json'))
 api.seal(d/'result.json',value)

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('mode',choices=('prepare','verify','resume'));p.add_argument('--root',type=Path,default=DEFAULT);p.add_argument('--execute',action='store_true');a=p.parse_args()
 with source.previous.prior.previous.frozen.integrity_cache(),common.binding():
  if a.mode=='prepare':prepare(a.root);v=status(a.root)
  elif a.mode=='verify':verify(a.root);v=status(a.root)
  else:
   if not a.execute:p.error('--execute required')
   v=run(a.root)
 print(json.dumps({k:v for k,v in v.items() if k!='rows'},indent=2))
if __name__=='__main__':main()
