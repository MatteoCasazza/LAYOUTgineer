"""Independent reader/verifier. Never reads a pruned physical object."""
import math
from pathlib import Path
from thesis.experiments.wf20_compact_schema_v1 import VERSION,LOSS,M0,A0,sealed,sha,digest,inside

def verify_record(record):
 if record['schema']!=VERSION or record['loss']!=LOSS:raise ValueError('compact_schema')
 row=record['row'];encoding=record['encoding']
 if row!=record['source_summary'] or digest(row)!=record['summary_payload_sha256']:raise ValueError('summary_binding')
 for k in ('candidate','genotype'):
  if encoding.get(k) is not None and digest(encoding[k])!=encoding.get(k+'_sha256'):raise ValueError('candidate_or_genotype_hash')
 if row.get('candidate_sha256')!=encoding.get('candidate_sha256'):raise ValueError('row_candidate_binding')
 if row.get('category')=='infrastructure_error' or row.get('record_kind')=='administrative_closure':raise ValueError('uncertain_not_eligible')
 if not row.get('complete'):
  if any(row.get(k) is not None for k in ('M','A','J')):raise ValueError('incomplete_metrics')
  if record.get('incumbent_proof') is not None or record.get('J_components') is not None:raise ValueError('incomplete_incumbent')
 else:
  m=record['native']['metadata'];r=m.get('continuous_replay') or {};header=record['checkpoint'];e=record['evidence']
  if m.get('evaluation_status')!='pass' or not m.get('simulation_complete') or not m.get('validation_complete') or not row.get('continuous_replay_PASS'):raise ValueError('complete_native_flags')
  if r.get('status')!='pass' or r.get('scene_count')!=1 or r.get('initial_state_calls')!=1 or r.get('search_calls')!=0 or r.get('IK_calls')!=0:raise ValueError('continuous_replay_flags')
  if r['state']!=header['state'] or m['input_candidate_sha256']!=row['candidate_sha256']:raise ValueError('state_candidate_binding')
  if digest(m['input_candidate'])!=row['candidate_sha256']:raise ValueError('native_candidate')
  if any(m.get(k)!=row[k] for k in ('M','A','J')) or not math.isclose(row['J'],.5*row['M']/M0+.5*row['A']/A0,rel_tol=0,abs_tol=1e-12):raise ValueError('score_binding')
  if record['J_components']!=dict(M=.5*row['M']/M0,A=.5*row['A']/A0):raise ValueError('J_components')
  state=r['state'];initial=m['initial_state']
  if state['time_s']!=row['M'] or any(state['inventory'].get('P'+str(i))!='installed_goal' for i in range(8)):raise ValueError('final_inventory_clock')
  if set(state['robots'])!={'UR5e','Fanuc'}:raise ValueError('robots')
  for name,v in state['robots'].items():
   if v['holding'] is not None or v['tool_closed'] or v['joints_rad']!=initial['robots'][name]['joints_rad']:raise ValueError('final_HOME_or_tool')
  actions=e['actions'];expected=[a['id'] for a in m['candidate']['schedule']['actions']]
  if [a['id'] for a in actions]!=expected or any(a['status']!='pass' for a in actions) or header['completed_action_ids']!=expected or header['next_action_index']!=len(expected):raise ValueError('actions_incomplete')
  if [x['task'] for x in e['inventory_transitions']]!=[a['task'] for a in m['candidate']['schedule']['actions'] if a['kind']=='task']:raise ValueError('inventory_commits')
  for k in ('terminal_PLACE_witnesses','release_contact_audits'):
   if len(e[k])!=record['evidence_counts'][k] or record['evidence_counts'][k]<1:raise ValueError('missing_witness_or_release_audit')
  proof=record.get('incumbent_proof')
  parks=[a for a in actions if a['kind']=='parking']
  if proof is None or proof['actions']!=parks or proof['parking_count']!=len(parks) or proof['handoff_count']!=sum(bool(a.get('handoff')) for a in parks) or proof['parking_duration_simulated_s']!=sum(a['duration_s'] for a in parks):raise ValueError('incumbent_proof_missing_or_inconsistent')
  for k in ('terminal_PLACE_witnesses','release_contact_audits'):
   if not e.get('continuous_replay_'+k):raise ValueError('missing_continuous_replay_evidence')
 if any(len(record['evidence'].get(k,[]))!=v for k,v in record['evidence_counts'].items()):raise ValueError('materialized_counts')
 return record

def verify_pack(root,slot,*,check_objects=False):
 root=Path(root).resolve();slot=Path(slot).resolve();rel=slot.relative_to(root);pack=root/'compact_storage'/rel
 commit=sealed(pack/'commit.json');manifest=sealed(pack/'manifest.json')
 if commit['manifest_sha256']!=sha(pack/'manifest.json') or commit['record_sha256']!=sha(pack/'record.json'):raise ValueError('compact_commit')
 record=verify_record(sealed(pack/'record.json'))
 if record['source_manifest_sha256']!=sha(root/'manifest.json'):raise ValueError('source_manifest_changed')
 if digest(record)!=manifest['record_sha256'] or record['row']['slot_id']!=manifest['slot_id']:raise ValueError('record_manifest_binding')
 if sha(slot/'summary.json')!=record['source_summary_sha256']:raise ValueError('source_summary_changed')
 for rel,h in manifest['retained_sha256'].items():
  if sha(inside(slot,rel))!=h:raise ValueError('retained_artifact_changed')
 for i,entry in enumerate(manifest['objects']):
  p=inside(slot,entry['path']);intent=pack/'steps'/f'{i:06d}_intent.json';done=pack/'steps'/f'{i:06d}_done.json'
  value=dict(index=i,entry_sha256=digest(entry),path=entry['path'])
  if intent.exists() and sealed(intent)!=value:raise ValueError('prune_intent_changed')
  if done.exists() and (not intent.exists() or sealed(done)!=value):raise ValueError('prune_done_changed')
  if not p.exists():
   if not intent.exists():raise ValueError('uncommitted_object_loss')
  elif (p.stat().st_dev,p.stat().st_ino,p.stat().st_size,p.stat().st_mtime_ns)!=tuple(entry[k] for k in ('device','inode','bytes','mtime_ns')) or (check_objects and sha(p)!=entry['sha256']):raise ValueError('object_changed')
 if (pack/'pruned.json').exists():
  receipt=sealed(pack/'pruned.json')
  if receipt['manifest_sha256']!=sha(pack/'manifest.json') or receipt['removed_paths']!=len(manifest['objects']):raise ValueError('pruned_receipt')
  if any(inside(slot,e['path']).exists() or not (pack/'steps'/f'{i:06d}_done.json').exists() for i,e in enumerate(manifest['objects'])):raise ValueError('incomplete_pruning')
 return record,manifest
