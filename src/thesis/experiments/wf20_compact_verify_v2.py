"""Independent v2 verifier: numerical states/contacts/events plus immutable bindings."""
import math
from pathlib import Path
from thesis.experiments.wf20_compact_schema_v2 import VERSION,LOSS,M0,A0,sealed,sha,digest,inside
from thesis.experiments import wf20_compact_projection_v2 as project
from thesis.experiments import wf20_compact_verify_v1 as prior


def release_audit(audit):
 from thesis.benchmarks.case2_target_release_contact import contact_geometry
 if audit.get('same_intentional_contact') is not True:raise ValueError('release_contact_not_qualified')
 for phase in ('nominal_grasp','post_release'):
  value=audit[phase];g=value['geometry'];bounds=g['bounds']
  recomputed=contact_geometry(value['raw'],dict(cup_diameter_m=2*bounds['cup_radius_m']),bounds['flat_patch_mm'],dict(bullet_collision_margin_m=bounds['max_depth_m'],penetration_tolerance_m=bounds['existing_numeric_tolerance_m']),target=audit['target'])
  if not recomputed['qualified'] or recomputed['checks']!=g['checks'] or not g['qualified']:raise ValueError('release_geometry_recompute')
 bounds=audit['post_release']['geometry']['bounds'];err=audit['relative_TCP_pose_error']
 if err['position_error_m']>bounds['existing_numeric_tolerance_m'] or err['orientation_error_rad']>bounds['existing_mapping_angle_tolerance_rad']:raise ValueError('release_pose_error')


def verify_record(record):
 if record['schema']!=VERSION or record['loss']!=LOSS or set(record)-set(project.TOP_KEYS):raise ValueError('projection_schema_allowlist')
 adapted=dict(record,schema=prior.VERSION,loss=prior.LOSS);prior.verify_record(adapted)
 p=record['projection'];e=record['evidence'];native=record.get('native');header=record.get('checkpoint')
 if set(e)-set(project.EVIDENCE_KEYS):raise ValueError('evidence_allowlist')
 if native and set(native['metadata'])-set(project.META_KEYS)-{'continuous_replay','checkpoint'}:raise ValueError('metadata_allowlist')
 if header and set(header)-set(project.CHECKPOINT_KEYS):raise ValueError('checkpoint_allowlist')
 project.closed(dict(native=native,checkpoint=header,evidence=e,projection=p))
 for k,h in p.get('full_fields_sha256',{}).items():
  if digest(e[k])!=h or len(e[k])!=p['source_counts'].get(k,0):raise ValueError('materialized_source_equivalence')
 for field,original in [('portfolio_summaries','branch_portfolios'),('connections_summary','connections')]:
  if len(e.get(field,[]))!=p.get('source_counts',{}).get(original,0):raise ValueError('summary_count_equivalence')
 for summary in e.get('portfolio_summaries',[]):
  if set(summary)-{'robot','task','stage','search','omitted_counts'} or set(summary['search'])-set(project.PORTFOLIO_KEYS):raise ValueError('portfolio_allowlist')
 for queries,counts in [(p.get('query_observations'),p.get('source_counts',{})),(p.get('replay_query_observations'),p.get('replay_source_counts',{}))]:
  if queries is not None and (sum(queries['counts'].values())!=counts.get('queries',0) or set(queries['first'])!=set(queries['counts']) or set(queries['last'])!=set(queries['counts'])):raise ValueError('query_counts_or_witness')
 if record['row']['complete']:
  replay=p['replay_metadata'];main=native['metadata']['continuous_replay']
  if replay['status']!='pass' or replay['state']!=main['state'] or any(replay[k]!=main[k] for k in ('scene_count','initial_state_calls','search_calls','IK_calls')):raise ValueError('replay_materialization')
  for k,h in p['replay_full_fields_sha256'].items():
   if digest(e['continuous_replay_'+k])!=h or len(e['continuous_replay_'+k])!=p['replay_source_counts'].get(k,0):raise ValueError('replay_source_equivalence')
  tasks=[a['task'] for a in native['metadata']['candidate']['schedule']['actions'] if a['kind']=='task']
  if [v['task'] for v in e['continuous_replay_inventory_transitions']]!=tasks:raise ValueError('replay_inventory_commits')
  if sorted(v['task'] for v in e['continuous_replay_terminal_PLACE_witnesses'])!=sorted(tasks):raise ValueError('replay_terminal_tasks')
  releases=[v for v in e['continuous_replay_events'] if v['event']=='release']
  if [v['task'] for v in releases]!=tasks:raise ValueError('replay_release_order')
  for v in releases:
   part=v['after']['parts'][v['task']];robot=v['after']['robots'][v['robot']]
   if v['status']!='pass' or part['phase']!='released' or part['holder'] is not None or part['attachment'] is not None or robot['holding'] is not None or robot['tool_closed']:raise ValueError('release_state_or_tool')
  goals=[]
  for observed in p['replay_query_observations']['last'].values():
   if observed.get('phase')!='release' or observed.get('status')!='pass':continue
   snapshot=observed['snapshot']
   if snapshot['piece_state'].get('part_at_nominal_goal') is not True or any(v['decision']!='clear' for v in snapshot.get('post_release_CAD',{}).values()):raise ValueError('exact_goal_or_post_release_CAD')
   goals.append(observed['task'])
  if sorted(goals)!=sorted(tasks):raise ValueError('exact_release_goal_evidence_absent')
  for audit in e['continuous_replay_release_contact_audits']:release_audit(audit)
  for c in e.get('continuous_replay_connections',[]):
   if c.get('status')!='pass' or not c['replay']:raise ValueError('continuous_connection_status')
   for leg in c['replay']:
    if leg['sample_count']<1 or leg['invalid_sample_count']!=0 or leg['first_invalid_sample'] is not None or not project.sample_ok(leg['first_sample']) or not project.sample_ok(leg['last_sample']):raise ValueError('continuous_sample_validation')
    if leg['end_time_s']<leg['start_time_s']:raise ValueError('timed_leg_clock')
  ops=e['continuous_replay_operations']
  if [x['index'] for x in ops]!=list(range(len(ops))) or not ops or any(x['status']!='pass' for x in ops) or ops[-1]['clock_s']!=record['row']['M'] or any(b['clock_s']<a['clock_s'] for a,b in zip(ops,ops[1:])):raise ValueError('continuous_operation_order_clock')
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
