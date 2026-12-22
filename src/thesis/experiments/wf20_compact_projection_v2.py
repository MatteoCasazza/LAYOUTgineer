"""Explicit scientific projection; source objects decoded once, never full search copied."""
import collections
from thesis.experiments import wf20_compact_schema_v2 as s

META_KEYS=tuple('schema seed backend_authority input_candidate input_candidate_sha256 candidate candidate_sha256 evaluation_status simulation_complete validation_complete initial_state state M A J makespan_s cycle_time_s motion_feasible CAD CAD_ambiguities budget budget_stops computation edge_costs diagnostic_checkpoint_write_wall_s diagnostic_phase_timings domain reachability_preflight planning_mode planning_policy handoff_policy handoff_decisions scene_identity layout_materialization timing_profile variant failure_reasons active_operation pilot_J pilot_area pilot_outcome pilot_manifest_sha256 pilot_candidate_index'.split())
REPLAY_KEYS=tuple('schema status reason error scene_count initial_state_calls IK_calls search_calls state computation new_computation prior_consumed source_checkpoint_sha256 M A J'.split())
CHECKPOINT_KEYS=tuple('schema identity state consumed completed_action_ids next_action_index history_counts history_summary'.split())
PORTFOLIO_KEYS=tuple('schema seed task robot status completion reason cost phase_costs service deterministic_work_exhausted wall_time_s selected_node_ids pending_jobs ranking state_semantics'.split())
CONNECTION_KEYS=tuple('from to from_joints_rad target_joints_rad task robot status'.split())
LEG_KEYS=tuple('start_time_s end_time_s estimated_motion_time_s joint_motion_times_s leg_index'.split())
FULL_FIELDS=tuple('actions events inventory_transitions terminal_PLACE_witnesses release_contact_audits joint_target_generation PLACE_refinements'.split())
EVIDENCE_KEYS=FULL_FIELDS+('portfolio_summaries','connections_summary','continuous_replay_events','continuous_replay_inventory_transitions','continuous_replay_terminal_PLACE_witnesses','continuous_replay_release_contact_audits','continuous_replay_connections','continuous_replay_operations')
TOP_KEYS=tuple('schema loss row source_summary summary_payload_sha256 source_summary_sha256 encoding native checkpoint evidence evidence_counts incumbent_proof source_manifest_sha256 source_code_sha256 retained_API_scope J_components projection'.split())


def pick(v,keys):return {k:v[k] for k in keys if k in v}


def closed(value):
 """Reject scientific dependencies on removed object paths; archival inventories are separate."""
 if isinstance(value,str):
  normalized=value.replace('\\','/')
  if '/objects/' in normalized or normalized.startswith('objects/'):raise ValueError('essential_removed_object_reference')
 elif isinstance(value,dict):
  for v in value.values():closed(v)
 elif isinstance(value,list):
  for v in value:closed(v)


def sample_ok(q):
 snap=q.get('snapshot')
 if not isinstance(snap,dict) or 'within_limits' not in snap or 'collision_free' not in snap:raise ValueError('sample_validation_data_absent')
 return q.get('status','pass')=='pass' and snap['within_limits'] is True and snap['collision_free'] is True and not snap.get('collisions',{}).get('unexpected')


def connection(c):
 result=pick(c,CONNECTION_KEYS);search=c.get('search') or {};result['search']=pick(search,('status','reason'))
 legs=search.get('legs',[]);result['search']['leg_count']=len(legs);result['search']['interval_count']=sum(v.get('interval_count',0) for v in legs)
 result['replay']=[]
 for leg in c.get('replay',[]):
  rows=leg.get('samples')
  if not isinstance(rows,list) or not rows:raise ValueError('timed_replay_samples_absent')
  bad=[q for q in rows if not sample_ok(q)]
  item=pick(leg,LEG_KEYS);item.update(sample_count=len(rows),invalid_sample_count=len(bad),first_sample=rows[0],last_sample=rows[-1],first_invalid_sample=bad[0] if bad else None)
  result['replay'].append(item)
 return result


def portfolio(v):
 search=v.get('search') or {};result=pick(v,('robot','stage','task'));result['search']=pick(search,PORTFOLIO_KEYS)
 result['omitted_counts']={k:len(search[k]) for k in ('nodes','visits','edge_cache') if k in search}
 return result


class Extractor:
 def __init__(self):self.evidence={k:[] for k in FULL_FIELDS};self.evidence.update(portfolio_summaries=[],connections_summary=[],operation_summaries=[]);self.first={};self.last={};self.query_counts=collections.Counter();self.counts=collections.Counter()
 def feed(self,key,rows):
  for v in rows:
   self.counts[key]+=1
   if key in FULL_FIELDS:self.evidence[key].append(v)
   elif key=='branch_portfolios':self.evidence['portfolio_summaries'].append(portfolio(v))
   elif key=='connections':self.evidence['connections_summary'].append(connection(v))
   elif key=='operations':self.evidence['operation_summaries'].append(pick(v,('index','action','kind','status','clock_s')))
   elif key=='queries':
    group=s.encode([v.get('task'),v.get('phase'),v.get('robot'),v.get('status')]).decode();self.query_counts[group]+=1
    if group not in self.first:self.first[group]=v
    self.last[group]=v


def extract(path):
 p=s.sealed(path);out=Extractor();counts=collections.Counter();cp=p.get('checkpoint')
 if p.get('lazy_origin_operations',0):raise ValueError('lazy_origin_not_qualified')
 fields=p['fields'];mapping={'branch_portfolios':'portfolios'}
 if cp:
  env=cp['envelope'];header=env['payload']
  if s.digest(header)!=env['sha256']:raise ValueError('checkpoint_seal')
  for ref in header['evidence']:
   obj=s.inside(path.parent,cp['objects'])/(ref['sha256']+'.json')
   if s.sha(obj)!=ref['sha256'] or obj.stat().st_size!=ref['bytes']:raise ValueError('source_checkpoint_object')
   operation=s.read(obj)
   for key in fields:
    source=mapping.get(key,key)
    rows=[x['value'] for x in operation.get('history',{}).get(source,[])] if source in operation.get('history',{}) else operation.get('runtime_evidence',{}).get(key,[])
    counts[key]+=len(rows);out.feed(key,rows)
 for key,desc in fields.items():
  if counts[key]!=desc['prefix_count']:raise ValueError('source_prefix:'+key)
  for ref in desc.get('tail',[]):
   obj=s.inside(path.parent,'objects')/(ref['sha256']+'.json')
   if s.sha(obj)!=ref['sha256'] or obj.stat().st_size!=ref['bytes']:raise ValueError('source_tail')
   part=s.read(obj)
   if part['field']!=key or part['offset']!=counts[key]:raise ValueError('source_tail_offset')
   counts[key]+=len(part['rows']);out.feed(key,part['rows'])
  if counts[key]!=desc['total_count']:raise ValueError('source_total:'+key)
 return p,out


def bundle(path,complete):
 p,x=extract(path);m=pick(p['metadata'],META_KEYS);m['continuous_replay']=pick(p['metadata'].get('continuous_replay') or {},REPLAY_KEYS)
 if p['metadata'].get('checkpoint'):m['checkpoint']=pick(p['metadata']['checkpoint'],('schema','next_action_index'))
 evidence={k:v for k,v in x.evidence.items() if k!='operation_summaries'};header=pick(p['checkpoint']['envelope']['payload'],CHECKPOINT_KEYS) if p.get('checkpoint') else None
 if header and 'history_summary' in header:header['history_summary']=pick(header['history_summary'],('actions','inventory_transitions'))
 queries=dict(counts=dict(x.query_counts),first=x.first,last=x.last)
 projection=dict(version=s.VERSION,source_counts=dict(x.counts),query_observations=queries,omitted='Full source trees/nodes/visits/edge caches, search evidence/legs and all intermediate trajectory samples. Counts/selected IDs/costs and endpoint samples retained.',full_fields_sha256={k:s.digest(v) for k,v in evidence.items() if k in FULL_FIELDS})
 if complete:
  replay=path.parent/'continuous_replay/compact.json'
  if s.sha(replay)!=p['metadata']['continuous_replay']['compact_sha256']:raise ValueError('replay_source_binding')
  rp,rx=extract(replay)
  for field in ('events','inventory_transitions','terminal_PLACE_witnesses','release_contact_audits'):evidence['continuous_replay_'+field]=rx.evidence[field]
  evidence['continuous_replay_connections']=rx.evidence['connections_summary'];evidence['continuous_replay_operations']=rx.evidence['operation_summaries']
  projection.update(replay_metadata=pick(rp['metadata'],REPLAY_KEYS),replay_source_counts=dict(rx.counts),replay_query_observations=dict(counts=dict(rx.query_counts),first=rx.first,last=rx.last),replay_full_fields_sha256={k:s.digest(rx.evidence[k]) for k in ('events','inventory_transitions','terminal_PLACE_witnesses','release_contact_audits')})
 closed(dict(native=m,checkpoint=header,evidence=evidence,projection=projection))
 return dict(native=dict(metadata=m),checkpoint=header,evidence=evidence,evidence_counts={k:len(v) for k,v in evidence.items()},projection=projection)
