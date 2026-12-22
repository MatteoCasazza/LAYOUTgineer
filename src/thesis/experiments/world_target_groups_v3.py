"""Versioned 3+3 envelope; unchanged strict slot parser and world inversion."""
import copy,json,hashlib
from thesis.experiments import world_target_refinement_v1 as strict
VERSION='case2_world_target_groups_v3'
GROUPS=('local_candidates','exploratory_candidates')
INSTRUCTION=('RESPONSE_CONTRACT '+VERSION+': Return exactly one JSON object with exactly two arrays: '
 'local_candidates and exploratory_candidates, exactly three objects in each. Do not return candidates. '
 'Every local object MUST include exactly kind="world_delta", source="source_P1".."source_P7", dx_m, dy_m, dyaw_rad. '
 'All three finite numeric deltas are REQUIRED even when zero. Do not put version, genes or order_id in local objects. '
 'Every exploratory object MUST include exactly kind="exploratory_genes", version="fixed_reference_source_reach_constructive_v1", '
 'genes=[exactly21 finite values in [0,1)], and an order_id from the22-order catalog. All four fields are REQUIRED. '
 'Never return only kind/version labels, omit required values, use shorthand or assume missing deltas are zero. '
 'The explicit adapter concatenates local_candidates then exploratory_candidates unchanged: local slots0-2, exploratory slots3-5. '
 'It never completes, corrects, clips, projects, repairs, resamples or replaces values. Any incomplete/invalid response stops this smoke before decoding. '
 'The verified best_cumulative belongs only to this method. Local deltas are desired WORLD increments from its decoded pose, not robot-frame or gene increments. '
 'Each local object changes one source; keep the other six desired world poses, bases, fixture and best order unchanged. '
 'Sequential inversion may change later source genes to preserve their world poses; the ordinary decoder verifies the result. '
 'Prefer local XY shifts10-50mm and small yaw: guidance only, not new domain thresholds. All finite requested deltas are interpreted literally. '
 'Exploratory objects retain all21 genes and all22 orders. Propose six distinct objects when possible; duplicates consume slots. '
 'Invalid/missing outputs and API errors consume six reservations without replacement. Do not call search exhaustion, zero FK or one colliding branch physical impossibility. '
 'M/A/J only after a full cycle and continuous replay PASS; this technical smoke does not run physics.\n')


def schema():
 local=dict(type='object',properties=dict(kind=dict(type='string',enum=['world_delta']),source=dict(type='string',enum=list(strict.common.decoder.SOURCES)),dx_m=dict(type='number'),dy_m=dict(type='number'),dyaw_rad=dict(type='number')),required=['kind','source','dx_m','dy_m','dyaw_rad'])
 explore=dict(type='object',properties=dict(kind=dict(type='string',enum=['exploratory_genes']),version=dict(type='string',enum=[strict.common.decoder.VERSION]),genes=dict(type='array',items=dict(type='number'),minItems=21,maxItems=21),order_id=dict(type='string')),required=['kind','version','genes','order_id'])
 return dict(type='object',properties=dict(local_candidates=dict(type='array',items=local,minItems=3,maxItems=3),exploratory_candidates=dict(type='array',items=explore,minItems=3,maxItems=3)),required=list(GROUPS))


def prompt_from(previous_prompt):
 if not previous_prompt.startswith(strict.INSTRUCTION):raise ValueError('source_prompt_instruction_changed')
 tail=previous_prompt[len(strict.INSTRUCTION):]
 old='"protocol":"'+strict.VERSION+'"';new='"protocol":"'+VERSION+'"'
 if tail.count(old)!=1:raise ValueError('source_context_protocol_marker')
 return INSTRUCTION+tail.replace(old,new)


def adapt(value):
 """Only concatenate a valid exact 3+3 envelope. Never fill or drop values."""
 strict.common.decoder.old.world.v1.exact(value,GROUPS,'grouped_batch')
 for group in GROUPS:
  if type(value[group]) is not list:raise ValueError('array_required:'+group)
  if len(value[group])!=3:raise ValueError('cardinality:'+group+':expected3:received'+str(len(value[group])))
 return copy.deepcopy(value[GROUPS[0]]+value[GROUPS[1]])


def ledger(text,incumbent,*,finish_reasons=('STOP',)):
 raw=None;adapted=None;error=None;JSON_parsed=False;counts={g:None for g in GROUPS};overflow=[]
 try:
  raw=strict.common.decoder.old.world.json_value(text);JSON_parsed=True
  if isinstance(raw,dict):
   for group in GROUPS:
    if type(raw.get(group)) is list:
     counts[group]=len(raw[group]);overflow.extend(dict(group=group,index=i,raw=copy.deepcopy(x)) for i,x in enumerate(raw[group]) if i>=3)
  adapted=adapt(raw)
 except (ValueError,TypeError) as exc:error=str(exc)
 slots=[]
 for i in range(6):
  group=GROUPS[i//3];j=i%3;present=isinstance(raw,dict) and type(raw.get(group)) is list and j<len(raw[group]);entry=copy.deepcopy(raw[group][j]) if present else None
  reason=None
  if not present:reason='missing_output:'+group+'/'+str(j)
  else:
   try:
    if incumbent is None:raise ValueError('verified_incumbent_required_for_grouped_refinement')
    parsed=strict.parse(entry,i,incumbent)
    if parsed!=entry:raise ValueError('slot_parser_must_not_modify_values')
   except (ValueError,TypeError) as exc:reason=str(exc)
  slots.append(dict(index=i,group=group,group_index=j,source_present=present,raw=entry,error=reason))
 if error is None and any(x['error'] for x in slots):error='slot_contracts_failed'
 if error is None and list(finish_reasons)!=['STOP']:error='finish_reason_not_STOP:'+json.dumps(list(finish_reasons))
 received=sum(counts.values()) if all(type(v) is int for v in counts.values()) else None
 processable=error is None
 return dict(version=VERSION,reserved_slots=6,received=received,received_per_group=counts,count_match=all(x==3 for x in counts.values()),JSON_received=JSON_parsed,raw_envelope=raw,raw_envelope_sha256=strict.fingerprint(raw) if raw is not None else None,adapter_output=adapted,adapter_mapping=[dict(slot=i,group=GROUPS[i//3],index=i%3) for i in range(6)] if adapted is not None else None,slots=slots,extra_entries=overflow,error=error,processable=processable,finish_reasons=list(finish_reasons),response_text_sha256=hashlib.sha256(text.encode()).hexdigest(),no_completion_or_repair=True)


def complexity(value):
 result=dict(nodes=0,max_depth=0,properties=0,optional_fields=0,enums=0,enum_values=0,keywords=set())
 def walk(v,depth):
  if not isinstance(v,dict):return
  result['nodes']+=1;result['max_depth']=max(result['max_depth'],depth);result['keywords'].update(v)
  if 'properties' in v:
   result['properties']+=len(v['properties']);result['optional_fields']+=len(v['properties'])-len(v.get('required',[]))
   for x in v['properties'].values():walk(x,depth+1)
  if 'items' in v:walk(v['items'],depth+1)
  if 'enum' in v:result['enums']+=1;result['enum_values']+=len(v['enum'])
 walk(value,0);result['keywords']=sorted(result['keywords']);return result


def SDK_array_bound(value,name):
 """Read SDK camel/snake aliases without changing the serialized body."""
 aliases={'minItems':'min_items','maxItems':'max_items'}
 present=[value[k] for k in (name,aliases[name]) if k in value]
 if not present or any(x!=present[0] for x in present):raise ValueError('missing_or_conflicting_SDK_array_bound:'+name)
 return present[0]
