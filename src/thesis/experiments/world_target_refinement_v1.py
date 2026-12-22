"""Opt-in Base/RCP mixed world-delta and exploratory-gene representation."""
import copy,json,math,time,hashlib
from thesis.experiments import world_refinement_v3 as previous
from thesis.experiments import fixed_sources_campaign_v1 as common
from thesis.experiments import world_target_inverse_v1 as inverse
from thesis.benchmarks.case2_cycle_candidate import fingerprint
from thesis.benchmarks.case2_capability_frames_v1 import local_frames
VERSION='case2_world_target_refinement_v1'
XY_TOL=.001;YAW_TOL=.001
START='\nWORLD_TARGET_RCP_BEGIN\n';END='\nWORLD_TARGET_RCP_END\n'
INSTRUCTION=('Return exactly six proposals in candidates. When best_cumulative is present, slots0-2 must be world_delta: '
 'exactly {kind:"world_delta",source:"source_P1".."source_P7",dx_m:number,dy_m:number,dyaw_rad:number}. '
 'These are desired WORLD increments from this method own verified best, not gene increments or robot-local offsets. '
 'Each local slot changes one source; keep its other six source world poses, bases, fixture and best order unchanged. '
 'The sequential inverse may change genes of later sources to preserve their world poses. '
 'Slots3-5 must be exploratory_genes: exactly {kind:"exploratory_genes",version,genes:[21 numbers],order_id}. '
 'Without a verified complete best all six must be exploratory_genes; do not invent a local reference. '
 'For local intent prefer XY shifts of 10-50 mm and small yaw changes; these are guidance, not new distance/domain rejection thresholds. '
 'Every finite delta is interpreted literally; no clipping, snap, projection, yaw change, resampling or replacement. '
 'Propose six distinct outputs when possible. Invalid, missing, duplicate and API-error outputs consume their slots. '
 'Decoder errors or a target-roundtrip discrepancy remain explicit encoding_unresolved, not proof of physical infeasibility. '
 'The same strict parser, sequential inverse, ordinary decoder and gates apply to Base and RCP. '
 'Necessary gates and separate valid endpoints never establish a feasible cycle. '
 'Incomplete reasons stay visible; never call timeout, zero FK or inconclusive search physically impossible. '
 'M/A/J are assigned only after complete cycle and continuous replay PASS.\n')


def schema():
 # Reduced flat server schema; strict tagged union and slot positions enforced locally.
 properties=dict(kind=dict(type='string'),source=dict(type='string'),dx_m=dict(type='number'),dy_m=dict(type='number'),dyaw_rad=dict(type='number'),version=dict(type='string'),genes=dict(type='array',items=dict(type='number')),order_id=dict(type='string'))
 return dict(type='object',properties=dict(candidates=dict(type='array',items=dict(type='object',properties=properties,required=['kind']))),required=['candidates'])


def ledger(text):
 entries=[];failure=None
 try:
  value=common.decoder.old.world.json_value(text)
  if isinstance(value,dict) and type(value.get('candidates')) is list:entries=value['candidates']
  common.decoder.old.world.v1.exact(value,('candidates',),'batch')
  if type(value['candidates']) is not list:raise ValueError('candidates_array')
 except (ValueError,TypeError) as e:failure=str(e)
 slots=[dict(index=i,raw=copy.deepcopy(entries[i]) if i<len(entries) else None,error=failure or ('missing_output' if i>=len(entries) else None)) for i in range(6)]
 return dict(version=VERSION,reserved_slots=6,received=len(entries),count_match=len(entries)==6 and failure is None,slots=slots,extra_entries=copy.deepcopy(entries[6:]),error=failure,response_text_sha256=hashlib.sha256(text.encode()).hexdigest())


def parse(raw,index,incumbent):
 if type(index) is not int or not 0<=index<6:raise ValueError('slot_index')
 local=incumbent is not None and index<3
 if type(raw) is not dict:raise ValueError('proposal_object')
 if local:
  common.decoder.old.world.v1.exact(raw,('kind','source','dx_m','dy_m','dyaw_rad'),'world_delta')
  if raw['kind']!='world_delta' or raw['source'] not in common.decoder.SOURCES:raise ValueError('local_kind_or_source')
  if any(type(raw[k]) not in (int,float) or not math.isfinite(raw[k]) for k in ('dx_m','dy_m','dyaw_rad')):raise ValueError('finite_world_delta')
 else:
  common.decoder.old.world.v1.exact(raw,('kind','version','genes','order_id'),'exploratory_genes')
  if raw['kind']!='exploratory_genes':raise ValueError('exploratory_kind')
  common.decoder.parse({k:raw[k] for k in ('version','genes','order_id')})
 return copy.deepcopy(raw)


def validate_incumbent(inc,method):
 if inc['method']!=method:raise ValueError('foreign_incumbent')
 genotype=common.decoder.parse(inc['selector']);world=inc['decoded_world_selector']
 if fingerprint(genotype)!=inc['genotype_sha256'] or world['order_id']!=genotype['order_id']:raise ValueError('incumbent_genes_or_order')
 if fingerprint(common.decoder.old.world.decode(world))!=inc['candidate_sha256']:raise ValueError('incumbent_world_binding')
 if not inc.get('source_result_sha256') or any(type(inc.get(k)) not in (int,float) or not math.isfinite(inc[k]) for k in ('M','A','J')):raise ValueError('verified_incumbent_metrics_required')
 from thesis.experiments.case2_pilot_v1 import M0,A0
 if not math.isclose(.5*inc['M']/M0+.5*inc['A']/A0,inc['J'],rel_tol=0,abs_tol=1e-12):raise ValueError('incumbent_J_integrity')
 return copy.deepcopy(world['layout']),genotype


def errors(actual,desired):
 if not actual or any(n not in actual for n in common.decoder.SOURCES):return None
 out=[]
 for n in common.decoder.SOURCES:
  a,b=actual[n],desired[n];out.append(dict(resource=n,dx_m=a['x']-b['x'],dy_m=a['y']-b['y'],XY_m=math.hypot(a['x']-b['x'],a['y']-b['y']),dyaw_rad=(a['yaw']-b['yaw']+math.pi)%(2*math.pi)-math.pi))
 return dict(sources=out,max_XY_m=max(x['XY_m'] for x in out),RMS_XY_m=math.sqrt(sum(x['XY_m']**2 for x in out)/7),max_yaw_rad=max(abs(x['dyaw_rad']) for x in out))


def decoded_category(decoded):
 if decoded.get('admitted'):return 'preflight_admitted_not_evaluated'
 if decoded['category']=='construction_domain_mismatch':return 'out_of_domain'
 if decoded.get('preflight') and decoded['preflight']['decision']=='certified_unreachable':return 'reachability_rejected'
 return decoded['category']


def process(raw,index,method,incumbent):
 if method not in ('base','rcp'):raise ValueError('VLM_only')
 tick=time.perf_counter()
 try:request_hash=fingerprint(raw)
 except (ValueError,TypeError):
  text=repr(raw)
  return dict(version=VERSION,raw_request={'non_JSON_input_repr':text},raw_request_sha256=hashlib.sha256(text.encode()).hexdigest(),raw_hash_scope='repr of invalid non-JSON input; provider response text remains intact',category='input_invalid',reason='non_JSON_or_nonfinite_input',admitted=False,decoder_calls=0,wall_s=time.perf_counter()-tick,M=None,A=None,J=None,physics_executed=False)
 result=dict(version=VERSION,raw_request=copy.deepcopy(raw),raw_request_sha256=request_hash,method=method,index=index,representation='world_delta' if incumbent and index<3 else 'exploratory_genes',category='input_invalid',reason=None,reference_candidate_sha256=incumbent['candidate_sha256'] if incumbent else None,desired_layout=None,desired_layout_sha256=None,genotype=None,genotype_sha256=None,decoded=None,candidate=None,candidate_sha256=None,target_errors=None,target_match=None,admitted=False,decoder_calls=0,M=None,A=None,J=None,physics_executed=False)
 try:request=parse(raw,index,incumbent)
 except (ValueError,TypeError) as exc:result.update(reason=str(exc),wall_s=time.perf_counter()-tick);return result
 if result['representation']=='world_delta':
  layout,g=validate_incumbent(incumbent,method);desired=copy.deepcopy(layout);pose=desired[request['source']]
  for axis,key in (('x','dx_m'),('y','dy_m')):pose[axis]+=request[key]
  pose['yaw']=(pose['yaw']+request['dyaw_rad']+math.pi)%(2*math.pi)-math.pi
  result.update(desired_layout=desired,desired_layout_sha256=fingerprint(desired),reference_genotype=g,reference_order_id=g['order_id'])
  target=common.decoder.old.world.decode(dict(layout=desired,order_id=g['order_id']))
  domain=common.decoder.old.pilot.preflight(target,common.decoder.old.inputs()[0]);result['desired_domain']=domain
  if not domain['in_domain']:
   result.update(category='out_of_domain',reason=domain['failure_details'],wall_s=time.perf_counter()-tick);return result
  preflight=common.decoder.old.reach.check(target);result['desired_preflight']=preflight
  if preflight['decision']=='certified_unreachable':
   result.update(category='reachability_rejected',reason=preflight,wall_s=time.perf_counter()-tick);return result
  try:
   result['decoder_calls']+=1;g,construction,derivation=inverse.inverse_layout(g,desired)
   result['inversion']=dict(derivation=derivation,geometry_sha256=construction.get('geometry_sha256'))
  except (ValueError,common.decoder.old.geo.NumericalUnresolved,ArithmeticError) as exc:
   result.update(category='encoding_unresolved',reason=dict(type=type(exc).__name__,message=str(exc)),wall_s=time.perf_counter()-tick);return result
 else:g={k:request[k] for k in ('version','genes','order_id')}
 result.update(genotype=g,genotype_sha256=fingerprint(g));result['decoder_calls']+=1
 decoded=common.decoder.decode(g,method,'world_target_slot_'+str(index));result.update(decoded=decoded,candidate=decoded.get('candidate'),candidate_sha256=decoded.get('candidate_sha256'))
 result['category']=decoded_category(decoded)
 result['admitted']=bool(decoded.get('admitted'));result['reason']=decoded.get('failure')
 if result['representation']=='world_delta' and decoded.get('candidate'):
  actual=decoded['candidate']['layout'];m=errors(actual,result['desired_layout']);result['target_errors']=m
  match=bool(m and m['max_XY_m']<=XY_TOL and m['max_yaw_rad']<=YAW_TOL and all(actual[n]==layout[n] for n in common.decoder.FIXED) and g['order_id']==incumbent['selector']['order_id'])
  result['target_match']=match
  if not match:result.update(category='encoding_unresolved',admitted=False,reason='ordinary_decoder_target_roundtrip_mismatch; actual candidate retained; no repair or replacement')
 result['locality_from_best']=previous.displacement((result['candidate'] or {}).get('layout'),incumbent['decoded_world_selector']['layout'] if incumbent else None,g['genes'],incumbent['selector']['genes'] if incumbent else None)
 result['wall_s']=time.perf_counter()-tick
 return result


def strip_rcp(text):
 if text.count(START)!=1 or text.count(END)!=1:raise ValueError('one_RCP_block_required')
 before,after=text.split(START);_,after=after.split(END);return before+after


class Protocol(previous.Protocol):
 __file__=__file__
 def __init__(self,*a,**kw):super().__init__(*a,**kw);self.VERSION=VERSION+'_'+self.method
 def schema(self,count):
  if count!=6:raise ValueError('six_slots_required')
  return schema()
 def feedback(self,rows,top_k):
  out=super().feedback(rows,top_k);out['feedback_version']=VERSION
  out['proposal_intents']=['world_delta']*3+['exploratory_genes']*3 if out['best_cumulative'] else ['exploratory_genes']*6
  for value,row in zip(out['outcomes'],rows):
   if row.get('world_target_observation') is not None:value['world_target_observation']=copy.deepcopy(row['world_target_observation'])
  return out
 def prompt(self,image_manifest,count,generation,prior=None):
  if count!=6:raise ValueError('six_slots_required')
  if prior is None:prior=self.feedback([],2)
  definition,catalog=common.decoder.old.inputs()
  context=dict(protocol=VERSION,decoder=common.decoder.contract(),task_frames=local_frames(),footprints={n:[vars(b) for b in boxes] for n,boxes in definition.footprints},table_bounds=definition.table_bounds,schedule_catalog=catalog,image_manifest=image_manifest,planning_seed=7,physical_budget_s=[120,600,1800],evaluator='HandoffCase2Evaluator',objective=dict(M0=88.982300522,A0=1.286034758,formula='0.5*M/M0+0.5*A/A0',clamping=False,complete_replay_only=True))
  text=INSTRUCTION+('Start without any supplied source layout or genotype.\n' if generation==0 else 'Refine from only your own frozen observed results and verified complete incumbent below.\n')
  text+='Keep allocation nominal, seriality and explicit parking. HOME handoffs are planned/replayed, never teleported or duplicated. All 22 orders remain available to exploratory proposals; local order is the verified best order.\n'
  text+='CONTEXT\n'+json.dumps(context,sort_keys=True,separators=(',',':'))+'\nOWN_FEEDBACK\n'+json.dumps(prior,sort_keys=True,separators=(',',':'))
  if self.method=='rcp':text+=START+json.dumps(common.rcp_block(),sort_keys=True,separators=(',',':'))+END
  return text
