"""Conditional 0+6 / 3+3 contract for a new campaign; historical modules unchanged."""
import copy,json,hashlib
from thesis.experiments import world_target_groups_v3 as grouped
strict=grouped.strict
VERSION='case2_world_campaign_groups_v1'

def schema(has_best):
 s=grouped.schema()
 if not has_best:
  s['properties'].pop('local_candidates');s['required']=['exploratory_candidates'];s['properties']['exploratory_candidates']['minItems']=s['properties']['exploratory_candidates']['maxItems']=6
 return s

def prompt(method,image,g,feedback):
 visual={k:copy.deepcopy(image[k]) for k in ('schema','render_version','renderer','annotation_mode','image_sha256','image_size_px','pixels_sha256','mime_type','manifest_sha256') if k in image}
 original=strict.Protocol(method).prompt(visual,6,g,feedback)
 if not original.startswith(strict.INSTRUCTION):raise ValueError('strict_instruction_changed')
 tail=original[len(strict.INSTRUCTION):].replace('"protocol":"'+strict.VERSION+'"','"protocol":"'+VERSION+'"')
 best=feedback['best_cumulative'] is not None
 if not best and g>0:tail=tail.replace('Refine from only your own frozen observed results and verified complete incumbent below.', 'Refine using only your own observed results below. No complete incumbent exists; all six remain exploratory.')
 instruction=('RESPONSE_CONTRACT '+VERSION+': Return exactly one JSON object. '+
  ('Required keys local_candidates[3] and exploratory_candidates[3]; concatenate local then exploratory. ' if best else 'Only required key exploratory_candidates[6]. No local_candidates key or local reference is supplied. All six objects are exploratory. ')+
  'Every exploratory object has exactly kind="exploratory_genes", version="fixed_reference_source_reach_constructive_v1", genes=[21 finite values in [0,1)], order_id from the22 catalog. '+
  ('Every local object has exactly kind="world_delta", source="source_P1".."source_P7", dx_m,dy_m,dyaw_rad; all finite deltas are required including zero. Desired WORLD increments refer only to your verified best. Keep the other six source poses, bases, fixture and best order; sequential inversion through the ordinary decoder verifies the actual result. Prefer 10-50mm shifts and small yaw as guidance only. ' if best else '')+
  'No optional shortcuts, missing values, repairs, replacement, clipping or hidden resampling. Six distinct proposals requested, with exploration free in all21 genes and22 orders. Invalids, duplicates, missing outputs and API errors consume slots. A world-target roundtrip discrepancy is recorded, never repaired or replaced. '+
  'M/A/J only after complete cycle and continuous replay PASS. Timeout, zero qualified FK, unresolved geometry or a measured colliding branch do not prove the whole layout impossible. This is an evaluation campaign, not a decoder-only smoke.\n')
 return instruction+tail

def ledger(text,best,finish=('STOP',)):
 if best is not None:return grouped.ledger(text,best,finish_reasons=finish)
 raw=None;entries=[];error=None;parsed=False
 try:
  raw=strict.common.decoder.old.world.json_value(text);parsed=True
  if isinstance(raw,dict) and type(raw.get('exploratory_candidates')) is list:entries=raw['exploratory_candidates']
  strict.common.decoder.old.world.v1.exact(raw,('exploratory_candidates',),'initial_batch')
  if type(raw['exploratory_candidates']) is not list or len(entries)!=6:raise ValueError('initial_cardinality_expected6')
 except (ValueError,TypeError) as exc:error=str(exc)
 slots=[]
 for i in range(6):
  present=i<len(entries);value=copy.deepcopy(entries[i]) if present else None;reason=None
  if not present:reason='missing_output'
  else:
   try:strict.parse(value,i,None)
   except (ValueError,TypeError) as exc:reason=str(exc)
  slots.append(dict(index=i,group='exploratory_candidates',group_index=i,source_present=present,raw=value,error=reason))
 if error is None and any(s['error'] for s in slots):error='slot_contracts_failed'
 if error is None and list(finish)!=['STOP']:error='finish_reason_not_STOP'
 return dict(version=VERSION,processable=error is None,error=error,JSON_received=parsed,received=len(entries),reserved_slots=6,raw_envelope=raw,adapter_output=copy.deepcopy(entries) if error is None else None,slots=slots,extra_entries=copy.deepcopy(entries[6:]),finish_reasons=list(finish),response_text_sha256=hashlib.sha256(text.encode()).hexdigest())
