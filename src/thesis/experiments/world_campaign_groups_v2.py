"""Opt-in normalized-source contract v2; old campaign and parser stay immutable."""
import copy,json,math
from thesis.experiments import world_campaign_groups_v1 as previous
strict,grouped=previous.strict,previous.grouped
VERSION='case2_world_campaign_normalized_genes_v2'
OLD_POSES='All ten XY/yaw poses and every allowed order remain variables across the unchanged broad domain. No nominal world pose, successful layout, preferred side of the table or minimum displacement is supplied.'
NEW_POSES=('UR5e_base, Fanuc_base and assembly_fixture are fixed model inputs, not variables or genes. '
 'Only the seven sources source_P1 through source_P7 vary, through21 dimensionless normalized genes in [0,1), plus one of22 allowed serial orders. '
 'Fixed reference world poses identify the scene model; they are not an incumbent or a supplied source solution. '
 'World XY in metres and yaw in radians are decoder outputs and capability-frame quantities, never direct gene values. '
 'Do not prepend base/fixture poses to the seven source triplets and do not copy negative world coordinates into genes.')
COMMON=('NORMALIZED SOURCE REPRESENTATION v2: genes are exactly seven triplets [u,v,a] ordered source_P1..source_P7; '
 'all21 values are dimensionless, finite, 0<=gene<1. They are NOT world x,y,yaw. '
 'Robot bases and fixture are fixed and have no genes. The ordinary constructive decoder maps each source triplet into its world XY/yaw. '
 'World metres/radians appear only in model/capability data and, when a verified own best exists, explicit local world_delta requests. '
 'The server schema uses inclusive minimum0/maximum1; local parser still rejects gene=1, negative values, strings and nonfinite values without clamp or conversion.\n')

def schema(has_best):
 s=previous.schema(has_best)
 s['properties']['exploratory_candidates']['items']['properties']['genes']['items'].update(minimum=0,maximum=1)
 return s

def corrected_rcp(block):
 b=copy.deepcopy(block);b['source_capability_profile_version']=block['version'];b['version']='case2_RCP_fixed_reference_normalized_sources_v2';s=b['Fanuc_operational']
 if s.count(OLD_POSES)!=1:raise ValueError('legacy_RCP_text_changed')
 b['Fanuc_operational']=s.replace(OLD_POSES,NEW_POSES)
 payload=b['profile']['robot_capability_profile']['payload'];frame=payload['frame_contract']
 expected='T_world_TCP = T_world_proposed_parent @ T_parent_TCP; T_base_TCP = inverse(T_world_proposed_base) @ T_world_TCP. XY/yaw are proposed, Z values below are fixed. Local rotations are full matrices, not optional yaw hints.'
 if frame!=expected:raise ValueError('legacy_frame_contract_changed')
 payload['frame_contract']='T_world_TCP = T_world_parent @ T_parent_TCP; T_base_TCP = inverse(T_world_fixed_robot_base) @ T_world_TCP. Robot bases and fixture are fixed model inputs; source world XY/yaw come from decoding normalized genes. Z values below are fixed. Local rotations are full matrices, not optional yaw hints.'
 old='Use your proposed world poses B_robot and S_t, metres/radians.'
 if b['seven_pregrasp_necessary_card'].count(old)!=1:raise ValueError('legacy_seven_card_changed')
 b['seven_pregrasp_necessary_card']=b['seven_pregrasp_necessary_card'].replace(old,'Use the fixed world robot-base pose B_robot and decoded world source pose S_t, metres/radians.')
 return b

def prompt(method,image,g,feedback,*,scope='campaign'):
 text=previous.prompt(method,image,g,feedback).replace(previous.VERSION,VERSION)
 if method=='rcp':
  before,tail=text.split(strict.START);raw,after=tail.split(strict.END)
  text=before+strict.START+json.dumps(corrected_rcp(json.loads(raw)),sort_keys=True,separators=(',',':'))+strict.END+after
 text=COMMON+text
 if scope=='smoke':text=text.replace('This is an evaluation campaign, not a decoder-only smoke.','This single-batch diagnostic stops after strict parsing, ordinary decoding and economic gates. No IK, paths or physical evaluator.')
 elif scope!='campaign':raise ValueError('scope')
 return text

def ledger(text,best,finish=('STOP',)):
 value=previous.ledger(text,best,finish);value['version']=VERSION
 return value

def gene_audit(entry):
 genes=entry.get('genes') if isinstance(entry,dict) else None
 if not isinstance(genes,list):return dict(gene_count=None,all_local_valid=False,genes=[],absent='genes is not an array')
 rows=[]
 for i,v in enumerate(genes):
  numeric=type(v) in (int,float);finite=numeric and math.isfinite(v)
  rows.append(dict(index=i,value=v,numeric=numeric,finite=finite,server_inclusive_valid=bool(finite and 0<=v<=1),local_half_open_valid=bool(finite and 0<=v<1)))
 return dict(gene_count=len(genes),all_local_valid=len(genes)==21 and all(x['local_half_open_valid'] for x in rows),genes=rows,absent=None)
