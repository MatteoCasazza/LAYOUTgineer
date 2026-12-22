"""Opt-in common Base/RCP world incumbent and measured, non-gating locality."""
import copy,math
from thesis.experiments import vlm_self_incumbent_v2 as v2
from thesis.experiments import fixed_sources_campaign_v1 as common
from thesis.benchmarks.case2_cycle_candidate import fingerprint
VERSION='case2_world_refinement_v3'
LOCAL_XY_M=.05
LOCAL_YAW_RAD=.05
INSTRUCTION=('WORLD_REFINEMENT_V3: Account for exactly six proposals. If best_cumulative is null, all six are exploratory; do not invent an incumbent. '
 'Otherwise slots0-2 are local-intent variants of your own cumulative complete best and slots3-5 are exploratory. '
 'For local-intent slots, aim for each source to move at most0.05m in world XY and0.05rad in yaw, preferably editing one source at a time; use the supplied decoded_world_selector. '
 'These are intent/measurement targets, NOT domain constraints: all21 genes and all22 orders remain free in every slot. '
 'Small gene changes can move decoded sources far, including sources whose genes did not change. '
 'Return six distinct proposals when possible, but every duplicate, invalid, missing output, API error and non-local proposal consumes its slot. '
 'No repair, replacement or rejection for missing the local target. Only the unchanged domain/preflight and physical validator determine admission/feasibility. '
 'M/A/J only for complete continuous-replay PASS; keep the documented incomplete reasons and do not call inconclusive search impossible.\n')


def displacement(layout,reference,genes=None,reference_genes=None):
    result=dict(reference_available=reference is not None,pose_metrics=None,gene_metrics=None,local_target_met=None,diagnostic_only=True)
    if genes is not None and reference_genes is not None:
        d=[a-b for a,b in zip(genes,reference_genes)]
        if len(d)!=21:raise ValueError('21_genes_required')
        dc=[((x+.5)%1-.5) if i%3==2 else x for i,x in enumerate(d)]
        result['gene_metrics']=dict(RMS=math.sqrt(sum(x*x for x in d)/21),circular_yaw_RMS=math.sqrt(sum(x*x for x in dc)/21))
    if layout is None or reference is None:return result
    if any(n not in layout or n not in reference for n in common.decoder.SOURCES):return result
    if any(layout[n]!=reference[n] for n in common.decoder.FIXED):raise ValueError('fixed_reference_pose_changed')
    rows=[]
    for name in common.decoder.SOURCES:
        a,b=reference[name],layout[name];dx,dy=b['x']-a['x'],b['y']-a['y'];yaw=(b['yaw']-a['yaw']+math.pi)%(2*math.pi)-math.pi
        rows.append(dict(resource=name,dx_m=dx,dy_m=dy,dXY_m=math.hypot(dx,dy),dyaw_rad=yaw))
    xymax=max(r['dXY_m'] for r in rows);yawmax=max(abs(r['dyaw_rad']) for r in rows)
    result['pose_metrics']=dict(sources=rows,XY_RMS_m=math.sqrt(sum(r['dXY_m']**2 for r in rows)/7),XY_max_m=xymax,yaw_RMS_rad=math.sqrt(sum(r['dyaw_rad']**2 for r in rows)/7),yaw_max_rad=yawmax,
        delta_area_m2=common.old.previous.legacy.selector.model.area(layout)['area_m2']-common.old.previous.legacy.selector.model.area(reference)['area_m2'])
    result['local_target_met']=xymax<=LOCAL_XY_M and yawmax<=LOCAL_YAW_RAD
    return result


class Protocol(v2.Protocol):
    __file__=__file__
    def __init__(self,*args,**kwargs):super().__init__(*args,**kwargs);self.VERSION=VERSION+'_'+self.method
    def verified(self,row):
        out=super().verified(row);world=row.get('selector')
        if not world:raise ValueError('verified_world_selector_missing')
        candidate=common.old.previous.legacy.selector.decode(world)
        if fingerprint(candidate)!=row['candidate_sha256'] or world['order_id']!=row['genotype']['order_id']:raise ValueError('verified_world_selector_binding')
        out['decoded_world_selector']=copy.deepcopy(world)
        return out
    def feedback(self,rows,top_k):
        value=super().feedback(rows,top_k);value['feedback_version']=VERSION
        value['proposal_intents']=['local']*3+['exploratory']*3 if value['best_cumulative'] else ['exploratory']*6
        for outcome,row in zip(value['outcomes'],rows):
            if row.get('locality') is not None:outcome['observed_locality']=copy.deepcopy(row['locality'])
        return value
    def prompt(self,image_manifest,count,generation,prior=None):
        text=super().prompt(image_manifest,count,generation,prior)
        if v2.INSTRUCTION not in text:raise ValueError('previous_instruction_changed')
        return text.replace(v2.INSTRUCTION,INSTRUCTION)
