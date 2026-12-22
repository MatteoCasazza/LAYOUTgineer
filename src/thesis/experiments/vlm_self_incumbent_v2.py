"""Opt-in own-method cumulative complete incumbent; decoder and physics unchanged."""
import copy,math
from thesis.experiments import fixed_sources_campaign_v1 as previous
from thesis.experiments.case2_pilot_v1 import M0,A0
from thesis.benchmarks.case2_cycle_candidate import fingerprint
VERSION='case2_vlm_self_incumbent_v2'
METHODS=('base','rcp')
COMMON_SUFFIX_OLD='No historical candidate, trajectory, checkpoint or best is supplied.'
COMMON_SUFFIX_NEW=('No external candidate layout, evaluation result, trajectory or checkpoint is supplied. Initial generation starts without a supplied source layout. '
    'Refinement uses only this method own observed history. best_cumulative is null until a verified complete cycle exists.')
INSTRUCTION=('VLM_SELF_INCUMBENT_V2: Return exactly six mutually distinct proposals in every generation. '
    'All 21 genes and all 22 orders remain free; there is no minimum distance or new area threshold. '
    'Use your own verified best_cumulative when present, the measured objective components and available parking/handoff costs. '
    'Keep documented incomplete causes visible; a rejected branch, zero FK candidates or exhausted search does not prove the whole layout impossible. '
    'Invalids, duplicates, missing outputs and API errors still consume slots without replacement. No J is assigned to an incomplete.\n')


def components(row):
    if not row.get('complete') or not row.get('continuous_replay_PASS'):return None
    if any(type(row.get(k)) not in (int,float) or not math.isfinite(row[k]) for k in ('M','A','J')):raise ValueError('complete_metrics_missing')
    m,a=.5*row['M']/M0,.5*row['A']/A0
    if not math.isclose(m+a,row['J'],rel_tol=0,abs_tol=1e-12):raise ValueError('objective_integrity')
    return dict(half_M_over_M0=m,half_A_over_A0=a,sum=m+a)


def own_history(method,history):
    seen={};genes={};out=[]
    for row in sorted(history,key=lambda r:(r['generation'],r['index'])):
        if row.get('method')!=method or not row['slot_id'].startswith(method+'/'):raise ValueError('foreign_method_history')
        r=copy.deepcopy(row);key=r.get('candidate_sha256');gkey=r.get('genotype_sha256')
        r['duplicate_of']=seen.get(key) if key else None;r['genotype_duplicate_of']=genes.get(gkey) if gkey else None
        if key:seen.setdefault(key,r['slot_id'])
        if gkey:genes.setdefault(gkey,r['slot_id'])
        out.append(r)
    return out


class Protocol(previous.Protocol):
    __file__=__file__
    def __init__(self,method,extract=None,*,history=(),proof=None):
        if method not in METHODS:raise ValueError('VLM_only')
        super().__init__(method,extract);self.VERSION=VERSION+'_'+method
        self.history=own_history(method,history);self.proof=proof
    def verified(self,row):
        if not row.get('complete') or not row.get('continuous_replay_PASS'):raise ValueError('verified_complete_required')
        previous.decoder.parse(row['genotype'])
        if fingerprint(row['genotype'])!=row['genotype_sha256']:raise ValueError('genotype_integrity')
        comp=components(row)
        if self.proof is None:raise ValueError('saved_replay_proof_required')
        p=self.proof(row)
        if not p.get('complete_replay_PASS') or p.get('candidate_sha256')!=row['candidate_sha256']:raise ValueError('saved_replay_integrity')
        if any(p.get(k)!=row[k] for k in ('M','A','J')):raise ValueError('saved_metrics_integrity')
        return dict(slot_id=row['slot_id'],method=self.method,generation=row['generation'],index=row['index'],
            candidate_sha256=row['candidate_sha256'],genotype_sha256=row['genotype_sha256'],selector=copy.deepcopy(row['genotype']),
            M=row['M'],A=row['A'],J=row['J'],J_components=comp,parking_handoff=p.get('parking_handoff'),
            source_result_sha256=p['source_summary_sha256'])
    def feedback(self,rows,top_k):
        cutoff=max((r['generation'] for r in rows),default=-1)
        past=own_history(self.method,[r for r in self.history if r['generation']<=cutoff])
        # All previous rows must be exactly their own sealed history, not imported examples.
        by_id={r['slot_id']:r for r in past}
        for row in rows:
            if row['slot_id'] not in by_id or fingerprint({k:v for k,v in row.items() if k not in ('duplicate_of','genotype_duplicate_of')})!=fingerprint({k:v for k,v in by_id[row['slot_id']].items() if k not in ('duplicate_of','genotype_duplicate_of')}):raise ValueError('previous_rows_not_own_history')
        selected=[by_id[r['slot_id']] for r in rows]
        value=super().feedback(selected,top_k)
        value.pop('method',None) # method identity lives in sealed context/slot provenance, not a fixed prompt difference
        eligible=[r for r in past if r.get('complete') and r.get('continuous_replay_PASS')]
        verified=[self.verified(r) for r in eligible]
        incumbent=min(verified,key=lambda r:(r['J'],r['generation'],r['index'],r['candidate_sha256'])) if verified else None
        value.update(feedback_version=VERSION,source='own_immediately_previous_outcomes_plus_own_cumulative_verified_complete',best_cumulative=incumbent)
        for item,row in zip(value['outcomes'],selected):
            item['J_components']=components(row)
            proof=self.proof(row) if self.proof and row.get('physics_executed') else None
            item['parking_handoff']=proof.get('parking_handoff') if proof else None
            if item['parking_handoff'] is None:item['absent_fields']=list(item.get('absent_fields') or [])+['parking_handoff:not_recorded']
        return value
    def prompt(self,image_manifest,count,generation,prior=None):
        if prior is None:prior=self.feedback([],2)
        text=super().prompt(image_manifest,count,generation,prior)
        if COMMON_SUFFIX_OLD not in text:raise ValueError('previous_common_instruction_changed')
        text=text.replace(COMMON_SUFFIX_OLD,COMMON_SUFFIX_NEW)
        return text+INSTRUCTION
