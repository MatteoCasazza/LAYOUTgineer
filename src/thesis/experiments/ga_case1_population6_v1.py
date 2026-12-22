"""Opt-in literal Case1 parent selection; existing Case2 gene operators unchanged."""
import copy,random,hashlib,math
from thesis.experiments import fixed_sources_campaign_v1 as common
from thesis.optimization.genetic_search import _choose_parent
from thesis.benchmarks.case2_cycle_candidate import fingerprint
VERSION='case2_ga_case1_selection_population6_v1'
LABEL='GA Case1 selection, population 6'
POPULATION=6


class SelectionRNG(random.Random):
    def __init__(self,seed):super().__init__(seed);self.draws=[]
    def sample(self,population,k,**kw):
        before=fingerprint(self.getstate());out=super().sample(population,k,**kw)
        self.draws.append(dict(pool=[p['raw_id'] for p in population],k=k,contestants=[p['raw_id'] for p in out],rng_before_sha256=before));return out


def propose(method,seed,g,slot,raw_id,parents,definition=None):
    if method!='ga':raise ValueError('GA_only_variant')
    if not g:
        value=common.propose(method,seed,g,slot,raw_id,parents,definition)
        value['operator_trace'].update(version=VERSION,selection_rule='literal_Case1_choose_parent',label=LABEL,population_size=POPULATION,other_operators='unchanged Case2');return value
    if len(parents)!=6 or any(p.get('generation')!=g-1 for p in parents):raise ValueError('GA_previous_six_required')
    normalized=[common.campaign_evidence(p) for p in parents];population=[]
    for parent in normalized:
        r=parent.get('result',parent);valid=r.get('complete') is True and r.get('continuous_replay_PASS') is True;objective=r.get('J') if valid else None
        if valid and (type(objective) not in (int,float) or not math.isfinite(objective)):raise ValueError('invalid_complete_objective')
        population.append(dict(raw_id=parent['raw_id'],objective=objective,record=parent))
    rng=SelectionRNG(int(hashlib.sha256(f'{common.decoder.VERSION}:ga:{seed}:{g}:{raw_id}'.encode()).hexdigest(),16))
    a,b=_choose_parent(population,rng,3),_choose_parent(population,rng,3)
    pa,pb=a['record'],b['record'];raw=copy.deepcopy(pa['raw']);trace=dict(version=VERSION,label=LABEL,population_size=POPULATION,selection=True,crossover=True,mutation=True,parents=[a['raw_id'],b['raw_id']],contestants=[d['contestants'] for d in rng.draws],selection_draws=rng.draws,valid_objectives=sum(p['objective'] is not None for p in population),fallback_uniform=all(p['objective'] is None for p in population),changed_resources=[],elitism=False,mode='literal Case1 parent selection only; unchanged Case2 crossover and mutation, including two parent draws without valid J')
    # Identical operator order/formulas/constants to fixed_reach_layout_v1.propose.
    for j,name in enumerate(common.decoder.SOURCES):
        k=3*j;alpha=rng.random()
        for d in (0,1):raw['genes'][k+d]=alpha*pa['raw']['genes'][k+d]+(1-alpha)*pb['raw']['genes'][k+d]
        aa,bb=pa['raw']['genes'][k+2],pb['raw']['genes'][k+2];raw['genes'][k+2]=(aa+(1-alpha)*((bb-aa+.5)%1-.5))%1.
        if rng.random()<.3:
            for d in (0,1):x=raw['genes'][k+d];raw['genes'][k+d]=rng.uniform(max(0.,x-.1),min(math.nextafter(1.,0.),x+.1))
            raw['genes'][k+2]=(raw['genes'][k+2]+rng.uniform(-.1,.1))%1.;trace['changed_resources'].append(name)
    orders=[r['order_id'] for r in common.decoder.old.inputs()[1]['records']]
    raw['order_id']=rng.choice([pa['raw']['order_id'],pb['raw']['order_id']])
    if rng.random()<.2:raw['order_id']=rng.choice(orders)
    genotype=common.decoder.parse(raw)
    return dict(raw_id=raw_id,method='ga',generation=g,target_slot=slot,seed=seed,genotype=genotype,genotype_sha256=fingerprint(genotype),operator_trace=trace,parents=trace['parents'],proposal_consumed=True,repairs=0,resamples=0,backtracking=0)
