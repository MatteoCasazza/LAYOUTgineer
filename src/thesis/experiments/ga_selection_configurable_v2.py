"""WF20 opt-in selection strategies; variation operators unchanged from v1."""
import copy,random,hashlib,math
from dataclasses import dataclass,asdict
from thesis.experiments import fixed_sources_campaign_v1 as common
from thesis.optimization.genetic_search import _choose_parent
from thesis.benchmarks.case2_cycle_candidate import fingerprint
VERSION='case2_ga_selection_configurable_v2'
LABEL='GA Case1 selection, population 4'
POPULATION=4


class SelectionRNG(random.Random):
    def __init__(self,seed):super().__init__(seed);self.draws=[]
    def sample(self,population,k,**kw):
        before=fingerprint(self.getstate());out=super().sample(population,k,**kw)
        self.draws.append(dict(pool=[p['raw_id'] for p in population],k=k,contestants=[p['raw_id'] for p in out],rng_before_sha256=before));return out


@dataclass(frozen=True)
class Config:
    population:int=4
    tournament:int=3
    source_mutation_probability:float=.3
    gene_radius:float=.1
    order_mutation_probability:float=.2
    elitism:bool=False
    selection:str='fitness_tournament'
    def __post_init__(self):
        if type(self.population) is not int or self.population<1 or type(self.tournament) is not int or self.tournament<1:raise ValueError('GA_population_or_tournament')
        if self.elitism or self.selection not in ('fitness_tournament','literal_Case1_choose_parent','uniform_random'):raise ValueError('unsupported_GA_strategy')
        if any(type(v) not in (float,int) or not math.isfinite(v) or not 0<=v<=1 for v in (self.source_mutation_probability,self.gene_radius,self.order_mutation_probability)):raise ValueError('GA_operator_bounds')
    @property
    def strategy(self):return 'fitness_tournament' if self.selection=='literal_Case1_choose_parent' else self.selection
    def descriptor(self):
        label='GA Random Selection' if self.strategy=='uniform_random' else f'GA Case1 selection, population {self.population}'
        return dict(version=VERSION,label=label,selection_strategy=self.strategy,fitness_used_for_selection=self.strategy=='fitness_tournament',**asdict(self))


def choose_uniform(population,rng):
    if not population:raise ValueError('empty_parent_population')
    before=fingerprint(rng.getstate());chosen=rng.choice(population)
    rng.draws.append(dict(pool=[p['raw_id'] for p in population],k=1,contestants=[chosen['raw_id']],rng_before_sha256=before,selection_strategy='uniform_random',with_replacement_between_parents=True))
    return chosen


def propose(method,seed,g,slot,raw_id,parents,definition=None,*,config=None):
    config=config or Config()
    if method!='ga':raise ValueError('GA_only_variant')
    if not g:
        value=common.propose(method,seed,g,slot,raw_id,parents,definition)
        value['operator_trace'].update(version=VERSION,selection_rule=config.strategy,selection_strategy=config.strategy,fitness_used_for_selection=False,label=config.descriptor()['label'],population_size=config.population,other_operators='unchanged Case2');return value
    if len(parents)!=config.population or any(p.get('generation')!=g-1 for p in parents):raise ValueError('GA_previous_population_required')
    normalized=[common.campaign_evidence(p) for p in parents];population=[]
    for parent in normalized:
        r=parent.get('result',parent);valid=config.strategy=='fitness_tournament' and r.get('complete') is True and r.get('continuous_replay_PASS') is True;objective=r.get('J') if valid else None
        if valid and (type(objective) not in (int,float) or not math.isfinite(objective)):raise ValueError('invalid_complete_objective')
        population.append(dict(raw_id=parent['raw_id'],objective=objective,record=parent))
    rng=SelectionRNG(int(hashlib.sha256(f'{common.decoder.VERSION}:ga:{seed}:{g}:{raw_id}'.encode()).hexdigest(),16))
    choose=(lambda:choose_uniform(population,rng)) if config.strategy=='uniform_random' else (lambda:_choose_parent(population,rng,config.tournament))
    a,b=choose(),choose()
    pa,pb=a['record'],b['record'];raw=copy.deepcopy(pa['raw']);trace=dict(version=VERSION,label=config.descriptor()['label'],population_size=config.population,selection=True,crossover=True,mutation=True,parents=[a['raw_id'],b['raw_id']],contestants=[d['contestants'] for d in rng.draws],selection_draws=rng.draws,selection_strategy=config.strategy,selection_rule=config.strategy,fitness_used_for_selection=config.strategy=='fitness_tournament' and any(p['objective'] is not None for p in population),valid_objectives=None if config.strategy=='uniform_random' else sum(p['objective'] is not None for p in population),fallback_uniform=config.strategy=='fitness_tournament' and all(p['objective'] is None for p in population),changed_resources=[],elitism=False,mode=('uniform parents over all previous individuals; J not inspected; independent draws with replacement' if config.strategy=='uniform_random' else 'literal Case1 parent selection only; unchanged Case2 crossover and mutation, including two parent draws without valid J'))
    # Identical operator order/formulas/constants to fixed_reach_layout_v1.propose.
    for j,name in enumerate(common.decoder.SOURCES):
        k=3*j;alpha=rng.random()
        for d in (0,1):raw['genes'][k+d]=alpha*pa['raw']['genes'][k+d]+(1-alpha)*pb['raw']['genes'][k+d]
        aa,bb=pa['raw']['genes'][k+2],pb['raw']['genes'][k+2];raw['genes'][k+2]=(aa+(1-alpha)*((bb-aa+.5)%1-.5))%1.
        if rng.random()<config.source_mutation_probability:
            for d in (0,1):x=raw['genes'][k+d];raw['genes'][k+d]=rng.uniform(max(0.,x-config.gene_radius),min(math.nextafter(1.,0.),x+config.gene_radius))
            raw['genes'][k+2]=(raw['genes'][k+2]+rng.uniform(-config.gene_radius,config.gene_radius))%1.;trace['changed_resources'].append(name)
    orders=[r['order_id'] for r in common.decoder.old.inputs()[1]['records']]
    raw['order_id']=rng.choice([pa['raw']['order_id'],pb['raw']['order_id']])
    if rng.random()<config.order_mutation_probability:raw['order_id']=rng.choice(orders)
    genotype=common.decoder.parse(raw)
    return dict(raw_id=raw_id,method='ga',generation=g,target_slot=slot,seed=seed,genotype=genotype,genotype_sha256=fingerprint(genotype),operator_trace=trace,parents=trace['parents'],proposal_consumed=True,repairs=0,resamples=0,backtracking=0)
