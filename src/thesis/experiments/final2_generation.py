"""Case2 final2 generation/admission. Kept outside final1's historical glob pins."""
import copy
import hashlib
import random
from thesis.experiments import case2_final_protocol_v1 as old
from thesis.benchmarks import case2_reachability_preflight_v1 as reach
VERSION='case2_final2_generation_v2'
METHODS=old.METHODS


def propose(method, seed, generation, slot, raw_id, parents, definition):
    """A new deterministic raw draw. No clipping, repair or nominal seed."""
    if method not in ('random','ga'):
        raise ValueError('algorithm_method')
    admitted=[p for p in parents if p['gate']['admitted']]
    complete=[p for p in admitted if old.previous.legacy.eligible(p['result'])]
    if method=='random' or not admitted:
        genes,candidate=old.sampling.propose(seed,raw_id,definition)
        selected=old.selector_for(candidate)
        provenance={'genes':genes,'parents':[],'selection':'independent_full_domain_no_admitted_parent'}
    else:
        rng=random.Random(int(hashlib.sha256(f'{VERSION}:{seed}:{generation}:{slot}:{raw_id}'.encode()).hexdigest(),16))
        pool=complete or admitted
        def choose():
            if not complete:return rng.choice(pool)
            return min((rng.choice(pool),rng.choice(pool)),key=lambda p:(p['result']['J'],p['raw_id']))
        a,b=choose(),choose()
        mask=[rng.random()<.5 for _ in range(30)]
        genes=[a['genes'][i] if mask[i] else b['genes'][i] for i in range(30)]
        mutations=[]
        for i in range(30):
            if rng.random()<1/30:genes[i]=rng.random();mutations.append(i)
        registry=old.previous.legacy.selector.catalog()['records']
        order_id=rng.choice((a['selector']['order_id'],b['selector']['order_id']))
        order_mutation=rng.random()<.2
        if order_mutation:order_id=rng.choice(registry)['order_id']
        order=next(r['order'] for r in registry if r['order_id']==order_id)
        selected=old.selector_for(old.sampling.decode(genes,order,definition))
        provenance={'genes':genes,'parents':[a['raw_id'],b['raw_id']],
            'selection':'complete_J_tournament_2' if complete else 'uniform_gate_admitted_no_J',
            'crossover_mask':mask,'mutation_indices':mutations,'order_mutated':order_mutation}
    return {'raw_id':raw_id,'method':method,'seed':seed,'generation':generation,'target_slot':slot,
        'selector':selected,'candidate_sha256':old.previous.legacy.selector.fingerprint(old.previous.legacy.selector.decode(selected)),
        'repairs':0,**provenance}


def gate(selected, definition=None):
    candidate=old.previous.legacy.selector.decode(selected)
    domain=old.previous.legacy.selector.model.preflight(candidate,definition)
    cert=reach.check(candidate) if domain['in_domain'] else None
    accepted=domain['in_domain'] is True and cert['decision']!='certified_unreachable'
    return {'admitted':accepted,'category':'admitted' if accepted else 'out_of_domain' if not domain['in_domain'] else 'reachability_rejected',
        'domain':{'in_domain':domain['in_domain'],'failure_reasons':domain['failure_reasons'],'failure_details':domain['failure_details']},
        'reachability':cert}


class Protocol(old.Protocol):
    __file__=__file__
    def __init__(self,method,extract=None):
        super().__init__(method,extract=extract)
        self.VERSION=VERSION+'_'+method
    def prompt(self,image_manifest,count,generation,prior=None):
        text=super().prompt(image_manifest,count,generation,prior)
        text=text.replace('"prompt_version":"'+old.VERSION+'"','"prompt_version":"'+VERSION+'"')
        return text+'\n\nFINAL2_ACCOUNTING\nEach returned selector consumes one proposal slot, including invalids and duplicates. Pre-admission algorithm draws are separately counted. Missing API output is not six generated candidates. No repair or replacement of a sealed slot. Timeout is inconclusive.'
