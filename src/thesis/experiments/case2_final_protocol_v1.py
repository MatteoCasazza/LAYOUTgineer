"""Final Case2 protocol: common evaluator, full-domain proposals, own feedback."""
import copy
import hashlib
import json
import random
from thesis.experiments import case2_layout_sampling_v2 as sampling
from thesis.experiments import case2_vlm_feedback_v3 as compact
from thesis.experiments import case2_vlm_iterative_v2 as previous

VERSION = 'case2_final_campaign_v1'
METHODS = ('random', 'ga', 'base', 'rcp')
GENERATIONS = 5
BATCH_SIZE = 6
SEED = 7


def selector_for(candidate):
    registry = previous.legacy.selector.catalog()
    record = next(r for r in registry['records'] if r['schedule'] == candidate['schedule'])
    return {'layout': copy.deepcopy(candidate['layout']), 'order_id': record['order_id']}


def algorithm_proposal(method, generation, index, parents, definition):
    """One draw per slot, including invalid layouts. No rejection/resampling."""
    if method not in ('random', 'ga'):
        raise ValueError('algorithm_method')
    slot = generation * BATCH_SIZE + index
    if method == 'random' or generation == 0:
        genes, candidate = sampling.propose(SEED, slot, definition)
        selected = selector_for(candidate)
        return selected, {'method': method, 'slot': slot, 'seed': SEED,
                          'genes': genes, 'order_id': selected['order_id'], 'parents': [],
                          'operator': sampling.VERSION, 'raw_draws': 1, 'repairs': 0}
    if len(parents) != BATCH_SIZE:
        raise ValueError('ga_requires_own_sealed_previous_population')
    rng = random.Random(int(hashlib.sha256(f'{VERSION}:ga:{SEED+generation}:{index}'.encode()).hexdigest(), 16))
    complete = [p for p in parents if previous.legacy.eligible(p['result'])]
    pool = complete or parents
    def choose():
        if not complete:
            return rng.choice(pool)
        return min((rng.choice(pool), rng.choice(pool)), key=lambda p: (p['result']['J'], p['slot']))
    a, b = choose(), choose()
    mask = [rng.random() < .5 for _ in range(30)]
    genes = [a['genes'][j] if mask[j] else b['genes'][j] for j in range(30)]
    mutations = []
    for j in range(30):
        if rng.random() < 1/30:
            genes[j] = rng.random()
            mutations.append(j)
    order_id = rng.choice((a['order_id'], b['order_id']))
    order_mutation = rng.random() < .2
    registry = previous.legacy.selector.catalog()['records']
    if order_mutation:
        order_id = rng.choice(registry)['order_id']
    order = next(r['order'] for r in registry if r['order_id'] == order_id)
    selected = selector_for(sampling.decode(genes, order, definition))
    return selected, {'method': method, 'slot': slot, 'seed': SEED+generation,
        'genes': genes, 'order_id': order_id, 'parents': [a['slot'], b['slot']],
        'selection': 'complete_only_tournament_2' if complete else 'uniform_no_complete_no_invented_fitness',
        'crossover_mask': mask, 'mutation_indices': mutations, 'order_mutated': order_mutation,
        'raw_draws': 1, 'repairs': 0}


class Protocol(previous.Protocol):
    __file__ = __file__
    def __init__(self, method, source_root=None, extract=None):
        if method not in METHODS:
            raise ValueError('final_method')
        self.method = method
        self.VERSION = VERSION + '_' + method
        self.PROMPT_VERSION = VERSION
        self.source_root = source_root
        self.extract = extract

    def feedback(self, rows, top_k):
        method = 'rcp' if self.method == 'rcp' else 'base'
        enriched = []
        for row in rows:
            value = self.extract(row) if self.extract else copy.deepcopy(row)
            value.update(method=method, slot_id=f'{self.method}/g{row["generation"]}/s{row["index"]}')
            value.setdefault('layout', copy.deepcopy((row.get('selector') or {}).get('layout', {})))
            value.setdefault('order_id', (row.get('selector') or {}).get('order_id'))
            enriched.append(value)
        result = compact.feedback(enriched, method, compact.fingerprint(rows))
        result['source'] = 'own_immediately_previous_generation_only'
        result['schema'] = VERSION + '_feedback'
        result['interpretation'].update(reachability_rejected='Numerical certificate violates a necessary model condition; distinct from timeout and measured collision.', geometry_unresolved='Conservative geometry unresolved; no demonstrated physical rejection.', infrastructure_error='API or execution infrastructure failure; no physical feasibility conclusion.')
        for item, row in zip(result['outcomes'], rows):
            item.update(duplicate_of=row.get('duplicate_of'), cache_status=row.get('cache_status'), physics_executed=row.get('physics_executed'))
        return result

    def prompt(self, image_manifest, count, generation, prior=None):
        # Keep v4 scene geometry and the existing RCP block, without nominal poses.
        frozen = compact.Protocol('rcp' if self.method == 'rcp' else 'base', {'schema': compact.VERSION})
        original = frozen.prompt(image_manifest, count, 0)
        prefix, tail = original.split(self.MARKER, 1)
        first, context = prefix.split('\n', 1)
        first = first.replace('Generate batch 2:', f'Generate batch {generation}:')
        encoded, extra = context.split('\n\nCOMPACT_FEEDBACK_PROTOCOL_V3_JSON\n', 1)
        scene = json.loads(encoded)
        scene['prompt_version'] = VERSION
        # Replace only the fixed historical feedback policy; RCP is unchanged.
        policy_json, *rcp_tail = extra.split(previous.rcp.START, 1)
        policy = compact.policy()
        policy.update(history='own immediately previous generation only; no historical or other-method layouts')
        rules = json.loads(tail)
        rules.update(generation=generation, previous_generation=prior)
        rules['rules'] = [
            'Start without any supplied layout or feasible parent. Baseline identifies the reference only.',
            'Use only your own immediately previous generation. best=null until a verified complete cycle exists.',
            'Refine using observed task/waypoint/endpoint/collision evidence; missing evidence is absent.',
            'A colliding branch does not prove the whole layout infeasible. Timeout and exhausted search are inconclusive.',
            'Every candidate consumes a slot, including invalids and duplicates. No repair, replacement or trajectory reuse.'
        ]
        common = first+'\n'+json.dumps(scene, sort_keys=True, separators=(',', ':'))
        common += '\n\nFINAL_FEEDBACK_POLICY_JSON\n'+json.dumps(policy, sort_keys=True, separators=(',', ':'))
        if rcp_tail:
            common += previous.rcp.START + rcp_tail[0]
        return common+self.MARKER+json.dumps(rules, sort_keys=True, separators=(',', ':'))
