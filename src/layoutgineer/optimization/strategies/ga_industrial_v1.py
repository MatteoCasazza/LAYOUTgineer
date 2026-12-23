"""Case 1 evolutionary mechanics on the unchanged Case 2 genotype.

Pure operators: no decoder, simulator, filesystem or campaign imports.
The sole discrete extension is Case 2's existing order mutation (p=.2).
"""
import copy
import math
import random

from layoutgineer.optimization.genetic_search import _choose_parent, _make_child

VERSION = 'case2_ga_industrial_mechanics_v1'
SEED = 1707
POPULATION = 4
GENERATIONS = 20
UPPER = math.nextafter(1.0, 0.0)


def state_json(rng):
    version, internal, gaussian = rng.getstate()
    return [version, list(internal), gaussian]


def restore(state):
    rng = random.Random()
    rng.setstate((state[0], tuple(state[1]), state[2]))
    return rng


def selectable(row):
    value = row.get('J')
    return (row.get('category') == 'complete'
            and row.get('complete') is True
            and row.get('continuous_replay_PASS') is True
            and type(value) in (int, float) and math.isfinite(value))


class TraceRNG(random.Random):
    def __new__(cls, state):
        return super().__new__(cls)

    def __init__(self, state):
        super().__init__()
        self.setstate(restore(state).getstate())
        self.tournaments = []

    def sample(self, population, k, **kwargs):
        result = super().sample(population, k, **kwargs)
        self.tournaments.append(dict(pool=[p['slot_id'] for p in population],
                                     contestants=[p['slot_id'] for p in result], k=k))
        return result


class SearchSpace:
    def __init__(self, orders, trace):
        self.orders = tuple(orders)
        self.trace = trace

    def crossover(self, a, b, rng):
        self.trace['events'].append('crossover')
        self.trace['crossover'] = True
        child = copy.deepcopy(a)
        for j in range(7):
            k = 3*j
            if a['genes'][k:k+3] == b['genes'][k:k+3]:
                continue  # Case 1: identical resource consumes no alpha draw.
            alpha = rng.random()
            for d in (0, 1):
                child['genes'][k+d] = min(UPPER, alpha*a['genes'][k+d]
                                                + (1-alpha)*b['genes'][k+d])
            aa, bb = a['genes'][k+2], b['genes'][k+2]
            child['genes'][k+2] = (aa+(1-alpha)*((bb-aa+.5) % 1-.5)) % 1
        # Case 2 extension, performed inside crossover, before mutation.
        child['order_id'] = rng.choice([a['order_id'], b['order_id']])
        return child

    def mutate(self, candidate, rng, *, mutation_probability, mutation_fraction):
        self.trace['events'].append('mutation')
        child = copy.deepcopy(candidate)
        for j in range(7):
            if rng.random() >= mutation_probability:
                continue
            k = 3*j
            # Literal Case 1 draw order: yaw, x, y, then saturate XY.
            child['genes'][k+2] = (child['genes'][k+2]
                                   + rng.uniform(-mutation_fraction, mutation_fraction)) % 1
            for d in (0, 1):
                value = child['genes'][k+d] + rng.uniform(-mutation_fraction, mutation_fraction)
                child['genes'][k+d] = min(UPPER, max(0.0, value))
            self.trace['mutated_sources'].append(j+1)
        if rng.random() < .2:
            child['order_id'] = rng.choice(self.orders)
            self.trace['order_mutation_attempted'] = True
        return child


def propose(state, generation, slot, parents, orders, genotype_version):
    if not 0 <= generation < GENERATIONS or not 0 <= slot < POPULATION:
        raise ValueError('slot_outside_20x4')
    if not orders or len(set(orders)) != len(orders):
        raise ValueError('nonempty_unique_order_catalog_required')
    rng = TraceRNG(state)
    trace = dict(version=VERSION, crossover=False, events=[], mutated_sources=[],
                 order_mutation_attempted=False, elitism=False, parents=[])
    if generation == 0:
        if parents:
            raise ValueError('fresh_initial_population_required')
        raw = dict(version=genotype_version, genes=[rng.random() for _ in range(21)],
                   order_id=rng.choice(orders))
        trace['events'] = ['initial_sampling']
        trace['valid_objectives'] = 0
    else:
        if len(parents) != POPULATION or any(p['generation'] != generation-1 for p in parents):
            raise ValueError('exact_previous_generation_required')
        population = []
        for row in parents:
            candidate = row['genotype']
            validate(candidate, orders, genotype_version)
            population.append(dict(slot_id=row['slot_id'], candidate=candidate,
                                   objective=row['J'] if selectable(row) else None))
        trace['valid_objectives'] = sum(p['objective'] is not None for p in population)

        class Problem:
            search_space = SearchSpace(orders, trace)

        # Reuse Case 1 _make_child itself, including its conditional second
        # parent draw and fallback. Record winners without additional draws.
        class Parent(dict):
            def __getitem__(self, key):
                if key == 'candidate':
                    trace['parents'].append(dict.__getitem__(self, 'slot_id'))
                return dict.__getitem__(self, key)

        raw = _make_child(Problem(), [Parent(p) for p in population], rng,
                          tournament_size=3, mutation_probability=.3, mutation_fraction=.1)
    validate(raw, orders, genotype_version)
    trace['tournaments'] = rng.tournaments
    return dict(raw_id=f'ga/g{generation}/s{slot}', method='ga', generation=generation,
                target_slot=slot, genotype=raw, operator_trace=trace), state_json(rng)


def validate(raw, orders, version):
    if set(raw) != {'version', 'genes', 'order_id'} or raw['version'] != version:
        raise ValueError('genotype_schema')
    if len(raw['genes']) != 21 or any(type(v) not in (int, float) or not math.isfinite(v)
                                     or not 0 <= v < 1 for v in raw['genes']):
        raise ValueError('21_finite_half_open_genes_required')
    if raw['order_id'] not in orders:
        raise ValueError('unknown_order')
