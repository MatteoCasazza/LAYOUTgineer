"""Offline operators and transactional runner. No physical/API evaluations."""
import copy
import json
import math
import random
import sys
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT/'src'), str(ROOT/'scripts/case2')]
from thesis.experiments import ga_industrial_case2_v1 as ga
import ga_industrial_fast_v1 as runner

ORDERS = ['o0', 'o1', 'o2']
GENOTYPE = 'offline_case2_triplets'
REAL_POPEN = subprocess.Popen


def parents(feasible):
    return [dict(slot_id=f'ga/g0/s{i}', generation=0,
                 genotype=dict(version=GENOTYPE, genes=[.1+.2*i]*21, order_id=ORDERS[i % 3]),
                 category='complete' if i < feasible else 'search_inconclusive',
                 complete=i < feasible, continuous_replay_PASS=i < feasible,
                 J=float(i+1) if i < feasible else None) for i in range(4)]


@pytest.fixture(autouse=True)
def no_api_or_physics(monkeypatch):
    # Import the reused library once; then make accidental external entry fatal.
    f = runner.legacy()
    def forbidden(*args, **kwargs):
        raise AssertionError('real API/physics forbidden in offline qualification')
    from google import genai
    monkeypatch.setattr(genai, 'Client', forbidden)
    monkeypatch.setattr(f.old.physical.engine, 'native', forbidden)
    monkeypatch.setattr(f.old, 'physical_once', forbidden)
    monkeypatch.setattr(runner.subprocess, 'Popen', forbidden)


@pytest.mark.parametrize('feasible', range(5))
def test_literal_selection_and_crossover(feasible):
    pool = parents(feasible)
    for seed in range(40):
        raw, state = ga.propose(ga.state_json(random.Random(seed)), 1, 0, pool, ORDERS, GENOTYPE)
        trace = raw['operator_trace']
        assert trace['valid_objectives'] == feasible
        assert trace['crossover'] == (feasible >= 2)
        assert len(trace['parents']) == (2 if feasible >= 2 else 1)
        assert trace['events'] == (['crossover', 'mutation'] if feasible >= 2 else ['mutation'])
        for tournament, selected in zip(trace['tournaments'], trace['parents']):
            assert len(set(tournament['contestants'])) == tournament['k']
            assert tournament['k'] == min(3, feasible or 4)
            expected_pool = [p['slot_id'] for p in pool if p['complete']] if feasible else [p['slot_id'] for p in pool]
            assert tournament['pool'] == expected_pool
            if feasible:
                assert selected == min(tournament['contestants'], key=lambda name: int(name[-1]))
            else:
                assert selected in tournament['contestants']
        assert state != ga.state_json(random.Random(seed))


def test_zero_feasible_fallback_is_literal_case1_rng():
    from thesis.optimization.genetic_search import _choose_parent
    for seed in range(30):
        state = ga.state_json(random.Random(seed))
        pool = parents(0)
        direct = ga.TraceRNG(state)
        winner = _choose_parent([dict(p, objective=None) for p in pool], direct, 3)
        # Copy/mutation follows the same first parent draw, including the
        # sample-then-choice fallback, not a direct choice over all individuals.
        raw, _ = ga.propose(state, 1, 0, pool, ORDERS, GENOTYPE)
        assert raw['operator_trace']['parents'] == [winner['slot_id']]
        assert raw['operator_trace']['tournaments'] == direct.tournaments


@pytest.mark.parametrize('change', [dict(category='search_inconclusive'), dict(continuous_replay_PASS=False),
                                  dict(complete=False), dict(J=None), dict(J=float('nan')),
                                  dict(J=float('inf')), dict(J=True)])
def test_only_terminal_finite_complete_is_selectable(change):
    row = parents(1)[0]
    assert ga.selectable(row)
    row.update(change)
    assert not ga.selectable(row)


def trace():
    return dict(events=[], mutated_sources=[], crossover=False, order_mutation_attempted=False)


def test_identical_resources_skip_alpha_draws():
    class RNG:
        def random(self):
            pytest.fail('no alpha draw for identical triplets')
        def choice(self, values):
            return values[0]
    raw = parents(1)[0]['genotype']
    assert ga.SearchSpace(ORDERS, trace()).crossover(raw, raw, RNG()) == raw


def test_all_crossovers_precede_mutation_and_yaw_is_circular():
    state = ga.state_json(random.Random(19))
    pool = parents(4)
    pool[0]['genotype']['genes'][2] = .99
    pool[1]['genotype']['genes'][2] = .01
    raw, _ = ga.propose(state, 1, 0, pool, ORDERS, GENOTYPE)
    assert raw['operator_trace']['events'] == ['crossover', 'mutation']
    class RNG:
        def random(self):
            return .5
        def choice(self, values):
            return values[0]
    out = ga.SearchSpace(ORDERS, trace()).crossover(pool[0]['genotype'], pool[1]['genotype'], RNG())
    assert min(out['genes'][2], 1-out['genes'][2]) < 1e-12
    assert out['genes'][0] == pytest.approx(.2)


@pytest.mark.parametrize('direction', [-1, 1])
def test_additive_clamping_half_open_edges_and_draw_order(direction):
    class RNG:
        def __init__(self):
            self.calls = []
        def random(self):
            self.calls.append('gate')
            return 0
        def uniform(self, a, b):
            self.calls.append('uniform')
            return direction*.1
        def choice(self, values):
            return values[0]
    genes = [0, ga.UPPER, .99]*7
    rng = RNG()
    out = ga.SearchSpace(ORDERS, trace()).mutate(
        dict(version=GENOTYPE, genes=genes, order_id='o0'), rng,
        mutation_probability=.3, mutation_fraction=.1)
    for k in range(0, 21, 3):
        assert out['genes'][k] == (0 if direction == -1 else .1)
        assert out['genes'][k+1] == (ga.UPPER if direction == 1 else ga.UPPER-.1)
        assert out['genes'][k+2] == pytest.approx((.99+direction*.1) % 1)
    assert rng.calls[:4] == ['gate', 'uniform', 'uniform', 'uniform']
    ga.validate(out, ORDERS, GENOTYPE)


def test_reference_case1_operator_order_on_normalized_resources():
    """Independent reference: Case1 arithmetic and draw order + order gene."""
    from thesis.optimization.genetic_search import _choose_parent
    for count in range(5):
        for seed in range(20):
            source = parents(count)
            state = ga.state_json(random.Random(seed))
            out, after = ga.propose(state, 1, 0, source, ORDERS, GENOTYPE)
            rng = random.Random(seed)
            pop = [dict(p, objective=p['J']) for p in source]
            a = _choose_parent(pop, rng, 3)
            expected = copy.deepcopy(a['genotype'])
            if count >= 2:
                b = _choose_parent(pop, rng, 3)
                for j in range(7):
                    k = 3*j
                    aa, bb = a['genotype']['genes'][k:k+3], b['genotype']['genes'][k:k+3]
                    if aa == bb:
                        continue
                    alpha = rng.random()
                    expected['genes'][k] = alpha*aa[0]+(1-alpha)*bb[0]
                    expected['genes'][k+1] = alpha*aa[1]+(1-alpha)*bb[1]
                    expected['genes'][k+2] = (aa[2]+(1-alpha)*((bb[2]-aa[2]+.5) % 1-.5)) % 1
                expected['order_id'] = rng.choice([a['genotype']['order_id'], b['genotype']['order_id']])
            for j in range(7):
                if rng.random() >= .3:
                    continue
                k = 3*j
                expected['genes'][k+2] = (expected['genes'][k+2]+rng.uniform(-.1, .1)) % 1
                for d in (0, 1):
                    expected['genes'][k+d] = min(ga.UPPER, max(0., expected['genes'][k+d]+rng.uniform(-.1, .1)))
            if rng.random() < .2:
                expected['order_id'] = rng.choice(ORDERS)
            assert expected == out['genotype']
            assert ga.state_json(rng) == after


class FakeBackend:
    """Saved deterministic outcomes, never a physical evaluator."""
    def __init__(self, admitted=True):
        self.admitted = admitted
        self.calls = []
        self.maintained = []
    def contract(self):
        return (dict(version=runner.store.RUN_VERSION, decoder_contract=dict(version=GENOTYPE),
                     code_sha256={}, technical_fake_only=True),
                dict(records=[dict(order_id=o) for o in ORDERS]))
    def validate(self, root, manifest):
        assert manifest['source_campaign'] is None and manifest['imported_results'] == 0
    def decode(self, root, attempt):
        return dict(admitted=self.admitted, category='construction_numeric_unresolved',
                    genotype=attempt['raw']['genotype'])
    def worker(self, root):
        backend = self
        class Worker:
            def evaluate(self, work, method, g, i):
                n = 4*g+i
                assert n not in backend.calls
                backend.calls.append(n)
                outcome = dict(category=('complete' if n % 3 == 0 else 'search_inconclusive'))
                runner.put(Path(work)/'physical_result.json', outcome)
                return outcome
            def close(self):
                pass
        return Worker()
    def materialize(self, root, attempt, encoded, result, history):
        n = attempt['n']
        category = result.get('category', encoded['category'])
        complete = category == 'complete'
        return dict(slot_id=runner.ident(n), method='ga', generation=n//4, index=n % 4,
                    genotype=attempt['raw']['genotype'], category=category,
                    complete=complete, continuous_replay_PASS=complete,
                    J=1.0 if complete else None, M=88.982300522 if complete else None,
                    A=1.286034758 if complete else None, reason=None)
    def maintain(self, root, record):
        self.maintained.append(record['n'])
    def verify(self, root, record):
        assert record['n'] in self.maintained


@pytest.fixture
def campaign(tmp_path):
    root = tmp_path/'new'
    backend = FakeBackend()
    runner.prepare(root, execute=True, backend=backend, technical=True,
                   capacity_policy=dict(retained_per_slot_bytes=0, reserve_bytes=0, active_candidate_bytes=0))
    return root, backend


def test_20x4_no_duplicates_finalize_export_and_no_history(campaign, tmp_path):
    root, backend = campaign
    out = runner.run(root, execute=True, backend=backend)
    assert out['consumed'] == out['sealed'] == 80
    assert len(backend.calls) == len(set(backend.calls)) == 80
    _, attempts, records = runner.read_state(root)
    assert [(a['raw']['generation'], a['raw']['target_slot']) for a in attempts] == [divmod(n, 4) for n in range(80)]
    assert out['category_counts'] == dict(complete=27, search_inconclusive=53)
    runner.run(root, execute=True, backend=backend)
    assert len(backend.calls) == 80
    assert runner.finalize(root, execute=True, backend=backend)['status'] == 'PASS'
    assert runner.status(root)['final_audit_verified']
    runner.export(root, tmp_path/'export', execute=True)
    assert (tmp_path/'export/slots_scientific.csv').read_text().count('\n') == 81
    assert runner.load(root/'manifest.json')['source_campaign'] is None


@pytest.mark.parametrize('stage', ['after_reservation', 'after_physical', 'after_record'])
def test_transaction_recovery_middle_generation_exact_same_rng(campaign, tmp_path, stage):
    root, backend = campaign
    runner.run(root, execute=True, backend=backend, through=0)
    def fail(point):
        if point == stage:
            raise InterruptedError(stage)
    with pytest.raises(InterruptedError):
        runner.run(root, execute=True, backend=backend, through=1, fault=fail)
    before = runner.load(runner.entry(root, 'attempts', 4))
    runner.recover(root, execute=True, backend=backend)
    runner.run(root, execute=True, backend=backend, through=19)
    assert runner.load(runner.entry(root, 'attempts', 4)) == before
    control = tmp_path/'control'
    b2 = FakeBackend()
    runner.prepare(control, execute=True, backend=b2, technical=True,
                   capacity_policy=dict(retained_per_slot_bytes=0, reserve_bytes=0, active_candidate_bytes=0))
    runner.run(control, execute=True, backend=b2)
    a1 = runner.read_state(root)[1]
    a2 = runner.read_state(control)[1]
    assert [a['raw'] for a in a1] == [a['raw'] for a in a2]
    assert [a['rng_after'] for a in a1] == [a['rng_after'] for a in a2]
    assert len(backend.calls) == len(set(backend.calls)) == 80


def test_partial_generation_resume_without_reseed(campaign):
    root, backend = campaign
    runner.run(root, execute=True, backend=backend, through=0)
    calls = 0
    def fail(stage):
        nonlocal calls
        if stage == 'after_record':
            calls += 1
            if calls == 2:
                raise InterruptedError()
    with pytest.raises(InterruptedError):
        runner.run(root, execute=True, backend=backend, through=1, fault=fail)
    assert runner.status(root)['sealed'] == 6
    runner.recover(root, execute=True, backend=backend)
    runner.run(root, execute=True, backend=backend, through=1)
    assert runner.status(root)['sealed'] == 8 and backend.calls == list(range(8))


def test_uncertain_dispatch_never_retried_and_explicit_censor(campaign):
    root, backend = campaign
    def fail(stage):
        if stage == 'after_dispatch_marker':
            raise RuntimeError('simulated native process loss')
    with pytest.raises(RuntimeError):
        runner.run(root, execute=True, backend=backend, fault=fail)
    with pytest.raises(ValueError, match='recover_or_review'):
        runner.run(root, execute=True, backend=backend)
    with pytest.raises(ValueError, match='requires_censor_no_retry'):
        runner.recover(root, execute=True, backend=backend)
    with pytest.raises(ValueError):
        runner.censor(root, n=0, reason='native loss', execute=True, backend=backend)
    runner.censor(root, n=0, reason='native loss, physical outcome unknown', execute=True,
                  acknowledge_unknown=True, backend=backend)
    runner.run(root, execute=True, through=19, backend=backend)
    assert backend.calls == list(range(1, 80))
    row = runner.read_state(root)[2][0]['row']
    assert row['category'] == 'infrastructure_error' and row['J'] is None
    assert runner.status(root)['consumed'] == 80
    assert runner.finalize(root, execute=True, backend=backend)['status'] == 'PASS'


def test_storage_pause_before_reservation_and_resumption(campaign, monkeypatch):
    root, backend = campaign
    original = runner.capacity
    monkeypatch.setattr(runner, 'capacity', lambda *a, **k: dict(pass_check=False))
    st = runner.run(root, execute=True, backend=backend)
    assert st['consumed'] == 0 and st['storage_pause']
    monkeypatch.setattr(runner, 'capacity', original)
    runner.run(root, execute=True, through=0, backend=backend)
    assert runner.status(root)['sealed'] == 4


def test_nonadmitted_slots_consume_budget_without_native_entry(campaign):
    root, backend = campaign
    backend.admitted = False
    st = runner.run(root, execute=True, backend=backend)
    assert st['category_counts'] == dict(construction_numeric_unresolved=80)
    assert backend.calls == []
    assert runner.finalize(root, execute=True, backend=backend)['status'] == 'PASS'


def test_technical_root_forbids_native_worker(campaign):
    with pytest.raises(ValueError, match='technical_root'):
        runner.physical_worker(campaign[0])
    with pytest.raises(ValueError, match='technical_backend'):
        runner.run(campaign[0], execute=True)


def test_final_PASS_invalidated_by_resealed_record_change(campaign):
    root, backend = campaign
    runner.run(root, execute=True, backend=backend)
    runner.finalize(root, execute=True, backend=backend)
    path = runner.entry(root, 'records', 0)
    r = runner.load(path)
    r['row']['reason'] = 'modified'
    runner.replace(path, r)
    with pytest.raises(ValueError, match='journal_commit_binding'):
        runner.status(root)


def test_original_root_not_needed_even_as_directory(campaign, monkeypatch):
    root, backend = campaign
    original = Path.open
    def guarded(path, *args, **kwargs):
        if 'wf20frg1' in path.parts or 'wf20p2r4_sc_v1' in path.parts:
            pytest.fail('historical root dependency')
        return original(path, *args, **kwargs)
    monkeypatch.setattr(Path, 'open', guarded)
    runner.run(root, execute=True, backend=backend)
    runner.finalize(root, execute=True, backend=backend)


def test_nesting_in_historical_campaign_refused(tmp_path):
    old = tmp_path/'old'
    old.mkdir()
    runner.put(old/'fast_manifest.json', dict(historical=True))
    with pytest.raises(ValueError, match='cannot_nest'):
        runner.safe_new_root(old/'nested')


def test_case1_real_run_proposals_reconstruct_without_evaluation():
    from thesis.benchmarks.industrial_kitting_task import build_industrial_kitting_benchmark_definition
    from thesis.benchmarks.industrial_kitting_search_space import IndustrialKittingSearchSpace
    from thesis.optimization.genetic_search import _make_child
    from types import SimpleNamespace
    data = json.loads((ROOT/'results/industrial_kitting/final_v1_ga_seed7_budget100.json').read_text())
    rng = random.Random(data['seed'])
    space = IndustrialKittingSearchSpace(build_industrial_kitting_benchmark_definition())
    problem = SimpleNamespace(search_space=space)
    rows = data['records']
    assert len(rows) == 100 and data['optimizer_config']['population_size'] == 10
    for row in rows[:10]:
        assert space.sample(rng) == row['candidate']
    for g in range(1, 10):
        pool = [dict(candidate=r['candidate'], objective=r['objective']) for r in rows if r['generation'] == g-1]
        for row in [r for r in rows if r['generation'] == g]:
            child = _make_child(problem, pool, rng, **{k: v for k, v in data['optimizer_config'].items()
                                                     if k != 'population_size'})
            assert child == row['candidate']


def test_real_scientific_contract_roundtrip_and_no_WF20_dependency(tmp_path, monkeypatch):
    original = Path.open
    def guarded(path, *args, **kwargs):
        if 'wf20frg1' in path.parts or 'wf20p2r4_sc_v1' in path.parts:
            pytest.fail('real scientific contract reads historical WF20 root')
        return original(path, *args, **kwargs)
    monkeypatch.setattr(Path, 'open', guarded)
    science = runner.Science()
    contract, catalog = science.contract()
    assert json.loads(runner.store.encode(contract)) == contract
    assert contract['budget_s'] == [120, 600, 1800] and len(catalog['records']) == 22
    assert contract['objective'] == dict(M0=88.982300522, A0=1.286034758, weights=[.5, .5], clamping=False)
    # A preparation-only fixture exercises the actual manifest builder and
    # runtime contract without any run/decoder/native dispatch.
    root = tmp_path/'prepare_only'
    runner.prepare(root, execute=True, backend=science)
    manifest = runner.load(root/'manifest.json')
    science.validate(root, manifest)
    assert runner.status(root)['consumed'] == 0


@pytest.mark.parametrize('stage', ['after_prepare', 'after_append', 'after_status'])
def test_journal_intent_recovers_exactly_once(campaign, monkeypatch, stage):
    root, backend = campaign
    original = runner.Journal
    def fault(point):
        if point == stage:
            raise InterruptedError('journal fault')
    class BrokenJournal(original):
        def __init__(self, directory):
            super().__init__(directory, fault=fault)
    monkeypatch.setattr(runner, 'Journal', BrokenJournal)
    with pytest.raises(InterruptedError):
        runner.run(root, execute=True, backend=backend, through=0)
    assert runner.status(root)['sealed'] == 1
    monkeypatch.setattr(runner, 'Journal', original)
    runner.recover(root, execute=True, backend=backend)
    runner.run(root, execute=True, backend=backend, through=0)
    assert backend.calls == [0, 1, 2, 3]
    events = [e for e in runner.journal_events(root) if e['kind'] == 'slot_committed']
    assert [e['n'] for e in events] == [0, 1, 2, 3]


def test_inflight_storage_pause_cannot_be_silently_retried(campaign):
    root, backend = campaign
    worker = backend.worker(root)
    def fail(work, *args):
        runner.put(Path(work)/'native_storage_pause.json', dict(operation='volumetric_write'))
        raise runner.store.StoragePause(dict(operation='volumetric_write'))
    worker.evaluate = fail
    backend.worker = lambda root: worker
    with pytest.raises(runner.store.StoragePause):
        runner.run(root, execute=True, backend=backend)
    assert runner.status(root)['uncertain_dispatch']
    assert runner.load(runner.workdir(root, 0)/'native_storage_pause.json')['operation'] == 'volumetric_write'
    with pytest.raises(ValueError, match='requires_censor_no_retry'):
        runner.recover(root, execute=True, backend=backend)


@pytest.mark.parametrize('category', ['construction_numeric_unresolved', 'geometry_unresolved',
    'search_inconclusive', 'reachability_rejected', 'input_invalid', 'measured_collision'])
def test_scientific_noncomplete_categories_never_collapsed(category):
    row = dict(category=category, complete=False, continuous_replay_PASS=False, J=None, M=None, A=None)
    runner.validate_row(row)
    assert row['category'] == category and not ga.selectable(row)
    row['J'] = 1000000
    with pytest.raises(ValueError, match='noncomplete_fitness'):
        runner.validate_row(row)


def test_actual_scientific_materialization_retention_recovery_without_physics(campaign):
    root, backend = campaign
    manifest = runner.load(root/'manifest.json')
    raw, _ = ga.propose(manifest['initial_rng'], 0, 0, [], ORDERS, GENOTYPE)
    attempt = dict(n=0, raw=raw)
    work, slot = runner.make_workspace(root, 0)
    runner.put(slot/'raw.json', raw)
    encoded = dict(genotype=raw['genotype'], genotype_sha256=runner.store.digest(raw['genotype']),
                   candidate=None, candidate_sha256=None, admitted=False,
                   category='construction_numeric_unresolved', reason='synthetic numerical boundary')
    runner.put(slot/'encoding.json', encoded)
    science = runner.Science()
    row = science.materialize(root, attempt, encoded, {}, [])
    assert row['category'] == 'construction_numeric_unresolved' and row['J'] is None
    assert row['controller_wall_s'] is None
    assert science.materialize(root, attempt, encoded, {}, []) == row
    assert len(runner.journal_events(work)) == 1
    record = dict(n=0, row=row, encoding=encoded, administrative=False)
    science.maintain(root, record)
    science.verify(root, record)
    assert runner.load(work/'retention_done.json')['checkpoint_objects'] == 0


@pytest.mark.parametrize('complete', [False, True])
def test_actual_FAST_retention_verification_of_synthetic_physical_reports(tmp_path, monkeypatch, complete):
    from test_wf20_maintenance_optimized_v1 import prepared
    root, slot, proof = prepared(tmp_path, complete)
    f = runner.legacy()
    # Library fixture uses method base; isolate only the slot-address adapter.
    # All report projection, replay/contact semantics and byte checks are real.
    monkeypatch.setattr(runner, 'workdir', lambda root, n: root)
    monkeypatch.setattr(runner, 'slotdir', lambda root, n: slot)
    monkeypatch.setattr(f.old, 'directory', lambda *args: slot)
    monkeypatch.setattr(f.old, 'proof', lambda *args: proof)
    row = {k: v for k, v in runner.load(slot/'summary.json').items() if k != 'artifacts'}
    record = dict(n=0, row=row, encoding=dict(admitted=False), administrative=False)
    science = runner.Science()
    science.maintain(root, record)
    science.verify(root, record)
    path = next(slot.glob('evaluation/0000_*/compact_000.json'))
    path.write_bytes(b'corrupt_fixture_report')
    with pytest.raises((ValueError, KeyError, json.JSONDecodeError)):
        science.verify(root, record)


def test_wrong_root_rejected_without_creating_even_lock(tmp_path):
    root = tmp_path/'foreign'
    root.mkdir()
    runner.put(root/'manifest.json', dict(version='historical_WF20'))
    before = {p.name: p.read_bytes() for p in root.iterdir()}
    for function in (runner.run, runner.recover, runner.finalize):
        with pytest.raises(ValueError, match='foreign_campaign'):
            function(root, execute=True)
    assert {p.name: p.read_bytes() for p in root.iterdir()} == before


def test_real_idle_worker_boots_and_exits_without_dispatch(tmp_path, monkeypatch):
    # This one test permits only spawning the idle worker. No request is sent
    # on its input pipe; the worker validates contracts, signals ready, then EOF.
    # Parent physical and API entry points remain blocked by the autouse guard.
    root = tmp_path/'idle_worker_only'
    runner.prepare(root, execute=True)
    monkeypatch.setattr(runner.subprocess, 'Popen', REAL_POPEN)
    worker = runner.NativeWorker(root)
    try:
        assert worker.proc.poll() is None
    finally:
        worker.close()
    assert worker.proc.returncode == 0
    assert not list((root/'attempts').glob('*.json'))
    assert not list(root.rglob('physical_started.json'))
    assert runner.status(root)['consumed'] == 0


@pytest.mark.parametrize('free,passed,projection_passed', [
    (12*runner.GIB-1, False, False), (12*runner.GIB, True, False),
    (16*runner.GIB, True, False), (92*runner.GIB, True, True)])
def test_incremental_capacity_exact_boundary_and_advisory_projection(tmp_path, monkeypatch,
                                                                    free, passed, projection_passed):
    from types import SimpleNamespace
    monkeypatch.setattr(runner.shutil, 'disk_usage', lambda p: SimpleNamespace(free=free))
    result = runner.capacity(tmp_path, 80)
    assert result['required_bytes'] == 12*runner.GIB == 12884901888
    assert result['projected_completion_bytes'] == 92*runner.GIB
    assert result['pass_check'] is passed
    assert result['projection_pass_check'] is projection_passed
    assert result['projection_is_advisory'] is True
    assert runner.capacity(tmp_path, 1)['required_bytes'] == 12*runner.GIB


def test_default_policy_runs_when_projection_does_not_fit(tmp_path, monkeypatch):
    from types import SimpleNamespace
    monkeypatch.setattr(runner.shutil, 'disk_usage', lambda p: SimpleNamespace(free=16*runner.GIB))
    root, backend = tmp_path/'incremental', FakeBackend()
    runner.prepare(root, execute=True, backend=backend, technical=True)
    assert runner.load(root/'manifest.json')['capacity_policy'] == runner.CAPACITY
    state = runner.run(root, execute=True, through=0, backend=backend)
    assert state['sealed'] == state['consumed'] == 4
    assert backend.calls == [0, 1, 2, 3]
    assert state['capacity']['pass_check'] and not state['capacity']['projection_pass_check']


def test_default_policy_low_space_consumes_no_slot_or_rng(tmp_path, monkeypatch):
    from types import SimpleNamespace
    monkeypatch.setattr(runner.shutil, 'disk_usage', lambda p: SimpleNamespace(free=12*runner.GIB-1))
    root, backend = tmp_path/'insufficient', FakeBackend()
    runner.prepare(root, execute=True, backend=backend, technical=True)
    initial = runner.load(root/'checkpoint.json')
    state = runner.run(root, execute=True, through=0, backend=backend)
    assert state['sealed'] == state['consumed'] == 0
    assert state['storage_pause']['stage'] == 'before_reservation_or_resume'
    assert not state['unknown_runs'] and state['halt'] is None
    assert backend.calls == [] and runner.load(root/'checkpoint.json') == initial


@pytest.mark.parametrize('drop_at', ['decode', 'worker_startup'])
def test_pre_dispatch_pause_resumes_identical_transaction(tmp_path, monkeypatch, drop_at):
    from types import SimpleNamespace
    available = [16*runner.GIB]
    monkeypatch.setattr(runner.shutil, 'disk_usage', lambda p: SimpleNamespace(free=available[0]))
    root, backend = tmp_path/'paused', FakeBackend()
    runner.prepare(root, execute=True, backend=backend, technical=True)
    original_decode, original_worker = backend.decode, backend.worker
    decode_calls = []
    def decode(r, attempt):
        decode_calls.append(attempt['n'])
        if drop_at == 'decode':
            available[0] = 12*runner.GIB-1
        return original_decode(r, attempt)
    def worker(r):
        if drop_at == 'worker_startup':
            available[0] = 12*runner.GIB-1
        return original_worker(r)
    backend.decode, backend.worker = decode, worker
    state = runner.run(root, execute=True, through=0, backend=backend)
    assert state['consumed'] == 1 and state['sealed'] == 0
    assert state['pending'] == ['ga/g0/s0'] and not state['uncertain_dispatch']
    assert state['halt'] is None and not state['unknown_runs']
    assert state['storage_pause']['stage'] == 'before_dispatch'
    assert not (runner.workdir(root, 0)/'dispatch.json').exists()
    assert backend.calls == []
    transaction = runner.load(runner.entry(root, 'attempts', 0))
    checkpoint = runner.load(root/'checkpoint.json')
    # Repeating while still short of space must leave the reservation untouched.
    runner.run(root, execute=True, through=0, backend=backend)
    assert runner.load(runner.entry(root, 'attempts', 0)) == transaction
    assert runner.load(root/'checkpoint.json') == checkpoint
    available[0] = 16*runner.GIB
    backend.worker = original_worker
    backend.decode = original_decode
    resumed = runner.run(root, execute=True, through=0, backend=backend)
    assert resumed['sealed'] == resumed['consumed'] == 4
    assert resumed['storage_pause'] is None
    assert backend.calls == [0, 1, 2, 3] and decode_calls == [0]
    assert runner.load(runner.entry(root, 'attempts', 0)) == transaction
    control, other = tmp_path/'control_incremental', FakeBackend()
    runner.prepare(control, execute=True, backend=other, technical=True)
    runner.run(control, execute=True, through=0, backend=other)
    _, a1, _ = runner.read_state(root)
    _, a2, _ = runner.read_state(control)
    assert [a['raw'] for a in a1] == [a['raw'] for a in a2]
    assert [a['rng_after'] for a in a1] == [a['rng_after'] for a in a2]


def test_production_reserve_cannot_be_lowered(tmp_path):
    with pytest.raises(ValueError, match='reserve_must_remain'):
        runner.prepare(tmp_path/'not_created', execute=True,
                       capacity_policy=dict(retained_per_slot_bytes=0,
                                            reserve_bytes=0, active_candidate_bytes=0))
    assert not (tmp_path/'not_created').exists()


def test_native_reserve_and_scientific_budgets_unchanged():
    policy = runner.store.Policy()
    assert policy.reserve_bytes == 8*runner.GIB and policy.evaluation_bytes == 4*runner.GIB
    with pytest.raises(runner.store.StoragePause):
        runner.store.Guard(ROOT, policy, free=lambda p: 12*runner.GIB-1).check('evaluation')
    assert runner.store.Guard(ROOT, policy, free=lambda p: 12*runner.GIB).check('evaluation')['pass_check']
    assert runner.CONFIG['seed'] == 1707 and runner.CONFIG['planning_seed'] == 7
    assert runner.CONFIG['edge_s'] == 120 and runner.CONFIG['task_s'] == 600
    assert runner.CONFIG['candidate_s'] == 1800 and runner.CONFIG['planned'] == 80
