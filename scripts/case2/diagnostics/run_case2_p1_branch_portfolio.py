"""One fresh P1 HOME->pre-grasp edge with bounded IK-branch visits; no task cycle."""
import argparse
import copy
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import signal
import sys
import time
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'src'))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from run_case2_nominal_cold_start import Journal, atomic_json, NOMINAL
from thesis.benchmarks.case2_branch_portfolio import PortfolioBudget, search_branches
from thesis.benchmarks.case2_cycle_candidate import validate, fingerprint
from thesis.benchmarks.case2_cycle_v2 import CycleEngine, CycleStop
from thesis.benchmarks.case2_cycle_general_pybullet import GeneralCycleSession
from thesis.benchmarks.case2_edge_budget import EdgeCycleBudget
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget
from thesis.benchmarks.case2_single_task_evaluator import CandidateBudget
from thesis.benchmarks.case2_timing_profile import load_timing_profile, validate_timing_profile


def run(directory):
    directory = Path(directory).resolve()
    if directory.exists() or not directory.is_relative_to(ROOT/'results/case2'):
        raise ValueError('New local run directory required')
    canonical, projected, domain = validate(json.loads(NOMINAL.read_text()))
    profile = validate_timing_profile(load_timing_profile())
    assert profile['validation_complete'] and domain['in_domain']
    directory.mkdir(parents=True)
    journal = Journal(directory)
    caps = MotionBudget(max_wall_time_s=120., max_samples=4096, max_segments=512,
                        max_ik_trials=156, max_trials_per_endpoint=26, max_cad_verifications=128)
    total = CandidateBudget(max_wall_time_s=120., max_samples=4096, max_segments=512,
                            max_ik_trials=156, max_cad_verifications=128)
    portfolio_budget = PortfolioBudget()
    manifest = {'schema':'case2_P1_branch_portfolio_diagnostic_v1', 'seed':7,
        'candidate_sha256':fingerprint(canonical), 'edge_budget':asdict(caps),
        'candidate_budget':asdict(total), 'portfolio_budget':asdict(portfolio_budget),
        'scope':'only HOME->pre_grasp P1; no grasp/release/inventory mutation',
        'fresh_IK':True, 'reference_proposals':None, 'checkpoint_restore':False,
        'budget_semantics':'120s shared from scene setup through IK/search/replay; reserve 18s/600 checks for replay',
        'input_sha256':{str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in
            (NOMINAL, Path(__file__), ROOT/'src/thesis/benchmarks/case2_branch_portfolio.py',
             ROOT/'src/thesis/benchmarks/case2_cycle_v2.py', ROOT/'src/thesis/benchmarks/case2_joint_detour.py',
             ROOT/'src/thesis/benchmarks/case2_cycle_general_pybullet.py')}}
    atomic_json(directory/'manifest.json', manifest)
    result = {'schema':manifest['schema'], 'variant':'case2_cycle_v2', 'manifest':manifest,
        'evaluation_status':'incomplete', 'queries':[], 'terminal_PLACE_witnesses':[],
        'release_contact_audits':[], 'active_operation':'P1:pre_grasp', 'makespan_s':None}
    ledger = EdgeCycleBudget(caps, total, edge=caps, stop_requested=journal.stopped,
                            heartbeat=lambda _: journal.write('heartbeat'))
    journal.ledger = ledger
    engine, backend = None, None
    started = time.perf_counter()
    ledger.begin('P1'); ledger.begin_edge('P1:pre_grasp')
    journal.write('start', manifest=manifest)
    old_signal = signal.getsignal(signal.SIGINT)
    signal.signal(signal.SIGINT, lambda *_: setattr(journal, 'interrupted', True))

    def read_guard(original):
        def read(path, *a, **kw):
            if path.resolve().is_relative_to(ROOT/'results'):
                journal.counts['archive_read_attempts'] += 1
                raise AssertionError('No archived joints/trajectories/checkpoints allowed')
            return original(path, *a, **kw)
        return read

    import pybullet as bullet
    original_ik = bullet.calculateInverseKinematics
    def native_ik(*a, **kw):
        journal.counts['native_IK_calls'] += 1
        return original_ik(*a, **kw)

    def progress(kind, **row):
        journal.write(kind, **row)
        print(json.dumps({'kind':kind, **row}, separators=(',',':')), flush=True)

    try:
        with patch.object(Path, 'read_text', read_guard(Path.read_text)), \
             patch.object(Path, 'read_bytes', read_guard(Path.read_bytes)), \
             patch.object(bullet, 'calculateInverseKinematics', native_ik), \
             GeneralCycleSession(projected, ledger, result) as backend:
            journal.counts['initial_state_calls'] += 1
            state = backend.initial_state()
            engine = CycleEngine(backend, state, ledger, profile['profile'], 7, journal.progress)
            journal.engine = engine
            for robot in ('UR5e','Fanuc'):
                engine.state = engine.sample(engine.state, robot, None, 'initial_HOME')['state']
            initial = copy.deepcopy(engine.state)
            journal.snapshot(engine, 'initial_verified_state')
            journal.counts['endpoint_calls'] += 1
            ik_started = time.perf_counter()
            candidates = backend.candidates(initial, 'Fanuc', 'P1', 'pre_grasp', ledger)
            journal.counts['IK_rows'] = ledger.total['ik_trials']
            result['IK_wall_time_s'] = time.perf_counter()-ik_started
            journal.write('endpoint_IK_done', candidates=candidates, wall_time_s=result['IK_wall_time_s'])
            original_plan = backend.plan
            def attempt(candidate, visit_ledger, seed):
                journal.counts['path_search_calls'] += 1
                return original_plan(initial, 'Fanuc', 'P1', 'pre_grasp', candidate['joints_rad'],
                                     visit_ledger, seed=seed)
            portfolio = search_branches(candidates, initial['robots']['Fanuc']['joints_rad'],
                attempt, ledger, seed=7, budget=portfolio_budget, progress=progress)
            result['portfolio'] = portfolio
            atomic_json(directory/'search.json', portfolio)
            if portfolio['status'] != 'pass':
                raise CycleStop(portfolio['reason'])
            selected = candidates[portfolio['selected_branch_rank']-1]
            # Only this newly searched live plan is replayed, through all normal checks.
            backend.plan = lambda *a, **kw: portfolio['selected_plan']
            replay_started = time.perf_counter()
            try:
                engine.connect('Fanuc','P1','pre_grasp',selected['joints_rad'])
            finally:
                backend.plan = original_plan
                result['replay_wall_time_s'] = time.perf_counter()-replay_started
            assert engine.state['inventory'] == initial['inventory'] and not engine.events and not engine.commits
            assert engine.state['robots']['UR5e'] == initial['robots']['UR5e']
            assert engine.state['parts'] == initial['parts']
            result.update(evaluation_status='pass', edge_duration_s=engine.state['time_s'])
            journal.snapshot(engine, 'edge_replay_pass')
    except CycleStop as exc:
        result.update(evaluation_status=exc.status, reason=str(exc))
    except Exception as exc:
        result.update(evaluation_status='integration_error', error={'type':type(exc).__name__,'message':str(exc)})
    finally:
        signal.signal(signal.SIGINT, old_signal)
        result['physical_wall_time_s'] = time.perf_counter()-started
        result['computation'] = ledger.report()
        result['cold_start_counts'] = journal.counts
        result['budget_stops'] = ledger.exhaustions
        if engine:
            result.update(state=engine.state, connections=engine.connections, events=engine.events,
                          inventory_transitions=engine.commits)
        if backend:
            result['CAD'] = backend.resolver.stats()
        ledger.close_edge()
        result['edge_costs'] = ledger.edge_rows()
        atomic_json(directory/'result.json', result)
        summary = {k:v for k,v in result.items() if k not in
                   ('queries','portfolio','connections','state','terminal_PLACE_witnesses','release_contact_audits')}
        if 'portfolio' in result:
            summary['portfolio'] = {k:v for k,v in result['portfolio'].items() if k not in ('branches','visits','selected_plan')}
            summary['visits'] = [{k:v for k,v in r.items() if k != 'plan'} for r in result['portfolio']['visits']]
        atomic_json(directory/'summary.json', summary)
        journal.write('finished', status=result['evaluation_status'], reason=result.get('reason'))
        print(json.dumps(summary, indent=2), flush=True)
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--directory', type=Path,
        default=ROOT/'results/case2/cold_start/P1_branch_portfolio_seed7_budget120')
    run(parser.parse_args().directory)
