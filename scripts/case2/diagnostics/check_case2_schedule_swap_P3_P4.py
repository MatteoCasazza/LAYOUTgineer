"""Schedule sensitivity only: swap P3/P4, then check P2-retreat->P4-pre-grasp."""
import argparse
import copy
from dataclasses import asdict
import json
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'src'))

from thesis.benchmarks.case2_candidate import parse_case2_candidate
from thesis.benchmarks.case2_domain import validate_case2_candidate, load_case2_domain_definition
from thesis.benchmarks.case2_cycle_v2 import CycleBudget, CycleEngine, CycleStop, VARIANT
from thesis.benchmarks.case2_cycle_v2_pybullet import PyBulletCycleSession
from thesis.benchmarks.case2_fanuc_proxy_pybullet import digest
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget, measured_issues
from thesis.benchmarks.case2_single_task_evaluator import CandidateBudget
from check_case2_p2_release_retreat_next import load as validate_parent
from check_case2_cycle_v2_p2_suffix import state_hash

SOURCE = ROOT/'results/case2/cycle_v2/p2_release_retreat_P3_pregrasp_seed7.json'
SOURCE_SHA256 = '1871e0ac452e3057dd7aa61423ad5fcf8a67ddd191bf5cfb3a003633f09fb1a7'
DIAGNOSTIC = 'case2_cycle_v2_schedule_P4_before_P3_diagnostic_v1'


def swap_candidate(original, definition=None):
    definition = definition or load_case2_domain_definition()
    if original['schedule']['batches'] != [[f'P{i}'] for i in range(1, 8)]:
        raise ValueError('Expected original singleton P1..P7 order')
    result = copy.deepcopy(original)
    result['schedule']['batches'][2:4] = [['P4'], ['P3']]
    validation = validate_case2_candidate(result, definition)
    if not validation['validation_complete'] or validation['in_domain'] is not True:
        raise ValueError('Swapped candidate failed domain/DAG: '+str(validation['failure_details']))
    positions = {batch[0]: i for i, batch in enumerate(result['schedule']['batches'])}
    dag = [{'predecessor': parent, 'task': task,
            'satisfied': parent == 'P0' or positions[parent] < positions[task]}
           for task, parents in definition.predecessors for parent in parents]
    if not all(row['satisfied'] for row in dag):
        raise ValueError('DAG precedence failed')
    unchanged = copy.deepcopy(result)
    unchanged['schedule']['batches'] = copy.deepcopy(original['schedule']['batches'])
    if unchanged != original:
        raise ValueError('Change outside P3/P4 order')
    return result, validation, dag


def load(checkpoint_field='P2_commit_state'):
    validate_parent()  # Existing P1/P2 provenance chain only; never the failed P3 run.
    if digest(SOURCE) != SOURCE_SHA256:
        raise ValueError('Verified post-P2 report hash changed')
    source = json.loads(SOURCE.read_text(encoding='utf-8'))
    protected = {**source['input_sha256'], **source['implementation_sha256'], str(SOURCE): SOURCE_SHA256}
    if any(digest(ROOT/key) != sha for key, sha in protected.items()):
        raise ValueError('Protected input or checkpoint implementation changed')
    if checkpoint_field not in ('P2_commit_state', 'state'):
        raise ValueError('Only explicit verified post-P2 checkpoints are allowed')
    initial = copy.deepcopy(source[checkpoint_field])
    committed = source['P2_commit_state']
    if (source['status'] != 'pass_partial_diagnostic' or not source['P2_completed']
        or not source['protected_inputs_unchanged']
        or initial['parts'] != committed['parts'] or initial['inventory'] != committed['inventory']
        or initial['parts']['P3']['phase'] != 'source' or initial['parts']['P3']['attachment'] is not None
        or initial['inventory']['P3'] != 'source' or initial['inventory']['P4'] != 'source'
        or initial['robots']['Fanuc'] != committed['robots']['Fanuc']
        or initial['robots']['Fanuc']['stage'] != 'retreat_place'
        or any(arm['holding'] is not None or arm['tool_closed'] for arm in initial['robots'].values())):
        raise ValueError('Verified post-P2 empty-robot/source-P3 state required')
    if checkpoint_field == 'P2_commit_state':
        if (len(source['inventory_transitions']) != 1 or source['inventory_transitions'][0]['state'] != initial
            or initial['robots']['UR5e'] != source['initial_state']['robots']['UR5e']):
            raise ValueError('P2 commit state provenance mismatch')
    else:
        if source['connections'][-1]['task'] != 'P3' or source['connections'][-1]['status'] != 'pass':
            raise ValueError('Final state not verified')
    candidate, domain, dag = swap_candidate(source['candidate'])
    protected.update(domain['input_sha256'])
    return source, initial, candidate, domain, dag, protected


class TransitionSession(PyBulletCycleSession):
    def __init__(self, candidate, ledger, initial, report):
        super().__init__(candidate, ledger)
        self.initial, self.report, self.mode = copy.deepcopy(initial), report, 'executed'

    def plan(self, *args, **kwargs):
        self.mode = 'search_probe'
        try: return super().plan(*args, **kwargs)
        finally: self.mode = 'executed'

    def check(self, state, robot, task, phase, contact=False):
        if (state['robots']['UR5e'] != self.initial['robots']['UR5e']
            or state['parts'] != self.initial['parts'] or state['inventory'] != self.initial['inventory']
            or state['robots']['Fanuc']['holding'] is not None or state['robots']['Fanuc']['tool_closed']):
            raise CycleStop('unexpected_wait_piece_inventory_or_tool_change', 'incomplete')
        began = time.perf_counter()
        row = super().check(state, robot, task, phase, contact)
        self.report['queries'].append({'index': len(self.report['queries']), 'mode': self.mode,
            'phase': phase, 'status': row['status'], 'state': copy.deepcopy(row['state']),
            'snapshot': copy.deepcopy(row['snapshot']), 'robot_readbacks': row['robot_readbacks'],
            'waiting_robot': row['waiting_robot'], 'part_readbacks': row['part_readbacks'],
            'measured_collisions': measured_issues(row['snapshot']), 'wall_time_s': time.perf_counter()-began})
        return row


def run(output, checkpoint_field='P2_commit_state'):
    output = Path(output).resolve()
    if output.exists() or not output.is_relative_to(ROOT/'results') or subprocess.run(
            ['git', 'check-ignore', '-q', str(output)], cwd=ROOT).returncode:
        raise ValueError('Choose a fresh ignored output')
    source, initial, candidate, domain, dag, protected = load(checkpoint_field)
    ledger = CycleBudget(MotionBudget(max_wall_time_s=20., max_samples=2048, max_segments=128),
        CandidateBudget(max_wall_time_s=30., max_samples=4096, max_segments=256, max_ik_trials=52,
                        max_cad_verifications=1))
    report = {'schema': 'case2_schedule_swap_transition_diagnostic_v1', 'variant': VARIANT,
        'diagnostic_variant': DIAGNOSTIC, 'seed': 7,
        'scope': 'Schedule sensitivity only; one Fanuc P2-retreat to P4-pre-grasp edge, no P4 grasp',
        'checkpoint': {'path': str(SOURCE), 'sha256': SOURCE_SHA256, 'field': checkpoint_field,
            'state_sha256': state_hash(initial), 'failed_P3_state_used': False},
        'candidate': candidate, 'candidate_sha256': parse_case2_candidate(candidate).sha256,
        'original_candidate_sha256': parse_case2_candidate(source['candidate']).sha256,
        'domain': domain, 'DAG': dag, 'original_order': source['candidate']['schedule']['batches'],
        'only_change': 'Swap singleton P3 and P4; layout/allocation and all other task positions unchanged',
        'execution_contract': 'sequential_persistent_v2', 'optimizer_comparison': False,
        'input_sha256': protected,
        'implementation_sha256': {'scripts/case2/diagnostics/check_case2_schedule_swap_P3_P4.py': digest(__file__)},
        'budget': {'edge': asdict(ledger.task), 'total': asdict(ledger.candidate),
            'planner': {'seed': 7, 'max_nodes': 64, 'max_proposals': 256, 'sampling_step_rad': .025}},
        'initial_state': initial, 'queries': [], 'prefix_replayed': False,
        'P4_completed': False, 'inventory_transitions': [], 'cycle_complete': False, 'makespan_s': None,
        'HOME_search_executed': False}
    print(DIAGNOSTIC+' DAG PASS order='+str(candidate['schedule']['batches'])+
        ' checkpoint='+checkpoint_field+' budget='+str(report['budget']), flush=True)
    engine = None
    try:
        with TransitionSession(candidate, ledger, initial, report) as backend:
            report['homes'] = copy.deepcopy(backend.homes)
            restored = backend.apply(copy.deepcopy(initial))
            if restored != initial: raise ValueError('Checkpoint restoration changed recorded state')
            engine = CycleEngine(backend, restored, ledger, source['timing_profile']['profile'], seed=7,
                                 progress=lambda message: print(message, flush=True))
            engine.state = engine.sample(engine.state, 'Fanuc', 'P4', 'motion')['state']
            ledger.begin('P2_retreat_to_P4_pre_grasp')
            options = backend.candidates(engine.state, 'Fanuc', 'P4', 'pre_grasp', ledger)
            report['endpoint_candidates'] = options
            if not options: raise CycleStop('P4_pre_grasp_no_IK', 'ik_not_found')
            report['selected_branch'] = options[0]
            engine.connect('Fanuc', 'P4', 'pre_grasp', options[0]['joints_rad'])
            report.update(status='pass_transition_only', stop='P4_pre_grasp_before_grasp')
    except CycleStop as exc:
        report.update(status=exc.status, reason=str(exc), stop='P2_retreat_to_P4_pre_grasp')
        if engine is not None and hasattr(engine, 'failure'): report['first_failure'] = engine.failure
    except Exception as exc:
        report.update(status='incomplete', reason=type(exc).__name__+': '+str(exc))
    finally:
        report.update(computation=ledger.report(), state=copy.deepcopy(engine.state if engine else initial))
        if engine is not None:
            report.update(connections=engine.connections, events=engine.events,
                transition_simulated_duration_s=engine.state['time_s']-initial['time_s'])
    if report.get('status') == 'pass_transition_only' and report['computation']['wall_time_s'] >= ledger.candidate.max_wall_time_s:
        report.update(status='path_search_exhausted', reason='candidate_wall_budget_including_cleanup')
    report['first_rejected_query'] = next((q for q in report['queries'] if q['status'] != 'pass'), None)
    report['protected_inputs_unchanged'] = all(digest(ROOT/key) == sha for key, sha in protected.items())
    if not report['protected_inputs_unchanged']: raise RuntimeError('Protected input changed')
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, separators=(',', ':'), allow_nan=False)+'\n', encoding='utf-8')
    print(json.dumps({'status': report['status'], 'reason': report.get('reason'), 'stop': report.get('stop'),
        'checkpoint_field': checkpoint_field, 'cost': report['computation'], 'output': str(output)}, indent=2), flush=True)
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=ROOT/'results/case2/cycle_v2/schedule_P4_before_P3_transition_seed7.json')
    parser.add_argument('--checkpoint-field', choices=('P2_commit_state', 'state'), default='P2_commit_state')
    args = parser.parse_args()
    run(args.output, args.checkpoint_field)
