"""Continue only P2 from the hash-bound verified v2 P1->P2 checkpoint."""
import argparse
import copy
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'src'))

from thesis.benchmarks.case2_cycle_v2 import CycleBudget, CycleEngine, CycleStop, VARIANT
from thesis.benchmarks.case2_cycle_v2_pybullet import PyBulletCycleSession
from thesis.benchmarks.case2_domain import validate_case2_candidate
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget, measured_issues
from thesis.benchmarks.case2_single_task_evaluator import CandidateBudget
from thesis.benchmarks.case2_timing_profile import load_timing_profile, validate_timing_profile
from thesis.benchmarks.case2_fanuc_proxy_pybullet import digest

PREFIX = ROOT/'results/case2/cycle_v2/p1_release_retreat_p2_pregrasp_verified.json'
PREFIX_SHA256 = 'b3584ebd61e1e5ab2ed8b3a157061abcca37145f576009b92aef8c6819121381'
STAGES = ('grasp', 'retreat_pick', 'pre_place', 'place', 'retreat_place')


def state_hash(state):
    return hashlib.sha256(json.dumps(state, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()).hexdigest()


def load_checkpoint(path=PREFIX, expected_sha256=PREFIX_SHA256):
    path = Path(path).resolve()
    if digest(path) != expected_sha256:
        raise ValueError('Verified prefix report SHA256 mismatch')
    source = json.loads(path.read_text(encoding='utf-8'))
    if (source['variant'] != VARIANT or source['status'] != 'pass_partial_diagnostic'
        or not source['protected_inputs_unchanged'] or source['cycle_complete']
        or source['makespan_s'] is not None or source['seed'] != 7):
        raise ValueError('Verified v2 partial checkpoint required')
    protected = {**source['input_sha256'], **source['implementation_sha256'], str(path): expected_sha256}
    if any(digest(ROOT/key) != sha for key, sha in protected.items()):
        raise ValueError('Prefix protected input or implementation hash mismatch')
    domain = validate_case2_candidate(source['candidate'])
    if not domain['validation_complete'] or domain['in_domain'] is not True:
        raise ValueError('Checkpoint candidate no longer valid')
    for key, sha in domain['input_sha256'].items():
        if protected.get(key) != sha:
            raise ValueError('Domain provenance mismatch:'+key)
    profile = validate_timing_profile(load_timing_profile())
    if not profile['validation_complete'] or profile != source['timing_profile']:
        raise ValueError('Timing profile changed')
    state = copy.deepcopy(source['state'])
    last = source['connections'][-1]
    commits = source['inventory_transitions']
    if (last['task'] != 'P2' or last['to'] != 'pre_grasp' or last['status'] != 'pass'
        or last['replay'][-1]['samples'][-1]['state']['robots']['Fanuc']['joints_rad'] != state['robots']['Fanuc']['joints_rad']
        or state['robots']['Fanuc']['stage'] != 'pre_grasp'
        or state['robots']['Fanuc']['tool_closed'] or state['robots']['Fanuc']['holding'] is not None
        or [c['task'] for c in commits] != ['P1']
        or state['inventory'] != {pid: 'installed_goal' if pid in ('P0', 'P1') else 'source' for pid in state['parts']}
        or state['parts']['P1']['phase'] != 'released' or state['parts']['P2']['phase'] != 'source'
        or state['parts']['P1']['release_contact_active']):
        raise ValueError('Incomplete or inconsistent P1->P2 checkpoint')
    if state['parts']['P1'] != commits[0]['state']['parts']['P1']:
        raise ValueError('Installed P1 changed after commit')
    if state['robots']['UR5e'] != source['initial_both_HOME']['robots']['UR5e']:
        raise ValueError('Waiting robot differs from verified prefix')
    return source, state, protected, profile


class AuditedSession(PyBulletCycleSession):
    """Record every real query, including search probes that do not advance time."""
    def __init__(self, candidate, ledger, checkpoint, report):
        super().__init__(candidate, ledger)
        self.checkpoint, self.report = copy.deepcopy(checkpoint), report
        self.query_context = 'checkpoint_validation'

    def check(self, state, robot, task, phase, contact=False):
        if (state['parts']['P1'] != self.checkpoint['parts']['P1']
            or state['robots']['UR5e'] != self.checkpoint['robots']['UR5e']):
            raise CycleStop('checkpoint_P1_or_waiting_UR5e_changed', 'incomplete')
        if state['inventory']['P2'] != 'source':
            raise CycleStop('P2_inventory_committed_before_verified_retreat', 'incomplete')
        started = time.perf_counter()
        row = super().check(state, robot, task, phase, contact)
        self.report['queries'].append({'index': len(self.report['queries']), 'context': self.query_context,
            'phase': phase, 'status': row['status'], 'wall_time_s': time.perf_counter()-started,
            'time_s': row['state']['time_s'], 'snapshot': row['snapshot'],
            'P2_state': copy.deepcopy(row['state']['parts']['P2']),
            'Fanuc_state': copy.deepcopy(row['state']['robots']['Fanuc']),
            'waiting_robot': row['waiting_robot'], 'robot_readbacks': row['robot_readbacks'],
            'part_readbacks': row['part_readbacks'], 'measured_collisions': measured_issues(row['snapshot']),
            'unresolved_causes': [i for i in row['snapshot']['collisions']['unexpected']
                                  if 'unresolved' in i.get('classification', '')],
            'P1_unchanged': row['state']['parts']['P1'] == self.checkpoint['parts']['P1']})
        return row


def run(output):
    output = Path(output).resolve()
    if output.exists() or not output.is_relative_to(ROOT/'results') or subprocess.run(
            ['git', 'check-ignore', '-q', str(output)], cwd=ROOT).returncode:
        raise ValueError('Choose a fresh ignored output')
    source, checkpoint, protected, profile = load_checkpoint()
    ledger = CycleBudget(MotionBudget(max_wall_time_s=20., max_samples=2048, max_segments=128),
                         CandidateBudget(max_wall_time_s=90., max_samples=6000, max_segments=512,
                                         max_ik_trials=156, max_cad_verifications=32))
    report = {'schema': 'case2_cycle_v2_P2_continuation_diagnostic_v1', 'variant': VARIANT,
        'scope': 'P2 grasp, retreat_pick, transfer to pre_place, exact release and retreat_place only',
        'candidate': source['candidate'], 'reference': source['reference'], 'seed': 7,
        'checkpoint': {'path': str(PREFIX), 'sha256': PREFIX_SHA256, 'state_sha256': state_hash(checkpoint),
            'restore': 'Explicit diagnostic import of verified final state; prefix NOT replayed',
            'prefix_time_s': checkpoint['time_s'], 'prefix_computation_not_charged': source['computation']},
        'input_sha256': protected, 'timing_profile': profile,
        'implementation_sha256': {'scripts/case2/diagnostics/check_case2_cycle_v2_p2_suffix.py': digest(__file__)},
        'budget': {'edge_or_event_scope': asdict(ledger.task), 'continuation_total': asdict(ledger.candidate),
            'planner_per_edge': {'seed': 7, 'max_nodes': 64, 'max_proposals': 256, 'sampling_step_rad': .025}},
        'prefix_replayed': False, 'HOME_search_executed': False, 'all_seven_tasks_searched': False,
        'cycle_complete': False, 'makespan_s': None, 'cycle_time_s': None,
        'queries': [], 'steps': [], 'initial_state': checkpoint}
    engine = None
    current = None
    print(VARIANT+' P2 CONTINUATION seed=7 budget='+str(report['budget']), flush=True)
    try:
        with AuditedSession(source['candidate'], ledger, checkpoint, report) as backend:
            if checkpoint['parts']['P1']['world_transform'] != backend.goals['P1']:
                raise ValueError('Checkpoint P1 not at exact goal')
            engine = CycleEngine(backend, backend.apply(copy.deepcopy(checkpoint)), ledger, profile['profile'],
                seed=7, progress=lambda message: print(message, flush=True))
            if engine.state != checkpoint:
                raise ValueError('Checkpoint import changed persistent state')
            engine.state = engine.sample(engine.state, 'Fanuc', 'P2', 'motion')['state']
            report['checkpoint_validation'] = copy.deepcopy(report['queries'][-1])
            for stage in STAGES:
                ledger.begin('P2:'+stage)
                current = {'stage': stage, 'kind': 'edge', 'before': copy.deepcopy(engine.state),
                    'cost_before': ledger.report(), 'query_start': len(report['queries'])}
                report['steps'].append(current)
                backend.query_context = 'P2:'+stage+':search_or_replay'
                engine.emit('P2 IK '+stage+' from persistent '+engine.state['robots']['Fanuc']['stage'])
                options = backend.candidates(engine.state, 'Fanuc', 'P2', stage, ledger)
                current['endpoint_candidates'] = copy.deepcopy(options)
                if not options:
                    raise CycleStop('no_IK_candidate:P2:'+stage, 'ik_not_found')
                # Diagnostic policy: nearest valid IK branch; stop on its first failed edge.
                # Other generated branches are recorded, never silently retried.
                selected = options[0]
                current['selected_branch'] = copy.deepcopy(selected)
                current['branch_policy'] = 'nearest_to_actual_joints_then_candidate_id; first_failed_edge_stops'
                engine.connect('Fanuc', 'P2', stage, selected['joints_rad'])
                current.update(status='pass', after=copy.deepcopy(engine.state), cost_after=ledger.report(),
                               query_end=len(report['queries']))
                engine.emit('P2 EDGE PASS '+stage+' cost='+str(ledger.local))
                if stage in ('grasp', 'place'):
                    event = 'grasp' if stage == 'grasp' else 'release'
                    # Event and its preceding edge share the same per-edge scope.
                    current = {'stage': stage, 'kind': event, 'before': copy.deepcopy(engine.state),
                        'cost_before': ledger.report(), 'query_start': len(report['queries'])}
                    report['steps'].append(current)
                    backend.query_context = 'P2:'+event+':dwell'
                    engine.emit('P2 EVENT '+event)
                    engine.event('P2', 'Fanuc', event)
                    current.update(status='pass', after=copy.deepcopy(engine.state), cost_after=ledger.report(),
                                   query_end=len(report['queries']))
            engine.commit_task('P2', 'Fanuc')
            report['status'] = 'pass_partial_diagnostic'
    except CycleStop as exc:
        report.update(status=exc.status, reason=str(exc))
        if current is not None:
            current.update(status=exc.status, reason=str(exc), cost_after=ledger.report(),
                           query_end=len(report['queries']))
        if engine is not None and hasattr(engine, 'failure'):
            report['first_failure'] = engine.failure
    except Exception as exc:
        report.update(status='incomplete', reason='diagnostic_integration_error',
                      error={'type': type(exc).__name__, 'message': str(exc)})
    finally:
        if engine is not None:
            report.update(state=engine.state, connections=engine.connections, events=engine.events,
                inventory_transitions=engine.commits,
                continuation_duration_s=engine.state['time_s']-checkpoint['time_s'])
        report['computation'] = ledger.report()
    if report.get('status') == 'pass_partial_diagnostic' and report['computation']['wall_time_s'] >= ledger.candidate.max_wall_time_s:
        report.update(status='path_search_exhausted', reason='continuation_wall_budget_including_cleanup')
    failed_queries = [q for q in report['queries'] if q['status'] != 'pass']
    report['first_rejected_query'] = failed_queries[0] if failed_queries else None
    report['collision_summary'] = {
        'rejected_queries': len(failed_queries),
        'measured_collision_queries': sum(bool(q['measured_collisions']) for q in failed_queries),
        'unresolved_queries': sum(bool(q['unresolved_causes']) for q in failed_queries)}
    report['protected_inputs_unchanged'] = all(digest(ROOT/key) == sha for key, sha in protected.items())
    if not report['protected_inputs_unchanged']:
        raise RuntimeError('Protected input changed')
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, separators=(',', ':'), allow_nan=False)+'\n', encoding='utf-8')
    print(json.dumps({'status': report['status'], 'reason': report.get('reason'), 'cost': report['computation'],
        'steps': [(s['stage'], s['kind'], s.get('status')) for s in report['steps']],
        'commits': [c['task'] for c in report.get('inventory_transitions', [])],
        'collisions': report['collision_summary'], 'output': str(output)}, indent=2), flush=True)
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=ROOT/'results/case2/cycle_v2/p2_from_verified_pregrasp_seed7.json')
    run(parser.parse_args().output)
