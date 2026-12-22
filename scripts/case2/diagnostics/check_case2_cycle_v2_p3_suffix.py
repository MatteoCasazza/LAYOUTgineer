"""Only P3 from verified persistent pre-grasp, using old branches as proposals."""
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

from thesis.benchmarks.case2_cycle_v2 import CycleBudget, CycleEngine, CycleStop, VARIANT
from thesis.benchmarks.case2_cycle_v2_pybullet import PyBulletCycleSession
from thesis.benchmarks.case2_fanuc_proxy_pybullet import digest
from thesis.benchmarks.case2_grasp_interfaces import link_transform
from thesis.benchmarks.case2_p3_timed_trace import validate_trace_source
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget, measured_issues
from thesis.benchmarks.case2_single_task_evaluator import CandidateBudget
from check_case2_p2_release_retreat_next import load as validate_parent
from check_case2_cycle_v2_p2_suffix import state_hash

SOURCE = ROOT/'results/case2/cycle_v2/p2_release_retreat_P3_pregrasp_seed7.json'
SOURCE_SHA256 = '1871e0ac452e3057dd7aa61423ad5fcf8a67ddd191bf5cfb3a003633f09fb1a7'
BRANCHES = ROOT/'results/case2/single_task_adapter/p3_return_HOME_report.json'
BRANCHES_SHA256 = '96fc520569f3e72eb3752d9b8eda53a7412b5b08ea0688877326040f9454cd63'
STAGES = ('grasp', 'retreat_pick', 'pre_place', 'place', 'retreat_place')


def load():
    _, _, _, _, _, _, _, profile = validate_parent()
    if digest(SOURCE) != SOURCE_SHA256 or digest(BRANCHES) != BRANCHES_SHA256:
        raise ValueError('P3 checkpoint or known branch report hash mismatch')
    source, known = (json.loads(path.read_text(encoding='utf-8')) for path in (SOURCE, BRANCHES))
    protected = {**source['input_sha256'], **source['implementation_sha256'],
                 str(SOURCE): SOURCE_SHA256, str(BRANCHES): BRANCHES_SHA256}
    if any(digest(ROOT/key) != sha for key, sha in protected.items()):
        raise ValueError('Checkpoint protected input or implementation changed')
    validate_trace_source(known)
    # Bind all provenance checked by the historical source validator into this
    # diagnostic too; old success and CAD cache are NOT execution evidence here.
    reference = known['checkpoint_reference']
    protected[reference['path']] = reference['sha256']
    evidence = known['response']['tasks']['P3']['evidence']
    protected.update(evidence['resume']['checked_input_sha256'])
    state = copy.deepcopy(source['state'])
    if (source['status'] != 'pass_partial_diagnostic' or not source['P2_completed']
        or source['stop_scope'] != 'next_pre_grasp_reached_before_grasp'
        or not source['protected_inputs_unchanged'] or source['timing_profile'] != profile
        or state['robots']['UR5e']['stage'] != 'pre_grasp' or state['robots']['UR5e']['holding'] is not None
        or state['robots']['UR5e']['tool_closed'] or state['parts']['P3']['phase'] != 'source'
        or state['robots']['Fanuc'] != source['P2_commit_state']['robots']['Fanuc']
        or state['parts']['P2']['release_contact_active']
        or state['inventory'] != {pid: 'installed_goal' if pid in ('P0', 'P1', 'P2') else 'source' for pid in state['parts']}
        or source['next_task'] != 'P3' or source['next_assignment']['robot'] != 'UR5e'):
        raise ValueError('Verified P3 pre-grasp persistent checkpoint required')
    edges = evidence['whole_task_selected_segments']
    proposals = {stage: copy.deepcopy(next(e['to_candidate'] for e in edges if e['to'] == stage)) for stage in STAGES}
    return source, state, proposals, evidence['selected_task'], protected, profile


class AuditedSession(PyBulletCycleSession):
    def __init__(self, candidate, ledger, initial, report):
        super().__init__(candidate, ledger)
        self.initial, self.report, self.mode, self.context = copy.deepcopy(initial), report, 'executed', 'checkpoint'

    def plan(self, *args, **kwargs):
        self.mode = 'search_probe'
        try: return super().plan(*args, **kwargs)
        finally: self.mode = 'executed'

    def check(self, state, robot, task, phase, contact=False):
        if state['robots']['Fanuc'] != self.initial['robots']['Fanuc']:
            raise CycleStop('waiting_Fanuc_changed_from_P2_retreat', 'incomplete')
        for pid in ('P0', 'P1', 'P2'):
            if state['parts'][pid] != self.initial['parts'][pid]:
                raise CycleStop('installed_piece_changed:'+pid, 'incomplete')
        if state['inventory'] != self.initial['inventory']:
            raise CycleStop('inventory_updated_before_P3_retreat_completion', 'incomplete')
        started = time.perf_counter()
        row = super().check(state, robot, task, phase, contact)
        self.report['queries'].append({'index': len(self.report['queries']), 'context': self.context,
            'mode': self.mode, 'phase': phase, 'status': row['status'],
            'snapshot': copy.deepcopy(row['snapshot']), 'state': copy.deepcopy(row['state']),
            'waiting_robot': row['waiting_robot'], 'robot_readbacks': row['robot_readbacks'],
            'part_readbacks': row['part_readbacks'], 'measured_collisions': measured_issues(row['snapshot']),
            'wall_time_s': time.perf_counter()-started})
        return row

    def proposal(self, state, stage, known):
        """Recheck limits and FK only; never treat old collision success as proof."""
        self.ledger.guard()
        q = known['joint_solution']
        if not self.api.in_limits(q, self.limits['UR5e']):
            raise CycleStop('known_P3_proposal_outside_limits:'+stage, 'ik_not_found')
        try:
            self.api.set_joints(self.robots['UR5e'], q)
            actual = link_transform(self.robots['UR5e']['body'], self.robots['UR5e']['tcp_link_index'])
            residual = self.api.pose_error(actual, self.tasks['P3']['waypoints'][stage]['world_transform'])
            valid = self.api.fk_valid(residual)
        finally:
            self.apply(copy.deepcopy(state))
        self.ledger.guard()
        if not valid:
            raise CycleStop('known_P3_proposal_FK_failed:'+stage, 'ik_not_found')
        return {'source': str(BRANCHES), 'source_sha256': BRANCHES_SHA256,
                'candidate': known, 'current_FK_residual': residual, 'within_limits': True,
                'previous_collision_result_reused': False, 'previous_CAD_cache_reused': False}


def run(output):
    output = Path(output).resolve()
    if output.exists() or not output.is_relative_to(ROOT/'results') or subprocess.run(
            ['git', 'check-ignore', '-q', str(output)], cwd=ROOT).returncode:
        raise ValueError('Choose a fresh ignored output')
    source, initial, proposals, known_task, protected, profile = load()
    ledger = CycleBudget(MotionBudget(max_wall_time_s=20., max_samples=2048, max_segments=128,
                                     max_cad_verifications=64),
        CandidateBudget(max_wall_time_s=90., max_samples=6000, max_segments=512, max_ik_trials=1,
                        max_cad_verifications=128))
    report = {'schema': 'case2_cycle_v2_P3_suffix_diagnostic_v1', 'variant': VARIANT, 'seed': 7,
        'scope': 'Only P3 grasp/retreat_pick/pre_place/place/release/retreat_place; stop before P4',
        'checkpoint': {'path': str(SOURCE), 'sha256': SOURCE_SHA256, 'state_sha256': state_hash(initial)},
        'known_branch_reference': {'path': str(BRANCHES), 'sha256': BRANCHES_SHA256, 'proposals_only': True},
        'candidate': source['candidate'], 'input_sha256': protected,
        'implementation_sha256': {'scripts/case2/diagnostics/check_case2_cycle_v2_p3_suffix.py': digest(__file__)},
        'budget': {'edge_and_following_event': asdict(ledger.task), 'diagnostic_total': asdict(ledger.candidate),
            'planner': {'seed': 7, 'max_nodes': 64, 'max_proposals': 256, 'max_joint_step_rad': .025}},
        'timing_profile': profile, 'initial_state': initial, 'queries': [], 'steps': [],
        'CAD_policy': 'Existing P3 carried fallback: P0/P1 zero-clear; P2 deny-only. Existing exact-goal release checks P0/P1/P2. No new exemption.',
        'prefix_replayed': False, 'HOME_search_executed': False, 'P4_started': False,
        'cycle_complete': False, 'makespan_s': None, 'cycle_time_s': None, 'P3_completed': False}
    engine, step = None, None
    print(VARIANT+' P3 ONLY seed=7 budget='+str(report['budget']), flush=True)
    try:
        with AuditedSession(source['candidate'], ledger, initial, report) as backend:
            if backend.tasks['P3'] != known_task:
                raise ValueError('Known P3 proposal task frames no longer match current scene')
            restored = backend.apply(copy.deepcopy(initial))
            if restored != initial: raise ValueError('Checkpoint restore changed state')
            engine = CycleEngine(backend, restored, ledger, profile['profile'], seed=7,
                                 progress=lambda message: print(message, flush=True))
            engine.state = engine.sample(engine.state, 'UR5e', 'P3', 'motion')['state']
            for stage in STAGES:
                ledger.begin('P3:'+stage)
                step = {'stage': stage, 'kind': 'edge', 'before': copy.deepcopy(engine.state),
                        'cost_before': ledger.report(), 'query_start': len(report['queries'])}
                report['steps'].append(step)
                backend.context = 'P3:'+stage
                print('P3 PROPOSE '+stage+' known branch='+str(proposals[stage].get('branch_index'))+
                      ' id='+str(proposals[stage].get('id')), flush=True)
                step['proposal'] = backend.proposal(engine.state, stage, proposals[stage])
                engine.connect('UR5e', 'P3', stage, proposals[stage]['joint_solution'])
                step.update(status='pass', after=copy.deepcopy(engine.state), cost_after=ledger.report(),
                            query_end=len(report['queries']))
                engine.emit('P3 EDGE PASS '+stage+' cost='+str(ledger.local))
                if stage in ('grasp', 'place'):
                    event = 'grasp' if stage == 'grasp' else 'release'
                    step = {'stage': stage, 'kind': event, 'before': copy.deepcopy(engine.state),
                            'cost_before': ledger.report(), 'query_start': len(report['queries'])}
                    report['steps'].append(step)
                    backend.context = 'P3:'+event+':dwell'
                    engine.emit('P3 EVENT '+event)
                    engine.event('P3', 'UR5e', event)
                    step.update(status='pass', after=copy.deepcopy(engine.state), cost_after=ledger.report(),
                                query_end=len(report['queries']))
            engine.commit_task('P3', 'UR5e')
            ledger.guard()
            report.update(status='pass_partial_diagnostic', P3_completed=True, stop='P3_retreat_complete_before_P4')
            if backend.p3_cad is not None: report['CAD'] = backend.p3_cad.stats()
            if backend.p3_fallback is not None: report['carried_CAD'] = backend.p3_fallback.stats()
    except CycleStop as exc:
        report.update(status=exc.status, reason=str(exc), stop='P3:'+str(step['stage'] if step else 'checkpoint'))
        if step is not None:
            step.update(status=exc.status, reason=str(exc), cost_after=ledger.report(), query_end=len(report['queries']))
        if engine is not None and hasattr(engine, 'failure'): report['first_failure'] = engine.failure
    except Exception as exc:
        report.update(status='incomplete', reason=type(exc).__name__+': '+str(exc))
    finally:
        if engine is not None:
            report.update(state=copy.deepcopy(engine.state), connections=engine.connections, events=engine.events,
                inventory_transitions=engine.commits, partial_duration_s=engine.state['time_s']-initial['time_s'])
        report['computation'] = ledger.report()
        # CAD evidence also survives a failed edge or deadline interruption.
        if engine is not None:
            if engine.backend.p3_cad is not None: report['CAD'] = engine.backend.p3_cad.stats()
            if engine.backend.p3_fallback is not None: report['carried_CAD'] = engine.backend.p3_fallback.stats()
    if report.get('status') == 'pass_partial_diagnostic' and report['computation']['wall_time_s'] >= ledger.candidate.max_wall_time_s:
        report.update(status='path_search_exhausted', reason='candidate_wall_budget_including_cleanup')
    report['first_rejected_query'] = next((q for q in report['queries'] if q['status'] != 'pass'), None)
    report['protected_inputs_unchanged'] = all(digest(ROOT/key) == sha for key, sha in protected.items())
    if not report['protected_inputs_unchanged']: raise RuntimeError('Protected input changed')
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, separators=(',', ':'), allow_nan=False)+'\n', encoding='utf-8')
    print(json.dumps({'status': report['status'], 'reason': report.get('reason'), 'stop': report.get('stop'),
        'cost': report['computation'], 'commits': [c['task'] for c in report.get('inventory_transitions', [])],
        'steps': [(s['stage'], s['kind'], s.get('status')) for s in report['steps']], 'output': str(output)}, indent=2), flush=True)
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=ROOT/'results/case2/cycle_v2/p3_from_verified_pregrasp_seed7.json')
    run(parser.parse_args().output)
