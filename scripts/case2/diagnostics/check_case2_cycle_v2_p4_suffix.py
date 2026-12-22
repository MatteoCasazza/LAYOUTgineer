"""Only P4 from the verified swapped-schedule pre-grasp; no prefix or P3."""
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
from thesis.benchmarks.case2_candidate import parse_case2_candidate
from thesis.benchmarks.case2_part_pair_cad import PartPairCADResolver, PartPairCADWorker
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget, measured_issues
from thesis.benchmarks.case2_single_task_evaluator import CandidateBudget
from thesis.benchmarks.case2_target_release_contact import contact_geometry, compare_contacts, TargetReleaseLipRule
from check_case2_schedule_swap_P3_P4 import load as prior_checkpoint, DIAGNOSTIC
from check_case2_cycle_v2_p2_suffix import state_hash
from check_case2_p2_release_retreat_next import probe
from case2_part_pair_cad_worker import cad_inputs

SOURCE = ROOT/'results/case2/cycle_v2/schedule_P4_before_P3_transition_seed7.json'
SOURCE_SHA256 = '6abef589098d53f55ab6a6d1dfadf7840f9a65ae4294702ce5794d78f4dfbf27'
STAGES = ('grasp', 'retreat_pick', 'pre_place', 'place', 'retreat_place')


def load():
    parent, _, candidate, _, _, _ = prior_checkpoint('P2_commit_state')
    if digest(SOURCE) != SOURCE_SHA256:
        raise ValueError('Verified P4 pre-grasp report hash changed')
    source = json.loads(SOURCE.read_text(encoding='utf-8'))
    protected = {**source['input_sha256'], **source['implementation_sha256'], str(SOURCE): SOURCE_SHA256}
    if any(digest(ROOT/key) != sha for key, sha in protected.items()):
        raise ValueError('Prefix input or implementation hash changed')
    initial = copy.deepcopy(source['state'])
    if (source['status'] != 'pass_transition_only' or source['P4_completed']
        or source['candidate'] != candidate or source['candidate_sha256'] != parse_case2_candidate(candidate).sha256
        or source['diagnostic_variant'] != DIAGNOSTIC or not all(e['satisfied'] for e in source['DAG'])
        or initial['robots']['Fanuc']['stage'] != 'pre_grasp' or initial['robots']['Fanuc']['tool_closed']
        or initial['robots']['Fanuc']['holding'] is not None
        or initial['robots']['UR5e'] != source['initial_state']['robots']['UR5e']
        or initial['parts'] != source['initial_state']['parts']
        or initial['inventory'] != source['initial_state']['inventory']
        or initial['parts']['P3']['phase'] != 'source' or initial['inventory']['P4'] != 'source'):
        raise ValueError('Verified swapped-schedule P4 pre-grasp checkpoint required')
    _, cad_hashes = cad_inputs()
    protected.update(cad_hashes)
    return source, initial, protected, parent['timing_profile'], cad_hashes


class P4Session(PyBulletCycleSession):
    def __init__(self, candidate, ledger, initial, report, cad_hashes):
        super().__init__(candidate, ledger)
        self.initial, self.report = copy.deepcopy(initial), report
        self.mode, self.nominal_probe, self.release_audit = 'executed', None, None
        self.worker = PartPairCADWorker(expected_input_sha256=cad_hashes)
        self.resolver = PartPairCADResolver(self.worker, ledger)
        self.cad_workers.append(self.worker)

    def plan(self, *args, **kwargs):
        self.mode = 'search_probe'
        try: return super().plan(*args, **kwargs)
        finally: self.mode = 'executed'

    def guard_state(self, state):
        if state['robots']['UR5e'] != self.initial['robots']['UR5e']:
            raise CycleStop('waiting_UR5e_changed', 'incomplete')
        for pid, original in self.initial['parts'].items():
            if pid != 'P4' and state['parts'][pid] != original:
                raise CycleStop('fixed_piece_changed:'+pid, 'incomplete')
        if state['inventory'] != self.initial['inventory']:
            raise CycleStop('P4_inventory_changed_before_verified_retreat', 'incomplete')

    def tool_event(self, state, task, robot, event):
        if event == 'release':
            if (task != 'P4' or self.release_audit is None
                or not self.release_audit['same_intentional_contact']
                or self.release_audit['pre_event_state_sha256'] != state_hash(state)):
                raise CycleStop('P4_release_contact_not_qualified_for_current_state', 'contact_geometry_mismatch')
        result = super().tool_event(state, task, robot, event)
        if event == 'release':
            result['parts']['P4'].update(release_contact_target='P4', release_contact_active=True,
                                       release_contact_height=None)
        return result

    def check(self, state, robot, task, phase, contact=False):
        self.guard_state(state)
        began = time.perf_counter()
        # Keep all carried-part checks even at final PLACE. The existing gate
        # supplies the FK check below, without deferring any remaining pair.
        row = super().check(state, robot, task, 'motion' if phase == 'PLACE_gate' else phase, contact)
        raw = copy.deepcopy(row['snapshot'])
        snapshot = row['snapshot']
        part = row['state']['parts']['P4']
        if part['phase'] == 'carried':
            statics = {pid: item['world_transform'] for pid, item in row['state']['parts'].items()
                       if pid != 'P4' and item['phase'] != 'carried'}
            snapshot = self.resolver.apply(snapshot, moving_id='P4', phase='carried',
                                           attachment=part['attachment'], static_world=statics)
        if phase == 'PLACE_gate':
            gate = self.release.robot_gate(snapshot, type('Gate', (), {'task': self.tasks['P4'], 'api': self.api})())
            snapshot['PLACE_FK_residual'] = gate['PLACE_FK_residual']
            if not self.api.fk_valid(gate['PLACE_FK_residual']):
                snapshot['collisions']['unexpected'].append({'category': 'PLACE_FK', 'residual': gate['PLACE_FK_residual']})
                snapshot['collision_free'] = snapshot['collisions']['collision_free'] = False
        lip_probe = None
        if phase == 'grasp' and self.mode == 'executed':
            lip_probe = probe(self, row['state'], target='P4')
            if self.nominal_probe is None:
                self.nominal_probe = copy.deepcopy(lip_probe)
                self.report['nominal_grasp_contact'] = {'raw': self.nominal_probe,
                    'geometry': contact_geometry(lip_probe, self.tool, self.records['P4']['natural_flat_region_local_mm'],
                                                 self.proxy, target='P4')}
        if phase in ('release', 'initial_retreat'):
            if part.get('release_contact_target') != 'P4':
                raise CycleStop('P4_release_rule_target_not_verified', 'incomplete')
            lip_probe = probe(self, row['state'], target='P4')
            rule = TargetReleaseLipRule('P4', self.tool, self.records['P4']['natural_flat_region_local_mm'], self.proxy,
                active=part['release_contact_active'], previous_height=part.get('release_contact_height'))
            snapshot = rule.apply(snapshot, lip_probe, phase=phase, sample_index=len(self.report['queries']))
            part.update(release_contact_active=rule.active, release_contact_height=rule.previous_height)
            snapshot['release_contact_events'] = rule.events
        hits = measured_issues(snapshot)
        row.update(snapshot=snapshot, phase=phase, status='pass' if snapshot['collision_free'] else 'collision' if hits else 'unresolved')
        self.report['queries'].append({'index': len(self.report['queries']), 'mode': self.mode,
            'phase': phase, 'status': row['status'], 'state': copy.deepcopy(row['state']),
            'raw_snapshot': raw, 'snapshot': copy.deepcopy(snapshot), 'measured_collisions': hits,
            'waiting_robot': row['waiting_robot'], 'robot_readbacks': row['robot_readbacks'],
            'part_readbacks': row['part_readbacks'], 'lip_probe': lip_probe,
            'wall_time_s': time.perf_counter()-began})
        return row

    def audit_contact(self, state):
        """Speculative exact-release event on a state copy, restored explicitly.

        No executed event, inventory or trajectory advances. This uses the same
        bodies and full collision checks; it never swaps geometry or turns off
        contacts. Only the real event may arm the rule, after qualification.
        """
        if self.nominal_probe is None:
            raise CycleStop('P4_nominal_grasp_contact_missing', 'contact_geometry_mismatch')
        before = copy.deepcopy(state)
        self.ledger.charge('samples')
        began = time.perf_counter()
        try:
            trial = super().tool_event(copy.deepcopy(before), 'P4', 'Fanuc', 'release')
            row = super().check(trial, 'Fanuc', 'P4', 'release')
            released_probe = probe(self, row['state'], target='P4')
            audit = compare_contacts(self.nominal_probe, released_probe, self.tool,
                self.records['P4']['natural_flat_region_local_mm'], self.proxy, self.api.pose_error, target='P4')
            audit.update(pre_event_state_sha256=state_hash(before), raw_post_release_check=row,
                pre_release_transported_world_m=before['parts']['P4']['world_transform'],
                post_release_goal_world_m=self.goals['P4'],
                scope='Speculative exact-release event on state copy, no execution/inventory advancement',
                wall_time_s=time.perf_counter()-began)
            self.report['release_contact_audit'] = audit
            self.ledger.guard()
        finally:
            restored = self.apply(copy.deepcopy(before))
            if restored != before: raise ValueError('Release audit failed to restore exact incoming carried state')
        if not audit['same_intentional_contact']:
            raise CycleStop('P4_contact_geometry_differs_from_nominal_grasp', 'contact_geometry_mismatch')
        self.release_audit = audit
        return audit


def run(output):
    output = Path(output).resolve()
    if output.exists() or not output.is_relative_to(ROOT/'results') or subprocess.run(
            ['git', 'check-ignore', '-q', str(output)], cwd=ROOT).returncode:
        raise ValueError('Choose a fresh ignored output')
    source, initial, protected, profile, cad_hashes = load()
    ledger = CycleBudget(MotionBudget(max_wall_time_s=30., max_samples=2048, max_segments=128, max_cad_verifications=64),
        CandidateBudget(max_wall_time_s=90., max_samples=6000, max_segments=512, max_ik_trials=156, max_cad_verifications=128))
    report = {'schema': 'case2_cycle_v2_P4_suffix_diagnostic_v1', 'variant': VARIANT,
        'diagnostic_variant': DIAGNOSTIC, 'seed': 7, 'candidate': source['candidate'],
        'scope': 'Only P4 grasp through retreat/commit; stop before P3',
        'checkpoint': {'path': str(SOURCE), 'sha256': SOURCE_SHA256, 'state_sha256': state_hash(initial)},
        'input_sha256': protected, 'implementation_sha256': {relative: digest(ROOT/relative) for relative in (
            'scripts/case2/diagnostics/check_case2_cycle_v2_p4_suffix.py',
            'src/thesis/benchmarks/case2_part_pair_cad.py', 'scripts/case2/diagnostics/case2_part_pair_cad_worker.py',
            'src/thesis/benchmarks/case2_target_release_contact.py')},
        'timing_profile': profile, 'budget': {'edge_and_following_event': asdict(ledger.task),
            'diagnostic_total': asdict(ledger.candidate),
            'planner': {'seed': 7, 'max_nodes': 64, 'max_proposals': 256, 'sampling_step_rad': .025}},
        'initial_state': initial, 'steps': [], 'queries': [], 'prefix_replayed': False,
        'P3_started': False, 'P4_completed': False, 'cycle_complete': False, 'makespan_s': None,
        'HOME_search_executed': False}
    engine, backend, step = None, None, None
    print(VARIANT+' P4 ONLY '+DIAGNOSTIC+' seed=7 budget='+str(report['budget']), flush=True)
    try:
        with P4Session(source['candidate'], ledger, initial, report, cad_hashes) as backend:
            restored = backend.apply(copy.deepcopy(initial))
            if restored != initial: raise ValueError('P4 pre-grasp restoration changed state')
            engine = CycleEngine(backend, restored, ledger, profile['profile'], seed=7,
                                 progress=lambda message: print(message, flush=True))
            engine.state = engine.sample(engine.state, 'Fanuc', 'P4', 'motion')['state']
            pre_place = None
            for stage in STAGES:
                ledger.begin('P4:'+stage)
                step = {'stage': stage, 'kind': 'edge', 'before': copy.deepcopy(engine.state),
                        'cost_before': ledger.report(), 'query_start': len(report['queries'])}
                report['steps'].append(step)
                engine.emit('P4 PROPOSE '+stage+' from actual joints')
                if stage == 'retreat_place' and backend.tasks['P4']['waypoints'][stage]['world_transform'] == backend.tasks['P4']['waypoints']['pre_place']['world_transform']:
                    options = [copy.deepcopy(pre_place)]
                    step['proposal_source'] = 'Verified P4 pre_place branch, identical target TCP'
                else:
                    options = backend.candidates(engine.state, 'Fanuc', 'P4', stage, ledger)
                    step['proposal_source'] = 'Deterministic FK-valid IK, nearest actual joints then candidate ID'
                step['endpoint_candidates'] = options
                if not options: raise CycleStop('P4_no_IK:'+stage, 'ik_not_found')
                selected = options[0]
                step['selected_branch'] = copy.deepcopy(selected)
                engine.connect('Fanuc', 'P4', stage, selected['joints_rad'], direct_only=stage == 'retreat_place')
                if stage == 'pre_place': pre_place = copy.deepcopy(selected)
                step.update(status='pass', after=copy.deepcopy(engine.state), cost_after=ledger.report(), query_end=len(report['queries']))
                engine.emit('P4 EDGE PASS '+stage+' cost='+str(ledger.local))
                if stage == 'place':
                    step = {'stage': stage, 'kind': 'release_contact_audit', 'cost_before': ledger.report()}
                    report['steps'].append(step)
                    audit = backend.audit_contact(engine.state)
                    step.update(status='pass', cost_after=ledger.report())
                    engine.emit('P4 RELEASE CONTACT MATCH '+str(audit['relative_TCP_pose_error']))
                if stage in ('grasp', 'place'):
                    event = 'grasp' if stage == 'grasp' else 'release'
                    step = {'stage': stage, 'kind': event, 'before': copy.deepcopy(engine.state),
                            'cost_before': ledger.report(), 'query_start': len(report['queries'])}
                    report['steps'].append(step)
                    engine.emit('P4 EVENT '+event)
                    engine.event('P4', 'Fanuc', event)
                    step.update(status='pass', after=copy.deepcopy(engine.state), cost_after=ledger.report(), query_end=len(report['queries']))
            if engine.state['parts']['P4']['release_contact_active']:
                raise CycleStop('P4_lip_not_separated_after_retreat', 'incomplete')
            engine.commit_task('P4', 'Fanuc')
            ledger.guard()
            report.update(status='pass_partial_diagnostic', P4_completed=True, stop='P4_retreat_complete_before_P3')
    except CycleStop as exc:
        report.update(status=exc.status, reason=str(exc), stop='P4:'+str(step['stage'] if step else 'checkpoint'))
        if step is not None: step.update(status=exc.status, reason=str(exc), cost_after=ledger.report(), query_end=len(report['queries']))
        if engine is not None and hasattr(engine, 'failure'): report['first_failure'] = engine.failure
    except Exception as exc:
        report.update(status='incomplete', reason=type(exc).__name__+': '+str(exc))
    finally:
        if engine is not None:
            report.update(state=copy.deepcopy(engine.state), connections=engine.connections, events=engine.events,
                inventory_transitions=engine.commits, partial_duration_s=engine.state['time_s']-initial['time_s'])
        report['computation'] = ledger.report()
        if backend is not None: report.update(CAD=backend.resolver.stats(), CAD_ambiguities=backend.resolver.ambiguities)
    if report.get('status') == 'pass_partial_diagnostic' and report['computation']['wall_time_s'] >= ledger.candidate.max_wall_time_s:
        report.update(status='path_search_exhausted', reason='candidate_wall_budget_including_cleanup')
    report['first_rejected_query'] = next((q for q in report['queries'] if q['status'] != 'pass'), None)
    report['protected_inputs_unchanged'] = all(digest(ROOT/key) == sha for key, sha in protected.items())
    if not report['protected_inputs_unchanged']: raise RuntimeError('Protected input changed')
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, separators=(',', ':'), allow_nan=False)+'\n', encoding='utf-8')
    print(json.dumps({'status': report['status'], 'reason': report.get('reason'), 'stop': report.get('stop'),
        'cost': report['computation'], 'CAD': {k:v for k,v in report.get('CAD', {}).items() if k != 'worker_metadata'},
        'commits': [c['task'] for c in report.get('inventory_transitions', [])],
        'steps': [(s['stage'], s['kind'], s.get('status')) for s in report['steps']], 'output': str(output)}, indent=2), flush=True)
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=ROOT/'results/case2/cycle_v2/p4_from_verified_pregrasp_seed7.json')
    run(parser.parse_args().output)
