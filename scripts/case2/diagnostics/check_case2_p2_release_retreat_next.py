"""Audit target P2 release, then only its retreat/commit and next pre-grasp."""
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

import numpy as np
import pybullet as p
from thesis.benchmarks.case2_cycle_v2 import CycleBudget, CycleEngine, CycleStop, VARIANT
from thesis.benchmarks.case2_cycle_v2_pybullet import PyBulletCycleSession
from thesis.benchmarks.case2_fanuc_proxy_pybullet import digest
from thesis.benchmarks.case2_grasp_interfaces import link_transform
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget, measured_issues
from thesis.benchmarks.case2_single_task_evaluator import CandidateBudget
from thesis.benchmarks.case2_target_release_contact import compare_contacts, TargetReleaseLipRule
from check_case2_p2_direct_pair_cad import checkpoint as prior_checkpoint
from check_case2_cycle_v2_p2_suffix import state_hash

SOURCE = ROOT/'results/case2/cycle_v2/p2_direct_general_pair_CAD_seed7.json'
SOURCE_SHA256 = '24c18737d396040abb544f82dfb456a70a6dc2a8de703c19d62928301a51d5a8'


def load():
    previous, _, _, _, profile = prior_checkpoint()
    if digest(SOURCE) != SOURCE_SHA256:
        raise ValueError('Verified final carried P2 report hash changed')
    source = json.loads(SOURCE.read_text(encoding='utf-8'))
    protected = {**source['input_sha256'], **source['implementation_sha256'], str(SOURCE): SOURCE_SHA256}
    if any(digest(ROOT/key) != sha for key, sha in protected.items()):
        raise ValueError('Prefix protected input or implementation changed')
    initial = copy.deepcopy(source['state'])
    if (source['status'] != 'pass_direct_before_release' or len(source['samples']) != 11
        or any(s['status'] != 'pass' for s in source['samples']) or source['release_executed']
        or initial['robots']['Fanuc']['stage'] != 'place' or initial['robots']['Fanuc']['holding'] != 'P2'
        or not initial['robots']['Fanuc']['tool_closed'] or initial['parts']['P2']['phase'] != 'carried'
        or source['inventory_transitions'] or initial['inventory']['P2'] != 'source'
        or initial['parts']['P1'] != previous['state']['parts']['P1']
        or initial['robots']['UR5e'] != previous['state']['robots']['UR5e']
        or source['candidate'] != previous['candidate'] or source['timing_profile'] != profile):
        raise ValueError('Verified pre-release P2 checkpoint required')
    order = [batch[0] for batch in source['candidate']['schedule']['batches'] if len(batch) == 1]
    next_task = order[order.index('P2')+1]
    assignment = source['candidate']['allocation'][next_task]
    grasp = next(e for e in previous['events'] if e['task'] == 'P2' and e['event'] == 'grasp' and e['status'] == 'pass')
    retreat = next(s['selected_branch'] for s in previous['steps'] if s['kind'] == 'edge' and s['stage'] == 'pre_place')
    return source, initial, grasp['after'], retreat, next_task, assignment, protected, profile


def probe(backend, state, target='P2'):
    arm = backend.robots['Fanuc']
    points = p.getClosestPoints(arm['body'], backend.loaded['object_ids'][target], .01,
        linkIndexA=arm['links']['vacuum_lip'], linkIndexB=-1)
    position, quaternion = p.getBasePositionAndOrientation(backend.loaded['object_ids'][target])
    transform = np.eye(4)
    transform[:3, :3] = np.asarray(p.getMatrixFromQuaternion(quaternion)).reshape(3, 3)
    transform[:3, 3] = position
    return {'links': ['vacuum_lip', target], 'TCP_world': link_transform(arm['body'], arm['tcp_link_index']).tolist(),
        'part_world': transform.tolist(), 'part_pose_readback': [list(position), list(quaternion)],
        'existing_mapping_angle_tolerance_rad': backend.api.SEARCH['mapping_fk_orientation_tolerance_rad'],
        'lip_collision_margin_m': p.getDynamicsInfo(arm['body'], arm['links']['vacuum_lip'])[11],
        'target_collision_margin_m': p.getDynamicsInfo(backend.loaded['object_ids'][target], -1)[11],
        'points': [{'distance_m': c[8], 'point_a_world_m': list(c[5]), 'point_b_world_m': list(c[6]),
                    'normal_on_B_world': list(c[7]), 'link_indices': [c[3], c[4]]} for c in points]}


class TargetSession(PyBulletCycleSession):
    def __init__(self, candidate, ledger, report, initial, audit):
        super().__init__(candidate, ledger)
        self.report, self.initial, self.audit = report, copy.deepcopy(initial), audit
        self.query_mode = 'executed'

    def tool_event(self, state, task, robot, event):
        if task == 'P2' and event == 'release' and not self.audit['same_intentional_contact']:
            raise CycleStop('P2_contact_geometry_mismatch', 'contact_geometry_mismatch')
        result = super().tool_event(state, task, robot, event)
        if task == 'P2' and event == 'release':
            result['parts']['P2'].update(release_contact_target='P2', release_contact_active=True,
                                       release_contact_height=None)
        return result

    def plan(self, *args, **kwargs):
        self.query_mode = 'search_probe'
        try: return super().plan(*args, **kwargs)
        finally: self.query_mode = 'executed'

    def check(self, state, robot, task, phase, contact=False):
        if state['parts']['P1'] != self.initial['parts']['P1']:
            raise CycleStop('installed_P1_changed', 'incomplete')
        piece = state['parts']['P2']
        if piece['phase'] == 'released' and piece['world_transform'] != self.goals['P2']:
            raise CycleStop('released_P2_not_fixed_at_goal', 'incomplete')
        started = time.perf_counter()
        row = super().check(state, robot, task, phase, contact)
        before = copy.deepcopy(row['snapshot'])
        lip_probe = None
        if task == 'P2' and robot == 'Fanuc' and phase in ('release', 'initial_retreat'):
            part = row['state']['parts']['P2']
            if part.get('release_contact_target') != 'P2':
                raise CycleStop('release_contact_target_not_verified', 'incomplete')
            lip_probe = probe(self, row['state'])
            rule = TargetReleaseLipRule('P2', self.tool, self.records['P2']['natural_flat_region_local_mm'], self.proxy,
                active=part['release_contact_active'], previous_height=part.get('release_contact_height'))
            row['snapshot'] = rule.apply(row['snapshot'], lip_probe, phase=phase, sample_index=len(self.report['queries']))
            part.update(release_contact_active=rule.active, release_contact_height=rule.previous_height)
            row['snapshot']['release_contact_events'] = rule.events
        hits = measured_issues(row['snapshot'])
        row['status'] = 'pass' if row['snapshot']['collision_free'] else 'collision' if hits else 'geometry_unresolved'
        self.report['queries'].append({'index': len(self.report['queries']), 'mode': self.query_mode,
            'phase': phase, 'robot': robot, 'task': task, 'status': row['status'], 'raw_snapshot': before,
            'snapshot': copy.deepcopy(row['snapshot']), 'state': copy.deepcopy(row['state']),
            'lip_probe': lip_probe, 'robot_readbacks': row['robot_readbacks'], 'waiting_robot': row['waiting_robot'],
            'part_readbacks': row['part_readbacks'], 'wall_time_s': time.perf_counter()-started})
        return row


def run(output):
    output = Path(output).resolve()
    if output.exists() or not output.is_relative_to(ROOT/'results') or subprocess.run(
            ['git', 'check-ignore', '-q', str(output)], cwd=ROOT).returncode:
        raise ValueError('Choose a fresh ignored output')
    source, initial, nominal, retreat, next_task, assignment, protected, profile = load()
    ledger = CycleBudget(MotionBudget(max_wall_time_s=20., max_samples=2048, max_segments=128),
        CandidateBudget(max_wall_time_s=90., max_samples=4096, max_segments=256, max_ik_trials=52, max_cad_verifications=32))
    report = {'schema': 'case2_P2_release_retreat_next_diagnostic_v1', 'variant': VARIANT, 'seed': 7,
        'scope': 'P2 nominal contact audit, exact release/retreat/commit, then separate next pre-grasp transfer only',
        'checkpoint': {'path': str(SOURCE), 'sha256': SOURCE_SHA256, 'state_sha256': state_hash(initial)},
        'candidate': source['candidate'], 'input_sha256': protected,
        'implementation_sha256': {relative: digest(ROOT/relative) for relative in (
            'src/thesis/benchmarks/case2_target_release_contact.py',
            'scripts/case2/diagnostics/check_case2_p2_release_retreat_next.py')},
        'budget': {'per_scope': asdict(ledger.task), 'diagnostic_total': asdict(ledger.candidate),
            'scopes': ['isolated_contact_audit', 'P2_release_retreat', 'next_pre_grasp_transfer'],
            'retreat': 'recorded pre_place branch, direct_only',
            'next_transfer': {'max_nodes': 64, 'max_proposals': 256, 'seed': 7}},
        'timing_profile': profile, 'initial_state': initial, 'queries': [], 'scopes': [],
        'next_task': next_task, 'next_assignment': assignment,
        'prefix_replayed': False, 'HOME_search_executed': False, 'cycle_complete': False, 'makespan_s': None,
        'P2_completed': False, 'next_task_executed': False}
    engine, scope = None, 'isolated_contact_audit'
    report['stop_scope'] = scope
    print(VARIANT+' P2 release/retreat + '+next_task+' pre_grasp; seed=7 budget='+str(report['budget']), flush=True)
    try:
        ledger.begin(scope)
        cost = ledger.report()
        # Separate comparison scene: two static queries, no path/prefix replay.
        # The actual continuation scene is created only after this audit passes.
        with PyBulletCycleSession(source['candidate'], ledger) as audit_scene:
            ledger.charge('samples')
            nominal_restored = audit_scene.apply(copy.deepcopy(nominal))
            if nominal_restored != nominal: raise ValueError('Nominal grasp checkpoint changed')
            nominal_probe = probe(audit_scene, nominal_restored)
            ledger.guard()
            ledger.charge('samples')
            carried = audit_scene.apply(copy.deepcopy(initial))
            hypothetical_release = audit_scene.tool_event(carried, 'P2', 'Fanuc', 'release')
            released = audit_scene.check(hypothetical_release, 'Fanuc', 'P2', 'release')
            released_probe = probe(audit_scene, released['state'])
            ledger.guard()
            audit = compare_contacts(nominal_probe, released_probe, audit_scene.tool,
                audit_scene.records['P2']['natural_flat_region_local_mm'], audit_scene.proxy,
                audit_scene.api.pose_error, target='P2')
            audit.update(scope='Two isolated static audit poses; no executed prefix or release in continuation',
                nominal_recorded_state=nominal, post_release_raw_check=released,
                pre_release_transported_world_m=initial['parts']['P2']['world_transform'],
                post_release_goal_world_m=audit_scene.goals['P2'])
            report['contact_audit'] = audit
        report['scopes'].append({'name': scope, 'cost_before': cost, 'cost_after': ledger.report()})
        print('P2 CONTACT AUDIT same_intentional_contact='+str(audit['same_intentional_contact'])+
              ' relative_TCP='+str(audit['relative_TCP_pose_error']), flush=True)
        if not audit['same_intentional_contact']:
            raise CycleStop('P2_contact_geometry_does_not_match_nominal_grasp', 'contact_geometry_mismatch')
        with TargetSession(source['candidate'], ledger, report, initial, audit) as backend:
            restored = backend.apply(copy.deepcopy(initial))
            if restored != initial: raise ValueError('Verified final carried checkpoint changed')
            engine = CycleEngine(backend, restored, ledger, profile['profile'], seed=7,
                                 progress=lambda message: print(message, flush=True))
            scope = 'P2_release_retreat'
            report['stop_scope'] = scope
            ledger.begin(scope)
            cost = ledger.report()
            engine.event('P2', 'Fanuc', 'release')
            report['P2_release_state'] = copy.deepcopy(engine.state)
            if backend.tasks['P2']['waypoints']['pre_place']['world_transform'] != backend.tasks['P2']['waypoints']['retreat_place']['world_transform']:
                raise ValueError('Recorded retreat branch target differs from pre_place')
            report['retreat_branch'] = retreat
            engine.connect('Fanuc', 'P2', 'retreat_place', retreat['joints_rad'], direct_only=True)
            if engine.state['parts']['P2']['release_contact_active']:
                raise CycleStop('P2_lip_not_separated_at_retreat', 'incomplete')
            engine.commit_task('P2', 'Fanuc')
            report.update(P2_completed=True, P2_commit_state=copy.deepcopy(engine.state))
            report['scopes'].append({'name': scope, 'cost_before': cost, 'cost_after': ledger.report()})
            scope = 'next_pre_grasp_transfer'
            report['stop_scope'] = scope
            ledger.begin(scope)
            cost = ledger.report()
            active = assignment['robot']
            print('SEPARATE TRANSFER '+next_task+' active='+active+' from actual joints; other robot waits at actual retreat pose', flush=True)
            options = backend.candidates(engine.state, active, next_task, 'pre_grasp', ledger)
            report['next_endpoint_candidates'] = options
            if not options: raise CycleStop('next_pre_grasp_no_IK', 'ik_not_found')
            report['next_selected_branch'] = options[0]
            engine.connect(active, next_task, 'pre_grasp', options[0]['joints_rad'])
            report['scopes'].append({'name': scope, 'cost_before': cost, 'cost_after': ledger.report()})
            report.update(status='pass_partial_diagnostic', stop_scope='next_pre_grasp_reached_before_grasp')
    except CycleStop as exc:
        report.update(status=exc.status, reason=str(exc))
        if not report['scopes'] or report['scopes'][-1]['name'] != scope:
            report['scopes'].append({'name': scope, 'cost_before': cost, 'cost_after': ledger.report(), 'interrupted': True})
        if engine is not None and hasattr(engine, 'failure'): report['first_failure'] = engine.failure
    except Exception as exc:
        report.update(status='incomplete', reason=type(exc).__name__+': '+str(exc))
    finally:
        report.update(computation=ledger.report(), state=copy.deepcopy(engine.state if engine else initial))
        if engine is not None:
            report.update(connections=engine.connections, events=engine.events,
                inventory_transitions=engine.commits,
                suffix_simulated_duration_s=engine.state['time_s']-initial['time_s'])
    if report.get('status') == 'pass_partial_diagnostic' and report['computation']['wall_time_s'] >= ledger.candidate.max_wall_time_s:
        report.update(status='path_search_exhausted', reason='candidate_wall_budget_including_cleanup')
    report['first_rejected_query'] = next((q for q in report['queries'] if q['status'] != 'pass'), None)
    report['protected_inputs_unchanged'] = all(digest(ROOT/key) == sha for key, sha in protected.items())
    if not report['protected_inputs_unchanged']: raise RuntimeError('Protected input changed')
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, separators=(',', ':'), allow_nan=False)+'\n', encoding='utf-8')
    print(json.dumps({'status': report['status'], 'reason': report.get('reason'), 'stop_scope': report['stop_scope'],
        'P2_completed': report['P2_completed'], 'next_task': next_task,
        'cost': report['computation'], 'commits': [c['task'] for c in report.get('inventory_transitions', [])],
        'edges': [(c['robot'], c['from'], c['to'], c.get('status')) for c in report.get('connections', [])],
        'output': str(output)}, indent=2), flush=True)
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=ROOT/'results/case2/cycle_v2/p2_release_retreat_P3_pregrasp_seed7.json')
    run(parser.parse_args().output)
