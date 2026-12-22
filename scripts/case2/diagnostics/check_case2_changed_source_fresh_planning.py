"""One bounded DIRECT freshness probe; no archive, checkpoint or nominal paths."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time
from unittest.mock import patch

import numpy as np
import pybullet as bullet

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'src'))
from thesis.benchmarks.case2_cycle_candidate import validate, fingerprint
from thesis.benchmarks.case2_cycle_general_pybullet import GeneralCycleSession, relocate_scene
from thesis.benchmarks.case2_evaluator import Case2Evaluator
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget
from thesis.benchmarks.case2_single_task_evaluator import CandidateBudget

NOMINAL = ROOT/'src/thesis/configs/case2_cycle_nominal_candidate_v2.json'
NOMINAL_SHA = '5740d39ed59814c6f584ed72b28d3ee27e1688635ace2fe5537ebff9d7d8a19b'
OUTPUT = ROOT/'results/case2/cycle_v2/changed_source_P1_fresh_planning_seed7.json'


def changed_candidate():
    nominal = json.loads(NOMINAL.read_text())
    if fingerprint(nominal) != NOMINAL_SHA:
        raise ValueError('Versioned nominal candidate identity changed')
    changed = copy.deepcopy(nominal)
    changed['layout']['source_P1']['x'] += .002
    canonical, _, domain = validate(changed)
    if fingerprint(canonical) == NOMINAL_SHA:
        raise ValueError('Perturbation did not change candidate identity')
    return nominal, canonical, domain


def frame_audit(nominal, changed):
    """Pure materialization only: this function creates no physics connection."""
    from thesis.benchmarks.case2_static_scene import build_case2_static_scene
    from thesis.benchmarks.case2_endpoint_ik import endpoint_tasks
    scene = build_case2_static_scene('v2')
    before, _ = endpoint_tasks(scene)
    moved = copy.deepcopy(scene)
    changes = relocate_scene(moved, changed['layout'])
    after, _ = endpoint_tasks(moved)
    rows = []
    for left, right in zip(before, after):
        if (left['part'], left['robot'], left['variant']) != (right['part'], right['robot'], right['variant']):
            raise ValueError('Task identity changed during materialization')
        for stage in left['waypoints']:
            a = np.asarray(left['waypoints'][stage]['world_transform'])
            b = np.asarray(right['waypoints'][stage]['world_transform'])
            if not np.array_equal(a, b):
                rows.append({'task': left['part'], 'robot': left['robot'], 'variant': left['variant'],
                    'stage': stage, 'before': a.tolist(), 'after': b.tolist(),
                    'delta_XYZ_m': (b[:3,3]-a[:3,3]).tolist(), 'rotation_unchanged': bool(np.array_equal(a[:3,:3], b[:3,:3]))})
    if set(changes) != {'source_P1'} or {(r['task'], r['stage']) for r in rows} != {
        ('P1', 'pre_grasp'), ('P1', 'grasp'), ('P1', 'retreat_pick')}:
        raise ValueError('Unexpected frame dependencies')
    if not all(np.allclose(r['delta_XYZ_m'], [.002,0.,0.], rtol=0., atol=1e-15) and r['rotation_unchanged'] for r in rows):
        raise ValueError('Unexpected perturbed TCP transform')
    goals_unchanged = all(np.array_equal(scene['goal_transforms'][p], moved['goal_transforms'][p]) for p in scene['goal_transforms'])
    if not goals_unchanged: raise ValueError('Goal frames changed')
    return {'changed_resources': list(changes), 'changed_waypoints': rows,
        'all_other_waypoints_unchanged': True, 'all_goals_unchanged': True}, after


def run(output=OUTPUT):
    output = Path(output).resolve()
    candidate_path = output.with_name(output.stem+'_candidate.json')
    summary_path = output.with_name(output.stem+'_summary.json')
    if (not output.is_relative_to(ROOT/'results/case2')
        or any(p.exists() for p in (output, candidate_path, summary_path))):
        raise ValueError('Fresh local diagnostic output paths required')
    nominal, candidate, domain = changed_candidate()
    frames, expected_tasks = frame_audit(nominal, candidate)
    candidate_path.write_text(json.dumps(candidate, indent=2)+'\n')
    audit = {'nominal_sha256': fingerprint(nominal), 'changed_sha256': fingerprint(candidate),
        'domain_valid': domain['in_domain'] is True and domain['validation_complete'], 'frames': frames,
        'initial_state_calls': 0, 'endpoint_candidate_calls': 0, 'IK_generator_calls': 0,
        'IK_solver_rows': 0, 'native_IK_calls': 0, 'path_search_calls': 0, 'path_searches': [],
        'reference_provider_calls': 0, 'archive_read_attempts': [], 'runtime_frame_match': False}

    class AuditedSession(GeneralCycleSession):
        def __enter__(self):
            super().__enter__()
            for pid, assignment in candidate['allocation'].items():
                expected = next(t for t in expected_tasks if t['part'] == pid and t['robot'] == assignment['robot']
                                and t['variant'] == assignment['grasp_variant'])
                if self.tasks[pid]['waypoints'] != expected['waypoints']:
                    raise AssertionError('Runtime did not materialize changed candidate frames')
            audit['runtime_frame_match'] = True
            original = self.api.candidate_solutions
            def solutions(*args, **kwargs):
                audit['IK_generator_calls'] += 1
                for row in original(*args, **kwargs):
                    audit['IK_solver_rows'] += 1
                    yield row
            self.api.candidate_solutions = solutions
            return self

        def initial_state(self):
            audit['initial_state_calls'] += 1
            return super().initial_state()

        def candidates(self, state, robot, task, stage, ledger):
            audit['endpoint_candidate_calls'] += 1
            return super().candidates(state, robot, task, stage, ledger)

        def plan(self, state, robot, task, stage, target, ledger, **kwargs):
            audit['path_search_calls'] += 1
            started = time.perf_counter()
            row = super().plan(state, robot, task, stage, target, ledger, **kwargs)
            search = row.get('evidence', {})
            audit['path_searches'].append({'task': task, 'robot': robot, 'stage': stage,
                'start_joints_rad': state['robots'][robot]['joints_rad'], 'target_joints_rad': target,
                'status': row['status'], 'reason': row.get('reason'), 'algorithm': search.get('algorithm'),
                'direct': search.get('direct'), 'attempted_edges': len(search.get('attempted_edges', [])),
                'computation': search.get('computation'), 'wall_time_s': time.perf_counter()-started})
            return row

    original_text, original_bytes = Path.read_text, Path.read_bytes
    def guarded_read(original):
        def read(path, *args, **kwargs):
            if path.resolve().is_relative_to(ROOT/'results'):
                audit['archive_read_attempts'].append(str(path))
                raise AssertionError('Reading archived results/checkpoints is forbidden in fresh planning probe')
            return original(path, *args, **kwargs)
        return read
    def forbidden_reference(*args, **kwargs):
        audit['reference_provider_calls'] += 1
        raise AssertionError('Reference proposal provider forbidden')
    original_ik = bullet.calculateInverseKinematics
    def counted_ik(*args, **kwargs):
        audit['native_IK_calls'] += 1
        return original_ik(*args, **kwargs)

    print(json.dumps({'fresh_candidate': audit['changed_sha256'], 'nominal_candidate': NOMINAL_SHA,
        'changed_resource': 'source_P1', 'delta_m': [.002,0.,0.], 'changed_frames': len(frames['changed_waypoints']),
        'budget_s': {'task': 12., 'candidate': 20.}, 'max_checks': 256}), flush=True)
    started = time.perf_counter()
    with patch('thesis.benchmarks.case2_cycle_general_pybullet.GeneralCycleSession', AuditedSession), \
         patch('thesis.benchmarks.case2_cycle_actions.ReferenceProposals', forbidden_reference), \
         patch.object(bullet, 'calculateInverseKinematics', counted_ik), \
         patch.object(Path, 'read_text', guarded_read(original_text)), \
         patch.object(Path, 'read_bytes', guarded_read(original_bytes)):
        result = Case2Evaluator(variant='case2_cycle_v2', seed=7,
            task_budget=MotionBudget(max_wall_time_s=12., max_ik_trials=26, max_trials_per_endpoint=26,
                max_samples=256, max_segments=16, max_cad_verifications=4),
            candidate_budget=CandidateBudget(max_wall_time_s=20., max_ik_trials=26,
                max_samples=256, max_segments=16, max_cad_verifications=4)).evaluate(candidate)
    result['diagnostic_wall_time_s'] = time.perf_counter()-started
    result['freshness_audit'] = audit
    result['implementation_commit'] = subprocess.check_output(['git','rev-parse','HEAD'], cwd=ROOT, text=True).strip()
    result['probe_sha256'] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    result['freshness_verified'] = bool(audit['runtime_frame_match'] and audit['initial_state_calls'] == 1
        and audit['IK_generator_calls'] > 0 and audit['path_search_calls'] > 0
        and not audit['reference_provider_calls'] and not audit['archive_read_attempts']
        and result.get('planning_mode') == 'fresh_IK_and_joint_paths')
    result['first_observed_witness'] = next((c['search']['evidence'].get('first_collision_witness')
        for c in result.get('connections', []) if c.get('search', {}).get('evidence', {}).get('first_collision_witness')), None)
    output.write_text(json.dumps(result, separators=(',', ':'), allow_nan=False)+'\n')
    summary = {k: v for k,v in result.items() if k not in ('queries','connections','events','domain','state','initial_state','terminal_PLACE_witnesses','CAD_ambiguities','first_observed_witness','first_failure')}
    summary['first_observed_witness'] = result['first_observed_witness']
    summary_path.write_text(json.dumps(summary, separators=(',', ':'), allow_nan=False)+'\n')
    print(json.dumps({k: result.get(k) for k in ('evaluation_status','failure_reasons','error','freshness_verified',
        'diagnostic_wall_time_s','computation','inventory','freshness_audit')}, indent=2), flush=True)
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=OUTPUT)
    run(parser.parse_args().output)
