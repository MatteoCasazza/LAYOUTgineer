"""Counterfactual inter-task connection, deliberately outside the v1 HOME barrier."""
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
from thesis.benchmarks import case2_sampled_joint_path as sampler
from thesis.benchmarks.case2_joint_detour import DetourBudget, search_joint_detour
from thesis.benchmarks.case2_fanuc_proxy_pybullet import digest, temporary_derivative
from thesis.benchmarks.case2_static_pybullet import direct_connection, load_case2_static_scene
from check_case2_base_translation_candidate import candidate_api, PROPOSAL_PATH, CANDIDATE, OUTPUT_PATH

P1_SUFFIX = ROOT/'results/case2/joint_detour/p1_release_retreat_HOME_contact_v1.json'


class PersistentTransitionWorld(sampler.TaskScene):
    """Same collision authority; no HOME reset and fresh passive checks at each sample."""
    def configure_transition(self, passive_q, wall_s=20., max_samples=1024):
        self.passive_q = list(passive_q)
        self.deadline = time.perf_counter()+wall_s
        self.max_samples, self.checked_samples = max_samples, []
        self.p1_pose = p.getBasePositionAndOrientation(self.loaded['object_ids']['P1'])
        self.check_context = 'setup'

    def guard(self):
        if time.perf_counter() >= self.deadline:
            raise TransitionStop('max_wall_time_s')

    def invariants(self):
        self.guard()
        if p.getBasePositionAndOrientation(self.loaded['object_ids']['P1']) != self.p1_pose:
            raise ValueError('Installed P1 moved')
        other = self.robots[self.other_label]
        q = [p.getJointState(other['body'], i)[0] for i in other['arm_joint_indices']]
        if q != self.passive_q:
            raise ValueError('Waiting robot did not preserve its recorded joints')
        fingers = [p.getJointState(other['body'], i)[0] for i in self.api.UR_CFG.gripper_joint_indices]
        if fingers != list(self.api.UR_CFG.gripper_open_positions):
            raise ValueError('Waiting UR5e tool not open')

    def reset(self, phase):
        if phase != 'source':
            raise ValueError('Empty inter-task transition must leave P2 at source')
        # No call to TaskScene.reset: it would set BOTH robots back to HOME.
        self.invariants()

    def check(self, q, phase, allow_contact, attachment=None, closed=False):
        self.invariants()
        if phase != 'source' or allow_contact or attachment is not None or closed:
            raise ValueError('Transition is empty, tool off, no grasp/release permissions')
        if len(self.checked_samples) >= self.max_samples:
            raise TransitionStop('max_samples')
        self.other_static_report = None  # Refresh waiting robot self/static query at EVERY sample.
        snapshot = super().check(q, phase, False, None, False)
        self.invariants()
        snapshot.update(diagnostic_context=self.check_context,
            passive_report_refreshed_each_sample=True, installed_P1_stationary=True,
            passive_recorded_joints_rad=self.passive_q)
        self.checked_samples.append(snapshot)
        self.guard()
        return snapshot


class TransitionStop(RuntimeError):
    pass


def transition_inputs(suffix, reference):
    part = suffix['suffix']
    edge = part['edges'][0]
    if (not suffix['audit']['same_intentional_contact'] or not part['release_event']['executed']
        or not part['release_event']['snapshot']['collision_free'] or not edge['segment_ok']
        or (edge['from'], edge['to']) != ('place', 'retreat_place')
        or not all(s['collision_free'] for s in edge['samples'])
        or part['revoked_at_sample'] is None):
        raise ValueError('Verified P1 release and retreat, with revoked lip exception, required')
    start = copy.deepcopy(edge['to_candidate'])
    # This transition owns P2's source state. A bare retreat_place name would
    # incorrectly select RELEASED for P2 in the existing phase classifier.
    start['name'] = 'P1_retreat_place'
    candidates = reference['layouts'][reference['candidate_name']]['nominal_endpoints']
    endpoint = next(e for e in candidates if e['task'] == 'P2' and e['endpoint'] == 'pre_grasp' and e['variant'] == 'nominal')
    if endpoint['robot'] != 'Fanuc':
        raise ValueError('This isolated diagnostic requires the recorded same-robot P1/P2 allocation')
    end = {'name': 'P2_pre_grasp', 'id': 0, 'joint_solution': list(endpoint['selected_solution'])}
    passive = edge['samples'][-1]['piece_state']['other_robot_HOME']['joint_positions_rad']
    return start, end, passive, endpoint


def run(output, wall_s=20., max_samples=1024):
    output = Path(output).resolve()
    if output.exists() or not output.is_relative_to(ROOT/'results') or subprocess.run(['git', 'check-ignore', '-q', str(output)], cwd=ROOT).returncode:
        raise ValueError('Use a fresh ignored result path')
    suffix, reference = (json.loads(path.read_text(encoding='utf-8')) for path in (P1_SUFFIX, OUTPUT_PATH))
    start, end, passive, endpoint = transition_inputs(suffix, reference)
    protected = {**suffix['input_sha256'], str(P1_SUFFIX): digest(P1_SUFFIX), str(OUTPUT_PATH): digest(OUTPUT_PATH),
        str(PROPOSAL_PATH): digest(PROPOSAL_PATH)}
    if any(digest(ROOT/key) != sha for key, sha in protected.items()):
        raise ValueError('Protected inputs changed')
    api, helper = candidate_api(json.loads(PROPOSAL_PATH.read_text())['base_proposal'])
    scene = api.build_case2_static_scene('v2')
    tasks, frames = api.endpoint_tasks(scene)
    task = next(t for t in tasks if t['part'] == 'P2' and t['robot'] == 'Fanuc' and t['variant'] == 'nominal')
    if not np.array_equal(task['waypoints']['pre_grasp']['world_transform'], endpoint['target_TCP_world']):
        raise ValueError('Recorded P2 target changed')
    records = {r['id']: r for r in json.loads((ROOT/frames['manifest_path']).read_text())['parts']}
    tool_path = ROOT/json.loads((ROOT/'assets/case2/task_frames/fanuc_lateral_candidates_v2.json').read_text())['tool_config']
    sources = helper.resolve_fanuc_inputs(Path.home()/'Downloads/fanuc_crx_10ia_l.urdf', Path.home()/'Downloads/visual.zip')
    budget = DetourBudget(seed=7, max_proposals=256, max_nodes=64, max_collision_checks=max_samples, max_wall_time_s=wall_s)
    report = {'schema': 'case2_intertask_P1_P2_diagnostic_v1',
        'protocol_scope': 'Counterfactual v2 experiment; not a pass under synchronized_batches_v1',
        'v1_behavior_unchanged': True, 'P1_HOME_search_executed': False, 'prefix_replayed': False,
        'source_report': str(P1_SUFFIX), 'input_sha256': protected, 'budget': asdict(budget),
        'initial_persistent_joints': {'Fanuc': start['joint_solution'], 'UR5e': passive},
        'fixed_endpoints': [start, end], 'IK_calls': 0, 'CAD_queries': 0,
        'diagnostic_installed': ['P0', 'P1'],
        'inventory_policy': 'P1 released and retreat verified in protected record; provisional physical inventory for this diagnostic only',
        'v1_inventory_mutated': False, 'makespan_s': None, 'cycle_complete': False,
        'implementation_sha256': digest(Path(__file__))}
    with temporary_derivative(*sources, tool_config_path=tool_path) as (path, metadata):
        report['proxy_build'] = metadata
        with direct_connection() as client:
            loaded = load_case2_static_scene(scene)
            robots = helper.load_home_robots(CANDIDATE, path, client)
            mapping = api.validate_mapping(CANDIDATE, robots, json.loads(tool_path.read_text()))
            if any(mapping[r]['T_world_base'] != reference['layouts'][CANDIDATE]['mapping'][r]['T_world_base'] for r in robots):
                raise ValueError('Base mapping changed')
            api.set_pose(loaded['object_ids']['P1'], np.asarray(scene['goal_transforms']['P1']))
            api.set_joints(robots['Fanuc'], start['joint_solution'])
            api.set_joints(robots['UR5e'], passive)
            world = PersistentTransitionWorld(api, scene, loaded, robots, task, records)
            world.installed = ['P0', 'P1']
            world.configure_transition(passive, wall_s, max_samples)
            begun = time.perf_counter()
            try:
                world.check_context = 'recorded_start'
                initial = world.check(start['joint_solution'], 'source', False)
                report['initial_snapshot'] = sampler.compact_sample(initial)
                world.check_context = 'recorded_endpoint_probe'
                terminal = world.check(end['joint_solution'], 'source', False)
                residual = api.pose_error(terminal['TCP_world'], endpoint['target_TCP_world'])
                report['endpoint_probe'] = {'snapshot': sampler.compact_sample(terminal), 'FK_residual': residual}
                if not initial['collision_free'] or not terminal['collision_free'] or not api.fk_valid(residual):
                    report.update(status='endpoint_or_start_rejected', first_failure=report['initial_snapshot'] if not initial['collision_free'] else report['endpoint_probe'])
                else:
                    world.check_context = 'transition_edge'
                    remaining = DetourBudget(seed=7, max_proposals=256, max_nodes=64,
                        max_collision_checks=max_samples-len(world.checked_samples),
                        max_wall_time_s=world.deadline-time.perf_counter())
                    report['connection'] = search_joint_detour(world, start, end, budget=remaining, stop_exceptions=(TransitionStop,))
                    report['status'] = report['connection']['status']
                report['computation'] = {'samples': len(world.checked_samples), 'wall_time_s': time.perf_counter()-begun}
            except TransitionStop as exc:
                report.update(status='path_search_exhausted', reason=str(exc),
                    computation={'samples': len(world.checked_samples), 'wall_time_s': time.perf_counter()-begun})
            report['samples'] = world.checked_samples
            report['P1_pose_readback'] = world.p1_pose
    report['protected_inputs_unchanged'] = all(digest(ROOT/key) == sha for key, sha in protected.items())
    if not report['protected_inputs_unchanged']:
        raise RuntimeError('Protected inputs changed')
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, separators=(',', ':'), allow_nan=False)+'\n', encoding='utf-8')
    print(json.dumps({'status': report['status'], 'computation': report['computation'],
        'search': report.get('connection', {}).get('computation'),
        'direct': report.get('connection', {}).get('direct'),
        'intermediates': report.get('connection', {}).get('intermediate_points_rad'), 'output': str(output)}, indent=2), flush=True)
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=ROOT/'results/case2/joint_detour/p1_p2_persistent_transition_v1.json')
    parser.add_argument('--max-wall-time-s', type=float, default=20.)
    parser.add_argument('--max-samples', type=int, default=1024)
    args = parser.parse_args()
    run(args.output, args.max_wall_time_s, args.max_samples)
