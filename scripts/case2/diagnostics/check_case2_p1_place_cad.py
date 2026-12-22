"""Recorded P1 placement direct with scoped CAD, conditional bounded return HOME."""
import argparse
from dataclasses import asdict
import json
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'src'))

import numpy as np
from thesis.benchmarks import case2_sampled_joint_path as sampler
from thesis.benchmarks.case2_joint_detour import DetourBudget, search_joint_detour, connection_row
from thesis.benchmarks.case2_fanuc_proxy_pybullet import digest, temporary_derivative
from thesis.benchmarks.case2_static_pybullet import direct_connection, load_case2_static_scene
from thesis.benchmarks.case2_pybullet_batch_validator import measured_issues
from check_case2_base_translation_candidate import candidate_api, PROPOSAL_PATH, CANDIDATE
from diagnose_case2_p1_place_axis import SOURCE, historical_cost
from case2_exact_goal_release import validate_edge as release_edge
from case2_p1_p0_cad_fallback import P1P0Worker, P1P0PlacementFallback


class Stop(RuntimeError):
    pass


class ScopedWorld:
    def __init__(self, world, fallback, *, wall_s=45., max_samples=256):
        self._scene_world, self.fallback = world, fallback
        self.deadline = time.perf_counter()+wall_s
        self.max_samples, self.samples = max_samples, []
        self.edge = ('pre_place', 'place')

    def __getattr__(self, name):
        return getattr(self._scene_world, name)

    def guard(self):
        if time.perf_counter() >= self.deadline:
            raise Stop('max_wall_time_s')

    def check(self, joints, phase, allow_contact, attachment=None, closed=False):
        self.guard()
        if len(self.samples) >= self.max_samples:
            raise Stop('max_samples')
        snapshot = self._scene_world.check(joints, phase, allow_contact, attachment, closed)
        snapshot['sample_index'] = len(self.samples)
        raw_issues = snapshot['collisions']['unexpected']
        snapshot = self.fallback.apply(snapshot, edge=self.edge, part=self.task['part'], phase=phase,
            attachment=attachment, p0_world=self.scene['goal_transforms']['P0'])
        snapshot['raw_unexpected_before_CAD'] = raw_issues
        self.samples.append(snapshot)
        self.guard()
        return snapshot


def return_home(world, place, *, wall_s=30., max_samples=1024):
    """Only retreat_place inventory and two released-state edges; no prefix replay."""
    begun = time.perf_counter()
    world.deadline, world.max_samples = begun+wall_s, len(world.samples)+max_samples
    first_sample = len(world.samples)
    result = {'status': 'path_search_exhausted', 'budget': {'wall_s': wall_s, 'max_samples': max_samples,
        'max_endpoint_ik_trials': 8, 'per_edge_seed': 7, 'per_edge_nodes': 32, 'per_edge_proposals': 128},
        'endpoint_trials': [], 'edges': [], 'HOME_verified': False}
    try:
        task = world.task
        target = np.asarray(task['waypoints']['retreat_place']['world_transform'])
        trials = iter(world.api.candidate_solutions(task['robot'], world.active, target,
            world.api.base_transform(CANDIDATE, task['robot']), world.limits))
        for index in range(8):
            world.guard()
            try:
                trial = next(trials)
            except StopIteration:
                break
            q = sampler.nearest_representation(trial['joints'], place['joint_solution'], world.limits)
            row = {'index': index, 'trial': trial}
            result['endpoint_trials'].append(row)
            if q is None:
                continue
            world.edge = ('retreat_place_inventory', 'retreat_place')
            world.reset('released')
            snapshot = world.check(q, 'released', False, closed=False)
            row['snapshot'] = sampler.compact_sample(snapshot)
            row['FK_residual'] = world.api.pose_error(snapshot['TCP_world'], target)
            if not snapshot['collision_free'] or not world.api.fk_valid(row['FK_residual']):
                continue
            retreat = {'name': 'retreat_place', 'id': index, 'joint_solution': list(q)}
            home = {'name': 'HOME_end', 'id': 0, 'joint_solution': list(world.active['home_joints_rad'])}
            for start, end in ((place, retreat), (retreat, home)):
                world.guard()
                world.edge = (start['name'], end['name'])
                left = world.max_samples-len(world.samples)
                if left <= 0:
                    raise Stop('max_samples')
                search = search_joint_detour(world, start, end, budget=DetourBudget(seed=7,
                    max_nodes=32, max_proposals=128, max_collision_checks=left,
                    max_wall_time_s=min(15., world.deadline-time.perf_counter())), stop_exceptions=(Stop,))
                edge = connection_row(search)
                result['edges'].append(edge)
                if not edge['segment_ok']:
                    break
            else:
                import pybullet as p
                measured = [p.getJointState(world.active['body'], i)[0] for i in world.active['arm_joint_indices']]
                final = world.samples[-1]
                goal_ok = final['piece_state']['part_world_transform'] == world.goal.tolist()
                open_tool = final['piece_state']['tool_state'] == {'vacuum': 'off'}
                result['final_HOME'] = {'measured_joints_rad': measured, 'piece_goal_exact': goal_ok,
                    'tool_open': open_tool, 'snapshot': sampler.compact_sample(final)}
                result['HOME_verified'] = measured == home['joint_solution'] and goal_ok and open_tool and final['collision_free']
                result['status'] = 'pass' if result['HOME_verified'] else 'path_search_exhausted'
                return result
        return result
    except Stop as exc:
        result['reason'] = str(exc)
        return result
    finally:
        result['computation'] = {'samples': len(world.samples)-first_sample, 'wall_time_s': time.perf_counter()-begun}


def run(source, output):
    source, output = Path(source).resolve(), Path(output).resolve()
    if output.exists() or not output.is_relative_to(ROOT/'results') or subprocess.run(['git', 'check-ignore', '-q', str(output)], cwd=ROOT).returncode:
        raise ValueError('Choose a fresh ignored output in results/')
    recorded = json.loads(source.read_text(encoding='utf-8'))
    evidence = recorded['response']['tasks']['P1']['evidence']
    prefix, edge = evidence['segments'][:4], evidence['segments'][4]
    if ([(e['from'], e['to']) for e in prefix] != list(zip(sampler.CHAIN[:4], sampler.CHAIN[1:5]))
        or not all(e['segment_ok'] and all(s['collision_free'] for s in e['samples']) for e in prefix)
        or (edge['from'], edge['to']) != ('pre_place', 'place') or edge['from_candidate'] != prefix[-1]['to_candidate']):
        raise ValueError('Recorded passing prefix and first placement branch required')
    if any(a['to_candidate']['joint_solution'] != b['from_candidate']['joint_solution'] for a, b in zip(prefix, prefix[1:])):
        raise ValueError('Recorded prefix discontinuity')
    attachment = np.asarray(edge['T_TCP_part'])
    if not np.array_equal(attachment, prefix[-1]['T_TCP_part']):
        raise ValueError('Recorded attachment mismatch')
    protected = {**recorded['input_sha256'], **evidence['input_sha256'], str(source): digest(source), str(PROPOSAL_PATH): digest(PROPOSAL_PATH)}
    if any(digest(ROOT/key) != sha for key, sha in protected.items()):
        raise ValueError('Protected inputs changed')
    api, helper = candidate_api(json.loads(PROPOSAL_PATH.read_text())['base_proposal'])
    scene = api.build_case2_static_scene('v2')
    tasks, frames = api.endpoint_tasks(scene)
    task = next(t for t in tasks if t['part'] == 'P1' and t['robot'] == 'Fanuc' and t['variant'] == 'nominal')
    if task != evidence['selected_task']:
        raise ValueError('Recorded task changed')
    records = {r['id']: r for r in json.loads((ROOT/frames['manifest_path']).read_text())['parts']}
    tool_path = ROOT/json.loads((ROOT/'assets/case2/task_frames/fanuc_lateral_candidates_v2.json').read_text())['tool_config']
    sources = helper.resolve_fanuc_inputs(Path.home()/'Downloads/fanuc_crx_10ia_l.urdf', Path.home()/'Downloads/visual.zip')
    report = {'schema': 'case2_P1_P0_scoped_CAD_v1', 'source_report': str(source),
        'scope': 'Recorded pre_place -> place direct; conditional released suffix only; prefix never replayed',
        'input_sha256': protected, 'historical_cost': historical_cost(evidence),
        'recorded_start': edge['from_candidate'], 'recorded_place': edge['to_candidate'],
        'T_TCP_P1': attachment.tolist(), 'inventory_before': evidence['inventory_before'],
        'budget': {'placement_wall_s': 45., 'placement_samples': 256, 'max_CAD_verifications': 16,
                   'conditional_return_wall_s': 30., 'conditional_return_samples': 1024},
        'return_HOME': {'status': 'not_run', 'reason': 'placement_not_passed'},
        'implementation_sha256': {str(path.relative_to(ROOT)): digest(path) for path in (
            Path(__file__), Path(__file__).with_name('case2_p1_p0_cad_fallback.py'),
            Path(__file__).with_name('case2_exact_goal_release.py'),
            Path(__file__).with_name('audit_case2_p3_p0_cad_segment.py'))}}
    worker = None
    try:
        with temporary_derivative(*sources, tool_config_path=tool_path) as (path, metadata):
            report['proxy_build'] = metadata
            with direct_connection() as client:
                loaded = load_case2_static_scene(scene)
                robots = helper.load_home_robots(CANDIDATE, path, client)
                mapping = api.validate_mapping(CANDIDATE, robots, json.loads(tool_path.read_text()))
                if any(mapping[r]['T_world_base'] != evidence['mapping'][r]['T_world_base'] for r in robots):
                    raise ValueError('Base pose changed')
                raw = sampler.TaskScene(api, scene, loaded, robots, task, records)
                raw.installed = evidence['installed_parts']
                begun = time.perf_counter()
                worker = P1P0Worker(deadline=begun+45.)
                fallback = P1P0PlacementFallback(worker)
                world = ScopedWorld(raw, fallback)
                print('Recorded P1 placement DIRECT with scoped P1/P0 CAD', flush=True)
                try:
                    checked = release_edge(world, edge['from_candidate'], edge['to_candidate'], attachment, cad=None)
                    report['placement_edge'] = checked
                    report['status'] = 'pass' if checked['segment_ok'] else ('measured_collision' if measured_issues(checked['first_failed_sample']) else 'geometry_unresolved')
                    report['first_blocking_sample'] = checked['first_failed_sample']
                except Stop as exc:
                    report.update(status='path_search_exhausted', stop_reason=str(exc))
                report['placement_computation'] = {'samples': len(world.samples), 'wall_time_s': time.perf_counter()-begun}
                report['CAD_ambiguities'] = fallback.ambiguities
                report['CAD_statistics'] = fallback.stats()
                if report['status'] == 'pass':
                    print('Placement passed; bounded released return to HOME', flush=True)
                    report['return_HOME'] = return_home(world, edge['to_candidate'])
                report['all_samples'] = world.samples
    finally:
        if worker is not None:
            worker.close()
    report['protected_inputs_unchanged'] = all(digest(ROOT/key) == sha for key, sha in protected.items())
    if not report['protected_inputs_unchanged']:
        raise RuntimeError('Protected inputs changed')
    report['inventory_committed'] = report['status'] == 'pass' and report['return_HOME'].get('HOME_verified') is True
    report['inventory_after'] = dict(evidence['inventory_before'])
    if report['inventory_committed']:
        report['inventory_after']['P1'] = 'installed_goal'
    report['full_timed_task_validated'] = False
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, separators=(',', ':'), allow_nan=False)+'\n', encoding='utf-8')
    print(json.dumps({'placement_status': report['status'], 'CAD': report['CAD_statistics'],
        'ambiguities': [{'sample': r['sample_index'], 'decision': r['decision'], 'volume_mm3': r['CAD'].get('intersection_volume_mm3'),
                        'wall_time_s': r['wall_time_s']} for r in report['CAD_ambiguities']],
        'return_status': report['return_HOME']['status'], 'report': str(output)}, indent=2), flush=True)
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, default=SOURCE)
    parser.add_argument('--output', type=Path, default=ROOT/'results/case2/joint_detour/p1_pre_place_P0_CAD.json')
    args = parser.parse_args()
    run(args.source, args.output)
