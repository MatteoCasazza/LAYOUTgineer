"""DIRECT comparison of ONLY reference P1 HOME -> recorded pre_grasp."""
import argparse
from dataclasses import replace
import json
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'src'))

import numpy as np
from thesis.benchmarks.case2_joint_detour import DetourBudget, search_joint_detour
from thesis.benchmarks.case2_sampled_joint_path import TaskScene
from thesis.benchmarks.case2_fanuc_proxy_pybullet import digest, temporary_derivative
from thesis.benchmarks.case2_static_pybullet import direct_connection, load_case2_static_scene
from diagnose_case2_base_variants import REFERENCE, load_reference
from check_case2_base_translation_candidate import candidate_api, PROPOSAL_PATH, CANDIDATE


def run(output, budget):
    output = Path(output).resolve()
    if (not output.is_relative_to(ROOT/'results') or output == REFERENCE.resolve()
        or subprocess.run(['git', 'check-ignore', '-q', str(output)], cwd=ROOT).returncode != 0):
        raise ValueError('Output must be an ignored result, distinct from reference')
    if output.exists():
        raise ValueError('Choose a fresh output; existing reports are preserved')
    candidate, reference = load_reference()
    recorded = json.loads(REFERENCE.read_text(encoding='utf-8'))
    previous = recorded['layouts'][recorded['candidate_name']]
    endpoint = next(r for r in previous['nominal_endpoints']
                    if r['task'] == 'P1' and r['endpoint'] == 'pre_grasp' and r['variant'] == 'nominal')
    protected = {relative: digest(ROOT/relative) for relative in recorded['input_sha256']}
    if protected != recorded['input_sha256']:
        raise ValueError('Reference scene/model inputs changed')
    protected.update({str(REFERENCE.relative_to(ROOT)): digest(REFERENCE),
                      str(PROPOSAL_PATH.relative_to(ROOT)): digest(PROPOSAL_PATH)})
    api, helper = candidate_api(json.loads(PROPOSAL_PATH.read_text())['base_proposal'])
    for i, robot in enumerate(('UR5e', 'Fanuc')):
        xyz, rpy = helper.base_poses(CANDIDATE)[i]
        if list(xyz) != reference['exact_base_poses'][robot]['position_m'] or list(rpy) != reference['exact_base_poses'][robot]['rpy_rad']:
            raise ValueError('Reference base pose mismatch')
    scene = api.build_case2_static_scene('v2')
    tasks, frames = api.endpoint_tasks(scene)
    task = next(t for t in tasks if t['part'] == 'P1' and t['robot'] == endpoint['robot'] and t['variant'] == 'nominal')
    if not np.array_equal(task['waypoints']['pre_grasp']['world_transform'], endpoint['target_TCP_world']):
        raise ValueError('Reference endpoint target changed')
    records = {r['id']: r for r in json.loads((ROOT/frames['manifest_path']).read_text())['parts']}
    tool_path = ROOT/json.loads((ROOT/'assets/case2/task_frames/fanuc_lateral_candidates_v2.json').read_text())['tool_config']
    sources = helper.resolve_fanuc_inputs(Path.home()/'Downloads/fanuc_crx_10ia_l.urdf', Path.home()/'Downloads/visual.zip')
    report = {'schema': 'case2_P1_HOME_pre_grasp_detour_comparison_v1', 'backend': 'PyBullet_DIRECT',
        'scope': 'Only P1 HOME_start -> pre_grasp; no layout campaign or full cycle',
        'reference': reference, 'candidate': candidate, 'input_sha256': protected,
        'endpoint_policy': 'Exact recorded selected_solution; no IK, wrapping or endpoint changes',
        'implementation_sha256': {str(path.relative_to(ROOT)): digest(path) for path in (
            Path(__file__), ROOT/'src/thesis/benchmarks/case2_joint_detour.py',
            ROOT/'src/thesis/benchmarks/case2_sampled_joint_path.py')},
        'conclusion_policy': 'Any finite search failure is path_search_exhausted, never physical impossibility'}
    begun = time.perf_counter()
    with temporary_derivative(*sources, tool_config_path=tool_path) as (path, metadata):
        report['proxy_build'] = metadata
        with direct_connection() as client:
            loaded = load_case2_static_scene(scene)
            robots = helper.load_home_robots(CANDIDATE, path, client)
            report['mapping'] = api.validate_mapping(CANDIDATE, robots, json.loads(tool_path.read_text()))
            world = TaskScene(api, scene, loaded, robots, task, records)
            start = {'name': 'HOME_start', 'joint_solution': list(world.active['home_joints_rad']), 'id': 0}
            end = {'name': 'pre_grasp', 'joint_solution': list(endpoint['selected_solution']), 'id': 0}
            report['installed_parts'] = world.installed
            world.reset('source')
            check = world.check(end['joint_solution'], 'source', False)
            residual = api.pose_error(check['TCP_world'], endpoint['target_TCP_world'])
            report['fixed_endpoint_check'] = {'collision_free': check['collision_free'], 'FK_residual': residual}
            if not check['collision_free'] or not api.fk_valid(residual):
                raise ValueError('Recorded endpoint no longer accepted')
            print('DIRECT baseline P1 HOME -> pre_grasp', flush=True)
            # max_nodes=1 invokes the exact existing direct validator and disables expansion.
            report['direct_only'] = search_joint_detour(world, start, end, budget=replace(budget, max_nodes=1))
            print('DIRECT with detour P1 HOME -> pre_grasp', flush=True)
            report['with_detour'] = search_joint_detour(world, start, end, budget=budget)
            baseline, expanded = report['direct_only'], report['with_detour']
            report['comparison'] = {name: {'status': result['status'], 'reason': result['reason'],
                'computation': result['computation'], 'intermediate_count': len(result['intermediate_points_rad'])}
                for name, result in (('direct_only', baseline), ('with_detour', expanded))}
            report['direct_witness_equal'] = baseline['first_collision_witness'] == expanded['first_collision_witness']
            if not report['direct_witness_equal']:
                raise RuntimeError('Direct baseline witness differs')
    changed = [relative for relative, sha in protected.items() if digest(ROOT/relative) != sha]
    report['protected_inputs_audit'] = {'unchanged': not changed, 'changed': changed}
    if changed:
        raise RuntimeError('Protected inputs changed')
    report['total_wall_time_s'] = time.perf_counter()-begun
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, separators=(',', ':'), allow_nan=False)+'\n', encoding='utf-8')
    print(json.dumps(report['comparison'], indent=2), flush=True)
    print('REPORT', output, flush=True)
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=ROOT/'results/case2/joint_detour/p1_home_pre_grasp_seed7.json')
    parser.add_argument('--seed', type=int, default=7)
    parser.add_argument('--max-proposals', type=int, default=256)
    parser.add_argument('--max-nodes', type=int, default=64)
    parser.add_argument('--max-collision-checks', type=int, default=4096)
    parser.add_argument('--max-wall-time-s', type=float, default=30.)
    args = parser.parse_args()
    run(args.output, DetourBudget(seed=args.seed, max_proposals=args.max_proposals, max_nodes=args.max_nodes,
        max_collision_checks=args.max_collision_checks, max_wall_time_s=args.max_wall_time_s))
