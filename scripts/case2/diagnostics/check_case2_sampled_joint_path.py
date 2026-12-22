"""DIRECT P1/P3 nominal sampled-chain diagnostic on the isolated 42/42 base candidate."""
import argparse
import copy
import json
from pathlib import Path
import runpy
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'src'))
import pybullet as p
from thesis.benchmarks.case2_sampled_joint_path import search_task, TaskScene, MAX_JOINT_STEP_RAD, MIN_INTERVALS
from thesis.benchmarks.case2_fanuc_proxy_pybullet import temporary_derivative, digest
from thesis.benchmarks.case2_static_pybullet import direct_connection, load_case2_static_scene

OUTPUT = ROOT / 'results/case2/sampled_joint_path/p1_p3_candidate_report.json'


def compact_report(report):
    """Deduplicate static proofs and exactly reconstructible poses, preserving rejection witnesses."""
    import numpy as np
    summary_keys = {'links', 'pair', 'classification', 'category', 'object', 'contact_count',
                    'minimum_distance_m', 'max_penetration_m', 'legacy_endpoint_classification', 'endpoint_mount_policy_version'}
    for task in report['tasks']:
        inventory = {row['endpoint']: row for row in task['endpoint_inventory']}
        for key, endpoint in (('source_part_world_transform', 'pre_grasp'), ('goal_part_world_transform', 'place')):
            if key not in task:
                attempts = inventory[endpoint]['attempts']
                task[key] = attempts[0]['snapshot']['piece_state']['part_world_transform']
        static = task.get('passive_static_HOME_report')
        def normalize(snapshot, full=False, edge=None):
            nonlocal static
            if snapshot is None:
                return
            context = snapshot['piece_state']
            cached = context.get('other_robot_HOME_collision')
            if cached is not None and 'static_report_ref' not in cached:
                if static is None:
                    static = cached
                if static != cached:
                    raise ValueError('Passive static report changed: cannot deduplicate')
                context['other_robot_HOME_collision'] = {'static_report_ref': 'task.passive_static_HOME_report',
                                                        'unexpected': cached['unexpected']}
            if full or not snapshot['collision_free']:
                return
            details = snapshot['collisions']
            for field in ('contacts', 'self_contacts'):
                if field in details:
                    details[field] = [{key: value for key, value in row.items() if key in summary_keys} for row in details[field]]
            raw = context.get('part_world_transform')
            if raw is None or edge is None:
                return
            if edge['object_phase'] == 'carried':
                expected = np.array(snapshot['TCP_world']) @ np.array(edge['T_TCP_part'])
                reference = 'TCP_world @ edge.T_TCP_part'
            else:
                reference = 'task.goal_part_world_transform' if edge['object_phase'] == 'released' else 'task.source_part_world_transform'
                expected = task['goal_part_world_transform' if edge['object_phase'] == 'released' else 'source_part_world_transform']
            # Omit only exactly equal reconstructed numeric matrices; no tolerance or rounding.
            if np.array_equal(raw, expected):
                del context['part_world_transform']
                context['part_world_transform_rule'] = reference
        for row in task['endpoint_inventory']:
            for trial in row['attempts']:
                normalize(trial['snapshot'], full=True)
        for edge in task['explored_edges']:
            for snapshot in edge['samples']:
                normalize(snapshot, edge=edge)
            normalize(edge['first_failed_sample'], full=True)
            if 'boundary_event' in edge:
                normalize(edge['boundary_event']['snapshot'], full=True)
        if task['first_failure'] is not None:
            normalize(task['first_failure']['sample'], full=True)
        task['passive_static_HOME_report'] = static
    report['storage_policy'] = 'Every sampled joint/TCP state retained without rounding. Passing contacts store original count/minimum/classification summaries; rejected, endpoint and closure/release snapshots keep full witnesses. Passive static HOME proof stored once per task. Passing piece matrices omitted only if exactly reconstructible from retained matrices/references.'
    return report

def run_diagnostic(max_step=MAX_JOINT_STEP_RAD, endpoints_only=False, p3_p0_cad_fallback=False, release_policy=None):
    if subprocess.check_output(['git', 'branch', '--show-current'], cwd=ROOT, text=True).strip() != 'feature/case2-multi-robot-assembly':
        raise ValueError('Unexpected branch')
    if subprocess.run(['git', 'check-ignore', '-q', str(OUTPUT)], cwd=ROOT).returncode:
        raise ValueError('Report must be ignored')
    setup = runpy.run_path(str(ROOT / 'scripts/case2/diagnostics/check_case2_base_translation_candidate.py'))
    proposal = json.loads(setup['PROPOSAL_PATH'].read_text())
    previous = json.loads(setup['OUTPUT_PATH'].read_text())
    prior_candidate = previous['layouts'][previous['candidate_name']]
    if prior_candidate['nominal_endpoint_coverage'] != 'nominal endpoint coverage PASS':
        raise ValueError('Expected recorded 42/42 candidate')
    api, helper = setup['candidate_api'](proposal['base_proposal'])
    registry = copy.deepcopy(helper.POSES)
    protected = {relative: digest(ROOT / relative) for relative in previous['input_sha256']}
    if protected != previous['input_sha256']:
        raise ValueError('Endpoint comparison inputs have changed')
    protected['src/thesis/benchmarks/case2_sampled_joint_path.py'] = digest(ROOT / 'src/thesis/benchmarks/case2_sampled_joint_path.py')
    scene = api.build_case2_static_scene('v2')
    tasks, frames = api.endpoint_tasks(scene)
    frames_before = copy.deepcopy(frames)
    records = {r['id']: r for r in json.loads((ROOT / frames['manifest_path']).read_text())['parts']}
    sweep_path, sweep = api.validated_cad_sweep(ROOT / frames['manifest_path'])
    tool_path = ROOT / json.loads((ROOT / 'assets/case2/task_frames/fanuc_lateral_candidates_v2.json').read_text())['tool_config']
    tool = json.loads(tool_path.read_text())
    if tool['cup_diameter_m'] != .012:
        raise ValueError('Expected v2 diameter 12 mm tool')
    report = {'schema': 'case2_P1_P3_sampled_joint_path_v1', 'scene_version': 'v2', 'frame_version': 'v2',
              'layout': setup['CANDIDATE'], 'exact_base_poses': prior_candidate['exact_base_poses'],
              'endpoint_search_parameters': copy.deepcopy(api.SEARCH),
              'Fanuc_tool_version': tool['tool_version'], 'tool_diameter_m': tool['cup_diameter_m'],
              'sampling': {'max_joint_step_rad': max_step, 'minimum_intervals': MIN_INTERVALS,
                           'interval_rule': 'max(10, ceil(max_abs_joint_delta / max_joint_step)); include alpha=0 and 1; stop edge at first failed sample',
                           'interpolation': 'Existing Case 1 validate_segment_motion linear joint interpolation and FROM tool state; adapter adds sample zero and closure/release checks'},
              'branch_policy': 'All analytic branches / all deterministic Fanuc seeds; nearest exact in-limit 2pi representation from predecessor using Case 1 helper; deterministic L1-ordered chain search with edge cache; actual grasp attachment retained per history',
              'passive_static_reuse': 'Passive HOME self and static-environment report cached per task; moving own piece still checked against passive robot by existing part_environment at every sample. Passive joints asserted HOME; all other scene poses restored to the same predecessor/source state.',
              'object_policy': 'Predecessors installed at manifest goals throughout each independent task. Actual TCP-to-piece captured at grasp; carried world pose = actual TCP times fixed attachment. Release snaps to deterministic manifest goal after checking rigid closure residual. No dynamics.',
              'contact_policy': copy.deepcopy(previous['collision_policy']),
              'placement_sampling_policy': 'Carried intermediate poses, including pre-release place, receive no CAD seating exemption. Only released exact manifest pose uses documented nominal product seating; unresolved concave bounds remain a rejection.',
              'case1_routines_inspected': ['closest_equivalent_configuration', 'make_transition_candidates', 'validate_analytic_edge', 'validate_segment_motion', 'attach_object_to_ee', 'update_carried_object_pose', 'validate_return_home_edge'],
              'case1_routines_reused': ['closest_equivalent_configuration', 'joint_motion_l1', 'validate_segment_motion', 'combine_collision_results'],
              'case1_adaptation_reason': 'Case 1 uses COM attachment frames, broad carried-object exclusions and dynamic release settling; Case 2 requires documented TCP, link-scoped contacts, stationary passive robot and deterministic manifest release.',
              'status_definitions': {'sampled_joint_path_found': 'One complete coherent chain passed all recorded samples and boundary checks.',
                                     'endpoints_only': 'Endpoint inventory executed; segment search explicitly disabled.',
                                     'no_sampled_joint_path_found': 'No complete chain found in this finite endpoint/representation and linear interpolation search.'},
              'limits': ['Sampled checks do not certify between-sample clearance, alternative paths, margin robustness or complete assembly cycle.',
                         'A failed joint interpolation does not prove that no other path exists.',
                         'No planner, scheduling, concurrency, evaluator integration, optimizer or eligibility changes.'],
              'input_sha256': protected, 'CAD_sweep_reference': {'path': sweep_path.relative_to(ROOT).as_posix(), 'sha256': digest(sweep_path)}, 'tasks': []}
    sources = helper.resolve_fanuc_inputs(Path.home() / 'Downloads/fanuc_crx_10ia_l.urdf', Path.home() / 'Downloads/visual.zip')
    with temporary_derivative(*sources, tool_config_path=tool_path) as (path, metadata):
        temporary_dir = path.parent
        report['proxy_build'] = metadata
        for part in ('P1', 'P3'):
            with direct_connection() as client:
                loaded = load_case2_static_scene(scene)
                robots = helper.load_home_robots(setup['CANDIDATE'], path, client)
                mapping = api.validate_mapping(setup['CANDIDATE'], robots, tool)
                task = next(t for t in tasks if t['part'] == part and t['variant'] == 'nominal')
                world = TaskScene(api, scene, loaded, robots, task, records)
                print('START', part, 'installed', world.installed, flush=True)
                if p3_p0_cad_fallback or release_policy:
                    from case2_p3_p0_cad_fallback import CADWorker, P3AssemblyFallback, search_with_fallback
                    worker = CADWorker()
                    if release_policy:
                        from case2_exact_goal_release import NamedCADCache
                        cad = NamedCADCache(worker)
                    else:
                        cad = worker
                    fallback = P3AssemblyFallback(cad)
                    try:
                        result = search_with_fallback(world, fallback, max_step, endpoints_only, release_policy)
                        result['P3_P0_CAD_fallback_statistics'] = fallback.stats()
                        if release_policy:
                            result['CAD_statistics'] = cad.stats()
                    finally:
                        worker.close()
                else:
                    result = search_task(world, max_step, endpoints_only)
                result['mapping'] = mapping
                result['source_part_world_transform'] = task['source_part_world_transform']
                result['goal_part_world_transform'] = task['goal_part_world_transform']
                report['tasks'].append(result)
                print('RESULT', part, result['status'], 'endpoint candidates', [row['candidate_count'] for row in result['endpoint_inventory']], 'edges', len(result['explored_edges']), flush=True)
    report['protected_inputs_unchanged'] = all(digest(ROOT / relative) == expected for relative, expected in protected.items())
    report['original_layouts_unchanged'] = helper.POSES == registry
    report['task_frames_unchanged'] = api.materialize_task_frames(scene, api.SPEC_V2_PATH) == frames_before
    report['cleanup'] = {'temporary_directory_removed': not temporary_dir.exists(), 'clients_disconnected': not bool(p.isConnected(0))}
    if not all((report['protected_inputs_unchanged'], report['original_layouts_unchanged'], report['task_frames_unchanged'], *report['cleanup'].values())):
        raise RuntimeError('Input isolation or cleanup failed')
    if p3_p0_cad_fallback:
        report['placement_sampling_policy'] += ' Opt-in diagnostic fallback only for carried P3-P0/P1 with installed assembly predecessors; P3-P2 remains rejection-only: valid STEP common volume zero clears this pair/sample; positive rejects; failure remains unresolved.'
    if release_policy:
        report['release_policy'] = release_policy
        report['object_policy'] = 'Fixed TCP attachment for every intermediate carried sample. Final PLACE checks robot/tool/joints and FK, records the transported witness and full pose difference, then assigns exact manifest goal and opens tool. Post-release collisions and named CAD pairs decide the event. Pose residual is recorded without a snap tolerance.'
        report['placement_sampling_policy'] = 'At alpha<1 rigid carry with all collisions blocking. Final PLACE is a robot/tool/joints/FK gate, followed by exact manifest goal, open tool and post-release collision checks; named P3-P0/P1/P2 CAD checks are mandatory at goal, not nominal seating exemptions.'
    output = OUTPUT.with_name('p1_p3_exact_goal_release_report.json') if release_policy else OUTPUT.with_name('p1_p3_candidate_cad_fallback_report.json') if p3_p0_cad_fallback else OUTPUT
    if subprocess.run(['git', 'check-ignore', '-q', str(output)], cwd=ROOT).returncode:
        raise ValueError('Report must be ignored')
    output.parent.mkdir(parents=True, exist_ok=True)
    compact_report(report)
    report['output_formatter_sha256'] = digest(Path(__file__))
    output.write_text(json.dumps(report, separators=(',', ':'), allow_nan=False) + '\n', encoding='utf-8')
    print('REPORT', output, flush=True)
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--max-joint-step-rad', type=float, default=MAX_JOINT_STEP_RAD)
    parser.add_argument('--endpoints-only', action='store_true')
    parser.add_argument('--p3-p0-cad-fallback', '--p3-assembly-cad-fallback', dest='p3_p0_cad_fallback', action='store_true')
    parser.add_argument('--release-policy', choices=('deterministic_exact_goal_pose',))
    args = parser.parse_args()
    run_diagnostic(args.max_joint_step_rad, args.endpoints_only, args.p3_p0_cad_fallback, args.release_policy)
