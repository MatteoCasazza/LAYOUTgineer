"""Compare an isolated UR5e base candidate with the unchanged opposite layout."""
import copy
import importlib.util
import json
from pathlib import Path
import subprocess
import sys

import numpy as np
import pybullet as p

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'src'))
from thesis.benchmarks import case2_endpoint_ik as production
from thesis.benchmarks.case2_fanuc_proxy_pybullet import digest, temporary_derivative
from thesis.benchmarks.case2_static_pybullet import direct_connection, load_case2_static_scene

CANDIDATE = 'opposite_ur5e_shift20mm_candidate'
PROPOSAL_PATH = ROOT / 'results/case2/endpoint_ik/p6_opposite_independent_diagnostic.json'
BASELINE_PATH = ROOT / 'results/case2/endpoint_ik/endpoint_ik_opposite_report.json'
OUTPUT_PATH = ROOT / 'results/case2/endpoint_ik/opposite_ur5e_shift20mm_comparison.json'


def private_module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def candidate_api(proposal):
    """Use private module globals for pose lookup; never mutate production APIs."""
    helper = private_module('_case2_candidate_home', ROOT / 'scripts/case2/diagnostics/preview_case2_dual_robot_cell.py')
    api = private_module('_case2_candidate_endpoints', Path(production.__file__))
    original_lookup = helper.base_poses
    original = original_lookup('opposite')
    xyz = tuple(proposal['proposed_UR5e_base_xyz_m'])
    delta = np.array(proposal['translation_world_m'])
    if not np.array_equal(np.array(original[0][0]) + delta, np.array(xyz)):
        raise ValueError('Proposal translation and exact position disagree')
    if proposal['yaw_unchanged_rad'] != original[0][1][2] or xyz[2] != original[0][0][2]:
        raise ValueError('Only horizontal UR5e translation is authorized')
    if not np.isclose(np.linalg.norm(delta), .020, rtol=0, atol=1e-15):
        raise ValueError('Expected the diagnostic 20 mm proposal')
    candidate = ((xyz, original[0][1]), original[1])
    def lookup(layout):
        return candidate if layout == CANDIDATE else original_lookup(layout)
    helper.base_poses = lookup
    api.home_helpers = lambda: helper
    return api, helper


def footprint_domain(bounds, table_bounds):
    low, high = np.array(bounds)
    table_low, table_high = np.array(table_bounds)
    margins = np.r_[low[:2] - table_low[:2], table_high[:2] - high[:2]]
    return {'inside_table_xy': bool(np.all(margins >= 0)),
            'edge_margins_m_xmin_ymin_xmax_ymax': margins.tolist()}


def home_report(api, helper, layout, scene, loaded, robots):
    report = helper.inspect_configuration(layout, scene, loaded, robots)
    # The endpoint report's existing stable L6/mount policy also applies at HOME.
    report['Fanuc_raw_self_unexpected_pairs'] = copy.deepcopy(report['self_collision']['Fanuc']['unexpected_pairs'])
    report['self_collision']['Fanuc'] = api.corrected_endpoint_self_report(robots['Fanuc'], report['self_collision']['Fanuc'])
    report['summary']['self_unexpected_pairs']['Fanuc'] = report['self_collision']['Fanuc']['unexpected_pairs']
    for category in ('robot_table', 'robot_fixture_p0_sources', 'robot_robot'):
        report[category] = [api.compact_contacts(row) for row in report[category] if row['classification'] != 'clear_within_query']
    for label, collision in report['self_collision'].items():
        collision['queried_pair_count'] = len(collision['pairs'])
        collision['pairs'] = [api.compact_contacts(row) for row in collision['pairs'] if row['classification'] not in ('clear', 'clear_within_query')]
    table = next(obj for obj in scene['physical_objects'] if obj['name'] == 'table')
    table_bounds = api.object_bounds_components(table)[0]
    footprints = {}
    for label, state in robots.items():
        boxes = {name: p.getAABB(state['body'], index) for name, index in helper.physical_links(state).items()
                 if name in ('base', 'base_link') and p.getCollisionShapeData(state['body'], index)}
        if not boxes:
            raise ValueError(f'{label}: missing physical base footprint')
        bounds = [np.min([box[0] for box in boxes.values()], axis=0).tolist(),
                  np.max([box[1] for box in boxes.values()], axis=0).tolist()]
        footprints[label] = {'physical_base_link_AABBs_world_m': boxes, 'union_AABB_world_m': bounds,
                            'base_origin_on_table_top': helper.base_poses(layout)[0 if label == 'UR5e' else 1][0][2] == .75,
                            **footprint_domain(bounds, table_bounds)}
    a, b = [np.array(footprints[label]['union_AABB_world_m']) for label in ('UR5e', 'Fanuc')]
    overlap = np.minimum(a[1, :2], b[1, :2]) - np.maximum(a[0, :2], b[0, :2])
    report['table_and_base_domain'] = {'table_bounds_world_m': table_bounds, 'bases': footprints,
                                     'base_AABB_xy_overlap_m': overlap.tolist(),
                                     'base_footprints_separate': bool(np.any(overlap <= 0)),
                                     'footprint_policy': 'Conservative collision AABBs including Bullet margins; mounting contacts use unchanged bounded policy'}
    report['domain_PASS'] = all(row['inside_table_xy'] and row['base_origin_on_table_top'] for row in footprints.values()) and bool(np.any(overlap <= 0))
    report['static_HOME_PASS'] = all(report['summary'][key]['unexpected_penetration_pairs'] == 0 for key in ('robot_table', 'robot_fixture_p0_sources', 'robot_robot')) and all(not rows for rows in report['summary']['self_unexpected_pairs'].values())
    return report


def endpoint_key(row):
    return row['robot'], row['task'], row['variant'], row['endpoint']


def compare_endpoints(baseline, candidate):
    before = {endpoint_key(row): row for row in baseline}
    after = {endpoint_key(row): row for row in candidate}
    if len(before) != len(baseline) or len(after) != len(candidate) or before.keys() != after.keys():
        raise ValueError('Mismatched or duplicate endpoint identities')
    rows = []
    for key, old in before.items():
        new = after[key]
        if not np.array_equal(old['target_TCP_world'], new['target_TCP_world']):
            raise ValueError(f'Changed world target: {key}')
        old_free, new_free = old['status'] == production.FOUND, new['status'] == production.FOUND
        rows.append({'robot': key[0], 'task': key[1], 'variant': key[2], 'endpoint': key[3],
                     'baseline_status': old['status'], 'candidate_status': new['status'],
                     'regression': old_free and not new_free, 'improvement': not old_free and new_free,
                     'baseline_joints_rad': old.get('selected_solution'), 'candidate_joints_rad': new.get('selected_solution'),
                     'baseline_residual': old.get('selected_solution_residual'), 'candidate_residual': new.get('selected_solution_residual'),
                     'baseline_free_branch_count': old.get('collision_free_solution_count'),
                     'candidate_free_branch_count': new.get('collision_free_solution_count')})
    return {'endpoints': rows, 'regressions': [row for row in rows if row['regression']],
            'improvements': [row for row in rows if row['improvement']], 'world_targets_identical': True}


def counts(endpoints):
    return {status: sum(row['status'] == status for row in endpoints)
            for status in (production.FOUND, production.COLLISION, production.NOT_FOUND, production.ERROR)}


def run_comparison():
    branch = subprocess.check_output(['git', 'branch', '--show-current'], cwd=ROOT, text=True).strip()
    if branch != 'feature/case2-multi-robot-assembly':
        raise ValueError('Unexpected branch')
    ignored = subprocess.run(['git', 'check-ignore', '-q', str(OUTPUT_PATH)], cwd=ROOT)
    if ignored.returncode != 0:
        raise ValueError('Comparison output must be git-ignored')
    proposal_report = json.loads(PROPOSAL_PATH.read_text())
    historical = json.loads(BASELINE_PATH.read_text())
    api, helper = candidate_api(proposal_report['base_proposal'])
    production_poses = copy.deepcopy(production.home_helpers().POSES)
    immutable = {path.relative_to(ROOT).as_posix(): digest(path) for folder in (ROOT / 'src/thesis', ROOT / 'assets/case2')
                 for path in folder.rglob('*') if path.is_file() and '__pycache__' not in path.parts}
    helper_path = ROOT / 'scripts/case2/diagnostics/preview_case2_dual_robot_cell.py'
    immutable[helper_path.relative_to(ROOT).as_posix()] = digest(helper_path)
    scene = api.build_case2_static_scene('v2')
    tasks, frames = api.endpoint_tasks(scene)
    frames_before = copy.deepcopy(frames)
    records = {row['id']: row for row in json.loads((ROOT / frames['manifest_path']).read_text())['parts']}
    _, sweep = api.validated_cad_sweep(ROOT / frames['manifest_path'])
    tool_path = ROOT / json.loads((ROOT / 'assets/case2/task_frames/fanuc_lateral_candidates_v2.json').read_text())['tool_config']
    tool = json.loads(tool_path.read_text())
    if tool['cup_diameter_m'] != .012 or tool['flange_to_contact_m'] != .08:
        raise ValueError('Expected unchanged diameter 12 mm v2 tool')
    if api.SEARCH != historical['search_parameters']:
        raise ValueError('IK search policy changed since baseline report')
    for relative, expected in historical['input_sha256'].items():
        if digest(ROOT / relative) != expected:
            raise ValueError(f'Baseline input changed: {relative}')
    report = {'schema': 'case2_opposite_base_candidate_comparison_v1', 'branch': branch,
              'candidate_name': CANDIDATE, 'scene_version': 'v2', 'task_frame_version': 'v2',
              'Fanuc_tool_version': tool['tool_version'], 'tool_diameter_m': tool['cup_diameter_m'],
              'search_parameters': copy.deepcopy(api.SEARCH), 'collision_policy': copy.deepcopy(historical['collision_policy']),
              'baseline_report_path': BASELINE_PATH.relative_to(ROOT).as_posix(), 'baseline_report_sha256': digest(BASELINE_PATH),
              'proposal_report_path': PROPOSAL_PATH.relative_to(ROOT).as_posix(), 'proposal_report_sha256': digest(PROPOSAL_PATH),
              'exact_translation_world_m': proposal_report['base_proposal']['translation_world_m'],
              'input_sha256': immutable, 'layouts': {},
              'limits': ['Endpoint coverage only: no continuous paths, margin robustness or full-cycle validation.',
                         'Finite solver failure does not prove physical unreachability.',
                         'Existing mesh/proxy and named intentional/structural-contact policy is unchanged.']}
    source = helper.resolve_fanuc_inputs(Path.home() / 'Downloads/fanuc_crx_10ia_l.urdf', Path.home() / 'Downloads/visual.zip')
    with temporary_derivative(*source, tool_config_path=tool_path) as (path, metadata):
        temporary_dir = path.parent
        report['proxy_build'] = metadata
        for layout in ('opposite', CANDIDATE):
            with direct_connection() as client:
                loaded = load_case2_static_scene(scene)
                robots = helper.load_home_robots(layout, path, client)
                mapping = api.validate_mapping(layout, robots, tool)
                home = home_report(api, helper, layout, scene, loaded, robots)
                result = {'exact_base_poses': {label: {'position_m': list(pos), 'rpy_rad': list(rpy)} for label, (pos, rpy) in zip(('UR5e', 'Fanuc'), helper.base_poses(layout))},
                          'mapping': mapping, 'HOME': home, 'smoke': [], 'nominal_endpoints': [], 'Fanuc_P6_candidate_endpoints': []}
                report['layouts'][layout] = result
                for label, part in (('UR5e', 'P3'), ('Fanuc', 'P1')):
                    task = next(task for task in tasks if task['robot'] == label and task['part'] == part and task['variant'] == 'nominal')
                    for endpoint in ('grasp', 'place'):
                        result['smoke'].append(api.evaluate_endpoint(layout, scene, loaded, robots, task, endpoint, records))
                result['smoke_passed'] = all(row['status'] in (api.FOUND, api.COLLISION) for row in result['smoke'])
                if not result['smoke_passed']:
                    raise RuntimeError(f'{layout}: failed mapping/solver smoke')
                for task in tasks:
                    for endpoint in api.WAYPOINTS:
                        row = api.evaluate_endpoint(layout, scene, loaded, robots, task, endpoint, records)
                        result['nominal_endpoints' if task['variant'] == 'nominal' else 'Fanuc_P6_candidate_endpoints'].append(row)
                        print(layout, row['robot'], row['task'], row['variant'], endpoint, row['status'], flush=True)
                if len(result['nominal_endpoints']) != 42 or len(result['Fanuc_P6_candidate_endpoints']) != 6:
                    raise ValueError('Expected exactly 42 nominal plus 6 candidate endpoints')
                result['nominal_summary'] = counts(result['nominal_endpoints'])
                result['Fanuc_P6_candidate_summary'] = counts(result['Fanuc_P6_candidate_endpoints'])
                result['nominal_endpoint_coverage'] = 'nominal endpoint coverage PASS' if result['nominal_summary'][api.FOUND] == 42 else 'nominal endpoint coverage FAIL'
    baseline = report['layouts']['opposite']
    candidate = report['layouts'][CANDIDATE]
    report['nominal_comparison'] = compare_endpoints(baseline['nominal_endpoints'], candidate['nominal_endpoints'])
    report['Fanuc_P6_candidate_comparison'] = compare_endpoints(baseline['Fanuc_P6_candidate_endpoints'], candidate['Fanuc_P6_candidate_endpoints'])
    report['historical_baseline_comparison'] = compare_endpoints(historical['endpoints'], baseline['nominal_endpoints'] + baseline['Fanuc_P6_candidate_endpoints'])
    report['historical_baseline_statuses_reproduced'] = all(row['baseline_status'] == row['candidate_status'] for row in report['historical_baseline_comparison']['endpoints'])
    report['original_40_nominal_PASS_reproduced'] = baseline['nominal_summary'][api.FOUND] == 40
    report['P6_UR5e_new_branches'] = [row for row in report['nominal_comparison']['endpoints'] if row['robot'] == 'UR5e' and row['task'] == 'P6' and row['endpoint'] in ('pre_grasp', 'retreat_pick')]
    report['original_layout_registry_unchanged'] = production.home_helpers().POSES == production_poses and helper.POSES == production_poses and helper.CONFIGURATIONS == production.home_helpers().CONFIGURATIONS
    report['task_frames_unchanged'] = api.materialize_task_frames(scene, api.SPEC_V2_PATH) == frames_before
    report['immutable_inputs_unchanged'] = all(digest(ROOT / relative) == expected for relative, expected in immutable.items())
    report['cleanup'] = {'temporary_directory_removed': not temporary_dir.exists(), 'clients_disconnected': not bool(p.isConnected(0))}
    if not all((report['original_layout_registry_unchanged'], report['task_frames_unchanged'], report['immutable_inputs_unchanged'], *report['cleanup'].values())):
        raise RuntimeError('Isolation or cleanup verification failed')
    report['diagnostic_script_sha256'] = digest(Path(__file__))
    OUTPUT_PATH.write_text(json.dumps(report, indent=2, allow_nan=False) + '\n', encoding='utf-8')
    print('CANDIDATE', candidate['nominal_endpoint_coverage'], candidate['nominal_summary'], flush=True)
    print('FANUC_P6_CANDIDATE', candidate['Fanuc_P6_candidate_summary'], flush=True)
    print('REGRESSIONS', len(report['nominal_comparison']['regressions']), flush=True)
    print('REPORT', OUTPUT_PATH, flush=True)
    return report


if __name__ == '__main__':
    run_comparison()
