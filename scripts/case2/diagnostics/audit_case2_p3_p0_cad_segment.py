"""Replay one recorded P3 placement edge; STEP Boolean audit, never an IK search.

Run replay in vlmgineer, then cad in thesis-cad; fallback replays only the recorded edge with the scoped CAD worker. Reports are ignored.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import runpy
import subprocess
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
SOURCE = ROOT / 'results/case2/sampled_joint_path/p1_p3_candidate_report.json'
REPLAY = ROOT / 'results/case2/sampled_joint_path/p3_p0_segment_replay.json'
OUTPUT = ROOT / 'results/case2/sampled_joint_path/p3_p0_cad_segment_report.json'
CAD = ROOT / 'assets/case2/electronic_control_box/v2_1_1'


def digest(path):
    with Path(path).open('rb') as stream:
        hasher = hashlib.sha256()
        for block in iter(lambda: stream.read(1024*1024), b''):
            hasher.update(block)
        return hasher.hexdigest()


def write_report(path, data):
    if subprocess.run(['git', 'check-ignore', '-q', str(path)], cwd=ROOT).returncode:
        raise ValueError('Diagnostic output must be ignored')
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + '\n', encoding='utf-8')


def selected_edge(report):
    task = next(t for t in report['tasks'] if t['part'] == 'P3')
    index = task['first_failure']['edge_index']
    edge = task['explored_edges'][index]
    if (edge['from'], edge['to'], edge['object_phase']) != ('pre_place', 'place', 'carried'):
        raise ValueError('Expected the recorded carried placement rejection')
    failure = edge['first_failed_sample']
    if failure['alpha'] != .6 or not any(i.get('pair') == ['P3', 'P0'] for i in failure['collisions']['unexpected']):
        raise ValueError('Unexpected rejection witness')
    return task, index, edge


def joint_samples(edge):
    # Identical scalar arithmetic to Case 1 validate_segment_motion; no IK calls.
    start, end = (edge[k]['joint_solution'] for k in ('from_candidate', 'to_candidate'))
    n = edge['interval_count']
    return [(i / n, [(1.0-i/n)*a + (i/n)*b for a, b in zip(start, end)]) for i in range(n+1)]


def carried_pose(tcp, attachment):
    return np.asarray(tcp) @ np.asarray(attachment)


def assembly_pose_mm(world_pose, world_assembly):
    result = np.linalg.inv(world_assembly) @ world_pose
    result[:3, 3] *= 1000  # Local STEP vertices already in mm: scale translation only.
    return result


def replay(with_fallback=False, assembly_fallback=False, release_policy=None):
    sys.path.insert(0, str(ROOT / 'src'))
    from thesis.benchmarks.case2_sampled_joint_path import TaskScene
    from thesis.benchmarks.case2_fanuc_proxy_pybullet import temporary_derivative
    from thesis.benchmarks.case2_static_pybullet import direct_connection, load_case2_static_scene
    from thesis.benchmarks.case2_task_frames import manifest_transform
    if subprocess.check_output(['git', 'branch', '--show-current'], cwd=ROOT, text=True).strip() != 'feature/case2-multi-robot-assembly':
        raise ValueError('Unexpected branch')
    report = json.loads(SOURCE.read_text())
    task, index, edge = selected_edge(report)
    protected = report['input_sha256']
    if any(digest(ROOT / f) != h for f, h in protected.items()):
        raise ValueError('Recorded simulation/CAD inputs changed')
    sweep = ROOT / report['CAD_sweep_reference']['path']
    if digest(sweep) != report['CAD_sweep_reference']['sha256']:
        raise ValueError('CAD sweep reference changed')
    setup = runpy.run_path(str(ROOT / 'scripts/case2/diagnostics/check_case2_base_translation_candidate.py'))
    api, helper = setup['candidate_api'](json.loads(setup['PROPOSAL_PATH'].read_text())['base_proposal'])
    for label, number in (('UR5e', 0), ('Fanuc', 1)):
        xyz, rpy = helper.base_poses(setup['CANDIDATE'])[number]
        if list(xyz) != report['exact_base_poses'][label]['position_m'] or list(rpy) != report['exact_base_poses'][label]['rpy_rad']:
            raise ValueError('Exact recorded base configuration changed')
    scene = api.build_case2_static_scene('v2')
    tasks, frames = api.endpoint_tasks(scene)
    current_task = next(t for t in tasks if t['part'] == 'P3' and t['variant'] == 'nominal')
    records = {r['id']: r for r in json.loads((ROOT / frames['manifest_path']).read_text())['parts']}
    world_assembly = np.array(scene['goal_transforms']['P0']) @ np.linalg.inv(manifest_transform(records['P0']))
    saved = {s['sample_index']: s for s in edge['samples']}
    data = {'schema': 'case2_P3_P0_recorded_edge_CAD_audit_v1', 'source_report': str(SOURCE.relative_to(ROOT)),
            'source_report_sha256': digest(SOURCE), 'input_sha256': protected,
            'CAD_sweep_reference': report['CAD_sweep_reference'], 'exact_base_poses': report['exact_base_poses'],
            'edge_index': index, 'from_candidate': edge['from_candidate'], 'to_candidate': edge['to_candidate'],
            'T_TCP_part': edge['T_TCP_part'], 'interval_count': edge['interval_count'],
            'max_joint_step_rad': edge['max_joint_step_rad'], 'recorded_stop_alpha': .6,
            'world_assembly_transform_m': world_assembly.tolist(), 'P0_world_transform_m': scene['goal_transforms']['P0'],
            'P0_assembly_transform_mm': assembly_pose_mm(scene['goal_transforms']['P0'], world_assembly).tolist(),
            'installed_parts': task['installed_predecessors_at_all_samples'], 'object_phase': 'carried; no release snap',
            'nominal_goal_P3_world_m': current_task['goal_part_world_transform'], 'samples': [],
            'scope': 'Only first rejected placement branch, all 11 planned samples; no endpoint IK or chain search. No changes to evaluator or collision policies.'}
    sources = helper.resolve_fanuc_inputs(Path.home() / 'Downloads/fanuc_crx_10ia_l.urdf', Path.home() / 'Downloads/visual.zip')
    tool = ROOT / 'assets/case2/fanuc_proxy/v2/fanuc_vacuum_tool_v2.json'
    with temporary_derivative(*sources, tool_config_path=tool) as (path, metadata):
        if metadata != report['proxy_build']:
            raise ValueError('Fanuc source hashes/proxy build differ from recorded run')
        data['proxy_build'] = metadata
        tempdir = path.parent
        with direct_connection() as client:
            loaded = load_case2_static_scene(scene)
            robots = helper.load_home_robots(setup['CANDIDATE'], path, client)
            world = TaskScene(api, scene, loaded, robots, current_task, records)
            world.reset('carried')
            a = np.array(current_task['waypoints']['pre_place']['world_transform'])
            b = np.array(current_task['waypoints']['place']['world_transform'])
            for i, (alpha, q) in enumerate(joint_samples(edge)):
                snapshot = world.check(q, 'carried', True, np.array(edge['T_TCP_part']), closed=True)
                tcp = np.array(snapshot['TCP_world'])
                part = carried_pose(tcp, edge['T_TCP_part'])
                residual = None
                if i in saved:
                    old = saved[i]
                    old_part = old['piece_state'].get('part_world_transform', carried_pose(old['TCP_world'], edge['T_TCP_part']))
                    residual = {'joints_max_abs_rad': float(np.max(np.abs(np.array(q)-old['joints_rad']))),
                                'TCP': api.pose_error(tcp, old['TCP_world']), 'P3': api.pose_error(part, old_part),
                                'TCP_matrix_max_abs': float(np.max(np.abs(tcp-old['TCP_world']))),
                                'P3_matrix_max_abs': float(np.max(np.abs(part-old_part))),
                                'unexpected_query_matches': snapshot['collisions']['unexpected'] == old['collisions']['unexpected']}
                    # Recorded samples must reproduce exactly, not pass a new tolerance.
                    if residual['joints_max_abs_rad'] != 0 or residual['TCP_matrix_max_abs'] != 0 or residual['P3_matrix_max_abs'] != 0 or not residual['unexpected_query_matches']:
                        raise ValueError(f'Recorded sample {i} does not reproduce exactly: {residual}')
                nominal_tcp = a.copy()
                nominal_tcp[:3, 3] = (1-alpha)*a[:3, 3] + alpha*b[:3, 3]
                nominal_part = nominal_tcp @ world.nominal_attachment
                data['samples'].append({'sample_index': i, 'alpha': alpha, 'recorded_previously': i in saved,
                    'joints_rad': q, 'TCP_world_m': tcp.tolist(), 'P3_world_m': part.tolist(),
                    'P3_assembly_mm': assembly_pose_mm(part, world_assembly).tolist(),
                    'nominal_vertical_TCP_world_m': nominal_tcp.tolist(), 'nominal_vertical_P3_world_m': nominal_part.tolist(),
                    'nominal_vertical_P3_assembly_mm': assembly_pose_mm(nominal_part, world_assembly).tolist(),
                    'actual_minus_nominal_translation_mm': (1000*(part[:3,3]-nominal_part[:3,3])).tolist(),
                    'recorded_replay_residual': residual, 'PyBullet_unexpected': snapshot['collisions']['unexpected'],
                    'within_limits': snapshot['within_limits'], 'Fanuc_HOME': snapshot['piece_state']['other_robot_HOME']})
            if with_fallback:
                from case2_p3_p0_cad_fallback import CADWorker, P3P0Fallback, P3AssemblyFallback, CADFallbackWorld
                from thesis.benchmarks.case2_sampled_joint_path import validate_edge
                worker = CADWorker()
                if release_policy:
                    from case2_exact_goal_release import NamedCADCache, validate_edge as release_edge
                    cad = NamedCADCache(worker)
                    fallback = P3AssemblyFallback(cad)
                else:
                    fallback = P3AssemblyFallback(worker) if assembly_fallback else P3P0Fallback(worker)
                try:
                    adapted = CADFallbackWorld(world, fallback)
                    if release_policy:
                        result = release_edge(adapted, edge['from_candidate'], edge['to_candidate'], np.array(edge['T_TCP_part']), cad=cad)
                    else:
                        result = validate_edge(adapted, edge['from_candidate'], edge['to_candidate'], np.array(edge['T_TCP_part']))
                    if result['interval_count'] != edge['interval_count']:
                        raise ValueError('Changed sampling density')
                    for new, old in zip(result['samples'], data['samples']):
                        if new['joints_rad'] != old['joints_rad'] or new['TCP_world'] != old['TCP_world_m']:
                            raise ValueError('Fallback replay changed sample')
                    data['fallback_edge'] = result
                    data['fallback_carried_samples_pass'] = len(result['samples']) == 11 and all(s['collision_free'] for s in result['samples'])
                    data['next_blocking_control'] = None if result['segment_ok'] else {
                        'reason': result.get('boundary_failure_reason', 'remaining_sample_rejections'),
                        'alpha': result['first_failed_sample']['alpha'],
                        'unexpected': result['first_failed_sample']['collisions']['unexpected'],
                        'release_reached': 'boundary_event' in result,
                        'sample': result['first_failed_sample'],
                        'release_closure_residual': result.get('release_closure_residual')}
                    # Exercise exact-pose reuse without advancing to a new edge.
                    witness = result['samples'][6]
                    if not release_policy:
                        adapted.check(witness['joints_rad'], 'carried', True, np.array(edge['T_TCP_part']), True)
                    data['fallback_statistics'] = fallback.stats()
                    data['fallback_statistics']['cache_probe_requests'] = 0 if release_policy else 1
                    data['fallback_scope'] = 'Only carried P3-P0 unresolved concave bounds. All 11 joint samples replayed; no subsequent edge or endpoint IK search. Release checked only if all carried samples pass.'
                    if assembly_fallback:
                        data['fallback_scope'] = 'Only carried P3 and installed assembly P0/P1 may clear on valid CAD zero. P2 diagnostics may only confirm collision or retain unresolved; no clearance exemption.'
                        for pid in ('P1', 'P2'):
                            expected = world.scene['goal_transforms'][pid]
                            data['installed_' + pid + '_world_m'] = expected
                    if release_policy:
                        data['release_policy'] = release_policy
                        data['CAD_statistics'] = cad.stats()
                        data['fallback_scope'] = 'Rigid carry at alpha<1. At final PLACE: robot/tool/joint/FK gate, exact manifest goal and open tool, full post-release state with CAD P3-P0/P1/P2. Transported endpoint is a separate witness, not a carried clearance claim.'
                        data['pre_event_intermediate_samples_pass'] = all(s['collision_free'] for s in result['samples'][:-1])
                        data['all_carried_witnesses_collision_free'] = data['pre_event_intermediate_samples_pass'] and result['boundary_event']['pre_release_carried_snapshot']['collision_free'] if 'boundary_event' in result else False
                        del data['fallback_carried_samples_pass']
                        data['scope'] = 'Only the recorded edge with explicit diagnostic deterministic_exact_goal_pose policy. No IK/chain search or general validator changes.'
                        data['release_implementation_sha256'] = digest(Path(__file__).with_name('case2_exact_goal_release.py'))
                finally:
                    worker.close()
    data['protected_inputs_unchanged'] = all(digest(ROOT / f) == h for f,h in protected.items())
    data['temporary_directory_removed'] = not tempdir.exists()
    data['source_report_unchanged'] = digest(SOURCE) == data['source_report_sha256']
    if not all(data[k] for k in ('protected_inputs_unchanged', 'temporary_directory_removed', 'source_report_unchanged')):
        raise ValueError('Isolation failed')
    target = REPLAY.with_name('p3_exact_goal_release_edge_report.json') if release_policy else REPLAY.with_name('p3_assembly_fallback_edge_report.json') if assembly_fallback else REPLAY.with_name('p3_p0_fallback_edge_report.json') if with_fallback else REPLAY
    write_report(target, data)
    if with_fallback:
        print('FALLBACK', data.get('pre_event_intermediate_samples_pass', data.get('fallback_carried_samples_pass')), 'EDGE', data['fallback_edge']['segment_ok'], 'NEXT', (data['next_blocking_control'] or {}).get('reason'), 'STATS', data['fallback_statistics'], flush=True)
    print('Replayed', len(data['samples']), 'samples; exactly matched', len(saved), 'recorded samples', flush=True)


def move_step(shape, matrix):
    import cadquery as cq
    # gp_Trsf accepts a rigid 3x4 matrix; no scaling of STEP vertices.
    from OCP.gp import gp_Trsf
    tr = gp_Trsf()
    tr.SetValues(*np.asarray(matrix)[:3, :].reshape(-1).tolist())
    return shape.moved(cq.Location(tr))


def boolean_common(moving, obstacle):
    import cadquery as cq
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
    try:
        op = BRepAlgoAPI_Common(moving.wrapped, obstacle.wrapped)
        op.SetRunParallel(False)
        op.Build()
        if not op.IsDone():
            raise ValueError('Boolean IsDone false')
        common = cq.Shape.cast(op.Shape())
        volume = abs(common.Volume())
        valid = common.isValid()
        if not valid or not math.isfinite(volume) or volume > min(abs(moving.Volume()), abs(obstacle.Volume())):
            raise ValueError('Invalid common or non-finite/out-of-bounds volume')
        return {'reliable': True, 'intersection_volume_mm3': volume, 'common_valid': valid,
                'common_solid_count': len(common.Solids()), 'IsDone': True, 'kernel_fuzzy_value_mm': op.FuzzyValue()}
    except Exception as exc:
        return {'reliable': False, 'intersection_volume_mm3': None, 'error': f'{type(exc).__name__}: {exc}'}


def shape_bounds(shape):
    box = shape.BoundingBox()
    return [[box.xmin, box.ymin, box.zmin], [box.xmax, box.ymax, box.zmax]]


def audit_pair(moving, obstacle):
    forward, reverse = boolean_common(moving, obstacle), boolean_common(obstacle, moving)
    reliable = forward['reliable'] and reverse['reliable']
    if reliable:
        reliable = (forward['intersection_volume_mm3'] > 0) == (reverse['intersection_volume_mm3'] > 0)
    return {'reliable': reliable, 'intersection_volume_mm3': forward['intersection_volume_mm3'] if reliable else None,
            'forward': forward, 'reverse': reverse,
            'moving_AABB_mm': shape_bounds(moving) if reliable else None,
            'obstacle_AABB_mm': shape_bounds(obstacle) if reliable else None,
            'classification': 'unresolved' if not reliable else 'CAD_volumetric_collision' if forward['intersection_volume_mm3'] > 0 else 'no_CAD_volumetric_intersection'}


def cad_audit():
    import cadquery as cq
    import OCP
    data = json.loads(REPLAY.read_text())
    if digest(SOURCE) != data['source_report_sha256'] or any(digest(ROOT / f) != h for f,h in data['input_sha256'].items()):
        raise ValueError('Source or protected inputs changed after replay')
    sweep_path = ROOT / data['CAD_sweep_reference']['path']
    if digest(sweep_path) != data['CAD_sweep_reference']['sha256']:
        raise ValueError('CAD sweep changed')
    sweep = json.loads(sweep_path.read_text())
    for f,h in sweep['input_sha256'].items():
        if digest(CAD / f) != h:
            raise ValueError(f'Stale sweep input: {f}')
    if sweep['status'] != 'PASS' or sweep['positive_intersection_allowance_mm3'] != 0:
        raise ValueError('Unexpected CAD reference')
    records = {r['id']:r for r in json.loads((CAD / 'design_manifest.json').read_text())['parts']}
    shapes, imports = {}, {}
    for pid in ('P0','P3'):
        record = records[pid]
        path = CAD / record['files']['step']
        solids = cq.importers.importStep(str(path)).solids().vals()
        if len(solids) != 1 or not solids[0].isValid():
            raise ValueError(f'{pid}: invalid STEP solid')
        shape = solids[0]
        volume = shape.Volume()
        if abs(volume-record['volume_mm3']) > max(1e-6, record['volume_mm3']*1e-7):
            raise ValueError(f'{pid}: STEP volume mismatch')
        shapes[pid] = shape
        imports[pid] = {'path': path.relative_to(ROOT).as_posix(), 'sha256': digest(path),
                        'valid': True, 'solid_count': 1, 'volume_mm3': volume, 'manifest_volume_mm3': record['volume_mm3']}
    obstacle = move_step(shapes['P0'], data['P0_assembly_transform_mm'])
    data['CAD_method'] = {'CAD_version': 'V2.1.1', 'cadquery_version': cq.__version__, 'OCP_version': OCP.__version__,
        'imports': imports, 'coordinate_convention': 'STEP local mm; T_assembly_part = inv(T_world_assembly) @ T_world_part; translation multiplied by 1000 only. P0 remains installed.',
        'Boolean': 'OpenCascade BRepAlgoAPI_Common, both argument orders, IsDone and common validity checked; no AABB shortcut, no fuzzy override',
        'positive_intersection_allowance_mm3': 0.0, 'reliability': 'Valid imported solids and finite bounded valid commons in both orders; inconsistent positive/zero classifications are unresolved.',
        'precision_limit': 'Floating-point B-rep computations, same default kernel tolerance as CAD validator; no continuous collision certificate.'}
    data['nominal_vertical_reference'] = next(p for p in sweep['parts'] if p['part_id']=='P3')
    for row in data['samples']:
        row['CAD_P3_P0'] = audit_pair(move_step(shapes['P3'], row['P3_assembly_mm']), obstacle)
        row['CAD_nominal_vertical_P3_P0'] = audit_pair(move_step(shapes['P3'], row['nominal_vertical_P3_assembly_mm']), obstacle)
        print('alpha', row['alpha'], 'actual', row['CAD_P3_P0']['intersection_volume_mm3'], 'nominal', row['CAD_nominal_vertical_P3_P0']['intersection_volume_mm3'], flush=True)
    first = next((r for r in data['samples'] if r['CAD_P3_P0']['reliable'] and r['CAD_P3_P0']['intersection_volume_mm3'] > 0), None)
    data['first_positive_intersection'] = None if first is None else {k:first[k] for k in ('sample_index','alpha','TCP_world_m','P3_world_m','CAD_P3_P0')}
    witness = next(r for r in data['samples'] if r['alpha']==.6)
    data['rejection_alpha_0_6_diagnosis'] = ('unresolved_CAD_verification' if not witness['CAD_P3_P0']['reliable'] else 'effective_CAD_collision' if witness['CAD_P3_P0']['intersection_volume_mm3'] > 0 else 'PyBullet_concave_query_ambiguity_without_CAD_volumetric_intersection')
    data['segment_CAD_result'] = ('unresolved_CAD_verification' if any(not r['CAD_P3_P0']['reliable'] for r in data['samples']) else 'effective_CAD_collision' if first else 'no_CAD_volumetric_intersection_at_all_11_samples')
    data['rejection_query_provenance'] = ('case2_endpoint_ik.part_environment: overlapping component bounds against a mesh emit unresolved_concave_part_environment before getClosestPoints; this witness contains no measured P3-P0 penetration. CAD audit does not override the evaluator rejection.')
    data['nominal_comparison_scope'] = 'Archived reference: 195 poses, lift 48.4 mm, <=0.25 mm spacing, P0/P1/P2 installed, PASS. New comparison: 11 Cartesian vertical nominal poses, lift 100 mm; upper part beyond archived sweep checked here explicitly. Only P3-P0 audited here; no extrapolation to other pairs or between samples.'
    data['replay_report_sha256'] = digest(REPLAY)
    data['diagnostic_sha256'] = digest(Path(__file__))
    data['source_report_unchanged'] = digest(SOURCE) == data['source_report_sha256']
    data['protected_inputs_unchanged'] = all(digest(ROOT / f) == h for f,h in data['input_sha256'].items())
    write_report(OUTPUT, data)
    print('RESULT', data['segment_CAD_result'], 'REPORT', OUTPUT, flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stage', choices=('replay','cad','fallback','assembly-fallback','exact-goal-release'))
    args = parser.parse_args()
    replay(with_fallback=args.stage in ('fallback','assembly-fallback','exact-goal-release'), assembly_fallback=args.stage in ('assembly-fallback','exact-goal-release'), release_policy='deterministic_exact_goal_pose' if args.stage == 'exact-goal-release' else None) if args.stage != 'cad' else cad_audit()
