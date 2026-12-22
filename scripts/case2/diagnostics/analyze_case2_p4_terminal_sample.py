"""Read one recorded terminal P4 sample; CAD morphology and PLACE gates only."""
import argparse
import copy
import hashlib
import json
import math
import os
from pathlib import Path
import runpy
import subprocess
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'src'))
SOURCE = ROOT/'results/case2/cycle_v2/p4_from_verified_pregrasp_seed7.json'
SOURCE_SHA256 = 'a6b83ad2b94a40c07ffa8381e911baec14782524cc9bfaf93a2271119b2ffa2a'
P3_SOURCE = ROOT/'results/case2/single_task_adapter/p3_return_HOME_report.json'
P3_SHA256 = '96fc520569f3e72eb3752d9b8eda53a7412b5b08ea0688877326040f9454cd63'


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def load():
    if digest(SOURCE) != SOURCE_SHA256 or digest(P3_SOURCE) != P3_SHA256:
        raise ValueError('Recorded diagnostic/P3 reference hash changed')
    source = json.loads(SOURCE.read_text(encoding='utf-8'))
    protected = {**source['input_sha256'], **source['implementation_sha256'],
                 str(SOURCE): SOURCE_SHA256, str(P3_SOURCE): P3_SHA256}
    if any(digest(ROOT/key) != sha for key, sha in protected.items()):
        raise ValueError('Protected input or source implementation changed')
    connection = source['connections'][-1]
    direct = connection['search']['evidence']['attempted_edges'][0]
    sample = direct['samples'][-1]
    if (connection['task'] != 'P4' or connection['from'] != 'pre_place' or connection['to'] != 'place'
        or sample['sample_index'] != direct['interval_count'] or sample['alpha'] != 1.
        or direct['first_failed_sample'] != sample):
        raise ValueError('Recorded terminal direct P4 witness required')
    matches = [q for q in source['queries'] if q['snapshot']['joints_rad'] == sample['joints_rad']
               and q['snapshot']['TCP_world'] == sample['TCP_world']]
    query = matches[0]
    attachment = np.asarray(query['state']['parts']['P4']['attachment'])
    moving = np.asarray(sample['TCP_world']) @ attachment
    if not np.array_equal(moving, sample['piece_state']['part_world_transform']):
        raise ValueError('Recorded rigid attachment mismatch')
    return source, direct, sample, query, moving, protected


def manifest_pose(record):
    nominal = record['nominal_pose']
    if nominal['quaternion_xyzw'] != [0, 0, 0, 1]:
        raise ValueError('Unexpected manifest nominal rotation')
    result = np.eye(4)
    result[:3, 3] = np.asarray(nominal['translation_mm'])*.001
    return result


def worker():
    """Run only in thesis-cad. Four pairs, eight unchanged-kernel commons."""
    import cadquery as cq
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    from case2_part_pair_cad_worker import cad_inputs, CAD
    source, direct, sample, query, moving, _ = load()
    records, hashes = cad_inputs()
    assembly = np.asarray(query['state']['parts']['P0']['world_transform']) @ np.linalg.inv(manifest_pose(records['P0']))
    goal = assembly @ manifest_pose(records['P4'])
    helpers = runpy.run_path(str(Path(__file__).with_name('audit_case2_p3_p0_cad_segment.py')))
    shapes = {}
    for pid in ('P0', 'P1', 'P2', 'P4'):
        values = cq.importers.importStep(str(CAD/records[pid]['files']['step'])).solids().vals()
        if len(values) != 1 or not values[0].isValid(): raise ValueError('Invalid STEP '+pid)
        shapes[pid] = values[0]
    def moved(pid, transform):
        mm = np.array(transform, dtype=np.float64)
        mm[:3, 3] *= 1000
        result = helpers['move_step'](shapes[pid], mm)
        if not result.isValid(): raise ValueError('Invalid moved solid '+pid)
        return result
    def bounds(shape):
        box = shape.BoundingBox()
        return {'min': [box.xmin, box.ymin, box.zmin], 'max': [box.xmax, box.ymax, box.zmax],
                'size': [box.xlen, box.ylen, box.zlen]}
    def face_info(face):
        info = {'type': face.geomType(), 'area_mm2': face.Area(), 'center_world_mm': list(face.Center().toTuple()),
                'AABB_mm': bounds(face)}
        try: info['normal_at_center'] = list(face.normalAt().toTuple())
        except Exception as exc: info['normal_error'] = str(exc)
        return info
    def catalog(pid, transformed):
        return [(face, {'STEP_face_index': i, 'world': face_info(face),
                        'part_local': face_info(shapes[pid].Faces()[i])})
                for i, face in enumerate(transformed.Faces())]
    def nearest_faces(point, faces):
        vertex = cq.Vertex.makeVertex(*point)
        candidates = []
        for face, info in faces:
            bbox = info['world']['AABB_mm']
            delta = np.maximum(np.maximum(np.asarray(bbox['min'])-point, point-np.asarray(bbox['max'])), 0.)
            candidates.append((float(np.linalg.norm(delta)), face, info))
        candidates.sort(key=lambda row: row[0])
        closest = []
        for lower, face, info in candidates:
            if len(closest) >= 3 and lower > closest[-1]['distance_mm']: break
            measure = BRepExtrema_DistShapeShape(vertex.wrapped, face.wrapped)
            measure.Perform()
            if not measure.IsDone(): continue
            closest.append({'distance_mm': measure.Value(), **info})
            closest.sort(key=lambda row: (row['distance_mm'], row['STEP_face_index']))
            closest = closest[:3]
        return closest
    def describe_common(common, faces=None):
        solids = common.Solids()
        result = {'solid_count': len(solids), 'face_count': len(common.Faces()),
                  'vertex_count': len(common.Vertices()), 'solids': []}
        for solid in solids:
            points = np.array([v.Center().toTuple() for v in solid.Vertices()])
            item = {'volume_mm3': abs(solid.Volume()), 'center_world_mm': list(solid.Center().toTuple()),
                'AABB_mm': bounds(solid), 'vertex_bounds_world_mm': {
                    'min': points.min(axis=0).tolist(), 'max': points.max(axis=0).tolist(),
                    'size': np.ptp(points, axis=0).tolist()}, 'faces': []}
            for face in solid.Faces():
                data = face_info(face)
                if faces:
                    data['closest_original_faces'] = {pid: nearest_faces(np.asarray(data['center_world_mm']), rows)
                                                       for pid, rows in faces.items()}
                item['faces'].append(data)
            result['solids'].append(item)
        if not solids:
            result['zero_volume_contact_faces'] = [face_info(face) for face in common.Faces()]
        return result
    started = time.perf_counter()
    count = 0
    def pair(a, b, *, face_catalogs=None):
        nonlocal count
        output = {}
        for order, left, right in (('forward', a, b), ('reverse', b, a)):
            count += 1
            begin = time.perf_counter()
            op = BRepAlgoAPI_Common(left.wrapped, right.wrapped)
            op.SetRunParallel(False)
            op.Build()
            if not op.IsDone(): raise ValueError('Boolean IsDone false')
            common = cq.Shape.cast(op.Shape())
            volume, valid = abs(common.Volume()), common.isValid()
            if not valid or not math.isfinite(volume) or volume > min(abs(a.Volume()), abs(b.Volume())):
                raise ValueError('Invalid common/volume')
            output[order] = {'IsDone': True, 'common_valid': valid, 'intersection_volume_mm3': volume,
                'kernel_fuzzy_value_mm': op.FuzzyValue(), 'wall_time_s': time.perf_counter()-begin,
                'common': describe_common(common, face_catalogs if order == 'forward' else None)}
        output['consistent_zero_positive'] = (output['forward']['intersection_volume_mm3'] > 0) == (output['reverse']['intersection_volume_mm3'] > 0)
        return output
    current_p0 = moved('P0', query['state']['parts']['P0']['world_transform'])
    current_p4 = moved('P4', moving)
    actual = pair(current_p4, current_p0, face_catalogs={'P4': catalog('P4', current_p4), 'P0': catalog('P0', current_p0)})
    exact = {pid: pair(moved('P4', goal), moved(pid, query['state']['parts'][pid]['world_transform'])) for pid in ('P0','P1','P2')}
    recorded = sample['CAD_part_pair_fallback'][0]['CAD']
    if any(actual[o]['intersection_volume_mm3'] != recorded[o]['intersection_volume_mm3'] for o in ('forward','reverse')):
        raise ValueError('Recorded terminal CAD volume did not reproduce exactly')
    print(json.dumps({'input_sha256': hashes, 'goal_manifest_world_m': goal.tolist(),
        'actual_world_m': moving.tolist(), 'actual_P4_P0': actual, 'exact_goal_pairs': exact,
        'Boolean_operations': count, 'CAD_wall_time_s': time.perf_counter()-started,
        'surface_mapping_note': 'STEP face indices preserved by rigid transform; closest original trimmed faces by distance at common-face centroid. No distance threshold changes the collision decision.'}, allow_nan=False), flush=True)


def run(output):
    from scipy.spatial.transform import Rotation
    from thesis.benchmarks.case2_cycle_v2 import CycleBudget
    from thesis.benchmarks.case2_cycle_v2_pybullet import PyBulletCycleSession
    from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget
    from thesis.benchmarks.case2_single_task_evaluator import CandidateBudget
    from thesis.benchmarks.case2_p3_timed_trace import validate_trace_source
    from thesis.benchmarks.case2_part_pair_cad import decision
    source, direct, sample, query, moving, protected = load()
    output = Path(output).resolve()
    if output.exists() or not output.is_relative_to(ROOT/'results') or subprocess.run(
            ['git','check-ignore','-q',str(output)],cwd=ROOT).returncode:
        raise ValueError('Choose a fresh ignored output')
    begin = time.perf_counter()
    python = Path.home()/'miniconda3/envs/thesis-cad/python.exe'
    env = dict(os.environ)
    base = python.parent
    env['PATH'] = os.pathsep.join(map(str,(base,base/'Library/bin',base/'Scripts')))+os.pathsep+env['PATH']
    result = subprocess.run([str(python),'-B','-u',str(Path(__file__)),'--cad-worker'],
        capture_output=True,text=True,env=env,cwd=ROOT,timeout=45,
        creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
    if result.returncode: raise RuntimeError(result.stderr)
    cad = json.loads(result.stdout)
    protected.update(cad['input_sha256'])
    goal = np.asarray(cad['goal_manifest_world_m'])
    rotvec = Rotation.from_matrix(goal[:3,:3].T @ moving[:3,:3]).as_rotvec()
    ledger = CycleBudget(MotionBudget(max_wall_time_s=15., max_samples=4), CandidateBudget(max_wall_time_s=20.))
    with PyBulletCycleSession(source['candidate'],ledger) as backend:
        ledger.charge('samples')
        row = backend.check(copy.deepcopy(query['state']),'Fanuc','P4','motion')
        ledger.guard()
        if row['snapshot']['TCP_world'] != sample['TCP_world'] or row['state']['parts']['P4']['world_transform'] != moving.tolist():
            raise ValueError('Recorded terminal TCP/carried pose did not reproduce exactly')
        gate_world = type('Gate',(),{'task':backend.tasks['P4'],'api':backend.api})()
        live_gate = backend.release.robot_gate(row['snapshot'],gate_world)
        recorded_gate = backend.release.robot_gate(sample,gate_world)
        robot = {'snapshot':row,'PLACE_robot_tool_gate_live':live_gate,
                 'PLACE_robot_tool_gate_recorded_CAD_witness':recorded_gate,
                 'computation':ledger.report()}
    prior = json.loads(P3_SOURCE.read_text())
    validate_trace_source(prior)
    p3_edge = next(e for e in prior['response']['tasks']['P3']['evidence']['whole_task_selected_segments'] if e['to']=='place')
    p3_event = p3_edge['boundary_event']
    if p3_event['event'] != 'deterministic_exact_goal_pose' or not p3_event['post_release_pass']:
        raise ValueError('Expected verified P3 exact release policy')
    previous = [{'sample_index':s['sample_index'],'alpha':s['alpha'],
        'P4_world_m':s['piece_state']['part_world_transform'],
        'origin_minus_goal_mm':(1000*(np.asarray(s['piece_state']['part_world_transform'])[:3,3]-goal[:3,3])).tolist(),
        'recorded_CAD':s.get('CAD_part_pair_fallback',[]),'collision_free':s['collision_free']}
        for s in direct['samples'][-4:]]
    goal_clear = all(v[o]['intersection_volume_mm3']==0. for v in cad['exact_goal_pairs'].values() for o in ('forward','reverse'))
    gates_pass = live_gate['collision_free'] and recorded_gate['collision_free']
    report = {'schema':'case2_P4_terminal_sample_analysis_v1','source_report':str(SOURCE),
        'source_sha256':SOURCE_SHA256,'input_sha256':protected,
        'implementation_sha256':{str(Path(__file__).relative_to(ROOT)):digest(__file__)},
        'scope':'Read recorded final direct sample and three preceding samples; only terminal static robot query and CAD; no search, path replay, release or inventory update',
        'recorded_sample':sample,'preceding_and_terminal_samples':previous,
        'pose_delta':{'transported_minus_goal_m':(moving[:3,3]-goal[:3,3]).tolist(),
            'transported_minus_goal_mm':(1000*(moving[:3,3]-goal[:3,3])).tolist(),
            'translation_norm_m':float(np.linalg.norm(moving[:3,3]-goal[:3,3])),
            'goal_to_transported_rotation_vector_rad':rotvec.tolist(),
            'angle_rad':float(np.linalg.norm(rotvec)),'angle_degrees':float(np.rad2deg(np.linalg.norm(rotvec)))},
        'CAD':cad,'robot_tool':robot,
        'policy_comparison':{'name':p3_event['event'],'P3_reference':str(P3_SOURCE),'P3_source_sha256':P3_SHA256,
            'P3_event':p3_event,'P3_place_segment_pass':p3_edge['segment_ok'],
            'semantics':'Intermediate carried samples block on every remaining collision. Final PLACE runs robot/tool/joint/FK gate, preserving carried witness, then exact-goal release and post-release checks. Final carried clearance is not required by this existing boundary policy.',
            'P4_strict_diagnostic_difference':'Previous P4 diagnostic also required final carried clearance before reaching the documented boundary event.',
            'applied_in_this_diagnostic':False},
        'recommendation': 'apply_existing_deterministic_exact_goal_pose_policy_in_a_separate_continuation' if goal_clear and gates_pass else 'review_pose_or_trajectory_before_release',
        'recommendation_conditions':{'exact_goal_installed_pairs_clear':goal_clear,'PLACE_robot_tool_gates_pass':gates_pass,
            'preceding_recorded_samples_clear':all(s['collision_free'] for s in direct['samples'][:-1]),
            'release_contact_and_retreat_still_require_validation':True},
        'P4_completed':False,'release_executed':False,'inventory_updated':False,'search_executed':False,
        'prefix_replayed':False,'makespan_s':None,'total_wall_time_s':time.perf_counter()-begin}
    report['protected_inputs_unchanged']=all(digest(ROOT/k)==v for k,v in protected.items())
    if not report['protected_inputs_unchanged']: raise RuntimeError('Protected input changed')
    output.parent.mkdir(parents=True,exist_ok=True)
    output.write_text(json.dumps(report,separators=(',',':'),allow_nan=False)+'\n',encoding='utf-8')
    print(json.dumps({'pose_delta':report['pose_delta'],'goal_clear':goal_clear,'gates_pass':gates_pass,
        'recommendation':report['recommendation'],'CAD_wall_time_s':cad['CAD_wall_time_s'],
        'total_wall_time_s':report['total_wall_time_s'],'output':str(output)},indent=2),flush=True)
    return report


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cad-worker',action='store_true')
    parser.add_argument('--output',type=Path,default=ROOT/'results/case2/cycle_v2/p4_terminal_sample_analysis_v1.json')
    args=parser.parse_args()
    if args.cad_worker: worker()
    else: run(args.output)
