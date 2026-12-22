"""Static P5 PLACE diagnosis only: recorded rigid pose, CAD morphology and local IK probe."""
import argparse,copy,hashlib,json,math,os,runpy,subprocess,sys,time
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'src'))
def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()
SOURCE=ROOT/'results/case2/cycle_v2/p5_after_P3_seed7.json'
SOURCE_SHA256='c3e9aecb5221ed2a7dd66e84596c2ccfb4380855b4c5345695b40c4a3383c00b'


def load():
    if digest(SOURCE)!=SOURCE_SHA256:raise ValueError('P5 report hash changed')
    source=json.loads(SOURCE.read_text())
    protected={**source['input_sha256'],**source['implementation_sha256'],str(SOURCE):SOURCE_SHA256}
    if any(digest(ROOT/k)!=v for k,v in protected.items()):raise ValueError('Protected input changed')
    query=source['queries'][-1]
    terminal=copy.deepcopy(query['state'])
    if terminal['robots']['Fanuc']['stage']!='pre_place':raise ValueError('Unexpected final replay stage')
    terminal['robots']['Fanuc']['stage']='place'
    if (source['status']!='contact_geometry_mismatch' or query['phase']!='PLACE_gate'
        or source['inventory_transitions'] or source['state']!=terminal):raise ValueError('Expected unchanged carried terminal P5 state')
    sample=query['snapshot']['pre_release_carried_snapshot']
    direct=source['connections'][-1]['search']['evidence']['attempted_edges'][0]
    moving=np.array(sample['TCP_world'])@np.array(query['state']['parts']['P5']['attachment'])
    if not np.array_equal(moving,sample['piece_state']['part_world_transform']):raise ValueError('Rigid attachment mismatch')
    return source,direct,sample,query,moving,protected


def manifest_pose(record):
    p=record['nominal_pose']
    if p['quaternion_xyzw']!=[0,0,0,1]:raise ValueError('Unexpected nominal rotation')
    t=np.eye(4);t[:3,3]=np.array(p['translation_mm'])*.001
    return t


def worker():
    """Run only in thesis-cad. Two poses, four unchanged-kernel commons."""
    import cadquery as cq
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    from case2_part_pair_cad_worker import cad_inputs, CAD
    source, direct, sample, query, moving, _ = load()
    records, hashes = cad_inputs()
    assembly = np.asarray(query['state']['parts']['P0']['world_transform']) @ np.linalg.inv(manifest_pose(records['P0']))
    goal = assembly @ manifest_pose(records['P5'])
    helpers = runpy.run_path(str(Path(__file__).with_name('audit_case2_p3_p0_cad_segment.py')))
    shapes = {}
    for pid in ('P0', 'P4', 'P5'):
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
    current_p4 = moved('P4', query['state']['parts']['P4']['world_transform'])
    current_p5 = moved('P5', moving)
    actual = pair(current_p5, current_p4, face_catalogs={'P5':catalog('P5',current_p5),'P4':catalog('P4',current_p4)})
    exact = {'P4':pair(moved('P5',goal),current_p4,face_catalogs={'P5':catalog('P5',moved('P5',goal)),'P4':catalog('P4',current_p4)})}
    recorded = next(a['CAD'] for a in sample['CAD_part_pair_fallback'] if a['pair']==['P5','P4'])
    if any(actual[o]['intersection_volume_mm3']!=recorded[o]['intersection_volume_mm3'] for o in ('forward','reverse')):
        raise ValueError('Recorded terminal CAD volume did not reproduce exactly')
    print(json.dumps({'input_sha256': hashes, 'goal_manifest_world_m': goal.tolist(),
        'actual_world_m': moving.tolist(), 'actual_P5_P4': actual, 'exact_goal_pairs': exact,
        'Boolean_operations': count, 'CAD_wall_time_s': time.perf_counter()-started,
        'surface_mapping_note': 'STEP face indices preserved by rigid transform; closest original trimmed faces by distance at common-face centroid. No distance threshold changes the collision decision.'}, allow_nan=False), flush=True)


def run(output):
    from scipy.optimize import least_squares
    from scipy.spatial.transform import Rotation
    import pybullet as pb
    from thesis.benchmarks.case2_cycle_v2 import CycleBudget
    from thesis.benchmarks.case2_cycle_v2_pybullet import PyBulletCycleSession
    from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget
    from thesis.benchmarks.case2_single_task_evaluator import CandidateBudget
    from thesis.benchmarks.case2_grasp_interfaces import link_transform
    source,direct,sample,query,moving,protected=load()
    output=Path(output).resolve()
    if output.exists() or not output.is_relative_to(ROOT/'results') or subprocess.run(['git','check-ignore','-q',str(output)],cwd=ROOT).returncode:raise ValueError('Fresh ignored result required')
    begin=time.perf_counter()
    cadpath=ROOT/'results/case2/cycle_v2/p5_PLACE_CAD_morphology_v1.json'
    cad=json.loads(cadpath.read_text());protected[str(cadpath)]=digest(cadpath);protected.update(cad['input_sha256'])
    goal=np.array(cad['goal_manifest_world_m']);rotvec=Rotation.from_matrix(goal[:3,:3].T@moving[:3,:3]).as_rotvec()
    ledger=CycleBudget(MotionBudget(max_wall_time_s=15.,max_samples=4),CandidateBudget(max_wall_time_s=20.))
    with PyBulletCycleSession(source['candidate'],ledger) as backend:
        state=copy.deepcopy(source['state']);restored=backend.apply(copy.deepcopy(state))
        if restored!=state:raise ValueError('Restored pose changed')
        task=backend.tasks['P5'];target=np.array(task['waypoints']['place']['world_transform'])
        grasp=np.array(task['waypoints']['grasp']['world_transform']);source_pose=np.array(source['initial_state']['parts']['P5']['world_transform'])
        part_tcp_source=np.linalg.inv(source_pose)@grasp;part_tcp_goal=np.linalg.inv(goal)@target
        attachment=np.array(state['parts']['P5']['attachment'])
        ledger.charge('samples');row=backend.check(copy.deepcopy(state),'Fanuc','P5','motion');ledger.guard()
        if row['snapshot']['TCP_world']!=sample['TCP_world']:raise ValueError('Recorded TCP not reproduced')
        gate=backend.release.robot_gate(row['snapshot'],type('Gate',(),{'task':task,'api':backend.api})())
        arm=backend.robots['Fanuc'];q0=np.array(state['robots']['Fanuc']['joints_rad']);low,high=np.array(backend.limits['Fanuc']).T
        def transform(position,quaternion):
            t=np.eye(4);t[:3,:3]=np.array(pb.getMatrixFromQuaternion(quaternion)).reshape(3,3);t[:3,3]=position;return t
        # World COM and local inertial transforms retain double precision;
        # the public TCP readback is also checked separately after refinement.
        def tcp_double(q):
            backend.api.set_joints(arm,q)
            info=pb.getLinkState(arm['body'],arm['tcp_link_index'],computeForwardKinematics=True)
            return transform(info[0],info[1])@np.linalg.inv(transform(info[2],info[3]))
        evaluations=0;refine_begin=time.perf_counter()
        def residual(q):
            nonlocal evaluations
            evaluations+=1
            if time.perf_counter()-refine_begin>5.:raise TimeoutError('Static local IK probe 5 s budget')
            tcp=tcp_double(q)
            return np.r_[tcp[:3,3]-target[:3,3],Rotation.from_matrix(target[:3,:3].T@tcp[:3,:3]).as_rotvec()]
        try:
            fit=least_squares(residual,q0,bounds=(low,high),max_nfev=60,diff_step=1e-5,xtol=1e-14,ftol=1e-14,gtol=1e-14)
            q=fit.x;double=tcp_double(q);public=link_transform(arm['body'],arm['tcp_link_index'])
            local=np.linalg.inv(goal)@public
            normal_angle=float(np.linalg.norm(Rotation.from_matrix(part_tcp_goal[:3,:3].T@local[:3,:3]).as_rotvec()))
            radius=backend.tool['cup_diameter_m']/2;margin=backend.proxy['bullet_collision_margin_m'];tol=backend.proxy['penetration_tolerance_m']
            patch=backend.records['P5']['natural_flat_region_local_mm'];xmin,xmax,ymin,ymax,plane=np.array(patch)*.001
            center=local[:3,3];tilt=math.acos(float(np.clip(np.array([0.,0.,1.])@(-local[:3,2]),-1,1)))
            # Geometric plane/disk bound, not a new Bullet contact measurement.
            depth_bound=margin+plane-center[2]+radius*math.sin(tilt)
            proposed=copy.deepcopy(state);proposed['robots']['Fanuc']['joints_rad']=q.tolist()
            ledger.charge('samples');refined_row=backend.check(proposed,'Fanuc','P5','motion');ledger.guard()
            refined_gate=backend.release.robot_gate(refined_row['snapshot'],type('Gate',(),{'task':task,'api':backend.api})())
            refinement={'scope':'Static local endpoint proposal at identical nominal PLACE frame; no connecting path or release',
                'max_nfev':60,'max_wall_time_s':5.,'success':bool(fit.success),'status':int(fit.status),'evaluations':evaluations,
                'wall_time_s':time.perf_counter()-refine_begin,'joints_rad':q.tolist(),'delta_joints_rad':(q-q0).tolist(),
                'within_limits':backend.api.in_limits(q,backend.limits['Fanuc']),'TCP_world_double':double.tolist(),'TCP_world_public':public.tolist(),
                'FK_double':backend.api.pose_error(double,target),'FK_public':backend.api.pose_error(public,target),
                'TCP_in_goal':local.tolist(),'nominal_grasp_relative_TCP_error':backend.api.pose_error(local,source['nominal_grasp_contact']['geometry']['TCP_in_target']),
                'nominal_contact_plane_checks':{'TCP_on_contact_plane':bool(abs(center[2]-plane)<=tol),'normal_alignment':bool(tilt<=backend.api.SEARCH['mapping_fk_orientation_tolerance_rad']),
                    'cup_footprint_inside_patch':bool(xmin+radius<=center[0]<=xmax-radius and ymin+radius<=center[1]<=ymax-radius),
                    'depth_bound_within_existing_margin_and_tolerance':bool(depth_bound<=margin+tol)},
                'normal_alignment_rad':tilt,'disk_plane_depth_bound_m':depth_bound,'depth_bound_is_measured_contact':False,
                'static_robot_tool_gate':refined_gate,'refined_carried_world':refined_row['state']['parts']['P5']['world_transform'],
                'CAD_clearance_validated':False,'path_validated':False,'executed':False}
        finally:
            if backend.apply(copy.deepcopy(state))!=state:raise ValueError('Static IK probe failed restoration')
        frames={'source_part_TCP':part_tcp_source.tolist(),'goal_part_TCP':part_tcp_goal.tolist(),
            'source_vs_goal_relative_TCP_error':backend.api.pose_error(part_tcp_source,part_tcp_goal),
            'nominal_rigid_attachment':np.linalg.inv(part_tcp_source).tolist(),'recorded_rigid_attachment':attachment.tolist(),
            'recorded_vs_nominal_attachment_error':backend.api.pose_error(attachment,np.linalg.inv(part_tcp_source)),
            'nominal_PLACE_TCP_world':target.tolist(),'recorded_PLACE_FK':backend.api.pose_error(sample['TCP_world'],target),
            'nominal_grasp_part_at_goal':(goal@part_tcp_source@attachment).tolist()}
    report={'schema':'case2_P5_PLACE_static_analysis_v1','source_report':str(SOURCE),'source_sha256':SOURCE_SHA256,
        'input_sha256':protected,'implementation_sha256':{str(Path(__file__).relative_to(ROOT)):digest(__file__)},
        'scope':'Recorded terminal PLACE only; exact-goal STEP comparison and static local IK probe; no prefix/search/path/release',
        'budget':{'CAD_Boolean_operations':4,'CAD_timeout_s':45,'static_robot_samples':4,'static_robot_wall_time_s':20,'local_IK_wall_time_s':5,'local_IK_max_nfev':60},
        'pose_delta':{'XYZ_m':(moving[:3,3]-goal[:3,3]).tolist(),'XYZ_mm':(1000*(moving[:3,3]-goal[:3,3])).tolist(),
            'translation_norm_mm':float(1000*np.linalg.norm(moving[:3,3]-goal[:3,3])),
            'rotation_vector_rad':rotvec.tolist(),'angle_rad':float(np.linalg.norm(rotvec)),'angle_degrees':float(np.rad2deg(np.linalg.norm(rotvec)))},
        'frames':frames,'CAD':cad,'recorded_contact_comparison':source['release_contact_audit'],
        'recorded_robot_tool_gate':gate,'static_local_IK_probe':refinement,
        'FK_acceptance':{'endpoint':{'position_m':1e-4,'orientation_rad':1e-3},'release_contact':{'position_m':1e-7,'orientation_rad':2e-5}},
        'cause':'Selected PLACE IK residual passes coarse endpoint acceptance but fails nominal release contact; broad shallow CAD overlap from tiny downward offset/tilt, exact manifest goal is clear',
        'proposed_correction':'Refine the PLACE endpoint on its current branch at unchanged task frame, qualify target contact under existing bounds, then separately revalidate preceding edge and post-release/retreat; do not snap away the recorded mismatch',
        'prefix_replayed':False,'release_executed':False,'inventory_updated':False,'trajectory_policy_modified':False,'P5_completed':False,'makespan_s':None,
        'computation':{'robot':ledger.report(),'CAD_wall_time_s':cad['CAD_wall_time_s'],'total_wall_time_s':time.perf_counter()-begin}}
    report['protected_inputs_unchanged']=all(digest(ROOT/k)==v for k,v in protected.items())
    if not report['protected_inputs_unchanged']:raise RuntimeError('Protected input changed')
    output.write_text(json.dumps(report,separators=(',',':'),allow_nan=False)+'\n')
    print(json.dumps({'pose_delta':report['pose_delta'],'frame_error':frames['source_vs_goal_relative_TCP_error'],
        'refined_FK':refinement['FK_public'],'refined_contact_planes':refinement['nominal_contact_plane_checks'],
        'refined_gate_pass':refinement['static_robot_tool_gate']['collision_free'],'output':str(output)},indent=2))
    return report


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cad-worker',action='store_true')
    parser.add_argument('--output',type=Path,default=ROOT/'results/case2/cycle_v2/p5_PLACE_static_analysis_v1.json')
    args=parser.parse_args()
    if args.cad_worker:worker()
    else:run(args.output)
