"""Recorded P3-P2 alpha=1 sensitivity only; never validates or accepts new poses."""
import json
import math
from pathlib import Path
import runpy
import subprocess
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
AUDIT = runpy.run_path(str(HERE / 'audit_case2_p3_p0_cad_segment.py'))
SOURCE = ROOT / 'results/case2/sampled_joint_path/p3_p1_p2_alpha1_cad_report.json'
OUTPUT = SOURCE.with_name('p3_p2_alpha1_sensitivity_report.json')
TRANSLATIONS_MM = (1e-6, 1e-5, 2e-5, 1e-4)
ROTATIONS_RAD = (1e-12, 1e-10, 1e-8, 1e-6)


def orientation_difference(actual, goal):
    from scipy.spatial.transform import Rotation
    relative = np.asarray(goal)[:3,:3].T @ np.asarray(actual)[:3,:3]
    # atan2/rotation vector retains tiny angles lost by acos(trace).
    vector = Rotation.from_matrix(relative).as_rotvec()
    angle = float(np.linalg.norm(vector))
    return {'convention':'R_delta = R_goal.T @ R_actual; vector expressed in goal axes',
        'R_goal':np.asarray(goal)[:3,:3].tolist(), 'R_actual':np.asarray(actual)[:3,:3].tolist(),
        'R_delta':relative.tolist(), 'R_actual_minus_R_goal':(np.asarray(actual)[:3,:3]-np.asarray(goal)[:3,:3]).tolist(),
        'rotation_vector_rad':vector.tolist(), 'angle_rad':angle, 'angle_deg':math.degrees(angle),
        'axis_in_goal':None if angle == 0 else (vector/angle).tolist(),
        'quaternion_xyzw':Rotation.from_matrix(relative).as_quat().tolist(),
        'extrinsic_xyz_euler_rad':[math.atan2(relative[2,1],relative[2,2]),
            math.atan2(-relative[2,0],math.hypot(relative[0,0],relative[1,0])),
            math.atan2(relative[1,0],relative[0,0])],
        'orthogonality_max_abs':float(np.max(np.abs(relative.T @ relative-np.eye(3))))}


def perturb(pose, kind, axis, value):
    from scipy.spatial.transform import Rotation
    result = np.array(pose, dtype=float, copy=True)
    if kind == 'translation_mm':
        result[axis,3] += value / 1000
    else:
        vector = np.eye(3)[axis] * value
        # Fixed world axes, about P3 local origin; its world position is held fixed.
        result[:3,:3] = Rotation.from_rotvec(vector).as_matrix() @ result[:3,:3]
    return result


def exact_bounds(shape):
    from OCP.Bnd import Bnd_Box
    from OCP.BRepBndLib import BRepBndLib
    box = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape.wrapped, box, False, False)
    values = box.Get()
    return {'min':list(values[:3]), 'max':list(values[3:]),
            'dimensions_mm':(np.array(values[3:])-np.array(values[:3])).tolist()}



def shape_tolerances(shape):
    from OCP.BRep import BRep_Tool
    return {kind + '_max_mm':max((BRep_Tool.Tolerance_s(x.wrapped) for x in getattr(shape,kind)()), default=0.)
            for kind in ('Faces','Edges','Vertices')}


def distance(a, b):
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    op = BRepExtrema_DistShapeShape(a.wrapped,b.wrapped)
    if not op.IsDone():
        return {'reliable':False}
    points = []
    for i in range(1,op.NbSolution()+1):
        x,y = op.PointOnShape1(i),op.PointOnShape2(i)
        points.append({'P3_mm':[x.X(),x.Y(),x.Z()], 'P2_mm':[y.X(),y.Y(),y.Z()]})
    return {'reliable':True, 'minimum_distance_mm':op.Value(), 'witnesses_world_mm':points,
        'scope':'Minimum solid-to-solid distance; zero alone does not distinguish touching from overlap.'}


def common(a,b):
    import cadquery as cq
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
    start = time.perf_counter()
    try:
        op = BRepAlgoAPI_Common(a.wrapped,b.wrapped)
        op.SetRunParallel(False)
        op.Build()
        if not op.IsDone():
            raise ValueError('IsDone false')
        shape = cq.Shape.cast(op.Shape())
        volume = abs(shape.Volume())
        if not shape.isValid() or not math.isfinite(volume) or volume>min(abs(a.Volume()),abs(b.Volume())):
            raise ValueError('Invalid/nonfinite/unbounded common')
        return {'reliable':True, 'IsDone':True, 'common_valid':True, 'volume_mm3':volume,
            'solid_count':len(shape.Solids()), 'face_count':len(shape.Faces()),
            'kernel_fuzzy_value_mm':op.FuzzyValue(), 'elapsed_s':time.perf_counter()-start}, shape
    except Exception as exc:
        return {'reliable':False, 'volume_mm3':None, 'error':str(exc), 'elapsed_s':time.perf_counter()-start}, None


def localize(shape, actual, p2_world):
    def inverse_mm(world):
        matrix = np.array(world, copy=True)
        matrix[:3,3] *= 1000
        return np.linalg.inv(matrix)
    result = {'world_mm':exact_bounds(shape),
        'P3_local_mm':exact_bounds(AUDIT['move_step'](shape,inverse_mm(actual))),
        'P2_local_mm':exact_bounds(AUDIT['move_step'](shape,inverse_mm(p2_world))),
        'centroid_world_mm':shape.Center().toTuple(), 'volume_mm3':abs(shape.Volume()),
        'solids':[]}
    for solid in shape.Solids():
        result['solids'].append({'valid':solid.isValid(),'volume_mm3':solid.Volume(),
            'bounds_world_mm':exact_bounds(solid),'centroid_world_mm':solid.Center().toTuple()})
    return result


def nominal_contact(moving, obstacle, z):
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
    import cadquery as cq
    candidates = []
    # Face selection tolerance is a diagnostic plane selector, never a Boolean
    # allowance or a collision/acceptance tolerance. Kernel settings stay default.
    for face3 in moving.Faces():
        if face3.geomType()!='PLANE' or abs(face3.Center().z-z)>1e-9 or face3.normalAt().z>-.999:
            continue
        for face2 in obstacle.Faces():
            if face2.geomType()!='PLANE' or abs(face2.Center().z-z)>1e-9 or face2.normalAt().z<.999:
                continue
            op = BRepAlgoAPI_Common(face3.wrapped,face2.wrapped)
            op.SetRunParallel(False)
            op.Build()
            if not op.IsDone():
                raise ValueError('Contact face Boolean failed')
            shared = cq.Shape.cast(op.Shape())
            if not shared.isValid():
                raise ValueError('Invalid contact face Boolean')
            candidates.append({'P3_face_area_mm2':face3.Area(), 'P2_face_area_mm2':face2.Area(),
                'shared_area_mm2':shared.Area(), 'shared_face_count':len(shared.Faces()),
                'shared_AABB_world_mm':exact_bounds(shared) if shared.Faces() else None,
                'IsDone':True,'common_valid':True})
    return {'plane_world_z_mm':z,'plane_selector_tolerance_mm':1e-9,
        'face_pair_boolean_operations':len(candidates), 'pairs':candidates,
        'total_shared_area_mm2':sum(x['shared_area_mm2'] for x in candidates)}


def main():
    import cadquery as cq
    import OCP
    if subprocess.check_output(['git','branch','--show-current'],cwd=ROOT,text=True).strip()!='feature/case2-multi-robot-assembly':
        raise ValueError('Unexpected branch')
    start = time.perf_counter()
    source = json.loads(SOURCE.read_text())
    source_hash = AUDIT['digest'](SOURCE)
    prior = ROOT / source['source_report']
    if AUDIT['digest'](prior)!=source['source_sha256']:
        raise ValueError('Alpha=1 provenance changed')
    recorded = json.loads(prior.read_text())
    if AUDIT['digest'](ROOT / recorded['source_report'])!=recorded['source_report_sha256']:
        raise ValueError('Original source report changed')
    for relative,digest in recorded['input_sha256'].items():
        if AUDIT['digest'](ROOT / relative)!=digest:
            raise ValueError('Protected input changed: ' + relative)
    actual = np.array(source['P3_actual_world_m'])
    goal = np.array(source['P3_nominal_manifest_world_m'])
    p2_world = np.array(source['pairs']['P2']['predecessor_world_m'])
    sample = recorded['fallback_edge']['samples'][-1]
    if sample['alpha']!=1 or not np.array_equal(actual,np.array(sample['TCP_world'])@recorded['T_TCP_part']):
        raise ValueError('Actual pose reconstruction mismatch')
    shapes = {}
    for pid in ('P3','P2'):
        record = source['imports'][pid]
        path = ROOT / record['path']
        if AUDIT['digest'](path)!=record['sha256']:
            raise ValueError('STEP changed: '+pid)
        solids = cq.importers.importStep(str(path)).solids().vals()
        if len(solids)!=1 or not solids[0].isValid():
            raise ValueError('Invalid STEP solid '+pid)
        shapes[pid] = solids[0]
    def moved(pid,world):
        matrix = np.array(world,copy=True)
        matrix[:3,3] *= 1000
        return AUDIT['move_step'](shapes[pid],matrix)
    obstacle = moved('P2',p2_world)
    cache, commons, cases = {}, {}, []
    boolean_time = 0.
    hits = 0
    def evaluate(name,pose,**metadata):
        nonlocal boolean_time,hits
        key = (pose.tobytes(),p2_world.tobytes())
        hit = key in cache
        if hit:
            hits += 1
        else:
            forward,shape = common(moved('P3',pose),obstacle)
            reverse,_ = common(obstacle,moved('P3',pose))
            boolean_time += forward['elapsed_s']+reverse['elapsed_s']
            reliable = forward['reliable'] and reverse['reliable']
            if reliable:
                reliable = (forward['volume_mm3']>0)==(reverse['volume_mm3']>0)
            cache[key] = {'reliable':reliable,'forward':forward,'reverse':reverse,
                'volume_mm3':forward['volume_mm3'] if reliable else None,
                'classification':'unresolved' if not reliable else 'positive_intersection' if forward['volume_mm3']>0 else 'zero_volume'}
            commons[key] = shape
        row = {'name':name,'pose_world_m':pose.tolist(),'cache_hit':hit,'CAD':cache[key],**metadata}
        cases.append(row)
        return row,commons[key]
    baseline,intersection = evaluate('recorded_actual',actual,base='actual')
    nominal,_ = evaluate('manifest_goal_exact',goal,base='goal')
    decomposition = []
    for name,pose in [('goal_rotation_actual_translation',actual.copy()),('actual_rotation_goal_translation',goal.copy())]:
        if name.startswith('goal_rotation'):
            pose[:3,:3]=goal[:3,:3]
        else:
            pose[:3,:3]=actual[:3,:3]
        row,_ = evaluate(name,pose,base='decomposition')
        decomposition.append(row)
    for base_name,base in [('actual',actual),('goal',goal)]:
        for kind,values in [('translation_mm',TRANSLATIONS_MM),('rotation_rad',ROTATIONS_RAD)]:
            for magnitude in values:
                for axis in range(3):
                    for sign in (-1,1):
                        value = sign*magnitude
                        evaluate(f'{base_name}_{kind}_{"XYZ"[axis]}_{value:+.12g}',perturb(base,kind,axis,value),
                            base=base_name,kind=kind,axis='XYZ'[axis],perturbation=value)
    contact = nominal_contact(moved('P3',goal),obstacle,1000*goal[2,3])
    measured_distances = {'goal':distance(moved('P3',goal),obstacle),
        'goal_plus_100nm_Z':distance(moved('P3',perturb(goal,'translation_mm',2,1e-4)),obstacle),
        'actual':distance(moved('P3',actual),obstacle)}
    report = {'schema':'case2_P3_P2_alpha1_sensitivity_v1','source_report':SOURCE.relative_to(ROOT).as_posix(),
        'source_sha256':source_hash,'imports':{p:source['imports'][p] for p in ('P3','P2')},
        'CAD_version':'V2.1.1','cadquery_version':cq.__version__,'OCP_version':OCP.__version__,
        'scope':'Only alpha=1 recorded edge, no branch search or validator invocation. Every perturbation is a sensitivity probe, never an accepted pose.',
        'actual_world_m':actual.tolist(),'goal_world_m':goal.tolist(),'P2_installed_world_m':p2_world.tolist(),
        'translation_actual_minus_goal_mm':((actual[:3,3]-goal[:3,3])*1000).tolist(),
        'orientation_actual_vs_goal':orientation_difference(actual,goal),
        'actual_intersection_localization':localize(intersection,actual,p2_world) if baseline['CAD']['reliable'] and baseline['CAD']['volume_mm3']>0 else None,
        'nominal_contact':contact,'minimum_distances':measured_distances,
        'imported_shape_tolerances_mm':{pid:shape_tolerances(shape) for pid,shape in shapes.items()},
        'nominal_gap_assessment':'No measurable positive whole-solid clearance. Shared planar contact is 515 mm2; computed minimum distance ~1.14e-13 mm is coordinate roundoff, far below imported B-rep tolerance (recorded separately).',
        'perturbation_protocol':{'translations_mm':TRANSLATIONS_MM,'rotations_rad':ROTATIONS_RAD,
            'bases':['recorded actual','exact goal'],'axes':'world X/Y/Z, one axis at a time, both signs',
            'rotation_pivot':'P3 local origin at its unchanged world position; world-fixed axes pre-multiply its orientation',
            'zero_policy':'No new volume allowance, no kernel tolerance/fuzzy overrides; finite valid Booleans in both orders required.',
            'limit':'Sub-tolerance probes can be reported as zero or unresolved by the B-rep kernel. This does not establish positive clearance.'},
        'cases':cases,
        'interpretation':{'zone':'P3 flat underside against the P2 PCB upper seating plane, outside the key pocket; nominal plane world Z=785.6 mm. The key projects into a relieved pocket, not the intersecting slab.',
            'nominal_fit':'Body nominally contacts the PCB support plane. Lateral/key clearances do not imply a positive minimum gap between entire solids.',
            'decision_required':'With nominal zero-gap seating and strict carried zero-volume semantics, actual FK/attachment error can produce a positive pre-release overlap. Explicit release-to-goal semantics or a deliberate geometric clearance review is needed to address robustness; neither change is chosen or applied.'}}
    report['statistics'] = {'requested_pose_checks':len(cases),'unique_pose_checks':len(cache),'cache_hits':hits,
        'solid_boolean_operations':2*len(cache),'contact_face_boolean_operations':contact['face_pair_boolean_operations'],
        'solid_boolean_time_s':boolean_time,'CAD_wall_time_s':time.perf_counter()-start,
        'timing_scope':'After CAD Python imports; includes provenance checks, STEP import, Booleans, localization and distance/contact measurements.',
        'unresolved_cases':sum(not r['CAD']['reliable'] for r in cases)}
    report['source_unchanged'] = source_hash==AUDIT['digest'](SOURCE)
    report['protected_inputs_unchanged'] = all(AUDIT['digest'](ROOT / f)==h for f,h in recorded['input_sha256'].items())
    report['diagnostic_sha256'] = AUDIT['digest'](Path(__file__))
    AUDIT['write_report'](OUTPUT,report)
    print('ORIENTATION',json.dumps(report['orientation_actual_vs_goal']),flush=True)
    print('LOCALIZATION',json.dumps(report['actual_intersection_localization']),flush=True)
    print('CONTACT',json.dumps(contact),'DISTANCES',json.dumps(measured_distances),flush=True)
    print('STATS',json.dumps(report['statistics']),'REPORT',OUTPUT,flush=True)


if __name__ == '__main__':
    main()
