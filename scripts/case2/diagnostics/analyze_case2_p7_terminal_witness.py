"""Recorded terminal P7/P0 morphology and pose delta; no release or policy edits."""
import argparse,copy,hashlib,json,math,os,runpy,subprocess,sys,time
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'src'))
def digest(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
SOURCE=ROOT/'results/case2/cycle_v2/p7_after_UR5e_HOME_seed7.json'
SOURCE_SHA256='524bc116f330b460704d710f6d05ba4e133cf0ad9b35b3bab33e6b2bbf8dbe4c'


def load():
    if digest(SOURCE)!=SOURCE_SHA256:raise ValueError('P7 source changed')
    source=json.loads(SOURCE.read_text())
    protected={**source['input_sha256'],**source['implementation_sha256'],str(SOURCE):SOURCE_SHA256}
    if any(digest(ROOT/k)!=v for k,v in protected.items()):raise ValueError('Protected input changed')
    if source['status']!='pass_partial_diagnostic' or not source['P7_completed']:raise ValueError('Expected verified P7 suffix')
    query=next(q for q in reversed(source['queries']) if q['mode']=='executed' and q['phase']=='PLACE_gate')
    sample=query['snapshot']['pre_release_carried_snapshot']
    edge=next(c for c in source['connections'] if c['to']=='place')
    direct=edge['search']['evidence']['attempted_edges'][0]
    moving=np.array(sample['TCP_world'])@np.array(query['state']['parts']['P7']['attachment'])
    if not np.array_equal(moving,sample['piece_state']['part_world_transform']):raise ValueError('Recorded attachment mismatch')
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
    goal = assembly @ manifest_pose(records['P7'])
    helpers = runpy.run_path(str(Path(__file__).with_name('audit_case2_p3_p0_cad_segment.py')))
    shapes = {}
    for pid in ('P0', 'P7'):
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
        from OCP.BRepGProp import BRepGProp
        from OCP.GProp import GProp_GProps
        solids = common.Solids()
        result = {'solid_count': len(solids), 'face_count': len(common.Faces()),
                  'vertex_count': len(common.Vertices()), 'solids': []}
        props=GProp_GProps()
        BRepGProp.VolumeProperties_s(common.wrapped,props,True)
        result['reported_common_Volume_mm3']=abs(common.Volume())
        result['sum_solid_volume_mm3']=sum(abs(s.Volume()) for s in solids)
        result['OnlyClosed_volume_mm3']=abs(props.Mass())
        solid_faces=[f for s in solids for f in s.Faces()]
        free_faces=[f for f in common.Faces() if not any(f.wrapped.IsSame(sf.wrapped) for sf in solid_faces)]
        result['faces_outside_solids']=[]
        for face in free_faces:
            info=face_info(face)
            if faces:
                info['closest_original_faces']={pid:nearest_faces(np.asarray(info['center_world_mm']),rows) for pid,rows in faces.items()}
            result['faces_outside_solids'].append(info)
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
    current_p4 = moved('P0', query['state']['parts']['P0']['world_transform'])
    current_p5 = moved('P7', moving)
    actual = pair(current_p5, current_p4, face_catalogs={'P7':catalog('P7',current_p5),'P0':catalog('P0',current_p4)})
    exact = {'P0':pair(moved('P7',goal),current_p4,face_catalogs={'P7':catalog('P7',moved('P7',goal)),'P0':catalog('P0',current_p4)})}
    recorded = next(a['CAD'] for a in sample['CAD_part_pair_fallback'] if a['pair']==['P7','P0'])
    if any(actual[o]['intersection_volume_mm3']!=recorded[o]['intersection_volume_mm3'] for o in ('forward','reverse')):
        raise ValueError('Recorded terminal CAD volume did not reproduce exactly')
    print(json.dumps({'input_sha256': hashes, 'goal_manifest_world_m': goal.tolist(),
        'actual_world_m': moving.tolist(), 'actual_P7_P0': actual, 'exact_goal_pairs': exact,
        'Boolean_operations': count, 'CAD_wall_time_s': time.perf_counter()-started,
        'surface_mapping_note': 'STEP face indices preserved by rigid transform; closest original trimmed faces by distance at common-face centroid. No distance threshold changes the collision decision.'}, allow_nan=False), flush=True)


if __name__=="__main__":worker()
