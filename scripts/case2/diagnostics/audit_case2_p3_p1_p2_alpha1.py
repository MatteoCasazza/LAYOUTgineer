"""Audit only recorded alpha=1 carried P3 against installed P1/P2."""
import json
from pathlib import Path
import runpy
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
AUDIT = runpy.run_path(str(Path(__file__).with_name('audit_case2_p3_p0_cad_segment.py')))
SOURCE = ROOT / 'results/case2/sampled_joint_path/p3_p0_fallback_edge_report.json'
OUTPUT = SOURCE.with_name('p3_p1_p2_alpha1_cad_report.json')


def nominal_transform(record):
    pose = record['nominal_pose']
    if pose['maps'] != 'part_local_to_assembly':
        raise ValueError('Unexpected mapping')
    x, y, z, w = pose['quaternion_xyzw']
    t = np.eye(4)
    t[:3,:3] = [[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]
    t[:3,3] = np.array(pose['translation_mm']) * .001
    return t


def main():
    import cadquery as cq
    import OCP
    start = time.perf_counter()
    data = json.loads(SOURCE.read_text())
    if AUDIT['digest'](ROOT / data['source_report']) != data['source_report_sha256']:
        raise ValueError('Recorded source changed')
    for relative, digest in data['input_sha256'].items():
        if AUDIT['digest'](ROOT / relative) != digest:
            raise ValueError('Protected input changed: ' + relative)
    if not {'P1','P2'}.issubset(data['installed_parts']):
        raise ValueError('Missing installed predecessors')
    sample = data['fallback_edge']['samples'][-1]
    if sample['alpha'] != 1 or sample['object_phase'] != 'carried':
        raise ValueError('Expected pre-release alpha=1')
    actual = np.array(sample['TCP_world']) @ np.array(data['T_TCP_part'])
    if not np.array_equal(actual, sample['piece_state']['part_world_transform']):
        raise ValueError('Recorded carried pose mismatch')
    reference = ROOT / data['CAD_sweep_reference']['path']
    if AUDIT['digest'](reference) != data['CAD_sweep_reference']['sha256']:
        raise ValueError('CAD sweep reference changed')
    cad = AUDIT['CAD']
    for relative, digest in json.loads(reference.read_text())['input_sha256'].items():
        if AUDIT['digest'](cad / relative) != digest:
            raise ValueError('CAD input changed: ' + relative)
    manifest = cad / 'design_manifest.json'
    records = {p['id']:p for p in json.loads(manifest.read_text())['parts']}
    assembly = np.array(data['world_assembly_transform_m'])
    worlds = {pid:assembly @ nominal_transform(records[pid]) for pid in ('P1','P2','P3')}
    goal = worlds['P3']
    if not np.array_equal(goal, data['nominal_goal_P3_world_m']):
        raise ValueError('Manifest goal mismatch')
    shapes, imports = {}, {}
    for pid in ('P3','P1','P2'):
        path = cad / records[pid]['files']['step']
        solids = cq.importers.importStep(str(path)).solids().vals()
        if len(solids) != 1 or not solids[0].isValid():
            raise ValueError('Invalid STEP ' + pid)
        shape = solids[0]
        if abs(shape.Volume()-records[pid]['volume_mm3']) > max(1e-6, records[pid]['volume_mm3']*1e-7):
            raise ValueError('STEP volume mismatch ' + pid)
        shapes[pid] = shape
        imports[pid] = {'path':path.relative_to(ROOT).as_posix(), 'sha256':AUDIT['digest'](path), 'valid':True, 'volume_mm3':shape.Volume()}
    def world_shape(pid, pose):
        transform = pose.copy()
        transform[:3,3] *= 1000
        return AUDIT['move_step'](shapes[pid], transform)
    moving = world_shape('P3',actual)
    nominal = world_shape('P3',goal)
    report = {'source_report':SOURCE.relative_to(ROOT).as_posix(), 'source_sha256':AUDIT['digest'](SOURCE),
        'alpha':1., 'object_phase':'carried', 'installed_parts':data['installed_parts'],
        'P3_actual_world_m':actual.tolist(), 'P3_nominal_manifest_world_m':goal.tolist(),
        'actual_minus_goal_translation_mm':((actual[:3,3]-goal[:3,3])*1000).tolist(),
        'actual_minus_goal_rotation_matrix':(actual[:3,:3]-goal[:3,:3]).tolist(),
        'actual_goal_matrix_max_abs':float(np.max(np.abs(actual-goal))),
        'installed_pose_provenance':'Recorded world assembly frame @ hash-checked manifest nominal pose; recorded installed predecessor policy. Carried P3 always TCP @ recorded attachment.',
        'CAD_version':'V2.1.1', 'cadquery_version':cq.__version__, 'OCP_version':OCP.__version__,
        'imports':imports, 'pairs':{}, 'CAD_verifications':4, 'boolean_operations':8}
    for pid in ('P1','P2'):
        t = time.perf_counter()
        obstacle = world_shape(pid,worlds[pid])
        result = AUDIT['audit_pair'](moving, obstacle)
        nominal_result = AUDIT['audit_pair'](nominal, obstacle)
        report['pairs'][pid] = {'pair':['P3',pid], 'P3_world_m':actual.tolist(), 'predecessor_world_m':worlds[pid].tolist(),
            'CAD':result, 'nominal_goal_CAD_comparison_only':nominal_result, 'elapsed_s':time.perf_counter()-t,
            'eligible_for_named_fallback':result['reliable'] and result['intersection_volume_mm3']==0}
        print(pid, json.dumps(report['pairs'][pid]), flush=True)
    report['CAD_wall_time_s'] = time.perf_counter()-start
    report['source_unchanged'] = report['source_sha256'] == AUDIT['digest'](SOURCE)
    report['diagnostic_sha256'] = AUDIT['digest'](Path(__file__))
    AUDIT['write_report'](OUTPUT,report)
    print('REPORT', OUTPUT, 'TIME', report['CAD_wall_time_s'], flush=True)


if __name__ == '__main__':
    main()
