"""Runner-only base placement and world-task-frame telemetry. No physical policy edits."""
import math
import sys
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src'))
from thesis.benchmarks.case2_cycle_candidate import fingerprint
from thesis.benchmarks.case2_pybullet_batch_validator import LAYOUT_KEY

def planar_transform(pose,z=.75):
    c,s=math.cos(pose['yaw']),math.sin(pose['yaw'])
    return np.array([[c,-s,0.,pose['x']],[s,c,0.,pose['y']],[0.,0.,1.,z],[0.,0.,0.,1.]])

def pose_transform(api,position,quaternion):
    t=np.eye(4);t[:3,:3]=np.asarray(api.getMatrixFromQuaternion(quaternion)).reshape(3,3);t[:3,3]=position;return t

def root_from_inertial(world_inertial,root_inertial):
    return np.asarray(world_inertial)@np.linalg.inv(np.asarray(root_inertial))

def check_bases(session):
    import pybullet as p
    records={}
    for label,arm in session.robots.items():
        position,quaternion=p.getBasePositionAndOrientation(arm['body'])
        inertial=p.getDynamicsInfo(arm['body'],-1)
        measured=root_from_inertial(pose_transform(p,position,quaternion),pose_transform(p,inertial[3],inertial[4]))
        expected=planar_transform(session.candidate['layout'][label+'_base'])
        lookup=session.api.base_transform(LAYOUT_KEY,label)
        actual_error=session.api.pose_error(measured,expected);lookup_error=session.api.pose_error(lookup,expected)
        for error in (actual_error,lookup_error):
            if error['position_error_m']>session.api.SEARCH['mapping_fk_position_tolerance_m'] or error['orientation_error_rad']>session.api.SEARCH['mapping_fk_orientation_tolerance_rad']:
                raise ValueError('candidate_base_readback_or_lookup_mismatch:'+label)
        records[label]={'T_world_root':measured.tolist(),'T_world_candidate':expected.tolist(),
            'actual_root_residual':actual_error,'lookup_residual':lookup_error,
            'T_root_inertial':pose_transform(p,inertial[3],inertial[4]).tolist()}
    return records

def world_frames(scene,tasks):
    return {'goals':scene['goal_transforms'],
        'sources':{name:scene['frames'][name] for name in scene['source_stations']},
        'task_TCP_world':{pid:{name:waypoint['world_transform'] for name,waypoint in task['waypoints'].items()} for pid,task in tasks.items()}}

def nominal_world_frames(nominal):
    from thesis.benchmarks.case2_static_scene import build_case2_static_scene
    from thesis.benchmarks.case2_endpoint_ik import endpoint_tasks
    scene=build_case2_static_scene('v2');rows,_=endpoint_tasks(scene)
    tasks={pid:next(t for t in rows if t['part']==pid and t['robot']==a['robot'] and t['variant']==a['grasp_variant']) for pid,a in nominal['allocation'].items()}
    return world_frames(scene,tasks)

def record_entry(session,expected_frame_sha):
    bases=check_bases(session);frames=world_frames(session.scene,session.tasks)
    if fingerprint(frames)!=expected_frame_sha:raise ValueError('base_probe_changed_fixed_world_task_frames')
    return {'entry':bases,'world_frame_sha256':fingerprint(frames),'HOME_mapping':session.mapping,
        'home_joints':session.homes,'root_readback_calls':1,'max_root_position_error_m':max(x['actual_root_residual']['position_error_m'] for x in bases.values()),
        'max_root_orientation_error_rad':max(x['actual_root_residual']['orientation_error_rad'] for x in bases.values()),
        'checks':'actual URDF roots, local inertial correction, candidate lookup, unchanged world targets; existing 2e-6m/2e-5rad mapping gates'}

def record_sample(session):
    bases=check_bases(session);audit=session.report['base_audit'];audit['root_readback_calls']+=1
    audit['max_root_position_error_m']=max(audit['max_root_position_error_m'],*(v['actual_root_residual']['position_error_m'] for v in bases.values()))
    audit['max_root_orientation_error_rad']=max(audit['max_root_orientation_error_rad'],*(v['actual_root_residual']['orientation_error_rad'] for v in bases.values()))
