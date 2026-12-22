"""Necessary pre_grasp certificates for nominal allocation; explicit opt-in only.

Fanuc: triangle inequality through J6, with unchanged existing FK allowances.
UR5e: reuse unchanged P3/P6 v2 algebra and roundoff policy.
No solver, simulation, collision exemptions or acceptance/feasibility claim.
"""
import copy
from functools import lru_cache
from pathlib import Path
import numpy as np
from thesis.benchmarks import ur5e_preflight_v2 as ur
from thesis.proposers import fanuc_rcp_context_v2 as fan
from thesis.benchmarks.case2_capability_frames_v1 import ROOT,local_frames,planar_frame,sha
from thesis.benchmarks.case2_cycle_candidate import fingerprint
VERSION='case2_seven_pre_grasp_necessary_v3'
TASKS=('P1','P2','P3','P4','P5','P6','P7')
FANUC_TASKS=('P1','P2','P4','P5','P7')
SCOPE='Necessary condition only; not IK, joint-limit, collision, path, release or cycle feasibility.'


@lru_cache(maxsize=1)
def _description():
    m=fan.model();pins={}
    for key,value in m['sources'].items():
        if isinstance(value,dict):
            path=Path(value['path']);path=path if path.is_absolute() else ROOT/path
            pins[str(path)]=value['sha256']
        elif not key.startswith('external:'):
            pins[str(ROOT/key)]=value
    pins[str(Path(fan.__file__).resolve())]=sha(fan.__file__)
    return m,pins


def description():
    m,pins=_description()
    for path,digest in pins.items():
        if sha(path)!=digest:raise ValueError('Fanuc_preflight_model_changed:'+path)
    return m,dict(pins)


def frames(candidate,task):
    d=local_frames();row=next(t for t in d['tasks'] if t['task']==task)
    local=np.array(row['waypoints']['pre_grasp']['T_parent_TCP'])
    robot='Fanuc' if task in FANUC_TASKS else 'UR5e'
    base=planar_frame(candidate['layout'][robot+'_base'],d['frame_Z_m']['robot_base'])
    source=planar_frame(candidate['layout']['source_'+task],d['frame_Z_m']['sources']['source_'+task])
    world=source@local
    return {'T_world_base':base.tolist(),'T_source_pre_grasp_TCP':local.tolist(),
        'T_world_TCP':world.tolist(),'T_base_TCP':(np.linalg.inv(base)@world).tolist()}


def check_task(candidate,task):
    if task not in TASKS:raise ValueError('unsupported_pre_grasp')
    robot='Fanuc' if task in FANUC_TASKS else 'UR5e'
    if candidate['allocation'][task]!={'robot':robot,'grasp_variant':'nominal'}:
        raise ValueError('nominal_allocation_required:'+task)
    if robot=='UR5e':
        cert=copy.deepcopy(ur.check_task(candidate,task))
        cert.pop('certificate_sha256');cert['source_certificate_version']=cert['version']
    else:
        model,pins=description();transforms=frames(candidate,task)
        bound=fan.certificate(transforms['T_base_TCP'],model)
        rejected=bound['necessary_condition_violated']
        cert={'candidate_sha256':fingerprint(candidate),'task':task,'action':task,
            'phase':'pre_grasp','waypoint':'pre_grasp','decision':'certified_unreachable' if rejected else 'not_excluded',
            'reason':'Fanuc_'+task+'_pre_grasp_necessary_reach_violation' if rejected else 'necessary_bound_not_excluding',
            'available_length_m':bound['radius_m']+bound['existing_FK_acceptance_allowance_m'],
            'required_length_lower_bound_m':bound['distance_m'],'excess_m':bound['acceptance_gap_m'],
            'margin_mm':-1000*bound['acceptance_gap_m'],
            'margin_definition':'1000*(URDF J1-to-J6 triangle radius + existing FK allowance - required J1-to-J6 distance); roundoff guard separate',
            'violated_condition':'Fanuc_shoulder_to_J6_triangle_bound' if rejected else None,
            'shoulder_discriminant_m2':None,'model_bound':bound,
            'input_sha256':{**local_frames()['input_sha256'],**pins},**transforms}
    cert.update(version=VERSION+':task',robot=robot,scope=SCOPE)
    cert['certificate_sha256']=fingerprint(cert)
    return cert


def check(candidate):
    children=[check_task(candidate,t) for t in TASKS]
    first=next((c for c in children if c['decision']=='certified_unreachable'),None)
    result=copy.deepcopy(first) if first else {'candidate_sha256':fingerprint(candidate),
        'decision':'not_excluded','task':None,'action':None,'phase':'pre_grasp','waypoint':'pre_grasp',
        'reason':'all_seven_necessary_bounds_not_excluding','scope':SCOPE}
    result.pop('certificate_sha256',None)
    result.update(version=VERSION,checked_tasks=list(TASKS),checks=children,
        selection_rule='evaluate all seven; first certified rejection in P1..P7, independent of selected schedule')
    result['certificate_sha256']=fingerprint(result)
    return result


def rejection(candidate,domain,report=None):
    if domain.get('in_domain') is not True or not domain.get('validation_complete'):return None
    cert=check(candidate)
    if report is not None:report['reachability_preflight']=cert
    if cert['decision']!='certified_unreachable':return None
    return {'candidate':candidate,'candidate_sha256':fingerprint(candidate),'domain':domain,
        'evaluation_status':'reachability_rejected','simulation_complete':False,
        'validation_complete':True,'motion_feasible':False,'physical_validation_status':'not_run',
        'makespan_s':None,'cycle_time_s':None,'M':None,'A':None,'J':None,
        'reachability_preflight':cert,'failure_reasons':[cert['reason']],
        'first_failure':{'task':cert['task'],'action':cert['task'],'phase':'pre_grasp',
            'waypoint':'pre_grasp','reason':cert['reason'],'status':'reachability_rejected','certificate':cert}}


def verify_certificate(certificate,candidate):
    if certificate!=check(candidate):raise ValueError('seven_pre_grasp_certificate_integrity')
    return True


def contract():
    _,pins=description()
    return {'version':VERSION,'tasks':list(TASKS),'waypoint':'pre_grasp',
        'stage':'after unchanged geometric domain; before physical search',
        'rejection_status':'reachability_rejected','all_methods_identical':True,
        'replacement':False,'passing_meaning':'not excluded; never a feasibility certificate',
        'Fanuc_numeric_policy':'reuse fanuc_rcp_context_v2.certificate, same FK allowance and 256 eps scale guard',
        'UR5e_numeric_policy':'reuse ur5e_preflight_v2, same original 128 eps guards',
        'source_sha256':sha(__file__),'Fanuc_model_pins':pins}
