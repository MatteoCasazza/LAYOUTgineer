"""Proposal-only representation; no sampler, campaign or physical gate change."""
import copy
import math
from thesis.experiments import case2_vlm_protocol_v2 as current
from thesis.benchmarks.case2_cycle_candidate import fingerprint
from thesis.benchmarks.case2_domain import load_case2_domain_definition
VERSION='case2_robot_relative_layout_representation_v1_proposed'
METHODS=('random','ga','base','rcp')


def wrap(theta):
    return (theta+math.pi)%(2*math.pi)-math.pi


def rotate(x,y,yaw):
    c,s=math.cos(yaw),math.sin(yaw)
    return c*x-s*y,s*x+c*y


def spec():
    x0,x1,y0,y1=load_case2_domain_definition().table_bounds
    return {'version':VERSION,'methods':list(METHODS),'continuous_dimensions':30,
        'bases':'two free world XY/yaw; unchanged physical containment domain',
        'sources':'seven (radius, azimuth in assigned-base frame, source yaw relative to assigned-base yaw)',
        'source_radius_m':[0.,math.hypot(x1-x0,y1-y0)],
        'azimuth_and_relative_yaw':'full rotation, canonical wrapping during documented coordinate conversion',
        'fixture':'free XY offset from base midpoint in Fanuc-yaw coordinates; free relative fixture yaw',
        'orders':22,'allocation':'unchanged nominal','parallelism':False,
        'physical_domain':'unchanged oriented footprints, table and seven necessary pre_grasp bounds',
        'positive_nodes':'finite offline FK-qualified points only; not boxes/annuli or continuous cells proven feasible',
        'failed_node':'bounded IK inconclusive, never an added physical impossibility gate',
        'generation_guidance':'share task-specific FK node evidence; allow full-domain component exploration; do not force a 0.35m inner radius',
        'sampling_design':'proposal: oriented containment ray intervals before radius draw; every attempted draw/empty interval/rejection explicitly counted, no clipping or hidden resampling',
        'accounting':{'one_raw_proposal_one_slot':True,'invalid_duplicate_timeout_consumes':True,
            'replacement':False,'repair':False,'raw_and_decoded_hashes_separate':True,
            'physical_entries_API_attempts_and_offline_IK_work_separate':True},
        'experiment_status':'proposal only; no new sampler, prompt, API payload or campaign manifest prepared'}


def encode(candidate):
    layout=candidate['layout'];record=next(r for r in current.catalog()['records'] if r['schedule']==candidate['schedule'])
    out={'version':VERSION,'bases':{r:copy.deepcopy(layout[r+'_base']) for r in ('UR5e','Fanuc')},
        'sources':{},'fixture':{},'order_id':record['order_id']}
    allocation=current.catalog()['allocation']
    for task in allocation:
        robot=allocation[task]['robot'];b=layout[robot+'_base'];s=layout['source_'+task]
        dx,dy=rotate(s['x']-b['x'],s['y']-b['y'],-b['yaw'])
        out['sources'][task]={'radius':math.hypot(dx,dy),'azimuth':math.atan2(dy,dx),'yaw_relative':wrap(s['yaw']-b['yaw'])}
    a,b=layout['UR5e_base'],layout['Fanuc_base'];f=layout['assembly_fixture']
    u,v=rotate(f['x']-(a['x']+b['x'])/2,f['y']-(a['y']+b['y'])/2,-b['yaw'])
    out['fixture']={'u':u,'v':v,'yaw_relative':wrap(f['yaw']-b['yaw'])}
    return out


def decode(value):
    current.v1.exact(value,('version','bases','sources','fixture','order_id'),'relative_selector')
    if value['version']!=VERSION:raise ValueError('relative_version')
    current.v1.exact(value['bases'],('UR5e','Fanuc'),'relative_bases')
    allocation=current.catalog()['allocation'];current.v1.exact(value['sources'],allocation,'relative_sources')
    layout={}
    def numbers(p,keys,name):
        current.v1.exact(p,keys,name)
        if any(type(x) not in (float,int) or not math.isfinite(x) for x in p.values()):raise ValueError('finite_relative_pose')
    for robot,p in value['bases'].items():
        numbers(p,('x','y','yaw'),robot);layout[robot+'_base']=copy.deepcopy(p)
    max_radius=spec()['source_radius_m'][1]
    for task,p in value['sources'].items():
        numbers(p,('radius','azimuth','yaw_relative'),task)
        if not 0<=p['radius']<=max_radius:raise ValueError('relative_radius_outside_full_table_diagonal')
        b=layout[allocation[task]['robot']+'_base']
        x,y=rotate(p['radius']*math.cos(p['azimuth']),p['radius']*math.sin(p['azimuth']),b['yaw'])
        layout['source_'+task]={'x':b['x']+x,'y':b['y']+y,'yaw':wrap(b['yaw']+p['yaw_relative'])}
    f=value['fixture'];numbers(f,('u','v','yaw_relative'),'fixture')
    a,b=layout['UR5e_base'],layout['Fanuc_base'];x,y=rotate(f['u'],f['v'],b['yaw'])
    layout['assembly_fixture']={'x':(a['x']+b['x'])/2+x,'y':(a['y']+b['y'])/2+y,'yaw':wrap(b['yaw']+f['yaw_relative'])}
    selector={'layout':layout,'order_id':value['order_id']}
    candidate=current.decode(selector)
    return {'raw_relative_selector_sha256':fingerprint(value),'world_selector':selector,
        'candidate':candidate,'candidate_sha256':fingerprint(candidate),
        'conversion':'only explicit polar/frame conversion and canonical yaw; no physical repair or clipping',
        'feasibility':'not evaluated'}
