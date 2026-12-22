"""Proposed RCP v2 and offline Fanuc certificates; never an evaluator gate."""
import ast
import copy
import json
import math
import numpy as np
from thesis.proposers.case2_rcp_v1 import build_profile, ROOT, FANUC, TOOL
from thesis.benchmarks.case2_capability_frames_v1 import planar_frame, sha
from thesis.benchmarks.case2_cycle_candidate import fingerprint
from thesis.kinematics.ur5e_kinematics import origin_transform
from thesis.experiments.case2_vlm_rcp_block_v2 import START, END

VERSION = 'case2_fanuc_readable_RCP_v2_proposed'
FEEDBACK_VERSION = 'case2_grasp_duplicate_feedback_v6_proposed'


def model():
    profile = build_profile()
    fan = profile['payload']['robots']['Fanuc']
    chain = fan['kinematic_chain']
    moving = [i for i, j in enumerate(chain) if j['type'] != 'fixed']
    if len(moving) != 6 or moving[0] != 0 or any(chain[i]['type'] != 'revolute' for i in moving):
        raise ValueError('unsupported_chain_for_proof')
    first, last = moving[0], moving[-1]
    tail = np.eye(4)
    for j in chain[last+1:]:
        if j['type'] != 'fixed':raise ValueError('nonfixed_tail')
        tail = tail @ origin_transform(j['origin_xyz_m'], j['origin_rpy_rad'])
    tail = tail @ np.array(fan['T_mount_TCP'])
    anchor = np.array(chain[first]['origin_xyz_m'])
    lengths = [float(np.linalg.norm(j['origin_xyz_m'])) for j in chain[first+1:last+1]]
    search_path = ROOT/'src/thesis/benchmarks/case2_endpoint_ik.py'
    tree = ast.parse(search_path.read_text())
    search = next(n.value for n in tree.body if isinstance(n, ast.Assign)
                  and any(isinstance(t, ast.Name) and t.id == 'SEARCH' for t in n.targets))
    tolerances = {ast.literal_eval(k): ast.literal_eval(v) for k,v in zip(search.keys,search.values)
                  if ast.literal_eval(k) in ('position_tolerance_m','orientation_tolerance_rad')}
    return {'profile': profile, 'anchor_base_m':anchor.tolist(), 'joint_origin_lengths_m':lengths,
            'radius_m':math.fsum(lengths), 'T_L6_TCP':tail.tolist(),
            'TCP_to_L6_origin_TCP_m':np.linalg.inv(tail)[:3,3].tolist(),
            'tolerances':tolerances,
            'sources': {'URDF':{'path':str(FANUC),'sha256':sha(FANUC)},
                        'tool':{'path':str(TOOL.relative_to(ROOT)),'sha256':sha(TOOL)},
                        'FK_acceptance':{'path':str(search_path.relative_to(ROOT)),'sha256':sha(search_path)},
                        **profile['payload']['input_sha256']}}


def certificate(target_base_TCP, description=None):
    """Triangle inequality in URDF base; sufficient rejection, never acceptance."""
    m = description or model()
    target = np.asarray(target_base_TCP, dtype=float)
    if target.shape != (4,4) or not np.isfinite(target).all():raise ValueError('finite_SE3_required')
    if not np.allclose(target[3], [0,0,0,1], atol=1e-12, rtol=0) or not np.allclose(target[:3,:3].T@target[:3,:3],np.eye(3),atol=1e-10,rtol=0) or np.linalg.det(target[:3,:3]) <= 0:
        raise ValueError('proper_SE3_required')
    terminal = target @ np.linalg.inv(np.array(m['T_L6_TCP']))
    d = float(np.linalg.norm(terminal[:3,3]-np.array(m['anchor_base_m'])))
    tol = m['tolerances']; lever = float(np.linalg.norm(m['TCP_to_L6_origin_TCP_m']))
    allowance = tol['position_tolerance_m'] + 2*lever*math.sin(tol['orientation_tolerance_rad']/2)
    # Roundoff guard is tied to machine precision and transform scale; not a physical tolerance.
    scale = max(1., d, m['radius_m'], float(np.linalg.norm(target[:3,3])), lever)
    guard = float(256*np.finfo(float).eps*scale)
    return {'version':VERSION,'model_frame':'URDF base','anchor_base_m':m['anchor_base_m'],
            'L6_origin_base_m':terminal[:3,3].tolist(),'distance_m':d,'radius_m':m['radius_m'],
            'exact_pose_gap_m':d-m['radius_m'],'existing_FK_acceptance_allowance_m':allowance,
            'roundoff_guard_m':guard,'acceptance_gap_m':d-m['radius_m']-allowance,
            'necessary_condition_violated':bool(d > m['radius_m']+allowance+guard),
            'scope':'offline model certificate only; not a production gate or historical reclassification',
            'passing_meaning':'not rejected by this bound; does not prove IK, limits, collision or a continuous path'}


def frames(candidate, description=None, waypoint='pre_grasp'):
    m = description or model();local=m['profile']['payload']['required_local_frames']
    task=next(t for t in local['tasks'] if t['task']=='P1')
    wp=task['waypoints'][waypoint];parent=wp['parent_frame']
    z=local['frame_Z_m']['sources'][parent] if parent.startswith('source_') else local['frame_Z_m']['assembly_fixture']
    base=planar_frame(candidate['layout']['Fanuc_base'],local['frame_Z_m']['robot_base'])
    world=planar_frame(candidate['layout'][parent],z) @ np.array(wp['T_parent_TCP'])
    return {'T_world_TCP':world.tolist(),'T_base_TCP':(np.linalg.inv(base)@world).tolist()}


def practical_text(description=None):
    m=description or model();local=m['profile']['payload']['required_local_frames']
    p1=next(t for t in local['tasks'] if t['task']=='P1')
    lines=[
      'Case 2 RCP v2: capability context, not a supplied layout.',
      'All ten XY/yaw poses and every allowed order remain variables across the unchanged broad domain. No nominal world pose, successful layout, preferred side of the table or minimum displacement is supplied.',
      'Units are metres and radians; transforms map child coordinates into their named parent. Candidate base poses refer to the URDF base, not its centre of mass. Robot-base and source frame Z are 0.75; fixture frame Z is 0.77.',
      'Fanuc is the six-revolute-joint chain base -> L1 -> L2 -> L3 -> L4 -> L5 -> L6 -> flange -> tool_site. Its joint origins, axes and limits remain in robot_capability_profile. Allocation assigns P1/P2/P4/P5/P7 to Fanuc and P3/P6 to UR5e.',
      'The vacuum TCP is 0.080 along tool_site local +Z, not the flange origin. Cup diameter is 0.012. T_TCP_contact=Rx(pi) is a contact frame rotation, not a second 0.080 translation or an extra rotation of the required TCP target.',
      'For every waypoint use T_world_TCP=T_world_parent*T_parent_TCP and T_base_TCP=inverse(T_world_Fanuc_base)*T_world_TCP. Base yaw and source/fixture yaw may vary freely; rotate the local offsets and full orientations consistently.',
      'For P1 the pick-side parent is source_P1; deposit-side parent is assembly_fixture. All P1 local TCP rotations are Rx(pi), composed with the parent yaw. The TCP local +Z points down for these planar parents. This is a full orientation requirement, not only an XY position.',
    ]
    for name,wp in p1['waypoints'].items():
        p=np.array(wp['T_parent_TCP'])[:3,3]
        lines.append(f"P1/{name}: parent={wp['parent_frame']}; TCP local xyz=({p[0]:.6f}, {p[1]:.6f}, {p[2]:.6f}); carrying_after={wp['carrying_after']}; event={wp['event']}.")
    lines += [
      'pre_grasp is an approach endpoint before vacuum activation; grasp activates the tool only after verified contact/dwell; retreat_pick transports the attached part. pre_place approaches with that part; place requires qualified contact and exact release; retreat_place clears the released part. An independently reachable endpoint does not prove the six-edge chain or release.',
      'A model-derived NECESSARY Fanuc bound is available, independent of joint-angle choice: the J1/shoulder origin in base coordinates is (0,0,0.245). The sum of the remaining origins through J6 is 0 + 0.710 + 0 + 0.540 + 0.150 = 1.400.',
      'Compute T_base_L6=T_base_TCP*inverse(T_L6_TCP), where T_L6_TCP is derived from the two fixed URDF joints and the vacuum tool, not from a chosen arm pose. Its translation is approximately (0.240,0,0) in L6 coordinates; the full matrix in this block is authoritative. Every attainable target must obey norm(p_base_L6-(0,0,0.245)) <= 1.400 for an exact pose.',
      'For the current P1 downward orientation this gives an approximate TCP XY radius of 1.399071 about the base XY; apply the matrix equation for arbitrary yaw. This radius concerns the TCP offset from source_P1, not the source centre. It is an upper bound, not a preferred distance or a promise of reachability.',
      'The unchanged validator accepts FK position error <=0.0001 and orientation error <=0.001. For a rigorous rejection including those tolerances, enlarge the 1.400 bound by 0.0001 + 2*norm(TCP_to_L6_origin_TCP)*sin(0.001/2), approximately 0.000340. No new physical tolerance or production gate is introduced.',
      'Violating this bound is a model certificate for this endpoint, not evidence of collision. Passing it says nothing about joint limits, collision, passive robot clearance, HOME connectivity, transport, exact release or the whole cycle. Other tasks and all their waypoint frames still matter.',
      'HOME/parking and serial precedence remain fixed by the selected catalog entry. All 22 orders remain available; moving P1 later cannot change its static source/pre_grasp target, although incoming robot state and installed obstacles can change.',
      'Zero FK-qualified candidates after the recorded trial budget means no accepted proposal in that search. It is not by itself an impossibility certificate and is distinct from a measured colliding branch. Exact duplicates consume proposal slots and are identified by hashes; no repair, replacement or automatic resampling occurs.'
    ]
    return '\n'.join(lines)


def replace_block(prompt):
    if prompt.count(START)!=1 or prompt.count(END)!=1:raise ValueError('one_existing_RCP_block_required')
    before,rest=prompt.split(START);block,after=rest.split(END)
    original=json.loads(block);m=model()
    if original['robot_capability_profile']!=m['profile']:raise ValueError('historical_profile_changed')
    proposed=copy.deepcopy(original)
    proposed.update(version=VERSION,capability_summary=practical_text(m),
                    fanuc_necessary_bound={k:v for k,v in m.items() if k not in ('profile','sources')})
    return before+START+json.dumps(proposed,sort_keys=True,separators=(',',':'))+END+after


def readable_feedback(previous, own_history):
    """Retain only own measured outcomes; improve wording, do not invent missing data."""
    methods={r['slot_id'].split('/')[0] for r in own_history} | {r['source_slot'].split('/')[0] for r in previous['outcomes']}
    if len(methods)>1:raise ValueError('own_method_feedback_only')
    history=sorted(own_history,key=lambda r:(r['generation'],r['index']))
    seen={};duplicates={}
    for row in history:
        key=row.get('candidate_sha256')
        if key:duplicates[row['slot_id']]=seen.get(key);seen.setdefault(key,row['slot_id'])
    out={'version':FEEDBACK_VERSION,'best':copy.deepcopy(previous.get('best')),'source':'own measured outcomes only','outcomes':[]}
    for row in previous['outcomes']:
        e=row.get('endpoint_generation') or {};slot=row['source_slot'];duplicate=duplicates.get(slot)
        item={'slot':slot,'category':row['category'],'candidate_sha256':row.get('candidate_sha256'),
              'selector':copy.deepcopy(row.get('selector')),
              'first_stop':copy.deepcopy(row.get('first_stop')),'FK_qualified':e.get('accepted'),
              'IK_trials':e.get('IK_trials'),'FK_checked_representations':e.get('FK_checks'),
              'endpoint_collision_checks':e.get('endpoint_collision_checks'),
              'first_measured_collision':copy.deepcopy(row.get('first_measured_branch_collision')),
              'duplicate_of':duplicate,'slot_consumed':True,'replacement':False,
              'diagnosis':e.get('interpretation') or 'Endpoint-generation evidence absent; no inference supplied.'}
        if e.get('accepted')==0:
            item['diagnosis']='No FK-qualified proposal in the recorded trials. This is search-inconclusive, not an impossibility certificate. Collision checks at this endpoint are separately counted; zero means none were tested.'
        if duplicate:item['duplicate_note']='Identical decoded candidate hash to '+duplicate+'; consumes another slot. This records repetition, not model intent.'
        out['outcomes'].append(item)
    out['batch_summary']={'slots':len(out['outcomes']),
        'zero_FK_qualified':sum(x['FK_qualified']==0 for x in out['outcomes']),
        'duplicates':sum(x['duplicate_of'] is not None for x in out['outcomes']),
        'interpretation':'Repeated hashes are observations, not model intent. No FK proposal in a bounded search is not a physical impossibility proof.'}
    return out


def forward_TCP(joints, description=None):
    """Pure URDF matrix product for auditing archived readbacks; no IK/backend."""
    m=description or model();fan=m['profile']['payload']['robots']['Fanuc']
    q=iter(joints);T=np.eye(4)
    for j in fan['kinematic_chain']:
        T=T@origin_transform(j['origin_xyz_m'],j['origin_rpy_rad'])
        if j['type']=='revolute':
            theta=next(q);a=np.array(j['axis'],dtype=float);a/=np.linalg.norm(a)
            K=np.array([[0,-a[2],a[1]],[a[2],0,-a[0]],[-a[1],a[0],0]])
            Q=np.eye(4);Q[:3,:3]=np.eye(3)+math.sin(theta)*K+(1-math.cos(theta))*(K@K);T=T@Q
    if next(q,None) is not None:raise ValueError('six_joints_required')
    return T@np.array(fan['T_mount_TCP'])
