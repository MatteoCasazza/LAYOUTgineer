"""RCP v3 adds operational UR5e P3/P6 context to the unchanged Fanuc RCP v2."""
import copy
import json
from thesis.proposers import fanuc_rcp_context_v2 as previous
from thesis.benchmarks import ur5e_preflight_v2 as reach
from thesis.benchmarks.case2_capability_frames_v1 import local_frames
from thesis.kinematics.ur5e_kinematics import tool0_to_tcp_transform, tool0_to_ee_link_transform

VERSION = 'case2_RCP_v3_UR5e_P3_P6_necessary'
START, END = previous.START, previous.END


def data():
    frames = local_frames()
    return {'version': VERSION, 'preflight': reach.contract(),
        'parameters_m': {k: getattr(reach.legacy,k) for k in ('D1','D4','D5','D6','A2','A3')},
        'T_tool0_TCP': tool0_to_tcp_transform().tolist(),
        'T_tool0_ee_link': tool0_to_ee_link_transform().tolist(),
        'frame_Z_m': frames['frame_Z_m'],
        'pre_grasp_local_frames': {t['task']: t['waypoints']['pre_grasp']
            for t in frames['tasks'] if t['task'] in reach.TASKS},
        'input_sha256': {**frames['input_sha256'], **reach.MODEL_PINS}}


def text():
    d = data()
    lines = [
        'UR5e P3/P6 capability and common necessary preflight v2. This is local-frame information, not a supplied layout.',
        'P3 and P6 are both assigned to UR5e with the Hand-E TCP robotiq_hande_end. All base/source/fixture XY and yaw remain free in the unchanged broad domain, and all 22 allowed orders remain available.',
        'For each t in P3,P6, pre_grasp is the open, empty-gripper approach endpoint before contact, closure and carrying. It is required even if later task endpoints are reachable.',
        'Use T_world_TCP=T_world_source_t*T_source_t_TCP and T_base_TCP=inverse(T_world_UR5e_base)*T_world_TCP. Source yaw rotates the full local pose; UR5e base yaw changes its base-frame expression. Robot-base/source frame Z is 0.75 m.',
    ]
    for task, wp in d['pre_grasp_local_frames'].items():
        lines.append(task + '/pre_grasp: parent=' + wp['parent_frame'] +
            '; T_parent_TCP=' + json.dumps(wp['T_parent_TCP'], separators=(',',':')) +
            '. This is an approach pose with Rx(pi) relative to its source, not the source centre or grasp contact.')
    lines += [
        'The P6 frame includes the existing raised-source fixture. Derive its local offset from the recorded matrix; do not reuse the P3 height.',
        'Convert T_base_ee=T_base_TCP*inverse(T_tool0_TCP)*T_tool0_ee_link. The Hand-E tool0-to-TCP offset is 0.1565 m along tool0 +Z; the full matrices in this block define the convention.',
        'The rounded pinned UR5e model has D1=0.163, D4=0.134, D5=0.100, D6=0.100, A2=-0.425 and A3=-0.392 m. The two planar links span at most |A2|+|A3|=0.817 m. This is not a radial bound on distance from a source centre.',
        'From E=T_base_ee define T02=-E00,T12=-E10,T03=-E03,T13=-E13,T22=E20,T23=E23. Compute rho2=(D6*T12-T13)^2+(D6*T02-T03)^2 and z=T23-D1-D6*T22. Necessary conditions are rho2>=D4^2 and sqrt(rho2-D4^2+z^2)-D5<=0.817 m.',
        'The common preflight checks BOTH P3/pre_grasp and P6/pre_grasp after the oriented-footprint domain gate and before physical search, with the existing v1 floating-point guards unchanged. No new geometric/FK tolerance is introduced.',
        'Feedback margin_mm=1000*(0.817-required_length_lower_bound_m). A negative margin is a required-length deficit; a negative shoulder discriminant is a separate rejection even if that margin is positive.',
        'A certified rejection concerns the exact required endpoint in this model. It is distinct from measured collision and from a finite search with zero FK-qualified candidates or a timeout. A nonnegative length margin alone proves neither IK within limits, clearance, HOME connectivity, release nor cycle feasibility.',
        'Moving an inactive robot or choosing another order cannot change this static base/source endpoint bound. Positions and yaw remain design variables; no automatic repair or replacement is performed.'
    ]
    return '\n'.join(lines)


def replace_block(prompt):
    # Work from the v2 RCP already approved; preserve all bytes outside the block.
    if prompt.count(START) != 1 or prompt.count(END) != 1:
        raise ValueError('one_existing_RCP_block_required')
    before, rest = prompt.split(START)
    raw, after = rest.split(END)
    block = json.loads(raw)
    if block.get('version') != previous.VERSION:
        raise ValueError('RCP_v2_source_required')
    updated = copy.deepcopy(block)
    profile = updated['robot_capability_profile']
    profile['payload']['version'] = VERSION + ':profile'
    capability = profile['payload']['reachability']
    capability['preflight_version'] = reach.VERSION
    capability['tasks'] = list(reach.TASKS)
    capability['necessary_UR5e_pre_grasp'] = capability.pop('necessary_UR5e_P3_pre_grasp')
    from thesis.benchmarks.case2_cycle_candidate import fingerprint
    profile['version'] = VERSION + ':profile'
    profile['sha256'] = fingerprint(profile['payload'])
    updated.update(version=VERSION, UR5e_necessary_context=data(),
        capability_summary=block['capability_summary'] + '\n\n' + text())
    return before + START + json.dumps(updated,sort_keys=True,separators=(',',':')) + END + after
