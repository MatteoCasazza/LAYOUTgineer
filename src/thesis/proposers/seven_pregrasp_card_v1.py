"""Compact seven-waypoint RCP proposal; not integrated into any historical prompt."""
from thesis.benchmarks import seven_pregrasp_preflight_v3 as reach
from thesis.benchmarks.case2_capability_frames_v1 import local_frames


def text():
    d=local_frames();m,_=reach.description()
    lines=['SEVEN REQUIRED PRE-GRASP CHECKS (necessary only, never feasibility)',
        'Use your proposed world poses B_robot and S_t, metres/radians. For each t, T=inv(B_robot)*S_t*L_t; rotate the entire local pose with source yaw. Base/source Z=0.750 m.',
        'Local L_t orientation is Rx(pi); source-local TCP translations (x,y,z) below are model offsets, not layout coordinates:']
    for task in reach.TASKS:
        row=next(r for r in d['tasks'] if r['task']==task)
        xyz=[row['waypoints']['pre_grasp']['T_parent_TCP'][i][3] for i in range(3)]
        robot='Fanuc' if task in reach.FANUC_TASKS else 'UR5e'
        lines.append(task+' '+robot+': '+','.join(format(v,'.12g') for v in xyz)+' m.')
    lines += [
        'Fanuc P1/P2/P4/P5/P7: E=T*inv(T_L6_TCP). Let d=norm(E.xyz-(0,0,0.245)). Necessary: d<=1.400+delta, delta=0.0001+2*norm(inv(T_L6_TCP).xyz)*sin(0.001/2) (about 0.000340 m). T_L6_TCP is the pinned fixed URDF+vacuum transform in the capability data, not another TCP offset.',
        'Fanuc margin_mm=1000*(1.400+delta-d). This is an outer bound; nearby targets can still fail IK.',
        'UR5e P3/P6: r=hypot(source_t.x-UR5e_base.x,source_t.y-UR5e_base.y); D=r^2-0.134^2>=0; sqrt(D+z_t^2)-0.100<=0.817, z_P3=0.1505, z_P6=0.1805. Report margin_mm=1000*(0.817-(sqrt(max(0,D)+z_t^2)-0.100)); shoulder D remains a separate condition.',
        'These are the unchanged constituent bounds, not rounded independent validators. Exact local matrices, tool transform, existing FK allowances and floating-point guards in the versioned matrix gate are authoritative. Negative certified margin/shoulder failure is a necessary rejection, distinct from measured collision or inconclusive search.',
        'Passing all seven proves neither IK within limits, clearance, continuous motion, exact release nor a complete cycle. Both bases, all sources and fixture XY/yaw and all 22 orders remain free in the unchanged domain. No supplied layout, automatic repair or replacement.'
    ]
    return '\n'.join(lines)
