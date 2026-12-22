"""Review-only simplification of existing P3/P6 algebra. No gate or API integration."""
import math
from thesis.benchmarks import ur5e_preflight_v2 as gate
from thesis.benchmarks.case2_capability_frames_v1 import local_frames
from thesis.kinematics.ur5e_kinematics import tool0_to_tcp_transform

VERSION = 'UR5e_P3_P6_constraint_card_v4_proposed'


def constants():
    frames = local_frames()
    tool_z = float(tool0_to_tcp_transform()[2, 3])
    out = {}
    for task in gate.TASKS:
        row = next(t for t in frames['tasks'] if t['task'] == task)
        height = row['waypoints']['pre_grasp']['T_parent_TCP'][2][3]
        z = height + tool_z - gate.legacy.D1 + gate.legacy.D6
        maximum = abs(gate.legacy.A2) + abs(gate.legacy.A3)
        out[task] = {'h_m': height, 'tool_offset_m': tool_z, 'z_m': z,
            'r_min_m': gate.legacy.D4,
            'r_max_m': math.sqrt(gate.legacy.D4**2 + (maximum + gate.legacy.D5)**2 - z*z),
            'available_m': maximum, 'D4_m': gate.legacy.D4, 'D5_m': gate.legacy.D5}
    return out


def observe(candidate, task):
    """Audit values only. Never used for admission or rejection."""
    c = constants()[task]
    base = candidate['layout']['UR5e_base']
    source = candidate['layout']['source_' + task]
    radius = math.hypot(source['x'] - base['x'], source['y'] - base['y'])
    disc = radius*radius - c['D4_m']**2
    lower = math.sqrt(max(0., disc) + c['z_m']**2) - c['D5_m']
    return {'r_m': radius, 'shoulder_discriminant_m2': disc,
        'required_length_lower_bound_m': lower,
        'margin_mm': 1000*(c['available_m']-lower), 'z_m': c['z_m']}


def text():
    c = constants()
    return '\n'.join([
        'UR5e P3/P6 PRE-GRASP: CHECK BOTH BEFORE RETURNING EACH SELECTOR',
        'Use your proposed WORLD XY, in metres: r_t=hypot(source_Pt.x-UR5e_base.x, source_Pt.y-UR5e_base.y), for t=3 AND 6.',
        'For these fixed-height downward approach frames, necessary conditions are:',
        f"P3: 0.134 <= r_3 <= {c['P3']['r_max_m']:.12f} m (upper value rounded for display).",
        f"P6: 0.134 <= r_6 <= {c['P6']['r_max_m']:.12f} m (upper value rounded for display).",
        'Exact algebra: d_t=r_t^2-0.134^2 >= 0; L_t=sqrt(d_t+z_t^2)-0.100 <= 0.817; z_3=0.1505, z_6=0.1805 m.',
        'For reporting only when d_t<0, compute L_t with max(0,d_t); the separate shoulder condition still fails.',
        'Margin_mm=1000*(0.817-L_t). Negative means a necessary length deficit, not collision or a search timeout.',
        'Frame provenance: base/source Z=0.750 m; local TCP pre_grasp=R_x(pi) with Z offsets P3=0.057, P6=0.087 m; Hand-E tool0-to-TCP=0.1565 m. Thus z_t=h_t+0.1565-0.163+0.100.',
        'Base/source yaw remains free: it changes the full target orientation but not this particular necessary XY-distance test. Fixture and all other poses/yaws remain free within the unchanged domain; choose any of the 22 orders.',
        'This is the existing exact-endpoint necessary condition, not a new gate or an artificial clearance. The matrix preflight with its existing roundoff guards remains authoritative; displayed rounded radii do not implement a validator.',
        'Passing both tests proves neither IK within limits, collision-free motion, release nor a complete cycle. Order or moving the inactive robot cannot fix a failed static bound. No supplied layout, automatic repair or replacement.',
    ])
