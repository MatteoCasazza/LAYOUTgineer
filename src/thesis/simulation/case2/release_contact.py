"""Audited P1 terminal-lip contact rule; no diagnostic imports."""
import copy
import math
import numpy as np
import pybullet as p
from thesis.benchmarks.case2_grasp_interfaces import link_transform


def contact_geometry(raw, tool, patch, proxy, *, initial_retreat=False):
    """Qualify all raw closest-point witnesses against the declared terminal patch."""
    tcp, part = np.asarray(raw['TCP_world']), np.asarray(raw['part_world'])
    radius, margin = tool['cup_diameter_m']/2, proxy['bullet_collision_margin_m']
    tol = proxy['penetration_tolerance_m']
    angle_tol = raw['existing_mapping_angle_tolerance_rad']
    nominal_normal = part[:3, 2]
    alignment = math.acos(float(np.clip(nominal_normal @ (-tcp[:3, 2]), -1., 1.)))
    tcp_part = np.linalg.inv(part) @ tcp
    xmin, xmax, ymin, ymax, plane = np.asarray(patch)*.001
    center = tcp_part[:3, 3]
    checks = {'exact_links': raw['links'] == ['vacuum_lip', 'P1'],
        'cup_footprint_inside_declared_patch': xmin+radius <= center[0] <= xmax-radius and ymin+radius <= center[1] <= ymax-radius,
        'TCP_on_contact_plane': (plane-tol <= center[2] <= plane+margin+tol) if initial_retreat else abs(center[2]-plane) <= tol,
        'TCP_normal_alignment': alignment <= angle_tol}
    checks = {key: bool(value) for key, value in checks.items()}
    witnesses = []
    for point in raw['points']:
        a_tcp = (np.linalg.inv(tcp) @ np.r_[point['point_a_world_m'], 1.])[:3]
        b_part = (np.linalg.inv(part) @ np.r_[point['point_b_world_m'], 1.])[:3]
        normal = np.asarray(point['normal_on_B_world'])
        normal_error = math.acos(float(np.clip(normal @ nominal_normal, -1., 1.)))
        valid = {'depth_within_existing_margin': point['distance_m'] >= -margin-tol,
            'terminal_face_only': -tol <= a_tcp[2] <= margin+tol,
            'inside_cup_disk': np.linalg.norm(a_tcp[:2]) <= radius+tol,
            'on_target_flat_patch': xmin-tol <= b_part[0] <= xmax+tol and ymin-tol <= b_part[1] <= ymax+tol and abs(b_part[2]-plane) <= tol,
            'expected_surface_normal': normal_error <= angle_tol}
        valid = {key: bool(value) for key, value in valid.items()}
        witnesses.append({**point, 'is_contact': point['distance_m'] <= tol,
            'point_a_TCP_m': a_tcp.tolist(), 'point_b_P1_m': b_part.tolist(),
            'normal_TCP': (tcp[:3, :3].T @ normal).tolist(), 'normal_P1': (part[:3, :3].T @ normal).tolist(),
            'normal_error_rad': normal_error, 'checks': valid, 'qualified': all(valid.values())})
    contacts = [w for w in witnesses if w['is_contact']]
    return {'qualified': bool(contacts) and all(checks.values()) and all(w['qualified'] for w in contacts),
        'checks': checks, 'witnesses': witnesses, 'TCP_in_P1': tcp_part.tolist(), 'normal_alignment_rad': alignment,
        'bounds': {'cup_radius_m': radius, 'max_depth_m': margin, 'existing_numeric_tolerance_m': tol,
                   'existing_mapping_angle_tolerance_rad': angle_tol, 'flat_patch_mm': patch}}


def probe(world):
    robot = world.active
    points = p.getClosestPoints(robot['body'], world.loaded['object_ids']['P1'], .01,
        linkIndexA=robot['links']['vacuum_lip'], linkIndexB=-1)
    position, quaternion = p.getBasePositionAndOrientation(world.loaded['object_ids']['P1'])
    transform = np.eye(4); transform[:3, :3] = np.array(p.getMatrixFromQuaternion(quaternion)).reshape(3, 3)
    transform[:3, 3] = position
    return {'links': ['vacuum_lip', 'P1'], 'TCP_world': link_transform(robot['body'], robot['tcp_link_index']).tolist(),
        'part_world': transform.tolist(), 'part_pose_readback': [list(position), list(quaternion)],
        'existing_mapping_angle_tolerance_rad': world.api.SEARCH['mapping_fk_orientation_tolerance_rad'],
        'lip_collision_margin_m': p.getDynamicsInfo(robot['body'], robot['links']['vacuum_lip'])[11],
        'P1_collision_margin_m': p.getDynamicsInfo(world.loaded['object_ids']['P1'], -1)[11],
        'points': [{'distance_m': c[8], 'point_a_world_m': list(c[5]), 'point_b_world_m': list(c[6]),
                    'normal_on_B_world': list(c[7]), 'link_indices': [c[3], c[4]]} for c in points]}


class ReleaseLipRule:
    """One target/phase/terminal-patch exception, latched off at separation."""
    def __init__(self, tool, patch, proxy):
        self.tool, self.patch, self.proxy = tool, patch, proxy
        self.active, self.revoked_at_sample = True, None
        self.previous_height = None
        self.events = []

    @staticmethod
    def target(issue):
        return (issue.get('category') == 'robot_environment' and issue.get('object') == 'P1'
            and issue.get('links') == ['vacuum_lip', 'P1'] and issue.get('classification') == 'unexpected_penetration')

    def apply(self, snapshot, raw_probe, *, phase, sample_index):
        minimum = min((p['distance_m'] for p in raw_probe['points']), default=None)
        info = {'phase': phase, 'sample_index': sample_index, 'active_before': self.active,
                'minimum_lip_distance_m': minimum, 'allowed': False}
        self.events.append(info)
        tol = self.proxy['penetration_tolerance_m']
        if self.active and (minimum is None or minimum > tol):
            self.active, self.revoked_at_sample = False, sample_index
            info['revoked_on_separation'] = True
        context = snapshot['piece_state']
        if (not self.active or phase not in ('release', 'initial_retreat')
            or context.get('holding_part') or not context.get('part_at_nominal_goal')
            or context.get('tool_state') != {'vacuum': 'off'}):
            return snapshot
        geometry = contact_geometry(raw_probe, self.tool, self.patch, self.proxy, initial_retreat=phase == 'initial_retreat')
        info['geometry'] = geometry
        height = geometry['TCP_in_P1'][2][3]
        monotonic = self.previous_height is None or height >= self.previous_height-tol
        self.previous_height = height
        info['outward_motion'] = monotonic
        if not geometry['qualified'] or not monotonic:
            return snapshot
        out = copy.deepcopy(snapshot)
        c = out['collisions']
        removed = [issue for issue in c['unexpected'] if self.target(issue)]
        c['unexpected'] = [issue for issue in c['unexpected'] if not self.target(issue)]
        for contact in c['contacts']:
            if self.target(contact):
                contact['classification'] = 'intentional_release_terminal_lip_contact'
        anonymous = not snapshot['collision_free'] and not snapshot['collisions']['unexpected']
        out['collision_free'] = c['collision_free'] = snapshot['within_limits'] and not anonymous and not c['unexpected']
        info.update(allowed=bool(removed), qualified_contact_count=sum(w['is_contact'] for w in geometry['witnesses']))
        out['release_lip_rule'] = info
        return out
