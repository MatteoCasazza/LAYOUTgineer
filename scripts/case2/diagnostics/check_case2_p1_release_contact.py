"""Audit nominal lip contact; replay only recorded release and released suffix."""
import argparse
import copy
import json
import math
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'src'))

import numpy as np
import pybullet as p
from thesis.benchmarks import case2_sampled_joint_path as sampler
from thesis.benchmarks.case2_grasp_interfaces import link_transform
from thesis.benchmarks.case2_fanuc_proxy_pybullet import digest, temporary_derivative, PROXY_PATH
from thesis.benchmarks.case2_static_pybullet import direct_connection, load_case2_static_scene
from check_case2_base_translation_candidate import candidate_api, PROPOSAL_PATH, CANDIDATE
from diagnose_case2_p1_place_axis import SOURCE

CAD_SOURCE = ROOT/'results/case2/joint_detour/p1_pre_place_P0_CAD.json'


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


def audit(world, recorded, source, tool, patch, proxy):
    grasp = recorded['response']['tasks']['P1']['evidence']['segments'][1]['to_candidate']
    world.reset('source')
    world.check(grasp['joint_solution'], 'source', True, closed=True)
    grasp_probe = probe(world)
    world.reset('released')
    place = source['recorded_place']
    released = world.check(place['joint_solution'], 'released', False, closed=False)
    released_probe = probe(world)
    nominal = contact_geometry(grasp_probe, tool, patch, proxy)
    release = contact_geometry(released_probe, tool, patch, proxy)
    relative_error = world.api.pose_error(nominal['TCP_in_P1'], release['TCP_in_P1'])
    matches = (nominal['qualified'] and release['qualified']
        and relative_error['position_error_m'] <= proxy['penetration_tolerance_m']
        and relative_error['orientation_error_rad'] <= world.api.SEARCH['mapping_fk_orientation_tolerance_rad'])
    return {'same_intentional_contact': matches, 'nominal_grasp': {'raw': grasp_probe, 'geometry': nominal},
        'post_release': {'raw': released_probe, 'geometry': release, 'snapshot': sampler.compact_sample(released)},
        'relative_TCP_pose_error': relative_error}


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


class SuffixStop(RuntimeError):
    pass


class ReleasedWorld:
    def __init__(self, world, rule, wall_s=30., max_samples=1024):
        self._scene_world, self.rule = world, rule
        self.deadline, self.max_samples = time.perf_counter()+wall_s, max_samples
        self.samples, self.mode, self.frozen_pose = [], 'pre_release', None

    def __getattr__(self, name):
        return getattr(self._scene_world, name)

    def guard(self):
        if time.perf_counter() >= self.deadline:
            raise SuffixStop('max_wall_time_s')

    def check(self, q, phase, allow_contact, attachment=None, closed=False):
        self.guard()
        if len(self.samples) >= self.max_samples:
            raise SuffixStop('max_samples')
        # Released contact is always judged by the geometric rule, including alpha=0.
        raw = self._scene_world.check(q, phase, False if phase == 'released' else allow_contact, attachment, closed)
        measured = probe(self._scene_world)
        before = copy.deepcopy(raw['collisions']['unexpected'])
        if phase == 'released':
            pose = measured['part_pose_readback']
            if self.frozen_pose is None:
                self.frozen_pose = copy.deepcopy(pose)
            fixed = pose == self.frozen_pose and raw['piece_state']['part_world_transform'] == self.goal.tolist()
            raw['released_piece_stationary'] = fixed
            if not fixed:
                raw['collision_free'] = raw['collisions']['collision_free'] = False
                raw['collisions']['unexpected'].append({'category': 'released_piece_pose_changed'})
            raw = self.rule.apply(raw, measured, phase=self.mode, sample_index=len(self.samples))
        raw['raw_unexpected_before_release_rule'] = before
        raw['lip_geometry_query'] = measured
        raw['diagnostic_sample_index'] = len(self.samples)
        self.samples.append(raw)
        self.guard()
        return raw


def replay_suffix(world, source, audit_result, tool, patch, proxy):
    from case2_exact_goal_release import robot_gate, post_release
    from thesis.benchmarks.case2_joint_detour import DetourBudget, search_joint_detour, connection_row
    place = source['recorded_place']
    attachment = np.asarray(source['T_TCP_P1'])
    rule = ReleaseLipRule(tool, patch, proxy)
    checked = ReleasedWorld(world, rule)
    begun = time.perf_counter()
    result = {'status': 'path_search_exhausted', 'HOME_verified': False,
        'budget': {'max_wall_s': 30., 'max_samples': 1024, 'HOME_seed': 7, 'HOME_max_nodes': 32,
                   'HOME_max_proposals': 128, 'HOME_max_wall_s': 15.},
        'samples': checked.samples, 'rule_events': rule.events, 'edges': [],
        'CAD_queries': 0, 'prefix_replayed': False, 'inventory_update_before_HOME': False}
    try:
        world.reset('carried')
        carried = checked.check(place['joint_solution'], 'carried', True, attachment, closed=True)
        matrix = np.asarray(carried['TCP_world']) @ attachment
        old = source['placement_edge']['boundary_event']
        if not np.array_equal(matrix, old['pre_release_transported_world_m']):
            raise ValueError('Recorded pre-release transported pose changed')
        gate = robot_gate(carried, world)
        result['release_event'] = {'pre_release_transported_world_m': matrix.tolist(),
            'recorded_CAD_proof': old['pre_release_carried_snapshot'].get('CAD_P1_P0_fallback'),
            'robot_gate': sampler.compact_sample(gate), 'executed': False}
        if not gate['collision_free']:
            result['first_blocking_sample'] = gate
            return result
        checked.mode = 'release'
        released = post_release(checked, place['joint_solution'], None)
        result['release_event'].update(executed=True, goal_world_m=world.goal.tolist(), snapshot=sampler.compact_sample(released))
        if not released['collision_free']:
            result['first_blocking_sample'] = released
            return result
        # retreat_place and pre_place have the same TCP target; reuse the recorded branch.
        retreat_q = source['recorded_start']['joint_solution']
        if not np.array_equal(world.task['waypoints']['pre_place']['world_transform'], world.task['waypoints']['retreat_place']['world_transform']):
            raise ValueError('Retreat target differs from recorded pre_place')
        retreat = {'name': 'retreat_place', 'joint_solution': list(retreat_q), 'id': source['recorded_start']['id']}
        checked.mode = 'initial_retreat'
        row = sampler.validate_edge(checked, place, retreat, None)
        result['edges'].append(row)
        if not row['segment_ok']:
            result['first_blocking_sample'] = row['first_failed_sample']
            return result
        if rule.active:
            result['reason'] = 'lip_not_separated_at_retreat_place'
            return result
        checked.mode = 'HOME_return'
        checked.guard()
        left = checked.max_samples-len(checked.samples)
        if left <= 0:
            raise SuffixStop('max_samples')
        home = {'name': 'HOME_end', 'joint_solution': list(world.active['home_joints_rad']), 'id': 0}
        search = search_joint_detour(checked, retreat, home, budget=DetourBudget(seed=7, max_nodes=32,
            max_proposals=128, max_collision_checks=left, max_wall_time_s=min(15., checked.deadline-time.perf_counter())),
            stop_exceptions=(SuffixStop,))
        returning = connection_row(search)
        result['edges'].append(returning)
        if not returning['segment_ok']:
            result['first_blocking_sample'] = returning['first_failed_sample']
            return result
        actual = [p.getJointState(world.active['body'], i)[0] for i in world.active['arm_joint_indices']]
        final = checked.samples[-1]
        result['HOME_verified'] = (actual == home['joint_solution'] and final['collision_free']
            and final['piece_state']['tool_state'] == {'vacuum': 'off'} and final.get('released_piece_stationary') is True)
        result['final_HOME_readback'] = actual
        result['status'] = 'pass' if result['HOME_verified'] else 'path_search_exhausted'
        return result
    except SuffixStop as exc:
        result['reason'] = str(exc)
        return result
    finally:
        result['revoked_at_sample'] = rule.revoked_at_sample
        result['computation'] = {'samples': len(checked.samples), 'wall_time_s': time.perf_counter()-begun}


def run(output, audit_only=False):
    output = Path(output).resolve()
    if output.exists() or not output.is_relative_to(ROOT/'results') or subprocess.run(['git', 'check-ignore', '-q', str(output)], cwd=ROOT).returncode:
        raise ValueError('Choose fresh ignored output')
    recorded, source = (json.loads(path.read_text(encoding='utf-8')) for path in (SOURCE, CAD_SOURCE))
    evidence = recorded['response']['tasks']['P1']['evidence']
    event = source['placement_edge']['boundary_event']
    if not event['executed'] or not event['robot_gate']['collision_free'] or not source['protected_inputs_unchanged']:
        raise ValueError('Recorded CAD placement and release gate required')
    protected = {**source['input_sha256'], str(CAD_SOURCE): digest(CAD_SOURCE), str(SOURCE): digest(SOURCE),
        str(PROXY_PATH): digest(PROXY_PATH), str(PROPOSAL_PATH): digest(PROPOSAL_PATH)}
    if any(digest(ROOT/key) != sha for key, sha in protected.items()):
        raise ValueError('Protected input changed')
    api, helper = candidate_api(json.loads(PROPOSAL_PATH.read_text())['base_proposal'])
    scene = api.build_case2_static_scene('v2')
    tasks, frames = api.endpoint_tasks(scene)
    task = next(t for t in tasks if t['part'] == 'P1' and t['robot'] == 'Fanuc' and t['variant'] == 'nominal')
    if task != evidence['selected_task']:
        raise ValueError('Recorded task changed')
    records = {r['id']: r for r in json.loads((ROOT/frames['manifest_path']).read_text())['parts']}
    tool_path = ROOT/json.loads((ROOT/'assets/case2/task_frames/fanuc_lateral_candidates_v2.json').read_text())['tool_config']
    tool, proxy = json.loads(tool_path.read_text()), json.loads(PROXY_PATH.read_text())
    protected[str(tool_path)] = digest(tool_path)
    inputs = helper.resolve_fanuc_inputs(Path.home()/'Downloads/fanuc_crx_10ia_l.urdf', Path.home()/'Downloads/visual.zip')
    report = {'schema': 'case2_P1_release_lip_audit_v1', 'audit_only': audit_only,
        'source_reports': [str(SOURCE), str(CAD_SOURCE)], 'input_sha256': protected,
        'scope': 'Restore grasp/contact for comparison, then only recorded release -> retreat_place -> HOME; no carried-prefix replay',
        'inventory_before': evidence['inventory_before'], 'inventory_committed': False,
        'implementation_sha256': digest(Path(__file__))}
    with temporary_derivative(*inputs, tool_config_path=tool_path) as (path, metadata):
        with direct_connection() as client:
            loaded = load_case2_static_scene(scene)
            robots = helper.load_home_robots(CANDIDATE, path, client)
            mapping = api.validate_mapping(CANDIDATE, robots, tool)
            if any(mapping[r]['T_world_base'] != evidence['mapping'][r]['T_world_base'] for r in robots):
                raise ValueError('Base pose changed')
            world = sampler.TaskScene(api, scene, loaded, robots, task, records)
            world.installed = evidence['installed_parts']
            report['audit'] = audit(world, recorded, source, tool, records['P1']['natural_flat_region_local_mm'], proxy)
            report['status'] = 'audit_pass' if report['audit']['same_intentional_contact'] else 'contact_mismatch'
            if not audit_only and report['audit']['same_intentional_contact']:
                report['suffix'] = replay_suffix(world, source, report['audit'], tool, records['P1']['natural_flat_region_local_mm'], proxy)
                report['status'] = report['suffix']['status']
                report['inventory_committed'] = report['suffix'].get('HOME_verified', False)
    report['protected_inputs_unchanged'] = all(digest(ROOT/key) == sha for key, sha in protected.items())
    if not report['protected_inputs_unchanged']:
        raise RuntimeError('Protected inputs changed')
    report['inventory_after'] = dict(evidence['inventory_before'])
    if report['inventory_committed']:
        report['inventory_after']['P1'] = 'installed_goal'
    report['full_timed_task_validated'] = False
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, separators=(',', ':'), allow_nan=False)+'\n', encoding='utf-8')
    print(json.dumps({'status': report['status'], 'same_contact': report['audit']['same_intentional_contact'],
        'comparison': report['audit']['relative_TCP_pose_error'],
        'contacts': {key: {'checks': report['audit'][key]['geometry']['checks'],
            'witnesses': [w for w in report['audit'][key]['geometry']['witnesses'] if w['is_contact']],
            'lip_margin': report['audit'][key]['raw']['lip_collision_margin_m'],
            'P1_margin': report['audit'][key]['raw']['P1_collision_margin_m']} for key in ('nominal_grasp', 'post_release')},
        'suffix': {key: report.get('suffix', {}).get(key) for key in ('status', 'HOME_verified', 'revoked_at_sample', 'computation')},
        'output': str(output)}, indent=2), flush=True)
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--audit-only', action='store_true')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    run(args.output, args.audit_only)
