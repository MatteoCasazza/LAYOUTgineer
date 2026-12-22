"""Persistent live v2 checks, general CAD pairs and qualified target release."""
import copy
import time
from types import SimpleNamespace
import numpy as np
import pybullet as p

from thesis.benchmarks.case2_cycle_v2 import CycleStop
from thesis.benchmarks.case2_cycle_v2_pybullet import PyBulletCycleSession
from thesis.benchmarks.case2_pybullet_batch_validator import ROOT, LAYOUT_KEY, _private, measured_issues
from thesis.benchmarks.case2_part_pair_cad import PartPairCADResolver, PartPairCADWorker
from thesis.benchmarks.case2_target_release_contact import compare_contacts, TargetReleaseLipRule
from thesis.benchmarks.case2_grasp_interfaces import link_transform


def probe(backend, state, target):
    arm = backend.robots['Fanuc']
    points = p.getClosestPoints(arm['body'], backend.loaded['object_ids'][target], .01,
                              linkIndexA=arm['links']['vacuum_lip'], linkIndexB=-1)
    position, quaternion = p.getBasePositionAndOrientation(backend.loaded['object_ids'][target])
    transform = np.eye(4)
    transform[:3, :3] = np.asarray(p.getMatrixFromQuaternion(quaternion)).reshape(3, 3)
    transform[:3, 3] = position
    return {'links': ['vacuum_lip', target], 'TCP_world': link_transform(arm['body'], arm['tcp_link_index']).tolist(),
        'part_world': transform.tolist(), 'part_pose_readback': [list(position), list(quaternion)],
        'existing_mapping_angle_tolerance_rad': backend.api.SEARCH['mapping_fk_orientation_tolerance_rad'],
        'lip_collision_margin_m': p.getDynamicsInfo(arm['body'], arm['links']['vacuum_lip'])[11],
        'target_collision_margin_m': p.getDynamicsInfo(backend.loaded['object_ids'][target], -1)[11],
        'points': [{'distance_m': c[8], 'point_a_world_m': list(c[5]), 'point_b_world_m': list(c[6]),
                    'normal_on_B_world': list(c[7]), 'link_indices': [c[3], c[4]]} for c in points]}


def relocate_scene(scene, layout):
    """Rigidly place resources, sources and goals before initial state creation."""
    changes = {}
    for resource, pose in layout.items():
        if resource.endswith('_base'): continue
        frame = 'fixture' if resource == 'assembly_fixture' else resource
        old = np.asarray(scene['frames'][frame]); new = old.copy()
        if pose == {'x': old[0,3], 'y': old[1,3], 'yaw': 0.}: continue
        c, s = np.cos(pose['yaw']), np.sin(pose['yaw'])
        new[:3,:3] = [[c,-s,0.],[s,c,0.],[0.,0.,1.]]
        new[0,3], new[1,3] = pose['x'], pose['y']
        delta = new @ np.linalg.inv(old); changes[resource] = delta
        scene['frames'][frame] = new.tolist()
        if resource == 'assembly_fixture':
            scene['frames']['assembly'] = (delta @ scene['frames']['assembly']).tolist()
            scene['goal_transforms'] = {pid: (delta @ t).tolist() for pid,t in scene['goal_transforms'].items()}
            names = {'P0', 'assembly_fixture'}
        else:
            scene['source_stations'][resource]['world_transform'] = new.tolist()
            names = {resource.removeprefix('source_')}
            if resource == 'source_P6': names.update(('candidate_P6_base', 'candidate_P6_neck'))
        for obj in scene['physical_objects']:
            if obj['name'] in names:
                obj['world_transform'] = (delta @ obj['world_transform']).tolist()
                if obj['name'] in scene['frames']: scene['frames'][obj['name']] = obj['world_transform']
    if changes: scene['reference_layout'] = False
    return changes


class GeneralCycleSession(PyBulletCycleSession):
    def refine_release_candidate(self, state, robot, task, candidate, ledger):
        """Preview exact release contact after the general gate, never commit it."""
        if robot != 'Fanuc':return None
        from thesis.benchmarks.case2_place_refinement import refine_nominal
        audit={'task':task,'robot':robot,'status':'running','initial_candidate':copy.deepcopy(candidate)}
        self.report.setdefault('PLACE_refinements',[]).append(audit)
        def preview(proposed):
            trial=copy.deepcopy(proposed)
            trial['parts'][task].update(phase='released',holder=None,attachment=None,
                                      world_transform=copy.deepcopy(self.goals[task]))
            trial['robots'][robot].update(holding=None,tool_closed=False)
            ledger.charge('samples');self.apply(trial)
            result=compare_contacts(self.probes[task],probe(self,trial,task),self.tool,
                self.records[task]['natural_flat_region_local_mm'],self.proxy,self.api.pose_error,target=task)
            ledger.guard();return result
        try:
            audit['before_contact']=preview(state)
            if audit['before_contact']['same_intentional_contact']:
                audit['status']='not_needed';return None
            arm=self.robots[robot];target=self.tasks[task]['waypoints']['place']['world_transform']
            def transform(position,quaternion):
                t=np.eye(4);t[:3,:3]=np.asarray(p.getMatrixFromQuaternion(quaternion)).reshape(3,3)
                t[:3,3]=position;return t
            def fk(q):
                self.api.set_joints(arm,q)
                info=p.getLinkState(arm['body'],arm['tcp_link_index'],computeForwardKinematics=True)
                return transform(info[0],info[1])@np.linalg.inv(transform(info[2],info[3]))
            fit=refine_nominal(candidate['joints_rad'],self.limits[robot],target,fk,ledger)
            audit['fit']=fit;q=fit['joints_rad'];fk(q)
            error=self.api.pose_error(link_transform(arm['body'],arm['tcp_link_index']),target)
            audit['after_FK']=error
            if not self.api.in_limits(q,self.limits[robot]) or not self.api.fk_valid(error):
                raise CycleStop('PLACE_refinement_existing_FK_gate_failed','ik_not_found')
            proposed=copy.deepcopy(state);proposed['robots'][robot]['joints_rad']=q
            audit['after_contact']=preview(proposed)
            if not audit['after_contact']['same_intentional_contact']:
                raise CycleStop('PLACE_refinement_contact_still_mismatched','contact_geometry_mismatch')
            audit['status']='proposal_pending_path_and_replay'
            return {**candidate,'id':str(candidate['id'])+':refined','joints_rad':q,
                    'FK_residual':error,'PLACE_refinement':fit['version']}
        except CycleStop as exc:
            audit.update(status='failed',reason=str(exc));raise
        finally:self.apply(copy.deepcopy(state))

    def candidates(self, state, robot, task, stage, ledger):
        if robot != 'Fanuc':
            return super().candidates(state, robot, task, stage, ledger)
        from thesis.benchmarks.case2_joint_representations import (
            equivalent_targets, RepresentationQuota, VERSION, PER_IK_QUOTA, ENDPOINT_QUOTA)
        from thesis.benchmarks.case2_grasp_interfaces import link_transform
        target = np.asarray(self.tasks[task]['waypoints'][stage]['world_transform'])
        trials = iter(self.api.candidate_solutions(robot, self.robots[robot], target,
            self.api.base_transform(LAYOUT_KEY, robot), self.limits[robot]))
        audit = {'version': VERSION, 'robot': robot, 'task': task, 'stage': stage,
            'per_IK_quota': PER_IK_QUOTA, 'endpoint_quota': ENDPOINT_QUOTA,
            'IK_trials': 0, 'proposed': 0, 'duplicates': 0, 'FK_checks': 0,
            'FK_rejected': 0, 'accepted': 0, 'complete': False, 'branches': []}
        self.report.setdefault('joint_target_generation', []).append(audit)
        options, seen = [], set()
        try:
            for index in range(ledger.task.max_trials_per_endpoint):
                ledger.charge('ik_trials'); audit['IK_trials'] += 1
                try: row = next(trials)
                except StopIteration: break
                branch = {'IK_id': index, 'seed': row.get('seed_index')}
                audit['branches'].append(branch)
                try:
                    lifts = equivalent_targets(row['joints'], state['robots'][robot]['joints_rad'], self.limits[robot])
                except RepresentationQuota as exc:
                    branch.update(admissible_count=exc.count, unvisited_count=exc.count,
                                  stop_reason='per_IK_representation_quota')
                    raise CycleStop('joint_representation_quota/incomplete', 'incomplete') from exc
                branch['admissible_count'] = len(lifts)
                if audit['proposed']+len(lifts) > ENDPOINT_QUOTA:
                    branch.update(unvisited_count=len(lifts), stop_reason='endpoint_representation_quota')
                    raise CycleStop('joint_representation_quota/incomplete', 'incomplete')
                for lift in lifts:
                    ledger.guard(); audit['proposed'] += 1
                    key = tuple(lift['joints_rad'])
                    if key in seen:
                        audit['duplicates'] += 1
                        continue
                    seen.add(key)
                    self.api.set_joints(self.robots[robot], lift['joints_rad'])
                    residual = self.api.pose_error(link_transform(self.robots[robot]['body'],
                        self.robots[robot]['tcp_link_index']), target)
                    audit['FK_checks'] += 1; ledger.guard()
                    if not self.api.fk_valid(residual):
                        audit['FK_rejected'] += 1
                        continue
                    options.append({'id': str(index)+':'+','.join(map(str,lift['turns'])),
                        'IK_id': index, **lift, 'FK_residual': residual, 'seed': row.get('seed_index')})
                    audit['accepted'] += 1
            options.sort(key=lambda c: (sum(abs(a-b) for a,b in zip(c['joints_rad'],
                state['robots'][robot]['joints_rad'])), c['IK_id'], tuple(c['joints_rad']), tuple(c['turns'])))
            audit['complete'] = True
            return options
        finally:
            self.apply(copy.deepcopy(state))

    def __init__(self, candidate, ledger, report):
        super().__init__(candidate, ledger)
        self.report, self.actual_task, self.probes = report, None, {}
        worker_api = _private('_general_cycle_cad_inputs', ROOT/'scripts/case2/diagnostics/case2_part_pair_cad_worker.py')
        _, hashes = worker_api.cad_inputs()
        self.worker = PartPairCADWorker(expected_input_sha256=hashes)
        self.resolver = PartPairCADResolver(self.worker, ledger)
        self.cad_workers.append(self.worker)

    def __enter__(self):
        # The historical initializer rejects moved resources. Initialize geometry
        # once, then materialize the actual layout before creating any state.
        from thesis.benchmarks.case2_static_scene import build_case2_static_scene
        from thesis.benchmarks.industrial_kitting_pybullet import transform_to_pose
        original = copy.deepcopy(self.candidate)
        nominal = build_case2_static_scene('v2')
        for name in self.candidate['layout']:
            if not name.endswith('_base'):
                t = nominal['frames']['fixture' if name == 'assembly_fixture' else name]
                self.candidate['layout'][name] = {'x': t[0][3], 'y': t[1][3], 'yaw': 0.}
        try:
            super().__enter__()
            self.candidate = original
            changes = relocate_scene(self.scene, original['layout'])
            if changes:
                tasks, _ = self.api.endpoint_tasks(self.scene)
                for task in tasks:
                    if task['variant'] == 'P6_X_minus_candidate':
                        for name, waypoint in task['waypoints'].items():
                            key = 'source_P6' if name in ('pre_grasp', 'grasp', 'retreat_pick') else 'assembly_fixture'
                            if key in changes: waypoint['world_transform'] = (changes[key] @ waypoint['world_transform']).tolist()
                self.tasks = {pid: next(t for t in tasks if t['part'] == pid and t['robot'] == a['robot']
                              and t['variant'] == a['grasp_variant']) for pid,a in original['allocation'].items()}
                self.goals = copy.deepcopy(self.scene['goal_transforms'])
                for obj in self.scene['physical_objects']:
                    p.resetBasePositionAndOrientation(self.loaded['object_ids'][obj['name']], *transform_to_pose(obj['world_transform']))
                p.performCollisionDetection()
            self.report['layout_materialization'] = {'changed_resources': list(changes),
                'endpoint_policy': 'materialize_current_frames_then_fresh_IK_unless_explicit_exact_identity_reference'}
            return self
        except Exception:
            self.candidate = original
            self.__exit__(None, None, None)
            raise

    def _task_context(self, state, robot, task):
        return super()._task_context(state, robot, self.actual_task)

    def check(self, state, robot, task, phase, contact=False):
        self.actual_task = task; before = time.perf_counter()
        # Use the live physical task context without historical P1/P3-only CAD.
        row = super().check(state, robot, None, 'motion' if phase == 'PLACE_gate' else phase, contact)
        snap, part = row['snapshot'], row['state']['parts'].get(task)
        if task and part['phase'] == 'carried':
            statics = {pid: item['world_transform'] for pid,item in row['state']['parts'].items()
                       if pid != task and item['phase'] != 'carried'}
            snap = self.resolver.apply(snap, moving_id=task, phase='carried', attachment=part['attachment'], static_world=statics)
        if phase == 'PLACE_gate':
            carried = copy.deepcopy(snap)
            snap = self.release.robot_gate(snap, SimpleNamespace(task=self.tasks[task], api=self.api))
            snap['pre_release_carried_snapshot'] = carried
            self.report['terminal_PLACE_witnesses'].append({'task': task, 'time_s': state['time_s'], 'snapshot': carried})
        if task and part['phase'] == 'released':
            audits = {}
            for pid,item in row['state']['parts'].items():
                if pid == task or item['phase'] != 'released': continue
                e = self.resolver.verify(task, pid, part['world_transform'], item['world_transform']); audits[pid] = e
                if e['decision'] != 'clear':
                    snap['collisions']['unexpected'].append({'pair': [task,pid],
                        'classification': 'CAD_volumetric_collision' if e['decision'] == 'collision' else 'unresolved_goal_CAD',
                        'intersection_volume_mm3': e['CAD'].get('intersection_volume_mm3'), 'CAD_unresolved_reason': e['unresolved_reason']})
            snap['post_release_CAD'] = audits
        if robot == 'Fanuc' and task:
            if phase == 'grasp' and task not in self.probes: self.probes[task] = probe(self, row['state'], task)
            if phase in ('release', 'initial_retreat'):
                raw = probe(self, row['state'], task)
                rule = TargetReleaseLipRule(task, self.tool, self.records[task]['natural_flat_region_local_mm'], self.proxy,
                    active=part.get('release_contact_active', False), previous_height=part.get('release_contact_height'))
                snap = rule.apply(snap, raw, phase=phase, sample_index=len(self.report['queries']))
                part.update(release_contact_active=rule.active, release_contact_height=rule.previous_height)
                snap['release_contact_events'] = rule.events
        independent = not snap['within_limits'] or (not snap['collision_free'] and not snap['collisions']['unexpected'])
        snap['collision_free'] = snap['collisions']['collision_free'] = not independent and not snap['collisions']['unexpected']
        row.update(snapshot=snap, phase=phase, status='pass' if snap['collision_free'] else 'collision' if measured_issues(snap) else 'unresolved')
        self.report['queries'].append({'operation': self.report['active_operation'], 'task': task, 'robot': robot,
            **copy.deepcopy(row), 'wall_time_s': time.perf_counter()-before})
        return row

    def tool_event(self, state, task, robot, event):
        trial = super().tool_event(state, task, robot, event)
        if event == 'release' and robot == 'Fanuc':
            self.apply(trial); raw = probe(self, trial, task)
            audit = compare_contacts(self.probes[task], raw, self.tool, self.records[task]['natural_flat_region_local_mm'],
                                     self.proxy, self.api.pose_error, target=task)
            self.report['release_contact_audits'].append({'task': task, **audit})
            if not audit['same_intentional_contact']:
                self.report['rejected_event_state'] = trial
                raise CycleStop('release_target_contact_mismatch:'+task, 'contact_geometry_mismatch')
            trial['parts'][task].update(release_contact_target=task, release_contact_active=True, release_contact_height=None)
        return trial
