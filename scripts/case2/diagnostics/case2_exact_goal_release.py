"""Explicit PLACE release event for the sampled_joint_path diagnostic only.

All preceding samples are rigid carry checks. The final PLACE sample is a
robot/FK gate followed by a deterministic exact manifest pose release event.
It is not a certificate that the final carried witness is collision-free.
"""
import copy
import math
import time

import numpy as np

POLICY = 'deterministic_exact_goal_pose'
NAMED_PAIRS = ('P0', 'P1', 'P2')


class NamedCADCache:
    """Share exact-pose CAD results across intermediate and release checks."""
    def __init__(self, worker):
        self.worker = worker
        self.cache = {}
        self.requests = self.hits = 0
        self.elapsed_s = 0.

    @property
    def metadata(self):
        return self.worker.metadata

    def verify_pair(self, pid, moving, obstacle):
        self.requests += 1
        a, b = np.asarray(moving, dtype=np.float64), np.asarray(obstacle, dtype=np.float64)
        key = (pid, a.tobytes(), b.tobytes())
        if key in self.cache:
            self.hits += 1
        else:
            start = time.perf_counter()
            try:
                result = self.worker.verify_pair(pid, a, b)
            except Exception as exc:
                result = {'reliable':False,'intersection_volume_mm3':None,'error':str(exc)}
            self.elapsed_s += time.perf_counter()-start
            self.cache[key] = copy.deepcopy(result)
        return copy.deepcopy(self.cache[key])

    def stats(self):
        return {'requests':self.requests,'cache_hits':self.hits,'CAD_verifications':len(self.cache),
                'CAD_wall_time_s':self.elapsed_s,'worker_metadata':self.metadata,
                'cache_key':'named pair and exact float64 bytes of both world matrices; no rounding',
                'completed_boolean_operations':sum(sum(order in result for order in ('forward','reverse')) for result in self.cache.values())}


def cad_decision(result):
    volume = result.get('intersection_volume_mm3')
    valid = (result.get('reliable') is True and isinstance(volume,(int,float))
             and not isinstance(volume,bool) and math.isfinite(volume) and volume>=0)
    # Production worker checks both orders; keep that evidence mandatory here.
    for order in ('forward','reverse'):
        evidence = result.get(order,{})
        v = evidence.get('intersection_volume_mm3')
        valid = (valid and evidence.get('reliable') is True and evidence.get('IsDone') is True
                 and evidence.get('common_valid') is True and isinstance(v,(int,float))
                 and math.isfinite(v) and v>=0 and (v>0)==(volume>0))
    return 'unresolved' if not valid else 'collision' if volume>0 else 'clear'


def robot_gate(snapshot, world):
    """Defer only own part/environment checks to the final release state.

    Robot/tool/self/passive-robot and joint-limit issues remain blocking.
    The complete carried collision witness is retained separately by the event.
    """
    result = copy.deepcopy(snapshot)
    part = world.task['part']
    environment = snapshot['collisions']['part_environment']['unexpected']
    deferred = [i for i in environment if i.get('pair',[None])[0]==part]
    # Issues are deferred by membership in the part_environment subreport,
    # never merely by a P3/P2 name in a robot or tool collision.
    collision = result['collisions']
    collision['unexpected'] = [i for i in collision['unexpected'] if i not in deferred]
    collision['part_environment']['unexpected'] = [i for i in environment if i not in deferred]
    collision['part_environment']['deferred_until_release_event'] = copy.deepcopy(deferred)
    result['PLACE_FK_residual'] = world.api.pose_error(snapshot['TCP_world'],world.task['waypoints']['place']['world_transform'])
    fk_ok = world.api.fk_valid(result['PLACE_FK_residual'])
    if not fk_ok:
        collision['unexpected'].append({'category':'PLACE_FK','residual':result['PLACE_FK_residual']})
    anonymous_failure = not snapshot['collision_free'] and not snapshot['collisions']['unexpected']
    result['collision_free'] = collision['collision_free'] = bool(snapshot['within_limits'] and fk_ok and not collision['unexpected'] and not anonymous_failure)
    result['decision_scope'] = 'PLACE robot, tool, joints and FK only; no carried-piece clearance claim at the release endpoint'
    return result


def post_release(world, joints, cad):
    """Open tool, set exact goal through original scene API, then query state."""
    # The raw world is used so no intermediate carried fallback runs here.
    raw = world.world if hasattr(world,'world') else world
    snapshot = raw.check(joints,'released',False,closed=False)
    if not np.array_equal(snapshot['piece_state']['part_world_transform'],raw.goal):
        raise ValueError('Post-release part is not exactly at the manifest goal')
    result = copy.deepcopy(snapshot)
    checks = {}
    if raw.task['part']=='P3':
        for pid in NAMED_PAIRS:
            if pid not in raw.installed:
                continue
            moving = np.asarray(snapshot['piece_state']['part_world_transform'])
            obstacle = np.asarray(raw.scene['goal_transforms'][pid])
            try:
                audit = cad.verify_pair(pid,moving,obstacle)
                decision = cad_decision(audit)
            except Exception as exc:
                audit = {'reliable':False,'intersection_volume_mm3':None,'error':str(exc)}
                decision = 'unresolved'
            checks[pid] = {'pair':['P3',pid],'decision':decision,'CAD':audit,
                'P3_world_m':moving.tolist(),'predecessor_world_m':obstacle.tolist()}
            # Replace only the identified concave query/reference for this pair.
            # Every other issue, including measured robot/tool collisions, stays.
            collision = result['collisions']
            def replaceable(issue):
                return issue.get('pair')==['P3',pid] and issue.get('classification') in (
                    'unresolved_concave_part_environment','nominal_part_seating_CAD_reference')
            for issues in (collision['unexpected'],collision['part_environment']['unexpected']):
                issues[:] = [i for i in issues if not replaceable(i)]
                if decision!='clear':
                    issues.append({'pair':['P3',pid], 'classification':'CAD_volumetric_collision' if decision=='collision' else 'unresolved_concave_part_environment',
                        'intersection_volume_mm3':audit.get('intersection_volume_mm3')})
            notes = collision['part_environment'].get('CAD_reference_contacts',[])
            collision['part_environment']['CAD_reference_contacts'] = [i for i in notes if not replaceable(i)]
    result['post_release_named_CAD'] = checks
    anonymous_failure = not snapshot['collision_free'] and not snapshot['collisions']['unexpected']
    result['collision_free'] = result['collisions']['collision_free'] = bool(result['within_limits'] and not result['collisions']['unexpected'] and not anonymous_failure)
    return result


def validate_edge(world,start,end,attachment,max_step=.025,*,cad):
    from thesis.benchmarks import case2_sampled_joint_path as sampler
    # Only an edge ending in the designated release waypoint uses this event.
    if end['name']!='place' or sampler.segment_phase(start['name'])!='carried':
        return sampler.validate_edge(world,start,end,attachment,max_step)
    if attachment is None:
        raise ValueError('Release edge requires the fixed transport attachment')
    world.reset('carried')
    n = sampler.sample_intervals(start['joint_solution'],end['joint_solution'],max_step)
    row = {'from':start['name'],'to':end['name'],'from_candidate':start,'to_candidate':end,
        'object_phase':'carried_until_final_release_event','T_TCP_part':np.asarray(attachment).tolist(),
        'interval_count':n,'planned_sample_count_including_start':n+1,
        'max_joint_step_rad':float(np.max(np.abs(np.array(end['joint_solution'])-start['joint_solution'])))/n,
        'release_policy':POLICY,'samples':[],'segment_ok':False,'first_failed_sample':None}
    for i in range(n+1):
        alpha = i/n
        q = [(1-alpha)*a+alpha*b for a,b in zip(start['joint_solution'],end['joint_solution'])]
        carried = world.check(q,'carried',True,attachment,closed=True)
        carried.update(sample_index=i,alpha=alpha,object_phase='carried')
        if i<n:
            row['samples'].append(sampler.compact_sample(carried))
            if not carried['collision_free']:
                row['first_failed_sample'] = sampler.compact_sample(carried)
                row['boundary_failure_reason'] = 'collision_before_release_event'
                return row
            continue
        gate = robot_gate(carried,world)
        gate['object_phase'] = 'PLACE_pre_release_robot_gate'
        row['samples'].append(sampler.compact_sample(gate))
        from scipy.spatial.transform import Rotation
        transported = np.asarray(carried['TCP_world']) @ np.asarray(attachment)
        if not np.array_equal(transported,carried['piece_state']['part_world_transform']):
            raise ValueError('Pre-release rigid attachment mismatch')
        goal = np.asarray(world.goal)
        relative = goal[:3,:3].T @ transported[:3,:3]
        rotvec = Rotation.from_matrix(relative).as_rotvec()
        event = {'event':POLICY,'trigger':'final sample of an edge ending at PLACE',
            'executed':False,'pre_release_carried_snapshot':sampler.compact_sample(carried),
            'pre_release_transported_world_m':transported.tolist(),'exact_manifest_goal_world_m':goal.tolist(),
            'transported_minus_goal_translation_m':(transported[:3,3]-goal[:3,3]).tolist(),
            'goal_to_transported_rotation_matrix':relative.tolist(),
            'goal_to_transported_rotation_vector_rad':rotvec.tolist(),
            'orientation_error_rad':float(np.linalg.norm(rotvec)),
            'pose_error':world.api.pose_error(transported,goal),
            'robot_gate':sampler.compact_sample(gate)}
        row['boundary_event'] = event
        if not gate['collision_free']:
            row['first_failed_sample'] = sampler.compact_sample(gate)
            row['boundary_failure_reason'] = 'PLACE_robot_joint_or_FK_gate_failed'
            return row
        released = post_release(world,q,cad)
        released.update(sample_index=i,alpha=alpha,object_phase='released_boundary')
        event['executed'] = True
        event['snapshot'] = sampler.compact_sample(released)
        event['post_release_pass'] = released['collision_free']
        row['release_closure_residual'] = event['pose_error']  # Measurement only, never a snap tolerance.
        row['segment_ok'] = released['collision_free']
        if not row['segment_ok']:
            row['first_failed_sample'] = sampler.compact_sample(released)
            row['boundary_failure_reason'] = 'post_release_state_failed'
    return row
