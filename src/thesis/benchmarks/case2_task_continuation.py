"""Resume a trusted local sampled-task checkpoint after its exact-goal release.

Prefix collision proofs are reused only with identical request, task and audited
inputs. The two remaining edges use the existing sampler and collision rules.
"""
import copy
import hashlib
import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]


def validate_checkpoint(checkpoint, request, task, digest):
    if checkpoint.get('request') != request:
        raise ValueError('checkpoint_request_mismatch')
    pid = task['part']
    evidence = checkpoint['response']['tasks'][pid]['evidence']
    if evidence['selected_task'] != task or evidence['inventory_before'] != request['inventory_before_batch']:
        raise ValueError('checkpoint_task_or_inventory_mismatch')
    if evidence['inventory_after'] != evidence['inventory_before'] or evidence['inventory_committed']:
        raise ValueError('checkpoint_already_committed')
    prefix = evidence['segments']
    names = ('HOME_start', 'pre_grasp', 'grasp', 'retreat_pick', 'pre_place', 'place')
    if len(prefix) != 5 or any((e['from'], e['to']) != (a, b) or not e['segment_ok']
                              for e, a, b in zip(prefix, names, names[1:])):
        raise ValueError('checkpoint_requires_complete_five_edge_prefix')
    for edge in prefix:
        if (len(edge['samples']) != edge['interval_count'] + 1
            or any(not s['collision_free'] for s in edge['samples'])
            or edge['samples'][0]['alpha'] != 0 or edge['samples'][-1]['alpha'] != 1):
            raise ValueError('checkpoint_prefix_samples_incomplete_or_rejected')
    for left, right in zip(prefix, prefix[1:]):
        if left['to_candidate']['joint_solution'] != right['from_candidate']['joint_solution']:
            raise ValueError('checkpoint_joint_discontinuity')
    event = prefix[-1]['boundary_event']
    if (event['event'] != 'deterministic_exact_goal_pose' or not event['executed'] or not event['post_release_pass']
        or not event['snapshot']['collision_free']
        or event['exact_manifest_goal_world_m'] != task['goal_part_world_transform']
        or event['snapshot']['piece_state']['part_world_transform'] != task['goal_part_world_transform']):
        raise ValueError('checkpoint_release_not_validated')
    # The local release audit binds original code, scene, CAD and frame inputs.
    proof_path = ROOT / 'results/case2/sampled_joint_path/p3_exact_goal_release_edge_report.json'
    reference_key = proof_path.relative_to(ROOT).as_posix()
    references = {k.replace(chr(92), '/'): v for k, v in checkpoint.get('comparison_references', {}).items()}
    if references.get(reference_key) != digest(proof_path):
        raise ValueError('checkpoint_release_reference_mismatch')
    proof = json.loads(proof_path.read_text())
    hashes = {**proof['input_sha256'], **evidence['input_sha256'],
              'scripts/case2/diagnostics/case2_exact_goal_release.py': proof['release_implementation_sha256']}
    for relative, expected in hashes.items():
        if digest(ROOT / relative) != expected:
            raise ValueError('checkpoint_input_changed:' + relative)
    return {'prefix': copy.deepcopy(prefix), 'event': copy.deepcopy(event),
            'evidence': evidence, 'checked_input_sha256': hashes,
            'checkpoint_canonical_sha256': hashlib.sha256(json.dumps(checkpoint, sort_keys=True, allow_nan=False).encode()).hexdigest()}


def seed_goal_CAD(cad, checkpoint, release):
    """Import only reliable exact-pose goal entries; no rounding or new decision."""
    count = 0
    for pid, row in checkpoint['event']['snapshot']['post_release_named_CAD'].items():
        if release.cad_decision(row['CAD']) != 'clear':
            raise ValueError('checkpoint_CAD_not_clear:' + pid)
        a, b = np.asarray(row['P3_world_m'], dtype=np.float64), np.asarray(row['predecessor_world_m'], dtype=np.float64)
        key = (pid, a.tobytes(), b.tobytes())
        cad.cache[key] = copy.deepcopy(row['CAD'])
        count += 1
    if count != 3:
        raise ValueError('checkpoint_requires_three_goal_CAD_pairs')
    return count


def continue_after_release(world, sampler, release, cad, checkpoint, edge, context, evidence, guard):
    prefix = checkpoint['prefix']
    if prefix[0]['from_candidate']['joint_solution'] != list(world.active['home_joints_rad']):
        raise ValueError('checkpoint_HOME_configuration_mismatch')
    start = prefix[-1]['to_candidate']
    context.update(stage='resume', segment=['place', 'resume_post_release'])
    world.reset('released')
    boundary = release.post_release(world, start['joint_solution'], cad)
    evidence['resume_post_release'] = sampler.compact_sample(boundary)
    guard()
    if not boundary['collision_free']:
        evidence['resume_blocking_snapshot'] = sampler.compact_sample(boundary)
        return {'status': sampler.NOT_FOUND, 'reason': 'resume_post_release_check_failed'}
    # Enumerate just the missing endpoint, using the original inventory routine.
    chain = sampler.CHAIN
    sampler.CHAIN = ('place', 'retreat_place', 'HOME_end')
    context.update(stage='endpoint', segment=None)
    try:
        inventory, layers = sampler.endpoint_inventory(world)
    finally:
        sampler.CHAIN = chain
    evidence['continuation_endpoint_inventory'] = inventory
    options = []
    for candidate in layers['retreat_place']:
        q = sampler.nearest_representation(candidate['joint_solution'], start['joint_solution'], world.limits)
        if q is not None:
            options.append({**candidate, 'joint_solution': list(q)})
    options.sort(key=lambda c: (sampler.PURE.joint_motion_l1(start['joint_solution'], c['joint_solution']), c['id']))
    home = {'name': 'HOME_end', 'id': 0, 'joint_solution': list(world.active['home_joints_rad']), 'branch_index': None}
    first_failure = None
    for candidate in options:
        retreat = edge(world, start, candidate, None, sampler.MAX_JOINT_STEP_RAD)
        if not retreat['segment_ok']:
            first_failure = first_failure or retreat['first_failed_sample']
            continue
        returning = edge(world, candidate, home, None, sampler.MAX_JOINT_STEP_RAD)
        if not returning['segment_ok']:
            first_failure = first_failure or returning['first_failed_sample']
            continue
        final = returning['samples'][-1]
        import pybullet as p
        measured = [p.getJointState(world.active['body'], i) for i in world.active['arm_joint_indices']]
        actual_joints = [row[0] for row in measured]
        actual_velocities = [row[1] for row in measured]
        home_TCP_matches = final['TCP_world'] == checkpoint['evidence']['initial_HOME']['TCP_world']
        evidence['final_HOME_measurement'] = {'arm_joints_rad': actual_joints,
            'arm_joint_velocities_rad_s': actual_velocities,
            'matches_configured_HOME': actual_joints == home['joint_solution'],
            'TCP_matches_recorded_HOME': home_TCP_matches}
        if actual_joints != home['joint_solution'] or any(actual_velocities) or not home_TCP_matches:
            raise ValueError('measured_final_HOME_or_FK_mismatch')
        evidence['final_HOME'] = copy.deepcopy(final)
        if final['joints_rad'] != home['joint_solution'] or not final['collision_free']:
            raise ValueError('final_HOME_not_verified')
        evidence['whole_task_segment_count'] = len(prefix) + 2
        evidence['whole_task_selected_segments'] = prefix + [retreat, returning]
        return {'status': sampler.FOUND, 'reason': 'validated_checkpoint_prefix_and_sampled_return_HOME',
                'new_selected_configurations': [start, candidate, home]}
    evidence['resume_blocking_snapshot'] = first_failure
    return {'status': sampler.NOT_FOUND, 'reason': 'no_return_chain_within_selected_endpoint_candidates'}
