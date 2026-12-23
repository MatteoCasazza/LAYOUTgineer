"""Atomic, identity-bound checkpoints at completed task/parking boundaries.

No RRT continuation: an interrupted action restarts at its boundary, including
its interrupted edge. Completed actions are never dispatched again.
"""
import copy
import hashlib
import json
import os
from pathlib import Path
import tempfile

from thesis.benchmarks.case2_cycle_candidate import fingerprint

SCHEMA = 'case2_cycle_boundary_checkpoint_v1'
ROOT = Path(__file__).resolve().parents[3]


def identity(candidate, domain, profile, seed, policy, ledger, backend):
    files = [*Path(__file__).parent.glob('case2*.py'),
             ROOT/'src/thesis/evaluator/waypoint_motion_validator.py']
    files += list((ROOT/"src/thesis/simulation").rglob("*.py"))
    files += list((ROOT/"src/thesis/persistence").rglob("*.py"))
    files += [ROOT/"src/thesis/proposers/rcp_resources.py",
              ROOT/"src/thesis/benchmarks/industrial_kitting_pybullet.py"]
    if backend is None:
        from thesis.simulation.resources import fanuc_sources
        files += list(fanuc_sources())
        files += list((ROOT/'scripts/case2/diagnostics').glob('*.py'))
        for directory in ('task_frames', 'fanuc_proxy'):
            files += list((ROOT/'assets/case2'/directory).rglob('*.json'))
        from thesis.benchmarks.case2_pybullet_batch_validator import _private
        worker = _private('_checkpoint_cad_inputs', ROOT/'scripts/case2/diagnostics/case2_part_pair_cad_worker.py')
        _, cad_hashes = worker.cad_inputs()
    else:
        cad_hashes = {}
    return {'schema':SCHEMA, 'candidate_sha256':fingerprint(candidate),
        'domain_input_sha256':domain['input_sha256'], 'timing_profile_sha256':profile['sha256'],
        'CAD_input_sha256':cad_hashes,
        'seed':seed, 'planning_policy':policy,
        'budgets':{'task':vars(ledger.task), 'candidate':vars(ledger.candidate)},
        'backend': 'PyBullet_DIRECT' if backend is None else backend.__module__+'.'+backend.__qualname__,
        'runtime_sha256':{str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(files)}}


def write(path, payload):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    envelope = {'schema':SCHEMA, 'payload':payload, 'sha256':fingerprint(payload)}
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=path.parent,
                                          prefix=path.name+'.', suffix='.tmp', delete=False) as stream:
            temporary = Path(stream.name)
            json.dump(envelope, stream, allow_nan=False, separators=(',',':'))
            stream.write('\n'); stream.flush(); os.fsync(stream.fileno())
        os.replace(temporary, path)
    finally:
        if temporary is not None and temporary.exists(): temporary.unlink()


def read(path, expected, actions):
    envelope = json.loads(Path(path).read_text(encoding='utf-8'))
    payload = envelope['payload']
    if envelope['schema'] != SCHEMA or envelope['sha256'] != fingerprint(payload):
        raise ValueError('checkpoint_integrity_mismatch')
    # JSON canonicalization makes tuple/list budget representations equivalent.
    if fingerprint(payload['identity']) != fingerprint(expected):
        raise ValueError('checkpoint_identity_mismatch')
    n = payload['next_action_index']
    if type(n) is not int or not 0 <= n <= len(actions): raise ValueError('checkpoint_action_cursor')
    if payload['completed_action_ids'] != [a['id'] for a in actions[:n]]:
        raise ValueError('checkpoint_action_prefix')
    history = payload['history']
    if [a['id'] for a in history['actions']] != payload['completed_action_ids'] or any(a['status'] != 'pass' for a in history['actions']):
        raise ValueError('checkpoint_incomplete_action')
    state = payload['state']
    tasks = [a['task'] for a in actions[:n] if a['kind'] == 'task']
    expected_inventory = {f'P{i}':'installed_goal' if i == 0 or f'P{i}' in tasks else 'source' for i in range(8)}
    if state['inventory'] != expected_inventory or [c['task'] for c in history['inventory_transitions']] != tasks:
        raise ValueError('checkpoint_inventory_or_commit_prefix')
    if any(a['holding'] is not None or a['tool_closed'] for a in state['robots'].values()):
        raise ValueError('checkpoint_requires_completed_release_retreat')
    if any(p['phase'] == 'carried' or p['holder'] is not None or p['attachment'] is not None for p in state['parts'].values()):
        raise ValueError('checkpoint_carried_piece_at_boundary')
    if state['time_s'] < 0 or (history['actions'] and state['time_s'] != history['actions'][-1]['end_time_s']):
        raise ValueError('checkpoint_clock')
    cost = payload['consumed']
    if any(type(cost[k]) is not int or cost[k] < 0 for k in ('samples','segments','ik_trials','cad_verifications')) or cost['wall_time_s'] < 0:
        raise ValueError('checkpoint_consumed_budget')
    return payload


def capture(engine, result, identity_value, next_index, actions):
    return {'identity':copy.deepcopy(identity_value), 'next_action_index':next_index,
        'completed_action_ids':[a['id'] for a in actions[:next_index]],
        'state':copy.deepcopy(engine.state), 'consumed':engine.ledger.report(),
        'history':copy.deepcopy({'actions':result['actions'], 'operations':result['operations'],
            'connections':engine.connections, 'events':engine.events,
            'inventory_transitions':engine.commits, 'timeline':engine.timeline,
            'portfolios':getattr(engine, 'portfolios', [])}),
        'resume_semantics':'completed actions skipped; incomplete action and interrupted edge restart from action boundary; no in-edge RRT resume'}


def restore(payload, engine, result):
    engine.state = copy.deepcopy(payload['state'])
    for pid, piece in engine.state['parts'].items():
        installed = engine.state['inventory'][pid] == 'installed_goal'
        if installed and (piece['phase'] != 'released' or piece['world_transform'] != engine.backend.goals[pid]):
            raise ValueError('checkpoint_installed_goal_mismatch:'+pid)
        if not installed and piece['phase'] != 'source': raise ValueError('checkpoint_source_phase:'+pid)
    engine.backend.apply(copy.deepcopy(engine.state))
    history = copy.deepcopy(payload['history'])
    engine.connections, engine.events, engine.commits = history['connections'], history['events'], history['inventory_transitions']
    engine.timeline = history['timeline']
    if hasattr(engine, 'portfolios'): engine.portfolios = history['portfolios']
    result['actions'], result['operations'] = history['actions'], history['operations']
