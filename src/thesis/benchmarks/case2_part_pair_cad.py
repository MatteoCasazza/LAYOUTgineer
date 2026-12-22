"""Pair-local extraction of the P1/P3 exact-pose CAD fallback.

No implicit whitelist, release event, inventory update or geometry exemption.
Legacy adapters retain their historical scopes; callers explicitly supply static
part poses and use this resolver only for carried-piece concave ambiguities.
"""
import copy
import json
import math
import os
from pathlib import Path
import subprocess
import threading
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
AMBIGUOUS = 'unresolved_concave_part_environment'


def matrix(value):
    result = np.asarray(value, dtype=np.float64)
    if (result.shape != (4, 4) or not np.isfinite(result).all()
        or not np.array_equal(result[3], [0., 0., 0., 1.])):
        raise ValueError('Invalid finite world transform')
    return result


def decision(audit):
    """Both valid commons required; exact zero only, no volumetric epsilon."""
    def volume(value):
        return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value) and value >= 0
    if audit.get('error') or audit.get('unresolved_reason'):
        return 'unresolved', audit.get('unresolved_reason') or audit['error']
    values = []
    for order in ('forward', 'reverse'):
        row = audit.get(order, {})
        if (row.get('reliable') is not True or row.get('IsDone') is not True
            or row.get('common_valid') is not True or not volume(row.get('intersection_volume_mm3'))):
            return 'unresolved', order+':'+str(row.get('error', 'invalid_or_missing_boolean_evidence'))
        values.append(row['intersection_volume_mm3'])
    total = audit.get('intersection_volume_mm3')
    if (audit.get('reliable') is not True or not volume(total)
        or (values[0] > 0) != (values[1] > 0) or total != values[0]):
        return 'unresolved', 'inconsistent_or_unreliable_boolean_result'
    return ('collision', None) if total > 0 else ('clear', None)


class PartPairCADResolver:
    def __init__(self, worker, ledger, clock=time.perf_counter):
        self.worker, self.ledger, self.clock = worker, ledger, clock
        self.cache, self.ambiguities = {}, []
        self.requests = self.hits = self.verifications = 0
        self.elapsed_s = 0.

    def verify(self, moving_id, static_id, moving, static):
        self.requests += 1
        a, b = matrix(moving), matrix(static)
        key = (moving_id, static_id, a.tobytes(), b.tobytes())
        hit = key in self.cache
        started = self.clock()
        if hit:
            self.hits += 1
            audit = copy.deepcopy(self.cache[key])
        else:
            try:
                # Charge the shared task/candidate ledger, including worker startup,
                # STEP import, both booleans, IPC and post-operation wall guard.
                self.ledger.charge('cad_verifications')
                self.verifications += 1
                audit = self.worker.verify_pair(moving_id, static_id, a, b,
                    timeout_s=self.ledger.residual()['max_wall_time_s'])
                self.ledger.guard()
            except Exception as exc:
                audit = {'reliable': False, 'intersection_volume_mm3': None,
                         'unresolved_reason': type(exc).__name__+': '+str(exc)}
            self.cache[key] = copy.deepcopy(audit)
        elapsed = self.clock()-started
        self.elapsed_s += elapsed
        verdict, reason = decision(audit)
        return {'pair': [moving_id, static_id], 'decision': verdict, 'unresolved_reason': reason,
            'cache_hit': hit, 'CAD': audit, 'moving_world_m': a.tolist(), 'static_world_m': b.tolist(),
            'wall_time_s': elapsed}

    def apply(self, snapshot, *, moving_id, phase, attachment, static_world):
        collision = snapshot['collisions']
        context = snapshot.get('piece_state', {})
        if phase != 'carried' or attachment is None or not context.get('holding_part'):
            return snapshot
        targets = []
        for issue in collision['part_environment']['unexpected']:
            pair = issue.get('pair', [])
            if (issue.get('classification') == AMBIGUOUS and len(pair) == 2 and pair[0] == moving_id
                and pair[1] != moving_id and pair[1] not in targets):
                targets.append(pair[1])
        if not targets:
            return snapshot
        out = copy.deepcopy(snapshot)
        records = out.setdefault('CAD_part_pair_fallback', [])
        for pid in targets:
            try:
                moving = matrix(snapshot['TCP_world']) @ matrix(attachment)
                if not np.array_equal(moving, matrix(context['part_world_transform'])):
                    raise ValueError('Carried pose differs from actual TCP @ rigid attachment')
                if pid not in static_world:
                    raise ValueError('Static STEP part pose not supplied: '+pid)
                evidence = self.verify(moving_id, pid, moving, static_world[pid])
            except Exception as exc:
                evidence = {'pair': [moving_id, pid], 'decision': 'unresolved', 'cache_hit': False,
                    'unresolved_reason': type(exc).__name__+': '+str(exc)}
            evidence.update(sample_index=snapshot.get('sample_index'), alpha=snapshot.get('alpha'))
            self.ambiguities.append(copy.deepcopy(evidence))
            records.append(evidence)
            def target(issue):
                return issue.get('pair') == [moving_id, pid] and issue.get('classification') == AMBIGUOUS
            for items in (out['collisions']['unexpected'], out['collisions']['part_environment']['unexpected']):
                updated = []
                for issue in items:
                    if not target(issue):
                        updated.append(issue)
                    elif evidence['decision'] == 'collision':
                        updated.append({**issue, 'classification': 'CAD_volumetric_collision',
                            'intersection_volume_mm3': evidence['CAD']['intersection_volume_mm3']})
                    elif evidence['decision'] != 'clear':
                        updated.append({**issue, 'CAD_unresolved_reason': evidence['unresolved_reason']})
                items[:] = updated
        independent = not snapshot['within_limits'] or (not snapshot['collision_free'] and not collision['unexpected'])
        out['collision_free'] = out['collisions']['collision_free'] = not independent and not out['collisions']['unexpected']
        return out

    def stats(self):
        return {'requests': self.requests, 'cache_hits': self.hits, 'CAD_verifications': self.verifications,
            'CAD_wall_time_s': self.elapsed_s, 'worker_metadata': self.worker.metadata,
            'cache_key': 'moving/static identities and exact float64 bytes of BOTH world matrices; no rounding'}


class PartPairCADWorker:
    """Deadline-bounded subprocess; CAD stays in the existing thesis-cad env."""
    def __init__(self, *, expected_input_sha256, python=None):
        from thesis.simulation.resources import cad_python
        self.python = cad_python(python)
        self.expected = dict(expected_input_sha256)
        self.process = None
        self.metadata = None

    def verify_pair(self, moving_id, static_id, moving, static, *, timeout_s):
        if not math.isfinite(timeout_s) or timeout_s <= 0:
            raise TimeoutError('CAD residual wall budget exhausted')
        result = []
        def query():
            try:
                if self.process is None:
                    env = dict(os.environ)
                    env['PYTHONPATH'] = str(ROOT/'src')
                    base = self.python.parent
                    env['PATH'] = os.pathsep.join(map(str, (base, base/'Library/bin', base/'Scripts'))) + os.pathsep + env['PATH']
                    self.process = subprocess.Popen([str(self.python), '-B', '-u', str(
                        ROOT/'src/thesis/simulation/case2/cad_worker.py')],
                        stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                        text=True, env=env, cwd=ROOT, creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
                    self.metadata = json.loads(self.process.stdout.readline())
                    if not self.metadata.get('ready'):
                        raise RuntimeError(str(self.metadata))
                    if self.metadata['input_sha256'] != self.expected:
                        raise ValueError('CAD worker STEP/manifest/validation hashes differ from caller')
                request = {'moving_id': moving_id, 'static_id': static_id,
                           'moving_world_m': moving.tolist(), 'static_world_m': static.tolist()}
                self.process.stdin.write(json.dumps(request, allow_nan=False)+'\n')
                self.process.stdin.flush()
                result.append(json.loads(self.process.stdout.readline()))
            except Exception as exc:
                result.append(exc)
        thread = threading.Thread(target=query, daemon=True)
        thread.start()
        thread.join(timeout_s)
        if thread.is_alive():
            self.close(kill=True)
            thread.join(.5)
            raise TimeoutError('CAD worker deadline: STEP/Boolean/IPC incomplete')
        if isinstance(result[0], Exception):
            # A failed startup/protocol must never be reused without rechecking hashes.
            self.close(kill=True)
            raise result[0]
        return result[0]

    def close(self, kill=False):
        process, self.process = self.process, None
        if process is None:
            return
        if process.poll() is None:
            if kill: process.kill()
            else: process.stdin.close()
            try: process.wait(timeout=.5)
            except subprocess.TimeoutExpired:
                process.kill(); process.wait(timeout=.5)
        for stream in (process.stdin, process.stdout, process.stderr):
            if stream and not stream.closed: stream.close()
