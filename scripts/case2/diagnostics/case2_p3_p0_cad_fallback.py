"""Diagnostic-only named CAD checks for carried P3 versus installed P0/P1/P2.
P0/P1 may clear on valid zero; P2 is diagnostic rejection only.

The CAD worker runs in thesis-cad; the simulation stays in its original env.
No rounded pose keys, geometric allowances, or evaluator monkeypatches.
"""
import copy
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
TARGET = {'pair': ['P3', 'P0'], 'classification': 'unresolved_concave_part_environment'}


def is_target(issue):
    return issue.get('pair') == TARGET['pair'] and issue.get('classification') == TARGET['classification']


class CADWorker:
    def __init__(self, python=None):
        self.python = Path(python or Path.home() / 'miniconda3/envs/thesis-cad/python.exe')
        self.process = None
        self.metadata = None

    def __call__(self, moving, obstacle):
        return self.verify_pair('P0', moving, obstacle)

    def verify_pair(self, obstacle_id, moving, obstacle):
        if self.process is None:
            env = dict(os.environ)
            base = self.python.parent
            env['PATH'] = os.pathsep.join(map(str, (base, base / 'Library/bin', base / 'Scripts'))) + os.pathsep + env['PATH']
            self.process = subprocess.Popen([str(self.python), '-B', '-u', str(Path(__file__)), '--worker'],
                stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=env, cwd=ROOT)
            ready = json.loads(self.process.stdout.readline())
            if not ready.get('ready'):
                raise RuntimeError(str(ready))
            self.metadata = ready
        self.process.stdin.write(json.dumps({'obstacle_id': obstacle_id, 'P3': moving.tolist(), 'obstacle': obstacle.tolist()}, allow_nan=False) + '\n')
        self.process.stdin.flush()
        return json.loads(self.process.stdout.readline())

    def close(self):
        if self.process is not None:
            if self.process.poll() is None:
                self.process.stdin.close()
                try:
                    self.process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    self.process.kill()
                    self.process.wait()
            self.process.stdout.close()
            self.process.stderr.close()


class P3P0Fallback:
    def __init__(self, verify, obstacle_id='P0', allow_clear=True):
        if obstacle_id not in ('P0', 'P1', 'P2'):
            raise ValueError('Only explicitly audited named pairs are supported')
        self.obstacle_id = obstacle_id
        self.allow_clear = allow_clear and obstacle_id != 'P2'
        self.verify = verify
        self.cache = {}
        self.requests = self.cache_hits = self.verifications = 0
        self.elapsed_s = 0.

    def stats(self):
        return {'requests': self.requests, 'cache_hits': self.cache_hits,
                'CAD_verifications': self.verifications, 'CAD_wall_time_s': self.elapsed_s,
                'worker_metadata': getattr(self.verify, 'metadata', None),
                'cache_key': 'named pair and exact float64 bytes of both world matrices; no rounding',
                'timing_scope': 'verification calls including lazy worker startup, STEP import and IPC'}

    def is_target(self, issue):
        return (issue.get('pair') == ['P3', self.obstacle_id] and
                issue.get('classification') == TARGET['classification'])

    def apply(self, snapshot, part, phase, attachment, p0_world):
        collision = snapshot['collisions']
        # Endpoint inventory, source, released and all other pairs remain unchanged.
        if part != 'P3' or phase != 'carried' or attachment is None:
            return snapshot
        if self.obstacle_id in ('P1', 'P2'):
            context = snapshot.get('piece_state', {})
            if not context.get('holding_part') or self.obstacle_id not in context.get('installed_parts', []):
                return snapshot
        if not any(self.is_target(i) for i in collision['part_environment']['unexpected']):
            return snapshot
        self.requests += 1
        try:
            moving = np.asarray(snapshot['TCP_world'], dtype=np.float64) @ np.asarray(attachment, dtype=np.float64)
            obstacle = np.asarray(p0_world, dtype=np.float64)
            for matrix in (moving, obstacle):
                if matrix.shape != (4, 4) or not np.isfinite(matrix).all():
                    raise ValueError('Invalid world matrix')
            key = (moving.tobytes(), obstacle.tobytes())
            hit = key in self.cache
            if hit:
                self.cache_hits += 1
            else:
                start = time.perf_counter()
                self.verifications += 1
                try:
                    result = self.verify(moving, obstacle)
                except Exception as exc:
                    result = {'reliable': False, 'intersection_volume_mm3': None, 'error': str(exc)}
                finally:
                    self.elapsed_s += time.perf_counter() - start
                self.cache[key] = copy.deepcopy(result)
            result = copy.deepcopy(self.cache[key])
            volume = result.get('intersection_volume_mm3')
            valid = (result.get('reliable') is True and isinstance(volume, (int, float))
                     and not isinstance(volume, bool) and math.isfinite(volume) and volume >= 0)
            decision = ('clear' if valid and volume == 0 and self.allow_clear else
                        'collision' if valid and volume > 0 else 'unresolved')
            evidence = {'decision': decision, 'cache_hit': hit, 'CAD': result,
                        'pair': ['P3', self.obstacle_id], 'allow_zero_clearance': self.allow_clear,
                        'P3_world_m': moving.tolist(), self.obstacle_id + '_world_m': obstacle.tolist()}
        except Exception as exc:
            decision = 'unresolved'
            evidence = {'decision': decision, 'error': str(exc)}
        out = copy.deepcopy(snapshot)
        out['CAD_P3_' + self.obstacle_id + '_fallback'] = evidence
        c = out['collisions']
        def resolve(items):
            resolved = []
            for item in items:
                if not self.is_target(item):
                    resolved.append(item)
                elif decision != 'clear':
                    resolved.append({**item, **({'classification': 'CAD_volumetric_collision',
                        'intersection_volume_mm3': volume} if decision == 'collision' else {})})
            return resolved
        c['unexpected'] = resolve(c['unexpected'])
        c['part_environment']['unexpected'] = resolve(c['part_environment']['unexpected'])
        # Preserve any independent rejection, even if it has no detailed witness.
        independent_failure = not snapshot['within_limits'] or (not collision['collision_free'] and not collision['unexpected'])
        c['collision_free'] = not c['unexpected'] and not independent_failure
        out['collision_free'] = c['collision_free']
        return out


class P3AssemblyFallback:
    """P1 added after alpha=1 zero-volume audit; P2 never clears a sample."""
    def __init__(self, worker):
        self.worker = worker
        self.pairs = {pid: P3P0Fallback(
            lambda moving, obstacle, pid=pid: worker.verify_pair(pid, moving, obstacle),
            obstacle_id=pid, allow_clear=pid in ('P0', 'P1')) for pid in ('P0', 'P1', 'P2')}

    def apply_installed(self, snapshot, part, phase, attachment, goals, installed):
        context = snapshot['piece_state']
        if not context.get('holding_part') or phase != 'carried' or part != 'P3':
            return snapshot
        # Only installed assembly predecessors at their actual reset goal poses.
        for pid, fallback in self.pairs.items():
            if pid in installed and pid in context.get('installed_parts', []) and pid in goals:
                snapshot = fallback.apply(snapshot, part, phase, attachment, goals[pid])
        return snapshot

    def stats(self):
        pairs = {pid: fallback.stats() for pid, fallback in self.pairs.items()}
        return {'per_pair': pairs, 'requests':sum(p['requests'] for p in pairs.values()),
                'cache_hits':sum(p['cache_hits'] for p in pairs.values()),
                'CAD_verifications':sum(p['CAD_verifications'] for p in pairs.values()),
                'CAD_wall_time_s':sum(p['CAD_wall_time_s'] for p in pairs.values()),
                'worker_metadata':self.worker.metadata,
                'clearance_whitelist':[['P3','P0'], ['P3','P1']],
                'rejection_only_pairs':[['P3','P2']]}


class CADFallbackWorld:
    def __init__(self, world, fallback):
        self.world, self.fallback = world, fallback

    def __getattr__(self, name):
        return getattr(self.world, name)

    def check(self, joints, phase, allow_contact, attachment=None, closed=False):
        snapshot = self.world.check(joints, phase, allow_contact, attachment, closed)
        if isinstance(self.fallback, P3AssemblyFallback):
            return self.fallback.apply_installed(snapshot, self.world.task['part'], phase, attachment,
                self.world.scene['goal_transforms'], self.world.installed)
        if 'P0' not in self.world.installed:
            return snapshot
        return self.fallback.apply(snapshot, self.world.task['part'], phase, attachment,
                                   self.world.scene['goal_transforms']['P0'])



def search_with_fallback(world, fallback, max_step, endpoints_only, release_policy=None):
    """Keep endpoint inventory on the raw world; adapt only segment checks.

    Private module globals avoid changing the original sampler or endpoint API.
    """
    import importlib.util
    from thesis.benchmarks import case2_sampled_joint_path as original
    spec = importlib.util.spec_from_file_location('_case2_cad_diagnostic_sampler', original.__file__)
    sampler = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(sampler)
    inventory = sampler.endpoint_inventory
    sampler.endpoint_inventory = lambda wrapped: inventory(wrapped.world)
    if release_policy:
        from case2_exact_goal_release import POLICY, validate_edge
        if release_policy != POLICY:
            raise ValueError('Unknown diagnostic release policy')
        sampler.validate_edge = lambda w, a, b, attachment, step: validate_edge(w, a, b, attachment, step, cad=fallback.worker)
    return sampler.search_task(CADFallbackWorld(world, fallback), max_step, endpoints_only)


def worker_main():
    import runpy
    import cadquery as cq
    audit = runpy.run_path(str(HERE / 'audit_case2_p3_p0_cad_segment.py'))
    cad = audit['CAD']
    records = {p['id']: p for p in json.loads((cad / 'design_manifest.json').read_text())['parts']}
    # Bind STEP inputs to the already validated V2.1.1 sweep, never regenerate CAD.
    source = json.loads(audit['SOURCE'].read_text())
    ref = ROOT / source['CAD_sweep_reference']['path']
    if audit['digest'](ref) != source['CAD_sweep_reference']['sha256']:
        raise ValueError('CAD reference hash mismatch')
    sweep = json.loads(ref.read_text())
    for relative, digest in sweep['input_sha256'].items():
        if audit['digest'](cad / relative) != digest:
            raise ValueError('CAD input hash mismatch: ' + relative)
    shapes, hashes = {}, {}
    for pid in ('P3', 'P0', 'P1', 'P2'):
        path = cad / records[pid]['files']['step']
        solids = cq.importers.importStep(str(path)).solids().vals()
        if len(solids) != 1 or not solids[0].isValid():
            raise ValueError('Invalid STEP: ' + pid)
        shape = solids[0]
        if abs(shape.Volume() - records[pid]['volume_mm3']) > max(1e-6, records[pid]['volume_mm3'] * 1e-7):
            raise ValueError('STEP volume mismatch: ' + pid)
        shapes[pid] = shape
        hashes[pid] = audit['digest'](path)
    print(json.dumps({'ready': True, 'CAD_version': 'V2.1.1', 'STEP_sha256': hashes,
        'boolean_operations_per_verification': 2, 'frame': 'world; STEP mm, world translation m multiplied by 1000'}), flush=True)
    for line in sys.stdin:
        start = time.perf_counter()
        try:
            request = json.loads(line)
            obstacle_id = request['obstacle_id']
            if obstacle_id not in ('P0', 'P1', 'P2'):
                raise ValueError('Unsupported pair')
            moved = {}
            for pid in ('P3', obstacle_id):
                matrix = np.array(request['P3' if pid == 'P3' else 'obstacle'], dtype=float)
                matrix[:3, 3] *= 1000
                moved[pid] = audit['move_step'](shapes[pid], matrix)
                if not moved[pid].isValid():
                    raise ValueError('Invalid transformed STEP')
            result = audit['audit_pair'](moved['P3'], moved[obstacle_id])
        except Exception as exc:
            result = {'reliable': False, 'intersection_volume_mm3': None, 'error': str(exc)}
        result['CAD_elapsed_s'] = time.perf_counter() - start
        print(json.dumps(result, allow_nan=False), flush=True)


if __name__ == '__main__':
    worker_main()
