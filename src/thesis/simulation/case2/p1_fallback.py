from thesis.simulation.case2.cad_reference import reference_namespace
"""Strict named-pair specialization of the existing CAD diagnostic machinery."""
import copy
import json
import os
from pathlib import Path
import subprocess
import sys
import threading
import time

import numpy as np
from thesis.simulation.case2.p3_fallback import CADWorker, ROOT, HERE
from thesis.simulation.case2.release import NamedCADCache, cad_decision


class P1P0Worker(CADWorker):
    def __init__(self, *, deadline, max_verifications=16, python=None):
        super().__init__(python)
        self.deadline, self.max_verifications = deadline, max_verifications
        self.verifications = 0

    def verify_pair(self, pid, moving, obstacle):
        if pid != 'P0':
            raise ValueError('Only carried P1 / installed P0 is authorized')
        if self.verifications >= self.max_verifications or time.perf_counter() >= self.deadline:
            raise RuntimeError('CAD diagnostic budget exhausted')
        self.verifications += 1
        outcome = []
        def query():
            try:
                if self.process is None:
                    env = dict(os.environ)
                    base = self.python.parent
                    env['PATH'] = os.pathsep.join(map(str, (base, base/'Library/bin', base/'Scripts'))) + os.pathsep + env['PATH']
                    self.process = subprocess.Popen([str(self.python), '-B', '-u', str(HERE/'case2_p1_p0_cad_fallback.py'), '--worker'],
                        stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
                        env=env, cwd=ROOT, creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
                    self.metadata = json.loads(self.process.stdout.readline())
                    if not self.metadata.get('ready'):
                        raise RuntimeError(str(self.metadata))
                self.process.stdin.write(json.dumps({'P1': moving.tolist(), 'P0': obstacle.tolist()}, allow_nan=False)+'\n')
                self.process.stdin.flush()
                outcome.append(json.loads(self.process.stdout.readline()))
            except Exception as exc:
                outcome.append({'reliable': False, 'intersection_volume_mm3': None, 'error': str(exc)})
        thread = threading.Thread(target=query, daemon=True)
        thread.start()
        thread.join(max(0., self.deadline-time.perf_counter()))
        if thread.is_alive():
            if self.process is not None:
                self.process.kill()
            thread.join(1.)
            raise RuntimeError('CAD diagnostic wall budget exhausted')
        return outcome[0]


class P1P0PlacementFallback:
    """Only the unresolved own-part pair on the designated carried placement edge."""
    def __init__(self, worker):
        self.cad = NamedCADCache(worker)
        self.ambiguities = []

    @staticmethod
    def target(issue):
        return issue.get('pair') == ['P1', 'P0'] and issue.get('classification') == 'unresolved_concave_part_environment'

    def apply(self, snapshot, *, edge, part, phase, attachment, p0_world):
        context, collision = snapshot['piece_state'], snapshot['collisions']
        if (tuple(edge) != ('pre_place', 'place') or part != 'P1' or phase != 'carried'
            or attachment is None or not context.get('holding_part') or 'P0' not in context.get('installed_parts', [])
            or not any(self.target(i) for i in collision['part_environment']['unexpected'])):
            return snapshot
        moving = np.asarray(snapshot['TCP_world'], dtype=np.float64) @ np.asarray(attachment, dtype=np.float64)
        obstacle = np.asarray(p0_world, dtype=np.float64)
        if (moving.shape != (4, 4) or obstacle.shape != (4, 4) or not np.isfinite(moving).all()
            or not np.isfinite(obstacle).all() or not np.array_equal(moving, context['part_world_transform'])):
            raise ValueError('Carried P1 must equal actual TCP @ recorded attachment')
        start = time.perf_counter()
        hits = self.cad.hits
        try:
            audit = self.cad.verify_pair('P0', moving, obstacle)
        except Exception as exc:
            audit = {'reliable': False, 'intersection_volume_mm3': None, 'error': str(exc)}
            self.cad.elapsed_s += time.perf_counter()-start
            self.cad.cache[('P0', moving.tobytes(), obstacle.tobytes())] = copy.deepcopy(audit)
        decision = cad_decision(audit)  # Valid IsDone/common in BOTH orders; exact zero only.
        if any(isinstance(audit.get(order, {}).get('intersection_volume_mm3'), bool) for order in ('forward', 'reverse')):
            decision = 'unresolved'
        evidence = {'pair': ['P1', 'P0'], 'sample_index': snapshot.get('sample_index'),
            'decision': decision, 'cache_hit': self.cad.hits > hits, 'CAD': audit,
            'P1_world_m': moving.tolist(), 'P0_world_m': obstacle.tolist(),
            'wall_time_s': time.perf_counter()-start}
        self.ambiguities.append(evidence)
        out = copy.deepcopy(snapshot)
        out['CAD_P1_P0_fallback'] = evidence
        for field in (out['collisions']['unexpected'], out['collisions']['part_environment']['unexpected']):
            updated = []
            for issue in field:
                if not self.target(issue):
                    updated.append(issue)
                elif decision == 'collision':
                    updated.append({**issue, 'classification': 'CAD_volumetric_collision',
                                    'intersection_volume_mm3': audit['intersection_volume_mm3']})
                elif decision != 'clear':
                    updated.append(issue)
            field[:] = updated
        independent = not snapshot['within_limits'] or (not snapshot['collision_free'] and not collision['unexpected'])
        out['collision_free'] = out['collisions']['collision_free'] = not independent and not out['collisions']['unexpected']
        return out

    def stats(self):
        return self.cad.stats()


def worker_main():
    import runpy
    import cadquery as cq
    audit = reference_namespace()
    cad = audit['CAD']
    records = {r['id']: r for r in json.loads((cad/'design_manifest.json').read_text())['parts']}
    source = json.loads(audit['SOURCE'].read_text())
    reference = ROOT/source['CAD_sweep_reference']['path']
    if audit['digest'](reference) != source['CAD_sweep_reference']['sha256']:
        raise ValueError('CAD reference changed')
    for relative, sha in json.loads(reference.read_text())['input_sha256'].items():
        if audit['digest'](cad/relative) != sha:
            raise ValueError('CAD input changed: '+relative)
    shapes, hashes = {}, {}
    for pid in ('P1', 'P0'):
        path = cad/records[pid]['files']['step']
        solids = cq.importers.importStep(str(path)).solids().vals()
        if len(solids) != 1 or not solids[0].isValid():
            raise ValueError('Invalid STEP: '+pid)
        shapes[pid], hashes[pid] = solids[0], audit['digest'](path)
    print(json.dumps({'ready': True, 'pair': ['P1', 'P0'], 'STEP_sha256': hashes,
        'Boolean': 'Existing audit_pair, both orders; no fuzzy override or volume tolerance',
        'units': 'STEP mm; world translation m multiplied by 1000'}), flush=True)
    for line in sys.stdin:
        began = time.perf_counter()
        try:
            request, moved = json.loads(line), {}
            for pid in ('P1', 'P0'):
                matrix = np.asarray(request[pid], float)
                matrix[:3, 3] *= 1000
                moved[pid] = audit['move_step'](shapes[pid], matrix)
                if not moved[pid].isValid():
                    raise ValueError('Invalid transformed STEP')
            result = audit['audit_pair'](moved['P1'], moved['P0'])
        except Exception as exc:
            result = {'reliable': False, 'intersection_volume_mm3': None, 'error': str(exc)}
        result['CAD_elapsed_s'] = time.perf_counter()-began
        print(json.dumps(result, allow_nan=False), flush=True)


if __name__ == '__main__':
    worker_main()
