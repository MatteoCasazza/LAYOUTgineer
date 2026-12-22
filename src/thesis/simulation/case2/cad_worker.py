"""Read existing STEP solids and run the unchanged two-order P1/P3 audit primitive."""
import hashlib
import json
from pathlib import Path
import runpy
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[4]
CAD = ROOT/'assets/case2/electronic_control_box/v2_1_1'


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def cad_inputs():
    """Pure file provenance, callable in the simulator without importing CAD."""
    manifest = json.loads((CAD/'design_manifest.json').read_text())
    validation = json.loads((CAD/'validation_report.json').read_text())
    if manifest['product_revision'] != '2.1.1' or manifest['units'] != 'mm' or validation['status'] != 'PASS':
        raise ValueError('Expected validated existing STEP V2.1.1 in mm')
    exports = {key.replace(chr(92), '/'): sha for key, sha in validation['export_sha256'].items()}
    inputs = {str(path.relative_to(ROOT)): digest(path) for path in (CAD/'design_manifest.json', CAD/'validation_report.json')}
    records = {row['id']: row for row in manifest['parts']}
    for pid, row in records.items():
        path = (CAD/row['files']['step']).resolve()
        if not path.is_relative_to(CAD) or path.suffix.lower() not in ('.step', '.stp'):
            raise ValueError('Invalid STEP path: '+pid)
        sha = digest(path)
        if exports.get(path.relative_to(CAD).as_posix()) != sha:
            raise ValueError('STEP differs from validated export: '+pid)
        inputs[str(path.relative_to(ROOT))] = sha
    return records, inputs


def main():
    import cadquery as cq
    records, inputs = cad_inputs()
    from thesis.simulation.case2.cad_primitives import move_step, audit_pair
    audit = {'move_step': move_step, 'audit_pair': audit_pair}
    shapes = {}
    print(json.dumps({'ready': True, 'input_sha256': inputs,
        'method': 'Existing audit_pair; valid commons both orders; no fuzzy override or volume allowance',
        'units': 'STEP local mm; current world translation m multiplied by 1000 only'}), flush=True)
    for line in sys.stdin:
        started = time.perf_counter()
        try:
            request, moved = json.loads(line), []
            ids = (request['moving_id'], request['static_id'])
            if ids[0] == ids[1]: raise ValueError('Distinct part identities required')
            for pid, key in zip(ids, ('moving_world_m', 'static_world_m')):
                path = CAD/records[pid]['files']['step']
                if digest(path) != inputs[str(path.relative_to(ROOT))]:
                    raise ValueError('STEP changed during diagnostic: '+pid)
                if pid not in shapes:
                    solids = cq.importers.importStep(str(path)).solids().vals()
                    if len(solids) != 1 or not solids[0].isValid():
                        raise ValueError('Invalid STEP solid: '+pid)
                    shapes[pid] = solids[0]
                matrix = np.array(request[key], dtype=np.float64)
                if matrix.shape != (4, 4) or not np.isfinite(matrix).all() or not np.array_equal(matrix[3], [0, 0, 0, 1]):
                    raise ValueError('Invalid world transform')
                matrix[:3, 3] *= 1000
                shape = audit['move_step'](shapes[pid], matrix)
                if not shape.isValid(): raise ValueError('Invalid transformed STEP: '+pid)
                moved.append(shape)
            result = audit['audit_pair'](*moved)
        except Exception as exc:
            result = {'reliable': False, 'intersection_volume_mm3': None,
                      'unresolved_reason': type(exc).__name__+': '+str(exc)}
        result['CAD_elapsed_s'] = time.perf_counter()-started
        print(json.dumps(result, allow_nan=False), flush=True)


if __name__ == '__main__':
    main()
