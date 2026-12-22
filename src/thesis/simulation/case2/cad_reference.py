"""Read-only identity of the historical P3 STEP sweep; no diagnostic code load."""
from pathlib import Path
from thesis.resources import sha256_file
from thesis.simulation.case2.cad_primitives import move_step, audit_pair
ROOT = Path(__file__).resolve().parents[4]
CAD = ROOT/'assets/case2/electronic_control_box/v2_1_1'
SOURCE = ROOT/'results/case2/sampled_joint_path/p1_p3_candidate_report.json'


def reference_namespace():
    return {'CAD': CAD, 'SOURCE': SOURCE, 'digest': sha256_file,
            'move_step': move_step, 'audit_pair': audit_pair}
