"""Necessary UR5e/P3/pre_grasp bound. Pure transforms, no IK search or physics.

Let rho?=(D6*T12-T13)?+(D6*T02-T03)? and z=T23-D1-D6*T22,
using the analytic solver's ee matrix convention. The shoulder equation
requires rho?>=D4?. Its radial projection has magnitude sqrt(rho?-D4?).
Removing the D5 wrist vector (projected norm <= D5) gives, by the reverse
triangle inequality, L_required >= sqrt(rho?-D4?+z?)-D5.
The two planar links can span at most abs(A2)+abs(A3).
These are necessary conditions only, independent of HOME, order and obstacles.
"""
import math
import numpy as np
from thesis.benchmarks.case2_capability_frames_v1 import local_frames, planar_frame, sha, ROOT
from thesis.benchmarks.case2_cycle_candidate import fingerprint
from thesis.kinematics.ur5e_analytic_ik import tcp_to_ee_link_transform, D1, D4, D5, D6, A2, A3

VERSION = "case2_UR5e_P3_pre_grasp_necessary_v1"
REASON = "UR5e_P3_pre_grasp_necessary_reach_violation"
MODEL_PINS = {'src/thesis/models/robots/ur5e_hande/urdf/ur5e_hande_kitting.urdf': 'c2bfa2cebdde8d6910ea5b6e8ac3f65dcb770d8eab2ef63912f0c2c0db7a499c', 'src/thesis/kinematics/ur5e_kinematics.py': 'afeb2008860202096079b20249a57183b2cb35e78b876b7384d2285b3d4f31fb', 'src/thesis/kinematics/ur5e_analytic_ik.py': 'cf8aeacc0a67bd332a12a89466d84caa7011e75b58818967a3e9da48e38df445'}

def bound(ee):
    ee = np.asarray(ee, dtype=float)
    if ee.shape != (4,4) or not np.isfinite(ee).all():
        raise ValueError("invalid_ee_transform")
    T02,T12,T03,T13,T22,T23 = -ee[0,0],-ee[1,0],-ee[0,3],-ee[1,3],ee[2,0],ee[2,3]
    r2 = (D6*T12-T13)**2 + (D6*T02-T03)**2
    z = T23-D1-D6*T22
    discriminant = r2-D4**2
    lower = math.sqrt(max(0., discriminant)+z*z)-D5
    maximum = abs(A2)+abs(A3)
    # Arithmetic guard, not a metric reach tolerance. Only robust violations reject.
    # The model input range is the existing bounded Case2 domain (<10 m).
    scale = max(1., float(np.max(np.abs(ee))))
    if scale > 10:
        raise ValueError("preflight_numeric_scope_exceeded")
    guard_m = 128*np.finfo(float).eps*scale
    guard_m2 = 128*np.finfo(float).eps*scale**2
    safe_lower = math.sqrt(max(0., discriminant-guard_m2) + max(0., abs(z)-guard_m)**2)-D5-guard_m
    rejected = discriminant < -guard_m2 or safe_lower > maximum+guard_m
    return {"rho_squared_m2": float(r2), "z_m": float(z),
        "shoulder_discriminant_m2": float(discriminant),
        "required_length_lower_bound_m": lower, "available_length_m": maximum,
        "conservative_required_length_lower_bound_m": safe_lower,
        "excess_m": lower-maximum, "roundoff_guard_m": float(guard_m),
        "roundoff_guard_m2": float(guard_m2),
        "decision": "certified_unreachable" if rejected else "not_excluded",
        "violated_condition": "shoulder_discriminant" if discriminant < -guard_m2
            else "planar_length" if rejected else None}

def check(candidate):
    cert = {"version": VERSION, "candidate_sha256": fingerprint(candidate),
        "task": "P3", "action": "P3", "phase": "pre_grasp",
        "scope": "necessary condition in pinned rounded UR5e model; not a collision or general feasibility certificate"}
    assignment = candidate.get("allocation", {}).get("P3", {})
    if assignment.get("robot") != "UR5e" or assignment.get("grasp_variant") != "nominal":
        return {**cert, "decision": "not_applicable", "reason": "P3_not_nominal_UR5e"}
    for path, digest in MODEL_PINS.items():
        if sha(ROOT/path) != digest:
            raise ValueError("preflight_model_version_changed:"+path)
    data = local_frames()
    task = next(t for t in data["tasks"] if t["task"] == "P3")
    local = task["waypoints"]["pre_grasp"]["T_parent_TCP"]
    z = data["frame_Z_m"]
    base = planar_frame(candidate["layout"]["UR5e_base"], z["robot_base"])
    world = planar_frame(candidate["layout"]["source_P3"], z["sources"]["source_P3"]) @ local
    tcp = np.linalg.inv(base) @ world
    ee = tcp_to_ee_link_transform(tcp)
    cert.update(bound(ee), T_world_TCP=world.tolist(), T_base_TCP=tcp.tolist(), T_base_ee=ee.tolist(),
        T_source_pre_grasp_TCP=local, parameters_m={"D1":D1,"D4":D4,"D5":D5,"D6":D6,"A2":A2,"A3":A3},
        input_sha256={**data["input_sha256"], **MODEL_PINS,
            str(__file__)[len(str(ROOT))+1:].replace(chr(92),"/"): sha(__file__)},
        reason=REASON if bound(ee)["decision"] == "certified_unreachable" else "necessary_bound_not_excluding")
    cert["certificate_sha256"] = fingerprint(cert)
    return cert

def rejection(candidate, domain, report=None):
    if domain.get("in_domain") is not True or not domain.get("validation_complete"):
        return None
    certificate = check(candidate)
    if report is not None:
        report["reachability_preflight"] = certificate
    if certificate["decision"] != "certified_unreachable":
        return None
    return {"candidate": candidate, "domain": domain, "evaluation_status": "reachability_rejected",
        "simulation_complete": False, "validation_complete": True, "motion_feasible": False,
        "physical_validation_status": "not_run", "makespan_s": None, "cycle_time_s": None,
        "reachability_preflight": certificate, "failure_reasons": [REASON],
        "first_failure": {"task": "P3", "action": "P3", "phase": "pre_grasp", "reason": REASON,
            "status": "reachability_rejected", "certificate": certificate}}


def verify_certificate(certificate, candidate):
    """Recompute from bound candidate and current versioned inputs, fail closed."""
    if certificate != check(candidate):
        raise ValueError("reachability_certificate_integrity")
    return True
