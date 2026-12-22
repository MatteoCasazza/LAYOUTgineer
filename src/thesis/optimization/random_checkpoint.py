"""Versioned JSON state for Random Search (no pickle or executable payloads)."""

import copy
import platform
import random
import sys


def python_compatibility():
    return {"implementation": platform.python_implementation(),
            "version": list(sys.version_info[:3])}


def encode_rng(rng):
    version, internal, gaussian = rng.getstate()
    return {"version": version, "internal": list(internal), "gaussian": gaussian}


def restore_rng(state):
    rng = random.Random()
    rng.setstate((state["version"], tuple(state["internal"]), state["gaussian"]))
    return rng


def best_from_records(records):
    best = {"best_candidate": None, "best_evaluation": None,
            "best_objective": None, "best_evaluation_index": None}
    for index, record in enumerate(records, 1):
        if record["evaluation_index"] != index:
            raise ValueError("Checkpoint record order is invalid.")
        objective = record["objective"]
        if objective is not None and (best["best_objective"] is None
                                      or objective < best["best_objective"]):
            best.update(best_candidate=record["candidate"], best_evaluation=record["evaluation"],
                        best_objective=objective, best_evaluation_index=index)
        if record["best_objective_so_far"] != best["best_objective"]:
            raise ValueError("Checkpoint best history is inconsistent.")
    return best


def new_checkpoint(budget, seed):
    return {"schema": "random_search", "version": 1, "python": python_compatibility(),
            "method": "random", "seed": seed, "budget": budget, "effective_config": {},
            "rng": encode_rng(random.Random(seed)), "pending_candidate": None,
            "operation": "ready", "completed_evaluations": 0, "records": [],
            "best": best_from_records([])}


def validate_checkpoint(state, *, budget, seed):
    try:
        if (state["schema"] != "random_search" or state["version"] != 1
                or state["python"] != python_compatibility()
                or state["method"] != "random" or state["seed"] != seed
                or state["budget"] != budget or state["effective_config"] != {}):
            raise ValueError("Incompatible Random checkpoint schema, Python or configuration.")
        count = len(state["records"])
        if count != state["completed_evaluations"] or not 0 <= count <= budget:
            raise ValueError("Invalid checkpoint evaluation count.")
        expected = "complete" if count == budget else (
            "candidate_pending" if state["pending_candidate"] is not None else "ready")
        if state["operation"] != expected or (count == budget and state["pending_candidate"] is not None):
            raise ValueError("Invalid checkpoint operation or pending candidate.")
        if state["best"] != best_from_records(state["records"]):
            raise ValueError("Invalid checkpoint best result.")
        restore_rng(state["rng"])
    except (KeyError, TypeError, IndexError) as exc:
        raise ValueError("Malformed Random checkpoint.") from exc
    return copy.deepcopy(state)
