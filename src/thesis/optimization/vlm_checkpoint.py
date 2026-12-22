"""JSON-only VLM checkpoints. Proposal batches are committed before evaluation."""

import copy
import json
import math
import uuid

from thesis.optimization.random_checkpoint import best_from_records


def new_checkpoint(*, budget, seed, config, context=None):
    return {
        "schema": "vlm_search", "version": 1, "method": "vlm",
        "seed": seed, "budget": budget, "config": copy.deepcopy(config),
        "context": copy.deepcopy(context or {}),
        "operation": "awaiting_proposal", "next_generation": 0,
        "records": [], "completed_evaluations": 0,
        "generation_history": [], "pending_batch": None,
        "lineage": {"run_id": str(uuid.uuid4()), "origin": "new_run",
                    "missing_generation_metadata": [], "resumes": []},
    }


def _integer(value, minimum=0):
    return type(value) is int and value >= minimum


def validate_checkpoint(state, *, budget, seed, config, context=None):
    """Reject ambiguous cursor/history combinations before any external work."""
    try:
        # Reject non-JSON objects and NaN/Infinity, without executing a payload.
        json.dumps(state, allow_nan=False)
        if (state["schema"] != "vlm_search" or type(state["version"]) is not int or state["version"] != 1
                or state["method"] != "vlm" or state["seed"] != seed
                or type(state["seed"]) is not int or state["budget"] != budget
                or type(state["budget"]) is not int
                or not _integer(budget, 1) or state["config"] != config
                or state["context"] != (context or {})):
            raise ValueError("Incompatible VLM checkpoint schema, seed, budget or config/context.")
        if (not _integer(config["batch_size"], 1) or not _integer(config["top_k"], 1)
                or not _integer(config["max_failed"])):
            raise ValueError("Invalid VLM search configuration.")
        batch_size = config["batch_size"]
        records = state["records"]
        count = len(records)
        if (not isinstance(records, list) or not _integer(state["completed_evaluations"])
                or count != state["completed_evaluations"] or count > budget):
            raise ValueError("Invalid VLM completed evaluation count.")
        for index, record in enumerate(records):
            if (not _integer(record["evaluation_index"], 1)
                    or record["evaluation_index"] != index + 1
                    or not _integer(record["generation"])
                    or record["generation"] != index // batch_size
                    or not isinstance(record["candidate"], dict)
                    or not isinstance(record["candidate_metadata"], dict)
                    or not isinstance(record["evaluation"], dict)):
                raise ValueError("Invalid VLM record order, generation or payload.")
            objective = record["objective"]
            if objective is not None and (type(objective) not in (int, float)
                                           or not math.isfinite(objective)):
                raise ValueError("Invalid VLM objective.")
        best_from_records(records)
        generation = state["next_generation"]
        if not _integer(generation):
            raise ValueError("Invalid VLM next_generation.")
        lineage = state["lineage"]
        uuid.UUID(lineage["run_id"])
        missing = lineage["missing_generation_metadata"]
        if (not isinstance(lineage["resumes"], list)
                or not isinstance(missing, list)
                or any(not _integer(g) for g in missing)
                or missing != list(range(len(missing))) or len(missing) > generation
                or lineage["origin"] not in ("new_run", "legacy_records")
                or (lineage["origin"] == "new_run" and missing)):
            raise ValueError("Invalid VLM lineage or missing metadata declaration.")
        if lineage["origin"] == "legacy_records" and (
                lineage.get("historical_generation_metadata") != "unavailable"):
            raise ValueError("Legacy VLM metadata availability must be explicit.")
        pending = state["pending_batch"]
        history = state["generation_history"]
        if not isinstance(history, list):
            raise ValueError("Invalid VLM generation history.")
        expected_history = list(range(len(missing), generation + (pending is not None)))
        if [entry["generation"] for entry in history] != expected_history:
            raise ValueError("VLM generation history is incomplete or ambiguous.")
        for entry in history:
            size = min(batch_size, budget - entry["generation"] * batch_size)
            if (size <= 0 or entry["num_candidates"] != size
                    or not isinstance(entry["metadata"], dict)):
                raise ValueError("Invalid VLM generation metadata or size.")
        if pending is None:
            expected_generation = (count + batch_size - 1) // batch_size
            if (generation != expected_generation
                    or (count != budget and count % batch_size)
                    or state["operation"] != ("complete" if count == budget else "awaiting_proposal")):
                raise ValueError("VLM checkpoint without pending batch is not at a batch boundary.")
        else:
            size = min(batch_size, budget - generation * batch_size)
            cursor = pending["next_candidate_index"]
            proposals = pending["candidates"]
            if (state["operation"] != "evaluating_pending_batch" or size <= 0
                    or pending["generation"] != generation or not _integer(cursor)
                    or cursor > size or not isinstance(proposals, list) or len(proposals) != size
                    or count != generation * batch_size + cursor
                    or pending["generation_metadata"] != history[-1]["metadata"]):
                raise ValueError("Invalid VLM pending batch or cursor.")
            for index, proposal in enumerate(proposals):
                if (not isinstance(proposal["candidate"], dict)
                        or not isinstance(proposal["candidate_metadata"], dict)):
                    raise ValueError("Invalid pending VLM candidate payload.")
                if index < cursor:
                    record = records[generation * batch_size + index]
                    if any(record[key] != proposal[key] for key in ("candidate", "candidate_metadata")):
                        raise ValueError("Pending VLM batch disagrees with completed records.")
    except (KeyError, TypeError, IndexError, OverflowError, AttributeError) as exc:
        raise ValueError("Malformed VLM checkpoint.") from exc
    return copy.deepcopy(state)


def result_from_checkpoint(state):
    """Same result contract as an ordinary run_vlm_search call."""
    return copy.deepcopy({
        "method": "vlm", "seed": state["seed"], "budget": state["budget"],
        "records": state["records"], **best_from_records(state["records"]),
        "config": state["config"], "completed_generations": state["next_generation"],
        "generation_history": state["generation_history"],
        **({"gemini_telemetry": state["gemini_telemetry"]}
           if "gemini_telemetry" in state else {}),
    })


def run_checkpointed_search(problem, *, budget, seed, proposer, config,
                            resume_state, on_checkpoint, on_evaluation, context):
    from thesis.optimization.vlm_search import (
        _normalize_proposer_output, _select_previous_generation_feedback,
    )

    state = (new_checkpoint(budget=budget, seed=seed, config=config, context=context)
             if resume_state is None else validate_checkpoint(
                 resume_state, budget=budget, seed=seed, config=config, context=context))

    def commit():
        if on_checkpoint is not None:
            on_checkpoint(copy.deepcopy(state))

    while state["operation"] != "complete":
        generation = state["next_generation"]
        if state["pending_batch"] is None:
            commit()  # Durable awaiting_proposal, before the provider is called.
            count = min(config["batch_size"], budget - len(state["records"]))
            def collect_telemetry():
                telemetry = getattr(proposer, "last_generate_telemetry", None)
                if telemetry is not None:
                    state.setdefault("gemini_telemetry", []).append(copy.deepcopy(telemetry))

            try:
                if generation == 0:
                    output = proposer.propose_initial(problem=problem, count=count, seed=seed)
                else:
                    previous = [{key: record[key] for key in (
                        "candidate", "candidate_metadata", "evaluation", "objective")}
                        for record in state["records"] if record["generation"] == generation - 1]
                    parents, failed = _select_previous_generation_feedback(
                        previous, top_k=config["top_k"], max_failed=config["max_failed"])
                    output = proposer.propose_refined(
                        problem=problem, parents=parents, failed=failed,
                        generation=generation, count=count, seed=seed)
            except BaseException:
                collect_telemetry()
                if "gemini_telemetry" in state:
                    try:
                        commit()  # Persist failed calls without advancing the proposal cursor.
                    except BaseException:
                        pass  # A storage failure must not replace the provider exception.
                raise
            collect_telemetry()
            proposals, metadata = _normalize_proposer_output(output)
            if len(proposals) != count:
                raise RuntimeError(f"VLM proposer returned {len(proposals)} candidates, expected {count}.")
            state["pending_batch"] = copy.deepcopy({
                "candidates": proposals, "generation": generation,
                "next_candidate_index": 0, "generation_metadata": metadata})
            state["generation_history"].append({
                "generation": generation, "num_candidates": count,
                "metadata": copy.deepcopy(metadata)})
            state["operation"] = "evaluating_pending_batch"
            commit()  # Preserve the entire provider response before evaluating.

        pending = state["pending_batch"]
        while pending["next_candidate_index"] < len(pending["candidates"]):
            proposal = pending["candidates"][pending["next_candidate_index"]]
            candidate = copy.deepcopy(proposal["candidate"])
            evaluation = problem.evaluate(candidate)
            objective = problem.objective_value(evaluation)
            if objective is not None:
                objective = float(objective)
            best = best_from_records(state["records"])["best_objective"]
            if objective is not None and (best is None or objective < best):
                best = objective
            record = {
                "evaluation_index": len(state["records"]) + 1, "generation": generation,
                "candidate": candidate, "candidate_metadata": copy.deepcopy(proposal["candidate_metadata"]),
                "evaluation": evaluation, "objective": objective, "best_objective_so_far": best,
            }
            state["records"].append(copy.deepcopy(record))
            state["completed_evaluations"] = len(state["records"])
            pending["next_candidate_index"] += 1
            commit()  # Record and cursor are one atomic snapshot, before progress callbacks.
            if on_evaluation is not None:
                on_evaluation(record)

        state["pending_batch"] = None
        state["next_generation"] += 1
        state["operation"] = ("complete" if len(state["records"]) == budget else "awaiting_proposal")
        commit()

    return result_from_checkpoint(state)
