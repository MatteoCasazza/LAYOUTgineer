"""V2 execution boundary: validate inputs and resume before runtime creation."""
import copy
from pathlib import Path

from thesis.experiments import industrial_kitting_v2_provenance as provenance
from thesis.experiments.industrial_kitting_v2 import build_condition_metadata


def expected_request(state, config, proof):
    from thesis.optimization.vlm_search import _select_previous_generation_feedback
    generation = state["next_generation"]
    count = min(config["batch_size"], state["budget"]-generation*config["batch_size"])
    previous = [record for record in state["records"] if record["generation"] == generation-1]
    parents, failed = _select_previous_generation_feedback(
        previous, top_k=config["top_k"], max_failed=config["max_failed"])
    prompt = provenance.effective_prompt(proof, generation=generation, count=count,
                                         parents=parents, failed=failed)
    return provenance.request_record(proof, prompt=prompt, generation=generation,
                                      count=count, seed=state["seed"])


def annotate_awaiting(state, config, proof):
    state = copy.deepcopy(state)
    state.pop("v2_awaiting_request", None)
    if state["operation"] == "awaiting_proposal":
        state["v2_awaiting_request"] = expected_request(state, config, proof)
    return state


def prepare_run(config, *, budget, seed, resume_state=None, attachment=None):
    """Read-only preflight. Check incompatible identities before image/runtime work."""
    from thesis.experiments.industrial_kitting_multimodal import (
        ROOT, validate_visual_metadata, _verify_png,
    )
    from thesis.llm.image_attachment import ImageAttachment
    if resume_state is not None:
        provenance.preflight_resume_identity(resume_state, config, budget=budget, seed=seed)
    expected = provenance.build_provenance(config, budget=budget, seed=seed)
    if resume_state is not None:
        state = provenance.validate_checkpoint(resume_state, config=config, budget=budget, seed=seed,
                                               expected=expected)
        proof = state["context"]["vlm_input_provenance"]
    else:
        from thesis.optimization.vlm_checkpoint import new_checkpoint
        proof = expected
        state = new_checkpoint(budget=budget, seed=seed, config=provenance.search_config(config),
                               context=provenance.checkpoint_context(config, proof))
        state = annotate_awaiting(state, config, proof)
    # No renderer is called. A new V2 run must supply/reuse an exact PNG artifact.
    metadata = validate_visual_metadata(config["visual_context_metadata"])
    if attachment is None:
        path = (ROOT / metadata["artifact_path"]).resolve()
        if not path.is_relative_to(ROOT) or not path.is_file():
            raise ValueError("Exact V2 PNG artifact missing; no regeneration is allowed.")
        attachment = ImageAttachment(path.read_bytes())
    _verify_png(attachment.data, metadata)
    if provenance.digest(attachment.data) != proof["identity"]["image"]["sha256"]:
        raise ValueError("V2 PNG bytes differ from validated provenance.")
    return {"config": copy.deepcopy(config), "proof": copy.deepcopy(proof),
            "state": state, "attachment": attachment}


def result_from_state(state, config):
    from thesis.optimization.vlm_checkpoint import result_from_checkpoint
    from thesis.benchmarks.industrial_kitting_references import (
        INDUSTRIAL_KITTING_OBJECTIVE_REFERENCES, CALIBRATION_SEED,
        CALIBRATION_DOMAIN_VALID_COUNT, CALIBRATION_FEASIBLE_COUNT,
    )
    proof = state["context"]["vlm_input_provenance"]
    rcp = proof["identity"]["rcp"]
    metadata = build_condition_metadata(config, profile_text=rcp["text"] if rcp else None)
    optimization = result_from_checkpoint(state)
    optimization.update(metadata)
    return {
        "benchmark": "industrial_kitting", "method": "vlm",
        "seed": state["seed"], "budget": state["budget"], **metadata,
        "vlm_input_provenance": copy.deepcopy(proof),
        "objective": {"sense": "minimize", "time_weight": 0.5, "area_weight": 0.5,
                      "references": dict(INDUSTRIAL_KITTING_OBJECTIVE_REFERENCES)},
        "calibration": {"seed": CALIBRATION_SEED, "domain_valid_count": CALIBRATION_DOMAIN_VALID_COUNT,
                        "feasible_count": CALIBRATION_FEASIBLE_COUNT},
        "optimization_result": optimization,
    }


def run_v2_experiment(*, method, budget, seed, optimizer_config, resume_state=None,
                      on_checkpoint=None, on_evaluation=None, visual_attachment=None,
                      gui=False, verbose_progress=False, debug_collisions=False):
    from thesis.experiments import industrial_kitting_experiment as experiment
    from thesis.optimization.vlm_checkpoint import run_checkpointed_search
    if method != "vlm":
        raise ValueError("V2 is a VLM-only protocol.")
    prepared = prepare_run(optimizer_config, budget=budget, seed=seed,
                           resume_state=resume_state, attachment=visual_attachment)
    config, proof, state = prepared["config"], prepared["proof"], prepared["state"]
    if state["operation"] == "complete":
        return result_from_state(state, config)
    # Both initial construction and every checkpoint callback are behind preflight.
    runtime = experiment.build_runtime_optimizer_config(
        "vlm", config, visual_attachment=prepared["attachment"], execution_provenance=proof)
    problem = experiment.IndustrialKittingProblem(
        gui=gui, verbose_progress=verbose_progress, debug_collisions=debug_collisions)
    latest = state

    def commit(snapshot):
        nonlocal latest
        snapshot = annotate_awaiting(snapshot, config, proof)
        latest = provenance.validate_checkpoint(snapshot, config=config, budget=budget,
                                                seed=seed, expected=proof)
        if on_checkpoint is not None:
            on_checkpoint(copy.deepcopy(latest))

    run_checkpointed_search(
        problem, budget=budget, seed=seed, proposer=runtime["proposer"],
        config=provenance.search_config(config), resume_state=state, on_checkpoint=commit,
        on_evaluation=on_evaluation, context=provenance.checkpoint_context(config, proof))
    return result_from_state(latest, config)
