import copy

from layoutgineer.optimization.random_checkpoint import (
    best_from_records, encode_rng, new_checkpoint, restore_rng, validate_checkpoint,
)


def run_random_search(
    problem, *, budget, seed, on_evaluation=None, resume_state=None, on_checkpoint=None,
):
    """Random minimizer; checkpointed evaluations include infeasible candidates."""
    budget, seed = int(budget), int(seed)
    if budget <= 0:
        raise ValueError("budget must be positive.")
    state = validate_checkpoint(
        resume_state if resume_state is not None else new_checkpoint(budget, seed),
        budget=budget, seed=seed,
    )
    rng = restore_rng(state["rng"])

    def publish():
        validate_checkpoint(state, budget=budget, seed=seed)
        if on_checkpoint is not None:
            on_checkpoint(copy.deepcopy(state))

    while state["completed_evaluations"] < budget:
        if state["pending_candidate"] is None:
            state["pending_candidate"] = problem.sample_candidate(rng)
            state["rng"] = encode_rng(rng)
            state["operation"] = "candidate_pending"
        # Persist pending candidate and advanced RNG before every evaluator call.
        publish()
        candidate = copy.deepcopy(state["pending_candidate"])
        evaluation = problem.evaluate(candidate)
        objective = problem.objective_value(evaluation)
        if objective is not None:
            objective = float(objective)
        best_objective = state["best"]["best_objective"]
        if objective is not None and (best_objective is None or objective < best_objective):
            best_objective = objective
        record = {
            "evaluation_index": state["completed_evaluations"] + 1,
            "candidate": candidate, "evaluation": evaluation, "objective": objective,
            "best_objective_so_far": best_objective,
        }
        # Assemble the complete post-evaluation state before publishing it.
        completed = copy.deepcopy(state)
        completed["records"].append(record)
        completed["completed_evaluations"] += 1
        completed["best"] = best_from_records(completed["records"])
        completed["pending_candidate"] = None
        completed["operation"] = (
            "complete" if completed["completed_evaluations"] == budget else "ready"
        )
        state = completed
        publish()
        if on_evaluation is not None:
            on_evaluation(copy.deepcopy(record))

    return {"method": "random", "seed": seed, "budget": budget,
            "records": state["records"], **state["best"]}
