import copy


def _validate_config(
    *,
    budget,
    batch_size,
    top_k,
    max_failed,
):
    budget = int(budget)
    batch_size = int(batch_size)
    top_k = int(top_k)
    max_failed = int(max_failed)

    if budget <= 0:
        raise ValueError(
            "budget must be positive."
        )

    if batch_size <= 0:
        raise ValueError(
            "batch_size must be positive."
        )

    if top_k <= 0:
        raise ValueError(
            "top_k must be positive."
        )

    if max_failed < 0:
        raise ValueError(
            "max_failed must be non-negative."
        )

    return {
        "budget": budget,
        "batch_size": batch_size,
        "top_k": top_k,
        "max_failed": max_failed,
    }


def _select_previous_generation_feedback(
    previous_generation,
    *,
    top_k,
    max_failed,
):
    """
    Parents come only from the immediately previous generation.

    Feasible candidates may become parents.
    Failed candidates are negative examples only.
    """

    feasible = [
        item
        for item in previous_generation
        if item["objective"] is not None
    ]

    feasible = sorted(
        feasible,
        key=lambda item: float(
            item["objective"]
        ),
    )

    parents = feasible[
        :top_k
    ]

    failed = [
        item
        for item in previous_generation
        if item["objective"] is None
    ][
        :max_failed
    ]

    return parents, failed


def _normalize_proposer_output(
    output,
):
    """
    Accept either:
        - a plain list of candidates;
        - a richer proposal batch with candidate/generation metadata.

    Metadata is never passed to problem.evaluate().
    """

    if (
        isinstance(output, dict)
        and "candidates" in output
    ):
        raw_candidates = list(
            output["candidates"]
        )

        generation_metadata = dict(
            output.get(
                "generation_metadata",
                {},
            )
            or {}
        )
    else:
        raw_candidates = list(
            output
        )

        generation_metadata = {}

    normalized = []

    for item in raw_candidates:
        if (
            isinstance(item, dict)
            and "candidate" in item
            and "metadata" in item
        ):
            candidate = item[
                "candidate"
            ]

            candidate_metadata = dict(
                item.get(
                    "metadata",
                    {},
                )
                or {}
            )
        else:
            candidate = item
            candidate_metadata = {}

        normalized.append(
            {
                "candidate": candidate,
                "candidate_metadata": (
                    candidate_metadata
                ),
            }
        )

    return (
        normalized,
        generation_metadata,
    )


def run_vlm_search(
    problem,
    *,
    budget,
    seed,
    proposer,
    batch_size,
    top_k,
    max_failed,
    on_evaluation=None,
    resume_state=None,
    on_checkpoint=None,
    checkpoint_context=None,
):
    """
    Generic VLM-guided iterative search minimizer.

    Required problem interface:
        problem.evaluate(candidate)
        problem.objective_value(evaluation)

    Required proposer interface:
        proposer.propose_initial(
            problem=...,
            count=...,
            seed=...,
        )

        proposer.propose_refined(
            problem=...,
            parents=...,
            failed=...,
            generation=...,
            count=...,
            seed=...,
        )

    Evolution policy:
        - initial generation is produced by the proposer;
        - later generations use feasible top-k parents only from the
          immediately previous generation;
        - failed candidates are supplied only as negative examples;
        - global best is retained only for reporting;
        - no elite is automatically inserted into later generations.

    Every evaluated candidate consumes one unit of budget.
    """

    config = _validate_config(
        budget=budget,
        batch_size=batch_size,
        top_k=top_k,
        max_failed=max_failed,
    )

    budget = config["budget"]
    batch_size = config[
        "batch_size"
    ]
    top_k = config["top_k"]
    max_failed = config[
        "max_failed"
    ]
    seed = int(seed)

    if resume_state is not None or on_checkpoint is not None:
        from thesis.optimization.vlm_checkpoint import run_checkpointed_search

        return run_checkpointed_search(
            problem, budget=budget, seed=seed, proposer=proposer,
            config={"batch_size": batch_size, "top_k": top_k, "max_failed": max_failed},
            resume_state=resume_state, on_checkpoint=on_checkpoint,
            on_evaluation=on_evaluation, context=checkpoint_context,
        )

    records = []
    generation_history = []

    best_candidate = None
    best_evaluation = None
    best_objective = None
    best_evaluation_index = None

    evaluation_index = 0
    generation = 0
    previous_generation = []

    while evaluation_index < budget:
        remaining_budget = (
            budget
            - evaluation_index
        )

        generation_size = min(
            batch_size,
            remaining_budget,
        )

        if generation == 0:
            candidates = (
                proposer.propose_initial(
                    problem=problem,
                    count=generation_size,
                    seed=seed,
                )
            )
        else:
            (
                parents,
                failed,
            ) = (
                _select_previous_generation_feedback(
                    previous_generation,
                    top_k=top_k,
                    max_failed=max_failed,
                )
            )

            candidates = (
                proposer.propose_refined(
                    problem=problem,
                    parents=parents,
                    failed=failed,
                    generation=generation,
                    count=generation_size,
                    seed=seed,
                )
            )

        (
            proposals,
            generation_metadata,
        ) = _normalize_proposer_output(
            candidates
        )

        if len(proposals) != (
            generation_size
        ):
            raise RuntimeError(
                "VLM proposer returned "
                f"{len(proposals)} candidates, "
                f"expected {generation_size}."
            )

        generation_history.append(
            {
                "generation": generation,
                "num_candidates": len(
                    proposals
                ),
                "metadata": copy.deepcopy(
                    generation_metadata
                ),
            }
        )

        current_generation = []

        for proposal in proposals:
            candidate = proposal[
                "candidate"
            ]

            candidate_metadata = proposal[
                "candidate_metadata"
            ]
            evaluation_index += 1

            evaluation = (
                problem.evaluate(
                    candidate
                )
            )

            objective = (
                problem.objective_value(
                    evaluation
                )
            )

            if objective is not None:
                objective = float(
                    objective
                )

                if (
                    best_objective is None
                    or objective
                    < best_objective
                ):
                    best_candidate = (
                        copy.deepcopy(
                            candidate
                        )
                    )
                    best_evaluation = (
                        copy.deepcopy(
                            evaluation
                        )
                    )
                    best_objective = (
                        objective
                    )
                    best_evaluation_index = (
                        evaluation_index
                    )

            individual = {
                "candidate": candidate,
                "candidate_metadata": copy.deepcopy(
                    candidate_metadata
                ),
                "evaluation": evaluation,
                "objective": objective,
            }

            record = {
                "evaluation_index": (
                    evaluation_index
                ),
                "generation": generation,
                "candidate": candidate,
                "candidate_metadata": copy.deepcopy(
                    candidate_metadata
                ),
                "evaluation": evaluation,
                "objective": objective,
                "best_objective_so_far": (
                    best_objective
                ),
            }

            current_generation.append(
                individual
            )

            records.append(
                record
            )

            if on_evaluation is not None:
                on_evaluation(
                    record
                )

        previous_generation = (
            current_generation
        )

        generation += 1

    return {
        "method": "vlm",
        "seed": seed,
        "budget": budget,
        "records": records,
        "best_candidate": best_candidate,
        "best_evaluation": best_evaluation,
        "best_objective": best_objective,
        "best_evaluation_index": (
            best_evaluation_index
        ),
        "config": {
            "batch_size": batch_size,
            "top_k": top_k,
            "max_failed": max_failed,
        },
        "completed_generations": (
            generation
        ),
        "generation_history": generation_history,
    }
