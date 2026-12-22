from thesis.optimization.random_search import (
    run_random_search,
)
from thesis.optimization.genetic_search import (
    run_genetic_search,
)
from thesis.optimization.vlm_search import (
    run_vlm_search,
)


OPTIMIZERS = {
    "random": run_random_search,
    "ga": run_genetic_search,
    "vlm": run_vlm_search,
}


REQUIRED_RESULT_KEYS = {
    "method",
    "seed",
    "budget",
    "records",
    "best_candidate",
    "best_evaluation",
    "best_objective",
    "best_evaluation_index",
}


def supported_methods():
    return tuple(
        sorted(
            OPTIMIZERS.keys()
        )
    )


def validate_optimization_result(
    result,
    *,
    method,
    seed,
    budget,
):
    """
    Validate the common result contract shared by all optimizers.
    """

    if not isinstance(
        result,
        dict,
    ):
        raise TypeError(
            "Optimizer result must be a dictionary."
        )

    missing_keys = (
        REQUIRED_RESULT_KEYS
        - set(
            result.keys()
        )
    )

    if missing_keys:
        raise RuntimeError(
            "Optimizer result is missing required keys: "
            f"{sorted(missing_keys)}"
        )

    if result["method"] != method:
        raise RuntimeError(
            "Optimizer returned an inconsistent method."
        )

    if result["seed"] != seed:
        raise RuntimeError(
            "Optimizer returned an inconsistent seed."
        )

    if result["budget"] != budget:
        raise RuntimeError(
            "Optimizer returned an inconsistent budget."
        )

    if len(
        result["records"]
    ) != budget:
        raise RuntimeError(
            "Optimizer must return exactly one record "
            "for each evaluation in the budget."
        )


def run_optimizer(
    method,
    problem,
    *,
    budget,
    seed,
    on_evaluation=None,
    optimizer_config=None,
    resume_state=None,
    on_checkpoint=None,
):
    """
    Common optimizer entry point.

    Every optimization method receives:
        problem
        budget
        seed
        on_evaluation

    Method-specific parameters are passed through optimizer_config.
    """

    method = str(
        method
    ).strip().lower()

    budget = int(
        budget
    )

    seed = int(
        seed
    )

    if budget <= 0:
        raise ValueError(
            "budget must be positive."
        )

    if method not in OPTIMIZERS:
        raise ValueError(
            f"Unsupported optimization method {method!r}. "
            f"Supported methods: {supported_methods()}"
        )

    config = dict(
        optimizer_config
        or {}
    )

    optimizer = OPTIMIZERS[
        method
    ]

    if resume_state is not None or on_checkpoint is not None:
        if method not in ("random", "vlm"):
            raise ValueError("Checkpoint/resume is supported only for random and vlm.")
        config.update(resume_state=resume_state, on_checkpoint=on_checkpoint)

    result = optimizer(
        problem,
        budget=budget,
        seed=seed,
        on_evaluation=on_evaluation,
        **config,
    )

    validate_optimization_result(
        result,
        method=method,
        seed=seed,
        budget=budget,
    )

    return result
