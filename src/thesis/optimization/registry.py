from thesis.core.interfaces import OptimizationProblem
from thesis.core.results import REQUIRED_RESULT_KEYS, validate_optimization_result
from thesis.optimization.strategies.random import (
    run_random_search,
)
from thesis.optimization.strategies.genetic import (
    run_genetic_search,
)
from thesis.optimization.strategies.vlm import (
    run_vlm_search,
)


OPTIMIZERS = {
    "random": run_random_search,
    "ga": run_genetic_search,
    "vlm": run_vlm_search,
}




def supported_methods():
    return tuple(
        sorted(
            OPTIMIZERS.keys()
        )
    )




def run_optimizer(
    method,
    problem: OptimizationProblem,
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
