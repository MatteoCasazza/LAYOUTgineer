"""Existing generic optimizer result contract, unchanged; no metric normalization."""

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

