TIME_WEIGHT = 0.5
AREA_WEIGHT = 0.5


def normalize_reference_value(
    value,
    reference_min,
    reference_max,
):
    """
    Linear empirical-reference normalization:

        x_hat = (x - x_ref_min) / (x_ref_max - x_ref_min)

    No clamping is applied.

    Therefore values below the calibration range may produce x_hat < 0,
    and values above the range may produce x_hat > 1.
    """

    value = float(value)
    reference_min = float(reference_min)
    reference_max = float(reference_max)

    if reference_max <= reference_min:
        raise ValueError(
            "reference_max must be strictly greater than reference_min."
        )

    return (
        value
        - reference_min
    ) / (
        reference_max
        - reference_min
    )


def compute_industrial_kitting_objective(
    *,
    motion_feasible,
    cycle_time_s,
    workcell_area_m2,
    references,
):
    """
    Compute the industrial-kitting layout objective:

        J = 0.5 * T_hat + 0.5 * A_hat

    where T_hat and A_hat use fixed empirical calibration references.

    Infeasible layouts have no objective value.

    Manipulability is intentionally excluded from the objective and remains
    diagnostic only.
    """

    if not motion_feasible:
        return {
            "objective": None,
            "T_hat": None,
            "A_hat": None,
            "time_weight": TIME_WEIGHT,
            "area_weight": AREA_WEIGHT,
        }

    if cycle_time_s is None:
        raise ValueError(
            "Feasible candidate requires cycle_time_s."
        )

    if workcell_area_m2 is None:
        raise ValueError(
            "Feasible candidate requires workcell_area_m2."
        )

    required_reference_keys = (
        "T_ref_min_s",
        "T_ref_max_s",
        "A_ref_min_m2",
        "A_ref_max_m2",
    )

    missing_keys = [
        key
        for key in required_reference_keys
        if key not in references
    ]

    if missing_keys:
        raise ValueError(
            "Missing objective references: "
            f"{missing_keys}"
        )

    t_hat = normalize_reference_value(
        cycle_time_s,
        references[
            "T_ref_min_s"
        ],
        references[
            "T_ref_max_s"
        ],
    )

    a_hat = normalize_reference_value(
        workcell_area_m2,
        references[
            "A_ref_min_m2"
        ],
        references[
            "A_ref_max_m2"
        ],
    )

    objective = (
        TIME_WEIGHT * t_hat
        + AREA_WEIGHT * a_hat
    )

    return {
        "objective": float(
            objective
        ),
        "T_hat": float(
            t_hat
        ),
        "A_hat": float(
            a_hat
        ),
        "time_weight": TIME_WEIGHT,
        "area_weight": AREA_WEIGHT,
    }
