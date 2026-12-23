import math
import random

from thesis.benchmarks.industrial_kitting.domain import (
    YAW_MAX_RAD,
    YAW_MIN_RAD,
    validate_layout_domain,
)
from thesis.benchmarks.industrial_kitting.candidate import (
    OPTIMIZED_RESOURCES,
)


def resource_center_bounds_for_yaw(
    benchmark_definition,
    resource_name,
    yaw,
):
    """
    Exact center-coordinate bounds that keep one resource footprint
    completely inside the rectangular table at the given yaw.

    No tolerance, padding, or safety margin is used.
    """

    yaw = float(yaw)

    if not (
        yaw >= YAW_MIN_RAD
        and yaw < YAW_MAX_RAD
    ):
        raise ValueError(
            f"Yaw outside domain: {yaw}"
        )

    table = benchmark_definition[
        "environment"
    ][
        "table"
    ]

    table_x = float(
        table["position"][0]
    )
    table_y = float(
        table["position"][1]
    )

    table_length = float(
        table["dimensions"][0]
    )
    table_width = float(
        table["dimensions"][1]
    )

    resource = benchmark_definition[
        "resources"
    ][
        resource_name
    ]

    footprint = resource.get(
        "footprint"
    )

    if (
        footprint is not None
        and footprint.get("kind") == "circle"
    ):
        radius = (
            float(
                footprint["diameter"]
            )
            / 2.0
        )

        half_x = radius
        half_y = radius

    else:
        dimensions = resource.get(
            "dimensions"
        )

        if dimensions is None:
            raise RuntimeError(
                f"Resource {resource_name!r} "
                "has no supported footprint."
            )

        length = float(
            dimensions[0]
        )
        width = float(
            dimensions[1]
        )

        c = abs(
            math.cos(yaw)
        )
        s = abs(
            math.sin(yaw)
        )

        half_x = (
            0.5 * length * c
            + 0.5 * width * s
        )

        half_y = (
            0.5 * length * s
            + 0.5 * width * c
        )

    x_min = (
        table_x
        - 0.5 * table_length
        + half_x
    )

    x_max = (
        table_x
        + 0.5 * table_length
        - half_x
    )

    y_min = (
        table_y
        - 0.5 * table_width
        + half_y
    )

    y_max = (
        table_y
        + 0.5 * table_width
        - half_y
    )

    if (
        x_min > x_max
        or y_min > y_max
    ):
        raise RuntimeError(
            f"Resource {resource_name!r} "
            f"does not fit on the table at yaw={yaw}."
        )

    return (
        float(x_min),
        float(x_max),
        float(y_min),
        float(y_max),
    )


def sample_yaw(
    rng,
):
    return (
        YAW_MIN_RAD
        + (
            YAW_MAX_RAD
            - YAW_MIN_RAD
        )
        * rng.random()
    )


def sample_candidate_in_table_bounds(
    benchmark_definition,
    rng,
):
    """
    Sample one 15D candidate.

    Each individual resource footprint is guaranteed to remain inside
    the table. Inter-resource overlap is NOT repaired or hidden here:
    the common domain validator remains the authority for complete
    candidate validity.
    """

    candidate = {}

    for resource_name in (
        OPTIMIZED_RESOURCES
    ):
        yaw = sample_yaw(
            rng
        )

        (
            x_min,
            x_max,
            y_min,
            y_max,
        ) = resource_center_bounds_for_yaw(
            benchmark_definition,
            resource_name,
            yaw,
        )

        x = (
            x_min
            + (
                x_max
                - x_min
            )
            * rng.random()
        )

        y = (
            y_min
            + (
                y_max
                - y_min
            )
            * rng.random()
        )

        candidate[
            resource_name
        ] = {
            "x": float(x),
            "y": float(y),
            "yaw": float(yaw),
        }

    return candidate


def sample_domain_valid_candidate(
    benchmark_definition,
    rng,
):
    """
    Rejection-sample one complete candidate accepted by the common
    layout-domain validator.

    No repair, tolerance, clamping, or geometric margin is introduced.
    """

    raw_draw_count = 0

    while True:
        candidate = (
            sample_candidate_in_table_bounds(
                benchmark_definition,
                rng,
            )
        )

        raw_draw_count += 1

        domain_result = (
            validate_layout_domain(
                benchmark_definition,
                candidate,
            )
        )

        if domain_result[
            "in_domain"
        ]:
            return {
                "candidate": candidate,
                "raw_draw_count": (
                    raw_draw_count
                ),
            }


def generate_domain_valid_candidates(
    benchmark_definition,
    count,
    seed,
):
    """
    Generate a deterministic collection of domain-valid layouts.
    """

    count = int(
        count
    )

    if count <= 0:
        raise ValueError(
            "count must be positive."
        )

    rng = random.Random(
        int(seed)
    )

    candidates = []
    raw_draw_count = 0

    while len(
        candidates
    ) < count:
        sample = (
            sample_domain_valid_candidate(
                benchmark_definition,
                rng,
            )
        )

        candidates.append(
            sample["candidate"]
        )

        raw_draw_count += (
            sample[
                "raw_draw_count"
            ]
        )

    return {
        "seed": int(seed),
        "requested_count": count,
        "raw_draw_count": (
            raw_draw_count
        ),
        "candidates": candidates,
    }
