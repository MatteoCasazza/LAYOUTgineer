import copy

from thesis.benchmarks.industrial_kitting.domain import (
    YAW_MAX_RAD,
    YAW_MIN_RAD,
)
from thesis.benchmarks.industrial_kitting.candidate import (
    OPTIMIZED_RESOURCES,
)
from thesis.benchmarks.industrial_kitting.sampling import (
    resource_center_bounds_for_yaw,
    sample_candidate_in_table_bounds,
)


def wrap_yaw(yaw):
    """
    Map yaw exactly into the half-open domain
    [YAW_MIN_RAD, YAW_MAX_RAD).

    No tolerance or rounding is introduced.
    """

    period = (
        YAW_MAX_RAD
        - YAW_MIN_RAD
    )

    return (
        (
            float(yaw)
            - YAW_MIN_RAD
        )
        % period
        + YAW_MIN_RAD
    )


def circular_yaw_blend(
    yaw_a,
    yaw_b,
    alpha,
):
    """
    Interpolate on the shortest periodic yaw arc.
    """

    period = (
        YAW_MAX_RAD
        - YAW_MIN_RAD
    )

    delta = (
        (
            float(yaw_b)
            - float(yaw_a)
            + period / 2.0
        )
        % period
        - period / 2.0
    )

    blended = (
        float(yaw_a)
        + (1.0 - float(alpha))
        * delta
    )

    return wrap_yaw(
        blended
    )


class IndustrialKittingSearchSpace:
    """
    Search-space operations for the 15D industrial-kitting layout.

    Candidate structure:
        5 optimized resources
        × (x, y, yaw)

    This class contains representation-specific variation operations.
    It does not evaluate feasibility, motion, or objective value.
    """

    def __init__(
        self,
        benchmark_definition,
    ):
        self.benchmark_definition = (
            benchmark_definition
        )

    def sample(
        self,
        rng,
    ):
        return sample_candidate_in_table_bounds(
            self.benchmark_definition,
            rng,
        )

    def crossover(
        self,
        parent_a,
        parent_b,
        rng,
    ):
        """
        Arithmetic crossover.

        One independently sampled alpha is used for each resource.
        x/y are blended linearly and yaw follows the shortest
        periodic arc.
        """

        child = {}

        for resource_name in (
            OPTIMIZED_RESOURCES
        ):
            a = parent_a[
                resource_name
            ]

            b = parent_b[
                resource_name
            ]

            if a == b:
                child[
                    resource_name
                ] = copy.deepcopy(
                    a
                )
                continue

            alpha = rng.random()

            x = (
                alpha
                * float(a["x"])
                + (1.0 - alpha)
                * float(b["x"])
            )

            y = (
                alpha
                * float(a["y"])
                + (1.0 - alpha)
                * float(b["y"])
            )

            yaw = circular_yaw_blend(
                a["yaw"],
                b["yaw"],
                alpha,
            )

            child[
                resource_name
            ] = {
                "x": float(x),
                "y": float(y),
                "yaw": float(yaw),
            }

        return child

    def mutate(
        self,
        candidate,
        rng,
        *,
        mutation_probability,
        mutation_fraction,
    ):
        """
        Independently mutate each optimized resource.

        Mutation spans are fractions of the exact coordinate domains.
        After mutation, each individual footprint is kept on the table.

        Inter-resource overlap is NOT repaired. Complete domain validity
        remains the responsibility of the benchmark evaluator.
        """

        mutation_probability = float(
            mutation_probability
        )

        mutation_fraction = float(
            mutation_fraction
        )

        if not (
            0.0
            <= mutation_probability
            <= 1.0
        ):
            raise ValueError(
                "mutation_probability must be in [0, 1]."
            )

        if mutation_fraction < 0.0:
            raise ValueError(
                "mutation_fraction must be non-negative."
            )

        child = copy.deepcopy(
            candidate
        )

        yaw_span = (
            YAW_MAX_RAD
            - YAW_MIN_RAD
        )

        for resource_name in (
            OPTIMIZED_RESOURCES
        ):
            if (
                rng.random()
                >= mutation_probability
            ):
                continue

            pose = child[
                resource_name
            ]

            yaw = wrap_yaw(
                float(pose["yaw"])
                + rng.uniform(
                    -mutation_fraction
                    * yaw_span,
                    mutation_fraction
                    * yaw_span,
                )
            )

            (
                x_min,
                x_max,
                y_min,
                y_max,
            ) = resource_center_bounds_for_yaw(
                self.benchmark_definition,
                resource_name,
                yaw,
            )

            x_span = (
                x_max
                - x_min
            )

            y_span = (
                y_max
                - y_min
            )

            x = (
                float(pose["x"])
                + rng.uniform(
                    -mutation_fraction
                    * x_span,
                    mutation_fraction
                    * x_span,
                )
            )

            y = (
                float(pose["y"])
                + rng.uniform(
                    -mutation_fraction
                    * y_span,
                    mutation_fraction
                    * y_span,
                )
            )

            x = min(
                x_max,
                max(
                    x_min,
                    x,
                ),
            )

            y = min(
                y_max,
                max(
                    y_min,
                    y,
                ),
            )

            child[
                resource_name
            ] = {
                "x": float(x),
                "y": float(y),
                "yaw": float(yaw),
            }

        return child
