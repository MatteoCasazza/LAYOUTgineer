from thesis.benchmarks.industrial_kitting.sampling import (
    generate_domain_valid_candidates,
)


def generate_domain_valid_calibration_candidates(
    benchmark_definition,
    count,
    seed,
):
    """
    Deterministic calibration population.

    Calibration uses only complete domain-valid layouts, while the
    underlying candidate-sampling implementation is shared with the
    optimization stack.
    """

    return generate_domain_valid_candidates(
        benchmark_definition,
        count=count,
        seed=seed,
    )
