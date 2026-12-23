from thesis.benchmarks.industrial_kitting.evaluation import (
    evaluate_industrial_kitting_candidate,
)
from thesis.benchmarks.industrial_kitting.sampling import (
    sample_candidate_in_table_bounds,
    sample_domain_valid_candidate,
)
from thesis.benchmarks.industrial_kitting.tasks import (
    build_industrial_kitting_benchmark_definition,
)
from thesis.benchmarks.industrial_kitting.search_space import (
    IndustrialKittingSearchSpace,
)


class IndustrialKittingProblem:
    """
    Common optimization interface for the industrial-kitting benchmark.

    Optimizers decide HOW candidates are generated or modified.
    This class defines WHAT problem is being evaluated.
    """

    def __init__(
        self,
        *,
        gui=False,
        verbose_progress=False,
        debug_collisions=False,
    ):
        self.benchmark_definition = (
            build_industrial_kitting_benchmark_definition()
        )

        self.search_space = IndustrialKittingSearchSpace(
            self.benchmark_definition
        )

        self.gui = bool(
            gui
        )

        self.verbose_progress = bool(
            verbose_progress
        )

        self.debug_collisions = bool(
            debug_collisions
        )

    def sample_candidate(
        self,
        rng,
    ):
        return self.search_space.sample(
            rng
        )

    def sample_domain_valid_candidate(
        self,
        rng,
    ):
        """
        Optional rejection-sampling helper for protocols that explicitly
        require a domain-valid starting population.
        """

        return sample_domain_valid_candidate(
            self.benchmark_definition,
            rng,
        )[
            "candidate"
        ]

    def evaluate(
        self,
        candidate,
    ):
        return evaluate_industrial_kitting_candidate(
            self.benchmark_definition,
            candidate,
            gui=self.gui,
            verbose_progress=(
                self.verbose_progress
            ),
            debug_collisions=(
                self.debug_collisions
            ),
        )

    @staticmethod
    def objective_value(
        evaluation,
    ):
        """
        Lower is better.

        Infeasible candidates have no objective.
        """

        return evaluation.get(
            "objective"
        )
