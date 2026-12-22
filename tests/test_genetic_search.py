import copy
import unittest

from thesis.optimization.genetic_search import (
    run_genetic_search,
)


class DummySearchSpace:
    def __init__(
        self,
    ):
        self.crossover_calls = 0
        self.mutation_calls = 0

    def crossover(
        self,
        parent_a,
        parent_b,
        rng,
    ):
        self.crossover_calls += 1

        return {
            "x": (
                0.5
                * parent_a["x"]
                + 0.5
                * parent_b["x"]
            ),
        }

    def mutate(
        self,
        candidate,
        rng,
        *,
        mutation_probability,
        mutation_fraction,
    ):
        self.mutation_calls += 1

        child = copy.deepcopy(
            candidate
        )

        if (
            rng.random()
            < mutation_probability
        ):
            child["x"] += (
                rng.uniform(
                    -mutation_fraction,
                    mutation_fraction,
                )
            )

        return child


class DummyProblem:
    def __init__(
        self,
    ):
        self.search_space = (
            DummySearchSpace()
        )

    def sample_candidate(
        self,
        rng,
    ):
        return {
            "x": rng.random(),
        }

    def evaluate(
        self,
        candidate,
    ):
        return {
            "objective": abs(
                candidate["x"]
            ),
        }

    @staticmethod
    def objective_value(
        evaluation,
    ):
        return evaluation[
            "objective"
        ]


class AlwaysInfeasibleProblem(
    DummyProblem
):
    def evaluate(
        self,
        candidate,
    ):
        return {
            "objective": None,
        }


class TestGeneticSearch(
    unittest.TestCase
):
    def test_budget_is_exact(
        self
    ):
        result = run_genetic_search(
            DummyProblem(),
            budget=7,
            seed=1,
            population_size=3,
            tournament_size=2,
            mutation_probability=0.5,
            mutation_fraction=0.1,
        )

        self.assertEqual(
            len(result["records"]),
            7,
        )

    def test_same_seed_is_deterministic(
        self
    ):
        first = run_genetic_search(
            DummyProblem(),
            budget=8,
            seed=123,
            population_size=4,
            tournament_size=2,
            mutation_probability=0.5,
            mutation_fraction=0.1,
        )

        second = run_genetic_search(
            DummyProblem(),
            budget=8,
            seed=123,
            population_size=4,
            tournament_size=2,
            mutation_probability=0.5,
            mutation_fraction=0.1,
        )

        self.assertEqual(
            first,
            second,
        )

    def test_best_objective_is_global_minimum(
        self
    ):
        result = run_genetic_search(
            DummyProblem(),
            budget=10,
            seed=5,
            population_size=4,
            tournament_size=2,
            mutation_probability=1.0,
            mutation_fraction=0.1,
        )

        feasible_objectives = [
            record["objective"]
            for record in result[
                "records"
            ]
            if record["objective"]
            is not None
        ]

        self.assertEqual(
            result["best_objective"],
            min(
                feasible_objectives
            ),
        )

    def test_infeasible_population_has_no_best(
        self
    ):
        result = run_genetic_search(
            AlwaysInfeasibleProblem(),
            budget=6,
            seed=1,
            population_size=3,
            tournament_size=2,
            mutation_probability=0.5,
            mutation_fraction=0.1,
        )

        self.assertIsNone(
            result["best_objective"]
        )

        self.assertIsNone(
            result[
                "best_evaluation_index"
            ]
        )

    def test_variation_is_used_after_initial_population(
        self
    ):
        problem = DummyProblem()

        run_genetic_search(
            problem,
            budget=6,
            seed=1,
            population_size=3,
            tournament_size=2,
            mutation_probability=0.5,
            mutation_fraction=0.1,
        )

        self.assertGreater(
            problem.search_space.mutation_calls,
            0,
        )

        self.assertGreater(
            problem.search_space.crossover_calls,
            0,
        )

    def test_callback_receives_every_evaluation(
        self
    ):
        callback_records = []

        run_genetic_search(
            DummyProblem(),
            budget=6,
            seed=1,
            population_size=3,
            tournament_size=2,
            mutation_probability=0.5,
            mutation_fraction=0.1,
            on_evaluation=(
                callback_records.append
            ),
        )

        self.assertEqual(
            len(callback_records),
            6,
        )

    def test_population_cannot_exceed_budget(
        self
    ):
        with self.assertRaises(
            ValueError
        ):
            run_genetic_search(
                DummyProblem(),
                budget=3,
                seed=1,
                population_size=4,
                tournament_size=2,
                mutation_probability=0.5,
                mutation_fraction=0.1,
            )


if __name__ == "__main__":
    unittest.main()