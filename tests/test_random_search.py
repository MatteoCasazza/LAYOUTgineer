import unittest

from thesis.optimization.random_search import (
    run_random_search,
)


class DummyProblem:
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
        x = candidate["x"]

        return {
            "objective": x,
        }

    @staticmethod
    def objective_value(
        evaluation,
    ):
        return evaluation[
            "objective"
        ]


class DummyProblemWithFailures:
    def __init__(self):
        self.index = 0

    def sample_candidate(
        self,
        rng,
    ):
        self.index += 1

        return {
            "index": self.index,
        }

    def evaluate(
        self,
        candidate,
    ):
        index = candidate[
            "index"
        ]

        if index < 3:
            return {
                "objective": None,
            }

        return {
            "objective": float(
                10 - index
            ),
        }

    @staticmethod
    def objective_value(
        evaluation,
    ):
        return evaluation[
            "objective"
        ]


class TestRandomSearch(
    unittest.TestCase
):
    def test_budget_controls_number_of_evaluations(
        self
    ):
        result = run_random_search(
            DummyProblem(),
            budget=5,
            seed=1,
        )

        self.assertEqual(
            len(result["records"]),
            5,
        )

    def test_same_seed_is_deterministic(
        self
    ):
        first = run_random_search(
            DummyProblem(),
            budget=5,
            seed=123,
        )

        second = run_random_search(
            DummyProblem(),
            budget=5,
            seed=123,
        )

        self.assertEqual(
            first,
            second,
        )

    def test_best_objective_is_minimum(
        self
    ):
        result = run_random_search(
            DummyProblem(),
            budget=10,
            seed=5,
        )

        objectives = [
            record["objective"]
            for record in result[
                "records"
            ]
        ]

        self.assertEqual(
            result["best_objective"],
            min(objectives),
        )

    def test_infeasible_candidates_cannot_be_best(
        self
    ):
        result = run_random_search(
            DummyProblemWithFailures(),
            budget=4,
            seed=1,
        )

        self.assertIsNone(
            result["records"][0][
                "objective"
            ]
        )

        self.assertIsNone(
            result["records"][1][
                "objective"
            ]
        )

        self.assertEqual(
            result[
                "best_evaluation_index"
            ],
            4,
        )

        self.assertEqual(
            result[
                "best_objective"
            ],
            6.0,
        )

    def test_callback_receives_every_evaluation(
        self
    ):
        callback_records = []

        run_random_search(
            DummyProblem(),
            budget=4,
            seed=1,
            on_evaluation=(
                callback_records.append
            ),
        )

        self.assertEqual(
            len(callback_records),
            4,
        )

    def test_non_positive_budget_is_rejected(
        self
    ):
        with self.assertRaises(
            ValueError
        ):
            run_random_search(
                DummyProblem(),
                budget=0,
                seed=1,
            )


if __name__ == "__main__":
    unittest.main()