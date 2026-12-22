import unittest

from thesis.optimization.vlm_search import (
    run_vlm_search,
)


class DummyProblem:
    def evaluate(
        self,
        candidate,
    ):
        return {
            "objective": candidate[
                "objective"
            ],
        }

    @staticmethod
    def objective_value(
        evaluation,
    ):
        return evaluation[
            "objective"
        ]


class FakeProposer:
    def __init__(
        self,
    ):
        self.refinement_calls = []

    def propose_initial(
        self,
        *,
        problem,
        count,
        seed,
    ):
        candidates = [
            {"name": "a", "objective": 5.0},
            {"name": "b", "objective": 2.0},
            {"name": "c", "objective": None},
        ]

        return candidates[
            :count
        ]

    def propose_refined(
        self,
        *,
        problem,
        parents,
        failed,
        generation,
        count,
        seed,
    ):
        self.refinement_calls.append(
            {
                "generation": generation,
                "parents": [
                    item[
                        "candidate"
                    ][
                        "name"
                    ]
                    for item in parents
                ],
                "failed": [
                    item[
                        "candidate"
                    ][
                        "name"
                    ]
                    for item in failed
                ],
            }
        )

        if generation == 1:
            candidates = [
                {
                    "name": "d",
                    "objective": 1.0,
                },
                {
                    "name": "e",
                    "objective": None,
                },
                {
                    "name": "f",
                    "objective": 4.0,
                },
            ]
        else:
            candidates = [
                {
                    "name": "g",
                    "objective": 3.0,
                },
            ]

        return candidates[
            :count
        ]


class TestVLMSearch(
    unittest.TestCase
):
    def test_budget_is_exact(
        self
    ):
        result = run_vlm_search(
            DummyProblem(),
            budget=7,
            seed=1,
            proposer=FakeProposer(),
            batch_size=3,
            top_k=2,
            max_failed=2,
        )

        self.assertEqual(
            len(result["records"]),
            7,
        )

    def test_global_best_is_reported(
        self
    ):
        result = run_vlm_search(
            DummyProblem(),
            budget=7,
            seed=1,
            proposer=FakeProposer(),
            batch_size=3,
            top_k=2,
            max_failed=2,
        )

        self.assertEqual(
            result["best_objective"],
            1.0,
        )

        self.assertEqual(
            result[
                "best_evaluation_index"
            ],
            4,
        )

    def test_only_previous_generation_feasible_parents_are_used(
        self
    ):
        proposer = FakeProposer()

        run_vlm_search(
            DummyProblem(),
            budget=7,
            seed=1,
            proposer=proposer,
            batch_size=3,
            top_k=2,
            max_failed=2,
        )

        first_refinement = (
            proposer.refinement_calls[
                0
            ]
        )

        self.assertEqual(
            first_refinement["parents"],
            ["b", "a"],
        )

        self.assertEqual(
            first_refinement["failed"],
            ["c"],
        )

        second_refinement = (
            proposer.refinement_calls[
                1
            ]
        )

        self.assertEqual(
            second_refinement["parents"],
            ["d", "f"],
        )

        self.assertEqual(
            second_refinement["failed"],
            ["e"],
        )

    def test_failed_candidates_are_not_parents(
        self
    ):
        proposer = FakeProposer()

        run_vlm_search(
            DummyProblem(),
            budget=6,
            seed=1,
            proposer=proposer,
            batch_size=3,
            top_k=2,
            max_failed=2,
        )

        self.assertNotIn(
            "c",
            proposer.refinement_calls[
                0
            ][
                "parents"
            ],
        )

    def test_callback_receives_every_evaluation(
        self
    ):
        callback_records = []

        run_vlm_search(
            DummyProblem(),
            budget=6,
            seed=1,
            proposer=FakeProposer(),
            batch_size=3,
            top_k=2,
            max_failed=2,
            on_evaluation=(
                callback_records.append
            ),
        )

        self.assertEqual(
            len(callback_records),
            6,
        )

    def test_invalid_budget_is_rejected(
        self
    ):
        with self.assertRaises(
            ValueError
        ):
            run_vlm_search(
                DummyProblem(),
                budget=0,
                seed=1,
                proposer=FakeProposer(),
                batch_size=3,
                top_k=2,
                max_failed=2,
            )


if __name__ == "__main__":
    unittest.main()