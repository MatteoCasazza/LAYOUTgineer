import unittest

from thesis.proposers.industrial_kitting_vlm_proposer import (
    IndustrialKittingGenerationResponse,
    IndustrialKittingVLMProposer,
)


def make_response(
    count,
    *,
    x_offset=0.0,
):
    candidates = []

    for index in range(
        count
    ):
        candidates.append(
            {
                "candidate_name": (
                    f"candidate_{index}"
                ),
                "robot": {
                    "x": (
                        -0.3
                        + x_offset
                        + index * 0.01
                    ),
                    "y": -0.25,
                    "yaw": 0.0,
                },
                "station_A": {
                    "x": -0.35,
                    "y": 0.05,
                    "yaw": 0.0,
                },
                "station_B": {
                    "x": 0.0,
                    "y": 0.05,
                    "yaw": 0.0,
                },
                "station_C": {
                    "x": 0.35,
                    "y": 0.05,
                    "yaw": 0.0,
                },
                "tray": {
                    "x": 0.0,
                    "y": 0.28,
                    "yaw": 0.0,
                },
                "proposal_rationale": (
                    "test proposal"
                ),
            }
        )

    return {
        "optimization_analysis": (
            "test analysis"
        ),
        "candidates": candidates,
    }


class FakeGenerator:
    def __init__(
        self,
        response,
    ):
        self.response = response
        self.calls = []

    def generate(
        self,
        *,
        prompt,
        response_schema,
        seed,
    ):
        self.calls.append(
            {
                "prompt": prompt,
                "response_schema": (
                    response_schema
                ),
                "seed": seed,
            }
        )

        return self.response


class TestIndustrialKittingVLMProposer(
    unittest.TestCase
):
    def test_initial_generation_returns_15d_candidates(
        self
    ):
        generator = FakeGenerator(
            make_response(2)
        )

        proposer = (
            IndustrialKittingVLMProposer(
                generator=generator,
                mode="baseline",
            )
        )

        batch = proposer.propose_initial(
            problem=None,
            count=2,
            seed=123,
        )

        proposals = batch[
            "candidates"
        ]

        candidates = [
            item["candidate"]
            for item in proposals
        ]

        self.assertEqual(
            len(candidates),
            2,
        )

        self.assertEqual(
            set(
                candidates[0].keys()
            ),
            {
                "robot",
                "station_A",
                "station_B",
                "station_C",
                "tray",
            },
        )

        for resource in (
            candidates[0].values()
        ):
            self.assertEqual(
                set(resource.keys()),
                {
                    "x",
                    "y",
                    "yaw",
                },
            )

    def test_structured_schema_is_requested(
        self
    ):
        generator = FakeGenerator(
            make_response(1)
        )

        proposer = (
            IndustrialKittingVLMProposer(
                generator=generator,
            )
        )

        proposer.propose_initial(
            problem=None,
            count=1,
            seed=7,
        )

        self.assertIs(
            generator.calls[0][
                "response_schema"
            ],
            IndustrialKittingGenerationResponse,
        )

        self.assertEqual(
            generator.calls[0][
                "seed"
            ],
            7,
        )

    def test_refinement_contains_parent_and_failure_feedback(
        self
    ):
        generator = FakeGenerator(
            make_response(1)
        )

        proposer = (
            IndustrialKittingVLMProposer(
                generator=generator,
            )
        )

        parents = [
            {
                "candidate": {
                    "robot": {
                        "x": 0.1,
                        "y": 0.2,
                        "yaw": 0.3,
                    },
                },
                "candidate_metadata": {
                    "candidate_name": (
                        "parent_1"
                    ),
                },
                "evaluation": {
                    "cycle_time_s": 25.0,
                    "workcell_area_m2": 0.5,
                    "T_hat": 0.1,
                    "A_hat": 0.2,
                },
                "objective": 0.15,
            },
        ]

        failed = [
            {
                "candidate": {
                    "robot": {
                        "x": 0.4,
                        "y": 0.3,
                        "yaw": 0.2,
                    },
                },
                "candidate_metadata": {
                    "candidate_name": (
                        "failed_1"
                    ),
                },
                "evaluation": {
                    "in_domain": True,
                    "motion_feasible": False,
                    "failure_reasons": [
                        "no IK branch",
                    ],
                },
                "objective": None,
            },
        ]

        proposer.propose_refined(
            problem=None,
            parents=parents,
            failed=failed,
            generation=1,
            count=1,
            seed=5,
        )

        prompt = generator.calls[
            0
        ][
            "prompt"
        ]

        self.assertIn(
            '"objective": 0.15',
            prompt,
        )

        self.assertIn(
            "no IK branch",
            prompt,
        )

        self.assertIn(
            "negative examples only",
            prompt,
        )

        self.assertIn(
            "parent_1",
            prompt,
        )

        self.assertIn(
            "failed_1",
            prompt,
        )

    def test_rcp_mode_adds_capability_profile(
        self
    ):
        generator = FakeGenerator(
            make_response(1)
        )

        proposer = (
            IndustrialKittingVLMProposer(
                generator=generator,
                mode="rcp",
                robot_capability_profile=(
                    "TEST ROBOT CAPABILITY PROFILE"
                ),
            )
        )

        proposer.propose_initial(
            problem=None,
            count=1,
            seed=1,
        )

        prompt = generator.calls[
            0
        ][
            "prompt"
        ]

        self.assertIn(
            "TEST ROBOT CAPABILITY PROFILE",
            prompt,
        )

    def test_rcp_requires_profile(
        self
    ):
        with self.assertRaises(
            ValueError
        ):
            IndustrialKittingVLMProposer(
                generator=FakeGenerator(
                    make_response(1)
                ),
                mode="rcp",
            )

    def test_proposals_are_not_repaired_or_clamped(
        self
    ):
        response = make_response(
            1,
            x_offset=10.0,
        )

        generator = FakeGenerator(
            response
        )

        proposer = (
            IndustrialKittingVLMProposer(
                generator=generator,
            )
        )

        batch = proposer.propose_initial(
            problem=None,
            count=1,
            seed=1,
        )

        candidate = batch[
            "candidates"
        ][0][
            "candidate"
        ]

        self.assertGreater(
            candidate[
                "robot"
            ][
                "x"
            ],
            1.0,
        )

    def test_metadata_is_preserved(
        self
    ):
        generator = FakeGenerator(
            make_response(1)
        )

        proposer = (
            IndustrialKittingVLMProposer(
                generator=generator,
            )
        )

        batch = proposer.propose_initial(
            problem=None,
            count=1,
            seed=1,
        )

        metadata = batch[
            "candidates"
        ][0][
            "metadata"
        ]

        self.assertEqual(
            metadata[
                "candidate_name"
            ],
            "candidate_0",
        )

        self.assertEqual(
            metadata[
                "proposal_rationale"
            ],
            "test proposal",
        )

        self.assertEqual(
            batch[
                "generation_metadata"
            ][
                "optimization_analysis"
            ],
            "test analysis",
        )

    def test_wrong_candidate_count_is_rejected(
        self
    ):
        generator = FakeGenerator(
            make_response(1)
        )

        proposer = (
            IndustrialKittingVLMProposer(
                generator=generator,
            )
        )

        with self.assertRaises(
            RuntimeError
        ):
            proposer.propose_initial(
                problem=None,
                count=2,
                seed=1,
            )


if __name__ == "__main__":
    unittest.main()