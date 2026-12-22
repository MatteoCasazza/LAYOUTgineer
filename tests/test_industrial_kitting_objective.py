import unittest

from thesis.benchmarks.industrial_kitting_objective import (
    compute_industrial_kitting_objective,
    normalize_reference_value,
)


REFERENCES = {
    "T_ref_min_s": 10.0,
    "T_ref_max_s": 20.0,
    "A_ref_min_m2": 2.0,
    "A_ref_max_m2": 4.0,
}


class TestIndustrialKittingObjective(
    unittest.TestCase
):
    def test_reference_min_normalizes_to_zero(self):
        self.assertEqual(
            normalize_reference_value(
                10.0,
                10.0,
                20.0,
            ),
            0.0,
        )

    def test_reference_max_normalizes_to_one(self):
        self.assertEqual(
            normalize_reference_value(
                20.0,
                10.0,
                20.0,
            ),
            1.0,
        )

    def test_normalization_is_not_clamped(self):
        self.assertEqual(
            normalize_reference_value(
                5.0,
                10.0,
                20.0,
            ),
            -0.5,
        )

        self.assertEqual(
            normalize_reference_value(
                25.0,
                10.0,
                20.0,
            ),
            1.5,
        )

    def test_weighted_objective(self):
        result = (
            compute_industrial_kitting_objective(
                motion_feasible=True,
                cycle_time_s=15.0,
                workcell_area_m2=3.0,
                references=REFERENCES,
            )
        )

        self.assertEqual(
            result["T_hat"],
            0.5,
        )
        self.assertEqual(
            result["A_hat"],
            0.5,
        )
        self.assertEqual(
            result["objective"],
            0.5,
        )

    def test_objective_can_be_negative(self):
        result = (
            compute_industrial_kitting_objective(
                motion_feasible=True,
                cycle_time_s=5.0,
                workcell_area_m2=1.0,
                references=REFERENCES,
            )
        )

        self.assertEqual(
            result["T_hat"],
            -0.5,
        )
        self.assertEqual(
            result["A_hat"],
            -0.5,
        )
        self.assertEqual(
            result["objective"],
            -0.5,
        )

    def test_objective_can_exceed_one(self):
        result = (
            compute_industrial_kitting_objective(
                motion_feasible=True,
                cycle_time_s=25.0,
                workcell_area_m2=5.0,
                references=REFERENCES,
            )
        )

        self.assertEqual(
            result["T_hat"],
            1.5,
        )
        self.assertEqual(
            result["A_hat"],
            1.5,
        )
        self.assertEqual(
            result["objective"],
            1.5,
        )

    def test_infeasible_candidate_has_no_objective(self):
        result = (
            compute_industrial_kitting_objective(
                motion_feasible=False,
                cycle_time_s=None,
                workcell_area_m2=3.0,
                references=REFERENCES,
            )
        )

        self.assertIsNone(
            result["objective"]
        )
        self.assertIsNone(
            result["T_hat"]
        )
        self.assertIsNone(
            result["A_hat"]
        )

    def test_degenerate_reference_range_is_rejected(self):
        with self.assertRaises(
            ValueError
        ):
            normalize_reference_value(
                10.0,
                10.0,
                10.0,
            )


if __name__ == "__main__":
    unittest.main()