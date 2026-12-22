import math
import unittest

from thesis.benchmarks.industrial_kitting_domain import (
    validate_layout_domain,
    yaw_in_domain,
)
from thesis.benchmarks.industrial_kitting_task import (
    build_industrial_kitting_benchmark_definition,
)


def make_valid_candidate():
    return {
        "robot": {
            "x": 0.0,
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
    }


class TestIndustrialKittingDomain(
    unittest.TestCase
):

    def test_valid_candidate_is_in_domain(self):
        benchmark = (
            build_industrial_kitting_benchmark_definition()
        )

        result = validate_layout_domain(
            benchmark,
            make_valid_candidate(),
        )

        self.assertTrue(
            result["in_domain"]
        )

        self.assertEqual(
            result["failure_reasons"],
            [],
        )

    def test_positive_pi_yaw_is_outside_domain(self):
        benchmark = (
            build_industrial_kitting_benchmark_definition()
        )

        candidate = make_valid_candidate()

        candidate[
            "station_A"
        ][
            "yaw"
        ] = math.pi

        result = validate_layout_domain(
            benchmark,
            candidate,
        )

        self.assertFalse(
            result["in_domain"]
        )

        self.assertIn(
            "station_A yaw outside domain",
            result["failure_reasons"],
        )

    def test_negative_pi_yaw_is_inside_yaw_domain(self):
        self.assertTrue(
            yaw_in_domain(
                -math.pi
            )
        )

    def test_station_outside_table_is_invalid(self):
        benchmark = (
            build_industrial_kitting_benchmark_definition()
        )

        candidate = make_valid_candidate()

        candidate[
            "station_A"
        ][
            "x"
        ] = 0.58

        result = validate_layout_domain(
            benchmark,
            candidate,
        )

        self.assertFalse(
            result["in_domain"]
        )

        self.assertIn(
            "station_A footprint outside table",
            result["failure_reasons"],
        )

    def test_station_station_overlap_is_invalid(self):
        benchmark = (
            build_industrial_kitting_benchmark_definition()
        )

        candidate = make_valid_candidate()

        candidate[
            "station_B"
        ] = dict(
            candidate[
                "station_A"
            ]
        )

        result = validate_layout_domain(
            benchmark,
            candidate,
        )

        self.assertFalse(
            result["in_domain"]
        )

        self.assertIn(
            "station_A overlaps station_B",
            result["failure_reasons"],
        )

    def test_robot_station_overlap_is_invalid(self):
        benchmark = (
            build_industrial_kitting_benchmark_definition()
        )

        candidate = make_valid_candidate()

        candidate[
            "station_B"
        ][
            "x"
        ] = candidate[
            "robot"
        ][
            "x"
        ]

        candidate[
            "station_B"
        ][
            "y"
        ] = candidate[
            "robot"
        ][
            "y"
        ]

        result = validate_layout_domain(
            benchmark,
            candidate,
        )

        self.assertFalse(
            result["in_domain"]
        )

        self.assertIn(
            "robot overlaps station_B",
            result["failure_reasons"],
        )

    def test_rotated_tray_inside_table_is_valid(self):
        benchmark = (
            build_industrial_kitting_benchmark_definition()
        )

        candidate = make_valid_candidate()

        candidate["station_A"]["y"] = -0.05
        candidate["station_B"]["y"] = -0.05
        candidate["station_C"]["y"] = -0.05

        candidate["tray"]["y"] = 0.24
        candidate["tray"]["yaw"] = math.pi / 2.0

        result = validate_layout_domain(
            benchmark,
            candidate,
        )

        self.assertTrue(
            result["in_domain"],
            msg=result["failure_reasons"],
        )


if __name__ == "__main__":
    unittest.main()