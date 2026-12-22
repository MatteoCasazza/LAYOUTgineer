import unittest

import pybullet as p

from thesis.benchmarks.industrial_kitting_pybullet import (
    connect_pybullet,
    disconnect_pybullet,
    load_industrial_kitting_scene,
)
from thesis.benchmarks.industrial_kitting_scene import (
    build_industrial_kitting_scene,
)
from thesis.benchmarks.industrial_kitting_task import (
    build_industrial_kitting_benchmark_definition,
)


def make_candidate():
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


class TestIndustrialKittingPyBullet(
    unittest.TestCase
):

    def setUp(self):
        self.client_id = connect_pybullet(
            gui=False
        )

        benchmark = (
            build_industrial_kitting_benchmark_definition()
        )

        self.scene = build_industrial_kitting_scene(
            benchmark,
            make_candidate(),
        )

    def tearDown(self):
        disconnect_pybullet(
            self.client_id
        )

    def test_complete_scene_loads(self):
        loaded = (
            load_industrial_kitting_scene(
                self.scene
            )
        )

        self.assertGreaterEqual(
            loaded["robot_id"],
            0,
        )

        self.assertEqual(
            set(
                loaded[
                    "object_ids"
                ].keys()
            ),
            {
                "table",
                "station_A",
                "station_B",
                "station_C",
                "tray",
                "component_A",
                "component_B",
                "component_C",
            },
        )

    def test_scene_contains_nine_bodies(self):
        load_industrial_kitting_scene(
            self.scene
        )

        self.assertEqual(
            p.getNumBodies(),
            9,
        )

    def test_station_position_matches_resolved_scene(self):
        loaded = (
            load_industrial_kitting_scene(
                self.scene
            )
        )

        station_id = loaded[
            "object_ids"
        ][
            "station_A"
        ]

        actual_position = (
            p.getBasePositionAndOrientation(
                station_id
            )[0]
        )

        station = next(
            obj
            for obj in self.scene[
                "physical_objects"
            ]
            if obj["name"] == "station_A"
        )

        expected_position = tuple(
            row[3]
            for row in station[
                "world_transform"
            ][:3]
        )

        self.assertEqual(
            actual_position,
            expected_position,
        )

    def test_components_are_cylinders(self):
        loaded = (
            load_industrial_kitting_scene(
                self.scene
            )
        )

        for component_name in (
            "component_A",
            "component_B",
            "component_C",
        ):
            body_id = loaded[
                "object_ids"
            ][component_name]

            collision_data = (
                p.getCollisionShapeData(
                    body_id,
                    -1,
                )
            )

            self.assertTrue(
                collision_data
            )

            self.assertEqual(
                collision_data[0][2],
                p.GEOM_CYLINDER,
            )

    def test_robot_base_matches_candidate(self):
        loaded = (
            load_industrial_kitting_scene(
                self.scene
            )
        )

        position = (
            p.getBasePositionAndOrientation(
                loaded["robot_id"]
            )[0]
        )

        self.assertEqual(
            position,
            (
                0.0,
                -0.25,
                0.75,
            ),
        )


if __name__ == "__main__":
    unittest.main()