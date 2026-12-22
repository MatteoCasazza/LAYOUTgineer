import unittest

import numpy as np

from thesis.evaluator.industrial_kitting_sequence_validator import (
    IndustrialKittingSequenceValidator,
)

import pybullet as p

from thesis.benchmarks.industrial_kitting_layout import (
    resolve_candidate,
)
from thesis.benchmarks.industrial_kitting_pybullet import (
    connect_pybullet,
    disconnect_pybullet,
    load_industrial_kitting_scene,
    transform_to_pose,
)
from thesis.benchmarks.industrial_kitting_scene import (
    build_industrial_kitting_scene,
)
from thesis.benchmarks.industrial_kitting_task import (
    build_industrial_kitting_benchmark_definition,
)
from thesis.benchmarks.industrial_kitting_waypoints import (
    build_industrial_kitting_waypoints,
)
from thesis.kinematics.ur5e_kinematics import (
    origin_transform,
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


class TestIndustrialKittingSequenceValidator(
    unittest.TestCase
):

    def test_waypoint_uses_complete_6d_transform(self):
        validator = (
            IndustrialKittingSequenceValidator(
                gui=False,
                verbose_progress=False,
            )
        )

        transform = [
            [0.0, -1.0, 0.0, 0.25],
            [1.0, 0.0, 0.0, -0.10],
            [0.0, 0.0, 1.0, 0.85],
            [0.0, 0.0, 0.0, 1.0],
        ]

        waypoint = {
            "world_transform": transform,
        }

        result = (
            validator
            .waypoint_world_transform(
                waypoint
            )
        )

        np.testing.assert_array_equal(
            result,
            np.asarray(
                transform,
                dtype=float,
            ),
        )

    def test_invalid_waypoint_transform_is_rejected(self):
        validator = (
            IndustrialKittingSequenceValidator(
                gui=False,
                verbose_progress=False,
            )
        )

        waypoint = {
            "world_transform": [
                [1.0, 0.0],
                [0.0, 1.0],
            ],
        }

        with self.assertRaises(
            ValueError
        ):
            validator.waypoint_world_transform(
                waypoint
            )

    def test_all_twenty_seven_6d_waypoints_have_analytical_ik(self):
        benchmark = (
            build_industrial_kitting_benchmark_definition()
        )

        candidate = make_candidate()

        resolved = resolve_candidate(
            benchmark,
            candidate,
        )

        task = (
            build_industrial_kitting_waypoints(
                benchmark,
                resolved,
            )
        )

        scene = build_industrial_kitting_scene(
            benchmark,
            candidate,
        )

        client_id = connect_pybullet(
            gui=False
        )

        try:
            loaded = (
                load_industrial_kitting_scene(
                    scene
                )
            )

            robot_id = loaded[
                "robot_id"
            ]

            validator = (
                IndustrialKittingSequenceValidator(
                    gui=False,
                    verbose_progress=False,
                )
            )

            validator.reset_robot_home(
                robot_id
            )

            (
                base_position,
                base_orientation,
            ) = p.getBasePositionAndOrientation(
                robot_id
            )

            base_orientation_rpy = (
                p.getEulerFromQuaternion(
                    base_orientation
                )
            )

            t_world_base = origin_transform(
                base_position,
                base_orientation_rpy,
            )

            joint_limits = (
                validator.get_arm_joint_limits(
                    robot_id
                )
            )

            self.assertEqual(
                len(task["waypoints"]),
                27,
            )

            for waypoint in task[
                "waypoints"
            ]:
                (
                    candidates,
                    diagnostic,
                ) = (
                    validator
                    .build_analytic_waypoint_ik_candidates(
                        waypoint=waypoint,
                        t_world_base=(
                            t_world_base
                        ),
                        joint_limits=(
                            joint_limits
                        ),
                    )
                )

                self.assertTrue(
                    diagnostic[
                        "reachable"
                    ],
                    msg=(
                        f"{waypoint['name']} "
                        f"has no analytical IK "
                        f"inside joint limits: "
                        f"{diagnostic}"
                    ),
                )

                self.assertGreater(
                    len(candidates),
                    0,
                )

        finally:
            disconnect_pybullet(
                client_id
            )

    def test_all_6d_waypoints_have_collision_free_endpoint_branch(self):
        benchmark = (
            build_industrial_kitting_benchmark_definition()
        )

        candidate = make_candidate()

        resolved = resolve_candidate(
            benchmark,
            candidate,
        )

        task = build_industrial_kitting_waypoints(
            benchmark,
            resolved,
        )

        scene = build_industrial_kitting_scene(
            benchmark,
            candidate,
        )

        client_id = connect_pybullet(
            gui=False
        )

        try:
            loaded = load_industrial_kitting_scene(
                scene
            )

            robot_id = loaded[
                "robot_id"
            ]

            validator = (
                IndustrialKittingSequenceValidator(
                    gui=False,
                    verbose_progress=False,
                )
            )

            validator.reset_robot_home(
                robot_id
            )

            (
                base_position,
                base_orientation,
            ) = p.getBasePositionAndOrientation(
                robot_id
            )

            t_world_base = origin_transform(
                base_position,
                p.getEulerFromQuaternion(
                    base_orientation
                ),
            )

            joint_limits = (
                validator.get_arm_joint_limits(
                    robot_id
                )
            )

            failures = []

            for waypoint in task[
                "waypoints"
            ]:
                (
                    candidates,
                    diagnostic,
                ) = (
                    validator
                    .build_analytic_waypoint_candidates(
                        robot_id=robot_id,
                        waypoint=waypoint,
                        object_ids=loaded[
                            "object_ids"
                        ],
                        object_types=loaded[
                            "object_types"
                        ],
                        t_world_base=t_world_base,
                        joint_limits=joint_limits,
                    )
                )

                if not candidates:
                    failures.append(
                        {
                            "waypoint": waypoint[
                                "name"
                            ],
                            "diagnostic": diagnostic,
                        }
                    )

            self.assertEqual(
                failures,
                [],
                msg=(
                    "Waypoints without a "
                    "collision-free endpoint branch: "
                    f"{failures}"
                ),
            )

        finally:
            disconnect_pybullet(
                client_id
            )

    def test_industrial_tasks_can_be_adapted_to_exact_dp(self):
        benchmark = (
            build_industrial_kitting_benchmark_definition()
        )

        candidate = make_candidate()

        resolved = resolve_candidate(
            benchmark,
            candidate,
        )

        resolved_task = (
            build_industrial_kitting_waypoints(
                benchmark,
                resolved,
            )
        )

        validator = (
            IndustrialKittingSequenceValidator(
                gui=False,
                verbose_progress=False,
            )
        )

        tasks = validator.build_dp_tasks(
            resolved_task
        )

        self.assertEqual(
            len(tasks),
            3,
        )

        self.assertEqual(
            tasks[0]["cube"]["object_name"],
            "component_A",
        )

        self.assertEqual(
            tasks[1]["cube"]["object_name"],
            "component_B",
        )

        self.assertEqual(
            tasks[2]["cube"]["object_name"],
            "component_C",
        )

        self.assertEqual(
            len(
                tasks[0]["cube"][
                    "_industrial_waypoints"
                ]
            ),
            9,
        )

    def test_industrial_canonical_pose_is_exact_goal_pose(self):
        benchmark = (
            build_industrial_kitting_benchmark_definition()
        )

        candidate = make_candidate()

        resolved = resolve_candidate(
            benchmark,
            candidate,
        )

        resolved_task = (
            build_industrial_kitting_waypoints(
                benchmark,
                resolved,
            )
        )

        validator = (
            IndustrialKittingSequenceValidator(
                gui=False,
                verbose_progress=False,
            )
        )

        tasks = validator.build_dp_tasks(
            resolved_task
        )

        task = tasks[0]

        canonical = (
            validator._canonical_placed_pose(
                task["cube"],
                task["target"],
            )
        )

        expected_position, expected_orientation = (
            transform_to_pose(
                task[
                    "target"
                ][
                    "goal_object_world_transform"
                ]
            )
        )

        self.assertEqual(
            canonical["position"],
            tuple(expected_position),
        )

        self.assertEqual(
            canonical["orientation"],
            tuple(expected_orientation),
        )

    def test_nominal_candidate_completes_full_three_component_sequence(self):
        benchmark = (
            build_industrial_kitting_benchmark_definition()
        )

        candidate = make_candidate()

        validator = IndustrialKittingSequenceValidator(
            gui=False,
            verbose_progress=False,
        )

        result = validator.validate_candidate(
            benchmark,
            candidate,
        )

        self.assertTrue(
            result["motion_feasible"]
        )

        self.assertEqual(
            result["failure_reasons"],
            [],
        )

        self.assertEqual(
            result["task_count"],
            3,
        )

        self.assertEqual(
            len(result["waypoint_results"]),
            27,
        )

        self.assertEqual(
            len(result["segment_results"]),
            28,
        )

        self.assertIsNotNone(
            result["cycle_time_s"]
        )

        self.assertGreater(
            result["cycle_time_s"],
            0.0,
        )

    def test_full_sequence_ends_with_exact_component_goal_poses(self):
        benchmark = build_industrial_kitting_benchmark_definition()
        candidate = make_candidate()

        resolved = resolve_candidate(
            benchmark,
            candidate,
        )

        resolved_task = build_industrial_kitting_waypoints(
            benchmark,
            resolved,
        )

        validator = IndustrialKittingSequenceValidator(
            gui=False,
            verbose_progress=False,
        )

        result = validator.validate_candidate(
            benchmark,
            candidate,
        )

        self.assertTrue(
            result["motion_feasible"]
        )

        final_poses = result[
            "final_task_object_poses"
        ]

        for task in resolved_task["sequence"]:
            component_name = task[
                "component_name"
            ]

            expected_position, expected_orientation = (
                transform_to_pose(
                    task[
                        "goal_object_world_transform"
                    ]
                )
            )

            self.assertEqual(
                final_poses[
                    component_name
                ][
                    "position"
                ],
                tuple(
                    float(value)
                    for value in expected_position
                ),
            )

            self.assertEqual(
                final_poses[
                    component_name
                ][
                    "orientation"
                ],
                tuple(
                    float(value)
                    for value in expected_orientation
                ),
            )

if __name__ == "__main__":
    unittest.main()