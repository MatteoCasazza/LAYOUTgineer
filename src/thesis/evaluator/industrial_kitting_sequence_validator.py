import numpy as np

from thesis.configs.robot_config import (
    UR5E_HANDE_KITTING_CONFIG,
)
from thesis.evaluator.multi_pick_place_sequence_validator import (
    MultiPickPlaceSequenceValidator,
)
from thesis.kinematics.ur5e_analytic_ik import (
    expand_solution_with_joint_limits,
    solve_tcp_ik,
)

import pybullet as p

from thesis.benchmarks.industrial_kitting_layout import (
    resolve_candidate,
)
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
from thesis.benchmarks.industrial_kitting_waypoints import (
    build_industrial_kitting_waypoints,
)
from thesis.kinematics.ur5e_kinematics import (
    origin_transform,
)
from copy import deepcopy

from thesis.benchmarks.industrial_kitting_pybullet import (
    transform_to_pose,
)


class IndustrialKittingSequenceValidator(
    MultiPickPlaceSequenceValidator
):
    """
    Industrial-kitting validator.

    This class intentionally starts from the frozen multi-object
    validator mechanics, but task waypoints carry their complete
    6D TCP world pose instead of using one global TCP orientation.
    """

    def __init__(
        self,
        *args,
        robot_config=None,
        **kwargs,
    ):
        super().__init__(
            *args,
            robot_config=(
                robot_config
                or UR5E_HANDE_KITTING_CONFIG
            ),
            **kwargs,
        )

        # Set only while one exact industrial task is advanced.
        # The parent DP release hook does not receive the task target, so the
        # active exact goal transform is carried explicitly by this subclass.
        self._active_release_goal_object_world_transform = None

    def apply_gripper_state(
        self,
        robot_id,
        state,
    ):
        """
        Apply an industrial-kitting Hand-E state.

        Symbolic ``open`` and ``closed`` keep the inherited semantics.
        A numeric state is the exact prismatic position of EACH Hand-E
        finger. Therefore the modeled nominal jaw opening is ``2 * state``.

        The generic symbolic ``grasp`` state is deliberately rejected so
        that this benchmark cannot silently fall back to the historical
        fixed 0.020 m grasp position.
        """

        if state == "open":
            self.reset_gripper_open(
                robot_id
            )
            p.performCollisionDetection()
            return

        if state == "closed":
            self.reset_gripper_closed(
                robot_id
            )
            p.performCollisionDetection()
            return

        if state == "grasp":
            raise ValueError(
                "Industrial kitting requires an explicit "
                "per-object Hand-E joint position; the generic "
                "'grasp' state is not allowed."
            )

        if isinstance(
            state,
            (int, float, np.integer, np.floating),
        ):
            joint_position = float(
                state
            )

            if (
                joint_position < 0.0
                or joint_position > 0.025
            ):
                raise ValueError(
                    "Hand-E per-finger joint position must be "
                    "within [0.0, 0.025] m."
                )

            joint_indices = (
                self.robot_config
                .gripper_joint_indices
            )

            if not joint_indices:
                raise RuntimeError(
                    "Industrial kitting robot config has no "
                    "gripper joint indices."
                )

            for joint_index in joint_indices:
                p.resetJointState(
                    robot_id,
                    joint_index,
                    joint_position,
                    targetVelocity=0.0,
                )

            p.performCollisionDetection()
            return

        raise ValueError(
            f"Unsupported industrial gripper state {state!r}."
        )

    @staticmethod
    def waypoint_world_transform(
        waypoint,
    ):
        transform = np.asarray(
            waypoint[
                "world_transform"
            ],
            dtype=float,
        )

        if transform.shape != (4, 4):
            raise ValueError(
                "Waypoint world_transform must "
                "be a 4x4 homogeneous transform."
            )

        return transform

    def build_analytic_waypoint_ik_candidates(
        self,
        waypoint,
        t_world_base,
        joint_limits,
    ):
        """
        Solve one complete 6D industrial waypoint using the analytical
        UR5e IK, without collision filtering or motion validation.

        This is intentionally an IK-only building block used to verify
        the real-case task geometry before integrating the full DP.
        """

        t_world_tcp = (
            self.waypoint_world_transform(
                waypoint
            )
        )

        t_base_tcp = (
            np.linalg.inv(
                t_world_base
            )
            @ t_world_tcp
        )

        solutions = solve_tcp_ik(
            t_base_tcp,
            q6_des=(
                self.robot_config
                .home_joints[5]
            ),
        )

        candidates = []
        limit_valid_count = 0

        for (
            branch_index,
            solution,
        ) in enumerate(
            solutions,
            start=1,
        ):
            representations = (
                expand_solution_with_joint_limits(
                    solution,
                    joint_limits,
                )
            )

            if not representations:
                continue

            limit_valid_count += 1

            representative = (
                self.closest_equivalent_configuration(
                    solution,
                    self.robot_config.home_joints,
                    joint_limits,
                )
            )

            if representative is None:
                continue

            candidates.append(
                {
                    "name": waypoint["name"],
                    "local_name": waypoint.get(
                        "local_name"
                    ),
                    "task_index": waypoint.get(
                        "task_index"
                    ),
                    "world_transform": waypoint[
                        "world_transform"
                    ],
                    "position": waypoint[
                        "position"
                    ],
                    "gripper": waypoint.get(
                        "gripper"
                    ),
                    "gripper_mode": waypoint.get(
                        "gripper_mode"
                    ),
                    "gripper_command": waypoint.get(
                        "gripper_command"
                    ),
                    "allowed_objects": waypoint.get(
                        "allowed_objects",
                        [],
                    ),
                    "joint_solution": list(
                        representative
                    ),
                    "branch_index": (
                        branch_index
                    ),
                }
            )

        return (
            candidates,
            {
                "analytical_solution_count": (
                    len(solutions)
                ),
                "limit_valid_branch_count": (
                    limit_valid_count
                ),
                "candidate_count": (
                    len(candidates)
                ),
                "reachable": (
                    len(candidates) > 0
                ),
            },
        )

    def build_analytic_waypoint_candidates(
        self,
        robot_id,
        waypoint,
        object_ids,
        object_types,
        t_world_base,
        joint_limits,
    ):
        """
        Enumerate analytical UR5e IK branches using the complete
        task-specific 6D waypoint pose.

        Unlike WaypointMotionValidator, no global
        robot_config.target_orientation_rpy is used here.
        """

        t_world_tcp = (
            self.waypoint_world_transform(
                waypoint
            )
        )

        t_base_tcp = (
            np.linalg.inv(
                t_world_base
            )
            @ t_world_tcp
        )

        solutions = solve_tcp_ik(
            t_base_tcp,
            q6_des=(
                self.robot_config
                .home_joints[5]
            ),
        )

        candidates = []
        limit_valid_count = 0

        representative_joint_solution = None
        representative_ik_error = None

        collision_labels = []
        collision_details = []

        for (
            branch_index,
            solution,
        ) in enumerate(
            solutions,
            start=1,
        ):
            representations = (
                expand_solution_with_joint_limits(
                    solution,
                    joint_limits,
                )
            )

            if not representations:
                continue

            limit_valid_count += 1

            representative = (
                self.closest_equivalent_configuration(
                    solution,
                    self.robot_config.home_joints,
                    joint_limits,
                )
            )

            if representative is None:
                continue

            ik_result = (
                self.evaluate_arm_configuration(
                    robot_id=robot_id,
                    target_pos=waypoint[
                        "position"
                    ],
                    joint_solution=(
                        representative
                    ),
                )
            )

            if (
                representative_joint_solution
                is None
            ):
                representative_joint_solution = list(
                    representative
                )

                representative_ik_error = (
                    ik_result[
                        "ik_error"
                    ]
                )

            self.apply_gripper_state(
                robot_id,
                waypoint[
                    "gripper"
                ],
            )

            collision_result = (
                self.check_collision(
                    robot_id,
                    object_ids,
                    object_types,
                    allowed_objects=(
                        waypoint.get(
                            "allowed_objects",
                            [],
                        )
                    ),
                    debug_context=(
                        "industrial_6d_candidate "
                        f"waypoint="
                        f"{waypoint['name']} "
                        f"branch="
                        f"{branch_index}"
                    ),
                    collision_detection_is_current=True,
                )
            )

            if not collision_result[
                "collision_free"
            ]:
                for collision in (
                    collision_result.get(
                        "collisions",
                        [],
                    )
                ):
                    if (
                        collision
                        not in collision_labels
                    ):
                        collision_labels.append(
                            collision
                        )

                collision_details.extend(
                    collision_result.get(
                        "collision_details",
                        [],
                    )
                )

                continue

            candidates.append(
                {
                    "name": waypoint[
                        "name"
                    ],
                    "local_name": (
                        waypoint.get(
                            "local_name"
                        )
                    ),
                    "task_index": (
                        waypoint.get(
                            "task_index"
                        )
                    ),
                    "component": (
                        waypoint.get(
                            "component"
                        )
                    ),
                    "destination_slot": (
                        waypoint.get(
                            "destination_slot"
                        )
                    ),
                    "world_transform": (
                        waypoint[
                            "world_transform"
                        ]
                    ),
                    "position": waypoint[
                        "position"
                    ],
                    "gripper": waypoint[
                        "gripper"
                    ],
                    "gripper_mode": waypoint.get(
                        "gripper_mode"
                    ),
                    "gripper_command": (
                        waypoint.get(
                            "gripper_command"
                        )
                    ),
                    "allowed_objects": (
                        waypoint.get(
                            "allowed_objects",
                            [],
                        )
                    ),
                    "joint_solution": list(
                        representative
                    ),
                    "branch_index": (
                        branch_index
                    ),
                    "ik_error": (
                        ik_result[
                            "ik_error"
                        ]
                    ),
                }
            )

        diagnostic = {
            "analytical_solution_count": (
                len(solutions)
            ),
            "limit_valid_branch_count": (
                limit_valid_count
            ),
            "collision_free_branch_count": (
                len(candidates)
            ),
            "reachable": (
                limit_valid_count > 0
            ),
            "representative_joint_solution": (
                representative_joint_solution
            ),
            "representative_ik_error": (
                representative_ik_error
            ),
            "collisions": (
                collision_labels
            ),
            "collision_details": (
                collision_details
            ),
        }

        return (
            candidates,
            diagnostic,
        )

    def build_dp_tasks(
        self,
        resolved_task,
    ):
        """
        Adapt the industrial task representation to the task interface
        expected by the frozen exact multi-task DP.

        No geometry or task semantics are changed.
        """

        tasks = []

        for task in resolved_task[
            "sequence"
        ]:
            if "waypoints" not in task:
                raise ValueError(
                    "Industrial task has no resolved waypoints."
                )

            tasks.append(
                {
                    "task_index": int(
                        task["task_index"]
                    ),
                    "cube": {
                        "object_name": task[
                            "component_name"
                        ],
                        "_industrial_waypoints": deepcopy(
                            task["waypoints"]
                        ),
                    },
                    "target": {
                        "goal_object_world_transform": deepcopy(
                            task[
                                "goal_object_world_transform"
                            ]
                        ),
                    },
                }
            )

        return tasks

    def _decorate_task_waypoints(
        self,
        task_index,
        cube,
        target,
    ):
        """
        Return the already resolved industrial 6D waypoints.

        The parent DP calls this method expecting the old cube/target
        representation. For the industrial case the waypoint geometry
        has already been resolved deterministically.
        """

        waypoints = deepcopy(
            cube[
                "_industrial_waypoints"
            ]
        )

        for waypoint in waypoints:
            if (
                int(
                    waypoint[
                        "task_index"
                    ]
                )
                != int(task_index)
            ):
                raise ValueError(
                    "Waypoint task_index does not match DP task."
                )

        return waypoints

    def _advance_one_task(
        self,
        robot_id,
        task,
        incoming_states,
        object_ids,
        object_types,
        t_world_base,
        joint_limits,
    ):
        """
        Advance one industrial task with the inherited exact DP while making
        the task's exact goal-object pose available to the release hook.

        This does not change candidate enumeration, DP state identity, motion
        validation, cycle-time evaluation, or exact-state merging.
        """

        goal_transform = deepcopy(
            task["target"][
                "goal_object_world_transform"
            ]
        )

        if (
            self._active_release_goal_object_world_transform
            is not None
        ):
            raise RuntimeError(
                "Nested industrial task release context is not supported."
            )

        self._active_release_goal_object_world_transform = (
            goal_transform
        )

        try:
            states, failure_reasons = super()._advance_one_task(
                robot_id=robot_id,
                task=task,
                incoming_states=incoming_states,
                object_ids=object_ids,
                object_types=object_types,
                t_world_base=t_world_base,
                joint_limits=joint_limits,
            )

            # Preserve the inherited result contract but explicitly record
            # that the legacy ``settled_task_object_pose`` field now contains
            # the deterministic exact release pose rather than a gravity-
            # settled pose.
            for state in states:
                for segment in state.get(
                    "segments",
                    [],
                ):
                    if (
                        "settled_task_object_pose"
                        in segment
                    ):
                        segment["release_model"] = (
                            "deterministic_exact_goal_pose"
                        )

            return states, failure_reasons

        finally:
            self._active_release_goal_object_world_transform = None

    def _prepare_released_scene_once(
        self,
        robot_id,
        from_candidate,
        object_ids,
        object_types,
        scene_poses,
        cube_id,
        carried_object_state,
    ):
        """
        Deterministically release one industrial component into its exact
        task-defined destination pose.

        Unlike the frozen cube benchmark, the industrial kitting benchmark
        does not simulate a free drop or gravity settling after release. The
        component is placed in a deterministic tray slot/fixture. Therefore:

            carried pose -> open gripper -> exact goal-object pose -> retreat

        The exact goal transform comes from the task definition. No settling
        steps, collision clearance, numerical tolerance, rounding, or pose
        repair is introduced. The subsequent open_gripper -> retreat segment
        is still collision validated by the inherited exact DP.
        """

        if carried_object_state is None:
            raise RuntimeError(
                "Missing carried object state for release."
            )

        goal_transform = (
            self._active_release_goal_object_world_transform
        )

        if goal_transform is None:
            raise RuntimeError(
                "Missing exact industrial release goal transform."
            )

        self._restore_task_object_poses(
            scene_poses,
            object_ids,
        )

        self.set_arm_joints(
            robot_id,
            from_candidate["joint_solution"],
        )

        # Reconstruct the rigidly carried component at the exact
        # open_gripper robot configuration before releasing it.
        self.update_carried_object_pose(
            robot_id=robot_id,
            carried_object_state=carried_object_state,
        )

        self.apply_gripper_state(
            robot_id,
            "open",
        )

        (
            goal_position,
            goal_orientation,
        ) = transform_to_pose(
            goal_transform
        )

        p.resetBasePositionAndOrientation(
            cube_id,
            goal_position,
            goal_orientation,
        )

        p.resetBaseVelocity(
            cube_id,
            linearVelocity=[0.0, 0.0, 0.0],
            angularVelocity=[0.0, 0.0, 0.0],
        )

        p.changeDynamics(
            cube_id,
            -1,
            mass=0.0,
        )

        p.performCollisionDetection()

        return self._capture_task_object_poses(
            object_ids,
            object_types,
        )

    def _cycle_time_metadata(
        self,
        task_count,
    ):
        metadata = super()._cycle_time_metadata(
            task_count
        )

        metadata["completed_task_object_state"] = (
            "exact_goal_object_pose_after_open_gripper_"
            "before_retreat_validation"
        )
        metadata["release_model"] = (
            "deterministic_exact_goal_pose"
        )
        metadata["uses_gravity_release_settling"] = False
        metadata[
            "release_settling_per_exact_open_gripper_state"
        ] = "not_used"
        metadata[
            "release_pose_uses_rounding_or_tolerance"
        ] = False

        return metadata

    def _canonical_placed_pose(
        self,
        cube,
        target,
    ):
        """
        Exact deterministic post-placement object pose.

        The industrial release hook already places the component at this exact
        task-defined goal pose before retreat validation. This method remains
        the canonical-scene definition used by the inherited DP, so both
        representations are intentionally identical.
        """

        (
            position,
            orientation,
        ) = transform_to_pose(
            target[
                "goal_object_world_transform"
            ]
        )

        return {
            "position": tuple(
                float(value)
                for value in position
            ),
            "orientation": tuple(
                float(value)
                for value in orientation
            ),
        }

    def validate_candidate(
        self,
        benchmark_definition,
        candidate,
    ):
        """
        Validate one complete industrial-kitting candidate:

            HOME
            -> component A
            -> component B
            -> component C
            -> HOME

        The inherited exact multi-task DP is reused without beam
        search, top-k pruning, rounding or numerical tolerances.
        """

        resolved = resolve_candidate(
            benchmark_definition,
            candidate,
        )

        resolved_task = (
            build_industrial_kitting_waypoints(
                benchmark_definition,
                resolved,
            )
        )

        dp_tasks = self.build_dp_tasks(
            resolved_task
        )

        scene = build_industrial_kitting_scene(
            benchmark_definition,
            candidate,
        )

        task_count = len(dp_tasks)

        self.connect()

        try:
            loaded = load_industrial_kitting_scene(
                scene
            )

            robot_id = loaded[
                "robot_id"
            ]

            object_ids = loaded[
                "object_ids"
            ]

            object_types = loaded[
                "object_types"
            ]

            self.reset_robot_home(
                robot_id
            )

            for task in dp_tasks:
                component_name = (
                    task[
                        "cube"
                    ][
                        "object_name"
                    ]
                )

                if component_name not in object_ids:
                    return self._failure_result(
                        (
                            "Missing PyBullet body for "
                            f"{component_name!r}"
                        ),
                        task_count,
                    )

            initial_scene = (
                self._capture_task_object_poses(
                    object_ids,
                    object_types,
                )
            )

            self._restore_task_object_poses(
                initial_scene,
                object_ids,
            )

            home_start = (
                self.build_home_candidate(
                    "home_start"
                )
            )

            home_end = (
                self.build_home_candidate(
                    "home_end"
                )
            )

            self.set_arm_joints(
                robot_id,
                home_start[
                    "joint_solution"
                ],
            )

            self.apply_gripper_state(
                robot_id,
                "open",
            )

            home_collision = (
                self.check_collision(
                    robot_id=robot_id,
                    object_ids=object_ids,
                    object_types=object_types,
                    allowed_objects=[],
                    debug_context=(
                        "industrial_home_start"
                    ),
                    collision_detection_is_current=True,
                )
            )

            if not home_collision[
                "collision_free"
            ]:
                return self._failure_result(
                    (
                        "home_start: collision in exact "
                        "configured home state with "
                        f"{home_collision['collisions']}"
                    ),
                    task_count,
                )

            # Use the exact benchmark transform directly rather
            # than reconstructing it from a quaternion round trip.
            t_world_base = np.asarray(
                scene[
                    "robot"
                ][
                    "world_transform"
                ],
                dtype=float,
            )

            joint_limits = (
                self.get_arm_joint_limits(
                    robot_id
                )
            )

            states = [
                {
                    "candidate": home_start,
                    "path": [],
                    "segments": [],
                    "cycle_time_s": 0.0,
                    "scene_poses": (
                        initial_scene
                    ),
                    "carried_state": None,
                    "grasp_branch": None,
                }
            ]

            # --------------------------------------------------
            # EXACT MULTI-TASK DP
            # --------------------------------------------------

            for task in dp_tasks:
                (
                    states,
                    failure_reasons,
                ) = self._advance_one_task(
                    robot_id=robot_id,
                    task=task,
                    incoming_states=states,
                    object_ids=object_ids,
                    object_types=object_types,
                    t_world_base=t_world_base,
                    joint_limits=joint_limits,
                )

                if not states:
                    reason = (
                        failure_reasons[0]
                        if failure_reasons
                        else (
                            "Industrial multi-task "
                            "sequence became infeasible."
                        )
                    )

                    return self._failure_result(
                        reason,
                        task_count,
                    )

            # --------------------------------------------------
            # FINAL TASK -> HOME
            # --------------------------------------------------

            completed_states = []

            for state in states:
                self._restore_task_object_poses(
                    state[
                        "scene_poses"
                    ],
                    object_ids,
                )

                from_candidate = dict(
                    state[
                        "candidate"
                    ]
                )

                from_candidate[
                    "allowed_objects"
                ] = []

                return_segment = (
                    self.validate_segment_motion(
                        robot_id=robot_id,
                        from_waypoint=(
                            from_candidate
                        ),
                        to_waypoint=home_end,
                        object_ids=object_ids,
                        object_types=object_types,
                        carried_object_state=None,
                        num_steps=10,
                    )
                )

                return_segment.update(
                    self.estimate_segment_motion_time(
                        from_candidate[
                            "joint_solution"
                        ],
                        home_end[
                            "joint_solution"
                        ],
                    )
                )

                return_segment[
                    "task_index"
                ] = None

                return_segment[
                    "sequence_phase"
                ] = "return_home"

                if not return_segment[
                    "segment_ok"
                ]:
                    continue

                completed = dict(
                    state
                )

                completed[
                    "segments"
                ] = (
                    state[
                        "segments"
                    ]
                    + [return_segment]
                )

                completed[
                    "cycle_time_s"
                ] = (
                    state[
                        "cycle_time_s"
                    ]
                    + return_segment[
                        "estimated_motion_time_s"
                    ]
                )

                completed_states.append(
                    completed
                )

            if not completed_states:
                return self._failure_result(
                    (
                        "final retreat -> home_end: "
                        "no collision-free return "
                        "transition"
                    ),
                    task_count,
                )

            final_state = min(
                completed_states,
                key=lambda state: (
                    state[
                        "cycle_time_s"
                    ]
                ),
            )

            self._restore_task_object_poses(
                final_state[
                    "scene_poses"
                ],
                object_ids,
            )

            waypoint_results = (
                self.build_waypoint_results_from_path(
                    robot_id=robot_id,
                    path=final_state[
                        "path"
                    ],
                )
            )

            segment_results = list(
                final_state[
                    "segments"
                ]
            )

            manipulability_metrics = (
                self.aggregate_manipulability_metrics(
                    waypoint_results
                )
            )

            home_to_pre_grasp_time_s = float(
                segment_results[0][
                    "estimated_motion_time_s"
                ]
            )

            retreat_to_home_time_s = float(
                segment_results[-1][
                    "estimated_motion_time_s"
                ]
            )

            cycle_time_s = float(
                final_state[
                    "cycle_time_s"
                ]
            )

            task_cycle_time_s = float(
                cycle_time_s
                - home_to_pre_grasp_time_s
                - retreat_to_home_time_s
            )

            return {
                "motion_feasible": True,
                "failure_reasons": [],
                "waypoint_results": (
                    waypoint_results
                ),
                "segment_results": (
                    segment_results
                ),
                "manipulability_metrics": (
                    manipulability_metrics
                ),
                "cycle_time_s": (
                    cycle_time_s
                ),
                "task_cycle_time_s": (
                    task_cycle_time_s
                ),
                "home_to_pre_grasp_time_s": (
                    home_to_pre_grasp_time_s
                ),
                "retreat_to_home_time_s": (
                    retreat_to_home_time_s
                ),
                "task_count": int(
                    task_count
                ),
                "final_task_object_poses": (
                    final_state[
                        "scene_poses"
                    ]
                ),
                "cycle_time_model": (
                    self._cycle_time_metadata(
                        task_count
                    )
                ),
            }

        finally:
            self.disconnect()

    def validate_segment_motion(
        self,
        robot_id,
        from_waypoint,
        to_waypoint,
        object_ids,
        object_types,
        carried_object_state=None,
        num_steps=10,
    ):
        """
        Industrial-kitting joint-space segment validation.

        Robot-to-environment collision semantics remain unchanged.

        The carried component may contact the tray only:
        - at the final sample of pre_place -> place;
        - while stationary during place -> open_gripper.

        Earlier carried-component penetration into the tray remains invalid.
        """

        from_joints = from_waypoint[
            "joint_solution"
        ]
        to_joints = to_waypoint[
            "joint_solution"
        ]

        from_local = self._local_name(
            from_waypoint
        )
        to_local = self._local_name(
            to_waypoint
        )

        for step in range(
            1,
            num_steps + 1,
        ):
            alpha = step / num_steps

            interpolated_joints = [
                (1.0 - alpha) * q_start
                + alpha * q_end
                for q_start, q_end in zip(
                    from_joints,
                    to_joints,
                )
            ]

            self.set_arm_joints(
                robot_id=robot_id,
                joint_values=interpolated_joints,
            )

            self.apply_gripper_state(
                robot_id,
                from_waypoint[
                    "gripper"
                ],
            )

            if carried_object_state is not None:
                self.update_carried_object_pose(
                    robot_id=robot_id,
                    carried_object_state=(
                        carried_object_state
                    ),
                )

            # ------------------------------------------
            # Robot collision semantics
            # ------------------------------------------

            robot_allowed_objects = list(
                from_waypoint.get(
                    "allowed_objects",
                    [],
                )
            )

            if carried_object_state is not None:
                carried_object_name = (
                    carried_object_state[
                        "object_name"
                    ]
                )

                if (
                    carried_object_name
                    not in robot_allowed_objects
                ):
                    robot_allowed_objects.append(
                        carried_object_name
                    )

            debug_context = (
                f"segment={from_waypoint['name']}"
                f"->{to_waypoint['name']} "
                f"step={step}/{num_steps}"
            )

            robot_collision_result = (
                self.check_collision(
                    robot_id,
                    object_ids,
                    object_types,
                    allowed_objects=(
                        robot_allowed_objects
                    ),
                    debug_context=debug_context,
                    collision_detection_is_current=True,
                )
            )

            # ------------------------------------------
            # Carried-object collision semantics
            # ------------------------------------------

            carried_allowed_objects = []

            final_place_sample = (
                from_local == "pre_place"
                and to_local == "place"
                and step == num_steps
            )

            stationary_place_release = (
                from_local == "place"
                and to_local == "open_gripper"
            )

            if (
                final_place_sample
                or stationary_place_release
            ):
                carried_allowed_objects.append(
                    "tray"
                )

            carried_collision_result = (
                self.check_carried_object_collision(
                    carried_object_state=(
                        carried_object_state
                    ),
                    object_ids=object_ids,
                    object_types=object_types,
                    allowed_objects=(
                        carried_allowed_objects
                    ),
                    debug_context=debug_context,
                    collision_detection_is_current=True,
                )
            )

            collision_result = (
                self.combine_collision_results(
                    robot_collision_result,
                    carried_collision_result,
                )
            )

            if not collision_result[
                "collision_free"
            ]:
                return {
                    "from": from_waypoint["name"],
                    "to": to_waypoint["name"],
                    "segment_ok": False,
                    "failed_step": step,
                    "failed_alpha": alpha,
                    "collisions": (
                        collision_result[
                            "collisions"
                        ]
                    ),
                    "collision_details": (
                        collision_result.get(
                            "collision_details",
                            [],
                        )
                    ),
                    "carried_object_collision_free": (
                        carried_collision_result[
                            "collision_free"
                        ]
                    ),
                    "carried_object_collisions": (
                        carried_collision_result[
                            "collisions"
                        ]
                    ),
                    "num_steps": num_steps,
                }

        return {
            "from": from_waypoint["name"],
            "to": to_waypoint["name"],
            "segment_ok": True,
            "failed_step": None,
            "failed_alpha": None,
            "collisions": [],
            "collision_details": [],
            "carried_object_collision_free": True,
            "carried_object_collisions": [],
            "num_steps": num_steps,
        }
