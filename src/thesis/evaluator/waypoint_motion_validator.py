import math
import numpy as np
import pybullet as p
import pybullet_data

from thesis.configs.robot_config import UR5E_HANDE_CONFIG
from thesis.kinematics.ur5e_analytic_ik import (
    expand_solution_with_joint_limits,
    solve_tcp_ik,
)
from thesis.kinematics.ur5e_kinematics import (
    origin_transform,
)


SAME_CONFIGURATION_TRANSITIONS = {
    ("grasp", "close_gripper"),
    ("transfer", "pre_place"),
    ("place", "open_gripper"),
}

CARRIED_SEGMENT_STARTS = {
    "close_gripper",
    "lift",
    "transfer",
    "pre_place",
    "place",
}


# Official URScript movej default motion parameters.
# Used as a reproducible kinematic cycle-time model.
DEFAULT_MOVEJ_VELOCITY_RAD_S = 1.05
DEFAULT_MOVEJ_ACCELERATION_RAD_S2 = 1.4


class WaypointMotionValidator:
    def __init__(
        self,
        gui=False,
        robot_config=None,
        debug_collisions=False,
        debug_label=None,
        check_self_collision=True,
        cycle_time_joint_velocity=DEFAULT_MOVEJ_VELOCITY_RAD_S,
        cycle_time_joint_acceleration=DEFAULT_MOVEJ_ACCELERATION_RAD_S2,
    ):
        self.gui = gui
        self.robot_config = robot_config or UR5E_HANDE_CONFIG
        self.physics_client = None
        self.debug_collisions = debug_collisions
        self.debug_label = debug_label
        self.check_self_collision_enabled = check_self_collision
        self.cycle_time_joint_velocity = float(
            cycle_time_joint_velocity
        )
        self.cycle_time_joint_acceleration = float(
            cycle_time_joint_acceleration
        )

        if self.cycle_time_joint_velocity <= 0.0:
            raise ValueError(
                "cycle_time_joint_velocity must be > 0."
            )

        if self.cycle_time_joint_acceleration <= 0.0:
            raise ValueError(
                "cycle_time_joint_acceleration must be > 0."
            )

        self.ignored_self_collision_link_name_pairs = {
            frozenset(("wrist_3_link", "robotiq_hande_coupler")),
        }

        # Performance caches are exact and local to one validate() call.
        # They never use rounding, tolerances, or approximate keys.
        self._release_settle_cache = {}
        self._link_name_cache = {}
        self._self_collision_pair_cache = {}

    def connect(self):
        # Body ids can be reused by PyBullet across connections, so caches
        # containing scene/body-dependent data must never cross sessions.
        self._release_settle_cache.clear()
        self._link_name_cache.clear()
        self._self_collision_pair_cache.clear()

        if self.gui:
            self.physics_client = p.connect(p.GUI)
        else:
            self.physics_client = p.connect(p.DIRECT)

        p.setAdditionalSearchPath(pybullet_data.getDataPath())
        p.setGravity(0, 0, -9.81)

    def disconnect(self):
        if p.isConnected():
            p.disconnect()

    def reset_robot_home(self, robot_id):
        for joint_index, joint_value in zip(
            self.robot_config.arm_joint_indices,
            self.robot_config.home_joints,
        ):
            p.resetJointState(
                robot_id,
                joint_index,
                joint_value,
                targetVelocity=0.0,
            )

        self.reset_gripper_open(robot_id)
        p.performCollisionDetection()

    def reset_gripper_open(self, robot_id):
        if (
            not self.robot_config.gripper_joint_indices
            or not self.robot_config.gripper_open_positions
        ):
            return

        for joint_index, joint_value in zip(
            self.robot_config.gripper_joint_indices,
            self.robot_config.gripper_open_positions,
        ):
            p.resetJointState(
                robot_id,
                joint_index,
                joint_value,
                targetVelocity=0.0,
            )

    def reset_gripper_closed(self, robot_id):
        if (
            not self.robot_config.gripper_joint_indices
            or not self.robot_config.gripper_closed_positions
        ):
            return

        for joint_index, joint_value in zip(
            self.robot_config.gripper_joint_indices,
            self.robot_config.gripper_closed_positions,
        ):
            p.resetJointState(
                robot_id,
                joint_index,
                joint_value,
                targetVelocity=0.0,
            )

    def reset_gripper_grasp(self, robot_id):
        if (
            not self.robot_config.gripper_joint_indices
            or not self.robot_config.gripper_grasp_positions
        ):
            self.reset_gripper_closed(robot_id)
            return

        for joint_index, joint_value in zip(
            self.robot_config.gripper_joint_indices,
            self.robot_config.gripper_grasp_positions,
        ):
            p.resetJointState(
                robot_id,
                joint_index,
                joint_value,
                targetVelocity=0.0,
            )

    def create_box(self, obj, color):
        position = obj["position"]
        orientation = p.getQuaternionFromEuler(obj["orientation"])
        dimensions = obj["dimensions"]

        collision_shape = p.createCollisionShape(
            p.GEOM_BOX,
            halfExtents=[
                dimensions[0] / 2,
                dimensions[1] / 2,
                dimensions[2] / 2,
            ],
        )

        visual_shape = p.createVisualShape(
            p.GEOM_BOX,
            halfExtents=[
                dimensions[0] / 2,
                dimensions[1] / 2,
                dimensions[2] / 2,
            ],
            rgbaColor=color,
        )

        body_id = p.createMultiBody(
            baseMass=0,
            baseCollisionShapeIndex=collision_shape,
            baseVisualShapeIndex=visual_shape,
            basePosition=position,
            baseOrientation=orientation,
        )

        return body_id

    def load_scene_objects(self, layout):
        object_ids = {}
        object_types = {}

        for obj in layout["objects"]:
            obj_type = obj.get("object_type")
            obj_name = obj.get("object_name", obj_type)
            
            if obj_type == "robot_base" or obj_name == "robot_base":
                continue

            if obj_type == "table":
                color = [0.6, 0.4, 0.2, 1.0]
            elif obj_type == "task_object":
                color = [0.1, 0.3, 1.0, 1.0]
            elif obj_type == "target_area":
                color = [0.1, 0.8, 0.1, 0.5]
            elif obj_type == "obstacle":
                color = [0.8, 0.1, 0.1, 1.0]
            else:
                color = [0.7, 0.7, 0.7, 1.0]

            body_id = self.create_box(obj, color)
            object_ids[obj_name] = body_id
            object_types[obj_name] = obj_type

        return object_ids, object_types

    def find_object(self, layout, object_type):
        for obj in layout["objects"]:
            if obj.get("object_type") == object_type:
                return obj
        return None

    def grasp_point_to_tcp_target(self, grasp_point):
        """
        Convert a desired grasp point into a TCP target position.

        The grasp point represents where the cube should be relative to the
        gripper. The TCP/end-effector frame may not coincide with that point,
        so we compensate using the robot-specific grasp offset.
        """
        offset = self.robot_config.grasp_offset_in_ee_frame or [0.0, 0.0, 0.0]

        return [
            grasp_point[0] - offset[0],
            grasp_point[1] - offset[1],
            grasp_point[2] - offset[2],
        ]

    def build_waypoints(self, cube, target_area):
        cube_pos = cube["position"]
        target_pos = target_area["position"]

        cube_name = cube.get("object_name", "cube")
        target_name = target_area.get("object_name", "target_area")

        cube_top_z = cube_pos[2] + cube["dimensions"][2] / 2
        target_top_z = target_pos[2] + target_area["dimensions"][2] / 2

        grasp_clearance = -0.02
        place_clearance = 0.06
        approach_offset = 0.14

        grasp_point = [
            cube_pos[0],
            cube_pos[1],
            cube_top_z + grasp_clearance,
        ]

        place_point = [
            target_pos[0],
            target_pos[1],
            target_top_z + place_clearance,
        ]

        grasp_tcp_target = self.grasp_point_to_tcp_target(grasp_point)
        place_tcp_target = self.grasp_point_to_tcp_target(place_point)

        pre_grasp_tcp_target = [
            grasp_tcp_target[0],
            grasp_tcp_target[1],
            grasp_tcp_target[2] + approach_offset,
        ]

        lift_tcp_target = pre_grasp_tcp_target

        transfer_tcp_target = [
            place_tcp_target[0],
            place_tcp_target[1],
            place_tcp_target[2] + approach_offset,
        ]

        pre_place_tcp_target = transfer_tcp_target
        retreat_tcp_target = transfer_tcp_target

        return [
            {
                "name": "pre_grasp",
                "position": pre_grasp_tcp_target,
                "gripper": "open",
                "allowed_objects": [cube_name],
                "grasp_point": grasp_point,
            },
            {
                "name": "grasp",
                "position": grasp_tcp_target,
                "gripper": "open",
                "allowed_objects": [cube_name],
                "grasp_point": grasp_point,
            },
            {
                "name": "close_gripper",
                "position": grasp_tcp_target,
                "gripper": "grasp",
                "allowed_objects": [cube_name],
                "grasp_point": grasp_point,
            },
            {
                "name": "lift",
                "position": lift_tcp_target,
                "gripper": "grasp",
                "allowed_objects": [cube_name],
                "grasp_point": grasp_point,
            },
            {
                "name": "transfer",
                "position": transfer_tcp_target,
                "gripper": "grasp",
                "allowed_objects": [],
                "place_point": place_point,
            },
            {
                "name": "pre_place",
                "position": pre_place_tcp_target,
                "gripper": "grasp",
                "allowed_objects": [target_name],
                "place_point": place_point,
            },
            {
                "name": "place",
                "position": place_tcp_target,
                "gripper": "grasp",
                "allowed_objects": [target_name],
                "place_point": place_point,
            },
            {
                "name": "open_gripper",
                "position": place_tcp_target,
                "gripper": "open",
                "allowed_objects": [target_name],
                "place_point": place_point,
            },
            {
                "name": "retreat",
                "position": retreat_tcp_target,
                "gripper": "open",
                "allowed_objects": [target_name],
                "place_point": place_point,
            },
        ]
    
    def set_arm_joints(self, robot_id, joint_values):
        """
        Set an exact kinematic arm configuration.

        Do not call stepSimulation() here: advancing dynamics can move the arm
        away from the requested joint values before IK/collision evaluation.
        """
        for joint_index, joint_value in zip(
            self.robot_config.arm_joint_indices,
            joint_values,
        ):
            p.resetJointState(
                robot_id,
                joint_index,
                joint_value,
                targetVelocity=0.0,
            )

        p.performCollisionDetection()

    def get_arm_joint_limits(self, robot_id):
        """
        Read the exact URDF limits for the six arm joints.
        """
        limits = []

        for joint_index in self.robot_config.arm_joint_indices:
            info = p.getJointInfo(
                robot_id,
                joint_index,
            )

            limits.append(
                (
                    float(info[8]),
                    float(info[9]),
                )
            )

        return limits

    def joint_configuration_key(self, joint_solution):
        """
        Exact hashable joint-coordinate representation.
        """
        return tuple(
            float(value)
            for value in joint_solution
        )

    def joint_motion_l1(self, from_joints, to_joints):
        """
        Diagnostic joint displacement only.

        No feasibility threshold or penalty is introduced here.
        """
        return sum(
            abs(q_to - q_from)
            for q_from, q_to in zip(
                from_joints,
                to_joints,
            )
        )

    def estimate_single_joint_motion_time(
        self,
        delta_q,
    ):
        """
        Estimate one joint move using a symmetric triangular/trapezoidal
        velocity profile with zero start/end velocity.

        No numerical tolerance is used.
        """
        distance = abs(float(delta_q))
        velocity = self.cycle_time_joint_velocity
        acceleration = self.cycle_time_joint_acceleration

        if distance == 0.0:
            return 0.0

        distance_for_full_accel_decel = (
            velocity * velocity / acceleration
        )

        if distance <= distance_for_full_accel_decel:
            return 2.0 * math.sqrt(
                distance / acceleration
            )

        return (
            2.0 * velocity / acceleration
            + (
                distance
                - distance_for_full_accel_decel
            )
            / velocity
        )

    def estimate_segment_motion_time(
        self,
        from_joints,
        to_joints,
    ):
        """
        Estimate synchronized arm motion time for one segment.

        All six joints move simultaneously; therefore the segment time is the
        maximum of the six individual joint times.
        """
        joint_times = [
            self.estimate_single_joint_motion_time(
                q_to - q_from
            )
            for q_from, q_to in zip(
                from_joints,
                to_joints,
            )
        ]

        return {
            "estimated_motion_time_s": max(
                joint_times,
                default=0.0,
            ),
            "joint_motion_times_s": [
                float(value)
                for value in joint_times
            ],
        }

    def cycle_time_model_metadata(self):
        """
        Exact definition of the cycle-time metric currently used.

        The optimized and collision-validated arm sequence starts from the
        configured home joint state, executes the complete pick-and-place,
        and returns to the same home joint state.

        Gripper actuation time is still excluded.
        """
        return {
            "model": (
                "synchronized_joint_"
                "triangular_trapezoidal"
            ),
            "joint_velocity_rad_s": (
                self.cycle_time_joint_velocity
            ),
            "joint_acceleration_rad_s2": (
                self.cycle_time_joint_acceleration
            ),
            "start_waypoint": "home_start",
            "end_waypoint": "home_end",
            "home_configuration_rad": [
                float(value)
                for value in self.robot_config.home_joints
            ],
            "zero_velocity_at_each_waypoint": True,
            "blend_radius": 0.0,
            "includes_gripper_actuation": False,
            "includes_home_to_pre_grasp": True,
            "includes_retreat_to_home": True,
            "home_segments_collision_validated": True,
        }

    def closest_equivalent_configuration(
        self,
        solution,
        reference_joints,
        joint_limits,
    ):
        """
        Select, for one geometric IK branch, the exact q + 2*k*pi
        representation inside the URDF limits that minimizes L1 joint
        displacement from the reference configuration.

        No angular tolerance is used.
        """
        configurations = (
            expand_solution_with_joint_limits(
                solution,
                joint_limits,
            )
        )

        if not configurations:
            return None

        return min(
            configurations,
            key=lambda configuration: (
                self.joint_motion_l1(
                    reference_joints,
                    configuration,
                )
            ),
        )

    def evaluate_arm_configuration(
        self,
        robot_id,
        target_pos,
        joint_solution,
    ):
        """
        Report the raw Cartesian position error of a known analytical IK
        configuration.

        Reachability is not inferred from a distance threshold. A provided
        configuration is considered reachable because it originates from the
        analytical IK equations and has already passed exact joint-limit
        filtering.
        """
        if joint_solution is None:
            return {
                "reachable": False,
                "ik_error": None,
                "joint_solution": None,
                "ee_position": None,
            }

        self.set_arm_joints(
            robot_id,
            joint_solution,
        )

        ee_pos = p.getLinkState(
            robot_id,
            self.robot_config.ee_link_index,
        )[0]

        error = math.sqrt(
            (ee_pos[0] - target_pos[0]) ** 2
            + (ee_pos[1] - target_pos[1]) ** 2
            + (ee_pos[2] - target_pos[2]) ** 2
        )

        return {
            "reachable": True,
            "ik_error": float(error),
            "joint_solution": list(joint_solution),
            "ee_position": list(ee_pos),
        }

    def solve_ik(self, robot_id, target_pos, seed_joints=None):
        """
        Analytical UR5e IK convenience method.

        This method no longer calls PyBullet inverse kinematics. It enumerates
        the analytical UR5e branches, expands exact q + 2*k*pi coordinate
        representations inside the URDF limits, and returns the configuration
        with the smallest L1 displacement from the supplied seed (or home).

        Collision-aware multi-branch sequence selection is performed by
        validate(); this method is kept as a single-target convenience API.
        """
        reference_joints = list(
            seed_joints
            if seed_joints is not None
            else self.robot_config.home_joints
        )

        base_position, base_orientation = (
            p.getBasePositionAndOrientation(
                robot_id
            )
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

        t_world_tcp = origin_transform(
            target_pos,
            self.robot_config.target_orientation_rpy,
        )

        t_base_tcp = (
            np.linalg.inv(t_world_base)
            @ t_world_tcp
        )

        solutions = solve_tcp_ik(
            t_base_tcp,
            q6_des=self.robot_config.home_joints[5],
        )

        joint_limits = self.get_arm_joint_limits(
            robot_id
        )

        candidates = []

        for branch_index, solution in enumerate(
            solutions,
            start=1,
        ):
            configuration = (
                self.closest_equivalent_configuration(
                    solution,
                    reference_joints,
                    joint_limits,
                )
            )

            if configuration is None:
                continue

            candidates.append(
                (
                    self.joint_motion_l1(
                        reference_joints,
                        configuration,
                    ),
                    branch_index,
                    configuration,
                )
            )

        if not candidates:
            return {
                "reachable": False,
                "ik_error": None,
                "joint_solution": None,
                "ee_position": None,
                "branch_index": None,
            }

        _, branch_index, configuration = min(
            candidates,
            key=lambda item: item[0],
        )

        result = self.evaluate_arm_configuration(
            robot_id=robot_id,
            target_pos=target_pos,
            joint_solution=configuration,
        )

        result["branch_index"] = branch_index
        return result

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
        Enumerate collision-free analytical IK branches for one waypoint.

        Endpoint collision checking is performed once per geometric IK branch.
        Equivalent q + 2*k*pi representations have the same endpoint geometry;
        the representation used for motion is selected later relative to the
        predecessor configuration.
        """
        t_world_tcp = origin_transform(
            waypoint["position"],
            self.robot_config.target_orientation_rpy,
        )

        t_base_tcp = (
            np.linalg.inv(t_world_base)
            @ t_world_tcp
        )

        solutions = solve_tcp_ik(
            t_base_tcp,
            q6_des=self.robot_config.home_joints[5],
        )

        candidates = []
        limit_valid_count = 0
        representative_joint_solution = None
        representative_ik_error = None
        collision_labels = []
        collision_details = []

        for branch_index, solution in enumerate(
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

            ik_result = self.evaluate_arm_configuration(
                robot_id=robot_id,
                target_pos=waypoint["position"],
                joint_solution=representative,
            )

            if representative_joint_solution is None:
                representative_joint_solution = list(
                    representative
                )
                representative_ik_error = ik_result[
                    "ik_error"
                ]

            self.apply_gripper_state(
                robot_id,
                waypoint["gripper"],
            )

            collision_result = self.check_collision(
                robot_id,
                object_ids,
                object_types,
                allowed_objects=waypoint.get(
                    "allowed_objects",
                    [],
                ),
                debug_context=(
                    f"analytic_candidate "
                    f"waypoint={waypoint['name']} "
                    f"branch={branch_index}"
                ),
            )

            if not collision_result[
                "collision_free"
            ]:
                for collision in collision_result.get(
                    "collisions",
                    [],
                ):
                    if collision not in collision_labels:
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
                    "name": waypoint["name"],
                    "position": waypoint["position"],
                    "grasp_point": waypoint.get(
                        "grasp_point"
                    ),
                    "place_point": waypoint.get(
                        "place_point"
                    ),
                    "gripper": waypoint["gripper"],
                    "allowed_objects": waypoint.get(
                        "allowed_objects",
                        [],
                    ),
                    "joint_solution": list(
                        representative
                    ),
                    "branch_index": branch_index,
                    "ik_error": ik_result[
                        "ik_error"
                    ],
                }
            )

        diagnostic = {
            "analytical_solution_count": len(
                solutions
            ),
            "limit_valid_branch_count": (
                limit_valid_count
            ),
            "collision_free_branch_count": len(
                candidates
            ),
            "reachable": limit_valid_count > 0,
            "representative_joint_solution": (
                representative_joint_solution
            ),
            "representative_ik_error": (
                representative_ik_error
            ),
            "collisions": collision_labels,
            "collision_details": collision_details,
        }

        return candidates, diagnostic

    def make_transition_candidates(
        self,
        geometric_candidates,
        from_candidate,
        transition,
        joint_limits,
    ):
        """
        Produce at most one q + 2*k*pi representation per geometric branch.

        For repeated Cartesian targets, preserve the exact same branch and
        joint-coordinate representation. Otherwise choose the equivalent
        representation closest to the predecessor configuration.
        """
        candidates = []

        for geometric_candidate in geometric_candidates:
            if transition in SAME_CONFIGURATION_TRANSITIONS:
                if (
                    geometric_candidate["branch_index"]
                    != from_candidate["branch_index"]
                ):
                    continue

                candidate = dict(
                    geometric_candidate
                )
                candidate["joint_solution"] = list(
                    from_candidate[
                        "joint_solution"
                    ]
                )

            else:
                configuration = (
                    self.closest_equivalent_configuration(
                        geometric_candidate[
                            "joint_solution"
                        ],
                        from_candidate[
                            "joint_solution"
                        ],
                        joint_limits,
                    )
                )

                if configuration is None:
                    continue

                candidate = dict(
                    geometric_candidate
                )
                candidate["joint_solution"] = list(
                    configuration
                )

            candidates.append(candidate)

        candidates.sort(
            key=lambda candidate: (
                self.joint_motion_l1(
                    from_candidate[
                        "joint_solution"
                    ],
                    candidate[
                        "joint_solution"
                    ],
                )
            )
        )

        return candidates

    def reset_task_object(
        self,
        object_id,
        original_position,
        original_orientation,
    ):
        p.resetBasePositionAndOrientation(
            object_id,
            original_position,
            original_orientation,
        )

        p.resetBaseVelocity(
            object_id,
            linearVelocity=[0.0, 0.0, 0.0],
            angularVelocity=[0.0, 0.0, 0.0],
        )

        p.changeDynamics(
            object_id,
            -1,
            mass=0.0,
        )

        p.performCollisionDetection()

    def make_carried_state(
        self,
        robot_id,
        close_candidate,
        cube_id,
        cube_name,
        cube_original_position,
        cube_original_orientation,
    ):
        self.reset_task_object(
            cube_id,
            cube_original_position,
            cube_original_orientation,
        )

        self.set_arm_joints(
            robot_id,
            close_candidate[
                "joint_solution"
            ],
        )

        self.apply_gripper_state(
            robot_id,
            close_candidate[
                "gripper"
            ],
        )

        return self.attach_object_to_ee(
            robot_id=robot_id,
            object_id=cube_id,
            object_name=cube_name,
        )

    def validate_analytic_edge(
        self,
        robot_id,
        from_candidate,
        to_candidate,
        object_ids,
        object_types,
        cube_id,
        cube_original_position,
        cube_original_orientation,
        carried_object_state,
    ):
        """
        Validate one candidate-to-candidate segment using the existing exact
        joint-space interpolation and carried-object semantics.
        """
        transition = (
            from_candidate["name"],
            to_candidate["name"],
        )

        if (
            transition
            in SAME_CONFIGURATION_TRANSITIONS
            and self.joint_configuration_key(
                from_candidate[
                    "joint_solution"
                ]
            )
            != self.joint_configuration_key(
                to_candidate[
                    "joint_solution"
                ]
            )
        ):
            return {
                "from": from_candidate["name"],
                "to": to_candidate["name"],
                "segment_ok": False,
                "failed_step": None,
                "failed_alpha": None,
                "collisions": [],
                "collision_details": [],
                "carried_object_collision_free": True,
                "carried_object_collisions": [],
                "num_steps": 10,
                "reason": (
                    "same Cartesian target requires "
                    "the exact same joint representation"
                ),
            }

        self.reset_task_object(
            cube_id,
            cube_original_position,
            cube_original_orientation,
        )

        if (
            from_candidate["name"]
            in CARRIED_SEGMENT_STARTS
        ):
            if carried_object_state is None:
                raise RuntimeError(
                    "Missing carried object state."
                )

            self.set_arm_joints(
                robot_id,
                from_candidate[
                    "joint_solution"
                ],
            )

            self.apply_gripper_state(
                robot_id,
                from_candidate["gripper"],
            )

            self.update_carried_object_pose(
                robot_id=robot_id,
                carried_object_state=(
                    carried_object_state
                ),
            )

            return self.validate_segment_motion(
                robot_id=robot_id,
                from_waypoint=from_candidate,
                to_waypoint=to_candidate,
                object_ids=object_ids,
                object_types=object_types,
                carried_object_state=(
                    carried_object_state
                ),
                num_steps=10,
            )

        if from_candidate["name"] == "open_gripper":
            if carried_object_state is None:
                raise RuntimeError(
                    "Missing carried object state for release."
                )

            self.set_arm_joints(
                robot_id,
                from_candidate[
                    "joint_solution"
                ],
            )

            self.update_carried_object_pose(
                robot_id=robot_id,
                carried_object_state=(
                    carried_object_state
                ),
            )

            self.apply_gripper_state(
                robot_id,
                "open",
            )

            self.settle_released_object(
                robot_id=robot_id,
                object_id=cube_id,
                joint_solution=(
                    from_candidate[
                        "joint_solution"
                    ]
                ),
                gripper_state="open",
            )

            return self.validate_segment_motion(
                robot_id=robot_id,
                from_waypoint=from_candidate,
                to_waypoint=to_candidate,
                object_ids=object_ids,
                object_types=object_types,
                carried_object_state=None,
                num_steps=10,
            )

        return self.validate_segment_motion(
            robot_id=robot_id,
            from_waypoint=from_candidate,
            to_waypoint=to_candidate,
            object_ids=object_ids,
            object_types=object_types,
            carried_object_state=None,
            num_steps=10,
        )

    def build_waypoint_results_from_path(
        self,
        robot_id,
        path,
    ):
        waypoint_results = []

        for candidate in path:
            ik_result = self.evaluate_arm_configuration(
                robot_id=robot_id,
                target_pos=candidate["position"],
                joint_solution=candidate[
                    "joint_solution"
                ],
            )

            manipulability = self.calculate_manipulability(
                robot_id=robot_id,
                joint_solution=candidate[
                    "joint_solution"
                ],
            )

            waypoint_results.append(
                {
                    "name": candidate["name"],
                    "position": candidate["position"],
                    "grasp_point": candidate.get(
                        "grasp_point"
                    ),
                    "place_point": candidate.get(
                        "place_point"
                    ),
                    "gripper": candidate["gripper"],
                    "allowed_objects": candidate.get(
                        "allowed_objects",
                        [],
                    ),
                    "reachable": True,
                    "ik_error": ik_result[
                        "ik_error"
                    ],
                    "collision_free": True,
                    "collisions": [],
                    "collision_details": [],
                    "carried_object_collision_free": True,
                    "carried_object_collisions": [],
                    "waypoint_ok": True,
                    "joint_solution": list(
                        candidate[
                            "joint_solution"
                        ]
                    ),
                    "analytic_branch_index": candidate[
                        "branch_index"
                    ],
                    "manipulability": manipulability,
                }
            )

        return waypoint_results

    def build_waypoint_results_from_diagnostics(
        self,
        robot_id,
        waypoints,
        candidate_layers,
        diagnostics,
    ):
        """
        Preserve one result per task waypoint when no complete candidate path
        exists, so downstream reports still show which waypoint failed.
        """
        waypoint_results = []

        for waypoint, candidates, diagnostic in zip(
            waypoints,
            candidate_layers,
            diagnostics,
        ):
            selected = (
                candidates[0]
                if candidates
                else None
            )

            joint_solution = (
                list(selected["joint_solution"])
                if selected is not None
                else diagnostic.get(
                    "representative_joint_solution"
                )
            )

            ik_error = (
                selected.get("ik_error")
                if selected is not None
                else diagnostic.get(
                    "representative_ik_error"
                )
            )

            manipulability = None

            if joint_solution is not None:
                manipulability = self.calculate_manipulability(
                    robot_id=robot_id,
                    joint_solution=joint_solution,
                )

            collision_free = len(candidates) > 0

            waypoint_results.append(
                {
                    "name": waypoint["name"],
                    "position": waypoint["position"],
                    "grasp_point": waypoint.get(
                        "grasp_point"
                    ),
                    "place_point": waypoint.get(
                        "place_point"
                    ),
                    "gripper": waypoint["gripper"],
                    "allowed_objects": waypoint.get(
                        "allowed_objects",
                        [],
                    ),
                    "reachable": diagnostic[
                        "reachable"
                    ],
                    "ik_error": ik_error,
                    "collision_free": collision_free,
                    "collisions": (
                        []
                        if collision_free
                        else diagnostic.get(
                            "collisions",
                            [],
                        )
                    ),
                    "collision_details": (
                        []
                        if collision_free
                        else diagnostic.get(
                            "collision_details",
                            [],
                        )
                    ),
                    "carried_object_collision_free": True,
                    "carried_object_collisions": [],
                    "waypoint_ok": collision_free,
                    "joint_solution": joint_solution,
                    "analytic_branch_index": (
                        selected["branch_index"]
                        if selected is not None
                        else None
                    ),
                    "analytic_solution_count": diagnostic[
                        "analytical_solution_count"
                    ],
                    "limit_valid_branch_count": diagnostic[
                        "limit_valid_branch_count"
                    ],
                    "collision_free_branch_count": diagnostic[
                        "collision_free_branch_count"
                    ],
                    "manipulability": manipulability,
                }
            )

        return waypoint_results

    def apply_gripper_state(self, robot_id, state):
        if state == "open":
            self.reset_gripper_open(robot_id)
        elif state == "grasp":
            self.reset_gripper_grasp(robot_id)
        elif state == "closed":
            self.reset_gripper_closed(robot_id)

        p.performCollisionDetection()

    def get_link_name(self, robot_id, link_index):
        if link_index == -1:
            return "base"

        key = (int(robot_id), int(link_index))

        if key in self._link_name_cache:
            return self._link_name_cache[key]

        try:
            joint_info = p.getJointInfo(robot_id, link_index)
            link_name = joint_info[12].decode("utf-8")
        except Exception:
            link_name = f"link_{link_index}"

        self._link_name_cache[key] = link_name
        return link_name

    def is_allowed_mounting_contact(self, object_type, robot_link_index):
        """
        Allow only structural contact between robot mounting links and table.
        Arm/gripper contacts with the table remain forbidden.
        """
        mounting_link_indices = {-1, 0, 1}

        return (
            object_type == "table"
            and robot_link_index in mounting_link_indices
        )

    def is_adjacent_link_pair(self, link_a, link_b):
        """
        Ignore directly adjacent robot links in self-collision checking.
        These contacts are often structural/URDF-adjacent and not useful as failures.
        """
        return abs(link_a - link_b) <= 1

    def is_ignored_self_collision_pair(self, robot_id, link_a, link_b):
        link_a_name = self.get_link_name(robot_id, link_a)
        link_b_name = self.get_link_name(robot_id, link_b)

        link_name_pair = frozenset((link_a_name, link_b_name))

        return link_name_pair in self.ignored_self_collision_link_name_pairs

    def get_self_collision_pairs(self, robot_id):
        """
        Return the exact ordered link-pair list queried for self-collision.

        Robot topology and the ignored-pair policy do not change during one
        PyBullet connection, so the filtering can be computed once and reused.
        The pair order is identical to the original nested-loop implementation.
        No rounding, tolerance, or collision query is changed.
        """
        num_joints = p.getNumJoints(robot_id)
        key = (int(robot_id), int(num_joints))

        cached = self._self_collision_pair_cache.get(key)
        if cached is not None:
            return cached

        pairs = []

        for link_a in range(-1, num_joints):
            for link_b in range(link_a + 1, num_joints):
                if link_a == link_b:
                    continue

                if self.is_adjacent_link_pair(link_a, link_b):
                    continue

                if self.is_ignored_self_collision_pair(
                    robot_id,
                    link_a,
                    link_b,
                ):
                    continue

                pairs.append((link_a, link_b))

        cached = tuple(pairs)
        self._self_collision_pair_cache[key] = cached
        return cached

    def check_self_collision(self, robot_id, debug_context=None):
        """
        Explicit robot self-collision check.

        No tolerance is used:
        any negative contact distance between non-adjacent links is treated as collision.
        """
        if not self.check_self_collision_enabled:
            return {
                "collision_free": True,
                "collisions": [],
                "collision_details": [],
            }

        collision_details = []
        collision_labels = []

        for link_a, link_b in self.get_self_collision_pairs(robot_id):
            points = p.getClosestPoints(
                bodyA=robot_id,
                bodyB=robot_id,
                distance=0.0,
                linkIndexA=link_a,
                linkIndexB=link_b,
            )

            for cp in points:
                distance = cp[8]

                if distance >= 0.0:
                    continue

                link_a_name = self.get_link_name(robot_id, link_a)
                link_b_name = self.get_link_name(robot_id, link_b)

                detail = {
                    "type": "self_collision",
                    "link_a_index": link_a,
                    "link_a_name": link_a_name,
                    "link_b_index": link_b,
                    "link_b_name": link_b_name,
                    "distance": distance,
                }

                collision_details.append(detail)
                collision_labels.append(
                    f"self_collision:{link_a_name}<->{link_b_name}"
                )

                if self.debug_collisions:
                    print(
                        f"[SELF COLLISION DEBUG] "
                        f"layout={self.debug_label} | "
                        f"context={debug_context} | "
                        f"{link_a_name}({link_a}) <-> "
                        f"{link_b_name}({link_b}) | "
                        f"distance={distance:.5f}"
                    )

                break

        return {
            "collision_free": len(collision_details) == 0,
            "collisions": collision_labels,
            "collision_details": collision_details,
        }

    def check_collision(
        self,
        robot_id,
        object_ids,
        object_types,
        allowed_objects=None,
        debug_context=None,
        *,
        collision_detection_is_current=False,
    ):
        if allowed_objects is None:
            allowed_objects = []

        # Kinematic validator: update collision transforms without integrating
        # gravity/dynamics. The checked state therefore remains exactly the
        # resetJointState configuration stored in the result.
        if not collision_detection_is_current:
            p.performCollisionDetection()

        collisions = []
        collision_details = []

        for object_name, object_id in object_ids.items():
            if object_name in allowed_objects:
                continue

            object_type = object_types.get(object_name)

            points = p.getClosestPoints(
                bodyA=robot_id,
                bodyB=object_id,
                distance=0.0,
            )

            if not points:
                continue

            for cp in points:
                robot_link_index = cp[3]
                object_link_index = cp[4]
                distance = cp[8]

                if distance >= 0.0:
                    continue

                if self.is_allowed_mounting_contact(
                    object_type=object_type,
                    robot_link_index=robot_link_index,
                ):
                    continue

                robot_link_name = self.get_link_name(robot_id, robot_link_index)

                detail = {
                    "type": "robot_object_collision",
                    "object_name": object_name,
                    "object_type": object_type,
                    "robot_link_index": robot_link_index,
                    "robot_link_name": robot_link_name,
                    "object_link_index": object_link_index,
                    "distance": distance,
                }

                collision_details.append(detail)

                if object_name not in collisions:
                    collisions.append(object_name)

                if self.debug_collisions:
                    print(
                        f"[OBJECT COLLISION DEBUG] "
                        f"layout={self.debug_label} | "
                        f"context={debug_context} | "
                        f"object={object_name}({object_type}) | "
                        f"robot_link={robot_link_name}({robot_link_index}) | "
                        f"object_link_index={object_link_index} | "
                        f"distance={distance:.5f}"
                    )

        self_collision_result = self.check_self_collision(
            robot_id=robot_id,
            debug_context=debug_context,
        )

        if not self_collision_result["collision_free"]:
            collisions.extend(self_collision_result["collisions"])
            collision_details.extend(self_collision_result["collision_details"])

        return {
            "collision_free": len(collisions) == 0,
            "collisions": collisions,
            "collision_details": collision_details,
        }

    def calculate_manipulability(self, robot_id, joint_solution):
        """
        Compute diagnostic kinematic-quality metrics at one saved arm pose.

        No threshold is used and these values do NOT affect feasibility or the
        final layout score.

        Metrics:
          - sigma_min: smallest singular value of the 6x6 arm geometric Jacobian
          - condition_number: sigma_max / sigma_min; None only for exact sigma_min == 0
          - translational_manipulability:
                sqrt(det(Jv * Jv^T))
            where Jv is the 3x6 translational Jacobian
        """
        self.set_arm_joints(
            robot_id=robot_id,
            joint_values=joint_solution,
        )

        # PyBullet calculateJacobian expects one position/velocity/acceleration
        # entry for every movable scalar-DOF joint in the URDF.
        dof_joint_indices = []

        for joint_index in range(p.getNumJoints(robot_id)):
            joint_info = p.getJointInfo(robot_id, joint_index)
            joint_type = joint_info[2]

            if joint_type in (p.JOINT_REVOLUTE, p.JOINT_PRISMATIC):
                dof_joint_indices.append(joint_index)

        joint_positions = [
            p.getJointState(robot_id, joint_index)[0]
            for joint_index in dof_joint_indices
        ]

        zero_velocities = [0.0] * len(joint_positions)
        zero_accelerations = [0.0] * len(joint_positions)

        jacobian_linear, jacobian_angular = p.calculateJacobian(
            bodyUniqueId=robot_id,
            linkIndex=self.robot_config.ee_link_index,
            localPosition=[0.0, 0.0, 0.0],
            objPositions=joint_positions,
            objVelocities=zero_velocities,
            objAccelerations=zero_accelerations,
        )

        jacobian_linear = np.asarray(
            jacobian_linear,
            dtype=float,
        )
        jacobian_angular = np.asarray(
            jacobian_angular,
            dtype=float,
        )

        dof_column_by_joint = {
            joint_index: column_index
            for column_index, joint_index in enumerate(dof_joint_indices)
        }

        arm_columns = []

        for arm_joint_index in self.robot_config.arm_joint_indices:
            if arm_joint_index not in dof_column_by_joint:
                raise RuntimeError(
                    "Arm joint index "
                    f"{arm_joint_index} is not a movable scalar-DOF joint."
                )

            arm_columns.append(
                dof_column_by_joint[arm_joint_index]
            )

        # Restrict the Jacobian to the six UR5e arm joints. Gripper joints are
        # deliberately excluded from the manipulability calculation.
        jv = jacobian_linear[:, arm_columns]
        jw = jacobian_angular[:, arm_columns]
        geometric_jacobian = np.vstack((jv, jw))

        singular_values = np.linalg.svd(
            geometric_jacobian,
            compute_uv=False,
        )

        sigma_max = float(singular_values[0])
        sigma_min = float(singular_values[-1])

        if sigma_min == 0.0:
            condition_number = None
        else:
            condition_number = float(sigma_max / sigma_min)

        translational_gram = jv @ jv.T
        translational_det = float(np.linalg.det(translational_gram))

        # Numerical round-off can produce an infinitesimal negative determinant
        # even though Jv*Jv^T is positive semidefinite. Clamp only that numerical
        # artifact to zero; this is not a collision/singularity tolerance.
        translational_manipulability = math.sqrt(
            max(translational_det, 0.0)
        )

        return {
            "sigma_min": sigma_min,
            "sigma_max": sigma_max,
            "condition_number": condition_number,
            "translational_manipulability": float(
                translational_manipulability
            ),
        }

    def aggregate_manipulability_metrics(self, waypoint_results):
        """
        Aggregate waypoint manipulability diagnostics for one pick-and-place.

        Only waypoints with a reachable IK solution and computed metrics are
        included. No threshold or pass/fail rule is introduced.
        """
        evaluated = [
            waypoint
            for waypoint in waypoint_results
            if waypoint.get("reachable")
            and waypoint.get("manipulability") is not None
        ]

        if not evaluated:
            return {
                "evaluated_waypoints": 0,
                "min_sigma": None,
                "mean_sigma": None,
                "worst_sigma_waypoint": None,
                "max_condition_number": None,
                "worst_condition_waypoint": None,
                "min_translational_manipulability": None,
                "mean_translational_manipulability": None,
                "worst_translational_waypoint": None,
                "exact_zero_sigma_waypoints": [],
            }

        sigma_pairs = [
            (
                waypoint["name"],
                waypoint["manipulability"]["sigma_min"],
            )
            for waypoint in evaluated
        ]

        translational_pairs = [
            (
                waypoint["name"],
                waypoint["manipulability"][
                    "translational_manipulability"
                ],
            )
            for waypoint in evaluated
        ]

        condition_pairs = [
            (
                waypoint["name"],
                waypoint["manipulability"]["condition_number"],
            )
            for waypoint in evaluated
            if waypoint["manipulability"][
                "condition_number"
            ] is not None
        ]

        worst_sigma_waypoint, min_sigma = min(
            sigma_pairs,
            key=lambda item: item[1],
        )

        worst_translational_waypoint, min_translational = min(
            translational_pairs,
            key=lambda item: item[1],
        )

        if condition_pairs:
            worst_condition_waypoint, max_condition = max(
                condition_pairs,
                key=lambda item: item[1],
            )
        else:
            worst_condition_waypoint = None
            max_condition = None

        exact_zero_sigma_waypoints = [
            name
            for name, sigma in sigma_pairs
            if sigma == 0.0
        ]

        return {
            "evaluated_waypoints": len(evaluated),
            "min_sigma": float(min_sigma),
            "mean_sigma": float(
                sum(value for _, value in sigma_pairs)
                / len(sigma_pairs)
            ),
            "worst_sigma_waypoint": worst_sigma_waypoint,
            "max_condition_number": (
                float(max_condition)
                if max_condition is not None
                else None
            ),
            "worst_condition_waypoint": worst_condition_waypoint,
            "min_translational_manipulability": float(
                min_translational
            ),
            "mean_translational_manipulability": float(
                sum(value for _, value in translational_pairs)
                / len(translational_pairs)
            ),
            "worst_translational_waypoint": (
                worst_translational_waypoint
            ),
            "exact_zero_sigma_waypoints": exact_zero_sigma_waypoints,
        }

    def attach_object_to_ee(self, robot_id, object_id, object_name):
        """
        Store the task object's pose in the end-effector frame.

        This is a purely kinematic attachment: no constraint and no dynamics
        are used. The relative transform captured at close_gripper is reused
        while the object is carried.
        """
        ee_state = p.getLinkState(
            robot_id,
            self.robot_config.ee_link_index,
        )

        ee_pos = ee_state[0]
        ee_orn = ee_state[1]

        object_pos, object_orn = p.getBasePositionAndOrientation(object_id)

        inv_ee_pos, inv_ee_orn = p.invertTransform(ee_pos, ee_orn)

        object_pos_in_ee, object_orn_in_ee = p.multiplyTransforms(
            inv_ee_pos,
            inv_ee_orn,
            object_pos,
            object_orn,
        )

        return {
            "object_id": object_id,
            "object_name": object_name,
            "position_in_ee": object_pos_in_ee,
            "orientation_in_ee": object_orn_in_ee,
        }

    def update_carried_object_pose(self, robot_id, carried_object_state):
        """
        Move the carried object rigidly with the end effector.

        No physics step is performed: the object pose is reconstructed exactly
        from the current end-effector pose and the fixed EE-relative transform.
        """
        if carried_object_state is None:
            return

        ee_state = p.getLinkState(
            robot_id,
            self.robot_config.ee_link_index,
        )

        ee_pos = ee_state[0]
        ee_orn = ee_state[1]

        object_world_pos, object_world_orn = p.multiplyTransforms(
            ee_pos,
            ee_orn,
            carried_object_state["position_in_ee"],
            carried_object_state["orientation_in_ee"],
        )

        p.resetBasePositionAndOrientation(
            carried_object_state["object_id"],
            object_world_pos,
            object_world_orn,
        )

        p.performCollisionDetection()

    def settle_released_object(
        self,
        robot_id,
        object_id,
        joint_solution,
        gripper_state="open",
        mass=0.05,
        steps=240,
    ):
        """
        Let the released task object settle under gravity while the robot is
        held exactly at the saved open_gripper configuration.

        Identical release states within the same validate() call are memoized
        exactly. The cache key contains the exact joint-coordinate
        representation and the exact PyBullet object pose at release; no
        rounding, tolerance, or approximate comparison is used.

        On a cache miss, the original 240-step settling simulation is executed
        unchanged. On a cache hit, the already computed settled pose is
        restored and the object is frozen exactly as after the original
        simulation.

        No collision tolerance is introduced.
        """
        if object_id is None:
            return

        release_position, release_orientation = (
            p.getBasePositionAndOrientation(object_id)
        )

        cache_key = (
            int(object_id),
            self.joint_configuration_key(joint_solution),
            tuple(float(value) for value in release_position),
            tuple(float(value) for value in release_orientation),
            str(gripper_state),
            float(mass),
            int(steps),
        )

        cached_settled_pose = self._release_settle_cache.get(
            cache_key
        )

        if cached_settled_pose is not None:
            settled_position, settled_orientation = (
                cached_settled_pose
            )

            p.resetBasePositionAndOrientation(
                object_id,
                settled_position,
                settled_orientation,
            )
            p.resetBaseVelocity(
                object_id,
                linearVelocity=[0.0, 0.0, 0.0],
                angularVelocity=[0.0, 0.0, 0.0],
            )
            p.changeDynamics(
                object_id,
                -1,
                mass=0.0,
            )
            p.performCollisionDetection()
            return

        p.changeDynamics(
            object_id,
            -1,
            mass=mass,
            lateralFriction=0.8,
            restitution=0.0,
            linearDamping=0.04,
            angularDamping=0.04,
        )

        p.resetBaseVelocity(
            object_id,
            linearVelocity=[0.0, 0.0, 0.0],
            angularVelocity=[0.0, 0.0, 0.0],
        )

        for _ in range(steps):
            # Lock robot pose before the physics step.
            self.set_arm_joints(
                robot_id=robot_id,
                joint_values=joint_solution,
            )
            self.apply_gripper_state(
                robot_id,
                gripper_state,
            )

            p.stepSimulation()

            # Re-lock immediately after the step so gravity/dynamics cannot
            # alter the robot configuration.
            self.set_arm_joints(
                robot_id=robot_id,
                joint_values=joint_solution,
            )
            self.apply_gripper_state(
                robot_id,
                gripper_state,
            )

        # Freeze the cube at the settled pose for the subsequent retreat
        # validation. The environment remains kinematic/deterministic again.
        p.resetBaseVelocity(
            object_id,
            linearVelocity=[0.0, 0.0, 0.0],
            angularVelocity=[0.0, 0.0, 0.0],
        )
        p.changeDynamics(
            object_id,
            -1,
            mass=0.0,
        )
        p.performCollisionDetection()

        settled_position, settled_orientation = (
            p.getBasePositionAndOrientation(object_id)
        )

        self._release_settle_cache[cache_key] = (
            tuple(float(value) for value in settled_position),
            tuple(float(value) for value in settled_orientation),
        )

    def check_carried_object_collision(
        self,
        carried_object_state,
        object_ids,
        object_types,
        allowed_objects=None,
        debug_context=None,
        *,
        collision_detection_is_current=False,
    ):
        """
        Check the carried task object against the environment.

        No distance tolerance is used. A collision is reported only when
        PyBullet returns a strictly negative contact distance.

        Robot-vs-carried-object contact is handled separately: while grasped,
        the task object is intentionally in contact with the gripper, so this
        method checks only the carried object against scene objects.
        """
        if carried_object_state is None:
            return {
                "collision_free": True,
                "collisions": [],
                "collision_details": [],
            }

        if allowed_objects is None:
            allowed_objects = []

        if not collision_detection_is_current:
            p.performCollisionDetection()

        carried_object_id = carried_object_state["object_id"]
        carried_object_name = carried_object_state["object_name"]

        collisions = []
        collision_details = []

        for environment_name, environment_id in object_ids.items():
            if environment_id == carried_object_id:
                continue

            if environment_name in allowed_objects:
                continue

            environment_type = object_types.get(environment_name)

            points = p.getClosestPoints(
                bodyA=carried_object_id,
                bodyB=environment_id,
                distance=0.0,
            )

            for cp in points:
                distance = cp[8]

                if distance >= 0.0:
                    continue

                collision_label = (
                    f"carried_object:{carried_object_name}->{environment_name}"
                )

                detail = {
                    "type": "carried_object_environment_collision",
                    "carried_object_name": carried_object_name,
                    "environment_object_name": environment_name,
                    "environment_object_type": environment_type,
                    "carried_object_link_index": cp[3],
                    "environment_link_index": cp[4],
                    "distance": distance,
                }

                collision_details.append(detail)

                if collision_label not in collisions:
                    collisions.append(collision_label)

                if self.debug_collisions:
                    print(
                        f"[CARRIED OBJECT COLLISION DEBUG] "
                        f"layout={self.debug_label} | "
                        f"context={debug_context} | "
                        f"{carried_object_name} -> "
                        f"{environment_name}({environment_type}) | "
                        f"distance={distance:.5f}"
                    )

                break

        return {
            "collision_free": len(collisions) == 0,
            "collisions": collisions,
            "collision_details": collision_details,
        }

    def combine_collision_results(self, *results):
        collisions = []
        collision_details = []

        for result in results:
            if not result:
                continue

            for collision in result.get("collisions", []):
                if collision not in collisions:
                    collisions.append(collision)

            collision_details.extend(
                result.get("collision_details", [])
            )

        return {
            "collision_free": len(collisions) == 0,
            "collisions": collisions,
            "collision_details": collision_details,
        }

    def find_robot_base(self, layout):
        for obj in layout["objects"]:
            if obj.get("object_type") == "robot_base":
                return obj
        return None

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
        from_joints = from_waypoint["joint_solution"]
        to_joints = to_waypoint["joint_solution"]

        for step in range(1, num_steps + 1):
            alpha = step / num_steps

            interpolated_joints = [
                (1.0 - alpha) * q_start + alpha * q_end
                for q_start, q_end in zip(from_joints, to_joints)
            ]

            self.set_arm_joints(
                robot_id=robot_id,
                joint_values=interpolated_joints,
            )

            # Match the original validator semantics: during a segment use the
            # gripper state of the FROM waypoint.
            self.apply_gripper_state(
                robot_id,
                from_waypoint["gripper"],
            )

            if carried_object_state is not None:
                self.update_carried_object_pose(
                    robot_id=robot_id,
                    carried_object_state=carried_object_state,
                )

            allowed_objects = list(
                from_waypoint.get("allowed_objects", [])
            )

            # While the cube is grasped, robot-cube contact is intentional.
            # Therefore do not treat the carried task object as an external
            # obstacle to the robot itself.
            if carried_object_state is not None:
                carried_object_name = carried_object_state["object_name"]
                if carried_object_name not in allowed_objects:
                    allowed_objects.append(carried_object_name)

            robot_collision_result = self.check_collision(
                robot_id,
                object_ids,
                object_types,
                allowed_objects=allowed_objects,
                debug_context=(
                    f"segment={from_waypoint['name']}->{to_waypoint['name']} "
                    f"step={step}/{num_steps}"
                ),
            )

            carried_collision_result = self.check_carried_object_collision(
                carried_object_state=carried_object_state,
                object_ids=object_ids,
                object_types=object_types,
                allowed_objects=from_waypoint.get("allowed_objects", []),
                debug_context=(
                    f"segment={from_waypoint['name']}->{to_waypoint['name']} "
                    f"step={step}/{num_steps}"
                ),
            )

            collision_result = self.combine_collision_results(
                robot_collision_result,
                carried_collision_result,
            )

            if not collision_result["collision_free"]:
                return {
                    "from": from_waypoint["name"],
                    "to": to_waypoint["name"],
                    "segment_ok": False,
                    "failed_step": step,
                    "failed_alpha": alpha,
                    "collisions": collision_result["collisions"],
                    "collision_details": collision_result.get(
                        "collision_details",
                        [],
                    ),
                    "carried_object_collision_free": (
                        carried_collision_result["collision_free"]
                    ),
                    "carried_object_collisions": (
                        carried_collision_result["collisions"]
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

    def build_home_candidate(self, name):
        """
        Build the fixed start/end home state used by the cycle-time graph.

        Home is a joint-space state, not an IK target. The exact configured
        six-joint coordinates are used at both the beginning and the end.
        """
        return {
            "name": name,
            "position": None,
            "grasp_point": None,
            "place_point": None,
            "gripper": "open",
            "allowed_objects": [],
            "joint_solution": [
                float(value)
                for value in self.robot_config.home_joints
            ],
            "branch_index": None,
            "ik_error": None,
        }

    def validate_home_start_configuration(
        self,
        robot_id,
        home_candidate,
        object_ids,
        object_types,
        cube_id,
        cube_original_position,
        cube_original_orientation,
    ):
        """Check the exact initial home configuration against the scene."""
        self.reset_task_object(
            cube_id,
            cube_original_position,
            cube_original_orientation,
        )

        self.set_arm_joints(
            robot_id,
            home_candidate["joint_solution"],
        )
        self.apply_gripper_state(
            robot_id,
            home_candidate["gripper"],
        )

        return self.check_collision(
            robot_id=robot_id,
            object_ids=object_ids,
            object_types=object_types,
            allowed_objects=[],
            debug_context="home_start",
        )

    def validate_return_home_edge(
        self,
        robot_id,
        state,
        home_candidate,
        object_ids,
        object_types,
        cube_id,
        cube_original_position,
        cube_original_orientation,
    ):
        """
        Reconstruct the released-object state and validate retreat -> home.

        The cube is released and settled exactly as for open_gripper -> retreat.
        The return motion is then checked with no task/target contact allowed.
        """
        carried_state = state.get("carried_state")

        if carried_state is None:
            return {
                "from": state["candidate"]["name"],
                "to": home_candidate["name"],
                "segment_ok": False,
                "failed_step": None,
                "failed_alpha": None,
                "collisions": [],
                "collision_details": [],
                "carried_object_collision_free": True,
                "carried_object_collisions": [],
                "num_steps": 10,
                "reason": (
                    "missing carried-object state required "
                    "to reconstruct the released cube"
                ),
            }

        open_candidate = next(
            (
                candidate
                for candidate in reversed(state["path"])
                if candidate["name"] == "open_gripper"
            ),
            None,
        )

        if open_candidate is None:
            return {
                "from": state["candidate"]["name"],
                "to": home_candidate["name"],
                "segment_ok": False,
                "failed_step": None,
                "failed_alpha": None,
                "collisions": [],
                "collision_details": [],
                "carried_object_collision_free": True,
                "carried_object_collisions": [],
                "num_steps": 10,
                "reason": (
                    "open_gripper configuration not found "
                    "in the selected path"
                ),
            }

        self.reset_task_object(
            cube_id,
            cube_original_position,
            cube_original_orientation,
        )

        self.set_arm_joints(
            robot_id,
            open_candidate["joint_solution"],
        )
        self.update_carried_object_pose(
            robot_id=robot_id,
            carried_object_state=carried_state,
        )
        self.apply_gripper_state(robot_id, "open")

        self.settle_released_object(
            robot_id=robot_id,
            object_id=cube_id,
            joint_solution=open_candidate["joint_solution"],
            gripper_state="open",
        )

        retreat_candidate = dict(state["candidate"])
        retreat_candidate["allowed_objects"] = []

        self.set_arm_joints(
            robot_id,
            retreat_candidate["joint_solution"],
        )
        self.apply_gripper_state(robot_id, "open")

        retreat_collision = self.check_collision(
            robot_id=robot_id,
            object_ids=object_ids,
            object_types=object_types,
            allowed_objects=[],
            debug_context="retreat_before_return_home",
        )

        if not retreat_collision["collision_free"]:
            return {
                "from": retreat_candidate["name"],
                "to": home_candidate["name"],
                "segment_ok": False,
                "failed_step": 0,
                "failed_alpha": 0.0,
                "collisions": retreat_collision["collisions"],
                "collision_details": retreat_collision.get(
                    "collision_details", []
                ),
                "carried_object_collision_free": True,
                "carried_object_collisions": [],
                "num_steps": 10,
                "reason": (
                    "retreat configuration collides after object release"
                ),
            }

        return self.validate_segment_motion(
            robot_id=robot_id,
            from_waypoint=retreat_candidate,
            to_waypoint=home_candidate,
            object_ids=object_ids,
            object_types=object_types,
            carried_object_state=None,
            num_steps=10,
        )

    def validate(self, layout):
        """
        Validate the complete pick-and-place using analytical multi-branch UR5e
        IK and the existing waypoint/segment collision model.

        Pipeline:
          analytical IK branches
          -> exact URDF joint-limit filtering
          -> endpoint collision filtering
          -> q + 2*k*pi continuity selection
          -> layered sequence search
          -> joint-space segment validation

        PyBullet is retained for geometry, collision detection, Jacobians, and
        release settling; it is no longer the inverse-kinematics solver.
        """
        self.connect()

        try:
            p.loadURDF("plane.urdf")

            robot_base = self.find_robot_base(
                layout
            )

            if robot_base is None:
                return {
                    "motion_feasible": False,
                    "failure_reasons": [
                        "Missing robot_base"
                    ],
                    "waypoint_results": [],
                    "segment_results": [],
                    "manipulability_metrics": (
                        self.aggregate_manipulability_metrics(
                            []
                        )
                    ),
                    "cycle_time_s": None,
                    "task_cycle_time_s": None,
                    "home_to_pre_grasp_time_s": None,
                    "retreat_to_home_time_s": None,
                    "cycle_time_model": (
                        self.cycle_time_model_metadata()
                    ),
                }

            robot_base_position = robot_base.get(
                "position",
                self.robot_config.base_position
                or [0.0, 0.0, 0.0],
            )

            robot_base_orientation_rpy = robot_base.get(
                "orientation",
                self.robot_config.base_orientation_rpy
                or [0.0, 0.0, 0.0],
            )

            robot_id = p.loadURDF(
                self.robot_config.urdf_path,
                basePosition=robot_base_position,
                baseOrientation=p.getQuaternionFromEuler(
                    robot_base_orientation_rpy
                ),
                useFixedBase=True,
                flags=(
                    p.URDF_USE_SELF_COLLISION_EXCLUDE_PARENT
                ),
            )

            self.reset_robot_home(
                robot_id
            )

            cube = self.find_object(
                layout,
                "task_object",
            )

            target_area = self.find_object(
                layout,
                "target_area",
            )

            if cube is None or target_area is None:
                return {
                    "motion_feasible": False,
                    "failure_reasons": [
                        "Missing task_object or target_area"
                    ],
                    "waypoint_results": [],
                    "segment_results": [],
                    "manipulability_metrics": (
                        self.aggregate_manipulability_metrics(
                            []
                        )
                    ),
                    "cycle_time_s": None,
                    "task_cycle_time_s": None,
                    "home_to_pre_grasp_time_s": None,
                    "retreat_to_home_time_s": None,
                    "cycle_time_model": (
                        self.cycle_time_model_metadata()
                    ),
                }

            waypoints = self.build_waypoints(
                cube,
                target_area,
            )

            object_ids, object_types = (
                self.load_scene_objects(
                    layout
                )
            )

            cube_name = cube.get(
                "object_name",
                "task_object",
            )

            cube_id = object_ids.get(
                cube_name
            )

            if cube_id is None:
                return {
                    "motion_feasible": False,
                    "failure_reasons": [
                        "Missing PyBullet body for "
                        f"task object '{cube_name}'"
                    ],
                    "waypoint_results": [],
                    "segment_results": [],
                    "manipulability_metrics": (
                        self.aggregate_manipulability_metrics(
                            []
                        )
                    ),
                    "cycle_time_s": None,
                    "task_cycle_time_s": None,
                    "home_to_pre_grasp_time_s": None,
                    "retreat_to_home_time_s": None,
                    "cycle_time_model": (
                        self.cycle_time_model_metadata()
                    ),
                }

            (
                cube_original_position,
                cube_original_orientation,
            ) = p.getBasePositionAndOrientation(
                cube_id
            )

            t_world_base = origin_transform(
                robot_base_position,
                robot_base_orientation_rpy,
            )

            joint_limits = self.get_arm_joint_limits(
                robot_id
            )

            home_start = self.build_home_candidate(
                "home_start"
            )
            home_end = self.build_home_candidate(
                "home_end"
            )

            home_start_collision = (
                self.validate_home_start_configuration(
                    robot_id=robot_id,
                    home_candidate=home_start,
                    object_ids=object_ids,
                    object_types=object_types,
                    cube_id=cube_id,
                    cube_original_position=(
                        cube_original_position
                    ),
                    cube_original_orientation=(
                        cube_original_orientation
                    ),
                )
            )

            if not home_start_collision[
                "collision_free"
            ]:
                return {
                    "motion_feasible": False,
                    "failure_reasons": [
                        "home_start: collision in exact "
                        "configured home state with "
                        f"{home_start_collision['collisions']}"
                    ],
                    "waypoint_results": [],
                    "segment_results": [],
                    "manipulability_metrics": (
                        self.aggregate_manipulability_metrics(
                            []
                        )
                    ),
                    "cycle_time_s": None,
                    "task_cycle_time_s": None,
                    "home_to_pre_grasp_time_s": None,
                    "retreat_to_home_time_s": None,
                    "cycle_time_model": (
                        self.cycle_time_model_metadata()
                    ),
                }

            # ----------------------------------------------------------
            # ANALYTICAL IK CANDIDATE LAYERS
            # ----------------------------------------------------------
            candidate_layers = []
            diagnostics = []

            for waypoint in waypoints:
                self.reset_task_object(
                    cube_id,
                    cube_original_position,
                    cube_original_orientation,
                )

                candidates, diagnostic = (
                    self.build_analytic_waypoint_candidates(
                        robot_id=robot_id,
                        waypoint=waypoint,
                        object_ids=object_ids,
                        object_types=object_types,
                        t_world_base=t_world_base,
                        joint_limits=joint_limits,
                    )
                )

                candidate_layers.append(
                    candidates
                )
                diagnostics.append(
                    diagnostic
                )

            empty_layer_indices = [
                index
                for index, layer in enumerate(
                    candidate_layers
                )
                if len(layer) == 0
            ]

            if empty_layer_indices:
                waypoint_results = (
                    self.build_waypoint_results_from_diagnostics(
                        robot_id=robot_id,
                        waypoints=waypoints,
                        candidate_layers=candidate_layers,
                        diagnostics=diagnostics,
                    )
                )

                failure_reasons = []

                for index in empty_layer_indices:
                    waypoint = waypoints[index]
                    diagnostic = diagnostics[index]

                    if not diagnostic["reachable"]:
                        failure_reasons.append(
                            f"{waypoint['name']}: no analytical "
                            "IK branch inside the exact URDF "
                            "joint limits"
                        )
                    else:
                        failure_reasons.append(
                            f"{waypoint['name']}: no collision-free "
                            "analytical IK branch with "
                            f"collisions={diagnostic['collisions']}"
                        )

                return {
                    "motion_feasible": False,
                    "failure_reasons": failure_reasons,
                    "waypoint_results": waypoint_results,
                    "segment_results": [],
                    "manipulability_metrics": (
                        self.aggregate_manipulability_metrics(
                            waypoint_results
                        )
                    ),
                    "cycle_time_s": None,
                    "task_cycle_time_s": None,
                    "home_to_pre_grasp_time_s": None,
                    "retreat_to_home_time_s": None,
                    "cycle_time_model": (
                        self.cycle_time_model_metadata()
                    ),
                }

            # ----------------------------------------------------------
            # HOME_START -> PRE_GRASP
            # ----------------------------------------------------------
            states = {}
            first_failed_initial_segment = None

            for geometric_candidate in candidate_layers[0]:
                initial_configuration = (
                    self.closest_equivalent_configuration(
                        geometric_candidate[
                            "joint_solution"
                        ],
                        home_start[
                            "joint_solution"
                        ],
                        joint_limits,
                    )
                )

                if initial_configuration is None:
                    continue

                candidate = dict(
                    geometric_candidate
                )
                candidate["joint_solution"] = list(
                    initial_configuration
                )

                initial_segment = (
                    self.validate_analytic_edge(
                        robot_id=robot_id,
                        from_candidate=home_start,
                        to_candidate=candidate,
                        object_ids=object_ids,
                        object_types=object_types,
                        cube_id=cube_id,
                        cube_original_position=(
                            cube_original_position
                        ),
                        cube_original_orientation=(
                            cube_original_orientation
                        ),
                        carried_object_state=None,
                    )
                )

                initial_segment.update(
                    self.estimate_segment_motion_time(
                        home_start[
                            "joint_solution"
                        ],
                        candidate[
                            "joint_solution"
                        ],
                    )
                )

                if not initial_segment[
                    "segment_ok"
                ]:
                    if first_failed_initial_segment is None:
                        first_failed_initial_segment = (
                            initial_segment
                        )
                    continue

                key = (
                    self.joint_configuration_key(
                        candidate[
                            "joint_solution"
                        ]
                    ),
                    None,
                )

                initial_cycle_time_s = (
                    initial_segment[
                        "estimated_motion_time_s"
                    ]
                )

                if (
                    key in states
                    and states[key][
                        "cycle_time_s"
                    ]
                    <= initial_cycle_time_s
                ):
                    continue

                states[key] = {
                    "candidate": candidate,
                    "path": [candidate],
                    "carried_state": None,
                    "grasp_branch": None,
                    "segments": [
                        initial_segment
                    ],
                    "cycle_time_s": (
                        initial_cycle_time_s
                    ),
                }

            if not states:
                waypoint_results = (
                    self.build_waypoint_results_from_diagnostics(
                        robot_id=robot_id,
                        waypoints=waypoints,
                        candidate_layers=candidate_layers,
                        diagnostics=diagnostics,
                    )
                )

                segment_results = []

                if first_failed_initial_segment is not None:
                    segment_results.append(
                        first_failed_initial_segment
                    )
                    failure_reasons = [
                        "home_start -> pre_grasp: no "
                        "collision-free analytical branch "
                        "transition; example collisions="
                        f"{first_failed_initial_segment.get('collisions', [])}"
                    ]
                else:
                    failure_reasons = [
                        "home_start -> pre_grasp: no valid "
                        "initial joint representation inside "
                        "the exact URDF limits"
                    ]

                return {
                    "motion_feasible": False,
                    "failure_reasons": failure_reasons,
                    "waypoint_results": waypoint_results,
                    "segment_results": segment_results,
                    "manipulability_metrics": (
                        self.aggregate_manipulability_metrics(
                            waypoint_results
                        )
                    ),
                    "cycle_time_s": None,
                    "task_cycle_time_s": None,
                    "home_to_pre_grasp_time_s": None,
                    "retreat_to_home_time_s": None,
                    "cycle_time_model": (
                        self.cycle_time_model_metadata()
                    ),
                }

            for layer_index in range(
                1,
                len(candidate_layers),
            ):
                previous_waypoint_name = (
                    waypoints[
                        layer_index - 1
                    ]["name"]
                )

                current_waypoint_name = (
                    waypoints[
                        layer_index
                    ]["name"]
                )

                transition = (
                    previous_waypoint_name,
                    current_waypoint_name,
                )

                previous_states = states
                new_states = {}
                first_failed_segment = None

                for state in previous_states.values():
                    from_candidate = state[
                        "candidate"
                    ]

                    to_candidates = (
                        self.make_transition_candidates(
                            geometric_candidates=(
                                candidate_layers[
                                    layer_index
                                ]
                            ),
                            from_candidate=from_candidate,
                            transition=transition,
                            joint_limits=joint_limits,
                        )
                    )

                    for to_candidate in to_candidates:
                        carried_state = state[
                            "carried_state"
                        ]

                        if (
                            current_waypoint_name
                            == "close_gripper"
                        ):
                            carried_state = (
                                self.make_carried_state(
                                    robot_id=robot_id,
                                    close_candidate=(
                                        to_candidate
                                    ),
                                    cube_id=cube_id,
                                    cube_name=cube_name,
                                    cube_original_position=(
                                        cube_original_position
                                    ),
                                    cube_original_orientation=(
                                        cube_original_orientation
                                    ),
                                )
                            )

                        segment_result = (
                            self.validate_analytic_edge(
                                robot_id=robot_id,
                                from_candidate=(
                                    from_candidate
                                ),
                                to_candidate=to_candidate,
                                object_ids=object_ids,
                                object_types=object_types,
                                cube_id=cube_id,
                                cube_original_position=(
                                    cube_original_position
                                ),
                                cube_original_orientation=(
                                    cube_original_orientation
                                ),
                                carried_object_state=(
                                    carried_state
                                ),
                            )
                        )

                        segment_result.update(
                            self.estimate_segment_motion_time(
                                from_candidate[
                                    "joint_solution"
                                ],
                                to_candidate[
                                    "joint_solution"
                                ],
                            )
                        )

                        if not segment_result[
                            "segment_ok"
                        ]:
                            if first_failed_segment is None:
                                first_failed_segment = (
                                    segment_result
                                )
                            continue

                        grasp_branch = state.get(
                            "grasp_branch"
                        )

                        if (
                            current_waypoint_name
                            == "close_gripper"
                        ):
                            grasp_branch = (
                                to_candidate[
                                    "branch_index"
                                ]
                            )

                        new_key = (
                            self.joint_configuration_key(
                                to_candidate[
                                    "joint_solution"
                                ]
                            ),
                            grasp_branch,
                        )

                        new_cycle_time_s = (
                            state["cycle_time_s"]
                            + segment_result[
                                "estimated_motion_time_s"
                            ]
                        )

                        if (
                            new_key in new_states
                            and new_states[new_key][
                                "cycle_time_s"
                            ]
                            <= new_cycle_time_s
                        ):
                            continue

                        new_states[new_key] = {
                            "candidate": to_candidate,
                            "path": (
                                state["path"]
                                + [to_candidate]
                            ),
                            "carried_state": (
                                carried_state
                            ),
                            "grasp_branch": (
                                grasp_branch
                            ),
                            "segments": (
                                state["segments"]
                                + [segment_result]
                            ),
                            "cycle_time_s": (
                                new_cycle_time_s
                            ),
                        }

                states = new_states

                if not states:
                    waypoint_results = (
                        self.build_waypoint_results_from_diagnostics(
                            robot_id=robot_id,
                            waypoints=waypoints,
                            candidate_layers=candidate_layers,
                            diagnostics=diagnostics,
                        )
                    )

                    partial_state = next(
                        iter(previous_states.values()),
                        None,
                    )

                    segment_results = (
                        list(partial_state["segments"])
                        if partial_state is not None
                        else []
                    )

                    if first_failed_segment is not None:
                        segment_results.append(
                            first_failed_segment
                        )
                        failure_reasons = [
                            f"{previous_waypoint_name} -> "
                            f"{current_waypoint_name}: no "
                            "collision-free analytical branch "
                            "transition; example collisions="
                            f"{first_failed_segment.get('collisions', [])}"
                        ]
                    else:
                        segment_results.append(
                            {
                                "from": previous_waypoint_name,
                                "to": current_waypoint_name,
                                "segment_ok": False,
                                "failed_step": None,
                                "failed_alpha": None,
                                "collisions": [],
                                "collision_details": [],
                                "carried_object_collision_free": True,
                                "carried_object_collisions": [],
                                "num_steps": 10,
                                "reason": (
                                    "no compatible analytical "
                                    "branch transition"
                                ),
                            }
                        )
                        failure_reasons = [
                            f"{previous_waypoint_name} -> "
                            f"{current_waypoint_name}: no "
                            "compatible analytical branch "
                            "transition"
                        ]

                    return {
                        "motion_feasible": False,
                        "failure_reasons": failure_reasons,
                        "waypoint_results": waypoint_results,
                        "segment_results": segment_results,
                        "manipulability_metrics": (
                            self.aggregate_manipulability_metrics(
                                waypoint_results
                            )
                        ),
                        "cycle_time_s": None,
                        "task_cycle_time_s": None,
                        "home_to_pre_grasp_time_s": None,
                        "retreat_to_home_time_s": None,
                        "cycle_time_model": (
                            self.cycle_time_model_metadata()
                        ),
                    }

            # ----------------------------------------------------------
            # RETREAT -> HOME_END
            #
            # Evaluate this edge for every surviving state before choosing
            # the optimum. The objective is therefore the complete validated
            # HOME -> task -> HOME time.
            # ----------------------------------------------------------
            completed_states = []
            first_failed_return_segment = None

            for state in states.values():
                return_segment = (
                    self.validate_return_home_edge(
                        robot_id=robot_id,
                        state=state,
                        home_candidate=home_end,
                        object_ids=object_ids,
                        object_types=object_types,
                        cube_id=cube_id,
                        cube_original_position=(
                            cube_original_position
                        ),
                        cube_original_orientation=(
                            cube_original_orientation
                        ),
                    )
                )

                return_segment.update(
                    self.estimate_segment_motion_time(
                        state["candidate"][
                            "joint_solution"
                        ],
                        home_end[
                            "joint_solution"
                        ],
                    )
                )

                if not return_segment[
                    "segment_ok"
                ]:
                    if first_failed_return_segment is None:
                        first_failed_return_segment = (
                            return_segment
                        )
                    continue

                completed_state = dict(state)
                completed_state["segments"] = (
                    state["segments"]
                    + [return_segment]
                )
                completed_state["cycle_time_s"] = (
                    state["cycle_time_s"]
                    + return_segment[
                        "estimated_motion_time_s"
                    ]
                )
                completed_states.append(
                    completed_state
                )

            if not completed_states:
                partial_state = min(
                    states.values(),
                    key=lambda state: (
                        state["cycle_time_s"]
                    ),
                )

                waypoint_results = (
                    self.build_waypoint_results_from_path(
                        robot_id=robot_id,
                        path=partial_state["path"],
                    )
                )

                segment_results = list(
                    partial_state["segments"]
                )

                if first_failed_return_segment is not None:
                    segment_results.append(
                        first_failed_return_segment
                    )
                    failure_reasons = [
                        "retreat -> home_end: no "
                        "collision-free return transition; "
                        "example collisions="
                        f"{first_failed_return_segment.get('collisions', [])}"
                    ]
                else:
                    failure_reasons = [
                        "retreat -> home_end: no valid return transition"
                    ]

                return {
                    "motion_feasible": False,
                    "failure_reasons": failure_reasons,
                    "waypoint_results": waypoint_results,
                    "segment_results": segment_results,
                    "manipulability_metrics": (
                        self.aggregate_manipulability_metrics(
                            waypoint_results
                        )
                    ),
                    "cycle_time_s": None,
                    "task_cycle_time_s": None,
                    "home_to_pre_grasp_time_s": None,
                    "retreat_to_home_time_s": None,
                    "cycle_time_model": (
                        self.cycle_time_model_metadata()
                    ),
                }

            final_state = min(
                completed_states,
                key=lambda state: (
                    state["cycle_time_s"]
                ),
            )

            waypoint_results = (
                self.build_waypoint_results_from_path(
                    robot_id=robot_id,
                    path=final_state["path"],
                )
            )

            manipulability_metrics = (
                self.aggregate_manipulability_metrics(
                    waypoint_results
                )
            )

            segment_results = list(
                final_state["segments"]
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

            task_cycle_time_s = float(
                final_state["cycle_time_s"]
                - home_to_pre_grasp_time_s
                - retreat_to_home_time_s
            )

            return {
                "motion_feasible": True,
                "failure_reasons": [],
                "waypoint_results": waypoint_results,
                "segment_results": segment_results,
                "manipulability_metrics": (
                    manipulability_metrics
                ),
                "cycle_time_s": float(
                    final_state["cycle_time_s"]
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
                "cycle_time_model": (
                    self.cycle_time_model_metadata()
                ),
            }

        finally:
            self.disconnect()

