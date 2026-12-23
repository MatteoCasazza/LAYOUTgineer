import numpy as np

from thesis.kinematics.ur5e_kinematics import (
    origin_transform,
)


OPTIMIZED_RESOURCES = (
    "robot",
    "station_A",
    "station_B",
    "station_C",
    "tray",
)


def pose_spec_to_transform(pose_spec):
    """
    Convert an explicit 6D pose specification into a homogeneous transform.

    Expected format:
        {
            "position": [x, y, z],
            "orientation_rpy": [roll, pitch, yaw],
        }

    No rounding, tolerance, or approximate conversion is introduced.
    """
    position = pose_spec["position"]
    orientation_rpy = pose_spec["orientation_rpy"]

    if len(position) != 3:
        raise ValueError(
            "Pose position must contain exactly 3 values."
        )

    if len(orientation_rpy) != 3:
        raise ValueError(
            "Pose orientation_rpy must contain exactly 3 values."
        )

    return origin_transform(
        [float(value) for value in position],
        [float(value) for value in orientation_rpy],
    )


def transform_to_payload(transform):
    """
    Convert a homogeneous transform into a plain Python representation.

    The returned nested lists are suitable for logging / serialization.
    No rounding is applied.
    """
    matrix = np.asarray(
        transform,
        dtype=float,
    )

    if matrix.shape != (4, 4):
        raise ValueError(
            "Expected a 4x4 homogeneous transform."
        )

    return [
        [
            float(value)
            for value in row
        ]
        for row in matrix
    ]


def resolve_optimized_resource_transform(
    resource_definition,
    candidate_pose,
):
    """
    Resolve one optimized resource.

    Candidate controls:
        x, y, yaw

    Benchmark definition fixes:
        z, roll, pitch

    The benchmark_definition therefore contains a fixed_pose whose
    x, y, and yaw entries are placeholders and are not optimization
    variables.
    """
    fixed_pose = resource_definition["fixed_pose"]

    fixed_position = fixed_pose["position"]
    fixed_orientation = fixed_pose["orientation_rpy"]

    if len(fixed_position) != 3:
        raise ValueError(
            "Resource fixed position must contain exactly 3 values."
        )

    if len(fixed_orientation) != 3:
        raise ValueError(
            "Resource fixed orientation must contain exactly 3 values."
        )

    position = [
        float(candidate_pose["x"]),
        float(candidate_pose["y"]),
        float(fixed_position[2]),
    ]

    orientation_rpy = [
        float(fixed_orientation[0]),
        float(fixed_orientation[1]),
        float(candidate_pose["yaw"]),
    ]

    return origin_transform(
        position,
        orientation_rpy,
    )


def require_candidate_resources(candidate):
    """
    Check only candidate schema completeness.

    This is not a geometric or physical feasibility test.
    """
    for resource_name in OPTIMIZED_RESOURCES:
        if resource_name not in candidate:
            raise ValueError(
                f"Missing optimized resource: {resource_name!r}"
            )

        resource_pose = candidate[resource_name]

        for variable_name in (
            "x",
            "y",
            "yaw",
        ):
            if variable_name not in resource_pose:
                raise ValueError(
                    f"Missing {variable_name!r} for "
                    f"{resource_name!r}"
                )


def resolve_candidate(
    benchmark_definition,
    candidate,
):
    """
    Resolve a 15-variable industrial-kitting layout candidate.

    This function performs geometry only.

    It does NOT evaluate:
        - IK
        - collisions
        - motion feasibility
        - work-cell area
        - cycle time
        - objective J
        - layout-domain constraints

    Output is separated into:
        resolved_scene:
            physical resources and source components

        resolved_task:
            semantic task frames, goal object poses,
            grasp TCP poses, and place TCP poses
    """
    require_candidate_resources(
        candidate
    )

    resource_definitions = (
        benchmark_definition[
            "resources"
        ]
    )

    component_definitions = (
        benchmark_definition[
            "components"
        ]
    )

    slot_definitions = (
        benchmark_definition[
            "tray_slots"
        ]
    )

    task_sequence = (
        benchmark_definition[
            "task_sequence"
        ]
    )

    # ------------------------------------------------------------
    # Resolve the five optimized physical resources.
    # ------------------------------------------------------------

    resource_world_transforms = {}

    for resource_name in OPTIMIZED_RESOURCES:
        if resource_name not in resource_definitions:
            raise ValueError(
                f"Missing resource definition for "
                f"{resource_name!r}"
            )

        resource_world_transforms[
            resource_name
        ] = resolve_optimized_resource_transform(
            resource_definition=(
                resource_definitions[
                    resource_name
                ]
            ),
            candidate_pose=(
                candidate[
                    resource_name
                ]
            ),
        )

    # ------------------------------------------------------------
    # Resolve source components relative to their stations.
    #
    # T_world_object
    # =
    # T_world_station
    # @
    # T_station_object
    # ------------------------------------------------------------

    component_world_transforms = {}

    for (
        component_name,
        component_definition,
    ) in component_definitions.items():

        source_resource = (
            component_definition[
                "source_resource"
            ]
        )

        if (
            source_resource
            not in resource_world_transforms
        ):
            raise ValueError(
                f"Unknown source resource "
                f"{source_resource!r} for "
                f"{component_name!r}"
            )

        t_world_source = (
            resource_world_transforms[
                source_resource
            ]
        )

        t_source_object = (
            pose_spec_to_transform(
                component_definition[
                    "pose_in_source"
                ]
            )
        )

        component_world_transforms[
            component_name
        ] = (
            t_world_source
            @ t_source_object
        )

    # ------------------------------------------------------------
    # Resolve tray slots and desired final object poses.
    #
    # T_world_slot
    # =
    # T_world_tray
    # @
    # T_tray_slot
    #
    # T_world_object_goal
    # =
    # T_world_slot
    # @
    # T_slot_object_goal
    # ------------------------------------------------------------

    t_world_tray = (
        resource_world_transforms[
            "tray"
        ]
    )

    slot_world_transforms = {}
    goal_object_world_transforms = {}

    for (
        slot_name,
        slot_definition,
    ) in slot_definitions.items():

        t_tray_slot = (
            pose_spec_to_transform(
                slot_definition[
                    "pose_in_tray"
                ]
            )
        )

        t_slot_object_goal = (
            pose_spec_to_transform(
                slot_definition[
                    "object_goal_pose_in_slot"
                ]
            )
        )

        t_world_slot = (
            t_world_tray
            @ t_tray_slot
        )

        t_world_object_goal = (
            t_world_slot
            @ t_slot_object_goal
        )

        slot_world_transforms[
            slot_name
        ] = t_world_slot

        goal_object_world_transforms[
            slot_name
        ] = t_world_object_goal

    # ------------------------------------------------------------
    # Resolve task-level grasp and place TCP poses.
    #
    # The same object->TCP grasp transform is used at pickup
    # and at the desired final object pose:
    #
    # T_world_tcp_grasp
    # =
    # T_world_object_source
    # @
    # T_object_tcp_grasp
    #
    # T_world_tcp_place
    # =
    # T_world_object_goal
    # @
    # T_object_tcp_grasp
    # ------------------------------------------------------------

    resolved_sequence = []

    for task_index, task in enumerate(
        task_sequence,
        start=1,
    ):
        component_name = task[
            "component"
        ]

        destination_slot = task[
            "destination_slot"
        ]

        if (
            component_name
            not in component_definitions
        ):
            raise ValueError(
                f"Unknown component "
                f"{component_name!r}"
            )

        if (
            destination_slot
            not in slot_definitions
        ):
            raise ValueError(
                f"Unknown destination slot "
                f"{destination_slot!r}"
            )

        component_definition = (
            component_definitions[
                component_name
            ]
        )

        manipulation = (
            component_definition[
                "manipulation"
            ]
        )

        t_object_tcp_grasp = (
            pose_spec_to_transform(
                manipulation[
                    "grasp_tcp_in_object"
                ]
            )
        )

        t_world_object_source = (
            component_world_transforms[
                component_name
            ]
        )

        t_world_object_goal = (
            goal_object_world_transforms[
                destination_slot
            ]
        )

        t_world_tcp_grasp = (
            t_world_object_source
            @ t_object_tcp_grasp
        )

        t_world_tcp_place = (
            t_world_object_goal
            @ t_object_tcp_grasp
        )

        resolved_sequence.append(
            {
                "task_index": int(
                    task_index
                ),
                "component_name": (
                    component_name
                ),
                "source_resource": (
                    component_definition[
                        "source_resource"
                    ]
                ),
                "destination_slot": (
                    destination_slot
                ),
                "source_object_world_transform": (
                    transform_to_payload(
                        t_world_object_source
                    )
                ),
                "grasp_tcp_world_transform": (
                    transform_to_payload(
                        t_world_tcp_grasp
                    )
                ),
                "goal_object_world_transform": (
                    transform_to_payload(
                        t_world_object_goal
                    )
                ),
                "place_tcp_world_transform": (
                    transform_to_payload(
                        t_world_tcp_place
                    )
                ),
                "gripper_command": (
                    manipulation.get(
                        "gripper_command"
                    )
                ),
            }
        )

    # ------------------------------------------------------------
    # Plain-Python resolved output.
    # ------------------------------------------------------------

    resolved_scene = {
        "resources": {
            resource_name: {
                "world_transform": (
                    transform_to_payload(
                        transform
                    )
                ),
            }
            for (
                resource_name,
                transform,
            ) in resource_world_transforms.items()
        },
        "components": {
            component_name: {
                "world_transform": (
                    transform_to_payload(
                        transform
                    )
                ),
            }
            for (
                component_name,
                transform,
            ) in component_world_transforms.items()
        },
    }

    resolved_task = {
        "slots": {
            slot_name: {
                "world_transform": (
                    transform_to_payload(
                        slot_world_transforms[
                            slot_name
                        ]
                    )
                ),
                "goal_object_world_transform": (
                    transform_to_payload(
                        goal_object_world_transforms[
                            slot_name
                        ]
                    )
                ),
            }
            for slot_name in slot_definitions
        },
        "sequence": resolved_sequence,
    }

    return {
        "resolved_scene": resolved_scene,
        "resolved_task": resolved_task,
    }
