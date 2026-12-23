import numpy as np

from layoutgineer.benchmarks.industrial_kitting.candidate import (
    transform_to_payload,
)
from layoutgineer.kinematics.ur5e_kinematics import (
    origin_transform,
)


WAYPOINT_ORDER = (
    "pre_grasp",
    "grasp",
    "close_gripper",
    "lift",
    "transfer",
    "pre_place",
    "place",
    "open_gripper",
    "retreat",
)


def _as_transform(payload):
    transform = np.asarray(
        payload,
        dtype=float,
    )

    if transform.shape != (4, 4):
        raise ValueError(
            "Expected a 4x4 homogeneous transform."
        )

    return transform


def _translate_in_world(
    world_transform,
    offset,
):
    """
    Translate a TCP pose by an explicit world-frame offset
    while preserving its orientation.
    """

    translation = origin_transform(
        offset,
        [0.0, 0.0, 0.0],
    )

    return (
        translation
        @ _as_transform(world_transform)
    )


def _waypoint(
    *,
    task_index,
    local_name,
    world_transform,
    gripper_mode,
    component,
    destination_slot,
    gripper_command,
    allowed_objects,
):
    transform = _as_transform(
        world_transform
    )

    if gripper_mode == "open":
        applied_gripper_state = "open"
        applied_gripper_command = None
    elif gripper_mode == "grasp":
        if gripper_command is None:
            raise ValueError(
                "A grasp waypoint requires an explicit "
                "per-finger Hand-E joint position."
            )

        applied_gripper_command = float(
            gripper_command
        )
        applied_gripper_state = (
            applied_gripper_command
        )
    else:
        raise ValueError(
            f"Unsupported gripper mode {gripper_mode!r}."
        )

    return {
        "name": (
            f"task_{task_index}/"
            f"{local_name}"
        ),
        "local_name": local_name,
        "task_index": int(task_index),
        "component": component,
        "destination_slot": (
            destination_slot
        ),
        "world_transform": (
            transform_to_payload(
                transform
            )
        ),
        "position": [
            float(transform[0, 3]),
            float(transform[1, 3]),
            float(transform[2, 3]),
        ],
        # `gripper` is the state actually consumed by the inherited
        # validation machinery. Open stays symbolic; a grasp carries the
        # exact Hand-E prismatic joint position for each finger.
        "gripper": applied_gripper_state,
        "gripper_mode": gripper_mode,
        "gripper_command": (
            applied_gripper_command
        ),
        "allowed_objects": list(
            allowed_objects
        ),
    }


def build_industrial_kitting_waypoints(
    benchmark_definition,
    resolved,
):
    """
    Build the complete ordered 6D waypoint sequence.

    Grasp and place TCP poses come directly from the deterministic
    layout resolver.

    Pre-grasp/lift and pre-place/transfer/retreat are obtained
    through explicit world-frame task offsets.

    No IK, collision checking, numerical tolerance or optimization
    is performed here.
    """

    resolved_task = resolved[
        "resolved_task"
    ]

    sequence_waypoints = []

    for task_index, task in enumerate(
        resolved_task["sequence"],
        start=1,
    ):
        component_name = task[
            "component_name"
        ]

        destination_slot = task[
            "destination_slot"
        ]

        component_definition = (
            benchmark_definition[
                "components"
            ][component_name]
        )

        manipulation = (
            component_definition[
                "manipulation"
            ]
        )

        offset = manipulation[
            "approach_offset_world"
        ]

        gripper_command = task.get(
            "gripper_command"
        )

        grasp = _as_transform(
            task[
                "grasp_tcp_world_transform"
            ]
        )

        place = _as_transform(
            task[
                "place_tcp_world_transform"
            ]
        )

        pre_grasp = (
            _translate_in_world(
                grasp,
                offset,
            )
        )

        lift = pre_grasp.copy()

        pre_place = (
            _translate_in_world(
                place,
                offset,
            )
        )

        transfer = pre_place.copy()
        retreat = pre_place.copy()

        waypoint_specs = (
            (
                "pre_grasp",
                pre_grasp,
                "open",
                [component_name],
            ),
            (
                "grasp",
                grasp,
                "open",
                [component_name],
            ),
            (
                "close_gripper",
                grasp,
                "grasp",
                [component_name],
            ),
            (
                "lift",
                lift,
                "grasp",
                [component_name],
            ),
            (
                "transfer",
                transfer,
                "grasp",
                [component_name],
            ),
            (
                "pre_place",
                pre_place,
                "grasp",
                [component_name],
            ),
            (
                "place",
                place,
                "grasp",
                [component_name],
            ),
            (
                "open_gripper",
                place,
                "open",
                [component_name],
            ),
            (
                "retreat",
                retreat,
                "open",
                [],
            ),
        )

        task_waypoints = []

        for (
            local_name,
            world_transform,
            gripper,
            allowed_objects,
        ) in waypoint_specs:
            waypoint = _waypoint(
                task_index=task_index,
                local_name=local_name,
                world_transform=world_transform,
                gripper_mode=gripper,
                component=component_name,
                destination_slot=destination_slot,
                gripper_command=(
                    gripper_command
                ),
                allowed_objects=(
                    allowed_objects
                ),
            )

            task_waypoints.append(
                waypoint
            )

            sequence_waypoints.append(
                waypoint
            )

        task[
            "waypoints"
        ] = task_waypoints

    return {
        "sequence": (
            resolved_task[
                "sequence"
            ]
        ),
        "waypoints": (
            sequence_waypoints
        ),
    }
