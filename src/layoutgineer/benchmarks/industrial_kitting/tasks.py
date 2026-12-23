import math

from layoutgineer.benchmarks.industrial_kitting.components import (
    COMPONENT_A,
    COMPONENT_B,
    COMPONENT_C,
)


TABLE_LENGTH = 1.20
TABLE_WIDTH = 0.80
TABLE_THICKNESS = 0.05
TABLE_SURFACE_Z = 0.75

STATION_LENGTH = 0.18
STATION_WIDTH = 0.14
STATION_HEIGHT = 0.02

TRAY_LENGTH = 0.30
TRAY_WIDTH = 0.20
TRAY_HEIGHT = 0.02
TRAY_FLOOR_THICKNESS = 0.020
TRAY_WALL_THICKNESS = 0.005
TRAY_WALL_HEIGHT = 0.030

TASK_APPROACH_OFFSET_Z = 0.10


def _mesh_geometry_from_component_spec(spec):
    return spec.pybullet_mesh_geometry()


def _manipulation_from_component_spec(spec):
    """
    Build the deterministic manipulation payload used by the layout
    resolver from the real-component source of truth.

    gripper_command is the Hand-E prismatic position of EACH finger,
    not the total jaw opening. The kitting Hand-E model therefore has
    nominal jaw opening = 2 * gripper_command.
    """

    return {
        "grasp_tcp_in_object": {
            "position": [
                float(value)
                for value in spec.grasp_position_m
            ],
            "orientation_rpy": [
                float(value)
                for value in spec.grasp_orientation_rpy_rad
            ],
        },
        "gripper_command": float(
            spec.gripper_joint_position_m
        ),
        "approach_offset_world": [
            0.0,
            0.0,
            TASK_APPROACH_OFFSET_Z,
        ],
    }


def build_industrial_kitting_benchmark_definition():
    """
    Industrial pre-assembly / kitting benchmark.

    Optimized resources:
        robot
        station_A
        station_B
        station_C
        tray

    Decision variables:
        (x, y, yaw) for each resource = 15 variables total.

    Resource x, y and yaw are supplied by the candidate layout.
    z, roll and pitch are fixed by the benchmark.
    """

    # Stations are logical source frames; dimensions retain the layout footprint.
    # Initial component poses are known tabletop task poses, not CAD fixture poses.
    station_center_z = TABLE_SURFACE_Z

    tray_center_z = (
        TABLE_SURFACE_Z
        + TRAY_FLOOR_THICKNESS / 2.0
    )

    return {
        "environment": {
            "table": {
                "dimensions": [
                    TABLE_LENGTH,
                    TABLE_WIDTH,
                    TABLE_THICKNESS,
                ],
                "position": [
                    0.0,
                    0.0,
                    TABLE_SURFACE_Z
                    - TABLE_THICKNESS / 2.0,
                ],
            },
        },

        "resources": {
            "robot": {
                "kind": "robot",
                "model": "UR5e_HandE",

                "footprint": {
                    "kind": "circle",
                    "diameter": 0.149,
                },

                "fixed_pose": {
                    "position": [
                        0.0,
                        0.0,
                        TABLE_SURFACE_Z,
                    ],
                    "orientation_rpy": [
                        0.0,
                        0.0,
                        0.0,
                    ],
                },
            },

            "station_A": {
                "kind": "component_station",
                "dimensions": [
                    STATION_LENGTH,
                    STATION_WIDTH,
                    STATION_HEIGHT,
                ],
                "fixed_pose": {
                    "position": [
                        0.0,
                        0.0,
                        station_center_z,
                    ],
                    "orientation_rpy": [
                        0.0,
                        0.0,
                        0.0,
                    ],
                },
            },

            "station_B": {
                "kind": "component_station",
                "dimensions": [
                    STATION_LENGTH,
                    STATION_WIDTH,
                    STATION_HEIGHT,
                ],
                "fixed_pose": {
                    "position": [
                        0.0,
                        0.0,
                        station_center_z,
                    ],
                    "orientation_rpy": [
                        0.0,
                        0.0,
                        0.0,
                    ],
                },
            },

            "station_C": {
                "kind": "component_station",
                "dimensions": [
                    STATION_LENGTH,
                    STATION_WIDTH,
                    STATION_HEIGHT,
                ],
                "fixed_pose": {
                    "position": [
                        0.0,
                        0.0,
                        station_center_z,
                    ],
                    "orientation_rpy": [
                        0.0,
                        0.0,
                        0.0,
                    ],
                },
            },

            "tray": {
                "kind": "kitting_tray",
                "geometry": {
                    "kind": "open_compartment_tray",
                    "length": TRAY_LENGTH,
                    "width": TRAY_WIDTH,
                    "floor_thickness": TRAY_FLOOR_THICKNESS,
                    "wall_thickness": TRAY_WALL_THICKNESS,
                    "wall_height": TRAY_WALL_HEIGHT,
                    "vertical_divider_x": -0.030,
                    "horizontal_divider_y": 0.0,
                },
                "dimensions": [
                    TRAY_LENGTH,
                    TRAY_WIDTH,
                    TRAY_HEIGHT,
                ],
                "fixed_pose": {
                    "position": [
                        0.0,
                        0.0,
                        tray_center_z,
                    ],
                    "orientation_rpy": [
                        0.0,
                        0.0,
                        0.0,
                    ],
                },
            },
        },

        # Real commercial-part grasp definitions and CAD-derived meshes
        # share the canonical component frame.
        "components": {
            "component_A": {
                "label": "socket_head_cap_screw",
                "source_resource": "station_A",

                "geometry": _mesh_geometry_from_component_spec(COMPONENT_A),

                "pose_in_source": {
                    "position": [
                        0.0,
                        0.0,
                        COMPONENT_A.support_offset_z_m,
                    ],
                    "orientation_rpy": [
                        0.0,
                        0.0,
                        0.0,
                    ],
                },

                "manipulation": _manipulation_from_component_spec(
                    COMPONENT_A
                ),
            },

            "component_B": {
                "label": "slotted_round_nut",
                "source_resource": "station_B",

                "geometry": _mesh_geometry_from_component_spec(COMPONENT_B),

                "pose_in_source": {
                    "position": [
                        0.0,
                        0.0,
                        COMPONENT_B.support_offset_z_m,
                    ],
                    "orientation_rpy": [
                        0.0,
                        0.0,
                        0.0,
                    ],
                },

                "manipulation": _manipulation_from_component_spec(
                    COMPONENT_B
                ),
            },

            "component_C": {
                "label": "htd_5m_timing_pulley",
                "source_resource": "station_C",

                "geometry": _mesh_geometry_from_component_spec(COMPONENT_C),

                "pose_in_source": {
                    "position": [
                        0.0,
                        0.0,
                        COMPONENT_C.support_offset_z_m,
                    ],
                    "orientation_rpy": [
                        0.0,
                        0.0,
                        0.0,
                    ],
                },

                "manipulation": _manipulation_from_component_spec(
                    COMPONENT_C
                ),
            },
        },

        "tray_slots": {
            "slot_A": {
                "pose_in_tray": {
                    "position": [
                        -0.09,
                        0.0,
                        TRAY_FLOOR_THICKNESS / 2.0,
                    ],
                    "orientation_rpy": [
                        0.0,
                        0.0,
                        0.0,
                    ],
                },

                "object_goal_pose_in_slot": {
                    "position": [
                        0.0,
                        0.0,
                        COMPONENT_A.support_offset_z_m,
                    ],
                    "orientation_rpy": [
                        0.0,
                        0.0,
                        math.pi / 2.0,
                    ],
                },
            },

            "slot_B": {
                "pose_in_tray": {
                    "position": [
                        0.06,
                        0.05,
                        TRAY_FLOOR_THICKNESS / 2.0,
                    ],
                    "orientation_rpy": [
                        0.0,
                        0.0,
                        0.0,
                    ],
                },

                "object_goal_pose_in_slot": {
                    "position": [
                        0.0,
                        0.0,
                        COMPONENT_B.support_offset_z_m,
                    ],
                    "orientation_rpy": [
                        0.0,
                        0.0,
                        0.0,
                    ],
                },
            },

            "slot_C": {
                "pose_in_tray": {
                    "position": [
                        0.06,
                        -0.05,
                        TRAY_FLOOR_THICKNESS / 2.0,
                    ],
                    "orientation_rpy": [
                        0.0,
                        0.0,
                        0.0,
                    ],
                },

                "object_goal_pose_in_slot": {
                    "position": [
                        0.0,
                        0.0,
                        COMPONENT_C.support_offset_z_m,
                    ],
                    "orientation_rpy": [
                        0.0,
                        0.0,
                        0.0,
                    ],
                },
            },
        },

        "task_sequence": [
            {
                "component": "component_A",
                "destination_slot": "slot_A",
            },
            {
                "component": "component_B",
                "destination_slot": "slot_B",
            },
            {
                "component": "component_C",
                "destination_slot": "slot_C",
            },
        ],
    }
