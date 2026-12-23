import math

import numpy as np


PI = math.pi


def translation_matrix(x, y, z):
    matrix = np.eye(4, dtype=float)
    matrix[:3, 3] = [x, y, z]
    return matrix


def rotation_x(angle):
    c = math.cos(angle)
    s = math.sin(angle)

    return np.array(
        [
            [1.0, 0.0, 0.0, 0.0],
            [0.0, c, -s, 0.0],
            [0.0, s, c, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ],
        dtype=float,
    )


def rotation_y(angle):
    c = math.cos(angle)
    s = math.sin(angle)

    return np.array(
        [
            [c, 0.0, s, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [-s, 0.0, c, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ],
        dtype=float,
    )


def rotation_z(angle):
    c = math.cos(angle)
    s = math.sin(angle)

    return np.array(
        [
            [c, -s, 0.0, 0.0],
            [s, c, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ],
        dtype=float,
    )


def rpy_matrix(roll, pitch, yaw):
    """
    URDF fixed-axis RPY convention.
    """
    return (
        rotation_z(yaw)
        @ rotation_y(pitch)
        @ rotation_x(roll)
    )


def origin_transform(xyz, rpy):
    return (
        translation_matrix(*xyz)
        @ rpy_matrix(*rpy)
    )


def forward_kinematics_tool0(joint_values):
    """
    Forward kinematics from UR5e base_link to tool0.

    The chain is reproduced directly from the URDF used by PyBullet,
    rather than from an independent DH parameter table.

    joint_values:
        [q1, q2, q3, q4, q5, q6]
    """
    if len(joint_values) != 6:
        raise ValueError(
            "UR5e forward kinematics requires exactly 6 joints."
        )

    q1, q2, q3, q4, q5, q6 = joint_values

    transform = np.eye(4, dtype=float)

    # shoulder_pan_joint
    transform = (
        transform
        @ origin_transform(
            [0.0, 0.0, 0.163],
            [0.0, 0.0, 0.0],
        )
        @ rotation_z(q1)
    )

    # shoulder_lift_joint
    transform = (
        transform
        @ origin_transform(
            [0.0, 0.138, 0.0],
            [0.0, PI / 2.0, 0.0],
        )
        @ rotation_y(q2)
    )

    # elbow_joint
    transform = (
        transform
        @ origin_transform(
            [0.0, -0.131, 0.425],
            [0.0, 0.0, 0.0],
        )
        @ rotation_y(q3)
    )

    # wrist_1_joint
    transform = (
        transform
        @ origin_transform(
            [0.0, 0.0, 0.392],
            [0.0, PI / 2.0, 0.0],
        )
        @ rotation_y(q4)
    )

    # wrist_2_joint
    transform = (
        transform
        @ origin_transform(
            [0.0, 0.127, 0.0],
            [0.0, 0.0, 0.0],
        )
        @ rotation_z(q5)
    )

    # wrist_3_joint
    transform = (
        transform
        @ origin_transform(
            [0.0, 0.0, 0.1],
            [0.0, 0.0, 0.0],
        )
        @ rotation_y(q6)
    )

    # wrist_3_link -> tool0
    transform = (
        transform
        @ origin_transform(
            [0.0, 0.1, 0.0],
            [-PI / 2.0, 0.0, 0.0],
        )
    )

    return transform


def tool0_to_tcp_transform():
    """
    Fixed transform from UR5e tool0 to robotiq_hande_end.
    Verified against the PyBullet URDF.
    """
    return translation_matrix(
        0.0,
        0.0,
        0.1565,
    )


def forward_kinematics_tcp(joint_values):
    """
    Forward kinematics from base_link to robotiq_hande_end.
    """
    return (
        forward_kinematics_tool0(joint_values)
        @ tool0_to_tcp_transform()
    )

def tool0_to_ee_link_transform():
    """
    Fixed transform from tool0 to the UR ee_link.

    Both frames have the same origin relative to wrist_3_link,
    but different orientations in the URDF.
    """
    return (
        rotation_x(PI / 2.0)
        @ rotation_z(PI / 2.0)
    )


def forward_kinematics_ee_link(joint_values):
    """
    Forward kinematics from base_link to ee_link.
    """
    return (
        forward_kinematics_tool0(joint_values)
        @ tool0_to_ee_link_transform()
    )