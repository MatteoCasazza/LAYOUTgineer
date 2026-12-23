"""Unchanged URDF fixed-axis RPY/homogeneous transform arithmetic."""
import math
import numpy as np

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
