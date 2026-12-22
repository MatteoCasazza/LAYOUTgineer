import math
from itertools import product

import numpy as np

from thesis.kinematics.ur5e_kinematics import (
    forward_kinematics_ee_link,
    forward_kinematics_tcp,
    tool0_to_ee_link_transform,
    tool0_to_tcp_transform,
)


PI = math.pi
TWO_PI = 2.0 * PI

def equivalent_joint_values(
    angle,
    lower_limit,
    upper_limit,
):
    """
    Enumerate all joint values q + 2*k*pi that represent the same
    revolute-joint orientation and lie inside the exact joint limits.

    No additional tolerance is introduced.
    """
    if lower_limit > upper_limit:
        raise ValueError(
            "lower_limit must not exceed upper_limit"
        )

    k_min = math.ceil(
        (lower_limit - angle) / TWO_PI
    )

    k_max = math.floor(
        (upper_limit - angle) / TWO_PI
    )

    return [
        angle + k * TWO_PI
        for k in range(
            k_min,
            k_max + 1,
        )
    ]


def expand_solution_with_joint_limits(
    solution,
    joint_limits,
):
    """
    Expand one analytical IK branch into all equivalent joint-coordinate
    representations allowed by the URDF joint limits.

    Example:

        q = -3.10

    may also be represented as:

        q + 2*pi = 3.183...

    if both values lie inside the joint limits.

    Parameters
    ----------
    solution:
        Sequence of joint angles for one analytical IK branch.

    joint_limits:
        Sequence of (lower_limit, upper_limit) pairs.

    Returns
    -------
    list[list[float]]
        All equivalent configurations allowed by the joint limits.
    """
    if len(solution) != len(joint_limits):
        raise ValueError(
            "solution and joint_limits must "
            "have the same length"
        )

    values_per_joint = []

    for angle, limits in zip(
        solution,
        joint_limits,
    ):
        lower_limit, upper_limit = limits

        equivalent_values = (
            equivalent_joint_values(
                angle,
                lower_limit,
                upper_limit,
            )
        )

        if not equivalent_values:
            return []

        values_per_joint.append(
            equivalent_values
        )

    return [
        list(configuration)
        for configuration in product(
            *values_per_joint
        )
    ]

# Effective kinematic parameters of the URDF used in this thesis.
#
# They correspond to the rounded UR5e geometry represented by
# src/thesis/models/robots/ur5e_hande/urdf/ur5e_hande.urdf
#
# Do not replace these blindly with nominal manufacturer values:
# the analytical IK must match the simulation model.
D1 = 0.163
A2 = -0.425
A3 = -0.392
D4 = 0.134
D5 = 0.100
D6 = 0.100


def normalize_angle(angle):
    """
    Return an equivalent angle in [-pi, pi].
    """
    value = math.atan2(
        math.sin(angle),
        math.cos(angle),
    )

    return value


def normalize_solution(solution):
    return [
        normalize_angle(value)
        for value in solution
    ]


def sign(value):
    if value > 0.0:
        return 1.0

    if value < 0.0:
        return -1.0

    return 0.0


def tcp_to_ee_link_transform(t_base_tcp):
    """
    Convert a desired robotiq_hande_end pose into the corresponding
    UR ee_link pose.

    base -> TCP
        =
    base -> tool0
        *
    tool0 -> TCP

    therefore:

    base -> ee_link
        =
    base -> TCP
        *
    inverse(tool0 -> TCP)
        *
    tool0 -> ee_link
    """
    return (
        t_base_tcp
        @ np.linalg.inv(tool0_to_tcp_transform())
        @ tool0_to_ee_link_transform()
    )


def solve_ee_link_ik(
    target_transform,
    q6_des=0.0,
):
    """
    Analytical inverse kinematics for the UR5e geometry used here.

    Parameters
    ----------
    target_transform:
        4x4 transform from base_link to ee_link.

    q6_des:
        Desired q6 used only at a wrist singularity, where q6 is a
        free variable.

    Returns
    -------
    list[list[float]]
        Zero to eight candidate joint configurations.
    """
    matrix = np.asarray(
        target_transform,
        dtype=float,
    )

    if matrix.shape != (4, 4):
        raise ValueError(
            "target_transform must be a 4x4 matrix"
        )

    #
    # Coordinate rearrangement used by the closed-form UR solution.
    #
    T02 = -matrix[0, 0]
    T00 = matrix[0, 1]
    T01 = matrix[0, 2]
    T03 = -matrix[0, 3]

    T12 = -matrix[1, 0]
    T10 = matrix[1, 1]
    T11 = matrix[1, 2]
    T13 = -matrix[1, 3]

    T22 = matrix[2, 0]
    T20 = -matrix[2, 1]
    T21 = -matrix[2, 2]
    T23 = matrix[2, 3]

    solutions = []

    # ----------------------------------------------------------
    # q1: shoulder left / shoulder right
    # ----------------------------------------------------------

    A = D6 * T12 - T13
    B = D6 * T02 - T03

    radius_squared = A * A + B * B

    if radius_squared < D4 * D4:
        return []

    radius = math.sqrt(radius_squared)

    shoulder_offset = math.acos(
        D4 / radius
    )

    shoulder_direction = math.atan2(
        -B,
        A,
    )

    q1_candidates = [
        shoulder_direction + shoulder_offset,
        shoulder_direction - shoulder_offset,
    ]

    # ----------------------------------------------------------
    # For each shoulder branch:
    # q5 -> wrist flip / non-flip
    # ----------------------------------------------------------

    for q1 in q1_candidates:
        s1 = math.sin(q1)
        c1 = math.cos(q1)

        wrist_value = (
            T03 * s1
            - T13 * c1
            - D4
        ) / D6

        if wrist_value < -1.0 or wrist_value > 1.0:
            continue

        q5_base = math.acos(wrist_value)

        q5_candidates = [
            q5_base,
            -q5_base,
        ]

        for q5 in q5_candidates:
            s5 = math.sin(q5)
            c5 = math.cos(q5)

            # --------------------------------------------------
            # q6
            # --------------------------------------------------

            if s5 == 0.0:
                q6 = q6_des
            else:
                q6 = math.atan2(
                    sign(s5)
                    * -(
                        T01 * s1
                        - T11 * c1
                    ),
                    sign(s5)
                    * (
                        T00 * s1
                        - T10 * c1
                    ),
                )

            c6 = math.cos(q6)
            s6 = math.sin(q6)

            # --------------------------------------------------
            # Position of the planar q2-q3 chain
            # --------------------------------------------------

            x04x = (
                -s5
                * (
                    T02 * c1
                    + T12 * s1
                )
                - c5
                * (
                    s6
                    * (
                        T01 * c1
                        + T11 * s1
                    )
                    - c6
                    * (
                        T00 * c1
                        + T10 * s1
                    )
                )
            )

            x04y = (
                c5
                * (
                    T20 * c6
                    - T21 * s6
                )
                - T22 * s5
            )

            p13x = (
                D5
                * (
                    s6
                    * (
                        T00 * c1
                        + T10 * s1
                    )
                    + c6
                    * (
                        T01 * c1
                        + T11 * s1
                    )
                )
                - D6
                * (
                    T02 * c1
                    + T12 * s1
                )
                + T03 * c1
                + T13 * s1
            )

            p13y = (
                T23
                - D1
                - D6 * T22
                + D5
                * (
                    T21 * c6
                    + T20 * s6
                )
            )

            # --------------------------------------------------
            # q3: elbow up / elbow down
            # --------------------------------------------------

            c3 = (
                p13x * p13x
                + p13y * p13y
                - A2 * A2
                - A3 * A3
            ) / (
                2.0 * A2 * A3
            )

            if c3 < -1.0 or c3 > 1.0:
                continue

            q3_base = math.acos(c3)

            q3_candidates = [
                q3_base,
                -q3_base,
            ]

            for q3 in q3_candidates:
                s3 = math.sin(q3)

                denominator = (
                    A2 * A2
                    + A3 * A3
                    + 2.0 * A2 * A3 * c3
                )

                A_planar = (
                    A2 + A3 * c3
                )

                B_planar = (
                    A3 * s3
                )

                q2 = math.atan2(
                    (
                        A_planar * p13y
                        - B_planar * p13x
                    ) / denominator,
                    (
                        A_planar * p13x
                        + B_planar * p13y
                    ) / denominator,
                )

                c23 = math.cos(
                    q2 + q3
                )

                s23 = math.sin(
                    q2 + q3
                )

                q4 = math.atan2(
                    c23 * x04y
                    - s23 * x04x,
                    x04x * c23
                    + x04y * s23,
                )

                candidate = normalize_solution(
                    [
                        q1,
                        q2,
                        q3,
                        q4,
                        q5,
                        q6,
                    ]
                )

                solutions.append(candidate)

    return solutions


def solve_tcp_ik(
    target_tcp_transform,
    q6_des=0.0,
):
    """
    Analytical IK for a desired robotiq_hande_end TCP pose.
    """
    target_ee_link = (
        tcp_to_ee_link_transform(
            target_tcp_transform
        )
    )

    return solve_ee_link_ik(
        target_ee_link,
        q6_des=q6_des,
    )


def evaluate_solution_against_tcp(
    solution,
    target_tcp_transform,
):
    """
    Return raw FK errors for diagnostics.

    No feasibility threshold is applied here.
    """
    reconstructed = (
        forward_kinematics_tcp(solution)
    )

    position_error = float(
        np.linalg.norm(
            reconstructed[:3, 3]
            - target_tcp_transform[:3, 3]
        )
    )

    relative_rotation = (
        reconstructed[:3, :3].T
        @ target_tcp_transform[:3, :3]
    )

    cosine = (
        np.trace(relative_rotation) - 1.0
    ) / 2.0

    cosine = max(
        -1.0,
        min(1.0, float(cosine)),
    )

    orientation_error = float(
        math.acos(cosine)
    )

    return {
        "position_error": position_error,
        "orientation_error": orientation_error,
    }