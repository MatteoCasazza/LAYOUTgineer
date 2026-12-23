"""Existing shared planar construction and signed half-open yaw convention.

Overlap policies are intentionally NOT shared: Case1 SAT and Case2 ULP SAT differ.
"""
import math

YAW_MIN_RAD = -math.pi
YAW_MAX_RAD = math.pi

def yaw_in_domain(yaw):
    yaw = float(yaw)

    return (
        yaw >= YAW_MIN_RAD
        and yaw < YAW_MAX_RAD
    )


def rectangle_corners(
    x,
    y,
    yaw,
    length,
    width,
):
    half_x = 0.5 * float(length)
    half_y = 0.5 * float(width)

    c = math.cos(float(yaw))
    s = math.sin(float(yaw))

    local_corners = (
        (-half_x, -half_y),
        (+half_x, -half_y),
        (+half_x, +half_y),
        (-half_x, +half_y),
    )

    result = []

    for local_x, local_y in local_corners:
        world_x = (
            float(x)
            + c * local_x
            - s * local_y
        )

        world_y = (
            float(y)
            + s * local_x
            + c * local_y
        )

        result.append(
            (
                float(world_x),
                float(world_y),
            )
        )

    return tuple(result)
