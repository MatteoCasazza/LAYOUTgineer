import math
from itertools import combinations

from thesis.benchmarks.industrial_kitting.candidate import (
    OPTIMIZED_RESOURCES,
)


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


def _project_polygon(
    corners,
    axis,
):
    values = [
        corner[0] * axis[0]
        + corner[1] * axis[1]
        for corner in corners
    ]

    return min(values), max(values)


def _rectangle_axes(corners):
    edge_1 = (
        corners[1][0] - corners[0][0],
        corners[1][1] - corners[0][1],
    )

    edge_2 = (
        corners[3][0] - corners[0][0],
        corners[3][1] - corners[0][1],
    )

    return (
        (-edge_1[1], edge_1[0]),
        (-edge_2[1], edge_2[0]),
    )


def rectangles_overlap(
    corners_a,
    corners_b,
):
    """
    Strict interior overlap between two oriented rectangles.

    Exact boundary contact is allowed.
    No tolerance or safety margin is used.
    """

    axes = (
        _rectangle_axes(corners_a)
        + _rectangle_axes(corners_b)
    )

    for axis in axes:
        a_min, a_max = _project_polygon(
            corners_a,
            axis,
        )

        b_min, b_max = _project_polygon(
            corners_b,
            axis,
        )

        if (
            a_max <= b_min
            or b_max <= a_min
        ):
            return False

    return True


def circle_rectangle_overlap(
    circle_x,
    circle_y,
    radius,
    rect_x,
    rect_y,
    rect_yaw,
    rect_length,
    rect_width,
):
    """
    Strict interior overlap between a circle and an oriented rectangle.

    Exact tangency is allowed.
    """

    dx = float(circle_x) - float(rect_x)
    dy = float(circle_y) - float(rect_y)

    c = math.cos(float(rect_yaw))
    s = math.sin(float(rect_yaw))

    local_x = (
        c * dx
        + s * dy
    )

    local_y = (
        -s * dx
        + c * dy
    )

    half_x = 0.5 * float(rect_length)
    half_y = 0.5 * float(rect_width)

    closest_x = max(
        -half_x,
        min(local_x, half_x),
    )

    closest_y = max(
        -half_y,
        min(local_y, half_y),
    )

    distance_x = local_x - closest_x
    distance_y = local_y - closest_y

    distance_squared = (
        distance_x * distance_x
        + distance_y * distance_y
    )

    radius_squared = (
        float(radius)
        * float(radius)
    )

    return (
        distance_squared
        < radius_squared
    )


def _resource_footprint(
    benchmark_definition,
    candidate,
    resource_name,
):
    resource = benchmark_definition[
        "resources"
    ][resource_name]

    pose = candidate[
        resource_name
    ]

    x = float(pose["x"])
    y = float(pose["y"])
    yaw = float(pose["yaw"])

    footprint = resource.get(
        "footprint"
    )

    if (
        footprint is not None
        and footprint.get("kind") == "circle"
    ):
        diameter = float(
            footprint["diameter"]
        )

        return {
            "kind": "circle",
            "x": x,
            "y": y,
            "yaw": yaw,
            "radius": diameter / 2.0,
        }

    dimensions = resource.get(
        "dimensions"
    )

    if dimensions is None:
        raise RuntimeError(
            f"Resource {resource_name!r} has no "
            "supported footprint geometry."
        )

    return {
        "kind": "rectangle",
        "x": x,
        "y": y,
        "yaw": yaw,
        "length": float(dimensions[0]),
        "width": float(dimensions[1]),
    }


def resource_inside_table(
    benchmark_definition,
    candidate,
    resource_name,
):
    table = benchmark_definition[
        "environment"
    ][
        "table"
    ]

    table_x = float(
        table["position"][0]
    )
    table_y = float(
        table["position"][1]
    )

    table_length = float(
        table["dimensions"][0]
    )
    table_width = float(
        table["dimensions"][1]
    )

    table_x_min = (
        table_x
        - 0.5 * table_length
    )
    table_x_max = (
        table_x
        + 0.5 * table_length
    )

    table_y_min = (
        table_y
        - 0.5 * table_width
    )
    table_y_max = (
        table_y
        + 0.5 * table_width
    )

    footprint = _resource_footprint(
        benchmark_definition,
        candidate,
        resource_name,
    )

    if footprint["kind"] == "circle":
        radius = footprint[
            "radius"
        ]

        return (
            footprint["x"] - radius
            >= table_x_min
            and footprint["x"] + radius
            <= table_x_max
            and footprint["y"] - radius
            >= table_y_min
            and footprint["y"] + radius
            <= table_y_max
        )

    corners = rectangle_corners(
        footprint["x"],
        footprint["y"],
        footprint["yaw"],
        footprint["length"],
        footprint["width"],
    )

    return all(
        (
            x >= table_x_min
            and x <= table_x_max
            and y >= table_y_min
            and y <= table_y_max
        )
        for x, y in corners
    )


def _footprints_overlap(
    footprint_a,
    footprint_b,
):
    if (
        footprint_a["kind"] == "rectangle"
        and footprint_b["kind"] == "rectangle"
    ):
        corners_a = rectangle_corners(
            footprint_a["x"],
            footprint_a["y"],
            footprint_a["yaw"],
            footprint_a["length"],
            footprint_a["width"],
        )

        corners_b = rectangle_corners(
            footprint_b["x"],
            footprint_b["y"],
            footprint_b["yaw"],
            footprint_b["length"],
            footprint_b["width"],
        )

        return rectangles_overlap(
            corners_a,
            corners_b,
        )

    if (
        footprint_a["kind"] == "circle"
        and footprint_b["kind"] == "rectangle"
    ):
        return circle_rectangle_overlap(
            footprint_a["x"],
            footprint_a["y"],
            footprint_a["radius"],
            footprint_b["x"],
            footprint_b["y"],
            footprint_b["yaw"],
            footprint_b["length"],
            footprint_b["width"],
        )

    if (
        footprint_a["kind"] == "rectangle"
        and footprint_b["kind"] == "circle"
    ):
        return circle_rectangle_overlap(
            footprint_b["x"],
            footprint_b["y"],
            footprint_b["radius"],
            footprint_a["x"],
            footprint_a["y"],
            footprint_a["yaw"],
            footprint_a["length"],
            footprint_a["width"],
        )

    if (
        footprint_a["kind"] == "circle"
        and footprint_b["kind"] == "circle"
    ):
        dx = (
            footprint_a["x"]
            - footprint_b["x"]
        )

        dy = (
            footprint_a["y"]
            - footprint_b["y"]
        )

        radius_sum = (
            footprint_a["radius"]
            + footprint_b["radius"]
        )

        return (
            dx * dx + dy * dy
            < radius_sum * radius_sum
        )

    raise RuntimeError(
        "Unsupported footprint pair."
    )


def validate_layout_domain(
    benchmark_definition,
    candidate,
):
    """
    Validate only the 2D geometric layout domain.

    This function performs no IK, collision simulation,
    motion validation, cycle-time computation or objective evaluation.
    """

    missing_resources = [
        resource_name
        for resource_name
        in OPTIMIZED_RESOURCES
        if resource_name not in candidate
    ]

    if missing_resources:
        raise ValueError(
            "Candidate is missing optimized resources: "
            f"{missing_resources}"
        )

    failure_reasons = []

    footprints = {}

    for resource_name in OPTIMIZED_RESOURCES:
        pose = candidate[
            resource_name
        ]

        for field in (
            "x",
            "y",
            "yaw",
        ):
            if field not in pose:
                raise ValueError(
                    f"Candidate resource "
                    f"{resource_name!r} "
                    f"is missing field {field!r}."
                )

        if not yaw_in_domain(
            pose["yaw"]
        ):
            failure_reasons.append(
                f"{resource_name} yaw outside domain"
            )

        if not resource_inside_table(
            benchmark_definition,
            candidate,
            resource_name,
        ):
            failure_reasons.append(
                f"{resource_name} footprint outside table"
            )

        footprints[
            resource_name
        ] = _resource_footprint(
            benchmark_definition,
            candidate,
            resource_name,
        )

    for (
        resource_a,
        resource_b,
    ) in combinations(
        OPTIMIZED_RESOURCES,
        2,
    ):
        if _footprints_overlap(
            footprints[resource_a],
            footprints[resource_b],
        ):
            failure_reasons.append(
                f"{resource_a} overlaps {resource_b}"
            )

    return {
        "in_domain": (
            len(failure_reasons) == 0
        ),
        "failure_reasons": (
            failure_reasons
        ),
    }
