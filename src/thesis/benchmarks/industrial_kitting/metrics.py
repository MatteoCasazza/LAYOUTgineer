import numpy as np

from thesis.benchmarks.industrial_kitting.candidate import (
    OPTIMIZED_RESOURCES,
)


def _rectangle_xy_bounds(
    world_transform,
    dimensions,
):
    transform = np.asarray(
        world_transform,
        dtype=float,
    )

    width = float(dimensions[0])
    depth = float(dimensions[1])

    half_width = width / 2.0
    half_depth = depth / 2.0

    local_corners = (
        (-half_width, -half_depth),
        (-half_width, +half_depth),
        (+half_width, -half_depth),
        (+half_width, +half_depth),
    )

    world_points = []

    for x_local, y_local in local_corners:
        point_local = np.array(
            [
                x_local,
                y_local,
                0.0,
                1.0,
            ],
            dtype=float,
        )

        point_world = (
            transform
            @ point_local
        )

        world_points.append(
            (
                float(point_world[0]),
                float(point_world[1]),
            )
        )

    xs = [
        point[0]
        for point in world_points
    ]
    ys = [
        point[1]
        for point in world_points
    ]

    return {
        "x_min": min(xs),
        "x_max": max(xs),
        "y_min": min(ys),
        "y_max": max(ys),
    }


def _circle_xy_bounds(
    world_transform,
    diameter,
):
    transform = np.asarray(
        world_transform,
        dtype=float,
    )

    center_x = float(
        transform[0, 3]
    )
    center_y = float(
        transform[1, 3]
    )

    radius = (
        float(diameter)
        / 2.0
    )

    return {
        "x_min": center_x - radius,
        "x_max": center_x + radius,
        "y_min": center_y - radius,
        "y_max": center_y + radius,
    }


def resource_xy_bounds(
    resource_name,
    resource_definition,
    resolved_resource,
):
    if resource_name == "robot":
        footprint = resource_definition[
            "footprint"
        ]

        if footprint["kind"] != "circle":
            raise ValueError(
                "Industrial robot footprint must be circular."
            )

        return _circle_xy_bounds(
            resolved_resource[
                "world_transform"
            ],
            footprint[
                "diameter"
            ],
        )

    if "dimensions" not in resource_definition:
        raise ValueError(
            f"Resource {resource_name!r} has no dimensions."
        )

    return _rectangle_xy_bounds(
        resolved_resource[
            "world_transform"
        ],
        resource_definition[
            "dimensions"
        ],
    )


def compute_industrial_kitting_workcell_bbox(
    benchmark_definition,
    resolved_scene,
):
    """
    Axis-aligned 2D bounding box of the optimized physical resources.

    Included:
        robot,
        station_A,
        station_B,
        station_C,
        tray.

    Excluded:
        table,
        task components,
        semantic tray slots.

    No geometric tolerance, safety margin, rounding, or padding is used.
    """

    resource_definitions = (
        benchmark_definition[
            "resources"
        ]
    )

    resolved_resources = (
        resolved_scene[
            "resources"
        ]
    )

    bounds = []

    for resource_name in (
        OPTIMIZED_RESOURCES
    ):
        if (
            resource_name
            not in resource_definitions
        ):
            raise KeyError(
                "Missing benchmark resource "
                f"{resource_name!r}."
            )

        if (
            resource_name
            not in resolved_resources
        ):
            raise KeyError(
                "Missing resolved resource "
                f"{resource_name!r}."
            )

        bounds.append(
            resource_xy_bounds(
                resource_name=resource_name,
                resource_definition=(
                    resource_definitions[
                        resource_name
                    ]
                ),
                resolved_resource=(
                    resolved_resources[
                        resource_name
                    ]
                ),
            )
        )

    x_min = min(
        item["x_min"]
        for item in bounds
    )
    x_max = max(
        item["x_max"]
        for item in bounds
    )
    y_min = min(
        item["y_min"]
        for item in bounds
    )
    y_max = max(
        item["y_max"]
        for item in bounds
    )

    width = (
        x_max
        - x_min
    )
    height = (
        y_max
        - y_min
    )

    return {
        "x_min": float(x_min),
        "x_max": float(x_max),
        "y_min": float(y_min),
        "y_max": float(y_max),
        "width": float(width),
        "height": float(height),
        "area_m2": float(
            width
            * height
        ),
        "included_resources": list(
            OPTIMIZED_RESOURCES
        ),
    }


def compute_industrial_kitting_workcell_area(
    benchmark_definition,
    resolved_scene,
):
    return compute_industrial_kitting_workcell_bbox(
        benchmark_definition,
        resolved_scene,
    )["area_m2"]
