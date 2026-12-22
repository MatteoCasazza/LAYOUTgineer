import math
from pathlib import Path

import numpy as np
import pybullet as p

from thesis.configs.robot_config import (
    UR5E_HANDE_KITTING_CONFIG,
)


def rotation_matrix_to_quaternion(rotation):
    """
    Deterministic conversion from a 3x3 rotation matrix to
    PyBullet quaternion convention [x, y, z, w].
    """
    r = np.asarray(rotation, dtype=float)

    if r.shape != (3, 3):
        raise ValueError(
            "Rotation matrix must have shape (3, 3)."
        )

    trace = (
        r[0, 0]
        + r[1, 1]
        + r[2, 2]
    )

    if trace > 0.0:
        s = 2.0 * math.sqrt(trace + 1.0)

        qw = 0.25 * s
        qx = (r[2, 1] - r[1, 2]) / s
        qy = (r[0, 2] - r[2, 0]) / s
        qz = (r[1, 0] - r[0, 1]) / s

    elif (
        r[0, 0] > r[1, 1]
        and r[0, 0] > r[2, 2]
    ):
        s = 2.0 * math.sqrt(
            1.0
            + r[0, 0]
            - r[1, 1]
            - r[2, 2]
        )

        qw = (r[2, 1] - r[1, 2]) / s
        qx = 0.25 * s
        qy = (r[0, 1] + r[1, 0]) / s
        qz = (r[0, 2] + r[2, 0]) / s

    elif r[1, 1] > r[2, 2]:
        s = 2.0 * math.sqrt(
            1.0
            + r[1, 1]
            - r[0, 0]
            - r[2, 2]
        )

        qw = (r[0, 2] - r[2, 0]) / s
        qx = (r[0, 1] + r[1, 0]) / s
        qy = 0.25 * s
        qz = (r[1, 2] + r[2, 1]) / s

    else:
        s = 2.0 * math.sqrt(
            1.0
            + r[2, 2]
            - r[0, 0]
            - r[1, 1]
        )

        qw = (r[1, 0] - r[0, 1]) / s
        qx = (r[0, 2] + r[2, 0]) / s
        qy = (r[1, 2] + r[2, 1]) / s
        qz = 0.25 * s

    quaternion = [
        float(qx),
        float(qy),
        float(qz),
        float(qw),
    ]

    norm = math.sqrt(
        sum(value * value for value in quaternion)
    )

    if norm == 0.0:
        raise RuntimeError(
            "Invalid zero-norm quaternion."
        )

    return [
        value / norm
        for value in quaternion
    ]


def transform_to_pose(world_transform):
    transform = np.asarray(
        world_transform,
        dtype=float,
    )

    if transform.shape != (4, 4):
        raise ValueError(
            "World transform must have shape (4, 4)."
        )

    position = [
        float(transform[0, 3]),
        float(transform[1, 3]),
        float(transform[2, 3]),
    ]

    orientation = rotation_matrix_to_quaternion(
        transform[:3, :3]
    )

    return position, orientation


def connect_pybullet(gui=False):
    if gui:
        client_id = p.connect(p.GUI)
    else:
        client_id = p.connect(p.DIRECT)

    p.setGravity(
        0.0,
        0.0,
        -9.81,
    )

    return client_id


def disconnect_pybullet(client_id):
    if p.isConnected(client_id):
        p.disconnect(client_id)


def _create_box(
    dimensions,
    position,
    orientation,
):
    half_extents = [
        float(dimensions[0]) / 2.0,
        float(dimensions[1]) / 2.0,
        float(dimensions[2]) / 2.0,
    ]

    collision_shape = p.createCollisionShape(
        p.GEOM_BOX,
        halfExtents=half_extents,
    )

    visual_shape = p.createVisualShape(
        p.GEOM_BOX,
        halfExtents=half_extents,
    )

    return p.createMultiBody(
        baseMass=0.0,
        baseCollisionShapeIndex=collision_shape,
        baseVisualShapeIndex=visual_shape,
        basePosition=position,
        baseOrientation=orientation,
    )


def _create_open_compartment_tray(geometry, position, orientation):
    """One static compound body, with its frame at the floor center."""
    length = geometry["length"]
    width = geometry["width"]
    floor = geometry["floor_thickness"]
    wall = geometry["wall_thickness"]
    height = geometry["wall_height"]
    divider_x = geometry["vertical_divider_x"]
    divider_y = geometry["horizontal_divider_y"]
    wall_z = floor / 2.0 + height / 2.0
    inner_width = width - 2.0 * wall
    right_start = divider_x + wall / 2.0
    right_end = length / 2.0 - wall

    # Dimensions and local centers: floor, four outer walls, two dividers.
    boxes = [
        ([length, width, floor], [0.0, 0.0, 0.0]),
        ([wall, inner_width, height], [-(length - wall) / 2.0, 0.0, wall_z]),
        ([wall, inner_width, height], [(length - wall) / 2.0, 0.0, wall_z]),
        ([length, wall, height], [0.0, -(width - wall) / 2.0, wall_z]),
        ([length, wall, height], [0.0, (width - wall) / 2.0, wall_z]),
        ([wall, inner_width, height], [divider_x, 0.0, wall_z]),
        ([right_end - right_start, wall, height],
         [(right_start + right_end) / 2.0, divider_y, wall_z]),
    ]
    half_extents = [[value / 2.0 for value in size] for size, _ in boxes]
    centers = [center for _, center in boxes]
    shape_types = [p.GEOM_BOX] * len(boxes)
    collision_shape = p.createCollisionShapeArray(
        shapeTypes=shape_types,
        halfExtents=half_extents,
        collisionFramePositions=centers,
    )
    visual_shape = p.createVisualShapeArray(
        shapeTypes=shape_types,
        halfExtents=half_extents,
        visualFramePositions=centers,
    )
    return p.createMultiBody(
        baseMass=0.0,
        baseCollisionShapeIndex=collision_shape,
        baseVisualShapeIndex=visual_shape,
        basePosition=position,
        baseOrientation=orientation,
    )


def _cylinder_shape_orientation(axis):
    if axis == "z":
        return p.getQuaternionFromEuler(
            [0.0, 0.0, 0.0]
        )

    if axis == "x":
        return p.getQuaternionFromEuler(
            [0.0, math.pi / 2.0, 0.0]
        )

    if axis == "y":
        return p.getQuaternionFromEuler(
            [-math.pi / 2.0, 0.0, 0.0]
        )

    raise ValueError(
        f"Unsupported cylinder axis {axis!r}."
    )


def _create_cylinder(
    geometry,
    position,
    orientation,
):
    diameter = float(
        geometry["diameter"]
    )

    cylinder_length = geometry.get(
        "height",
        geometry.get("length"),
    )

    if cylinder_length is None:
        raise ValueError(
            "Cylinder geometry requires "
            "'height' or 'length'."
        )

    axis = geometry.get(
        "axis",
        "z",
    )

    shape_orientation = (
        _cylinder_shape_orientation(
            axis
        )
    )

    collision_shape = p.createCollisionShape(
        p.GEOM_CYLINDER,
        radius=diameter / 2.0,
        height=float(cylinder_length),
        collisionFrameOrientation=(
            shape_orientation
        ),
    )

    visual_shape = p.createVisualShape(
        p.GEOM_CYLINDER,
        radius=diameter / 2.0,
        length=float(cylinder_length),
        visualFrameOrientation=(
            shape_orientation
        ),
    )

    return p.createMultiBody(
        baseMass=0.0,
        baseCollisionShapeIndex=collision_shape,
        baseVisualShapeIndex=visual_shape,
        basePosition=position,
        baseOrientation=orientation,
    )


def _create_mesh(
    geometry,
    position,
    orientation,
):
    repository_root = Path(__file__).resolve().parents[3]
    visual_mesh = repository_root / geometry["visual_mesh"]
    collision_mesh = repository_root / geometry["collision_mesh"]
    mesh_scale = geometry["mesh_scale_to_m"]

    visual_shape = p.createVisualShape(
        p.GEOM_MESH,
        fileName=str(visual_mesh.resolve()),
        meshScale=mesh_scale,
    )

    # These mesh bodies have baseMass=0.0: preserve the collision mesh's CAD
    # triangles instead of the default convex hull. Poses may be reset
    # kinematically, but the mass is not made dynamic.
    collision_shape = p.createCollisionShape(
        p.GEOM_MESH,
        fileName=str(collision_mesh.resolve()),
        meshScale=mesh_scale,
        flags=p.GEOM_FORCE_CONCAVE_TRIMESH,
    )

    return p.createMultiBody(
        baseMass=0.0,
        baseCollisionShapeIndex=collision_shape,
        baseVisualShapeIndex=visual_shape,
        basePosition=position,
        baseOrientation=orientation,
    )


def load_physical_object(obj):
    if "world_transform" in obj:
        (
            position,
            orientation,
        ) = transform_to_pose(
            obj["world_transform"]
        )

    else:
        position = [
            float(value)
            for value in obj["position"]
        ]

        orientation = (
            p.getQuaternionFromEuler(
                obj.get(
                    "orientation_rpy",
                    [0.0, 0.0, 0.0],
                )
            )
        )

    geometry = obj["geometry"]
    kind = geometry["kind"]

    if kind == "open_compartment_tray":
        return _create_open_compartment_tray(geometry, position, orientation)

    if kind == "box":
        return _create_box(
            geometry["dimensions"],
            position,
            orientation,
        )

    if kind == "cylinder":
        return _create_cylinder(
            geometry,
            position,
            orientation,
        )

    if kind == "mesh":
        return _create_mesh(
            geometry,
            position,
            orientation,
        )

    raise ValueError(
        f"Unsupported physical geometry {kind!r}."
    )


def load_robot(robot):
    if robot["model"] != "UR5e_HandE":
        raise ValueError(
            "Industrial kitting currently supports "
            "only UR5e_HandE."
        )

    (
        position,
        orientation,
    ) = transform_to_pose(
        robot["world_transform"]
    )

    return p.loadURDF(
        UR5E_HANDE_KITTING_CONFIG.urdf_path,
        basePosition=position,
        baseOrientation=orientation,
        useFixedBase=True,
        flags=(
            p.URDF_USE_SELF_COLLISION_EXCLUDE_PARENT
        ),
    )


def load_industrial_kitting_scene(scene):
    object_ids = {}
    object_types = {}

    for obj in scene["physical_objects"]:
        object_ids[
            obj["name"]
        ] = load_physical_object(
            obj
        )

        object_types[
            obj["name"]
        ] = obj["role"]

    robot_id = load_robot(
        scene["robot"]
    )

    return {
        "robot_id": robot_id,
        "object_ids": object_ids,
        "object_types": object_types,
    }
