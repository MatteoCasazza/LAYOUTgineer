from dataclasses import dataclass
from functools import lru_cache
import json
import math
from pathlib import Path
from typing import Dict, Tuple

import numpy as np

from thesis.kinematics.ur5e_kinematics import origin_transform


Vector3 = Tuple[float, float, float]
Matrix3 = Tuple[
    Tuple[float, float, float],
    Tuple[float, float, float],
    Tuple[float, float, float],
]


@lru_cache(maxsize=1)
def _load_mesh_manifest():
    manifest_path = (
        Path(__file__).resolve().parents[3]
        / "assets/industrial_kitting/meshes/mesh_manifest.json"
    )
    with manifest_path.open(encoding="utf-8") as manifest_file:
        return json.load(manifest_file)


@dataclass(frozen=True)
class IndustrialKittingComponentSpec:
    """
    Fixed physical specification for one real kitting component.

    CAD coordinates are converted to the canonical component frame as:

        p_component =
            R_component_from_cad
            @ (p_cad - cad_center)

    where coordinates are expressed in metres.

    The grasp is a deterministic nominal parallel-jaw grasp.
    No grasp planning, clearance, tolerance, or safety margin is used.
    """

    name: str
    manufacturer: str
    part_number: str
    cad_file_name: str

    cad_center_m: Vector3
    r_component_from_cad: Matrix3

    grasp_position_m: Vector3
    grasp_orientation_rpy_rad: Vector3

    nominal_grasp_width_m: float

    def _mesh_manifest_entry(self):
        entry = _load_mesh_manifest()["components"][self.name]
        if entry["part_number"] != self.part_number:
            raise ValueError(
                f"Mesh manifest part_number mismatch for {self.name!r}: "
                f"expected {self.part_number!r}, "
                f"got {entry['part_number']!r}."
            )
        return entry

    @property
    def support_offset_z_m(self) -> float:
        return float(
            self._mesh_manifest_entry()["mesh"]["support_offset_z_m"]
        )

    def pybullet_mesh_geometry(self):
        entry = self._mesh_manifest_entry()
        return {
            "kind": "mesh",
            "visual_mesh": entry["visual_mesh"].replace("\\", "/"),
            "collision_mesh": entry["collision_mesh"].replace("\\", "/"),
            "mesh_scale_to_m": list(entry["pybullet_mesh_scale_to_m"]),
        }

    @property
    def gripper_joint_position_m(self) -> float:
        """
        Hand-E model opening = 2 * q.

        Therefore each finger joint position is exactly half
        the nominal grasp width.
        """
        return self.nominal_grasp_width_m / 2.0

    def t_component_tcp_grasp(self) -> np.ndarray:
        """
        Fixed transform from canonical component frame to TCP
        at the nominal grasp pose.
        """
        return origin_transform(
            list(self.grasp_position_m),
            list(self.grasp_orientation_rpy_rad),
        )

    def r_component_from_cad_array(self) -> np.ndarray:
        return np.asarray(
            self.r_component_from_cad,
            dtype=float,
        )

    def cad_point_to_component(
        self,
        cad_point_m: Vector3,
    ) -> np.ndarray:
        """
        Convert one point from manufacturer CAD coordinates
        to the canonical component frame.
        """
        point = np.asarray(
            cad_point_m,
            dtype=float,
        )

        center = np.asarray(
            self.cad_center_m,
            dtype=float,
        )

        return (
            self.r_component_from_cad_array()
            @ (point - center)
        )


IDENTITY_ROTATION: Matrix3 = (
    (1.0, 0.0, 0.0),
    (0.0, 1.0, 0.0),
    (0.0, 0.0, 1.0),
)


# ---------------------------------------------------------------------
# Component A
#
# norelem 07160-12X80
# Socket-head screw, M12 x 80.
#
# Manufacturer CAD:
#   X = longitudinal screw axis.
#   CAD bounding-box centre = (34, 0, 0) mm.
#
# Canonical component frame:
#   +X = from head toward screw tip.
#   origin = CAD bounding-box centre.
#
# The nominal M12 shaft starts at CAD x = 0 mm and has
# nominal length 80 mm. Its longitudinal midpoint is therefore
# CAD x = 40 mm:
#
#       40 mm - 34 mm = +6 mm
#
# The Hand-E closes transversely to the shaft.
# ---------------------------------------------------------------------

COMPONENT_A = IndustrialKittingComponentSpec(
    name="component_A",
    manufacturer="norelem",
    part_number="07160-12X80",
    cad_file_name="07160-12X80.stp",
    cad_center_m=(
        0.034,
        0.0,
        0.0,
    ),
    r_component_from_cad=IDENTITY_ROTATION,
    grasp_position_m=(
        0.006,
        0.0,
        0.0,
    ),
    grasp_orientation_rpy_rad=(
        math.pi,
        0.0,
        math.pi / 2.0,
    ),
    nominal_grasp_width_m=0.012,
)


# ---------------------------------------------------------------------
# Component B
#
# KIPP K2060.0030
# DIN 981 slotted round nut, M30 x 1.5.
#
# CAD geometry:
#   axial thickness = 7 mm
#   external cylindrical radius = 22.5 mm
#
# Canonical component frame:
#   origin = geometric axial centre
#            CAD (0, 0, 3.5 mm)
#   +Z = threaded-hole axis.
#
# Four slots interrupt the outside geometry along the cardinal
# directions. Therefore the deterministic grasp direction is
# rotated by 45 degrees so that the fingers close on intact
# portions of the external Ø45 mm cylindrical surface.
# ---------------------------------------------------------------------

COMPONENT_B = IndustrialKittingComponentSpec(
    name="component_B",
    manufacturer="KIPP",
    part_number="K2060.0030",
    cad_file_name="K2060.0030.stp",
    cad_center_m=(
        0.0,
        0.0,
        0.0035,
    ),
    r_component_from_cad=IDENTITY_ROTATION,
    grasp_position_m=(
        0.0,
        0.0,
        0.0,
    ),
    grasp_orientation_rpy_rad=(
        math.pi,
        0.0,
        math.pi / 4.0,
    ),
    nominal_grasp_width_m=0.045,
)


# ---------------------------------------------------------------------
# Component C
#
# norelem 22004-051524
# HTD 5M toothed pulley, 24 teeth.
#
# Manufacturer CAD:
#   CAD X = pulley rotational axis.
#
# Canonical component frame:
#   component +X = CAD +Y
#   component +Y = CAD +Z
#   component +Z = CAD +X
#
# CAD bounding-box centre along the original X axis:
#   x = 13.901444657142529 mm
#
# The grasp closes on the Ø42 mm external flange.
# ---------------------------------------------------------------------

COMPONENT_C = IndustrialKittingComponentSpec(
    name="component_C",
    manufacturer="norelem",
    part_number="22004-051524",
    cad_file_name="22004-051524.stp",
    cad_center_m=(
        0.013901444657142529,
        0.0,
        0.0,
    ),
    r_component_from_cad=(
        (0.0, 1.0, 0.0),
        (0.0, 0.0, 1.0),
        (1.0, 0.0, 0.0),
    ),
    grasp_position_m=(
        0.0,
        0.0,
        0.0,
    ),
    grasp_orientation_rpy_rad=(
        math.pi,
        0.0,
        0.0,
    ),
    nominal_grasp_width_m=0.042,
)


COMPONENT_SPECS: Dict[
    str,
    IndustrialKittingComponentSpec,
] = {
    COMPONENT_A.name: COMPONENT_A,
    COMPONENT_B.name: COMPONENT_B,
    COMPONENT_C.name: COMPONENT_C,
}


HANDE_OPEN_JOINT_POSITION_M = 0.025


def get_industrial_kitting_component_spec(
    component_name: str,
) -> IndustrialKittingComponentSpec:
    try:
        return COMPONENT_SPECS[component_name]
    except KeyError as exc:
        raise KeyError(
            f"Unknown industrial-kitting component: "
            f"{component_name!r}"
        ) from exc
