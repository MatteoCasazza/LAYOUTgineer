from dataclasses import dataclass
from typing import List, Optional


@dataclass
class RobotConfig:
    name: str
    urdf_path: str
    ee_link_index: int
    arm_joint_indices: List[int]
    home_joints: List[float]
    target_orientation_rpy: Optional[List[float]] = None
    gripper_joint_indices: Optional[List[int]] = None
    gripper_open_positions: Optional[List[float]] = None
    gripper_closed_positions: Optional[List[float]] = None
    gripper_grasp_positions: Optional[List[float]] = None
    base_position: Optional[List[float]] = None
    base_orientation_rpy: Optional[List[float]] = None
    grasp_offset_in_ee_frame: Optional[List[float]] = None


UR5E_HANDE_CONFIG = RobotConfig(
    name="ur5e_hande",
    urdf_path="src/thesis/models/robots/ur5e_hande/urdf/ur5e_hande.urdf",
    ee_link_index=13,  # robotiq_hande_end
    arm_joint_indices=[1, 2, 3, 4, 5, 6],
    home_joints=[0.0, -1.57, 1.57, -1.57, -1.57, 0.0],
    target_orientation_rpy=[3.14159265359, 0.0, 0.0],
    gripper_joint_indices=[11, 12],
    gripper_open_positions=[0.025, 0.025],
    gripper_closed_positions=[0.0, 0.0],
    gripper_grasp_positions=[0.020, 0.020],
    base_position=[0.45, 0.0, 0.45],
    base_orientation_rpy=[0.0, 0.0, 0.0],
    grasp_offset_in_ee_frame=[0.0, 0.0, -0.005],
)


UR5E_HANDE_KITTING_CONFIG = RobotConfig(
    name="ur5e_hande_kitting",
    urdf_path=(
        "src/thesis/models/robots/ur5e_hande/urdf/"
        "ur5e_hande_kitting.urdf"
    ),
    ee_link_index=13,  # robotiq_hande_end
    arm_joint_indices=[1, 2, 3, 4, 5, 6],
    home_joints=[0.0, -1.57, 1.57, -1.57, -1.57, 0.0],
    target_orientation_rpy=[3.14159265359, 0.0, 0.0],
    gripper_joint_indices=[11, 12],
    gripper_open_positions=[0.025, 0.025],
    gripper_closed_positions=[0.0, 0.0],
    # The industrial kitting benchmark uses an explicit per-object
    # finger joint position at every grasp waypoint.
    gripper_grasp_positions=None,
    base_position=[0.45, 0.0, 0.45],
    base_orientation_rpy=[0.0, 0.0, 0.0],
    # Industrial kitting uses complete rigid component->TCP transforms.
    grasp_offset_in_ee_frame=None,
)


UR5E_CONFIG = RobotConfig(
    name="ur5e",
    urdf_path="src/thesis/models/robots/ur5e/urdf/ur5e.urdf",
    ee_link_index=8,
    arm_joint_indices=[1, 2, 3, 4, 5, 6],
    home_joints=[0.0, -1.57, 1.57, -1.57, -1.57, 0.0],
    target_orientation_rpy=[3.14159265359, 0.0, 0.0],
    gripper_joint_indices=None,
    gripper_open_positions=None,
    gripper_closed_positions=None,
)

# percorso non aggiornato
PANDA_CONFIG = RobotConfig(
    name="panda",
    urdf_path="franka_panda/panda.urdf",
    ee_link_index=11,
    arm_joint_indices=[0, 1, 2, 3, 4, 5, 6],
    home_joints=[0.0, -0.6, 0.0, -2.2, 0.0, 1.6, 0.8],
    target_orientation_rpy=[3.14159265359, 0.0, 0.0],
    gripper_joint_indices=None,
    gripper_open_positions=None,
    gripper_closed_positions=None,
)