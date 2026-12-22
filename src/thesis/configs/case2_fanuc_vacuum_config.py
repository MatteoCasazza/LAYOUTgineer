"""Runtime Fanuc config: indices resolved by name, no UR5e IK assumptions."""
from thesis.configs.robot_config import RobotConfig


def robot_config(urdf_path, joints, links):
    return RobotConfig(
        name="case2_fanuc_vacuum_proxy_v1", urdf_path=str(urdf_path),
        arm_joint_indices=[joints[f"J{i}"] for i in range(1, 7)],
        ee_link_index=links["vacuum_tcp"], home_joints=[0.0] * 6,
        base_position=[0.0, 0.0, 0.0], base_orientation_rpy=[0.0, 0.0, 0.0],
    )
