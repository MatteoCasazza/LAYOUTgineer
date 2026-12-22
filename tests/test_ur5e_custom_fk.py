import numpy as np
import pybullet as p

from thesis.configs.robot_config import UR5E_HANDE_CONFIG
from thesis.kinematics.ur5e_kinematics import (
    forward_kinematics_tcp,
    forward_kinematics_tool0,
)


def set_arm(robot_id, joints):
    for joint_index, value in zip(
        UR5E_HANDE_CONFIG.arm_joint_indices,
        joints,
    ):
        p.resetJointState(
            robot_id,
            joint_index,
            value,
        )

    p.performCollisionDetection()


def pybullet_transform(robot_id, link_index):
    state = p.getLinkState(
        robot_id,
        link_index,
        computeForwardKinematics=True,
    )

    rotation = np.array(
        p.getMatrixFromQuaternion(state[5]),
        dtype=float,
    ).reshape(3, 3)

    transform = np.eye(4, dtype=float)
    transform[:3, :3] = rotation
    transform[:3, 3] = state[4]

    return transform


def print_comparison(label, custom, pybullet):
    print()
    print(label)

    print("custom position:")
    print(custom[:3, 3])

    print("PyBullet position:")
    print(pybullet[:3, 3])

    position_error = np.linalg.norm(
        custom[:3, 3] - pybullet[:3, 3]
    )

    rotation_difference = (
        custom[:3, :3].T
        @ pybullet[:3, :3]
    )

    cos_angle = (
        np.trace(rotation_difference) - 1.0
    ) / 2.0

    cos_angle = np.clip(
        cos_angle,
        -1.0,
        1.0,
    )

    orientation_error = np.arccos(
        cos_angle
    )

    print(
        f"position error = "
        f"{position_error:.12f} m"
    )

    print(
        f"orientation error = "
        f"{orientation_error:.12f} rad"
    )


def main():
    client = p.connect(p.DIRECT)

    try:
        robot_id = p.loadURDF(
            UR5E_HANDE_CONFIG.urdf_path,
            basePosition=[0.0, 0.0, 0.0],
            baseOrientation=[0.0, 0.0, 0.0, 1.0],
            useFixedBase=True,
        )

        tests = {
            "zero": [
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
            ],
            "home": list(
                UR5E_HANDE_CONFIG.home_joints
            ),
            "benchmark_grasp": [
                0.07410470503122926,
                -2.0001941312855256,
                2.7498806245305594,
                -2.32047641020161,
                -1.5706066231436489,
                -1.496729150633021,
            ],
            "benchmark_transfer": [
                0.991003497147335,
                -1.3484153489326143,
                1.635612315855549,
                -1.8579966676671273,
                -1.5707956670848378,
                -0.5797930648307653,
            ],
        }

        for name, joints in tests.items():
            print()
            print("=" * 70)
            print(name)
            print("=" * 70)

            set_arm(
                robot_id,
                joints,
            )

            custom_tool0 = (
                forward_kinematics_tool0(joints)
            )

            bullet_tool0 = pybullet_transform(
                robot_id,
                8,
            )

            print_comparison(
                "TOOL0",
                custom_tool0,
                bullet_tool0,
            )

            custom_tcp = (
                forward_kinematics_tcp(joints)
            )

            bullet_tcp = pybullet_transform(
                robot_id,
                13,
            )

            print_comparison(
                "TCP / robotiq_hande_end",
                custom_tcp,
                bullet_tcp,
            )

    finally:
        p.disconnect(client)


if __name__ == "__main__":
    main()