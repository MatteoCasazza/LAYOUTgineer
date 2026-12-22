import pybullet as p

from thesis.configs.robot_config import (
    UR5E_HANDE_CONFIG,
)
from thesis.kinematics.ur5e_analytic_ik import (
    equivalent_joint_values,
    expand_solution_with_joint_limits,
    evaluate_solution_against_tcp,
)
from thesis.kinematics.ur5e_kinematics import (
    forward_kinematics_tcp,
)


def get_arm_joint_limits(robot_id):
    limits = []

    for joint_index in (
        UR5E_HANDE_CONFIG.arm_joint_indices
    ):
        info = p.getJointInfo(
            robot_id,
            joint_index,
        )

        limits.append(
            (
                float(info[8]),
                float(info[9]),
            )
        )

    return limits


def main():
    client = p.connect(
        p.DIRECT
    )

    try:
        robot_id = p.loadURDF(
            UR5E_HANDE_CONFIG.urdf_path,
            useFixedBase=True,
        )

        joint_limits = (
            get_arm_joint_limits(
                robot_id
            )
        )

        #
        # Known analytical/PyBullet-compatible configuration
        # from the benchmark grasp.
        #
        original_solution = [
            0.07410470503122926,
            -2.0001941312855256,
            2.7498806245305594,
            -2.32047641020161,
            -1.5706066231436489,
            -1.496729150633021,
        ]

        print()
        print("=" * 72)
        print(
            "JOINT ANGLE REPRESENTATION TEST"
        )
        print("=" * 72)

        print()
        print("URDF joint limits:")

        for joint_number, (
            angle,
            limits,
        ) in enumerate(
            zip(
                original_solution,
                joint_limits,
            ),
            start=1,
        ):
            lower, upper = limits

            equivalents = (
                equivalent_joint_values(
                    angle,
                    lower,
                    upper,
                )
            )

            print()
            print(
                f"q{joint_number}"
            )

            print(
                f"  original = "
                f"{angle:.12f}"
            )

            print(
                f"  limits   = "
                f"[{lower:.12f}, "
                f"{upper:.12f}]"
            )

            print(
                "  equivalent values:"
            )

            for value in equivalents:
                print(
                    f"    {value:.12f}"
                )

        configurations = (
            expand_solution_with_joint_limits(
                original_solution,
                joint_limits,
            )
        )

        print()
        print("=" * 72)
        print(
            f"Equivalent full configurations: "
            f"{len(configurations)}"
        )

        #
        # FK reference pose.
        #
        target_tcp = (
            forward_kinematics_tcp(
                original_solution
            )
        )

        max_position_error = 0.0
        max_orientation_error = 0.0

        all_within_limits = True

        for configuration in (
            configurations
        ):
            for value, limits in zip(
                configuration,
                joint_limits,
            ):
                lower, upper = limits

                if not (
                    lower <= value <= upper
                ):
                    all_within_limits = False

            errors = (
                evaluate_solution_against_tcp(
                    configuration,
                    target_tcp,
                )
            )

            max_position_error = max(
                max_position_error,
                errors["position_error"],
            )

            max_orientation_error = max(
                max_orientation_error,
                errors[
                    "orientation_error"
                ],
            )

        print(
            f"All configurations within "
            f"joint limits: "
            f"{all_within_limits}"
        )

        print()
        print(
            "Maximum raw FK position error:"
        )
        print(
            f"  {max_position_error:.16e} m"
        )

        print()
        print(
            "Maximum raw FK orientation error:"
        )
        print(
            f"  {max_orientation_error:.16e} rad"
        )

        print()
        print(
            "First configurations:"
        )

        for index, configuration in (
            enumerate(
                configurations[:10],
                start=1,
            )
        ):
            print(
                f"{index:3d}: ["
                + ", ".join(
                    f"{value:.6f}"
                    for value in configuration
                )
                + "]"
            )

    finally:
        p.disconnect(
            client
        )


if __name__ == "__main__":
    main()
