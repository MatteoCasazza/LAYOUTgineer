import math

from thesis.kinematics.ur5e_analytic_ik import (
    evaluate_solution_against_tcp,
    solve_tcp_ik,
)
from thesis.kinematics.ur5e_kinematics import (
    forward_kinematics_tcp,
)


def angular_distance(q_a, q_b):
    return math.sqrt(
        sum(
            math.atan2(
                math.sin(a - b),
                math.cos(a - b),
            ) ** 2
            for a, b in zip(q_a, q_b)
        )
    )


def main():
    tests = {
        "home": [
            0.0,
            -1.57,
            1.57,
            -1.57,
            -1.57,
            0.0,
        ],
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

    for name, original_joints in tests.items():
        print()
        print("=" * 80)
        print(name)
        print("=" * 80)

        target_tcp = forward_kinematics_tcp(
            original_joints
        )

        solutions = solve_tcp_ik(
            target_tcp,
            q6_des=original_joints[5],
        )

        print(
            f"Number of analytical solutions: "
            f"{len(solutions)}"
        )

        ranked = []

        for index, solution in enumerate(
            solutions,
            start=1,
        ):
            errors = evaluate_solution_against_tcp(
                solution,
                target_tcp,
            )

            distance = angular_distance(
                solution,
                original_joints,
            )

            ranked.append(
                (
                    distance,
                    index,
                    solution,
                    errors,
                )
            )

        ranked.sort(
            key=lambda item: item[0]
        )

        for (
            distance,
            index,
            solution,
            errors,
        ) in ranked:
            print()
            print(
                f"solution {index}"
            )

            print(
                "  q = ["
                + ", ".join(
                    f"{value:.9f}"
                    for value in solution
                )
                + "]"
            )

            print(
                "  distance from original = "
                f"{distance:.12f} rad"
            )

            print(
                "  position error = "
                f"{errors['position_error']:.12f} m"
            )

            print(
                "  orientation error = "
                f"{errors['orientation_error']:.12f} rad"
            )


if __name__ == "__main__":
    main()