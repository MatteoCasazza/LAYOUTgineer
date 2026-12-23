from copy import deepcopy

from thesis.benchmarks.industrial_kitting.domain import (
    validate_layout_domain,
)
from thesis.benchmarks.industrial_kitting.candidate import (
    resolve_candidate,
)


def build_industrial_kitting_scene(
    benchmark_definition,
    candidate,
):
    """
    Build the resolved physical scene and semantic task for one
    geometrically valid 15D industrial-kitting candidate.

    No PyBullet, IK, collision checking, cycle time or objective
    evaluation is performed here.
    """

    domain_result = validate_layout_domain(
        benchmark_definition,
        candidate,
    )

    if not domain_result["in_domain"]:
        raise ValueError(
            "Candidate outside industrial-kitting layout domain: "
            f"{domain_result['failure_reasons']}"
        )

    resolved = resolve_candidate(
        benchmark_definition,
        candidate,
    )

    resolved_scene = resolved[
        "resolved_scene"
    ]

    resolved_task = resolved[
        "resolved_task"
    ]

    physical_objects = []

    table = deepcopy(
        benchmark_definition[
            "environment"
        ][
            "table"
        ]
    )

    physical_objects.append(
        {
            "name": "table",
            "role": "table",
            "geometry": {
                "kind": "box",
                "dimensions": list(
                    table["dimensions"]
                ),
            },
            "position": list(
                table["position"]
            ),
            "orientation_rpy": [
                0.0,
                0.0,
                0.0,
            ],
        }
    )

    # Source stations remain optimized logical frames, not physical bodies.
    for resource_name in ("tray",):
        resource_definition = (
            benchmark_definition[
                "resources"
            ][resource_name]
        )

        physical_objects.append(
            {
                "name": resource_name,
                "role": resource_definition[
                    "kind"
                ],
                "geometry": deepcopy(resource_definition["geometry"]),
                "world_transform": deepcopy(
                    resolved_scene[
                        "resources"
                    ][
                        resource_name
                    ][
                        "world_transform"
                    ]
                ),
            }
        )

    for (
        component_name,
        component_definition,
    ) in benchmark_definition[
        "components"
    ].items():

        physical_objects.append(
            {
                "name": component_name,
                "role": "task_object",
                "label": component_definition[
                    "label"
                ],
                "geometry": deepcopy(
                    component_definition[
                        "geometry"
                    ]
                ),
                "world_transform": deepcopy(
                    resolved_scene[
                        "components"
                    ][
                        component_name
                    ][
                        "world_transform"
                    ]
                ),
            }
        )

    robot_definition = (
        benchmark_definition[
            "resources"
        ][
            "robot"
        ]
    )

    robot = {
        "name": "robot",
        "model": robot_definition[
            "model"
        ],
        "world_transform": deepcopy(
            resolved_scene[
                "resources"
            ][
                "robot"
            ][
                "world_transform"
            ]
        ),
    }

    return {
        "domain": deepcopy(
            domain_result
        ),
        "robot": robot,
        "physical_objects": (
            physical_objects
        ),
        "resolved_task": deepcopy(
            resolved_task
        ),
    }
