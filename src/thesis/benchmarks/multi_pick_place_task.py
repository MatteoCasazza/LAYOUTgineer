from copy import deepcopy


# Development geometry for the first 3-cube smoke benchmark.
#
# This is not yet the final experimental geometry.
# The three tasks are intentionally arranged symmetrically so that
# the first implementation can be validated before discussing a
# final harder layout with Christian.
THREE_CUBE_TASK_PAIRS = (
    {
        "cube_name": "task_object_1",
        "target_name": "target_area_1",
        "cube_xy": (-0.12, -0.32),
        "target_xy": (-0.12, +0.32),
    },
    {
        "cube_name": "task_object_2",
        "target_name": "target_area_2",
        "cube_xy": (0.0, -0.32),
        "target_xy": (0.0, +0.32),
    },
    {
        "cube_name": "task_object_3",
        "target_name": "target_area_3",
        "cube_xy": (+0.12, -0.32),
        "target_xy": (+0.12, +0.32),
    },
)


def find_first_object(
    layout,
    object_type,
):
    for obj in layout.get(
        "objects",
        [],
    ):
        if obj.get(
            "object_type"
        ) == object_type:
            return obj

    raise RuntimeError(
        f"Missing object_type={object_type!r}"
    )


def find_object_by_name(
    layout,
    object_name,
):
    matches = [
        obj
        for obj in layout.get(
            "objects",
            [],
        )
        if obj.get(
            "object_name"
        ) == object_name
    ]

    if len(matches) != 1:
        raise RuntimeError(
            f"Expected exactly one object_name="
            f"{object_name!r}; found {len(matches)}"
        )

    return matches[0]


def build_three_cube_task_layout(
    template_layout,
):
    """
    Replace the single task_object / target_area pair in the
    template with three ordered pick-place pairs.

    Other scene objects, including robot_base and table, are
    preserved exactly.
    """

    layout = deepcopy(
        template_layout
    )

    cube_template = deepcopy(
        find_first_object(
            layout,
            "task_object",
        )
    )

    target_template = deepcopy(
        find_first_object(
            layout,
            "target_area",
        )
    )

    preserved_objects = [
        obj
        for obj in layout.get(
            "objects",
            [],
        )
        if obj.get(
            "object_type"
        )
        not in {
            "task_object",
            "target_area",
        }
    ]

    task_objects = []

    for pair in THREE_CUBE_TASK_PAIRS:
        cube = deepcopy(
            cube_template
        )

        cube[
            "object_name"
        ] = pair[
            "cube_name"
        ]

        cube[
            "object_type"
        ] = "task_object"

        cube[
            "position"
        ][0] = float(
            pair[
                "cube_xy"
            ][0]
        )

        cube[
            "position"
        ][1] = float(
            pair[
                "cube_xy"
            ][1]
        )

        target = deepcopy(
            target_template
        )

        target[
            "object_name"
        ] = pair[
            "target_name"
        ]

        target[
            "object_type"
        ] = "target_area"

        target[
            "position"
        ][0] = float(
            pair[
                "target_xy"
            ][0]
        )

        target[
            "position"
        ][1] = float(
            pair[
                "target_xy"
            ][1]
        )

        task_objects.extend(
            [
                cube,
                target,
            ]
        )

    layout[
        "objects"
    ] = (
        preserved_objects
        + task_objects
    )

    return layout


def get_ordered_task_pairs(
    layout,
):
    """
    Return the three task pairs in the fixed execution order:
        cube 1 -> target 1
        cube 2 -> target 2
        cube 3 -> target 3
    """

    result = []

    for pair_index, pair in enumerate(
        THREE_CUBE_TASK_PAIRS,
        start=1,
    ):
        cube = find_object_by_name(
            layout,
            pair[
                "cube_name"
            ],
        )

        target = find_object_by_name(
            layout,
            pair[
                "target_name"
            ],
        )

        result.append(
            {
                "task_index": (
                    pair_index
                ),
                "cube": cube,
                "target": target,
            }
        )

    return result