from thesis.benchmarks.industrial_kitting.domain import (
    validate_layout_domain,
)
from thesis.benchmarks.industrial_kitting.candidate import (
    resolve_candidate,
)
from thesis.benchmarks.industrial_kitting.metrics import (
    compute_industrial_kitting_workcell_bbox,
)
from thesis.benchmarks.industrial_kitting.objective import (
    compute_industrial_kitting_objective,
)
from thesis.benchmarks.industrial_kitting.references import (
    INDUSTRIAL_KITTING_OBJECTIVE_REFERENCES,
)
from thesis.evaluator.industrial_kitting_sequence_validator import (
    IndustrialKittingSequenceValidator,
)


def evaluate_industrial_kitting_candidate(
    benchmark_definition,
    candidate,
    gui=False,
    verbose_progress=False,
    debug_collisions=False,
):
    """
    Evaluate one 15D industrial-kitting layout candidate.

    Evaluation order:
        domain
        -> deterministic layout resolution
        -> workcell area
        -> exact multi-task motion validation
        -> normalized objective

    Objective:
        J = 0.5 * T_hat + 0.5 * A_hat

    The normalization uses fixed empirical calibration references.

    No clamping is applied.

    Infeasible layouts have:
        objective = None
        T_hat = None
        A_hat = None
    """

    domain_result = validate_layout_domain(
        benchmark_definition,
        candidate,
    )

    if not domain_result["in_domain"]:
        return {
            "in_domain": False,
            "motion_feasible": False,
            "failure_reasons": list(
                domain_result["failure_reasons"]
            ),
            "cycle_time_s": None,
            "task_cycle_time_s": None,
            "workcell_area_m2": None,
            "workcell_bbox": None,
            "objective": None,
            "T_hat": None,
            "A_hat": None,
            "manipulability_metrics": None,
            "waypoint_results": [],
            "segment_results": [],
            "task_count": 3,
            "cycle_time_model": None,
        }

    resolved = resolve_candidate(
        benchmark_definition,
        candidate,
    )

    workcell_bbox = (
        compute_industrial_kitting_workcell_bbox(
            benchmark_definition,
            resolved["resolved_scene"],
        )
    )

    validator = (
        IndustrialKittingSequenceValidator(
            gui=gui,
            verbose_progress=verbose_progress,
            debug_collisions=debug_collisions,
        )
    )

    motion_result = (
        validator.validate_candidate(
            benchmark_definition,
            candidate,
        )
    )

    objective_result = (
        compute_industrial_kitting_objective(
            motion_feasible=motion_result[
                "motion_feasible"
            ],
            cycle_time_s=motion_result[
                "cycle_time_s"
            ],
            workcell_area_m2=workcell_bbox[
                "area_m2"
            ],
            references=(
                INDUSTRIAL_KITTING_OBJECTIVE_REFERENCES
            ),
        )
    )

    return {
        "in_domain": True,
        "motion_feasible": bool(
            motion_result[
                "motion_feasible"
            ]
        ),
        "failure_reasons": list(
            motion_result[
                "failure_reasons"
            ]
        ),
        "cycle_time_s": motion_result[
            "cycle_time_s"
        ],
        "task_cycle_time_s": motion_result[
            "task_cycle_time_s"
        ],
        "workcell_area_m2": (
            workcell_bbox[
                "area_m2"
            ]
        ),
        "workcell_bbox": (
            workcell_bbox
        ),
        "objective": objective_result[
            "objective"
        ],
        "T_hat": objective_result[
            "T_hat"
        ],
        "A_hat": objective_result[
            "A_hat"
        ],
        "manipulability_metrics": (
            motion_result[
                "manipulability_metrics"
            ]
        ),
        "waypoint_results": (
            motion_result[
                "waypoint_results"
            ]
        ),
        "segment_results": (
            motion_result[
                "segment_results"
            ]
        ),
        "task_count": motion_result[
            "task_count"
        ],
        "cycle_time_model": (
            motion_result[
                "cycle_time_model"
            ]
        ),
    }
