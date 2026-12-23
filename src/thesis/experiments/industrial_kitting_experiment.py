import os

from thesis.benchmarks.industrial_kitting.problem import (
    IndustrialKittingProblem,
)
from thesis.benchmarks.industrial_kitting.references import (
    CALIBRATION_DOMAIN_VALID_COUNT,
    CALIBRATION_FEASIBLE_COUNT,
    CALIBRATION_SEED,
    INDUSTRIAL_KITTING_OBJECTIVE_REFERENCES,
)
from thesis.optimization.registry import (
    run_optimizer,
    supported_methods,
)
from thesis.llm.gemini_structured_generator import (
    GeminiStructuredGenerator,
)
from thesis.proposers.industrial_kitting_vlm_proposer import (
    IndustrialKittingVLMProposer,
)
from thesis.proposers.industrial_kitting_rcp import (
    build_industrial_kitting_rcp,
    profile_metadata,
    serialize_profile,
)


SUPPORTED_METHODS = supported_methods()

def build_runtime_optimizer_config(
    method,
    optimizer_config,
    *,
    generator=None,
    visual_attachment=None,
    execution_provenance=None,
):
    config = dict(
        optimizer_config
        or {}
    )

    from thesis.experiments.industrial_kitting_v2 import is_v2_config, reject_v2_execution
    campaign = config.get("campaign")
    if execution_provenance is not None:
        from thesis.experiments.industrial_kitting_v2_provenance import build_provenance, validate_provenance
        identity = execution_provenance["identity"]
        validate_provenance(execution_provenance, build_provenance(
            config, budget=identity["budget"], seed=identity["seed"]))
    config.pop("campaign", None)
    if is_v2_config({"campaign": campaign}):
        # Offline construction requires supplied inputs, never automatic side effects.
        if (method != "vlm" or (generator is None and execution_provenance is None)
                or visual_attachment is None or "visual_context_metadata" not in config):
            reject_v2_execution({"campaign": campaign})
    from thesis.experiments.industrial_kitting_multimodal import validate_visual_config, prepare_visual_context
    choice = validate_visual_config(method, dict(config, **({"campaign": campaign} if campaign else {})))
    if method != "vlm":
        return config
    if choice != "none":
        if visual_attachment is None:
            config, visual_attachment = prepare_visual_context(config)
        else:
            from thesis.experiments.industrial_kitting_multimodal import validate_visual_metadata, _verify_png
            validate_visual_metadata(config["visual_context_metadata"])
            _verify_png(visual_attachment.data, config["visual_context_metadata"])
    elif visual_attachment is not None:
        raise ValueError("Text-only config cannot have an attachment.")
    config.pop("visual_context", None)
    config.pop("visual_context_metadata", None)

    mode = config.pop(
        "mode"
    )

    model = config.pop(
        "model"
    )

    temperature = config.pop(
        "temperature"
    )

    api_max_attempts = config.pop(
        "api_max_attempts"
    )

    api_retry_seconds = config.pop(
        "api_retry_seconds"
    )

    gemini_telemetry = config.pop("gemini_telemetry", False)

    if generator is None:
        api_key = os.getenv("GEMINI_API")
        if not api_key:
            raise RuntimeError(
                "Missing GEMINI_API environment variable."
            )
        generator = GeminiStructuredGenerator(
            model=model,
            temperature=temperature,
            api_max_attempts=api_max_attempts,
            api_retry_seconds=api_retry_seconds,
            api_key=api_key,
            **({"telemetry_enabled": True} if gemini_telemetry else {}),
        )

    profile = None
    if str(mode).strip().lower() == "rcp":
        profile = (execution_provenance["identity"]["rcp"]["text"]
                   if execution_provenance is not None
                   else serialize_profile(build_industrial_kitting_rcp()))

    proposer = IndustrialKittingVLMProposer(
        generator=generator,
        mode=mode,
        robot_capability_profile=profile,
        **({"campaign": campaign} if campaign else {}),
        **({"attachment": visual_attachment} if visual_attachment is not None else {}),
    )

    if execution_provenance is not None:
        import copy
        proposer.v2_provenance = copy.deepcopy(execution_provenance)
        proposer.v2_config = copy.deepcopy(optimizer_config)

    return {
        "proposer": proposer,
        **config,
    }

def run_industrial_kitting_experiment(
    *,
    method,
    budget,
    seed,
    gui=False,
    verbose_progress=False,
    debug_collisions=False,
    on_evaluation=None,
    optimizer_config=None,
    resume_state=None,
    on_checkpoint=None,
    visual_attachment=None,
):
    """
    Run one optimization experiment on the industrial-kitting benchmark.

    The benchmark, evaluator, objective, budget semantics, and result
    contract are shared across optimization methods.

    Only the optimization policy changes.
    """

    from thesis.experiments.industrial_kitting_v2 import is_v2_config
    if is_v2_config(optimizer_config):
        from thesis.experiments.industrial_kitting_v2_runtime import run_v2_experiment
        return run_v2_experiment(
            method=method, budget=budget, seed=seed, optimizer_config=optimizer_config,
            resume_state=resume_state, on_checkpoint=on_checkpoint, on_evaluation=on_evaluation,
            visual_attachment=visual_attachment, gui=gui, verbose_progress=verbose_progress,
            debug_collisions=debug_collisions)
    if resume_state is not None and (
            "v2_checkpoint_version" in resume_state.get("context", {})
            or is_v2_config(resume_state.get("context", {}).get("effective_optimizer_config"))):
        raise ValueError("A V2 checkpoint cannot be resumed through a historical protocol.")

    method = str(
        method
    ).strip().lower()

    budget = int(
        budget
    )

    seed = int(
        seed
    )

    if method not in SUPPORTED_METHODS:
        raise ValueError(
            f"Unsupported method {method!r}. "
            f"Supported methods: {SUPPORTED_METHODS}"
        )

    if budget <= 0:
        raise ValueError(
            "budget must be positive."
        )

    from thesis.experiments.industrial_kitting_multimodal import validate_visual_config, prepare_visual_context
    optimizer_config = dict(optimizer_config or {})
    choice = validate_visual_config(method, optimizer_config)
    if choice != "none" and resume_state is not None and "visual_context_metadata" not in optimizer_config:
        # Recover metadata, never pixels, from the saved checkpoint context.
        saved_config = resume_state.get("context", {}).get("effective_optimizer_config", {})
        if "visual_context_metadata" not in saved_config:
            raise ValueError("Visual resume checkpoint has no image provenance.")
        optimizer_config["visual_context_metadata"] = saved_config["visual_context_metadata"]
    if choice != "none" and resume_state is None and visual_attachment is None:
        optimizer_config, visual_attachment = prepare_visual_context(optimizer_config)
    if visual_attachment is not None:
        from thesis.experiments.industrial_kitting_multimodal import validate_visual_metadata, _verify_png
        if choice == "none":
            raise ValueError("Text-only config cannot have an attachment.")
        validate_visual_metadata(optimizer_config["visual_context_metadata"])
        _verify_png(visual_attachment.data, optimizer_config["visual_context_metadata"])
    context = None
    if method == "vlm" and (resume_state is not None or on_checkpoint is not None):
        from thesis.experiments.industrial_kitting_vlm_resume import checkpoint_context, search_config
        from thesis.optimization.vlm_checkpoint import validate_checkpoint, result_from_checkpoint

        context = checkpoint_context(optimizer_config)
        if resume_state is not None:
            resume_state = validate_checkpoint(
                resume_state, budget=budget, seed=seed,
                config=search_config(optimizer_config), context=context)

    if choice != "none" and (resume_state is None or resume_state["operation"] != "complete") and visual_attachment is None:
        optimizer_config, visual_attachment = prepare_visual_context(optimizer_config)

    if context is not None and resume_state is not None and resume_state["operation"] == "complete":
        # A completed checkpoint needs neither an evaluator nor a provider client.
        optimization_result = result_from_checkpoint(resume_state)
        runtime_optimizer_config = None
    else:
        problem = IndustrialKittingProblem(
            gui=gui,
            verbose_progress=verbose_progress,
            debug_collisions=debug_collisions,
        )
        runtime_optimizer_config = build_runtime_optimizer_config(
            method, optimizer_config,
            **({"visual_attachment": visual_attachment} if choice != "none" else {}))
        if context is not None:
            runtime_optimizer_config["checkpoint_context"] = context
        optimization_result = run_optimizer(
            method, problem, budget=budget, seed=seed,
            resume_state=resume_state, on_checkpoint=on_checkpoint,
            on_evaluation=on_evaluation, optimizer_config=runtime_optimizer_config,
        )

    rcp_metadata = {}
    if method == "vlm" and (
        runtime_optimizer_config["proposer"].mode if runtime_optimizer_config is not None
        else optimizer_config["mode"]
    ) == "rcp":
        rcp_metadata = {
            "experiment_variant": "vlm_rcp",
            "robot_capability_profile": context["robot_capability_profile"] if context is not None else profile_metadata(
                runtime_optimizer_config["proposer"].robot_capability_profile
            ),
        }
        optimization_result.update(rcp_metadata)

    if choice != "none":
        visual_metadata = optimizer_config["visual_context_metadata"]
        rcp_metadata.update(experiment_variant="vlm_visual", visual_context=visual_metadata)
        optimization_result.update(rcp_metadata)

    from thesis.experiments.industrial_kitting_v2 import is_v2_config, build_condition_metadata
    if is_v2_config(optimizer_config):
        rcp_metadata = build_condition_metadata(optimizer_config)
        optimization_result.update(rcp_metadata)

    return {
        "benchmark": "industrial_kitting",
        "method": method,
        "seed": seed,
        "budget": budget,
        "objective": {
            "sense": "minimize",
            "time_weight": 0.5,
            "area_weight": 0.5,
            "references": dict(
                INDUSTRIAL_KITTING_OBJECTIVE_REFERENCES
            ),
        },
        "calibration": {
            "seed": CALIBRATION_SEED,
            "domain_valid_count": (
                CALIBRATION_DOMAIN_VALID_COUNT
            ),
            "feasible_count": (
                CALIBRATION_FEASIBLE_COUNT
            ),
        },
        "optimization_result": (
            optimization_result
        ),
        **rcp_metadata,
    }
