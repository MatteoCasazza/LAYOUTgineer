"""Case 1 V2 definitions. Execution requires verified Phase 3 provenance."""
import copy

PROTOCOL_NAME = "visual_rcp_v2"
CONDITIONS = {"baseline": "vlm_visual_v2", "rcp": "vlm_visual_rcp_v2"}
EXECUTION_BLOCK_REASON = (
    "Case 1 V2 requires validated Phase 3 provenance and exact inputs; "
    "unprepared execution is blocked."
)


def is_v2_config(config):
    return (config or {}).get("campaign") == PROTOCOL_NAME


def reject_v2_execution(config=None, *, protocol_name=None, resume_state=None):
    """Reject unprepared calls; the prepared path uses specific input validators."""
    saved_config = (resume_state or {}).get("context", {}).get("effective_optimizer_config", {})
    if protocol_name == PROTOCOL_NAME or is_v2_config(config) or is_v2_config(saved_config):
        raise RuntimeError(EXECUTION_BLOCK_REASON)


def configure_protocol(*, budget=None):
    """Prepare a copy; None means unassigned, never a default final budget."""
    from thesis.experiments.industrial_kitting_protocol import get_protocol
    if budget is not None and (type(budget) is not int or budget <= 0):
        raise ValueError("An explicit budget must be a positive integer.")
    protocol = get_protocol(PROTOCOL_NAME)
    protocol["budget"] = budget
    return protocol


def condition_config(condition):
    from thesis.experiments.industrial_kitting_protocol import get_method_config
    modes = {value: key for key, value in CONDITIONS.items()}
    if condition not in modes:
        raise ValueError("Unknown V2 condition.")
    config = get_method_config(configure_protocol(), "vlm")
    config["mode"] = modes[condition]
    return config


def condition_identifier(config):
    if not is_v2_config(config):
        raise ValueError("Expected a V2 campaign config.")
    try:
        return CONDITIONS[config["mode"]]
    except KeyError as exc:
        raise ValueError("Unknown V2 mode.") from exc


def build_condition_metadata(config, *, profile_text=None):
    """Compose both input identities without renderer, inference or evaluator."""
    from thesis.experiments.industrial_kitting_multimodal import validate_visual_config
    from thesis.proposers.industrial_kitting_rcp import (
        build_industrial_kitting_rcp, serialize_profile, profile_metadata,
    )
    condition = condition_identifier(config)
    validate_visual_config("vlm", config)
    metadata = {
        "protocol_name": PROTOCOL_NAME,
        "experiment_variant": condition,
        "visual_context": copy.deepcopy(config["visual_context_metadata"]),
    }
    if config["mode"] == "rcp":
        if profile_text is None:
            profile_text = serialize_profile(build_industrial_kitting_rcp())
        metadata["robot_capability_profile"] = profile_metadata(profile_text)
    return metadata


def ensure_output_available(path, *, overwrite=False):
    """V2 never authorizes replacement, including an explicit overwrite flag.

    This read-only check is followed by RunStore's exclusive reservation.
    It never grants permission to replace an existing run.
    """
    from pathlib import Path
    if overwrite:
        raise ValueError("V2 output replacement is forbidden.")
    if Path(path).exists():
        raise FileExistsError("V2 output already exists.")
