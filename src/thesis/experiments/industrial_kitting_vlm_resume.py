"""Compatibility checks and conservative migration of industrial-kitting VLM state."""

import copy
import math

from thesis.experiments.industrial_kitting_protocol import get_method_config, get_protocol
from thesis.optimization.vlm_checkpoint import new_checkpoint, validate_checkpoint
from thesis.proposers.industrial_kitting_rcp import (
    build_industrial_kitting_rcp, profile_metadata, serialize_profile,
)


def search_config(config):
    return {key: config[key] for key in ("batch_size", "top_k", "max_failed")}


def checkpoint_context(config):
    from thesis.experiments.industrial_kitting_multimodal import validate_visual_config, validate_visual_metadata
    choice = validate_visual_config("vlm", config)
    if choice != "none":
        if "visual_context_metadata" not in config:
            raise ValueError("Visual checkpoint requires image provenance.")
        validate_visual_metadata(config["visual_context_metadata"])
    context = {"effective_optimizer_config": copy.deepcopy(config)}
    if config["mode"] == "rcp":
        context["robot_capability_profile"] = profile_metadata(
            serialize_profile(build_industrial_kitting_rcp()))
    return context


def validate_vlm_document(document, *, allow_legacy=False):
    """Return a validated copy; never write/mutate the source result document."""
    document = copy.deepcopy(document)
    try:
        protocol = get_protocol(document["protocol"]["name"])
        config = document["effective_optimizer_config"]
        expected = get_method_config(protocol, "vlm")
        mode = config["mode"]
        if mode not in ("baseline", "rcp"):
            raise ValueError("Invalid VLM mode.")
        expected["mode"] = mode
        if "gemini_telemetry" in config:
            if type(config["gemini_telemetry"]) is not bool:
                raise ValueError("gemini_telemetry must be a boolean.")
            expected["gemini_telemetry"] = config["gemini_telemetry"]
        from thesis.experiments.industrial_kitting_multimodal import validate_visual_config, validate_visual_metadata
        choice = validate_visual_config("vlm", config)
        if "visual_context" in config:
            expected["visual_context"] = choice
        if choice != "none":
            expected["visual_context_metadata"] = validate_visual_metadata(config["visual_context_metadata"])
        variant = "vlm_visual" if choice != "none" else f"vlm_{mode}"
        if document.get("visual_context") != config.get("visual_context_metadata"):
            raise ValueError("Incompatible wrapper visual context/hash.")
        if (document["method"] != "vlm" or document["benchmark"] != "industrial_kitting"
                or document["protocol"] != protocol or document["budget"] != protocol["budget"]
                or document["experiment_variant"] != variant
                or type(document["seed"]) is not int or config != expected
                or document["optimizer_config"] != config):
            raise ValueError("Incompatible VLM method, seed, budget, protocol, mode or effective config.")
        context = checkpoint_context(config)
        if document.get("robot_capability_profile") != context.get("robot_capability_profile"):
            raise ValueError("Incompatible RCP profile version or SHA-256.")
        elapsed = document["elapsed_wall_time_s"]
        if type(elapsed) not in (int, float) or not math.isfinite(elapsed) or elapsed < 0:
            raise ValueError("Invalid VLM elapsed time.")
        if document["status"] not in ("running", "failed", "interrupted", "complete"):
            raise ValueError("Invalid VLM status.")
        if not isinstance(document["output_path"], str) or not document["output_path"]:
            raise ValueError("Missing VLM output path.")
        records = document["records"]
        if (not isinstance(records, list) or type(document["completed_evaluations"]) is not int
                or document["completed_evaluations"] != len(records)):
            raise ValueError("VLM wrapper evaluation count disagrees with records.")
        if "checkpoint" not in document:
            if not allow_legacy:
                raise ValueError("VLM document has no checkpoint.")
            count = len(records)
            if (document["status"] == "complete" or not 0 < count < document["budget"]
                    or count % config["batch_size"]
                    or any(key in document for key in (
                        "pending_batch", "next_generation", "generation_history", "optimization_result"))):
                raise ValueError("Legacy VLM partial has an incomplete batch or ambiguous state; cannot resume safely.")
            state = new_checkpoint(budget=document["budget"], seed=document["seed"],
                                   config=search_config(config), context=context)
            generation = count // config["batch_size"]
            state.update(records=copy.deepcopy(records), completed_evaluations=count,
                         next_generation=generation)
            state["lineage"].update(
                origin="legacy_records", historical_generation_metadata="unavailable",
                missing_generation_metadata=list(range(generation)),
                migration="Reconstructed from legacy records at a complete batch boundary; no historical generation metadata available.",
            )
            # Leave history empty: never invent optimization_analysis or other metadata.
            document["checkpoint"] = state
        state = validate_checkpoint(
            document["checkpoint"], budget=document["budget"], seed=document["seed"],
            config=search_config(config), context=context)
        if state["records"] != records or state["completed_evaluations"] != len(records):
            raise ValueError("VLM checkpoint and wrapper records disagree.")
        if document["status"] == "complete" and state["operation"] != "complete":
            raise ValueError("Complete VLM document has unfinished state.")
        if "optimization_result" in document:
            from thesis.optimization.vlm_checkpoint import result_from_checkpoint

            expected_result = result_from_checkpoint(state)
            if choice != "none" and (
                    document["optimization_result"].get("visual_context") != config["visual_context_metadata"]
                    or document["optimization_result"].get("experiment_variant") != "vlm_visual"):
                raise ValueError("VLM final result visual context disagrees with checkpoint.")
            if any(document["optimization_result"].get(key) != value
                   for key, value in expected_result.items()):
                raise ValueError("VLM final result disagrees with its checkpoint.")
    except (KeyError, TypeError, IndexError, AttributeError) as exc:
        raise ValueError("Malformed VLM checkpoint document.") from exc
    return document
