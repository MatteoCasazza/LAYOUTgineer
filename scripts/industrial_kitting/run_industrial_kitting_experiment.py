import argparse
import copy
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import tempfile
import time

from thesis.experiments.industrial_kitting_experiment import (
    run_industrial_kitting_experiment,
)
from thesis.experiments.industrial_kitting_protocol import (
    get_method_config, get_protocol, supported_protocols,
)
from thesis.optimization.registry import supported_methods
from thesis.optimization.random_checkpoint import new_checkpoint, validate_checkpoint
from thesis.optimization.vlm_checkpoint import new_checkpoint as new_vlm_checkpoint
from thesis.experiments.industrial_kitting_vlm_resume import (
    checkpoint_context, search_config, validate_vlm_document,
)
from thesis.proposers.industrial_kitting_rcp import (
    build_industrial_kitting_rcp, profile_metadata, serialize_profile,
)


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description="Run an industrial-kitting experiment.")
    parser.add_argument("--protocol", choices=supported_protocols())
    parser.add_argument("--method", choices=supported_methods())
    parser.add_argument("--seed", type=int)
    parser.add_argument("--resume", type=Path)
    parser.add_argument("--budget", type=int, help="Explicit V2 budget; no campaign default.")
    parser.add_argument("--visual-source", type=Path, help="V2 metadata JSON or historical visual result; read only.")
    # None distinguishes an explicit baseline option from an omitted option.
    parser.add_argument("--vlm-mode", choices=("baseline", "rcp"), default=None,
                        help="VLM mode (default: baseline); only valid with --method vlm.")
    parser.add_argument("--visual-context", choices=("none", "pybullet_composite_clean_v3"),
                        default=None, help="Optional image context; only valid with --method vlm.")
    parser.add_argument("--gemini-telemetry", action="store_true", default=None,
                        help="Record safe Gemini timing/retry metadata (VLM only).")
    parser.add_argument("--output", type=Path, default=None)
    parser.add_argument("--overwrite", action="store_true")
    parser.add_argument("--gui", action="store_true")
    parser.add_argument("--verbose-progress", action="store_true")
    parser.add_argument("--debug-collisions", action="store_true")
    args = parser.parse_args(argv)
    from thesis.experiments.industrial_kitting_v2 import PROTOCOL_NAME
    if args.protocol not in (None, PROTOCOL_NAME) and (args.budget is not None or args.visual_source is not None):
        parser.error("--budget and --visual-source are V2-only")
    if args.gemini_telemetry is not None and args.method not in (None, "vlm"):
        parser.error("--gemini-telemetry is only valid with --method vlm")
    if args.resume is not None:
        if args.overwrite or args.output is not None or args.vlm_mode is not None:
            parser.error("--resume forbids --overwrite, --output and --vlm-mode")
        return args
    if args.protocol is None or args.method is None or args.seed is None:
        parser.error("--protocol, --method and --seed are required for a new run")
    if args.vlm_mode is not None and args.method != "vlm":
        parser.error("--vlm-mode is only valid with --method vlm")
    if args.visual_context is not None and args.method != "vlm":
        parser.error("--visual-context is only valid with --method vlm")
    if (args.visual_context not in (None, "none") and args.vlm_mode == "rcp"
            and args.protocol != PROTOCOL_NAME):
        parser.error("RCP + image requires the separate V2 campaign")
    args.vlm_mode = args.vlm_mode or "baseline"
    return args


def experiment_variant(method, mode="baseline", visual_context="none", protocol_name=None):
    from thesis.experiments.industrial_kitting_v2 import PROTOCOL_NAME, condition_identifier
    if protocol_name == PROTOCOL_NAME:
        if method != "vlm" or visual_context != "pybullet_composite_clean_v3":
            raise ValueError("V2 requires method vlm and the clean-v3 image.")
        return condition_identifier({"campaign": PROTOCOL_NAME, "mode": mode})
    if method == "vlm" and visual_context != "none":
        return "vlm_visual"
    return f"vlm_{mode}" if method == "vlm" else method


def default_output_path(protocol_name, method, budget, seed, vlm_mode="baseline", visual_context="none"):
    variant = experiment_variant(method, vlm_mode, visual_context, protocol_name=protocol_name)
    return Path("results") / "industrial_kitting" / (
        f"{protocol_name}_{variant}_seed{seed}_budget{budget}.json"
    )


def atomic_write_json(output_path, payload):
    """Publish a complete JSON snapshot; failed writes preserve the old file."""
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="w", encoding="utf-8", dir=output_path.parent,
            prefix=f".{output_path.name}.", suffix=".tmp", delete=False,
        ) as handle:
            temporary = Path(handle.name)
            json.dump(payload, handle, indent=2)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(temporary, output_path)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


def validate_random_document(document):
    """Reject incompatible provenance before any evaluator can be called."""
    try:
        if document["method"] != "random":
            raise ValueError("Resume supports only Random; GA/VLM are not resumable.")
        if "checkpoint" not in document:
            raise ValueError("Legacy result has no checkpoint and cannot be resumed.")
        protocol = get_protocol(document["protocol"]["name"])
        if (document["benchmark"] != "industrial_kitting"
                or document["protocol"] != protocol
                or document["budget"] != protocol["budget"]
                or document["experiment_variant"] != "random"
                or document["effective_optimizer_config"] != get_method_config(protocol, "random")
                or document["optimizer_config"] != document["effective_optimizer_config"]
                or type(document["seed"]) is not int):
            raise ValueError("Incompatible checkpoint protocol, method, seed, budget or config.")
        state = validate_checkpoint(document["checkpoint"], budget=document["budget"], seed=document["seed"])
        if (state["records"] != document["records"]
                or state["completed_evaluations"] != document["completed_evaluations"]):
            raise ValueError("Checkpoint and wrapper records disagree.")
        elapsed = document["elapsed_wall_time_s"]
        if not isinstance(elapsed, (int, float)) or not math.isfinite(elapsed) or elapsed < 0:
            raise ValueError("Invalid checkpoint elapsed time.")
        status = document["status"]
        if status not in ("running", "interrupted", "complete"):
            raise ValueError("Resume requires running or interrupted status.")
        if status == "complete" and state["operation"] != "complete":
            raise ValueError("Complete checkpoint has unfinished evaluations.")
        if not isinstance(document["output_path"], str) or not document["output_path"]:
            raise ValueError("Missing checkpoint output path.")
    except (KeyError, TypeError, IndexError) as exc:
        raise ValueError("Malformed or legacy checkpoint document.") from exc


def main(argv=None):
    args = parse_args(argv)
    from thesis.experiments.industrial_kitting_v2 import PROTOCOL_NAME, is_v2_config
    if args.protocol == PROTOCOL_NAME:
        from thesis.experiments.industrial_kitting_v2_runner import main as v2_main
        return v2_main(args)
    saved = None
    if args.resume is not None:
        with args.resume.open(encoding="utf-8") as handle:
            saved = json.load(handle)
        if (saved.get("protocol", {}).get("name") == PROTOCOL_NAME
                or is_v2_config(saved.get("effective_optimizer_config"))
                or "v2_checkpoint_version" in saved.get("checkpoint", {}).get("context", {})):
            from thesis.experiments.industrial_kitting_v2_runner import main as v2_main
            return v2_main(args)
        if args.budget is not None or args.visual_source is not None:
            raise ValueError("V2 options cannot be applied to a historical checkpoint.")
        if saved.get("method") == "vlm":
            saved = validate_vlm_document(saved, allow_legacy=True)
        else:
            validate_random_document(saved)
        for name, expected in (("protocol", saved["protocol"]["name"]),
                               ("method", saved["method"]), ("seed", saved["seed"])):
            explicit = getattr(args, name)
            if explicit is not None and explicit != expected:
                raise ValueError(f"--{name} is incompatible with the checkpoint.")
            setattr(args, name, expected)
        saved_visual = saved["effective_optimizer_config"].get("visual_context", "none")
        if args.visual_context is not None and (saved["method"] != "vlm" or args.visual_context != saved_visual):
            raise ValueError("--visual-context is incompatible with the checkpoint.")
        if args.gemini_telemetry is not None and (
                saved["method"] != "vlm"
                or not saved["effective_optimizer_config"].get("gemini_telemetry", False)):
            raise ValueError("--gemini-telemetry is incompatible with the checkpoint.")
        args.visual_context = saved_visual if saved["method"] == "vlm" else None
        args.vlm_mode = (saved["effective_optimizer_config"]["mode"]
                         if saved["method"] == "vlm" else "baseline")
        if Path(saved["output_path"]).resolve() != args.resume.resolve():
            raise ValueError("Resume path differs from checkpoint output_path.")
        if saved["status"] == "complete":
            print("Checkpoint already complete; no evaluations performed.", flush=True)
            return
        if saved["method"] == "vlm":
            saved["checkpoint"]["lineage"]["resumes"].append({
                "source_path": str(args.resume.resolve()),
                "source_sha256": hashlib.sha256(args.resume.read_bytes()).hexdigest(),
                "resumed_at_utc": datetime.now(timezone.utc).isoformat(),
                "source_status": saved["status"],
                "completed_evaluations": saved["completed_evaluations"],
                "next_generation": saved["checkpoint"]["next_generation"],
                "operation": saved["checkpoint"]["operation"],
            })
    protocol = copy.deepcopy(saved["protocol"]) if saved is not None else get_protocol(args.protocol)
    budget = saved["budget"] if saved is not None else int(protocol["budget"])
    config = (copy.deepcopy(saved["effective_optimizer_config"]) if saved is not None
              else get_method_config(protocol, args.method))
    if args.method == "vlm":
        config["mode"] = args.vlm_mode
        if saved is None and args.gemini_telemetry:
            config["gemini_telemetry"] = True
        if saved is None and args.visual_context is not None:
            config["visual_context"] = args.visual_context
    output_path = Path(saved["output_path"]) if saved is not None else (
        args.output if args.output is not None else default_output_path(
        protocol["name"], args.method, budget, args.seed, args.vlm_mode, config.get("visual_context", "none"),
    ))
    from thesis.experiments.industrial_kitting_v2 import PROTOCOL_NAME, ensure_output_available
    if protocol["name"] == PROTOCOL_NAME:
        ensure_output_available(output_path, overwrite=args.overwrite)
    if saved is None and output_path.exists() and not args.overwrite:
        raise FileExistsError("Output already exists; use --overwrite to replace it.")
    visual_attachment = None
    if args.method == "vlm" and config.get("visual_context", "none") != "none":
        from thesis.experiments.industrial_kitting_multimodal import prepare_visual_context
        config, visual_attachment = prepare_visual_context(config)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    # Reserve exclusively to reject concurrent starts without overwrite, too.
    if saved is None and not args.overwrite:
        with output_path.open("x", encoding="utf-8"):
            pass

    records = copy.deepcopy(saved["records"]) if saved is not None else []
    checkpoint = (copy.deepcopy(saved["checkpoint"]) if saved is not None
                  else new_checkpoint(budget, args.seed) if args.method == "random" else None)
    elapsed_before = saved["elapsed_wall_time_s"] if saved is not None else 0.0
    started = time.perf_counter()
    # Only static protocol fields and mode: no client, environment or credentials.
    wrapper = {
        "benchmark": "industrial_kitting",
        "protocol": protocol,
        "method": args.method,
        "experiment_variant": experiment_variant(
            args.method, args.vlm_mode, config.get("visual_context", "none"),
            protocol_name=protocol["name"]),
        "seed": args.seed,
        "budget": budget,
        "effective_optimizer_config": copy.deepcopy(config),
        "optimizer_config": copy.deepcopy(config),  # Existing partial-result key.
        "output_path": str(output_path.resolve()),
    }

    if visual_attachment is not None:
        wrapper["visual_context"] = copy.deepcopy(config["visual_context_metadata"])

    def snapshot(status, result=None, error=None):
        elapsed = elapsed_before + time.perf_counter() - started
        payload = dict(result or {})
        payload.update(wrapper)
        payload.update(status=status, records=records,
                       completed_evaluations=len(records), elapsed_wall_time_s=elapsed)
        if checkpoint is not None:
            payload["checkpoint"] = checkpoint
        if status == "complete":
            payload["total_wall_time_s"] = elapsed
        if error is not None:
            payload["error"] = error
        atomic_write_json(output_path, payload)

    def on_checkpoint(state):
        nonlocal checkpoint, records
        candidate_document = dict(wrapper, checkpoint=state, records=state["records"],
                                  status="running", completed_evaluations=state["completed_evaluations"],
                                  elapsed_wall_time_s=elapsed_before + time.perf_counter() - started)
        if args.method == "vlm":
            validate_vlm_document(candidate_document)
        else:
            validate_random_document(candidate_document)
        checkpoint = copy.deepcopy(state)
        records = copy.deepcopy(state["records"])
        snapshot("running")

    def on_evaluation(record):
        if checkpoint is None:
            records.append(copy.deepcopy(record))
            snapshot("running")
        elif not records or records[-1] != record:
            label = "Random" if args.method == "random" else "VLM"
            raise RuntimeError(f"{label} callback precedes its persisted checkpoint.")
        evaluation = record["evaluation"]
        phase = record.get("phase")
        if phase is None:
            phase = ("initial" if record.get("generation", 0) == 0 else "refinement") if args.method == "vlm" else "random"
        elapsed = elapsed_before + time.perf_counter() - started
        print(f"evaluation {record['evaluation_index']}/{budget} | phase={phase}"
              f" | feasible={evaluation['motion_feasible']}"
              f" | J={record['objective']}"
              f" | best_J={record['best_objective_so_far']} | elapsed={elapsed:.2f}s", flush=True)

    try:
        if args.method == "vlm" and args.vlm_mode == "rcp":
            # Same deterministic builder as the runtime; no client or inference.
            wrapper["robot_capability_profile"] = profile_metadata(
                serialize_profile(build_industrial_kitting_rcp())
            )
        if args.method == "vlm" and checkpoint is None:
            checkpoint = new_vlm_checkpoint(
                budget=budget, seed=args.seed, config=search_config(config),
                context=checkpoint_context(config))
        snapshot("running")
        checkpoint_args = ({"resume_state": checkpoint, "on_checkpoint": on_checkpoint}
                           if checkpoint is not None else {})
        result = run_industrial_kitting_experiment(
            method=args.method, budget=budget, seed=args.seed,
            gui=args.gui, verbose_progress=args.verbose_progress,
            debug_collisions=args.debug_collisions,
            on_evaluation=on_evaluation, optimizer_config=config,
            **checkpoint_args,
            **({"visual_attachment": visual_attachment} if visual_attachment is not None else {}),
        )
        optimization = result["optimization_result"]
        if optimization["records"] != records:
            raise RuntimeError("Evaluation callbacks and final records differ.")
        if "robot_capability_profile" in wrapper:
            if result["robot_capability_profile"] != wrapper["robot_capability_profile"]:
                raise RuntimeError("Initial and runtime RCP metadata differ.")
        snapshot("complete", result=result)
    except (KeyboardInterrupt, Exception) as exc:
        interrupted = isinstance(exc, KeyboardInterrupt)
        # Never serialize exception messages, tracebacks or API response bodies.
        try:
            snapshot("interrupted" if interrupted else "failed", error={
                "code": "run_interrupted" if interrupted else "run_failed",
                "message": "Run interrupted." if interrupted else "Run failed.",
            })
        except Exception:
            # Storage failure must not mask the original exception.
            pass
        raise

    print(f"EXPERIMENT COMPLETE | {wrapper['experiment_variant']}"
          f" | seed={args.seed} | budget={budget}"
          f" | best J={optimization['best_objective']} | saved to={output_path}")


if __name__ == "__main__":
    main()
