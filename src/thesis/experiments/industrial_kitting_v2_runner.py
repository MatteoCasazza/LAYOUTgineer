"""Exclusive V2 output ownership and a dedicated, non-migrating CLI path."""
import copy
from contextlib import contextmanager
import json
import math
import os
from pathlib import Path
import tempfile
import time
import uuid

from thesis.experiments import industrial_kitting_v2_provenance as provenance
from thesis.experiments.industrial_kitting_v2 import (
    PROTOCOL_NAME, condition_config, condition_identifier, configure_protocol, ensure_output_available,
)
from thesis.experiments.industrial_kitting_v2_runtime import prepare_run, result_from_state, run_v2_experiment

DOCUMENT_SCHEMA = "industrial_kitting_v2_run"


def document_for(state, config, path, *, status, elapsed, result=None):
    proof = state["context"]["vlm_input_provenance"]
    document = dict(result or {})
    document.update({
        "schema": DOCUMENT_SCHEMA, "version": 1,
        "benchmark": "industrial_kitting", "method": "vlm",
        "protocol": configure_protocol(budget=state["budget"]),
        "experiment_variant": condition_identifier(config),
        "seed": state["seed"], "budget": state["budget"],
        "effective_optimizer_config": copy.deepcopy(config),
        "vlm_input_provenance": copy.deepcopy(proof),
        "visual_context": copy.deepcopy(config["visual_context_metadata"]),
        "output_path": str(Path(path).resolve()),
        "status": status, "elapsed_wall_time_s": elapsed,
        "records": copy.deepcopy(state["records"]),
        "completed_evaluations": state["completed_evaluations"],
        "checkpoint": copy.deepcopy(state),
    })
    rcp = proof["identity"]["rcp"]
    if rcp is not None:
        document["robot_capability_profile"] = {"version": rcp["version"], "sha256": rcp["sha256"]}
    return document


def validate_document(document, *, config, budget, seed, path, attachment=None):
    """No writes or runtime creation; incomplete V2 documents are never migrated."""
    try:
        if (document["schema"] != DOCUMENT_SCHEMA or type(document["version"]) is not int or document["version"] != 1
                or document["benchmark"] != "industrial_kitting" or document["method"] != "vlm"
                or document["protocol"] != configure_protocol(budget=budget)
                or type(document["seed"]) is not int or document["seed"] != seed
                or type(document["budget"]) is not int or document["budget"] != budget
                or document["experiment_variant"] != condition_identifier(config)
                or document["effective_optimizer_config"] != config
                or document["visual_context"] != config["visual_context_metadata"]
                or document["status"] not in ("running", "interrupted", "failed", "complete")
                or Path(document["output_path"]).resolve() != Path(path).resolve()
                or type(document["elapsed_wall_time_s"]) not in (int, float)
                or not math.isfinite(document["elapsed_wall_time_s"]) or document["elapsed_wall_time_s"] < 0):
            raise ValueError("Incompatible V2 document identity or path.")
        state = document["checkpoint"]
        if (document["records"] != state["records"]
                or document["completed_evaluations"] != len(state["records"])
                or document["vlm_input_provenance"] != state["context"]["vlm_input_provenance"]):
            raise ValueError("V2 wrapper disagrees with checkpoint/provenance.")
        prepared = prepare_run(config, budget=budget, seed=seed, resume_state=state, attachment=attachment)
        rcp = prepared["proof"]["identity"]["rcp"]
        expected_rcp = {"version": rcp["version"], "sha256": rcp["sha256"]} if rcp else None
        if ((rcp is None and "robot_capability_profile" in document)
                or document.get("robot_capability_profile") != expected_rcp):
            raise ValueError("Unexpected, missing or modified RCP.")
        if document["status"] == "complete":
            if state["operation"] != "complete":
                raise ValueError("Complete V2 document has unfinished state.")
            expected_result = result_from_state(state, config)
            if any(document.get(key) != value for key, value in expected_result.items()):
                raise ValueError("Complete V2 result disagrees with checkpoint.")
        elif "optimization_result" in document:
            raise ValueError("Partial V2 document contains ambiguous final results.")
        return prepared
    except (KeyError, TypeError, AttributeError, OSError) as exc:
        raise ValueError("Incomplete or malformed V2 run document.") from exc


class RunStore:
    """Exclusive lock plus compare-and-swap snapshots; never takes over a stale lock."""
    def __init__(self, path, *, source_bytes=None):
        self.path = Path(path)
        self.source_hash = provenance.digest(source_bytes) if source_bytes is not None else None
        self.lock = self.path.with_name(self.path.name + ".v2.lock")
        self.token = str(uuid.uuid4())
        self.owned = False

    def __enter__(self):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        with self.lock.open("x", encoding="ascii") as handle:
            handle.write(self.token)
        self.owned = True
        try:
            if self.source_hash is None:
                ensure_output_available(self.path)
            elif provenance.digest(self.path.read_bytes()) != self.source_hash:
                raise ValueError("V2 resume source changed after validation.")
        except BaseException:
            self.__exit__(None, None, None)
            raise
        return self

    def write(self, document):
        data = provenance.canonical_bytes(document)
        if self.source_hash is None:
            with self.path.open("xb") as handle:
                handle.write(data)
                handle.flush()
                os.fsync(handle.fileno())
        else:
            if provenance.digest(self.path.read_bytes()) != self.source_hash:
                raise ValueError("V2 output changed outside the validated writer.")
            temporary = None
            try:
                with tempfile.NamedTemporaryFile(dir=self.path.parent, prefix="."+self.path.name,
                                                 suffix=".tmp", delete=False) as handle:
                    temporary = Path(handle.name)
                    handle.write(data)
                    handle.flush()
                    os.fsync(handle.fileno())
                os.replace(temporary, self.path)
            finally:
                if temporary is not None:
                    temporary.unlink(missing_ok=True)
        self.source_hash = provenance.digest(data)

    def __exit__(self, *args):
        if self.owned:
            if self.lock.read_text(encoding="ascii") != self.token:
                raise ValueError("V2 output lock ownership changed.")
            self.lock.unlink()
            self.owned = False


def main(args):
    """Called only after parsing; all requested parameters remain explicit."""
    if args.overwrite:
        raise ValueError("V2 output replacement is forbidden.")
    saved = None
    source = None
    if args.resume is not None:
        path = Path(args.resume)
        source = path.read_bytes()
        saved = provenance.strict_loads(source)
        required = {"schema", "version", "protocol", "seed", "budget",
                    "effective_optimizer_config", "checkpoint", "status"}
        if (not isinstance(saved, dict) or required - set(saved)
                or saved["schema"] != DOCUMENT_SCHEMA):
            raise ValueError("Incomplete V2 resume document; no migration is permitted.")
        if (args.protocol not in (None, PROTOCOL_NAME) or args.method not in (None, "vlm")
                or (args.seed is not None and args.seed != saved.get("seed"))
                or (args.budget is not None and args.budget != saved.get("budget"))
                or args.visual_source is not None):
            raise ValueError("Explicit V2 resume arguments disagree with the saved run.")
        config = saved["effective_optimizer_config"]
        budget, seed = saved["budget"], saved["seed"]
        if args.visual_context is not None and args.visual_context != config.get("visual_context"):
            raise ValueError("V2 resume image mode mismatch.")
        if args.gemini_telemetry and not config.get("gemini_telemetry", False):
            raise ValueError("V2 resume telemetry mismatch.")
        prepared = validate_document(saved, config=config, budget=budget, seed=seed, path=path)
        if saved["status"] == "complete":
            print("V2 checkpoint already complete; no evaluations performed.")
            return
    else:
        if args.protocol != PROTOCOL_NAME or args.method != "vlm":
            raise ValueError("Expected the V2 VLM protocol.")
        if args.budget is None or args.seed is None or args.visual_source is None:
            raise ValueError("V2 requires explicit --budget, --seed and --visual-source.")
        mode = args.vlm_mode or "baseline"
        from thesis.experiments.industrial_kitting_v2 import CONDITIONS
        config = condition_config(CONDITIONS[mode])
        if args.visual_context not in (None, config["visual_context"]):
            raise ValueError("V2 requires the clean-v3 image.")
        source_document = provenance.strict_loads(Path(args.visual_source).read_bytes())
        metadata = (source_document if "manifest" in source_document
                    else source_document.get("visual_context"))
        if metadata is None:
            raise ValueError("Visual source must contain exact cached PNG metadata.")
        config["visual_context_metadata"] = metadata
        if args.gemini_telemetry:
            config["gemini_telemetry"] = True
        budget, seed = args.budget, args.seed
        path = (args.output if args.output is not None else
                Path("results/industrial_kitting") /
                f"{PROTOCOL_NAME}_{condition_identifier(config)}_seed{seed}_budget{budget}.json")
        ensure_output_available(path)
        prepared = prepare_run(config, budget=budget, seed=seed)
    state = prepared["state"]
    elapsed_before = saved["elapsed_wall_time_s"] if saved else 0.0
    if saved:
        state["lineage"]["resumes"].append({
            "source_sha256": provenance.digest(source),
            "source_path": str(path.resolve()), "git": provenance.git_state(),
        })
    start = time.perf_counter()
    latest = state
    proof = prepared["proof"]
    with RunStore(path, source_bytes=source) as store:
        def persist(status, result=None):
            document = document_for(latest, config, path, status=status,
                                    elapsed=elapsed_before+time.perf_counter()-start, result=result)
            # Validate all snapshots before touching the output, with supplied exact pixels.
            validate_document(document, config=config, budget=budget, seed=seed, path=path,
                              attachment=prepared["attachment"])
            store.write(document)

        def checkpoint(snapshot):
            nonlocal latest
            latest = snapshot
            persist("running")

        persist("running")
        try:
            result = run_v2_experiment(
                method="vlm", budget=budget, seed=seed, optimizer_config=config,
                resume_state=latest, visual_attachment=prepared["attachment"],
                on_checkpoint=checkpoint, gui=args.gui,
                verbose_progress=args.verbose_progress, debug_collisions=args.debug_collisions)
            persist("complete", result)
        except (Exception, KeyboardInterrupt) as exc:
            try:
                persist("interrupted" if isinstance(exc, KeyboardInterrupt) else "failed")
            except Exception:
                pass
            raise
    print(f"V2 complete | {condition_identifier(config)} | saved to={path}")
