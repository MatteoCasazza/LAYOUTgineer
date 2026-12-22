"""Deterministic V2 input identity and fail-closed checkpoint validation."""
import copy
import hashlib
import inspect
import json
import os
from pathlib import Path
import subprocess
import sys

from thesis.experiments.industrial_kitting_v2 import (
    PROTOCOL_NAME, condition_identifier, is_v2_config,
)

ROOT = Path(__file__).resolve().parents[3]
PROVENANCE_VERSION = 1
PROTOCOL_VERSION = 2
EXPECTED_RCP_SHA256 = "069d544a043d284124773d314d26d6ff52d2a5518ffd04b7394215ed8b196553"
SOURCE_PATHS = (
    "src/thesis/proposers/industrial_kitting_vlm_proposer.py",
    "src/thesis/proposers/industrial_kitting_rcp.py",
    "src/thesis/experiments/industrial_kitting_v2.py",
    "src/thesis/experiments/industrial_kitting_v2_provenance.py",
    "src/thesis/experiments/industrial_kitting_v2_runtime.py",
    "src/thesis/experiments/industrial_kitting_v2_runner.py",
    "src/thesis/experiments/industrial_kitting_experiment.py",
    "src/thesis/experiments/industrial_kitting_protocol.py",
    "src/thesis/experiments/industrial_kitting_multimodal.py",
    "src/thesis/optimization/vlm_checkpoint.py",
    "src/thesis/optimization/vlm_search.py",
    "src/thesis/llm/gemini_structured_generator.py",
)


def canonical_bytes(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"),
                      ensure_ascii=True, allow_nan=False).encode("utf-8")


def digest(data):
    return hashlib.sha256(data).hexdigest()


def text_record(text):
    return {"text": text, "sha256": digest(text.encode("utf-8"))}


def strict_loads(data):
    def unique(pairs):
        result = {}
        for key, value in pairs:
            if key in result:
                raise ValueError("Duplicate JSON key.")
            result[key] = value
        return result
    return json.loads(data, object_pairs_hook=unique,
                      parse_constant=lambda _: (_ for _ in ()).throw(ValueError("Non-finite JSON.")))


def verified_rcp():
    """Bounded child: a native BLAS crash cannot terminate the run controller."""
    code = (
        "import json,numpy as np;"
        "from thesis.proposers.industrial_kitting_rcp import "
        "build_industrial_kitting_rcp,serialize_profile;"
        "p=build_industrial_kitting_rcp();"
        "print(json.dumps({'text':serialize_profile(p),'numpy':np.__version__}))"
    )
    env = os.environ.copy()
    env["PYTHONPATH"] = str(ROOT / "src")
    try:
        result = subprocess.run([sys.executable, "-B", "-X", "faulthandler", "-c", code],
                                cwd=ROOT, env=env, capture_output=True, timeout=15)
    except subprocess.TimeoutExpired as exc:
        raise RuntimeError("Real RCP verification timed out; execution blocked.") from exc
    if result.returncode:
        raise RuntimeError(
            f"Real RCP verification failed (exit 0x{result.returncode & 0xffffffff:08x}); "
            "activate the Conda environment; execution blocked.")
    try:
        report = strict_loads(result.stdout)
        text = report["text"]
        profile = strict_loads(text)
        if (digest(text.encode("utf-8")) != EXPECTED_RCP_SHA256
                or canonical_bytes(profile).decode("utf-8") != text
                or profile["version"] != "industrial_kitting_rcp_v1"
                or len(profile["robot"]["arm_joints"]) != 6
                or len(profile["gripper"]["joints"]) != 2
                or len(profile["tasks"]) != 3
                or any(len(task["poses"]) != 6 for task in profile["tasks"])):
            raise ValueError("Real RCP differs from the historical verified profile.")
        return {**text_record(text), "version": profile["version"],
                "verification": {"historical_sha256": EXPECTED_RCP_SHA256,
                                 "numpy_version": report["numpy"]}}
    except (KeyError, TypeError, json.JSONDecodeError) as exc:
        raise ValueError("Malformed real RCP verification report.") from exc


def frozen_hashes():
    manifest = (ROOT / "docs/industrial_kitting/freeze.md").read_text(encoding="utf-8")
    entries = {}
    for line in manifest.splitlines():
        fields = line.split(chr(96))
        if line.startswith("| ") and len(fields) == 5 and len(fields[3]) == 64:
            entries[fields[1]] = fields[3]
    if len(entries) != 48:
        raise ValueError("Frozen core manifest incomplete.")
    for path, expected in entries.items():
        if digest((ROOT / path).read_bytes()) != expected:
            raise ValueError(f"Frozen core mismatch: {path}")
    return entries


def git_state():
    def git(*args):
        return subprocess.check_output(["git", *args], cwd=ROOT, stderr=subprocess.DEVNULL).decode("utf-8").rstrip("\r\n")
    # Never record environment, diffs, file contents, provider errors or credentials.
    status = git("status", "--porcelain=v1", "--untracked-files=all").splitlines()
    return {"head": git("rev-parse", "HEAD"), "dirty": bool(status), "status": status}


def refinement_identity():
    from thesis.proposers.industrial_kitting_vlm_proposer import (
        build_refinement_prompt, compact_parent, compact_failed,
    )
    template = build_refinement_prompt(parents=[], failed=[], generation="{generation}", count="{count}")
    template = template.replace(
        "FEASIBLE PARENTS FROM THE IMMEDIATELY PREVIOUS GENERATION\n\n[]",
        "FEASIBLE PARENTS FROM THE IMMEDIATELY PREVIOUS GENERATION\n\n{parents_json}")
    template = template.replace(
        "FAILED CANDIDATES FROM THE IMMEDIATELY PREVIOUS GENERATION\n\n[]",
        "FAILED CANDIDATES FROM THE IMMEDIATELY PREVIOUS GENERATION\n\n{failed_json}")
    source = "\n".join(inspect.getsource(fn).replace("\r\n", "\n")
                       for fn in (build_refinement_prompt, compact_parent, compact_failed))
    return {"version": "case1_refinement_v1", **text_record(template),
            "implementation_sha256": digest(source.encode("utf-8"))}


def search_config(config):
    return {key: config[key] for key in ("batch_size", "top_k", "max_failed")}


def validate_config(config, *, budget, seed):
    from thesis.experiments.industrial_kitting_multimodal import validate_visual_config
    from thesis.experiments.industrial_kitting_protocol import get_method_config, get_protocol
    from thesis.optimization.vlm_search import _validate_config
    if type(budget) is not int or budget <= 0 or type(seed) is not int:
        raise ValueError("V2 requires an explicit positive integer budget and integer seed.")
    if not is_v2_config(config):
        raise ValueError("V1/V2 input identities cannot be mixed.")
    expected = set(get_method_config(get_protocol(PROTOCOL_NAME), "vlm")) | {"visual_context_metadata"}
    optional = {"gemini_telemetry"}
    if set(config) - expected - optional or expected - set(config):
        raise ValueError("Missing or unsupported V2 configuration fields.")
    for field in ("model", "temperature", "api_max_attempts", "api_retry_seconds"):
        expected_value = get_protocol(PROTOCOL_NAME)["methods"]["vlm"][field]
        if config[field] != expected_value or type(config[field]) is not type(expected_value):
            raise ValueError(f"V2 generation parameter differs from protocol: {field}")
    if "gemini_telemetry" in config and type(config["gemini_telemetry"]) is not bool:
        raise ValueError("Invalid telemetry configuration.")
    for field in ("batch_size", "top_k", "max_failed"):
        if type(config[field]) is not int:
            raise ValueError("Search parameters must be integers.")
    _validate_config(budget=budget, **search_config(config))
    validate_visual_config("vlm", config)
    condition_identifier(config)
    metadata = config["visual_context_metadata"]
    if not isinstance(metadata, dict) or not isinstance(metadata.get("sha256"), str):
        raise ValueError("Missing PNG identity.")
    canonical_bytes(config)


def build_provenance(config, *, budget, seed):
    from thesis.proposers.industrial_kitting_vlm_proposer import (
        build_base_prompt, IndustrialKittingGenerationResponse,
    )
    validate_config(config, budget=budget, seed=seed)
    git = git_state()
    schema = IndustrialKittingGenerationResponse.model_json_schema()
    frozen = frozen_hashes()
    # Verify the native numerical environment for both conditions, without
    # including the profile payload in the baseline input.
    real_profile = verified_rcp()
    identity = {
        "protocol": {"id": PROTOCOL_NAME, "version": PROTOCOL_VERSION},
        "condition": condition_identifier(config),
        "seed": seed, "budget": budget, "search": search_config(config),
        "generation_parameters": {key: config[key] for key in (
            "model", "temperature", "api_max_attempts", "api_retry_seconds")},
        "response_mime_type": "application/json",
        "schema": {"json": schema, "sha256": digest(canonical_bytes(schema))},
        "common_template": {"version": "case1_cad_v2", **text_record(build_base_prompt(count="{count}"))},
        "common_prompt": text_record(build_base_prompt(count=min(budget, config["batch_size"]))),
        "refinement": refinement_identity(),
        "image": {"id": config["visual_context"], "sha256": config["visual_context_metadata"]["sha256"],
                  "metadata_sha256": digest(canonical_bytes(config["visual_context_metadata"]))},
        "rcp": real_profile if config["mode"] == "rcp" else None,
        "runtime_readiness": copy.deepcopy(real_profile["verification"]),
        "git_head": git["head"],
        "source_sha256": {path: digest((ROOT / path).read_bytes()) for path in SOURCE_PATHS},
        "frozen_core_sha256": frozen,
    }
    return {"schema": "industrial_kitting_v2_provenance", "version": PROVENANCE_VERSION,
            "identity": identity, "identity_sha256": digest(canonical_bytes(identity)), "git": git,
            "git_snapshot_sha256": digest(canonical_bytes(git))}


def validate_provenance(saved, expected):
    try:
        if (set(saved) != {"schema", "version", "identity", "identity_sha256", "git", "git_snapshot_sha256"}
                or saved["schema"] != "industrial_kitting_v2_provenance"
                or saved["schema"] != expected["schema"]
                or type(saved["version"]) is not int or saved["version"] != PROVENANCE_VERSION
                or saved["identity_sha256"] != digest(canonical_bytes(saved["identity"]))
                or saved["identity"] != expected["identity"]
                or saved["git_snapshot_sha256"] != digest(canonical_bytes(saved["git"]))
                or saved["git"]["head"] != saved["identity"]["git_head"]
                or type(saved["git"]["dirty"]) is not bool
                or not isinstance(saved["git"]["status"], list)
                or any(type(line) is not str for line in saved["git"]["status"])
                or saved["git"]["dirty"] != bool(saved["git"]["status"])):
            raise ValueError("Incompatible or incomplete V2 provenance.")
    except (KeyError, TypeError, AttributeError) as exc:
        raise ValueError("Malformed V2 provenance.") from exc


def effective_prompt(provenance, *, generation, count, parents=None, failed=None):
    from thesis.proposers.industrial_kitting_vlm_proposer import (
        build_base_prompt, build_rcp_section, build_refinement_prompt,
    )
    parts = [build_base_prompt(count=count)]
    profile = provenance["identity"]["rcp"]
    if profile is not None:
        parts.append(build_rcp_section(profile["text"]))
    if generation:
        parts.append(build_refinement_prompt(parents=parents, failed=failed,
                                             generation=generation, count=count))
    return "\n\n".join(parts)


def request_record(provenance, *, prompt, generation, count, seed):
    identity = provenance["identity"]
    return {
        "prompt": text_record(prompt), "generation": generation, "count": count, "seed": seed,
        "input_identity_sha256": provenance["identity_sha256"],
        "schema_sha256": identity["schema"]["sha256"],
        "image_sha256": identity["image"]["sha256"],
        "rcp_sha256": identity["rcp"]["sha256"] if identity["rcp"] is not None else None,
    }


def checkpoint_context(config, provenance):
    return {"v2_checkpoint_version": 1, "effective_optimizer_config": copy.deepcopy(config),
            "vlm_input_provenance": copy.deepcopy(provenance)}


def validate_checkpoint(state, *, config, budget, seed, expected):
    from thesis.optimization.vlm_checkpoint import validate_checkpoint as validate_structure
    from thesis.optimization.vlm_search import _select_previous_generation_feedback
    try:
        context = state["context"]
        if type(context["v2_checkpoint_version"]) is not int or context["v2_checkpoint_version"] != 1:
            raise ValueError("V1/V2 checkpoints cannot be mixed.")
        provenance = context["vlm_input_provenance"]
        validate_provenance(provenance, expected)
        checked = validate_structure(state, budget=budget, seed=seed, config=search_config(config),
                                     context=checkpoint_context(config, provenance))
        if checked["lineage"]["origin"] != "new_run" or checked["lineage"]["missing_generation_metadata"]:
            raise ValueError("No V2 legacy migration or missing request metadata is allowed.")
        from thesis.experiments.industrial_kitting_v2_runtime import expected_request
        if checked["operation"] == "awaiting_proposal":
            if checked.get("v2_awaiting_request") != expected_request(checked, config, provenance):
                raise ValueError("Missing or incompatible awaiting V2 request.")
        elif "v2_awaiting_request" in checked:
            raise ValueError("Stale awaiting V2 request.")
        for entry in checked["generation_history"]:
            generation = entry["generation"]
            count = min(config["batch_size"], budget-generation*config["batch_size"])
            previous = [record for record in checked["records"] if record["generation"] == generation-1]
            parents, failed = _select_previous_generation_feedback(
                previous, top_k=config["top_k"], max_failed=config["max_failed"])
            prompt = effective_prompt(provenance, generation=generation, count=count,
                                      parents=parents, failed=failed)
            wanted = request_record(provenance, prompt=prompt, generation=generation, count=count, seed=seed)
            if entry["metadata"]["vlm_request"] != wanted:
                raise ValueError("V2 effective request/feedback/hash mismatch.")
        return checked
    except (KeyError, TypeError, AttributeError, IndexError) as exc:
        raise ValueError("Incomplete or malformed V2 checkpoint.") from exc



def preflight_resume_identity(state, config, *, budget, seed):
    """Reject cheaply detectable incompatibilities before RCP/asset readiness work."""
    from thesis.proposers.industrial_kitting_vlm_proposer import (
        build_base_prompt, IndustrialKittingGenerationResponse,
    )
    validate_config(config, budget=budget, seed=seed)
    try:
        context = state["context"]
        proof = context["vlm_input_provenance"]
        validate_provenance(proof, proof)
        identity = proof["identity"]
        if context["effective_optimizer_config"] != config:
            raise ValueError("Requested V2 config differs from checkpoint.")
        schema = IndustrialKittingGenerationResponse.model_json_schema()
        current = {
            "protocol": {"id": PROTOCOL_NAME, "version": PROTOCOL_VERSION},
            "condition": condition_identifier(config),
            "seed": seed, "budget": budget, "search": search_config(config),
            "generation_parameters": {key: config[key] for key in (
                "model", "temperature", "api_max_attempts", "api_retry_seconds")},
            "response_mime_type": "application/json",
            "schema": {"json": schema, "sha256": digest(canonical_bytes(schema))},
            "common_template": {"version": "case1_cad_v2", **text_record(build_base_prompt(count="{count}"))},
            "common_prompt": text_record(build_base_prompt(count=min(budget, config["batch_size"]))),
            "refinement": refinement_identity(),
            "image": {"id": config["visual_context"], "sha256": config["visual_context_metadata"]["sha256"],
                      "metadata_sha256": digest(canonical_bytes(config["visual_context_metadata"]))},
            "source_sha256": {path: digest((ROOT / path).read_bytes()) for path in SOURCE_PATHS},
            "git_head": subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT,
                                                stderr=subprocess.DEVNULL).decode().strip(),
        }
        if any(identity.get(key) != value for key, value in current.items()):
            raise ValueError("Requested V2 inputs differ from checkpoint.")
        rcp = identity["rcp"]
        if config["mode"] == "baseline":
            if rcp is not None:
                raise ValueError("The baseline checkpoint contains an RCP.")
        elif (not isinstance(rcp, dict) or rcp.get("version") != "industrial_kitting_rcp_v1"
              or rcp.get("sha256") != EXPECTED_RCP_SHA256
              or digest(rcp["text"].encode("utf-8")) != EXPECTED_RCP_SHA256):
            raise ValueError("Saved RCP payload is incomplete or incompatible.")
        # Cursor, history and effective dynamic prompts are also checked before readiness.
        validate_checkpoint(state, config=config, budget=budget, seed=seed, expected=proof)
    except (KeyError, TypeError, AttributeError, IndexError) as exc:
        raise ValueError("Incomplete V2 resume identity.") from exc


def authorize_proposer(proposer, *, prompt, generation, count, seed):
    """A V2 proposer remains locked unless bound to validated run inputs."""
    provenance = getattr(proposer, "v2_provenance", None)
    config = getattr(proposer, "v2_config", None)
    if not isinstance(provenance, dict) or not isinstance(config, dict):
        raise RuntimeError("V2 requires validated Phase 3 provenance; execution blocked.")
    identity = provenance["identity"]
    validate_provenance(provenance, build_provenance(config, budget=identity["budget"], seed=seed))
    if (condition_identifier(config) != identity["condition"]
            or proposer.mode != config["mode"]
            or digest(proposer.attachment.data) != identity["image"]["sha256"]
            or proposer.robot_capability_profile != (
                identity["rcp"]["text"] if identity["rcp"] is not None else None)):
        raise ValueError("V2 proposer inputs differ from validated provenance.")
    expected_count = min(config["batch_size"], identity["budget"]-generation*config["batch_size"])
    if type(generation) is not int or generation < 0 or count != expected_count or count <= 0:
        raise ValueError("Invalid V2 generation size/index.")
    feedback = getattr(proposer, "_v2_feedback", {})
    wanted = effective_prompt(provenance, generation=generation, count=count,
                              parents=feedback.get("parents"), failed=feedback.get("failed"))
    if prompt != wanted:
        raise ValueError("V2 generated prompt differs from its validated template.")
    return request_record(provenance, prompt=prompt, generation=generation, count=count, seed=seed)
