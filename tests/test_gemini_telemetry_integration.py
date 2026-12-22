"""Safe telemetry persistence using only fake Gemini clients and evaluators."""
import copy
import importlib.util
import json
from pathlib import Path
import socket
from types import SimpleNamespace

import pytest
from google.genai.errors import ServerError

from thesis.experiments import industrial_kitting_experiment as experiment
from thesis.experiments.industrial_kitting_vlm_resume import validate_vlm_document
from thesis.llm.gemini_structured_generator import GeminiStructuredGenerator
from thesis.optimization.vlm_search import run_vlm_search
from thesis.proposers.industrial_kitting_vlm_proposer import IndustrialKittingVLMProposer
from test_gemini_structured_generator import FakeClient
from test_industrial_kitting_runner import runner, read
from test_industrial_kitting_vlm_proposer import make_response
from test_vlm_resume import FakeProblem


@pytest.fixture(autouse=True)
def no_external_work(monkeypatch):
    def forbidden(*args, **kwargs):
        raise AssertionError("Real provider, network and evaluator forbidden")
    monkeypatch.setattr(socket.socket, "connect", forbidden)
    monkeypatch.setattr(socket, "getaddrinfo", forbidden)
    monkeypatch.setattr(experiment, "IndustrialKittingProblem", lambda **k: FakeProblem())
    monkeypatch.setenv("GEMINI_API", "secret-api-key")


@pytest.mark.parametrize("mode", ["baseline", "rcp"])
def test_cli_failed_partial_resume_final_and_old_config(monkeypatch, tmp_path, mode):
    output = tmp_path / "telemetry.json"
    failure = ServerError(503, {"error": {"message": "secret-error-body"}})
    client = FakeClient([failure, SimpleNamespace(parsed=make_response(6)),
                         failure, failure, failure, failure, failure])
    delays = []
    generators = []
    def factory(**kwargs):
        generator = GeminiStructuredGenerator(**kwargs, client=client, sleep_fn=delays.append)
        generators.append(generator)
        return generator
    monkeypatch.setattr(experiment, "GeminiStructuredGenerator", factory)
    args = ["--protocol", "pilot_v1", "--method", "vlm", "--seed", "7",
            "--vlm-mode", mode, "--output", str(output), "--gemini-telemetry"]
    snapshots = []
    write = runner.atomic_write_json
    def observe(path, payload):
        snapshots.append(copy.deepcopy(payload))
        write(path, payload)
    monkeypatch.setattr(runner, "atomic_write_json", observe)
    with pytest.raises(ServerError) as raised:
        runner.main(args)
    assert raised.value is failure
    partial = read(output)
    validate_vlm_document(partial)
    state = partial["checkpoint"]
    telemetry = state["gemini_telemetry"]
    assert partial["status"] == "failed"
    assert state["operation"] == "awaiting_proposal" and state["next_generation"] == 1
    assert state["pending_batch"] is None and state["completed_evaluations"] == 6
    assert [t["generation"] for t in telemetry] == [0, 1]
    assert [t["outcome"] for t in telemetry] == ["success", "failure"]
    assert [t["total_attempts"] for t in telemetry] == [2, 5]
    assert state["generation_history"][0]["metadata"]["gemini_telemetry"] == telemetry[0]
    assert delays == [15.0, 15.0, 30.0, 60.0, 120.0]
    for secret in ("secret-api-key", "secret-error-body"):
        assert secret not in json.dumps(partial)
    client.models.responses = [SimpleNamespace(parsed=make_response(6)) for _ in range(4)]
    runner.main(["--resume", str(output)])
    final = read(output)
    validate_vlm_document(final)
    assert final["status"] == "complete" and final["completed_evaluations"] == 30
    assert final["optimization_result"]["gemini_telemetry"] == final["checkpoint"]["gemini_telemetry"]
    assert final["checkpoint"]["gemini_telemetry"][:2] == telemetry
    assert [t["generation"] for t in final["checkpoint"]["gemini_telemetry"]] == [0, 1, 1, 2, 3, 4]
    # Resume sends the same failed proposal prompt/config, without changing retry policy.
    assert client.models.calls[2]["contents"] == client.models.calls[7]["contents"]
    assert client.models.calls[2]["config"] == client.models.calls[7]["config"]
    assert all(g.api_max_attempts == 5 and g.api_retry_seconds == 15.0 for g in generators)
    assert any(s.get("checkpoint", {}).get("pending_batch") is not None for s in snapshots)
    # Legacy documents with no telemetry option/metadata remain valid.
    legacy = copy.deepcopy(final)
    for cfg in (legacy["optimizer_config"], legacy["effective_optimizer_config"],
                legacy["checkpoint"]["context"]["effective_optimizer_config"]):
        cfg.pop("gemini_telemetry")
    for owner in (legacy["checkpoint"], legacy["optimization_result"]):
        owner.pop("gemini_telemetry")
        for entry in owner["generation_history"]:
            entry["metadata"].pop("gemini_telemetry")
    validate_vlm_document(legacy)
    # Complete resume constructs neither provider nor evaluator.
    monkeypatch.setattr(experiment, "GeminiStructuredGenerator", lambda **k: pytest.fail("provider"))
    runner.main(["--resume", str(output)])


def test_ordinary_optimization_and_generator_output_unchanged():
    results = []
    clients = []
    for enabled in (False, True):
        client = FakeClient([SimpleNamespace(parsed=make_response(1)) for _ in range(2)])
        clients.append(client)
        generator = GeminiStructuredGenerator(model="test", temperature=0.8, client=client,
                                               telemetry_enabled=enabled)
        result = run_vlm_search(FakeProblem(), budget=2, seed=7, batch_size=1, top_k=1,
                                max_failed=0, proposer=IndustrialKittingVLMProposer(generator=generator))
        if enabled:
            assert [e["metadata"]["gemini_telemetry"]["generation"]
                    for e in result["generation_history"]] == [0, 1]
            for entry in result["generation_history"]:
                entry["metadata"].pop("gemini_telemetry")
        results.append(result)
    assert results[0] == results[1]
    assert clients[0].models.calls == clients[1].models.calls


def test_visual_smoke_failure_prints_only_safe_telemetry(monkeypatch, capsys):
    spec = importlib.util.spec_from_file_location("visual_smoke", Path(__file__).resolve().parents[1]
        / "scripts/industrial_kitting/smoke/run_industrial_kitting_vlm_visual_api_smoke.py")
    smoke = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(smoke)
    config = smoke.build_smoke_config()
    assert config["gemini_telemetry"] is True
    assert config["api_max_attempts"] == 5 and config["api_retry_seconds"] == 15.0
    metadata = dict(id="test", version=1, sha256="safe-hash",
                    manifest=dict(image=dict(size_px=[1, 1], mode="RGB"), annotation_mode="none"))
    monkeypatch.setattr(smoke, "prepare_visual_context", lambda c: (
        dict(c, visual_context_metadata=metadata), SimpleNamespace(data=b"secret-png", mime_type="image/png")))
    telemetry = dict(generation=0, elapsed_wall_time_s=599.715, total_attempts=4,
                     retries=3, backoff_seconds=[2.0, 4.0, 8.0],
                     retryable_errors=[dict(type="ServerError", status_code=503)] * 4, outcome="failure")
    def fail(**kwargs):
        kwargs["on_checkpoint"]({"gemini_telemetry": [telemetry]})
        raise ServerError(503, {"error": {"message": "secret-error-body"}})
    monkeypatch.setattr(smoke, "run_industrial_kitting_experiment", fail)
    assert smoke.main() == 1
    out = capsys.readouterr()
    assert "599.715" in out.out and '"outcome": "failure"' in out.out
    assert "secret-error-body" not in out.out + out.err
    assert "secret-png" not in out.out + out.err
    assert "Traceback" not in out.err
