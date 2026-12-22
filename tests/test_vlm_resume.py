"""VLM resume tests: scripted generators and in-memory evaluators only."""

import copy
import json
from pathlib import Path

import pytest

from thesis.experiments import industrial_kitting_experiment as experiment
from thesis.experiments.industrial_kitting_vlm_resume import (
    checkpoint_context, search_config, validate_vlm_document,
)
from thesis.optimization.vlm_checkpoint import new_checkpoint, validate_checkpoint
from thesis.optimization.vlm_search import run_vlm_search
from thesis.proposers.industrial_kitting_vlm_proposer import IndustrialKittingVLMProposer
from test_industrial_kitting_vlm_proposer import make_response
from test_industrial_kitting_runner import runner, arguments, read


def roundtrip(value):
    return json.loads(json.dumps(value, allow_nan=False))


class FakeGenerator:
    def __init__(self, responses):
        self.responses = list(responses)
        self.calls = []

    def generate(self, **kwargs):
        self.calls.append(kwargs)
        response = self.responses.pop(0)
        if isinstance(response, BaseException):
            raise response
        return copy.deepcopy(response)


class FakeProblem:
    def __init__(self, fail_at=None):
        self.evaluations = []
        self.fail_at = fail_at

    def evaluate(self, candidate):
        if len(self.evaluations) == self.fail_at:
            raise KeyboardInterrupt()
        self.evaluations.append(copy.deepcopy(candidate))
        return {"objective": candidate["robot"]["x"], "motion_feasible": True}

    @staticmethod
    def objective_value(evaluation):
        return evaluation["objective"]


@pytest.fixture(autouse=True)
def forbid_real_work(monkeypatch):
    def forbidden(*args, **kwargs):
        raise AssertionError("Real Gemini/evaluator must never run in resume tests")
    monkeypatch.setattr(experiment, "GeminiStructuredGenerator", forbidden)
    monkeypatch.setattr(experiment, "IndustrialKittingProblem", forbidden)


def responses(budget=7, batch_size=3):
    return [make_response(min(batch_size, budget - start), x_offset=-start / 1000)
            for start in range(0, budget, batch_size)]


def search(problem, generator, **kwargs):
    return run_vlm_search(
        problem, budget=7, seed=7, batch_size=3, top_k=2, max_failed=2,
        proposer=IndustrialKittingVLMProposer(generator=generator), **kwargs)


@pytest.mark.parametrize("where", ["batch_boundary", "batch_received", "mid_batch", "last_record", "complete"])
def test_exact_resume_matches_ordinary_search(where):
    control_problem = FakeProblem()
    control_generator = FakeGenerator(responses())
    expected = search(control_problem, control_generator)
    saved = None

    def checkpoint(state):
        nonlocal saved
        saved = roundtrip(state)
        operation = state["operation"]
        count = state["completed_evaluations"]
        if ((where == "batch_boundary" and operation == "awaiting_proposal" and count == 3)
                or (where == "batch_received" and operation == "evaluating_pending_batch" and count == 0)
                or (where == "mid_batch" and count == 1)
                or (where == "last_record" and count == 7)
                or (where == "complete" and operation == "complete")):
            raise KeyboardInterrupt()

    first_problem = FakeProblem()
    first_generator = FakeGenerator(responses())
    with pytest.raises(KeyboardInterrupt):
        search(first_problem, first_generator, on_checkpoint=checkpoint)
    second_problem = FakeProblem()
    second_generator = FakeGenerator(first_generator.responses)
    callbacks = []
    actual = search(second_problem, second_generator, resume_state=saved,
                    on_evaluation=callbacks.append)
    assert actual == expected
    assert first_problem.evaluations + second_problem.evaluations == control_problem.evaluations
    assert first_generator.calls + second_generator.calls == control_generator.calls
    assert [r["evaluation_index"] for r in callbacks] == list(range(len(saved["records"]) + 1, 8))


def test_evaluator_interruption_uses_saved_batch_without_new_proposal():
    first_generator = FakeGenerator(responses())
    first_problem = FakeProblem(fail_at=1)
    states = []
    with pytest.raises(KeyboardInterrupt):
        search(first_problem, first_generator, on_checkpoint=lambda s: states.append(roundtrip(s)))
    saved = states[-1]
    assert saved["operation"] == "evaluating_pending_batch"
    assert saved["pending_batch"]["next_candidate_index"] == 1
    assert len(saved["pending_batch"]["candidates"]) == 3
    second_generator = FakeGenerator(first_generator.responses)
    second_problem = FakeProblem()
    result = search(second_problem, second_generator, resume_state=saved)
    assert len(first_generator.calls) == 1 and len(second_generator.calls) == 2
    assert second_problem.evaluations[0] == saved["pending_batch"]["candidates"][1]["candidate"]
    assert result == search(FakeProblem(), FakeGenerator(responses()))


def test_provider_failure_retries_same_proposal_only_on_resume():
    from google.genai.errors import ServerError

    failure = ServerError(503, {"error": {"message": "temporary"}})
    first_generator = FakeGenerator([responses()[0], failure])
    first_problem = FakeProblem()
    states = []
    with pytest.raises(ServerError) as exc:
        search(first_problem, first_generator, on_checkpoint=lambda s: states.append(roundtrip(s)))
    assert exc.value is failure
    saved = states[-1]
    assert saved["operation"] == "awaiting_proposal"
    assert saved["next_generation"] == 1 and saved["pending_batch"] is None
    assert len(saved["records"]) == 3
    second_generator = FakeGenerator(responses()[1:])
    second_problem = FakeProblem()
    actual = search(second_problem, second_generator, resume_state=saved)
    assert first_generator.calls[-1] == second_generator.calls[0]
    assert len(first_problem.evaluations) == 3 and len(second_problem.evaluations) == 4
    assert actual == search(FakeProblem(), FakeGenerator(responses()))


def legacy_document():
    """Load a synthetic legacy snapshot with eight complete six-item batches."""
    path = Path(__file__).parent / 'fixtures/industrial_kitting/legacy_vlm_rcp.json'
    return read(path)


def test_legacy_rcp_fixture_migration_read_only():
    document = legacy_document()
    original = copy.deepcopy(document)
    migrated = validate_vlm_document(document, allow_legacy=True)
    assert document == original and "checkpoint" not in document
    state = migrated["checkpoint"]
    assert len(state["records"]) == 48
    assert state["records"] == document["records"]
    assert state["next_generation"] == 8
    assert state["pending_batch"] is None and state["operation"] == "awaiting_proposal"
    assert state["generation_history"] == []
    assert state["lineage"]["origin"] == "legacy_records"
    assert state["lineage"]["historical_generation_metadata"] == "unavailable"
    assert state["lineage"]["missing_generation_metadata"] == list(range(8))


@pytest.mark.parametrize("corruption", ["incomplete", "generation", "order", "ambiguous", "empty"])
def test_legacy_ambiguous_or_incomplete_rejected(corruption):
    document = legacy_document()
    if corruption == "incomplete":
        document["records"].pop()
        document["completed_evaluations"] -= 1
    elif corruption == "generation":
        document["records"][-1]["generation"] = 8
    elif corruption == "order":
        document["records"][-1]["evaluation_index"] = 47
    elif corruption == "ambiguous":
        document["pending_batch"] = None
    else:
        document["records"] = []
        document["completed_evaluations"] = 0
    with pytest.raises(ValueError):
        validate_vlm_document(document, allow_legacy=True)


@pytest.mark.parametrize("field,value", [
    ("mode", "baseline"), ("model", "different"), ("temperature", 0.5),
    ("batch_size", 5), ("top_k", 3), ("max_failed", 1),
    ("api_max_attempts", 99), ("api_retry_seconds", 0),
])
def test_legacy_config_mismatch_rejected(field, value):
    document = legacy_document()
    document["effective_optimizer_config"][field] = value
    document["optimizer_config"][field] = value
    with pytest.raises(ValueError):
        validate_vlm_document(document, allow_legacy=True)


@pytest.mark.parametrize("field,value", [("version", "wrong"), ("sha256", "0" * 64)])
def test_rcp_mismatch_rejected(field, value):
    document = legacy_document()
    document["robot_capability_profile"][field] = value
    with pytest.raises(ValueError, match="RCP"):
        validate_vlm_document(document, allow_legacy=True)


@pytest.mark.parametrize("field,value", [
    ("seed", 99), ("budget", 99), ("method", "random"), ("version", 2),
    ("next_generation", 1), ("operation", "complete"), ("completed_evaluations", 1),
])
def test_invalid_state_rejected_before_proposal_or_evaluation(field, value):
    state = new_checkpoint(budget=7, seed=7, config={"batch_size": 3, "top_k": 2, "max_failed": 2})
    state[field] = value
    generator = FakeGenerator([])
    problem = FakeProblem()
    with pytest.raises(ValueError):
        search(problem, generator, resume_state=state)
    assert not generator.calls and not problem.evaluations


def install_fake_experiment(monkeypatch, problem, generator):
    factory = experiment.build_runtime_optimizer_config
    # Capture the genuine factory once, even when replacing it for a second run.
    factory = getattr(factory, "original", factory)

    def fake_factory(method, config):
        return factory(method, config, generator=generator)

    fake_factory.original = factory
    monkeypatch.setattr(experiment, "IndustrialKittingProblem", lambda **kwargs: problem)
    monkeypatch.setattr(experiment, "build_runtime_optimizer_config", fake_factory)
    monkeypatch.setattr(runner, "run_industrial_kitting_experiment", experiment.run_industrial_kitting_experiment)


@pytest.mark.parametrize("mode", ["baseline", "rcp"])
def test_runner_resume_pending_lineage_and_complete_noop(tmp_path, monkeypatch, mode):
    output = tmp_path / "run.json"
    first_problem = FakeProblem(fail_at=2)
    first_generator = FakeGenerator(responses(100, 6))
    install_fake_experiment(monkeypatch, first_problem, first_generator)
    with pytest.raises(KeyboardInterrupt):
        runner.main(arguments("vlm", mode, output))
    partial = read(output)
    assert partial["status"] == "interrupted"
    assert partial["checkpoint"]["pending_batch"]["next_candidate_index"] == 2
    assert partial["completed_evaluations"] == 2
    second_problem = FakeProblem()
    second_generator = FakeGenerator(first_generator.responses)
    install_fake_experiment(monkeypatch, second_problem, second_generator)
    runner.main(["--resume", str(output)])
    final = read(output)
    assert final["status"] == "complete" and len(final["records"]) == 100
    assert final["records"][:2] == partial["records"]
    assert final["checkpoint"]["operation"] == "complete"
    assert len(second_problem.evaluations) == 98
    assert len(first_generator.calls) + len(second_generator.calls) == 17
    lineage = final["checkpoint"]["lineage"]
    assert lineage["run_id"] == partial["checkpoint"]["lineage"]["run_id"]
    assert len(lineage["resumes"]) == 1
    assert len(lineage["resumes"][0]["source_sha256"]) == 64
    assert final["elapsed_wall_time_s"] >= partial["elapsed_wall_time_s"]
    before = output.read_bytes()

    def forbidden(**kwargs):
        pytest.fail("Completed checkpoint reached experiment API")

    monkeypatch.setattr(runner, "run_industrial_kitting_experiment", forbidden)
    runner.main(["--resume", str(output)])
    assert output.read_bytes() == before


def test_experiment_complete_needs_no_client_or_problem():
    config = runner.get_method_config(runner.get_protocol("final_v1"), "vlm")
    context = checkpoint_context(config)
    states = []
    run_vlm_search(FakeProblem(), budget=1, seed=7,
                   proposer=IndustrialKittingVLMProposer(generator=FakeGenerator(responses(1, 6))),
                   **search_config(config), checkpoint_context=context, on_checkpoint=states.append)
    result = experiment.run_industrial_kitting_experiment(
        method="vlm", seed=7, budget=1, optimizer_config=config, resume_state=states[-1])
    assert len(result["optimization_result"]["records"]) == 1


@pytest.mark.parametrize("extra", [["--seed", "8"], ["--method", "random"],
                                  ["--protocol", "pilot_v1"]])
def test_runner_incompatible_cli_does_not_write_or_run(tmp_path, monkeypatch, extra):
    document = legacy_document()
    output = tmp_path / "legacy.json"
    document["output_path"] = str(output)
    output.write_text(json.dumps(document), encoding="utf-8")
    before = output.read_bytes()

    def forbidden(**kwargs):
        pytest.fail("Incompatible CLI reached experiment API")

    monkeypatch.setattr(runner, "run_industrial_kitting_experiment", forbidden)
    with pytest.raises(ValueError):
        runner.main(["--resume", str(output)] + extra)
    assert output.read_bytes() == before


@pytest.mark.parametrize("corruption", ["cursor", "candidate", "history", "operation", "context", "generation"])
def test_corrupt_pending_state_rejected(corruption):
    states = []
    with pytest.raises(KeyboardInterrupt):
        search(FakeProblem(fail_at=1), FakeGenerator(responses()),
               on_checkpoint=lambda state: states.append(roundtrip(state)))
    state = states[-1]
    if corruption == "cursor":
        state["pending_batch"]["next_candidate_index"] = 2
    elif corruption == "candidate":
        state["pending_batch"]["candidates"][0]["candidate"]["robot"]["x"] += 1
    elif corruption == "history":
        state["generation_history"][0]["metadata"] = {"invented": True}
    elif corruption == "operation":
        state["operation"] = "awaiting_proposal"
    elif corruption == "context":
        state["context"] = {"effective_optimizer_config": {"mode": "rcp"}}
    else:
        state["pending_batch"]["generation"] = 1
    generator = FakeGenerator([])
    problem = FakeProblem()
    with pytest.raises(ValueError):
        search(problem, generator, resume_state=state)
    assert not generator.calls and not problem.evaluations


def test_legacy_continuation_with_fake_preserves_records_and_metadata_gap():
    migrated = validate_vlm_document(legacy_document(), allow_legacy=True)
    state = migrated["checkpoint"]
    problem = FakeProblem()
    generator = FakeGenerator(responses(52, 6))
    proposer = IndustrialKittingVLMProposer(generator=generator, mode="rcp",
        robot_capability_profile=runner.serialize_profile(runner.build_industrial_kitting_rcp()))
    result = run_vlm_search(problem, budget=100, seed=7, proposer=proposer,
        **state["config"], resume_state=state, checkpoint_context=state["context"])
    assert result["records"][:48] == state["records"]
    assert len(problem.evaluations) == 52 and len(generator.calls) == 9
    assert result["completed_generations"] == 17
    assert [entry["generation"] for entry in result["generation_history"]] == list(range(8, 17))


def test_pending_commit_failure_never_starts_evaluation(tmp_path, monkeypatch):
    output = tmp_path / "run.json"
    problem = FakeProblem()
    generator = FakeGenerator(responses(100, 6))
    install_fake_experiment(monkeypatch, problem, generator)
    original_write = runner.atomic_write_json

    def fail_pending(path, document):
        if document.get("checkpoint", {}).get("operation") == "evaluating_pending_batch":
            raise OSError("disk unavailable")
        original_write(path, document)

    monkeypatch.setattr(runner, "atomic_write_json", fail_pending)
    with pytest.raises(OSError):
        runner.main(arguments("vlm", "baseline", output))
    assert len(generator.calls) == 1 and not problem.evaluations
    durable = read(output)
    assert durable["checkpoint"]["operation"] == "awaiting_proposal"
    assert durable["records"] == []


def test_runner_provider_failure_preserves_previous_batch(tmp_path, monkeypatch):
    from google.genai.errors import ServerError

    output = tmp_path / "run.json"
    batches = responses(100, 6)
    first = FakeGenerator([batches[0], ServerError(503, {"error": {"message": "SECRET"}})])
    problem = FakeProblem()
    install_fake_experiment(monkeypatch, problem, first)
    with pytest.raises(ServerError):
        runner.main(arguments("vlm", "baseline", output))
    saved = read(output)
    assert saved["status"] == "failed" and len(saved["records"]) == 6
    assert saved["checkpoint"]["next_generation"] == 1
    assert saved["checkpoint"]["operation"] == "awaiting_proposal"
    assert "SECRET" not in output.read_text()
    second = FakeGenerator(batches[1:])
    second_problem = FakeProblem()
    install_fake_experiment(monkeypatch, second_problem, second)
    runner.main(["--resume", str(output)])
    final = read(output)
    assert final["status"] == "complete" and final["records"][:6] == saved["records"]
    assert len(second_problem.evaluations) == 94
    assert first.calls[-1] == second.calls[0]


def test_resume_finalization_after_last_checkpoint_needs_no_client(tmp_path, monkeypatch):
    output = tmp_path / "run.json"
    install_fake_experiment(monkeypatch, FakeProblem(), FakeGenerator(responses(100, 6)))
    runner.main(arguments("vlm", "baseline", output))
    document = read(output)
    expected = document["optimization_result"]
    document["status"] = "interrupted"
    del document["optimization_result"]
    output.write_text(json.dumps(document), encoding="utf-8")

    def forbidden(*args, **kwargs):
        pytest.fail("Finalization must not construct client or evaluator")

    monkeypatch.setattr(experiment, "build_runtime_optimizer_config", forbidden)
    monkeypatch.setattr(experiment, "IndustrialKittingProblem", forbidden)
    runner.main(["--resume", str(output)])
    assert read(output)["optimization_result"] == expected
    assert read(output)["status"] == "complete"


@pytest.mark.parametrize("field,value", [("mode", "rcp"), ("model", "other"), ("temperature", 0.1),
                                       ("batch_size", 4), ("top_k", 5), ("max_failed", 0)])
def test_experiment_mismatch_before_client_or_problem(field, value):
    config = runner.get_method_config(runner.get_protocol("final_v1"), "vlm")
    state = new_checkpoint(budget=100, seed=7, config=search_config(config),
                           context=checkpoint_context(config))
    config[field] = value
    with pytest.raises(ValueError):
        experiment.run_industrial_kitting_experiment(
            method="vlm", seed=7, budget=100, optimizer_config=config, resume_state=state)
