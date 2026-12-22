import copy
import json

import pytest

from thesis.optimization.random_checkpoint import new_checkpoint
from thesis.optimization.random_search import run_random_search
from test_industrial_kitting_runner import runner, arguments, read


def roundtrip(value):
    return json.loads(json.dumps(value))


class Problem:
    def __init__(self, interrupt=False):
        self.samples = []
        self.evaluations = []
        self.interrupt = interrupt

    def sample_candidate(self, rng):
        candidate = {"x": rng.random(), "y": rng.gauss(0, 1)}
        self.samples.append(copy.deepcopy(candidate))
        return candidate

    def evaluate(self, candidate):
        self.evaluations.append(copy.deepcopy(candidate))
        if self.interrupt:
            raise KeyboardInterrupt()
        return {"objective": candidate["x"] if candidate["x"] > 0.2 else None,
                "motion_feasible": candidate["x"] > 0.2}

    @staticmethod
    def objective_value(evaluation):
        return evaluation["objective"]


@pytest.mark.parametrize("where", ["sampled", "evaluating", "completed"])
def test_exact_random_resume(where):
    continuous_problem = Problem()
    continuous = run_random_search(continuous_problem, budget=12, seed=7)
    saved = None
    first = Problem()

    def checkpoint(state):
        nonlocal saved
        saved = roundtrip(state)
        if state["completed_evaluations"] == 4:
            if where == "sampled" and state["operation"] == "candidate_pending":
                raise KeyboardInterrupt()
            if where == "completed" and state["operation"] == "ready":
                raise KeyboardInterrupt()
            if where == "evaluating" and state["operation"] == "candidate_pending":
                first.interrupt = True

    with pytest.raises(KeyboardInterrupt):
        run_random_search(first, budget=12, seed=7, on_checkpoint=checkpoint)
    second = Problem()
    callbacks = []
    resumed = run_random_search(second, budget=12, seed=7, resume_state=saved,
                                on_evaluation=callbacks.append)
    assert resumed == continuous
    assert first.samples + second.samples == continuous_problem.samples
    assert [r["evaluation_index"] for r in callbacks] == list(range(5, 13))
    if where != "completed":
        assert second.evaluations[0] == saved["pending_candidate"]


@pytest.mark.parametrize("key,value", [("version", 99), ("method", "ga"), ("seed", 8),
                                      ("budget", 13), ("effective_config", {"x": 1}),
                                      ("python", {}), ("completed_evaluations", 1),
                                      ("operation", "complete")])
def test_state_mismatch_before_evaluator(key, value):
    state = new_checkpoint(12, 7)
    state[key] = value
    problem = Problem()
    with pytest.raises(ValueError):
        run_random_search(problem, budget=12, seed=7, resume_state=roundtrip(state))
    assert not problem.samples and not problem.evaluations


def test_complete_state_does_not_evaluate():
    states = []
    expected = run_random_search(Problem(), budget=2, seed=7, on_checkpoint=states.append)
    problem = Problem()
    assert run_random_search(problem, budget=2, seed=7, resume_state=roundtrip(states[-1])) == expected
    assert not problem.samples and not problem.evaluations


def test_experiment_api_forwards_checkpoint_and_resume(monkeypatch):
    from thesis.experiments import industrial_kitting_experiment as experiment
    first = Problem(interrupt=True)
    monkeypatch.setattr(experiment, "IndustrialKittingProblem", lambda **kwargs: first)
    states = []
    with pytest.raises(KeyboardInterrupt):
        experiment.run_industrial_kitting_experiment(
            method="random", budget=3, seed=7, optimizer_config={},
            on_checkpoint=lambda state: states.append(roundtrip(state)),
        )
    second = Problem()
    monkeypatch.setattr(experiment, "IndustrialKittingProblem", lambda **kwargs: second)
    result = experiment.run_industrial_kitting_experiment(
        method="random", budget=3, seed=7, optimizer_config={}, resume_state=states[-1],
    )
    assert result["optimization_result"] == run_random_search(Problem(), budget=3, seed=7)
    assert len(second.samples) == 2


def install_api(monkeypatch, problem):
    def api(**kwargs):
        result = run_random_search(problem, budget=kwargs["budget"], seed=kwargs["seed"],
                                   on_evaluation=kwargs["on_evaluation"],
                                   resume_state=kwargs["resume_state"],
                                   on_checkpoint=kwargs["on_checkpoint"])
        return {"optimization_result": result}
    monkeypatch.setattr(runner, "run_industrial_kitting_experiment", api)


def test_runner_pending_resume_and_cumulative_time(tmp_path, monkeypatch, capsys):
    output = tmp_path / "run.json"
    first = Problem(interrupt=True)
    install_api(monkeypatch, first)
    with pytest.raises(KeyboardInterrupt):
        runner.main(arguments(output=output))
    saved = read(output)
    assert saved["status"] == "interrupted"
    assert saved["checkpoint"]["operation"] == "candidate_pending"
    assert saved["records"] == []
    elapsed = saved["elapsed_wall_time_s"]
    second = Problem()
    install_api(monkeypatch, second)
    runner.main(["--resume", str(output)])
    final = read(output)
    assert final["status"] == "complete"
    assert final["elapsed_wall_time_s"] >= elapsed
    assert final["optimization_result"] == run_random_search(Problem(), budget=100, seed=7)
    assert second.evaluations[0] == saved["checkpoint"]["pending_candidate"]
    assert len(second.samples) == 99
    assert "evaluation 100/100 | phase=random | feasible=" in capsys.readouterr().out
    install_api(monkeypatch, Problem(interrupt=True))
    before = output.read_bytes()
    runner.main(["--resume", str(output)])
    assert output.read_bytes() == before
    # Last evaluation was committed but wrapper finalization was interrupted.
    final["status"] = "interrupted"
    output.write_text(json.dumps(final))
    unused = Problem(interrupt=True)
    install_api(monkeypatch, unused)
    runner.main(["--resume", str(output)])
    assert not unused.samples and not unused.evaluations
    assert read(output)["status"] == "complete"


@pytest.fixture
def interrupted_file(tmp_path, monkeypatch):
    output = tmp_path / "run.json"
    install_api(monkeypatch, Problem(interrupt=True))
    with pytest.raises(KeyboardInterrupt):
        runner.main(arguments(output=output))
    return output


@pytest.mark.parametrize("field,value", [("seed", 8), ("budget", 99),
    ("effective_optimizer_config", {"bad": 1}), ("status", "failed"),
    ("method", "vlm"), ("experiment_variant", "ga"), ("completed_evaluations", 1),
    ("protocol", {"name": "pilot_v1"})])
def test_runner_mismatch_rejected_before_api(interrupted_file, monkeypatch, field, value):
    document = read(interrupted_file)
    document[field] = value
    interrupted_file.write_text(json.dumps(document))
    def forbidden(**kwargs):
        pytest.fail("API called for incompatible checkpoint")
    monkeypatch.setattr(runner, "run_industrial_kitting_experiment", forbidden)
    with pytest.raises(ValueError):
        runner.main(["--resume", str(interrupted_file)])


@pytest.mark.parametrize("extra", [["--overwrite"], ["--output", "x.json"],
                                   ["--vlm-mode", "baseline"]])
def test_resume_forbidden_options(extra):
    with pytest.raises(SystemExit):
        runner.parse_args(["--resume", "x.json"] + extra)


def test_legacy_and_explicit_seed_rejected(interrupted_file):
    with pytest.raises(ValueError, match="seed"):
        runner.main(["--resume", str(interrupted_file), "--seed", "99"])
    document = read(interrupted_file)
    del document["checkpoint"]
    interrupted_file.write_text(json.dumps(document))
    with pytest.raises(ValueError, match="no checkpoint"):
        runner.main(["--resume", str(interrupted_file)])


def test_record_order_rejected():
    states = []
    run_random_search(Problem(), budget=3, seed=7, on_checkpoint=states.append)
    state = roundtrip(states[-1])
    state["records"][0]["evaluation_index"] = 2
    with pytest.raises(ValueError, match="order"):
        run_random_search(Problem(interrupt=True), budget=3, seed=7, resume_state=state)
