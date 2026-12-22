import copy
import importlib.util
import json
from pathlib import Path

import pytest
from thesis.optimization.random_checkpoint import best_from_records


SPEC = importlib.util.spec_from_file_location(
    "industrial_kitting_runner",
    Path(__file__).resolve().parents[1] / "scripts/industrial_kitting/run_industrial_kitting_experiment.py",
)
runner = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(runner)


def arguments(method="random", mode=None, output=None):
    args = ["--protocol", "final_v1", "--method", method, "--seed", "7"]
    if mode is not None:
        args += ["--vlm-mode", mode]
    if output is not None:
        args += ["--output", str(output)]
    return args


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


@pytest.fixture(autouse=True)
def forbid_real_experiment(monkeypatch):
    def forbidden(**kwargs):
        raise AssertionError("Real experiments must not run in runner tests")
    monkeypatch.setattr(runner, "run_industrial_kitting_experiment", forbidden)


def install_fake(monkeypatch, output, *, failure=None, fail_before=False):
    observed = []
    calls = []

    def fake(**kwargs):
        calls.append(copy.deepcopy({k: v for k, v in kwargs.items() if k != "on_evaluation"}))
        observed.append(read(output))
        if fail_before:
            raise failure
        if kwargs["method"] == "vlm":
            from thesis.optimization.vlm_search import run_vlm_search

            class Proposer:
                def propose_initial(self, *, count, **ignored):
                    return [{"x": index + 1} for index in range(count)]

                def propose_refined(self, *, count, generation, **ignored):
                    return [{"x": generation * 6 + index + 1} for index in range(count)]

            class Problem:
                def evaluate(self, candidate):
                    return {"in_domain": True, "motion_feasible": True,
                            "cycle_time_s": 1.0, "workcell_area_m2": 0.5}

                def objective_value(self, evaluation):
                    return 0.5

            def evaluated(record):
                kwargs["on_evaluation"](record)
                observed.append(read(output))
                if failure is not None:
                    raise failure

            config = kwargs["optimizer_config"]
            optimization = run_vlm_search(
                Problem(), proposer=Proposer(), budget=kwargs["budget"], seed=kwargs["seed"],
                batch_size=config["batch_size"], top_k=config["top_k"], max_failed=config["max_failed"],
                resume_state=kwargs["resume_state"], on_checkpoint=kwargs["on_checkpoint"],
                checkpoint_context=kwargs["resume_state"]["context"], on_evaluation=evaluated)
            result = {"benchmark": "industrial_kitting", "method": "vlm", "seed": kwargs["seed"],
                      "budget": kwargs["budget"], "objective": {"sense": "minimize"},
                      "calibration": {}, "optimization_result": optimization}
            if config["mode"] == "rcp":
                metadata = runner.profile_metadata(runner.serialize_profile(runner.build_industrial_kitting_rcp()))
                result.update(experiment_variant="vlm_rcp", robot_capability_profile=metadata)
                optimization.update(experiment_variant="vlm_rcp", robot_capability_profile=metadata)
            return result
        records = []
        for index in range(1, kwargs["budget"] + 1):
            record = {
                "evaluation_index": index, "candidate": {"x": index},
                "evaluation": {"in_domain": True, "motion_feasible": True,
                               "cycle_time_s": 1.0, "workcell_area_m2": 0.5},
                "objective": 0.5, "best_objective_so_far": 0.5,
            }
            if kwargs["method"] == "ga":
                record["phase"] = "initial_population" if index <= 10 else "offspring"
            elif kwargs["method"] == "vlm":
                record["generation"] = (index - 1) // 6
            records.append(record)
            if "on_checkpoint" in kwargs:
                state = copy.deepcopy(kwargs["resume_state"])
                state.update(records=copy.deepcopy(records), completed_evaluations=index,
                             best=best_from_records(records),
                             operation="complete" if index == kwargs["budget"] else "ready")
                kwargs["on_checkpoint"](state)
            kwargs["on_evaluation"](record)
            observed.append(read(output))
            if failure is not None:
                raise failure
        optimization = {
            "method": kwargs["method"], "seed": kwargs["seed"], "budget": kwargs["budget"],
            "records": records, "best_candidate": records[0]["candidate"],
            "best_evaluation": records[0]["evaluation"], "best_objective": 0.5,
            "best_evaluation_index": 1,
        }
        result = {"benchmark": "industrial_kitting", "method": kwargs["method"],
                  "seed": kwargs["seed"], "budget": kwargs["budget"],
                  "objective": {"sense": "minimize"}, "calibration": {},
                  "optimization_result": optimization}
        if kwargs["optimizer_config"].get("mode") == "rcp":
            metadata = runner.profile_metadata(runner.serialize_profile(
                runner.build_industrial_kitting_rcp()))
            result.update(experiment_variant="vlm_rcp", robot_capability_profile=metadata)
            optimization.update(experiment_variant="vlm_rcp", robot_capability_profile=metadata)
        return result

    monkeypatch.setattr(runner, "run_industrial_kitting_experiment", fake)
    return calls, observed


@pytest.mark.parametrize("method", ["random", "ga"])
@pytest.mark.parametrize("mode", ["baseline", "rcp"])
def test_mode_rejected_for_non_vlm(method, mode, capsys):
    with pytest.raises(SystemExit) as exc:
        runner.parse_args(arguments(method, mode))
    assert exc.value.code == 2
    assert "only valid with --method vlm" in capsys.readouterr().err


def test_mode_default_and_no_budget_option():
    assert runner.parse_args(arguments("vlm")).vlm_mode == "baseline"
    assert runner.parse_args(arguments("random")).method == "random"
    with pytest.raises(SystemExit):
        runner.parse_args(arguments() + ["--budget", "100"])


@pytest.mark.parametrize("method,mode,variant", [
    ("random", None, "random"), ("ga", None, "ga"),
    ("vlm", "baseline", "vlm_baseline"), ("vlm", "rcp", "vlm_rcp"),
])
def test_initial_partial_final_metadata_and_budget(tmp_path, monkeypatch, capsys, method, mode, variant):
    monkeypatch.chdir(tmp_path)
    output = runner.default_output_path("final_v1", method, 100, 7, mode or "baseline")
    assert output.name == f"final_v1_{variant}_seed7_budget100.json"
    calls, observed = install_fake(monkeypatch, output)
    runner.main(arguments(method, mode))
    progress = capsys.readouterr().out
    phase = {"random": "random", "ga": "offspring", "vlm": "refinement"}[method]
    assert f"evaluation 100/100 | phase={phase} | feasible=True | J=0.5 | best_J=0.5 | elapsed=" in progress
    assert calls[0]["budget"] == 100
    final = read(output)
    assert len(observed) == 101
    assert observed[0]["records"] == []
    assert observed[0]["completed_evaluations"] == 0
    for index, partial in enumerate(observed):
        assert partial["status"] == "running"
        assert len(partial["records"]) == index
    for payload in [observed[0], observed[1], final]:
        assert payload["protocol"]["name"] == "final_v1"
        assert payload["protocol"]["budget"] == 100
        assert payload["method"] == method
        assert payload["experiment_variant"] == variant
        assert payload["seed"] == 7
        assert payload["budget"] == 100
        assert payload["effective_optimizer_config"] == calls[0]["optimizer_config"]
        assert payload["optimizer_config"] == payload["effective_optimizer_config"]
        assert payload["elapsed_wall_time_s"] >= 0
        if mode is not None:
            assert payload["effective_optimizer_config"]["mode"] == mode
            assert payload["effective_optimizer_config"]["model"] == "gemini-3.1-flash-lite"
        if mode == "rcp":
            assert payload["robot_capability_profile"] == final["robot_capability_profile"]
            assert len(payload["robot_capability_profile"]["sha256"]) == 64
    assert final["status"] == "complete"
    assert final["records"] == final["optimization_result"]["records"]
    assert final["completed_evaluations"] == 100
    assert final["total_wall_time_s"] == final["elapsed_wall_time_s"]
    assert final["objective"] == {"sense": "minimize"}
    assert final["optimization_result"]["method"] == method
    assert not list(output.parent.glob("*.tmp"))


@pytest.mark.parametrize("explicit", [True, False])
def test_output_protection_and_explicit_overwrite(tmp_path, monkeypatch, explicit):
    monkeypatch.chdir(tmp_path)
    output = tmp_path / "custom.json" if explicit else runner.default_output_path("final_v1", "random", 100, 7)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text("original", encoding="utf-8")
    calls, _ = install_fake(monkeypatch, output)
    args = arguments(output=output if explicit else None)
    with pytest.raises(FileExistsError, match="--overwrite"):
        runner.main(args)
    assert output.read_text() == "original"
    assert calls == []
    runner.main(args + ["--overwrite"])
    assert read(output)["status"] == "complete"


@pytest.mark.parametrize("failure,status", [(RuntimeError("SECRET api response"), "failed"),
                                          (KeyboardInterrupt("SECRET"), "interrupted")])
@pytest.mark.parametrize("fail_before", [True, False])
def test_failure_keeps_records_and_reraises_safely(tmp_path, monkeypatch, failure, status, fail_before):
    output = tmp_path / "run.json"
    install_fake(monkeypatch, output, failure=failure, fail_before=fail_before)
    with pytest.raises(type(failure)) as exc:
        runner.main(arguments(output=output))
    assert exc.value is failure
    payload = read(output)
    assert payload["status"] == status
    assert len(payload["records"]) == (0 if fail_before else 1)
    assert payload["completed_evaluations"] == len(payload["records"])
    assert "SECRET" not in output.read_text()
    assert payload["error"]["code"] == f"run_{status}"


def test_atomic_replace_uses_same_directory_and_complete_json(tmp_path, monkeypatch):
    output = tmp_path / "run.json"
    output.write_text('{"old": true}')
    real_replace = runner.os.replace
    calls = []

    def replace(source, destination):
        assert Path(source).parent == output.parent
        assert read(output) == {"old": True}
        assert read(Path(source)) == {"new": True}
        calls.append((source, destination))
        real_replace(source, destination)

    monkeypatch.setattr(runner.os, "replace", replace)
    runner.atomic_write_json(output, {"new": True})
    assert len(calls) == 1
    assert read(output) == {"new": True}
    assert list(tmp_path.iterdir()) == [output]


def test_atomic_failure_preserves_previous_snapshot(tmp_path, monkeypatch):
    output = tmp_path / "run.json"
    output.write_text('{"old": true}')

    def fail(*args):
        raise OSError("replace failed")

    monkeypatch.setattr(runner.os, "replace", fail)
    with pytest.raises(OSError):
        runner.atomic_write_json(output, {"new": True})
    assert read(output) == {"old": True}
    assert list(tmp_path.iterdir()) == [output]
