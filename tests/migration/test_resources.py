"""Resource contracts: real filesystem fixtures, no physics/network/providers."""
import hashlib
import json
from pathlib import Path
import pytest
from thesis.resources import ResourceManager, ResourceError, sha256_file


@pytest.fixture
def project(tmp_path):
    root = tmp_path / "checkout"
    (root / "config").mkdir(parents=True)
    (root / "assets").mkdir()
    payload = b"qualified robot bytes"
    (root / "assets/model.urdf").write_bytes(payload)
    manifest = {"schema": 1, "resources": [{"id": "model", "category": "benchmark",
        "relative_path": "model.urdf", "sha256": hashlib.sha256(payload).hexdigest(),
        "env": "LAYOUTGINEER_MODEL", "groups": ["case1"], "provenance": "test fixture"}]}
    (root / "config/resources.manifest.json").write_text(json.dumps(manifest))
    return root


def manager(root, **kwargs):
    return ResourceManager(project_root=root, environ={}, **kwargs)


def test_defaults_independent_of_cwd(project, tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    r = manager(project)
    assert r.resource("model").path == project / "assets/model.urdf"
    assert r.resource("model").reference_sha256 == sha256_file(project / "assets/model.urdf")
    assert r.resolve("source", "config/resources.manifest.json").is_file()
    assert r.roots["config"] == project / "src/thesis/configs"


def test_relative_config_roots_are_anchored_to_config_not_cwd(project, tmp_path, monkeypatch):
    cfg = project / "config/local.json"
    cfg.write_text(json.dumps({"schema": 1, "roots": {"benchmark": "../assets"}}))
    monkeypatch.chdir(tmp_path)
    assert manager(project, config_file=cfg).resource("model").path == project / "assets/model.urdf"


def test_root_precedence(project, tmp_path):
    configured, environmental, explicit = [tmp_path / x for x in ("cfg", "env", "explicit")]
    cfg = project / "config/local.json"
    cfg.write_text(json.dumps({"roots": {"benchmark": str(configured)}}))
    r = ResourceManager(project_root=project, config_file=cfg, roots={"benchmark": explicit}, environ={"LAYOUTGINEER_BENCHMARK_ROOT": str(environmental)})
    assert r.roots["benchmark"] == explicit
    assert ResourceManager(project_root=project, config_file=cfg, environ={"LAYOUTGINEER_BENCHMARK_ROOT": str(environmental)}).roots["benchmark"] == environmental
    assert manager(project, config_file=cfg).roots["benchmark"] == configured


@pytest.mark.parametrize("value", ["../escape", "/absolute", "C:/absolute", "C:relative", "a/../../escape", "\\server\\share", ""])
def test_path_traversal_and_cross_platform_absolute_paths_rejected(project, value):
    with pytest.raises(ResourceError):
        manager(project).resolve("inputs", value, required=False)


def test_missing_resource_never_uses_historical_sibling_or_downloads(project, tmp_path, monkeypatch):
    (project / "assets/model.urdf").unlink()
    original = tmp_path / "thesis/assets"
    original.mkdir(parents=True)
    (original / "model.urdf").write_bytes(b"qualified robot bytes")
    monkeypatch.setattr(Path, "home", lambda: tmp_path)
    with pytest.raises(ResourceError, match="Missing resource model"):
        manager(project).resource("model")


def test_corruption_rejected_even_at_explicit_location(project, tmp_path):
    bad = tmp_path / "model.urdf"
    bad.write_bytes(b"different robot")
    r = ResourceManager(project_root=project, environ={"LAYOUTGINEER_MODEL": str(bad)})
    with pytest.raises(ResourceError, match="SHA256 mismatch"):
        r.resource("model")
    assert r.validate("case1")[0]["status"] == "unavailable"


def test_config_file_override_and_environment_priority(project, tmp_path):
    path = tmp_path / "moved.urdf"
    path.write_bytes(b"qualified robot bytes")
    cfg = project / "config/local.json"
    cfg.write_text(json.dumps({"files": {"model": "../../moved.urdf"}}))
    assert manager(project, config_file=cfg).resource("model").path == path
    r = ResourceManager(project_root=project, config_file=cfg, environ={"LAYOUTGINEER_MODEL": str(project / "assets/model.urdf")})
    assert r.resource("model").path == project / "assets/model.urdf"


@pytest.mark.parametrize("cfg", [{"schema": 99}, {"unknown": True}, {"roots": {"typo": "."}}, {"files": {"typo": "x"}}, {"roots": []}, []])
def test_config_failures_are_explicit(project, cfg):
    path = project / "config/local.json"
    path.write_text(json.dumps(cfg))
    with pytest.raises(ResourceError):
        manager(project, config_file=path)


def test_manifest_missing_duplicate_or_malformed(project):
    path = project / "config/resources.manifest.json"
    data = json.loads(path.read_text())
    data["resources"] *= 2
    path.write_text(json.dumps(data))
    with pytest.raises(ResourceError, match="manifest"):
        manager(project)
    path.unlink()
    with pytest.raises(ResourceError, match="manifest"):
        manager(project)


@pytest.mark.parametrize("kwargs", [{"project_root": "relative"}, {"roots": {"outputs": "relative"}}, {"environ": {"LAYOUTGINEER_BENCHMARK_ROOT": "relative"}}])
def test_implicit_cwd_paths_rejected(project, kwargs):
    options = dict(project_root=project, environ={})
    options.update(kwargs)
    with pytest.raises(ResourceError):
        ResourceManager(**options)


def test_outputs_never_overwrite_and_resolution_does_not_create(project):
    r = manager(project)
    destination = r.resolve("outputs", "fresh", required=False)
    assert not destination.exists()
    assert r.create_output("fresh") == destination
    with pytest.raises(ResourceError, match="existing output"):
        r.create_output("fresh")
    with pytest.raises(ResourceError):
        r.create_output("../results")


def test_unknown_id_group_and_category_fail_closed(project):
    r = manager(project)
    for call in (lambda: r.resource("unknown"), lambda: r.validate("unknown"), lambda: r.resolve("unknown", "x")):
        with pytest.raises(ResourceError):
            call()
    assert r.validate("case1")[0]["status"] == "verified"


def test_cad_interpreter_requires_explicit_existing_path(project, tmp_path):
    with pytest.raises(ResourceError, match="CAD_PYTHON"):
        manager(project).cad_interpreter()
    interpreter = tmp_path / "python"
    interpreter.write_bytes(b"fixture only, never executed")
    r = ResourceManager(project_root=project, environ={"LAYOUTGINEER_CAD_PYTHON": str(interpreter)})
    assert r.cad_interpreter() == interpreter


def test_cli_validation_exit_status(project, monkeypatch, capsys):
    from thesis.resources import main
    monkeypatch.setenv("LAYOUTGINEER_ROOT", str(project))
    assert main(["--group", "case1"]) == 0
    assert json.loads(capsys.readouterr().out)["resources"][0]["status"] == "verified"
    (project / "assets/model.urdf").unlink()
    assert main(["--group", "case1"]) == 1


@pytest.mark.parametrize("cfg", [{"roots": {"robots": 4}}, {"files": {"model": 4}}, {"cad_python": 4}])
def test_ill_typed_configuration_is_a_resource_error(project, cfg):
    path = project / "config/local.json"
    path.write_text(json.dumps(cfg))
    with pytest.raises(ResourceError):
        r = manager(project, config_file=path)
        if "cad_python" in cfg:
            r.cad_interpreter()


@pytest.mark.parametrize("key,value", [("groups", None), ("sha256", 3), ("relative_path", 3), ("provenance", None)])
def test_malformed_manifest_metadata_is_rejected(project, key, value):
    path = project / "config/resources.manifest.json"
    data = json.loads(path.read_text())
    data["resources"][0][key] = value
    path.write_text(json.dumps(data))
    with pytest.raises(ResourceError, match="manifest"):
        manager(project)
