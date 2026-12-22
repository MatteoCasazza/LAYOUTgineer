"""Contract/real-byte tests for portable boundaries; no scene or CAD process."""
from dataclasses import asdict
import json
from pathlib import Path
import sys
import types
import pytest
from thesis import portable
from thesis.resources import ResourceManager, ResourceError
from thesis.configs.robot_config import UR5E_HANDE_KITTING_CONFIG

ROOT = Path(__file__).resolve().parents[2]


def test_robot_binding_preserves_every_non_path_field_and_exact_meshes(monkeypatch, tmp_path):
    monkeypatch.chdir(tmp_path)
    original = asdict(UR5E_HANDE_KITTING_CONFIG)
    config, receipts = portable.robot_config(UR5E_HANDE_KITTING_CONFIG, resources=ResourceManager(environ={}))
    actual = asdict(config)
    assert Path(actual.pop("urdf_path")).is_absolute()
    original.pop("urdf_path")
    assert actual == original
    assert len(receipts) == 21  # one exact URDF + all 20 embedded mesh references
    assert all(r.sha256 == r.reference_sha256 for r in receipts)
    assert not Path(UR5E_HANDE_KITTING_CONFIG.urdf_path).is_absolute()


def test_relocated_robot_tree_uses_identical_bytes(tmp_path):
    import shutil
    source = ROOT / "src/thesis/models/robots/ur5e_hande"
    destination = tmp_path / "robots/ur5e_hande"
    shutil.copytree(source, destination)
    r = ResourceManager(roots={"robots": destination.parent}, environ={})
    config, receipts = portable.robot_config(UR5E_HANDE_KITTING_CONFIG, resources=r)
    assert Path(config.urdf_path).is_relative_to(destination)
    assert all(x.path.is_relative_to(destination) for x in receipts)


def test_corrupt_real_mesh_blocks_binding(tmp_path):
    import shutil
    source = ROOT / "src/thesis/models/robots/ur5e_hande"
    destination = tmp_path / "robots/ur5e_hande"
    shutil.copytree(source, destination)
    mesh = next(destination.rglob("*.dae"))
    mesh.write_bytes(b"corrupt")
    with pytest.raises(ResourceError, match="SHA256 mismatch"):
        portable.robot_config(UR5E_HANDE_KITTING_CONFIG, resources=ResourceManager(roots={"robots": destination.parent}, environ={}))


class Inputs:
    def resource(self, identity):
        return types.SimpleNamespace(path=Path("/explicit") / identity)
    def cad_interpreter(self):
        return Path("/qualified/python")


def fake_module(monkeypatch, name, symbol):
    calls = []
    module = types.ModuleType(name)
    def constructor(*args, **kwargs):
        calls.append((args, kwargs))
        return "prepared only"
    setattr(module, symbol, constructor)
    monkeypatch.setitem(sys.modules, name, module)
    return calls


def test_cycle_binding_passes_candidate_ledger_and_exact_sources(monkeypatch):
    calls = fake_module(monkeypatch, "thesis.benchmarks.case2_cycle_v2_pybullet", "PyBulletCycleSession")
    candidate, ledger = {"layout": "fixture only"}, object()
    assert portable.cycle_session(candidate, ledger, resources=Inputs()) == "prepared only"
    assert calls == [((candidate, ledger), {"source_urdf": Path("/explicit/fanuc/fanuc_crx_10ia_l.urdf"), "source_zip": Path("/explicit/fanuc/visual.zip")})]


def test_single_task_binding_passes_budget_without_changes(monkeypatch):
    calls = fake_module(monkeypatch, "thesis.benchmarks.case2_pybullet_batch_validator", "PyBulletSingleTaskBatchValidator")
    budget = object()
    portable.single_task_validator(resources=Inputs(), budget=budget, progress=None)
    assert calls[0][1]["budget"] is budget
    assert calls[0][1]["progress"] is None
    assert calls[0][1]["source_urdf"] == Path("/explicit/fanuc/fanuc_crx_10ia_l.urdf")
    with pytest.raises(ResourceError):
        portable.single_task_validator(resources=Inputs(), source_urdf="unqualified")


def test_cad_binding_preserves_expected_input_map_and_does_not_start_worker(monkeypatch):
    calls = fake_module(monkeypatch, "thesis.benchmarks.case2_part_pair_cad", "PartPairCADWorker")
    expected = {"logical STEP": "original SHA"}
    portable.cad_worker(resources=Inputs(), expected_input_sha256=expected)
    assert calls == [((), {"expected_input_sha256": expected, "python": Path("/qualified/python")})]
