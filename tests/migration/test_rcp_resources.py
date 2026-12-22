"""Real-byte portable RCP qualification; no solver, scene or provider calls."""
import hashlib
import json
from pathlib import Path
import shutil
import pytest
from thesis.resources import ResourceManager, ResourceError
from thesis.proposers import case2_rcp_v1 as legacy
from thesis.proposers.rcp_resources import RCPResourceContext, PORTABLE, selected_contract, fanuc_path
from thesis.benchmarks.case2_cycle_candidate import fingerprint

ROOT = Path(__file__).resolve().parents[2]
REF = json.loads((ROOT / "docs/simulation/rcp_reference.json").read_text())


def manager():
    return ResourceManager()


def test_scientific_profile_matches_frozen_reference():
    profile = RCPResourceContext(manager()).profile()
    scientific = {k:v for k,v in profile["payload"].items() if k != "input_sha256"}
    assert fingerprint(scientific) == REF["scientific_payload_sha256"]
    assert profile["sha256"] == fingerprint(profile["payload"])
    assert profile["payload"]["input_sha256"][REF["external_key"]] == REF["external_sha256"]


def test_relocation_preserves_entire_profile_and_hash_without_global_patch(tmp_path):
    a = RCPResourceContext(manager())
    source = a.fanuc()
    dest = tmp_path / "different/model.urdf"
    dest.parent.mkdir();shutil.copyfile(source, dest)
    b = RCPResourceContext(ResourceManager(environ={"LAYOUTGINEER_FANUC_URDF":str(dest)}))
    original_binding = legacy.FANUC
    assert a.profile() == b.profile()
    assert legacy.FANUC == original_binding
    assert a.receipt()["content_sha256"] == b.receipt()["content_sha256"]
    assert a.receipt()["locations"] != b.receipt()["locations"]


def test_corrupt_external_model_is_not_substituted(tmp_path):
    dest = tmp_path / "model.urdf";dest.write_bytes(b"not the pinned robot")
    with pytest.raises(ResourceError, match="SHA256 mismatch"):
        RCPResourceContext(ResourceManager(environ={"LAYOUTGINEER_FANUC_URDF":str(dest)})).profile()


def test_missing_external_model_fails_explicitly(tmp_path):
    with pytest.raises(ResourceError, match="Missing resource"):
        RCPResourceContext(ResourceManager(environ={"LAYOUTGINEER_FANUC_URDF":str(tmp_path/"absent")})).profile()


def test_default_legacy_contract_and_source_bytes_remain_unchanged(monkeypatch):
    monkeypatch.delenv("LAYOUTGINEER_RCP_CONTRACT", raising=False)
    assert selected_contract() == "legacy_v1"
    assert fanuc_path() == legacy.FANUC == Path.home()/"Downloads/fanuc_crx_10ia_l.urdf"
    assert hashlib.sha256(Path(legacy.__file__).read_bytes()).hexdigest() == REF["legacy_rcp_source_sha256"]


def test_unknown_contract_fails_closed(monkeypatch):
    monkeypatch.setenv("LAYOUTGINEER_RCP_CONTRACT", "typo")
    with pytest.raises(ResourceError):selected_contract()
    with pytest.raises(ResourceError):RCPResourceContext(manager(), "typo").fanuc()


def test_runner_hash_contract_is_explicit_and_location_independent():
    import pilot_v1
    values = pilot_v1.code_hashes()
    assert values["external:fanuc_crx_10ia_l.urdf"] == REF["external_sha256"]
    assert values["resource_contract:fanuc_resources_v1"] == fingerprint({"contract":PORTABLE})
    assert not any("Downloads" in key for key in values)
