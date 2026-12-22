"""Opt-in bindings to existing explicit parameters; no global monkey patches.

These prepare inputs/objects only. Construction is not physical validation or
permission to resume old campaigns. Legacy path-keyed pins are never rewritten.
"""
from dataclasses import replace
from pathlib import PurePosixPath
import posixpath
import xml.etree.ElementTree as ET
from thesis.resources import ResourceManager, ResourceError


def robot_config(config, *, resources=None):
    """Copy a RobotConfig with a verified absolute URDF and exact mesh closure.

    All kinematic/tool/joint fields are preserved. Embedded mesh references must
    resolve to the SAME verified files; no URDF generation or mesh substitution.
    """
    resources = resources or ResourceManager()
    identity = config.urdf_path.replace("\\", "/")
    receipt = resources.resource(identity)
    closure = [receipt]
    for node in ET.parse(receipt.path).findall(".//mesh"):
        name = node.get("filename", "")
        if not name or ":" in name or name.startswith(("/", "\\")):
            raise ResourceError("Unsupported embedded mesh URI; qualify it explicitly: " + name)
        mesh_id = posixpath.normpath(str(PurePosixPath(identity).parent / name))
        mesh = resources.resource(mesh_id)
        if (receipt.path.parent / name).resolve() != mesh.path:
            raise ResourceError("Configured mesh is not at the URDF's embedded relative location: " + mesh_id)
        closure.append(mesh)
    return replace(config, urdf_path=str(receipt.path)), tuple(closure)


def fanuc_inputs(*, resources=None):
    """Return exact preserved Fanuc originals; never searches Downloads."""
    resources = resources or ResourceManager()
    return (resources.resource("fanuc/fanuc_crx_10ia_l.urdf"),
            resources.resource("fanuc/visual.zip"))


def cycle_session(candidate, ledger, *, resources=None):
    """Bind existing PyBulletCycleSession's explicit Fanuc source parameters.

    CAD/benchmark JSON in the legacy session still requires checkout-local
    assets. __enter__ is intentionally not called here. This is not a new
    evaluator revision and does not qualify execution/recovery of old protocols.
    """
    urdf, visual = fanuc_inputs(resources=resources)
    from thesis.benchmarks.case2_cycle_v2_pybullet import PyBulletCycleSession
    return PyBulletCycleSession(candidate, ledger, source_urdf=urdf.path, source_zip=visual.path)


def single_task_validator(*, resources=None, **options):
    """Bind source inputs only; all budget/progress/detour options pass unchanged."""
    if {"source_urdf", "source_zip"} & set(options):
        raise ResourceError("Configure Fanuc file IDs through ResourceManager, not duplicate source parameters")
    urdf, visual = fanuc_inputs(resources=resources)
    from thesis.benchmarks.case2_pybullet_batch_validator import PyBulletSingleTaskBatchValidator
    return PyBulletSingleTaskBatchValidator(source_urdf=urdf.path, source_zip=visual.path, **options)


def cad_worker(*, expected_input_sha256, resources=None):
    """Configure the existing worker's Python parameter, without starting it.

    The worker keeps its own strict STEP/manifest identity check and checkout
    paths. An alternate interpreter's scientific compatibility is NOT inferred
    from existence; qualify the environment separately before actual use.
    """
    resources = resources or ResourceManager()
    python = resources.cad_interpreter()
    from thesis.benchmarks.case2_part_pair_cad import PartPairCADWorker
    return PartPairCADWorker(expected_input_sha256=expected_input_sha256, python=python)
