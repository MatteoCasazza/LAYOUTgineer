"""Run explicit qualified selectors from any CWD; no scientific entry point is run."""
import argparse
import datetime
import json
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]


def build_command(root, output, selectors, *, python):
    """Absolute file selectors preserve collected nodeids relative to --rootdir."""
    nodes = []
    for node in selectors:
        filename, *suffix = node.split("::")
        path = (root / filename).resolve()
        if not path.is_relative_to(root) or not path.is_file():
            raise ValueError("Invalid/missing recorded test selector: " + node)
        nodes.append("::".join([str(path), *suffix]))
    return [str(python), "-B", "-m", "pytest", "-p", "no:cacheprovider",
            "-p", "offline_baseline_guard", "--rootdir", str(root),
            "--basetemp", str(output / "pytest_tmp"), "--junitxml",
            str(output / "baseline.xml"), "-q", *nodes]


def selector_argument_file(command, count, output):
    """Keep exact nodeids while avoiding Windows' command-line length limit.

    pytest >= 8.2 accepts one argument per line through @file. The qualified
    environment uses pytest 9.1.1. No selectors are shortened or dropped.
    """
    path = output / "pytest_selectors.txt"
    selectors = command[-count:]
    with path.open("x", encoding="utf-8") as stream:
        stream.write("\n".join(selectors) + "\n")
    return command[:-count] + ["@" + str(path)]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--working-directory", type=Path)
    parser.add_argument("--forbid-root", type=Path, action="append", default=[])
    parser.add_argument("--suite", choices=["baseline", "resources", "simulation", "persistence", "persistence-contracts", "architecture", "architecture-contracts", "packaging"], default="baseline")
    parser.add_argument("--resource-config", type=Path)
    parser.add_argument("--resource-contract", choices=["legacy_v1", "fanuc_resources_v1"], default="legacy_v1")
    args = parser.parse_args(argv)
    resources = args.suite == "resources"
    selectors = (["tests/migration/test_resources.py", "tests/migration/test_portable_bindings.py",
                  "tests/migration/test_portability_runner.py"] if resources else
                 json.loads((ROOT / "docs/migration/offline_nodeids.json").read_text("utf-8"))["nodeids"])
    if args.suite == "simulation":
        selectors = ["tests/migration/test_rcp_resources.py", "tests/migration/test_extracted_helpers.py"]
    if args.suite == "persistence":
        selectors = ["tests/migration/test_persistence_primitives.py",
                     "tests/migration/test_persistence_objects.py",
                     "tests/migration/test_persistence_journal.py"]
    if args.suite == "persistence-contracts":
        files = {"tests/test_random_resume.py", "tests/test_vlm_resume.py",
                 "tests/test_case2_checkpoint_v2.py", "tests/test_case2_cycle_portfolio_resume.py",
                 "tests/test_industrial_kitting_runner.py", "tests/test_case2_pilot_v1.py",
                 "tests/test_wf20_compact_projection_v2.py", "tests/test_wf20_compact_storage_v1.py"}
        selectors = [node for node in selectors if node.split("::")[0] in files]
        if not selectors:
            parser.error("The recorded persistence contract selection is empty")
    if args.suite == "architecture":
        selectors = ["tests/migration/test_architecture.py"]
    if args.suite == "architecture-contracts":
        files = {"tests/test_random_search.py", "tests/test_genetic_search.py", "tests/test_vlm_search.py",
                 "tests/test_industrial_kitting_domain.py", "tests/test_case2_candidate_domain.py",
                 "tests/test_case2_joint_detour.py", "tests/test_gemini_structured_generator.py",
                 "tests/test_ga_industrial_case2_v1.py"}
        selectors = [node for node in selectors if node.split("::")[0] in files]
        if not selectors:
            parser.error("The recorded architecture selection is empty")
    if args.suite == "packaging":
        selectors = ["tests/migration/test_packaging_namespace.py"]
    output = args.output.resolve() if args.output else ROOT / "outputs" / (
        "offline_" + datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%S%fZ"))
    cwd = args.working_directory.resolve() if args.working_directory else ROOT
    if not cwd.is_dir():
        parser.error("Working directory must already exist")
    forbidden = [p.resolve() for p in args.forbid_root]
    if any(ROOT == p or ROOT.is_relative_to(p) or output == p or output.is_relative_to(p) for p in forbidden):
        parser.error("Checkout/output cannot be inside a forbidden root")
    command = build_command(ROOT, output, selectors, python=sys.executable)
    # Never reuse output, temp files or previous receipts.
    output.mkdir(parents=True, exist_ok=False)
    command = selector_argument_file(command, len(selectors), output)
    env = dict(os.environ)
    base = Path(sys.executable).parent
    env["PATH"] = os.pathsep.join(map(str, [base, base / "Library/bin", base / "Scripts"])) + os.pathsep + env.get("PATH", "")
    env["PYTHONPATH"] = os.pathsep.join(map(str, [ROOT / "tools", ROOT / "src", ROOT / "tests", ROOT / "scripts/case2"]))
    env.update(PYTHONDONTWRITEBYTECODE="1", PYTEST_DISABLE_PLUGIN_AUTOLOAD="1",
               LAYOUTGINEER_NEW_ROOT=str(ROOT), LAYOUTGINEER_REPORT_ROOT=str(output),
               LAYOUTGINEER_FORBIDDEN_ROOTS=json.dumps([str(p) for p in forbidden]))
    env["LAYOUTGINEER_RCP_CONTRACT"] = args.resource_contract
    # Avoid ambient checkout-root or historical guard configuration leaking in.
    for name in ["LAYOUTGINEER_SOURCE_ROOT", "LAYOUTGINEER_ROOT", "LAYOUTGINEER_RESOURCE_CONFIG",
                 "GEMINI_API", "GEMINI_API_KEY", "GOOGLE_API_KEY", "OPENAI_API_KEY"]:
        env.pop(name, None)
    if args.resource_config:
        env["LAYOUTGINEER_RESOURCE_CONFIG"] = str(args.resource_config.resolve())
    start = datetime.datetime.now(datetime.timezone.utc)
    receipt = {"suite": args.suite, "resource_contract": args.resource_contract, "selectors": selectors, "selector_count": len(selectors),
               "python": sys.version.split()[0], "working_directory": str(cwd),
               "checkout": str(ROOT), "forbidden_roots": [str(p) for p in forbidden],
               "start": start.isoformat(), "environment_changed_globally": False}
    (output / "execution_plan.json").write_text(json.dumps(receipt, indent=2), encoding="utf-8")
    # Capture complete failed attempts as well as successful runs.
    with (output / "console.log").open("x", encoding="utf-8") as console:
        try:
            result = subprocess.run(command, cwd=cwd, env=env, stdout=console, stderr=subprocess.STDOUT)
        except OSError as exc:
            receipt.update(exit_code=None, launch_error=type(exc).__name__ + ": " + str(exc))
            (output / "execution_receipt.json").write_text(json.dumps(receipt, indent=2), encoding="utf-8")
            raise
    end = datetime.datetime.now(datetime.timezone.utc)
    receipt.update(exit_code=result.returncode, end=end.isoformat(), wall_s=(end-start).total_seconds())
    (output / "execution_receipt.json").write_text(json.dumps(receipt, indent=2), encoding="utf-8")
    print(json.dumps({"output": str(output), "exit_code": result.returncode, "wall_s": receipt["wall_s"]}))
    return result.returncode


if __name__ == "__main__":
    raise SystemExit(main())
