"""Pure runner command construction; never launches an experiment or subprocess."""
import importlib.util
from pathlib import Path
import pytest

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("portable_offline_runner", ROOT / "tools/run_offline_baseline.py")
runner = importlib.util.module_from_spec(spec)
spec.loader.exec_module(runner)


def test_selectors_are_absolute_and_recorded_parameters_preserved(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    node = "tests/migration/test_resources.py::test_path_traversal_and_cross_platform_absolute_paths_rejected[C:/absolute]"
    command = runner.build_command(ROOT, tmp_path, [node], python=Path("/chosen/python"))
    expected = str(ROOT / "tests/migration/test_resources.py") + "::" + node.split("::",1)[1]
    assert command[-1] == expected
    assert command[0] == str(Path("/chosen/python"))
    assert command[command.index("--rootdir")+1] == str(ROOT)


@pytest.mark.parametrize("node", ["../escape.py", "tests/missing.py", "/outside/test.py"])
def test_invalid_selector_fails_before_launch(tmp_path, node):
    with pytest.raises(ValueError):
        runner.build_command(ROOT, tmp_path, [node], python=Path("/chosen/python"))


def test_forbidden_root_cannot_contain_checkout(tmp_path):
    with pytest.raises(SystemExit) as exc:
        runner.main(["--forbid-root", str(ROOT), "--output", str(tmp_path / "unused")])
    assert exc.value.code == 2
    assert not (tmp_path / "unused").exists()



def test_argument_file_preserves_every_explicit_selector_in_order(tmp_path):
    nodes = ["tests/migration/test_resources.py::test_defaults_independent_of_cwd", "tests/migration/test_resources.py::test_path_traversal_and_cross_platform_absolute_paths_rejected[C:/absolute]"]
    command = runner.build_command(ROOT, tmp_path, nodes, python=Path("/chosen/python"))
    short = runner.selector_argument_file(command, len(nodes), tmp_path)
    assert short[-1] == "@" + str(tmp_path / "pytest_selectors.txt")
    assert (tmp_path / "pytest_selectors.txt").read_text("utf-8").splitlines() == command[-len(nodes):]
    assert short[:-1] == command[:-len(nodes)]
    with pytest.raises(FileExistsError):
        runner.selector_argument_file(command, len(nodes), tmp_path)
