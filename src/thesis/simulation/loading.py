"""Private module instances for existing backend-local adaptations."""
import importlib.util
from pathlib import Path
ROOT = Path(__file__).resolve().parents[3]
ROUTES = {
    'preview_case2_dual_robot_cell.py': 'home.py',
    'case2_exact_goal_release.py': 'release.py',
    'check_case2_p1_release_contact.py': 'release_contact.py',
    'case2_part_pair_cad_worker.py': 'cad_worker.py',
    'case2_p1_p0_cad_fallback.py': 'p1_fallback.py',
    'case2_p3_p0_cad_fallback.py': 'p3_fallback.py',
}


def load_private(name, path):
    path = Path(path).resolve()
    diagnostic = ROOT/'scripts/case2/diagnostics'
    if path.parent == diagnostic and path.name in ROUTES:
        path = ROOT/'src/thesis/simulation/case2'/ROUTES[path.name]
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module
