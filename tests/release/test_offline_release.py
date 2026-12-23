"""Asset-free installed-package release checks. No science/native/API execution."""
import contextlib
import io
import json
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import unittest
import layoutgineer
from layoutgineer.cli import main

ROOT = Path(__file__).resolve().parents[2]


class ReleaseChecks(unittest.TestCase):
    def invoke(self, args):
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            code = main(args)
        return code, output.getvalue()

    def test_version_matches_metadata(self):
        value = (ROOT / 'pyproject.toml').read_text('utf-8')
        self.assertIn('version = "' + layoutgineer.__version__ + '"', value)
        with contextlib.redirect_stdout(io.StringIO()) as output:
            with self.assertRaises(SystemExit) as stopped:
                main(['--version'])
        self.assertEqual(stopped.exception.code, 0)
        self.assertEqual(output.getvalue().strip(), layoutgineer.__version__)

    def test_help_has_only_offline_commands(self):
        with contextlib.redirect_stdout(io.StringIO()) as output:
            with self.assertRaises(SystemExit) as stopped:
                main(['--help'])
        self.assertEqual(stopped.exception.code, 0)
        self.assertIn('validate-layout', output.getvalue())
        self.assertNotIn('resume,', output.getvalue())

    def test_benchmark_scope_is_explicit(self):
        code, output = self.invoke(['benchmarks'])
        self.assertEqual(code, 0)
        values = json.loads(output)['benchmarks']
        self.assertEqual(len(values), 2)
        self.assertIn('complete cycle unqualified', values[1]['qualification'])

    def test_synthetic_checkpoint_example(self):
        with tempfile.TemporaryDirectory() as name:
            folder = Path(name) / 'new'
            code, output = self.invoke(['example', '--output', str(folder)])
            self.assertEqual(code, 0)
            receipt = json.loads(output)
            self.assertTrue(receipt['next_draws_equal'])
            self.assertEqual(receipt['completed_evaluations'], 0)
            saved = json.loads((folder / 'checkpoint.json').read_text('utf-8'))
            self.assertEqual([saved[k] for k in ('M', 'A', 'J')], [None] * 3)

    def test_draft_plan_is_never_an_execution_permission(self):
        with tempfile.TemporaryDirectory() as name:
            path = Path(name) / 'plan.json'
            code, _ = self.invoke(['plan', '--seed', '7', '--budget', '3', '--protocol', 'offline_example_v1', '--output', str(path)])
            self.assertEqual(code, 0)
            value = json.loads(path.read_text('utf-8'))
            self.assertFalse(value['execution_qualified'])
            self.assertFalse(value['historical_resume_compatible'])

    def test_result_inspection_omits_private_fields(self):
        with tempfile.TemporaryDirectory() as name:
            path = Path(name) / 'synthetic.json'
            path.write_text(json.dumps({'fixture_only': True, 'J': None, 'private_field': 'synthetic-redacted'}), encoding='utf-8')
            code, output = self.invoke(['inspect-result', str(path)])
            self.assertEqual(code, 0)
            self.assertNotIn('private_field', output)
            self.assertIsNone(json.loads(output)['fields']['J'])

    def test_api_example_is_synthetic(self):
        child = subprocess.run([sys.executable, '-I', '-B', str(ROOT / 'examples/offline_api.py')], capture_output=True, text=True, check=True)
        value = json.loads(child.stdout)
        self.assertTrue(value['payload']['fixture_only'])
        self.assertFalse(value['scientific_result'])
        self.assertEqual((value['native_calls'], value['provider_calls']), (0, 0))

    def test_root_import_is_lightweight_in_fresh_process(self):
        code = "import sys,layoutgineer;assert not any(x in sys.modules for x in ('numpy','pybullet','google.genai'))"
        subprocess.run([sys.executable, '-I', '-B', '-c', code], check=True)

    def test_legacy_and_current_api_share_identity(self):
        from layoutgineer.benchmarks.dual_robot_assembly.candidate import PlanarPose
        from thesis.benchmarks.case2_candidate import PlanarPose as legacy
        self.assertIs(PlanarPose, legacy)

    def test_current_navigation_links_exist(self):
        files = [ROOT / 'README.md', ROOT / 'docs/README.md']
        for path in files:
            for link in re.findall(r'(?<!!)\[[^\]]+\]\(([^)]+)\)', path.read_text('utf-8')):
                if link.startswith(('http://', 'https://', '#')):
                    continue
                self.assertTrue((path.parent / link.split('#')[0]).exists(), (path.name, link))


if __name__ == '__main__':
    unittest.main()
