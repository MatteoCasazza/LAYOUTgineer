"""Build-time support-data staging; never executes repository modules/runners."""
from pathlib import Path
import hashlib
import json
import shutil
from setuptools import setup
from setuptools.command.build_py import build_py

ROOT=Path(__file__).parent.resolve()


class BuildPy(build_py):
    def run(self):
        super().run()
        target=Path(self.build_lib)/'layoutgineer'
        data=target/'_data';data.mkdir(parents=True,exist_ok=True)
        shutil.copyfile(ROOT/'config/resources.manifest.json',data/'resources.manifest.json')
        manifest=ROOT/'config/runtime_support.manifest.json'
        shutil.copyfile(manifest,data/manifest.name)
        for row in json.loads(manifest.read_text('utf-8'))['files']:
            relative=Path(row['path'])
            if relative.is_absolute() or '..' in relative.parts:
                raise ValueError('Unsafe runtime-support path')
            source=ROOT/relative
            if hashlib.sha256(source.read_bytes()).hexdigest()!=row['sha256']:
                raise ValueError('Runtime support changed; review/update current manifest: '+row['path'])
            destination=target/'_runtime'/relative
            destination.parent.mkdir(parents=True,exist_ok=True)
            shutil.copyfile(source,destination)



setup(cmdclass={'build_py':BuildPy})
