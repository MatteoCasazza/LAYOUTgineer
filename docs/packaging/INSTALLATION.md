# Installation

LAYOUTgineer 0.1.0.dev0 is a private research development package. The qualified main environment is Windows, CPython 3.10.20, 64 bit. Metadata accepts Python 3.10; other patch versions and operating systems have not been qualified. CAD runs in a separate qualified CPython 3.11.16 environment; do not install CAD bindings into the main environment by inference.

Use a NEW environment. These are setup instructions, not a request to modify the original thesis environments:

```powershell
python -m venv .venv
.venv/Scripts/python -m pip install .
.venv/Scripts/python -m layoutgineer --version
.venv/Scripts/layoutgineer --help
```

For source development, use `pip install -e .` in a new environment. For numerical domain operations install `.[core]`; for native PyBullet use `.[simulation]`. Optional extras are `vlm`, `visualization`, and `dev`. Base installation deliberately has no third-party runtime dependency. Installing a provider extra does not authorize requests. There is no CAD pip extra: configure the separately qualified CAD interpreter explicitly.

Pinned direct versions are in ../../pyproject.toml and the thesis-compatible environment records in ../portability/ENVIRONMENT.md. These are compatibility pins, not a complete cross-platform transitive lock. Build uses setuptools 82.0.1 and wheel 0.46.3. Qualification built and installed with no index, dependency installation, or modification of the original environments. Scientific wheel/editable environments reused installed numerical libraries read-only via `--system-site-packages`; a completely fresh numerical dependency solve has NOT been qualified. A separate stdlib-only installation verifies the base dependency boundary.

Native installed execution also requires the explicit Windows runtime preparation described in RESOURCE_SETUP.md. Installing a wheel alone does not provision robot models, meshes, CAD, fixtures, or historical inputs. No build/install/import launches physics, CAD, campaigns or API requests.

See REPRODUCIBILITY.md for the exact qualification boundary and artifact identities.
