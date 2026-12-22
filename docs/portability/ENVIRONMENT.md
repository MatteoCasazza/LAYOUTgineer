# Qualified environment specification

Use a separate environment for future setup; do not modify the original thesis
runtime. No packages were installed, upgraded or removed during Phase 4A.

The offline reference is Python 3.10.20 on Windows x86_64. Grouped exact observed
versions are in `environment_specification.json` and `requirements/`. The complete
53-distribution compatibility constraint set is
`requirements/qualified-windows-py310.constraints.txt`; 37 Conda/native package
records are in `qualified_conda_records.json`. They describe the measured runtime,
not a cross-platform solver lock or evidence of a fresh environment installation.

| Responsibility | Confirmed distributions / boundary |
|---|---|
| Core numerical/schema | NumPy 2.2.6, SciPy 1.15.3, Pydantic 2.13.3 |
| Simulation | PyBullet 3.2.5; native runtime, not executed here |
| VLM/provider | google-genai 1.74.0, HTTP dependencies; no live request qualified |
| CAD | Separate Python 3.11.16, CadQuery 2.8.0 and OCP from preserved metadata |
| Development/testing | pytest 9.1.1 |
| Visualization | Pillow 12.2.0, Matplotlib 3.10.9, OpenCV recorded in specification |

`import_dependency_inventory.json` links direct external imports to source lines.
An import occurrence is not proof every execution needs the dependency. Dynamic
imports of repository diagnostics are tracked in the resource audit and are not
PyPI dependencies. Optional/unresolved modules must be qualified before those
branches run; no automatic installation or replacement is performed.

## Comparison with thesis-era environments

The imported `environment.yaml` is historical and unchanged. It specifies Python
3.10.16, NumPy 2.2.4, SciPy 1.15.2, PyBullet 3.2.7, google-genai 1.9.0, Pillow
11.2.1, Matplotlib 3.10.1 and Pydantic 2.11.3. Those are not the Windows runtime
versions that passed the cb01614 baseline. Phase3A metadata and current metadata
agree on the qualified versions above. The separate CAD environment intentionally
has different Python/NumPy/SciPy versions; never collapse the environments.

For a future fresh **main** environment, start with Python 3.10.20 and explicit
Conda/native constraints, then select required groups and apply the complete
compatibility constraints file. Example specification (not run here):

```text
python -m pip install -c requirements/qualified-windows-py310.constraints.txt -r requirements/core.txt -r requirements/simulation.txt -r requirements/vlm_provider.txt -r requirements/development_testing.txt -r requirements/visualization.txt
```

This pip command alone does not recreate Conda native DLLs or a CAD environment.
Use the CAD records preserved in `docs/migration/environment_metadata.json` and
its grouped requirements in a separate interpreter. Solver recreation and binary
portability require a later explicitly qualified environment. Do not infer API,
CAD or physics equivalence from metadata or offline tests.

Exact Conda package/build specifications are also recorded in
`requirements/main-conda-spec.txt` and `requirements/cad-conda-spec.txt`, derived
from preserved metadata. The CAD OCP package is **Conda `ocp` 7.9.3.1**, not a
verified `cadquery-ocp` pip distribution. `requirements/cad.txt` lists only the
confirmed CadQuery distribution; it is not sufficient to rebuild the CAD native
environment by itself. A future separate-environment setup may use the matching
Conda spec with conda-forge, then qualify distribution constraints and the offline
baseline. Those solver/install operations have not been performed here.
