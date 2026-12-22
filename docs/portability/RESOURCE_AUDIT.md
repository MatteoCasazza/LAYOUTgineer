# Resource dependency audit

Reference revision: cb01614. The machine-readable audit lists 4,834 source-line
findings, including 4,213 executable-statement candidates, 607 documentation/data
records and 14 comments/docstrings. Findings are a conservative static inventory,
not a claim that every branch was executed. It includes all tracked Python files,
JSON, Markdown and YAML available at the reference revision. Imported ignored
resources are enumerated separately in the hash manifest.

## Reviewed operational dependencies

| Consumer and caller chain | Dependency / current boundary |
|---|---|
| `scripts/industrial_kitting/run_industrial_kitting_experiment.py` -> experiment/problem -> `industrial_kitting_benchmark` -> `IndustrialKittingSequenceValidator` | Scientific runner preserved; not executed. Main physics scene reads a relative global robot URDF and requires checkout CWD. A RobotConfig copy alone does not retarget that global scene loader. |
| `benchmarks/industrial_kitting_components.py::_load_mesh_manifest` -> task/component geometry | Checkout-relative `assets/industrial_kitting/meshes/mesh_manifest.json`, then component mesh metadata; independently hash-registered. |
| `configs/robot_config.py` -> scene/validator/UR5e base-footprint/RCP consumers | Relative URDF identities and embedded relative mesh references; new robot binding verifies exact URDF and 20 referenced meshes. Historical config strings are unchanged. |
| `visualization/industrial_kitting_pybullet_{renderer,clean_renderer,composite_renderer}.py` | Explicit CWD guards, source-hash recording and relative loaders. Guards retained; no renderer executed or repinned. |
| `proposers/industrial_kitting_rcp.py` | Reads checkout URDF; source names become prompt metadata. No replacement profile generated. |
| `benchmarks/case2_domain.py` -> static scene/base footprints/capability frames | Checkout CAD manifests/STL, task-frame/proxy JSON and AST literal extraction from diagnostic helpers. These helpers are operational dependencies even if under diagnostics/. |
| `benchmarks/case2_pybullet_batch_validator.py::_private` and cycle session | `importlib` loads diagnostic scripts by explicit checkout paths. Preserve scripts and their transitive imports; no package-only/wheel closure claimed. |
| `benchmarks/case2_cycle_v2_pybullet.py` and single-task validator | Fanuc defaults use home/Downloads. New opt-in bindings pass verified explicit `source_urdf` and `source_zip`; direct historical callers retain defaults. |
| `benchmarks/case2_timed_batch_pybullet.py` and diagnostics | Additional direct Downloads defaults remain in historical branches; not silently converted or claimed portable. |
| `proposers/case2_rcp_v1.py` | Fanuc home/Downloads is used both for parsing and source provenance. Historical profile generation is not routed through new bindings. |
| `benchmarks/case2_part_pair_cad.py::PartPairCADWorker` | Default named home/Conda interpreter, diagnostic worker path, checkout cwd and strict source hash map. New binding supplies Python explicitly; nested historical workers still need routing in Phase 4B. |
| `experiments/fixed_reach_layout_v1.py::reference` | Reads pc5 candidate/qualification/manifest/report under results; they are pinned scientific inputs, not disposable generated output. |
| `experiments/case2_historical_fixtures.py::load_archive` | Optional historical cycle files with explicit hashes; absent historical P2 chain remains an unqualified branch. Not a resume API. |
| `benchmarks/case2_cycle_actions.py::ReferenceProposals` | Path/hash proposal bundles and asset hashes; no reinterpretation or regeneration of reference paths. |
| `benchmarks/case2_cycle_checkpoint{,_v2}.py` | Absolute runtime path keys, source hashes and conditional Downloads/CAD identity. Relocation of files alone cannot qualify checkpoint resume. These loaders are unchanged. |
| tests and script sys.path insertions | 150 reference-line candidates: repo-derived source/script/test paths. Runner now supplies explicit checkout paths and absolute test selectors; this does not remove all historical script imports. |
| old offline harness | Its sibling-original path was a **deny boundary**, not an input fallback. Now accepts explicit forbidden roots without requiring an original checkout to exist. |

## Absolute paths: reviewed false positives and literals

The eight initial drive-pattern hits are not eight machine dependencies: two
XML/SVG namespace URLs, two prompt strings containing `C:` followed by an escaped
newline, an AST template string, a renderer legend, one mocked HTTP URL, and one
synthetic `C:/some/objects/dead.json` negative-test literal. No concrete username
or Desktop absolute path was found in the baseline executable files by this
review. `Path.home()/Downloads` and named Conda construction are real operational
machine dependencies despite not containing literal absolute paths.

The manifest stores five benchmark JSON configurations, one tracked test fixture,
seven prior experimental JSON inputs, 40 robot/model files, 35 benchmark resources,
32 CAD files and two external Fanuc originals (122 total). The case groups are
conservative inventories, not exact per-entry-point minimal closures. License and
scientific provenance labels are separate from existence/integrity results.

## Inputs, outputs and unresolved branches

Seven imported results inputs are listed exactly in the manifest. Other historic
results/checkpoint paths in the static audit may be required only by archived
analysis, recovery or diagnostics; they were not copied wholesale or reconstructed.
File name alone is not used to declare a path obsolete. Missing P2 fixture closure
and the subprocess-dependent test remain the same two baseline skips.

New outputs go to explicitly fresh isolated directories. Scientific runners keep
their original output/lock rules. No hidden CWD change, global sys.path mutation,
asset rewrite, namespace rename, checkpoint migration or protocol modification
was introduced by the resource manager.

Resource root configurability is implemented and tested; automatic adoption by
all existing evaluator/RCP/CAD branches is **not** complete. Those branches are
explicit Phase 4B integration work because source hashes, path-keyed receipts and
frozen renderer identities must remain scientifically auditable.
