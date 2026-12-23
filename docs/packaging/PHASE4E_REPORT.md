# Phase4E ? Packaging, CLI and namespace migration

Date: 2026-12-23. Approved baseline: `0d27fc3`. Current implementation qualified at `5311b93`; subsequent changes are qualification tooling, documentation, sdist guide inclusion and README metadata, not scientific runtime code. All work is confined to the active LAYOUTgineer repository and dedicated temporary environments. The original thesis remains the scientific reference.

Outcome: installable development package, explicit current namespace, offline CLI and configuration, external resource staging, and separately versioned NON-EXECUTABLE contract plans. Final isolated offline gate: **682 main tests passed, 2 skipped, 3 subtests passed**. Native Case1 matches the entire reference evaluation dictionary from both source and installed wheel. Dual smoke and actual CAD IPC pass in both contexts. This does not establish full scientific reproducibility or complete Case2 qualification.

## 1. Final package structure

The package is `layoutgineer`, version `0.1.0.dev0`. [Package structure](PACKAGE_STRUCTURE.md) describes ownership; [the complete migration map](../../config/namespace_migration.manifest.json) records every one of the 53 physical relocations and before/current hashes.

| Responsibility | Current owner / boundary |
| --- | --- |
| CLI, run configuration, draft identity, examples, installed preparation | `src/layoutgineer/{cli,configuration,contracts,examples,installation}.py` |
| Generic optimizer/result contracts | `src/layoutgineer/core/` |
| Benchmark domain/candidate/task/cycle interfaces | `src/layoutgineer/benchmarks/{industrial_kitting,dual_robot_assembly}/` |
| Shared geometry, joint transforms/planning | `src/layoutgineer/{geometry,kinematics,planning}/` with explicit pinned owner bridges |
| Optimization strategies and registry | `src/layoutgineer/optimization/` |
| Provider adapters / visual input | `src/layoutgineer/providers/` |
| Generic persistence, tracking, recovery primitives | `src/layoutgineer/persistence/` |
| Explicit resources and portable bindings | `src/layoutgineer/{resources,portable}.py` |
| Pinned/native/evaluator/state implementations | Retained under `src/thesis/`, current import aliases |
| Operational orchestration closure | `scripts/`, packaged checked support templates |

No duplicate scientific implementation is maintained in the repository. Compatibility support materialized in a dedicated installed environment is a generated installation artifact with recorded source hashes.

## 2. Namespace migration

53 unpinned implementation/package files move from `src/thesis/...` to matching `src/layoutgineer/...`. Current top-level imports use layoutgineer. Scientific function/class bodies, versioned local imports and historical strings remain unchanged. The preservation audit verifies the before/current manifest hashes and equality of named AST bodies for all 53 mapped files. Existing frozen architecture assertions also pass.

Representative OLD PATH -> NEW PATH pairs are `core/results.py`, `benchmarks/industrial_kitting/domain.py`, `benchmarks/dual_robot_assembly/candidate.py`, `geometry/planar.py`, `optimization/strategies/random.py`, `providers/gemini.py`, `persistence/serialization.py` and `resources.py`, under the respective old/current namespace roots; the machine-readable manifest is authoritative for exact filenames. Byte-pinned FK, analytic IK and robot configuration/URDF paths are deliberately retained. The audit verifies all three MODEL_PINS references and no changes in the protected evaluator/simulation/proposer/configuration/asset/result paths relative to Phase4D.

New owned objects intentionally report layoutgineer module names. That reflection/software-identity change is explicit. It is not a historical campaign identity preservation claim.

## 3. Compatibility wrappers

`layoutgineer._compat` installs bidirectional import aliases. Current physical owners resolve first; unmigrated current names alias the existing thesis owner. A regular lightweight thesis root package and mixed package paths prevent editable namespace leakage while exposing retained children. Both names share one module/class object; patches are visible through both names.

Tests cover both import orders, class identity and actual current ownership. Fresh installed-process tests cover both orders, a trusted synthetic pre-migration pickle and Windows multiprocessing spawn. These are narrow lookup/identity guarantees, not general historical pickle compatibility. No CLI loads arbitrary pickle data. See [historical compatibility](HISTORICAL_COMPATIBILITY.md) and [installed import/spawn evidence](phase4e/incremental_installed/namespace_spawn.json).

## 4. pyproject.toml and dependencies

[pyproject.toml](../../pyproject.toml) defines setuptools 82.0.1/wheel 0.46.3 builds, Python >=3.10,<3.11, Windows/pre-alpha classification, package discovery, JSON/support data and console entry point `layoutgineer.cli:main`. Only Windows CPython 3.10.20 x64 was actually qualified; the allowed patch range is not a tested platform matrix. Metadata is LicenseRef-Proprietary, not a public redistribution grant.

| Group | Exact direct dependencies / boundary |
| --- | --- |
| Base | Standard library only |
| core | NumPy 2.2.6, SciPy 1.15.3, Pydantic 2.13.3 |
| simulation | core plus PyBullet 3.2.5 |
| vlm | core plus google-genai 1.74.0, httpx 0.28.1, requests 2.33.1 |
| visualization | Pillow 12.2.0, Matplotlib 3.10.9, opencv-python 4.13.0.92 |
| dev | pytest 9.1.1, setuptools 82.0.1, wheel 0.46.3 |
| CAD | Separate Python 3.11.16 / CadQuery 2.8.0 / Conda ocp 7.9.3.1; explicit interpreter, no invented pip equivalence |

These preserve observed thesis-compatible versions. They are not a full transitive lock or a newly solved environment. Main scientific installations use read-only access to the already qualified packages; no packages were installed/upgraded in original environments. Base functionality is separately tested without those packages.

## 5. Installation actually verified

[Distribution evidence](phase4e/distribution/distribution.json) records strict-base wheel installation, fresh editable installation, external CWD imports, console launcher, metadata and byte comparisons. All installs target NEW venvs, without index/dependency installation. PEP660 editable import resolves the active source package. Strict-base imports resolve the installed package and confirm NumPy/SciPy/PyBullet/Google are absent. Missing numerical extras cause an explicit exit 2 without installation.

| Artifact | SHA-256 | Scope |
| --- | --- | --- |
| Native-qualified wheel | `50b1be1b2ff3a4fe7965819d619f4d39e769d033f684fd576bd98d74d46e59b4` | Actual installed native N03/N05/N06 equivalents |
| Documented wheel, 1,259,806 bytes | `b8251c3abaf371735c43f38629d91fb981c14f509838fffd05e7e90b9c1f8814` | Final README metadata; strict-base and complete offline CLI checks |
| sdist, 1,048,689 bytes | `1d02d37c50d94e78194b9afcbc0ae5a715e27f64a415d826804679c84d658b22` | 568 members; guide inclusion; offline rebuild |

The documented wheel differs from the native-qualified wheel ONLY in dist-info/METADATA and RECORD. Every runtime file is byte-identical. A wheel rebuilt offline from sdist has identical member contents to the documented wheel (archive timestamps/compressed file identity are not the comparison). Native tests were not falsely attributed to a different full artifact hash. The documented wheel's installed offline commands were executed separately.

Artifacts remain local under `outputs/phase4e/documentation_final/{dist,from_sdist}`; earlier qualified wheel under `outputs/phase4e/build_final`. No asset/model/result/checkpoint/log directory or credential file is included. This is a private local packaging qualification, not a published release or a fresh full dependency solve.

## 6. Implemented and verified CLI

[CLI reference](CLI_REFERENCE.md) documents exact arguments and side effects. Functional commands: help/version, benchmark listing, resource validation, explicit installed runtime preparation, deterministic Case1 candidate, existing Case2 nominal candidate, schema/domain validation, bounded result-field inspection, synthetic checkpoint example and draft experiment planning. There is no campaign/run/recovery/resume command.

Base CLI functions run without numerical/provider dependencies. [Final installed CLI evidence](phase4e/installed_cli/cli.json) records eight successful final-wheel setup/offline workflows from an external CWD: preparation, 122-resource validation, Case1 sample/domain, Case2 reference/domain, example, result reading. Outputs are fresh. Case2 validation refuses implicit legacy/Downloads resolution and requires fanuc_resources_v1. Domain success does not imply physics or cycle success.

## 7. Working examples and configuration

[Quick start](QUICK_START.md) contains executable commands; [configuration reference](CONFIGURATION.md) records schema, defaults, accepted fields and precedence. `layoutgineer example --output NEW_DIR` serializes/restores synthetic checkpoint/RNG state, preserves null M/A/J, verifies next draws, consumes zero evaluations and makes no native/API calls. Candidate examples are explicitly fixture_only. Existing scientific result inspection is read-only and does not recreate trajectories.

New planning configuration uses default < file < environment < CLI precedence. Relative file paths anchor to the configuration file, CLI paths to invocation CWD, environment paths must be absolute. Planning requires explicit seed, positive budget, protocol and fresh output. Provider settings contain only public options and an environment variable NAME; no secret values are imported. Historical scientific defaults/loaders are unchanged.

## 8. External resources

The unchanged 122-entry [resource manifest](../../config/resources.manifest.json) remains authoritative. Resources are separately configured/hash-validated; no model/mesh is arbitrarily replaced. [runtime_support.manifest.json](../../config/runtime_support.manifest.json) allows exactly 146 reviewed operational source/document files. Build fails on source/hash drift instead of collecting arbitrary files.

`prepare-runtime` refuses base/original/editable targets. In a NEW installed Windows venv it verifies all inputs before staging registered bytes, supplies installation-local support, and creates `Lib/src` NTFS junctions ONLY to package code in that same venv. It never uses the resource-source checkout as code. Different existing bytes cause refusal; equal bytes are reused, with byte-idempotency evidence. Runtime receipts remain scientific_execution_qualified=false. No original archive or scientific output is changed.

[Resource setup](RESOURCE_SETUP.md) explains explicit category/file roots and separate CAD Python. The installed native qualifier asserts module locations under the new environment, denies active/original/Downloads and asset-workspace code/scripts, and hashes 710 protected installation inputs. Source qualification and offline clone use corresponding guards. Native legacy Case1 URDF loading still needs the documented runtime Lib CWD; arbitrary-CWD native APIs remain unqualified. Offline CLI, dual smoke and CAD IPC run from a different CWD.

## 9. Historical and current experimental contracts

The Case1 V2 48-file historical freeze remains unchanged: 35 matching references and the same 13 inherited Phase4D source-wrapper mismatches. The read-only audit proves each mismatching file is unchanged since `0d27fc3`. Its fail-closed guard still rejects that historical identity. No checksum was updated to authorize execution. Original manifest/result/checkpoint schemas, RNG formats and scientific conditions are not converted.

The draft `layoutgineer_research_contract_v1_draft` separates logical input/current-source/support/resource/environment identity from physical locators. It always sets execution_qualified=false and historical_resume_compatible=false. New Case2 source-closure hashing includes layoutgineer sources; changed software identities remain distinct. Before any future campaign a separately qualified executable contract and authorization are required. No historical resume compatibility is asserted.

## 10. Tests before and after

All five pre-migration qualified suites passed (644 main tests, 2 skips, 3 subtests). Group B reran all 644 after physical namespace movement. Final [isolated source evidence](phase4e/final_source/qualification.json) uses clone commit 5311b93, 122 independently verified resources, an external working directory and denied active/original/Downloads roots. All 786 protected source/input hashes are unchanged after testing.

| Suite | Before | Final passed | Final runner wall time |
| --- | --- | --- | --- |
| Original selected tests | 440 | 440; 2 skipped; 3 subtests | 158.553 s |
| Phase4A resources | 46 | 46 | 4.357 s |
| Phase4B simulation helpers | 20 | 20 | 5.175 s |
| Phase4C2 persistence | 62 | 62 | 4.704 s |
| Phase4D architecture | 76 | 76 | 3.879 s |
| Phase4E packaging/configuration/CLI | new | 38 | 3.353 s |
| Main total | 644 | **682** | 180.020 s |

Scientific assertions and frozen body hashes were not weakened. Only architecture test SOURCE-LOCATION lookup follows aliases to the implementation file. New tests cover namespace/reflection, trusted pickle, explicit configuration/path/secret boundaries, draft identity, immutable outputs, installed preparation rejection/immutability, Case2 no-Downloads behavior and missing extras.

| Native gate | Isolated source wall | Installed wheel wall | Verified property |
| --- | --- | --- | --- |
| N03 / W03 | 7.156 s | 7.328 s | Existing dual scene/endpoint/FK/IK/collision smoke |
| N05 / W05 | 8.141 s | 6.156 s | Real CAD worker readiness, nominal/repeated pair query, invalid identity remains unresolved |
| N06 / W06 | 207.437 s | 206.156 s | One unchanged Case1 reference input; whole evaluation dictionary equal |

The source native clone is commit 3c4a26f (recorded in its receipt). The only subsequent production change in 5311b93 is CLI missing-extra error reporting; all native/scientific backend bytes are unchanged. The installed native artifact contains the 5311b93 runtime.

Native wall totals: source 222.734 s, installed 219.640 s. Each stays below the unchanged external 300 s ceiling; no scientific tolerance/internal budget was shortened. Guarded cumulative accounting remains below the conservative 1,800 s ceiling. Native inputs have zero protected drift. CAD nominal/repeated intersection volume is 0 mm3 with reliable kernels; identical-part invalid request returns unresolved, not clear.

Case1 exact metrics: T=28.449804744423595 s, A=0.37958308457696843 m2, J=0.10744694361912022, T_hat=0.3074852899161616, A_hat=-0.09259140267792114. Equality is against the full saved best_evaluation for SHA 39f7d64d..., not merely matching PASS flags. It does not prove which revision originally produced the historical JSON.

[Preservation audit](phase4e/preservation/audit.json): all 480 original source/import references match; 53 moved named-body comparisons pass; three model/source pins match; no protected scientific path changes; source Case1 full dictionary equality true. This checks the recorded original closure, not every unrelated file in the historical filesystem.

[Attempt accounting](phase4e/attempts.json) retains incremental outcomes and three verifier mistakes: receipt envelope vs actual dictionary, nonexistent core import in an installation probe, and empty stdout decoded as JSON for a successful file-output command. Corrected verifiers passed without product/scientific changes; initial local attempts remain preserved. Three HISTORICAL scene/object-ID, nine-body and station-position failures remain failed; the cylinder check remains unqualified. P1/N09 remains inconclusive, no installation and M/A/J null. These are outside the 682-main-test qualification and were not relabeled.

## 11. Local commits

| Commit | Coherent change and verification |
| --- | --- |
| d70e097 | Installable namespace/metadata/safe base CLI; 18 new tests, 76 architecture, selected 136 original contracts; base/editable builds |
| 8847995 | 53 physical relocations and bidirectional aliases; all 644 previous tests and 21 new namespace checks |
| 83effd3 | Explicit configuration, offline workflows, non-executable contract plans; 34 new checks |
| 3c4a26f | Dedicated installed runtime/resource closure; 37 checks and installed workflow/import/spawn/idempotency checks |
| 5311b93 | Friendly missing-extra error; 38 new tests; final 644+38 clone regression; installed native payload |
| 00d0ea5 | Qualification tools and redacted source/install/native/preservation evidence, checked after successful executions |
| Final documentation commit | This report, ten English guides, README, active instructions and sdist guide manifest; resolve with `git log -1 -- docs/packaging/PHASE4E_REPORT.md` |

Use `git log --oneline 0d27fc3..HEAD` for the complete actual local sequence. No push, reset, merge, checkout/branch change or remote publication was performed. Raw output and artifact directories remain ignored, not committed as assets.

## 12. Residual limitations

[Known limitations](KNOWN_LIMITATIONS.md) preserves the unqualified platform/dependency matrix, external rights/privacy obligations, partial namespace migration, Windows-specific runtime staging, native CWD constraint, historical V2 incompatibility, and incomplete Case2 cycle qualification. Provider/API uncertainty semantics were not exercised. A synthetic checkpoint example is not native checkpoint/campaign qualification. Native subsystem checks do not prove complete campaign/hardware reproducibility or mathematical continuous collision freedom.

No scientific-semantic correction required approval. No objective/optimizer/evaluator/methodology change, result rewriting, campaign, VLM request, V5 recovery/resume, full cycle replay, original environment update or original thesis modification was performed.

## 13. Release readiness assessment

**Ready:** a private development packaging candidate with demonstrated base/editable/wheel/source-sdist installation boundaries, English usage documentation, safe offline CLI and bounded qualification evidence.

**Conditional before distributing even a private package:** complete third-party source/asset attribution and redistribution review; secret/privacy review of the exact selected release payload and history; decide recipient/environment provisioning policy; verify a fresh transitive scientific environment if that is promised. Unlicensed external assets stay outside distributions. Source hashes and package version/artifact hashes must accompany any selected build.

**Not ready to claim:** public release, complete Case2 cycle/campaign reproduction, historical resume compatibility, cross-platform native portability, fresh full-environment reproducibility or an executable current research contract. GitHub publishing/tagging/release creation requires separate approval and was not performed.

## 14. Phase4F proposal

[PHASE4F_PLAN.md](PHASE4F_PLAN.md) proposes documentation consolidation, precise release boundaries, license/privacy/attribution review, fresh environment qualification and a private release checklist. It explicitly separates release preparation from new scientific contract/campaign work. No Phase4F work or publication starts through this report.

Evidence copies under phase4e/ redact personal path prefixes and normalize the staging log's trailing blank line; raw local receipts remain available. [evidence_manifest.json](phase4e/evidence_manifest.json) hashes the documented copies and does not replace experimental identities.
