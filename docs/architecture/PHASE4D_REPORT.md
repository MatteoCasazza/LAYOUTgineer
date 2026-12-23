# Phase4D - Core, benchmarks and optimization architecture

Baseline: `54c23e8`. Qualified implementation: `36534fe`. The final documentation/
audit commit adds evidence and documentation only. Namespace remains `thesis`.
The original thesis and its definitive scientific methodology/results remain
historical references. This phase performs technical modularization and bounded
qualification, not research campaigns or historical recovery.

## 1. Architecture before and after

Previously benchmark responsibility was distributed across flat
`industrial_kitting_*`/`case2_*` modules; generic result validation lived in the
optimizer registry; generic transforms lived in robot-specific FK; GAIndustrial
pure mechanics lived under experiments; generic provider transport lived in llm.
Case2 candidate/domain code reused Case1 experimental/benchmark utilities.

The framework now has explicit core, benchmark packages, shared geometry,
robot-specific kinematics, benchmark-specific planning, strategy and provider
owners. Algorithms were relocated or partially extracted, not rewritten.
Compatibility modules share the actual module object; versioned, file-anchored
and scientifically sensitive owners are retained where relocation adds risk.
See [ARCHITECTURE.md](ARCHITECTURE.md) for the actual package tree, responsibilities,
dependency diagram, benchmark/optimizer interfaces, integrations and extension guide.

The older PHASE4D_PLAN focused on experiment lifecycle/provenance. The user's
approved Phase4D request broadened and superseded that proposal. No new provenance
envelope, namespace rename or native checkpoint gate was inferred from the old plan.

## 2. Actual repository structure

```text
src/thesis/core/                         interfaces.py, results.py
src/thesis/benchmarks/industrial_kitting/ 13 relocated modules + 2 preserved-owner aliases
src/thesis/benchmarks/dual_robot_assembly/ candidate, cycle_candidate, geometry + 5 preserved-owner aliases
src/thesis/geometry/                     transforms.py, planar.py
src/thesis/kinematics/                   original UR5e FK/IK; Case2 joint lifts subpackage
src/thesis/planning/dual_robot_assembly/  detour_v1.py
src/thesis/optimization/strategies/      random.py, genetic.py, vlm.py, ga_industrial_v1.py
src/thesis/providers/                    gemini.py, images.py
src/thesis/llm/                          compatibility aliases
src/thesis/evaluator/                    qualified sequence/DP/collision owners retained
src/thesis/simulation/                   Phase4B owners unchanged
src/thesis/persistence/                  Phase4C.2 owners unchanged
src/thesis/proposers/                    historical prompts/schema/RCP/feedback unchanged
src/thesis/experiments/                  versioned protocol/controller/visual/provenance owners
scripts/                                operational/diagnostic controllers retained
```

This is incremental modularization, not a claim that every flat Case2 module was
moved. The static source inventory grows from 184 to 228 Python modules, mostly
because canonical owners coexist with legacy aliases and small shared packages.

## 3. Created, extracted, relocated and retained modules

- 24 complete implementation modules relocated: 13 Kitting, 3 Dual-Robot schema/
  geometry, 2 Case2 joint/planner, 4 strategy and 2 provider/image modules.
- Six transform functions exposed through a canonical geometry API while retaining
  their byte-pinned UR5e implementation; two already shared planar helpers/
  conventions extracted from Kitting domain. Function bodies and
  arithmetic order are preserved. Robot FK/IK and distinct SAT policies stay separate.
- The existing generic result validator/required keys moved to core; a minimal
  structural evaluation/objective protocol is used in registry annotations only.
- Seven canonical aliases retain implementation at existing owners: Kitting
  components/simulation; Case2 domain/evaluation/scene/timing/cycle. Those paths
  contain resource roots, source-literal reads, native/evaluator/state contracts.
- Controllers/protocols, portfolio/state/collision/DP/fallback/release logic,
  optimizer checkpoint policies, RCP/prompt/schema/visual/feedback and other
  historical GA variants retain their versioned owners.

[PHASE4D_MIGRATION.md](PHASE4D_MIGRATION.md) records each group and callers.
Source copies and AST/golden fixtures establish the structural change; fake/mock
tests alone are not substituted for native physics qualification.

## 4. OLD PATH -> NEW PATH

All paths below are relative to `src/thesis`. Full per-module mapping, including
retained-owner aliases and split definitions, is in
[module_map.json](phase4d/module_map.json).

| Old path / symbols | Canonical owner |
|---|---|
| `optimization/registry.py::validate_optimization_result`, required keys | `core/results.py` |
| `benchmarks/industrial_kitting_domain.py` | `benchmarks/industrial_kitting/domain.py` |
| `benchmarks/industrial_kitting_layout.py` | `benchmarks/industrial_kitting/candidate.py` |
| `industrial_kitting_benchmark.py`, `_problem.py` | `industrial_kitting/evaluation.py`, `problem.py` |
| `industrial_kitting_objective.py`, `_references.py`, `_metrics.py` | `industrial_kitting/objective.py`, `references.py`, `metrics.py` |
| `industrial_kitting_task.py`, `_waypoints.py`, `_scene.py` | `industrial_kitting/tasks.py`, `waypoints.py`, `scene.py` |
| `industrial_kitting_sampling.py`, `_search_space.py`, `_calibration.py` | `industrial_kitting/sampling.py`, `search_space.py`, `calibration.py` |
| `benchmarks/case2_candidate.py`, `_cycle_candidate.py`, `_geometry_predicates.py` | `benchmarks/dual_robot_assembly/candidate.py`, `cycle_candidate.py`, `geometry.py` |
| `kinematics/ur5e_kinematics.py` (six transform API exports; owner byte-pinned) | `geometry/transforms.py` |
| Kitting domain yaw/rectangle helpers | `geometry/planar.py` |
| `benchmarks/case2_joint_representations.py` | `kinematics/dual_robot_assembly/joint_representations_v1.py` |
| `benchmarks/case2_joint_detour.py` | `planning/dual_robot_assembly/detour_v1.py` |
| `optimization/random_search.py`, `genetic_search.py`, `vlm_search.py` | `optimization/strategies/random.py`, `genetic.py`, `vlm.py` |
| `experiments/ga_industrial_case2_v1.py` | `optimization/strategies/ga_industrial_v1.py` |
| `llm/gemini_structured_generator.py`, `image_attachment.py` | `providers/gemini.py`, `images.py` |

Old paths continue to import. Whole-module compatibility aliases retain object,
mutable-global and monkeypatch identity rather than copying exported names.

## 5. Consolidated interfaces

The shared optimizer boundary leaves candidate/evaluation payloads opaque.
Random/GA sampling, GA operators and VLM proposal methods remain explicit
method-specific contracts. Result validation is the exact previous implementation.
No universal candidate class, feasibility enum, search budget, experiment config,
normalization, evaluator or campaign record format was imposed.

Kitting retains dictionary resource poses, its domain/motion distinction, own
DP/objective, null infeasible objective and diagnostic area. Case2 retains its
immutable parsed candidate and separate cycle schema, state/boundary semantics,
complete-cycle metric requirements and own normalization. Search-inconclusive
and incomplete/null metrics retain their original meaning. RCP remains proposer
information; it does not certify geometric/kinematic feasibility.

The extension guide describes adding a benchmark with its own candidate/domain/
resources/evaluator/objective, and adding a NEW strategy via explicit registry
registration and deterministic contracts, without modifying existing algorithms.

## 6. Dependencies removed and remaining

Case2 candidate no longer imports canonical JSON from the Case1 visual experiment;
it uses the identical persistence codec. Case2 domain no longer imports Case1
domain for rectangle/yaw helpers; both use the shared exact helper owner. Generic
result validation is independent of strategy dispatch. The Kitting controller
uses canonical problem/reference/provider paths. Pure GAIndustrial mechanics and
provider transport now have owners matching their responsibilities.

The static import graph records 893 -> 937 edges across 184 -> 228 modules; raw
edge counts are not a complexity/performance claim. Literal importlib alias edges
are included. There are zero top-level import SCCs before/after, and seven SCCs
when function-local imports are included. These retained groups involve cycle/
backend/portfolios, scene/grasp/support, endpoint/mount, timing, experiment/proposer
provenance, multimodal protocol and VLM strategy/checkpoint. They are syntactic
lazy cycles, not evidence that import execution fails.

Remaining inverse couplings are explicit: Case2 sampled paths reuse pure methods
on Case1's waypoint validator; versioned RRT uses that sampled-edge adapter;
private diagnostic/CAD loading and experiment/proposer provenance dependencies
remain. Some generic-transform callers retain old kinematics import paths.
These are not hidden by facade claims. Static graph scope is src imports/dynamic
load syntax, not every runtime/script dependency or arbitrary __import__.

## 7. Compatibility, scientific contracts and provenance

All relocated function/class AST bodies match the baseline fixture. Golden tests
compare entire search results, mutation/sampling draws, callbacks, feedback and
Random checkpoint streams against frozen source; FK arrays match bit for bit.
Top-level assignment audits also confirm constants/configuration expressions are
unchanged for all 24 relocated modules, including population/seed/quotas/defaults.

Read-only final audit: **95 retained scientific-owner sources unchanged**, **480/480
original preservation files matched**, **122/122 registered resources valid**,
**24 relocated modules with unchanged constant expressions**, and all **3 frozen
model pins valid**, including byte-identical UR5e kinematics. Tracked config,
assets and result paths have no diff from the baseline. This verifies the stated
preservation/resource set, not every original file or any independent backup.
See [preservation audit](phase4d/preservation_audit.json).

Relocated classes/functions now have canonical __module__/__file__ values;
introspection, source locators, backend/pickle identities must not be assumed
byte-identical. Old/new imports share objects, but no universal historical pickle
or checkpoint compatibility is claimed. JSON schemas and scientific data formats
are unchanged. RCP source reference strings/prompts remain historical compatibility
locators; they do not alone describe the new implementation closure.

Current Case2 checkpoint/pilot source hashes explicitly include canonical benchmark,
core, geometry/kinematics/planning and strategy/provider implementations. Software
identity therefore changes. Strict old equality and migration allowlist checks are
not widened. No historical checkpoint/hash/result/manifest is rewritten or resumed.
GAIndustrial source pin paths follow its current implementation, not a substituted
historical source. No source relocation is permission for campaign continuity.

The historical Case1 V2 `industrial_kitting_v2_provenance.frozen_hashes` guard
is also intentionally retained, not migrated. Read-only comparison of its 48
entries finds all 48 frozen hashes supported by baseline references (18 Git files,
30 local-only import-provenance references); this does not reconstruct the ignored
filesystem at the instant of commit 54c23e8. Today 35 match, while 13 moved Kitting source paths contain
aliases and differ. Its unchanged checksum logic would reject the current checkout
before a frozen V2 campaign starts. No old checksum or freeze.md entry was updated.
This does not invalidate the nominal Case1 evaluator/optimizer tests; it means
that frozen V2 campaign is NOT qualified to start/resume with the migrated code.
Its historical SOURCE_PATHS list also references legacy strategy/provider wrappers,
so a future opt-in current provenance contract must close over canonical files.
See [frozen-contract audit](phase4d/frozen_contracts.json). No provenance builder,
RCP subprocess, campaign or API was invoked by that read-only comparison.

## 8. Offline tests before and after

| Suite | Before | Final isolated result | Final process wall |
|---|---:|---:|---:|
| Original offline baseline | 440 passed | 440 passed | 177.973 s |
| Phase4A | 46 passed | 46 passed | 4.376 s |
| Phase4B | 20 passed | 20 passed | 5.024 s |
| Phase4C.2 | 62 passed | 62 passed | 5.370 s |
| Phase4D new | not present | 76 passed | 4.226 s |

Final total: **644 main tests passed** (568 previous + 76 new), **2 skipped**,
**3 subtests passed**. All final guard lists are empty. Group/subset/repeated
attempts are not additional independent tests.


The existing two skips and three subtests are retained. The skip reasons remain
subprocess isolation under the offline no-child guard and unqualified historical
P2 checkpoint/STEP closure. Existing assertions/selectors were not changed.

The first isolated full baseline found a real structural regression: 28 failed
tests and 12 setup errors rejected the changed literal UR5e source hash. The
numerical extraction was equivalent, but the versioned model pin was not. The
source was restored byte-for-byte from 54c23e8 in the NEW repository, and
geometry.transforms now re-exports its exact callables. Historical pins/readers/
fixtures were not changed. The failed run and later corrected full runs are
preserved. No historical manifest was rewritten to obtain a pass.

One initial NEW VLM golden fixture used candidate_metadata instead of the proposer
metadata field and failed on the frozen baseline before relocated code executed.
Only that fixture was corrected; the failed attempt remains in the raw and
versioned test receipts. Final counts do not erase that diagnostic attempt.

All final suites run in an independent no-hardlink local clone from a different
working directory, with original thesis, active checkout and Downloads forbidden.
Offline guard blocks native/API/network/child execution; native tests run only
through the bounded native harness. Qualified environments were reused without
install/update/global changes; new architecture code adds only stdlib typing/
importlib usage and reuses existing NumPy and SDK dependencies.

The isolated checkout retained **568 protected source/input hashes**,
with zero drift after native and offline execution. Resource contract:
`fanuc_resources_v1`, explicit clone resource config and CWD `C:/Windows/Temp`.
See [regression summary](phase4d/regression_summary.json),
[per-test reports](phase4d/regression_per_test.json),
[failed attempts](phase4d/diagnostic_failures.json),
[isolation](phase4d/isolation.json), and [evidence hashes](phase4d/evidence_manifest.json).
Dependency maps: [before](phase4d/dependencies_before.json),
[after](phase4d/dependencies_after.json).

## 9. Native checks and actual scientific scope

| Gate | Final result | Wall | Qualified scope |
|---|---|---:|---|
| N02 | PASS | 45.266 s | 27 analytical IK waypoints and collision-free endpoint branches (2 existing tests) |
| N03 | PASS | 7.062 s | dual-robot resource-aware endpoint smoke (1 test) |
| N06 | PASS | 211.172 s | one frozen Kitting evaluation, full dictionary exact equality (1 test) |


The native Case1 evaluation ENTIRE dictionary equals the saved reference, including
27 waypoints, 28 segments, manipulability and bounding box; no differing key.
Fixture `results/industrial_kitting/final_v1_ga_seed7_budget100.json` retains
SHA-256 `39f7d64d5bd1924bf9b5e444a78989d0c0ab787963668294b928b5df75546e54`.
Identical metrics: T=28.449804744423595 s, A=0.37958308457696843 m2,
J=0.10744694361912022, T_hat=0.3074852899161616,
A_hat=-0.09259140267792114. No clamp, tolerance, budget or methodology changed.

Native Python3.10.20 / PyBullet3.2.5 / NumPy2.2.6 / SciPy1.15.3 and pytest9.1.1
are the previously qualified environment. No CAD/native environment was changed.
No CAD worker call was required by the changed subsystem scope. The native harness
uses resource-verified clones and a kill-on-close Windows Job Object with 300 s
per-job cap and unchanged 1800 s aggregate cap; no timeout occurred. Final corrected native wall is 263.500 s.
Phase4D includes two native attempts totaling 527.468 s;
accumulated harness time including prior phases is 1088.781 s.
See [native qualification](phase4d/native_qualification.json) and
[full reference comparison](phase4d/native_reference_comparison.json).
No internal scientific budget or stopping criterion was reduced.

Three historical native scene assertions remain documented as failed from
Phase4C.1 (scene/object IDs, nine-body count, station position), outside the approved
offline baseline. They were not changed or relabeled. The excluded cylinder check
remains unqualified. N09 P1 remains inconclusive, with no installation commit and
null M/A/J; it was not rerun or resumed. The dual-robot smoke is not a full native
operation, persistent cycle, complete replay, hardware or campaign replication.

Raw new native receipts are in
`outputs/phase4c1/attempt_20261223T151251443139Z` (the unchanged controller's output
namespace) and copied to fresh `outputs/phase4d/final_corrected`; the earlier
failed offline attempt remains under `outputs/phase4d/final_isolated`. No old evidence
was overwritten. Equality with this one saved JSON does not establish which
historical source revision originally produced it.

## 10. Local commits

- `a05aed7`: core result/evaluation contracts and cross-case serializer dependency;
  10 new tests and 136 qualified original contract tests passed.
- `877bcbe`: canonical benchmark packages/aliases/current source pins;
  49 new, 136 selected original and 107 checkpoint contract tests passed.
- `363f0aa`: shared geometry, unchanged robot FK and versioned Case2 joint/RRT
  ownership; 58 new and 136 selected original tests passed.
- `592c08e`: unchanged strategy/provider ownership, aliases and golden traces;
  75 new and 136 selected original tests passed after correcting the NEW fixture.
- `36534fe`: retain literal byte-pinned UR5e source and export its exact transform
  functions; 76 new tests and the complete original 440-test offline gate passed.
  Frozen model pins and historical assertions were unchanged.
- The final documentation/audit commit contains this report, evidence, architecture
  extension guide and Phase4E proposal; identify it through git log. Production,
  existing tests and resource/config inputs remain identical to the final qualified
  implementation revision recorded in the evidence.

No push, merge, reset, branch change, namespace rename, campaign, VLM request,
historical recovery/resume or environment update was performed.

## 11. Residual limitations

Canonical packages still bridge retained flat/native/literal/pinned owners; seven
lazy dependency groups and diagnostic/adapter couplings remain. No universal
wheel, CLI, clean install, new Python/platform matrix or all-CWD behavior is
claimed. Source identity changes make historical resume a separate qualification
problem. The historical Case1 V2 48-file freeze gate rejects 13 migrated source
paths and is explicitly not an operational campaign path in this checkout; its
checks and incomplete historical source-list ownership are left intact. Local assets remain excluded from Git with distribution rights pending.

The two evaluators and optimization variants remain semantically different.
Case2 native endpoint smoke plus mock persistence tests do not prove a completed
assembly cycle, native checkpoint reopen or exactly-once physics/API execution.
No power-loss/network-storage durability or broader concurrency claim is added.
No scientific-semantic correction required approval; the work is structural
extraction with recorded source identity changes and explicit retained components.

## 12. Proposed Phase4E

[PHASE4E_PLAN.md](PHASE4E_PLAN.md) proposes packaging-first, explicit resource/data
closure and optional dependency groups, isolated installation, safe CLI diagnostics,
then a reviewed layoutgineer namespace bridge retaining thesis compatibility.
It includes import-order/class/patch identity tests, installed native/offline gates,
source/pickle/provenance decisions, asset-rights exclusions and additive rollback.

Approve that separate scope, target platforms/Python/dependency installation
budget, initial CLI commands and namespace compatibility policy before execution.
No packaging installation, namespace migration or public release begins here.
