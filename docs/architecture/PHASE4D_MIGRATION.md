# Phase4D incremental migration record

Starting revision `54c23e8`. The approved request supersedes the older Phase4D
proposal: core, both benchmarks, optimization and provider boundaries take
priority; no new provenance format or native checkpoint gate is implicit.

Group A extracts the existing generic optimizer result validator into
`core/results.py`, retaining registry exports. `core/interfaces.py` describes
the actual evaluate/objective access boundary without prescribing candidates,
feasibility or metrics. Sampling/crossover/mutation remain strategy-specific.
The registry uses the protocol as an annotation only; no new runtime coercion or
validation is added. Case2 candidate JSON now imports the identical finite ASCII
canonical codec from persistence, removing its Case1 experimental dependency.

Ownership before/after, source identity deltas and complete test receipts will
be consolidated in the final report. Existing source/data schemas and old
checkpoint acceptance rules remain unchanged. Current source identity changes
are explicit; no historical hashes are rewritten or ignored.


Group B relocates 13 Industrial Kitting modules (domain, candidate transforms,
metrics/objective/references, sampling/search space, tasks/waypoints/scene,
evaluation/problem/calibration) and three Dual-Robot modules (candidate, cycle
candidate, Case2-specific SAT). Absolute internal benchmark imports follow the new
owners. Old paths alias the same module objects, retaining monkeypatch visibility
and constant/class identity between old/new imports. Class/function __module__ and
source __file__ now reflect their new owners; source identity is explicitly new.
No on-disk pickle contract is claimed.

Seven canonical aliases retain implementation at existing file-anchored owners:
Case1 components/simulation; Case2 domain/evaluation/scene/timing/cycle. Their
resource-root arithmetic, literal-source reads, evaluator logic and task-state
semantics are unchanged. Those retained modules are not claimed as relocated.
The Case1 experiment controller imports the canonical problem/reference modules.
Current Case2 checkpoint/pilot hashes include new benchmark/core implementations;
strict old identity and migration allowlist checks are not weakened. RCP/prompt
source bytes, logical source reference strings and configuration stay frozen.


Group C extracts six homogeneous transform functions from robot-specific FK into
`geometry/transforms.py` and two already shared planar functions/conventions into
`geometry/planar.py`. UR5e FK/IK stays in kinematics; Case1 and Case2 overlap
policies remain distinct. Case2 domain no longer imports the Case1 domain for
planar construction. Finite Case2 equivalent-joint enumeration moves to
`kinematics/dual_robot_assembly/joint_representations_v1.py`; its quotas, sorting
and exceptions are unchanged. The seeded RRT moves intact to
`planning/dual_robot_assembly/detour_v1.py`, retaining the existing sampled-edge
adapter and budgets. This is intentionally benchmark-specific planning, not a
new universal planner. DP, collisions, grasp/release and state transitions remain
at their qualified owners. Tests compare function AST hashes and FK array bytes.

Group B qualified 49 new tests, 136 selected original tests and 107 existing
checkpoint contracts. Group C qualified 58 new tests and 136 selected original
tests, with the baseline skip/subtests retained. Current source pin closure now
includes geometry/kinematics/planning; historical checkpoint migration remains
strict and no file was converted or resumed.


Group D relocates Random, Genetic and VLM search implementations unchanged into
`optimization/strategies`, together with the versioned GAIndustrial mechanics.
Registry imports canonical strategies; old modules alias the same objects.
GAIndustrial is not added as a generic registry method: its Case2 genotype,
complete/replay-only parent eligibility and campaign accounting stay distinct.
Historical GA variants/selection/population policies remain at their versioned
owners. Optimizer checkpoint state machines still live at their existing paths.

Gemini structured transport and immutable image payload move to `providers`;
old llm imports remain aliases. Prompt/schema/RCP/feedback/visual construction
remains in versioned proposers/experiment owners. Provider logic has no benchmark
geometry or evaluator dependency. Retry/telemetry/model configuration bodies are
unchanged. Current source pin closure includes strategy/provider implementation
files; old manifest/checkpoint identities and strict checks are not rewritten.
New golden tests compare full search results, callbacks, mutation/sampling traces,
feedback calls and Random checkpoint streams against frozen baseline source.

Group D: 75 new tests and 136 qualified original contract tests passed. The first
new VLM golden fixture used candidate_metadata instead of the proposer metadata
field; it failed on the frozen baseline before reaching relocated code. Only
that NEW fixture was corrected. Raw failed and successful receipts are preserved.
No algorithm, historical assertion, prompt, schema or provider setting changed.

Group E corrects a genuine pin-compatibility regression found by the FULL isolated
baseline (28 failed + 12 setup errors, all rooted in the changed literal UR5e
kinematics hash). Restore that NEW-repository file byte-for-byte from 54c23e8;
geometry.transforms becomes an explicit six-function export bridge. Keep old
MODEL_PINS, historical manifests/readers and all existing assertions unchanged.
This supersedes the physical transform extraction in Group C; no duplicate math
implementation remains. Add a new exact-source-hash/callable-identity regression.
The full failed attempt remains under outputs/phase4d/final_isolated. Current
software identities still include new implementation/bridge files and remain
distinct from historical campaign identities.

Group E verification: 76 new architecture tests passed; the complete original
offline baseline passed again (440 passed, 2 skipped, 3 subtests), with frozen
UR5e model pins intact. Final isolated native and five-suite regression follow
the correction, with failed attempts retained separately.
