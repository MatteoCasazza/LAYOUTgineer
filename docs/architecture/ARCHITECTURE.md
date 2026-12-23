# Framework architecture after Phase4D

The development namespace remains `thesis`. Canonical ownership is separate from
legacy import compatibility. This source checkout is not yet a qualified wheel.
See PHASE4D_REPORT.md for measured scope, provenance, tests and remaining limits.

## Package structure and dependency direction

```text
src/thesis/
  core/                         optimizer structural/result contracts
  benchmarks/
    industrial_kitting/         candidate/domain/task/evaluation and search space
    dual_robot_assembly/        candidate/cycle schema and benchmark entry surfaces
    industrial_kitting_*.py     legacy aliases or preserved file-anchored owners
    case2_*.py                  legacy aliases or preserved versioned cycle/native owners
  geometry/                    shared transforms and planar construction
  kinematics/                  unchanged UR5e FK/analytical IK
    dual_robot_assembly/        finite equivalent-joint target enumeration
  planning/dual_robot_assembly/ versioned sampled RRT, unchanged budgets
  evaluator/                   qualified collision/DP/sequence validators
  optimization/
    strategies/                Random, Genetic, VLM, GAIndustrial mechanics
    registry.py                normalized dispatch and common result validation
    random_checkpoint.py       versioned Random state policy
    vlm_checkpoint.py          versioned VLM batch/state policy
  proposers/                   versioned prompts/schema/RCP/refinement
  providers/                   generic Gemini structured transport and image value
  llm/                         compatibility aliases
  experiments/                 protocols, campaign-specific logic, visual/provenance
  simulation/                  resource-aware native helpers and Case2 CAD/contact
  persistence/                 distinct IO/serialization/integrity/object mechanics
  resources.py                 explicit resource resolver
  visualization/               rendering and benchmark views
scripts/                       operational campaign/diagnostic controllers
```

```mermaid
flowchart TD
  Controllers[Experiment controllers and versioned protocols] --> Registry[Optimizer registry / strategies]
  Controllers --> Proposers[Prompts, visual context, RCP and feedback]
  Proposers --> Providers[Structured provider transport]
  Registry --> Problem[Opaque evaluate / objective problem contract]
  Problem --> Case1[Industrial Kitting domain and evaluator]
  Problem -. explicit benchmark adapter only .-> Case2[Dual-Robot Assembly evaluator / persistent cycle]
  Case1 --> DP[Existing sequence DP and sampled collisions]
  Case2 --> RRT[Versioned RRT / branch portfolios and budgets]
  Case1 --> Native[Simulation and resources]
  Case2 --> Native
  DP --> Kinematics[Robot kinematics / shared geometry]
  RRT --> Native
  Controllers --> Persistence[Persistence mechanisms]
  Case2 --> Persistence
```

Dashed linkage does not claim that Case2's campaign controller implements the
generic Case1 optimizer wrapper. Existing Case2 accounting/decoder/receipt flows
retain their own explicit entry points. Arrows summarize responsibilities, not a
claim that every historical dependency already respects a clean layered DAG.

## Execution owners and operational boundaries

| Flow | Owners and dependency boundary |
|---|---|
| Kitting experiment | `experiments/industrial_kitting_experiment.py::run_industrial_kitting_experiment` constructs the canonical problem and method-specific runtime config, then uses `optimization.registry.run_optimizer`; the runner owns output/persistence callbacks |
| Generic optimization | registry -> strategy -> problem evaluate/objective; Random/GA sampling and VLM proposal generation remain distinct; evaluator never chooses the proposer condition |
| Case2 cycle | `Case2Evaluator` variant dispatch -> persistent cycle/action/backend -> branch/edge planner and native scene/CAD -> completed boundary/checkpoint and final own-path replay; partial outcomes do not become complete metrics |
| GAIndustrial campaign | `scripts/case2/ga_industrial_fast_v1.py` retains prepare/run/seal/checkpoint/reconcile/operator-review; `optimization.strategies.ga_industrial_v1.propose` is pure mechanics and RNG, not a campaign runner |
| VLM experiments | versioned prompt/schema/visual/RCP/feedback owners feed a proposer/provider; current controllers retain intent/receipt/reservation/retry accounting and no generic auto-resume |
| Persistence | controller/benchmark policy determines commit boundaries; `persistence` mechanisms serialize/publish/verify bytes without dispatching API/physics |

Operational prepare/run/recover commands are not executed merely by importing a
canonical package. Historical scripts and their flags remain versioned; this
architecture introduces no new campaign CLI or background service.

## Core and benchmark interfaces

`core.interfaces.OptimizationProblem[C,E]` structurally describes evaluate and
objective_value. C/E are opaque and benchmark-specific. The annotation is used
by the registry without runtime coercion or new validation. Random/GA additionally
require sample_candidate(rng); GA requires search_space crossover/mutate. VLM
requires a proposer, not a common sampler. No base benchmark class is required.

`core.results` owns the exact existing generic result validator/required keys.
The registry still handles only random/ga/vlm and retains original method/config/
budget dispatch. This generic minimizer contract does not cover every Case2
campaign record. No universal feasible boolean, status enum, budget, objective
normalizer or experiment configuration was imposed.

Industrial Kitting retains five resource x/y/yaw mappings, domain checks,
calibrated reference ranges, exact sampled sequence DP and its own objective.
A motion-infeasible layout may retain diagnostic area and null objective; values
outside empirical normalization ranges are not clamped.

Dual-Robot Assembly retains strict immutable candidate parsing and separate
serial-cycle candidate schema, its own ULP-aware SAT, domain/frame inputs, native
evaluator, persistent state/parking/handoff, endpoint and path checks, budgets and
complete-cycle metric requirements. An endpoint or partial clock is not a cycle
result. Incomplete canonical M/A/J stay null. The two evaluators remain independent.

## Geometry, kinematics and planning

`geometry.transforms` exports the same URDF fixed-axis RPY functions from the
byte-pinned historical kinematics owner. Preflights hash that literal source, so
the owner stays byte-identical; no duplicate implementation or changed pin is used.
`geometry.planar` contains construction and the already shared signed half-open
yaw convention. Overlap policies remain separate: Case1 SAT is not Case2's
ULP-scaled boundary policy. UR5e FK/IK stays robot-specific. Some legacy callers
still import generic transforms through the old kinematics path; the underlying
implementation is shared, but that compatibility import dependency remains.

Case2 finite joint lifts and sampled RRT have canonical robot/planner owners,
with unchanged quotas, ordering, seed, numerical operations and cooperative
limits. The RRT still uses the existing sampled-edge adapter; it is not promoted
to an arbitrary-robot universal planner. Case1 DP, collision/contact allowances,
release/grasp state transitions and Case2 portfolios/fallback stay versioned at
their qualified owners. No algorithm was replaced while relocating it.

## Strategies, proposers and providers

Random/GA/VLM strategy bodies are copied unchanged. Their old paths alias the
same module objects, retaining callers' private imports and monkeypatch visibility.
Golden tests compare entire results, callback streams, sampling/mutation draws,
feedback calls and Random checkpoints against baseline source, not PASS alone.

GAIndustrial mechanics remain a separate versioned strategy on the Case2 genotype;
complete/replay-only eligibility, order mutation, population and seed remain
unchanged. Other historical GA selection/population variants are preserved in
experiments, with no silent re-registration or policy merge.

Proposers own prompts, structured schemas, feedback and RCP. RCP is input context
for a proposer, not a feasibility certificate. Historical prompt/schema/profile
source bytes, model settings and reference strings are unchanged. Visual context
and provenance remain versioned experimental conditions. Provider transport owns
SDK calls, retry and telemetry only; it imports no benchmark/proposer/evaluator
logic. Tests use fake clients; no actual API request is qualified or performed.

## Simulation, persistence and provenance integration

The resource resolver and registered manifests are unchanged. New package imports
do not eagerly initialize a simulator or search the historical repository.
Byte-pinned kinematics, file-anchored components, native scene owners, evaluator/cycle/timing and source
literal readers retain their implementation paths behind canonical aliases.
Simulation helpers and persistence primitive bodies are unchanged from Phase4C.2.

Legacy aliases replace their sys.modules entry with the implementation module.
Old/new imports therefore share objects and patch targets rather than copying
names into divergent globals. Canonical facade aliases for preserved owners run
the same mechanism in the other direction. Function/class __module__ and __file__
change for genuinely relocated modules; Python pickle/introspection/source-locator
compatibility is not assumed to be byte-identical. JSON formats are unchanged.

Current Case2 checkpoint/pilot source closures include new benchmark/core,
geometry/kinematics/planning and strategy/provider files. Relocation changes
software identity. Strict historical readers/migration allowlists remain strict;
no historical hash, result, checkpoint or manifest is rewritten. Historical RCP
source reference strings remain compatibility locators, not complete current
software closure; current manifests separately identify implementation files.

## Adding a benchmark

Create a package with a side-effect-free __init__, its own candidate/domain,
config/task/frame resources, evaluator and explicit objective/null semantics.
Register required licensed/local assets with the resource resolver and preserve
source/input hashes. Do not copy Case1 normalizations or declare Case2 cycle
success from endpoint IK. Keep native entry points opt-in and outputs fresh.

If using the generic optimizers, provide evaluate(candidate) and
objective_value(evaluation), plus sample_candidate(rng) for Random/GA and the
explicit GA search-space operators. A different candidate structure is allowed.
Keep benchmark-specific feasibility/metrics in evaluation; only its own valid
minimization objective reaches the generic optimizer. Add offline invariants,
small native frame/asset/kinematics checks, provenance and an independent protocol.
A new scientific condition must have its own identity, not patched old results.

## Adding an algorithm

Implement a new strategy module with explicit seed, finite evaluation budget and
method-specific configuration. Use the existing problem boundary and report the
common result fields if opting into registry dispatch. Register a NEW method
explicitly in OPTIMIZERS; no plugin auto-discovery or historical replacement is
introduced. Add deterministic fixture tests for records/callbacks/RNG/budget and
invalid/null outcomes. Keep algorithm-specific policies versioned. Persistence
callbacks and controller output paths remain separate from proposer generation
and benchmark evaluation. Do not edit frozen existing strategies to implement a
new mutation/feedback/retry policy.

## Remaining dependency limits

The static map has no top-level import SCC; seven groups appear when function-local
imports are included. They involve cycle/backend/portfolios, scene/grasp/support,
endpoint/mount, timing, experiment/proposer provenance, multimodal protocol and
VLM checkpoint/strategy. They are documented lazy cycles, not proven runtime
import failures, and are not rewritten solely to make the graph look acyclic.

Remaining inverse couplings include Case2 sampled paths using pure methods on
Case1's waypoint validator, planning's sampled-edge adapter, retained private
loads of diagnostic/CAD files and versioned experiment/proposer provenance.
The graph does not cover arbitrary runtime imports, globals or every script.
Packaging, CLI, namespace migration, full native Case2 cycle/recovery and universal
cross-platform behavior remain outside this phase. See PHASE4E_PLAN.md.


Historical Case1 V2 is a specifically unsupported frozen campaign path here:
its unchanged 48-file freeze guard sees 13 relocated source paths as different.
Compatibility imports are not permission to change that gate or start/resume the
old campaign. Its old SOURCE_PATHS also points to wrapper files, not a complete
current implementation closure. New-run support needs a separately approved
provenance version; see the report's frozen-contract audit.
