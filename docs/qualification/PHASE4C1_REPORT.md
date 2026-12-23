# Phase 4C.1 ? Native simulation and CAD qualification

Library baseline: `9037dc0`. This is a technical subsystem qualification, not an
optimization campaign or a complete reproducibility certificate. The library,
evaluator, scientific parameters, existing tests, assets and historical data were
not modified. New code is confined to qualification tools/tests and documentation.

## 1. Selected native tests and execution plan

The pre-execution plan, dependencies, expected times, effects and CWD contracts
are recorded in native_plan.json. Existing tests/nominal inputs were preferred.
Each owned process tree had an external300s cap and a cumulative1800s native
child-wall cap, including failed attempts. Original scientific budgets were not
reduced. Windows Job Objects were configured kill-on-close; no external timeout
was reached. The forced-timeout path was not exercised as an independent test.

| Job | Native selection | Final observed result | Child wall |
|---|---|---|---:|
| N01 | Four existing Kitting scene tests + native asset readback | 2 passed / 3 legacy assertions failed | 8.609s |
| N02 | Existing 27-waypoint analytical IK and collision-free endpoint branch tests | 2 passed | 45.406s |
| N03 | Existing dual-robot smoke assertions, resolver-supplied inputs | passed, four endpoints | 7.063s |
| N04 | Original STEP P1, self/intersection and separated two-order Boolean primitive | passed | 2.422s |
| N05 | Real PartPairCADWorker readiness/hash/IPC, repeat and invalid request | passed after guard correction | 6.156s |
| N06 | Exactly one saved best Kitting layout, unchanged evaluator | passed, entire evaluation equal | 212.563s |
| N07 | Native persistent initial state apply/read/query, both robots | passed after new-test envelope correction | 5.797s |
| N08 | Native scene versus authoritative current physical object contract | passed | 13.328s |
| N09 | One fresh native P1 attempt, unchanged default budgets | invariants passed; installation INCONCLUSIVE | 35.969s |

Aggregate native child-wall including initial failures/retries: **353.970s**
(about5min54s). The aggregate is process execution time, not paused wall time or
provisioning/documentation time. There were no GUI/dynamics steps, API calls,
campaigns, complete Case2 replay, historical resume or recovery.

The N01 three failures remain failures and were not excluded after execution.
The old cylinder-shape assertion was excluded before selection because the
current loader explicitly uses CAD meshes; that excluded test was not executed
or rewritten. N08 is additional characterization, not a replacement PASS label
for the old failed nodes. Detailed outcomes/durations are in N01...N09 receipts.

## 2. Environments and versions

Main native runtime: Python3.10.20, PyBullet3.2.5 / API202010061, NumPy2.2.6,
SciPy1.15.3 and pytest9.1.1. Separate native CAD process: Python3.11.16,
CadQuery2.8.0, OCP7.9.3.1 and NumPy2.4.6. Actual CAD imports/kernel operations
were executed, supplementing the earlier metadata-only qualification.

The existing qualified Windows x86_64 Conda environments were used without
installation, upgrades or global changes. Full versions are in environment.json;
Phase4A/B package/build records remain the reference. No new clean environment,
Linux/macOS or hardware controller was qualified.

## 3. Resources and fixtures

All native runs used independent no-hardlink local clones of library baseline
9037dc0, with explicit qualification overlays recorded by SHA256. The resolver
provisioned only the122 registered resources:114 local imported asset/input paths
plus the two Fanuc originals were copied as needed. No experiment tree, original
cache, checkpoint or manifest was moved/overwritten. Asset rights remain pending;
no model or CAD binary was committed or published.

Inputs included UR5e/Hand-E URDF/meshes, preserved Fanuc CRX-10iA/L URDF and
visual.zip, unchanged collision proxy and vacuum-v2 tool/frame JSON, Case2
V2.1.1 STL/STEP and validation manifests, the nominal cycle candidate, and the
frozen GA seed7/budget100 best Kitting record. The budget100 label describes the
saved source run; no optimizer or100-evaluation campaign was invoked here.

The nominal candidate from existing make_candidate() supplied deterministic
scene/waypoint fixtures. The saved best candidate supplied the single end-to-end
Kitting evaluator comparison. Both identities and source data are preserved.

## 4. Case Study I results and reference comparison

UR5e and Hand-E load natively. The measured TCP link is robotiq_hande_end;
Hand-E uses the unchanged two finger indices. All27 nominal6D waypoints have
analytical IK within existing limits and a native collision-free endpoint branch
under the existing policy. This endpoint result alone is not a connected path.

The fixed saved best layout additionally completed the actual three-component
sequence through the unchanged evaluator. Results exactly equal the saved JSON:

| Quantity | Current = frozen reference |
|---|---:|
| Modelled cycle time | 28.449804744423595s |
| Workcell area | 0.37958308457696843m2 |
| Objective J | 0.10744694361912022 |
| T_hat | 0.3074852899161616 |
| A_hat | -0.09259140267792114 |

The negative A_hat remains valid under the unchanged empirical normalization;
no clamp or hidden penalty was introduced. The entire returned evaluation object
is deeply equal, including waypoint/segment results, task times, bbox and
manipulability diagnostics?not merely two PASS flags. Full raw output remains in
ignored dedicated evidence; case1_reference_comparison.json records comparisons.

This is numerical reproduction of one saved evaluation, not of its GA campaign,
optimizer trajectory, population statistics or hardware timing. The original
producing revision cannot be proven from that JSON alone. The elapsed native
process212.563s is computation time, distinct from the28.4498s modelled cycle.

### Historical scene-test incompatibilities

Three existing assertions expect station_A/B/C as physical bodies and nine bodies
in total. The authoritative scene already defined those as logical frames and
loaded six bodies before these migrations. The scene builder, loader and those
tests are byte-identical to cb01614; this is not a Phase4A/B geometry regression.
The precise earlier origin of the incompatible assertions was not reconstructed.

N08 independently verified the actual object set, body count and exact object
position readback against the unchanged scene definition. Adding station bodies
or weakening old assertions to force PASS would have been inappropriate; neither
was done. This discrepancy must remain visible for later explicit test-contract
maintenance and thesis/reference review.

## 5. Case Study II and native CAD results

The existing smoke checks ran with explicit resource paths from a different CWD.
Both UR5e P3 endpoint probes and both Fanuc P1 probes found collision-free
solutions; FK-valid solution counts were8,4,1,1. Existing joint-limit, mapping,
passive-robot, FK and cleanup assertions passed. Temporary derivatives were
removed and all Bullet clients disconnected. The Fanuc retains J1...J6 and the
unchanged vacuum-v2 tool/source identities. Its collision model remains the
research proxy, not manufacturer-certified collision geometry.

P1 STEP import reports volume55001.2494446402mm3, exactly the manifest value.
The unchanged Boolean primitive produced that positive self-common volume and
exact zero for a rigidly separated copy, with valid commons in both orders.
No new fuzzy override, volume threshold or geometric allowance was introduced.
Actual kernel metadata is retained in cad_primitives_native.json. These fixtures
are not a universal proof for every concave/near-contact CAD configuration.

The real CAD worker launched in the separate environment, returned readiness
with the expected manifest/STEP hashes, processed JSON IPC, repeated the nominal
P1/P0 request with the same zero volume, and returned an explicit unresolved
error for identical part IDs. It then closed normally. Worker guard receipts
confirm the CAD process used Python3.11.16. P0/P1 native STEP operations were
exercised; hashes for all eight STEP exports were checked, but all remaining
solids/configurations were not exhaustively tested.

The fresh persistent initial state was applied and queried for both robots;
readback/inventory remained consistent and both checks reported pass. No task
was executed in N07 and no installation count or makespan was certified.

### Bounded P1 operation attempt

N09 additionally attempted ONLY the first native installation using the nominal
current candidate, domain checks, unchanged timing profile and CycleBudget
defaults. It stopped with path_search_exhausted / task_max_wall_time_s before
any commit:626 queries,28 segments,26 IK trials and zero CAD requests. Internal
task/candidate wall budgets remained30s/240s; the cooperative clock, including
cleanup, reported about32.4s and the external job35.969s.

These are the current API defaults, not a historical campaign budget or a
protocol-compliant campaign reproduction. No campaign budget was rewritten.

The technical test passed its state/cleanup invariants; **P1 installation did not
complete and remains unqualified**. M/A/J are null. No budget was increased or
rerun to obtain a favorable outcome. Search exhaustion is not geometric
impossibility, a regression proof or a completed task boundary. The smoke and
this attempt use distinct documented layouts; smoke success does not establish
this candidate's connecting path. No new historical checkpoint or independently
replayable trajectory is claimed. See P1_OPERATION_SCOPE.md.

## 6. Isolation, effects and instrumentation corrections

Original thesis, active checkout and Downloads were denied in guarded test
processes, including the CAD child via clone-only sitecustomize. The native
worker's own PYTHONPATH therefore did not bypass the guard. GUI connections,
dynamics steps, providers and unapproved children were prohibited; only the
configured CAD interpreter/scripts could spawn. No environment was installed or
modified. Case1's current root-CWD requirement was explicit in the plan; arbitrary
Case1 CWD portability is NOT claimed. Case2/worker/primitive checks ran from a
different CWD using resource-derived paths.

Python auditing is not an OS sandbox for every native C++ open. Explicit native
paths, validated URDF mesh closure/resources and pre/post hashes supplement it.
Each guarded attempt checked505 unique protected paths (511 manifest entries
include six path-spelling duplicates), with zero drift. The original480 imported
paths and all existing framework/test files were also read-only verified.

Instrumentation issues were corrected without touching the framework:

1. Initial platform metadata supplied six constructor arguments where the Python
   namedtuple expects five. Pytest jobs stopped before tests; a standalone CAD
   primitive ran without the intended guard because Python ignores ordinary
   sitecustomize exceptions. That whole initial attempt is retained but excluded
   from strict isolation qualification. It was repeated with working guards.
2. Startup now fails closed with exit78 on guard initialization failure, and actual
   host facts avoid Windows metadata subprocesses inside guarded tests.
3. Windows Popen audit arguments are a command string and may have executable=None.
   The guard now parses that representation and still permits only exact CAD
   interpreter/script combinations. N05 was rerun successfully.
4. A new N07 test initially read within_limits from the outer response rather
   than its snapshot envelope. Its test adapter was corrected; original tests and
   backend code were not changed or relaxed.

Native pytest startup also attempts urllib3's local IPv6 bind capability probe.
It was blocked and logged; retry stack traces identify _has_ipv6. This is not a
VLM request. Thus native guard event lists are not empty: they contain that
blocked probe and the explicitly allowed CAD launch. There were no successful
forbidden source/input writes, provider requests or external connections.

All failures, exact code overlays, raw JSON/log/XML, controller receipts and
checksums are preserved under outputs/phase4c1/evidence, with a final manifest.
Raw machine paths remain ignored; shareable reports use aliases. No previous
attempt was rewritten into PASS. No forced timeout was needed or tested.

## 7. Offline regression after qualification tooling corrections

The selected offline sets were rerun in an isolated clone from a different CWD,
with original/active/Downloads denied:

- 440 passed,2 skipped,3 subtests passed (186.72s);
- all46 Phase4A tests passed (2.47s);
- all20 Phase4B tests passed (3.20s).

Offline guards recorded zero events. The two existing skips are unchanged
(subprocess isolation and unqualified historical P2 checkpoint/STEP closure).
Original assertions and selectors were not modified. Per-test durations/reasons
are in regression_summary.json and the associated receipts. The subsequent N09
addition changed only qualification tests/controller; library9037dc0 remained
identical. No native/library correction required rebaselining scientific results.

## 8. Qualified properties and explicit limits

Qualified: selected native UR5e/Hand-E/Fanuc loading and mappings; actual Kitting
mesh scene/current physical object contract; nominal27-waypoint IK/endpoints;
one complete saved Kitting evaluation with exact output comparison; dual-robot
smoke/FK/limits/collision queries; selected native STEP/Boolean properties; actual
CAD startup/IPC/error/close; initial persistent state apply/readback; bounded P1
search/stop behavior without inventory advancement; resource use in these scopes.

Not qualified: successful P1 assembly, other complete assembly operations, seven
installations/parking/handoff/full-cycle replay, all CAD pair/pose combinations,
near-contact kernel completeness, dynamics/hardware, network/API/provider use,
checkpoint persistence/recovery, cross-platform or clean-install/wheel portability,
future VLM-output equivalence, research campaign reproduction or all-CWD Case1.
Native data from one fixed layout is not a new independent research replication.
The definitive thesis remains the scientific reference; manuscript conformance
was not re-audited or corrected through methodology changes.

## 9. Changes, commits and integrity

No src/, scripts/, existing tests, environment or resource manifest changed from
9037dc0. New files are qualification tools/tests/plans/evidence; README gains a
report link. No assets, original results, historical caches/checkpoints/manifests
were overwritten. There was no push, remote, campaign, API, recovery or resume.

Local commits:

- bab232b: bounded native simulation/CAD controller, guards, tests and plan;
- b87fb39: single native P1 diagnostic with unchanged scientific budgets;
- a final documentation-only commit records final receipts/report and Phase4C.2
  proposal (identify it with git log and the conversation delivery).

The initial467 tracked baseline files were verified unchanged before the report
link; original480 input/source paths remain unchanged. The final README link is
an intentional documentation-only addition, not a scientific change. Asset
redistribution rights and independent backup/recovery-key matters remain outside
this qualification. No full framework reproducibility claim is made.

## 10. Phase 4C.2 proposal

PHASE4C2_PLAN.md gives the proposed contract inventory, serializer identities,
atomic/journal failure matrix, mock intent/receipt classification, explicit test
families, bounded native INITIAL-STATE roundtrip, incremental commits, rollback
and completion criteria. It proposes no historical migration or live recovery.
Use N07 as the initial native-state anchor; N09 is not a resumable task boundary.
Any larger P1 diagnostic requires separate approved scope/budget. No Phase4C.2
implementation or fault injection has started.
