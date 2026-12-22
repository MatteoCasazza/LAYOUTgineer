# Phase 4B ? Simulation architecture and operational helper extraction

Reference baseline: `3fd67fb`. Qualified implementation: `92d9783`. The original
thesis project is a read-only historical reference. No result, checkpoint,
manifest, asset, mathematical objective, optimizer, planner, tolerance, grasp,
transform, benchmark condition or original test assertion was modified.

## 1. Architecture before and after

Before: Case2 backends privately loaded operational code from diagnostic scripts;
HOME loading/contact queries, exact release, P1 terminal contact and STEP workers
were intertwined with diagnostic reporting and historical replay utilities.
The offline Fanuc profile and runner hash chain used Downloads independently.

After:

```mermaid
flowchart TD
  B[Existing Case2 backends] --> L[simulation.loading: private modules]
  L --> H[case2.home: HOME and contact queries]
  H --> R[case2.robot_loading: verified UR5e binding]
  L --> E[case2.release and release_contact]
  L --> F[case2.p1_fallback and p3_fallback]
  F --> C[case2.cad_reference and cad_primitives]
  B --> W[case2.cad_worker: STEP provenance and IPC]
  W --> C
  B --> S[simulation.resources]
  S --> M[Phase4A ResourceManager]
  P[RCPResourceContext] --> M
  D[Diagnostic compatibility wrappers] --> H
  D --> E
  D --> F
  D --> W
```

Scene definitions/static PyBullet adapters and evaluator orchestration remain in
existing benchmark modules. Case1 is not merged into Case2. Case2 reuses the
existing shared UR5e loading function through an explicit binding; Case1 source
itself is unchanged. HOME query routines remain together to preserve the original
private-global contract; further separation is deferred until native qualification.

Thirteen simulation package modules were added. The new eager import graph has
no cycle (`simulation_import_graph.json`); this is not a claim that the entire
historical runner graph has no lazy dependencies.

## 2. Historical versus explicit RCP resource contract

The historical profile already serializes the Fanuc identity as
`external:fanuc_crx_10ia_l.urdf`, not as an absolute filename. Its SHA256 is computed
by the existing fingerprint function over sorted compact ASCII JSON with
allow_nan=False. Source hashes are themselves part of that serialized payload.

The original `case2_rcp_v1.py` remains byte-identical. Its default lookup remains
home/Downloads. The new RCPResourceContext validates the configured exact URDF and
runs the SAME trusted function code in a PRIVATE function namespace differing
only in FANUC. No shared module globals or scientific formulas are patched.

Before extraction, the legacy and relocated **entire profiles** were equal,
including SHA256 `0f4729bcd82021996f916deaf0fc11f852557e8e5ae643bb0a048cb303546b02`.
Relocation alone therefore does not change the RCP payload or its hash.

`LAYOUTGINEER_RCP_CONTRACT=legacy_v1` stays the default. Explicit
`fanuc_resources_v1` routes both actual profile callers (Fanuc context and the VLM
RCP block), simulation inputs and reused runner inventory functions through the
resource boundary. Configure the process **before importing** those consumers;
hot switching an already imported runtime is not qualified.

The historical runner hash maps were path-bound. Portable maps use logical
external IDs and an explicit resource-contract fingerprint. Seven reused
hashes() functions distinguish these references from files. This is not a
checkpoint alias layer and does not permit mixed/old manifests to resume.

A separate final legacy characterization allowed the historical external inputs
and proved that legacy and portable modes still produce equal complete profiles
for the SAME current source revision. It is not the final isolated baseline;
the latter forbids Downloads throughout.

## 3. Created, modified and extracted modules

The exact OLD PATH -> NEW PATH/symbol map is `extraction_map.json`, including raw
source and AST hashes verified against Git baseline 3fd67fb.

| Historical operational script | New owner |
|---|---|
| `diagnostics/preview_case2_dual_robot_cell.py` | `simulation/case2/home.py` |
| `diagnostics/case2_exact_goal_release.py` | `simulation/case2/release.py` |
| `diagnostics/check_case2_p1_release_contact.py` | `simulation/case2/release_contact.py` |
| `diagnostics/audit_case2_p3_p0_cad_segment.py` primitives | `simulation/case2/cad_primitives.py` |
| `diagnostics/case2_part_pair_cad_worker.py` | `simulation/case2/cad_worker.py` |
| `diagnostics/case2_p1_p0_cad_fallback.py` | `simulation/case2/p1_fallback.py` |
| `diagnostics/case2_p3_p0_cad_fallback.py` | `simulation/case2/p3_fallback.py` |

All old paths above remain diagnostic consumers/compatibility exports. Of 35
extracted functions/classes, 29 bodies have exactly identical ASTs. Six declared
exceptions are resource lookup or worker bootstrap/reference namespace plumbing;
all are listed explicitly rather than represented as identical algorithms.
Public signatures are preserved. No new collision/contact allowance is introduced.

Additional boundaries: `simulation/loading.py`, `simulation/resources.py`,
`case2/cad_reference.py`, `case2/robot_loading.py`, and
`proposers/rcp_resources.py`. `changed_files.json` lists implementation edits.
The two new test files and report/evidence files are also recorded in Git.

## 4. Inverse dependencies removed and retained compatibility

Cycle v2, single-task batch, general-cycle and timed adapters now name library
helpers instead of executing diagnostic implementations. Endpoint HOME helpers
also load a private library instance. The old _private entry point delegates to
a shared loader that preserves backend-local namespaces. An explicit test proves
that changing one instance's base_poses affects its own loader globals and cannot
change another instance or the public module. Simple imported-singleton aliases
would have violated this contract and were not used.

The operational library does not run diagnostic scripts to obtain Boolean or
release logic. The historical P1/P3 CAD wrappers remain subprocess CLI launch
boundaries. Their workers now obtain primitive functions and immutable sweep
references from library modules. Historical sweep/report data are still required
for those specific fallbacks; they were not reconstructed or relabeled.

Some old path strings remain intentionally: compatibility routing, source hashes
in reports/checkpoints, and frozen trajectory proof locators. A static path hit
is not necessarily an executable inverse dependency. The single-task evaluator's
old P3 helper locator resolves through the compatibility route into the library.
The preview base_poses literal remains as a compatibility bridge for old AST
readers; current capability-frame extraction reads the identical library literal.

## 5. Source, asset, profile and checkpoint compatibility

All 122 registered resource content hashes still match. The legacy RCP source,
URDFs, meshes, tools, frame specifications and joint/transform parameters remain
unchanged. All 54 existing test files and the 193 recorded selectors match the
Phase4A baseline byte-for-byte. The new source inventories include simulation
modules and the unchanged shared loader used by Case2.

After extraction, current profile SHA256 is
`8e5403469746d4b6e01d1ed7fece58a2e4463fe96b1d48593658090bafa531cb`.
Sixteen source-provenance entries changed; each old/new value is recorded in
`profile_identity_after_extraction.json`. The scientific payload excluding ONLY
input_sha256 remains exactly equal, with fingerprint
`8e6db5325b6dfa9d6c5576c25bf94685faa15bdfae3f5dd9fba0e3c9bbee39ae`.
That comparison includes the model, transforms, joint limits, home positions,
local frames, reachability parameters, text and profile version.

Source metadata is serialized in the prompt profile: changing it changes prompt
bytes even when scientific fields are identical. These current identities must
not be substituted into historical results or used to claim identical future
VLM outputs. The resource mode is explicit; future campaigns need their own
qualified manifest, and none was launched here.

Strict historical checkpoint/manifests are NOT declared compatible with the new
runtime. Current source inventories necessarily differ. No validator was relaxed,
no historical hash was silently regenerated, no persisted checkpoint was edited,
and no resume/recovery was run. Existing cycle runtime path keys remain path-bound;
this is not a general checkpoint-format portability migration. The original
project, baseline Git revisions and preserved archives retain historical code.

## 6. Isolation and reproducibility qualification

Final independent local clone: revision 92d9783, no hardlinks and no remotes.
384 tracked source/script/test paths match active bytes. Provisioning only the
116 local asset/input files copied 114,572,269 bytes and verified 122 resources.
There was no wholesale experiment-tree copy or asset publication.

All final test processes ran from C:/Windows/Temp, with Python-audit reads and
listings denied for the original thesis, active checkout and Downloads. The
interpreter-added historical sys.path entry was removed in each child. Final
runs recorded zero guard events. This is a qualified child-process audit boundary,
not an OS ACL revocation or a fresh-machine installation claim.

The same qualified Windows/Conda environment from Phase4A was used. No dependency
installation/update or global environment change occurred. Machine-specific
resource config is ignored by Git and kept out of shareable evidence.

## 7. Tests, failures and skips

| Final isolated selection | Result |
|---|---|
| Original 193 selectors | 440 passed, 2 skipped, 3 subtests passed; 153.33s |
| All Phase4A portability tests | 46 passed; 1.66s |
| New RCP/helper/resource tests | 20 passed; 2.04s |

All eleven prior Downloads failures now pass under the final explicit portable
contract. None was removed, skipped or given weaker assertions. The two original
skips are unchanged: subprocess-required isolation and historical P2 checkpoint/
STEP fixture closure. Per-test outcomes, durations, reasons and exact guard data
are committed beside `regression_summary.json`.

Intermediate failures remain evidence. The first RCP group exposed legacy hash
consumers treating logical external IDs as physical filenames (57 setup errors;
20 other tests passed). Their inventory dispatch was fixed. An UTF-8/BOM scanning
error caused an unintended empty-selector collection attempt, which ended with
collection errors and zero test-call reports. The local harness now refuses empty
selectors. No experiment/provider/physics was executed. Preliminary checks are
not substituted for final qualification. Additional targeted release/CAD checks
passed 64 tests with 2 explicitly unqualified native/historical checks skipped.

New tests cover actual URDF relocation/corruption, profile equality, legacy default
and source preservation, private namespace isolation, contact threshold boundaries,
null query distances, two-order Boolean dispatch, CAD input hashes and load kwargs.
Fakes qualify dispatch/contracts, not native geometry or physical cycle behavior.

## 8. Local commits

- `d8746e3`: explicit Fanuc resources and reusable logical inventory references.
- `3b9851b`: Case2 operational extraction, compatibility wrappers and provenance.
- `92d9783`: complete RCP caller, UR5e loading and timed/native input boundaries.
- A final documentation-only commit records this report and final evidence; its
  identity is available in git log and the conversation delivery.

All staging was selective. No push, remote publication, merge, checkout/reset of
the original project, campaign or API request was performed.

## 9. Residual limitations and integrity

480 original imported paths were read-only verified against Phase3A references;
all match. The original thesis project was not modified. No evaluator/optimizer/
kinematics source under their dedicated packages changed. Scene geometry, null
semantics, candidate generation and feasibility rules were not revised.

Native Bullet loading, CAD worker/kernel/IPC execution, wall-budget behavior,
complete-cycle replay, hardware and cross-platform portability were not qualified.
Resource validation and new imports may change startup cost; offline PASS does
not establish performance or wall-budget outcome equivalence. Native CAD assets
currently retain the qualified checkout layout; arbitrary external CAD-root
relocation through the old identity maps is not generally supported.

Legacy/default mode intentionally retains historical paths; select the portable
contract before import for new development. Historical P1/P3 fallbacks still need
their pinned sweep reports. Those data are not included in the minimal offline
closure. Local asset redistribution rights and clean environment/packaging remain
unqualified. The separate Phase3A recovery-key independence risk is not resolved.

The definitive thesis remains the scientific reference. Manuscript conformance
was not re-audited and no apparent discrepancy was resolved through methodology
or result edits.

## 10. Proposed Phase 4C

1. Freeze these contracts and source/asset identities as regression gates.
2. With explicit bounded execution authorization, qualify native robot loading
   from different CWDs, selected FK/contact witnesses and worker startup/IPC.
3. Qualify existing two-order CAD primitives on known zero/positive/unresolved
   witnesses without adding fuzzy tolerances or changing geometry. Measure setup
   costs before using wall-limited campaign comparisons.
4. Extend explicit CAD resource contexts and provenance receipts where needed;
   keep old path-bound checkpoint contracts frozen. No automatic resume migration.
5. After native anchors, separate HOME query/loading responsibilities further and
   extract the remaining operational runner dependencies. Then qualify a fresh
   isolated environment and packaging; retain namespace thesis until a separate
   approved migration step.

No new campaigns, V5 recovery, live VLM calls, expensive simulation/CAD or full
replay were run. No unqualified asset was committed or published.
