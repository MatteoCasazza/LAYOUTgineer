# Phase 4A ? Resource management and portability

## 1. Outcome and resource architecture

Active project: LAYOUTgineer; baseline cb01614. The original thesis project is a
read-only historical reference. No methodology, objective, optimizer, budget,
benchmark condition, scientific assertion, result or checkpoint was changed.

`src/thesis/resources.py` implements a stdlib-only boundary separating logical
resource ID, physical location, reference SHA-256 and provenance. Supported roots:
configuration, robots, meshes, CAD, benchmarks, experimental inputs, outputs,
fixtures, external inputs and source. Precedence is explicit roots > category
environment > explicit JSON config > checkout-relative defaults. Relative JSON
paths are anchored to their configuration file, never to CWD. File overrides
are explicit. Missing/corrupt resources fail closed with ResourceError.

Input resolution is read-only. Only create_output explicitly creates a fresh
output directory, refusing existing paths. Traversal/root escapes are rejected.
No automatic search of a historical sibling or Downloads is implemented.

`src/thesis/portable.py` exposes new opt-in bindings to existing explicit source
parameters of the Case2 cycle/single-task constructors and CAD interpreter.
Its robot_config copy changes only the verified URDF location and verifies all
20 embedded mesh references. It does not enter a scene or start a CAD worker.

These boundaries do NOT automatically retarget every historical consumer.
Direct historical callers retain their old defaults and identity checks. This
is explicitly not a claim that arbitrary relocated campaigns or a wheel work.

## 2. Problems identified and resolved

- Resource/configuration lookup lacked a common explicit contract: implemented
  configurable roots, logical manifest IDs, receipts and exact hash validation.
- Local-only assets lacked a portable availability check: all 122 registered
  resources validated; missing/corrupt cases have targeted tests and CLI errors.
- New offline runner depended on relative pytest selectors: selectors now use
  absolute test files and an explicit rootdir, preserving original nodeids.
- Longer clone paths exceeded Windows CreateProcess command-line limits before
  tests started: unchanged ordered selectors now travel through a pytest @file.
- Default Git checkout EOL conversion altered 136 imported tracked files in the
  first clone, including two manifest-registered JSON configurations: transport
  attributes now preserve raw bytes. No scientific hash was weakened/replaced.
- The installed interpreter adds historical thesis/src to sys.path at startup:
  the child guard removes forbidden import paths without modifying Conda/.pth.
- The historical environment.yaml is not the measured Windows environment:
  separate exact observed version/build constraints and comparison are recorded.

The first new resource test attempt had 26 PASS/one failure due to an erroneous
new fixture assumption about config/. The fixture was corrected; no historical
assertion was changed. Clone preflight and launch failures remain preserved.

## 3. Files, callers and scope of changes

| Files | Responsibility / callers |
|---|---|
| `src/thesis/resources.py` | New resource users and validation CLI; stdlib only. |
| `src/thesis/portable.py` | Opt-in RobotConfig, Fanuc source and CAD interpreter preparation; legacy APIs unchanged. |
| `config/resources.manifest.json` | 122 exact input identities and provenance references. |
| `config/resources.example.json`, `.gitignore` | Explicit machine-local configuration; local config/external assets ignored. |
| `.gitattributes` | Byte-preserving checkout rules; original historical file remains unchanged. |
| `tools/run_offline_baseline.py` | Fixed baseline/resource selectors, fresh outputs, arbitrary CWD and argument files. |
| `tools/offline_baseline_guard.py` | Multiple forbidden trees, child import-path isolation and retained offline/native barriers. |
| Three `tests/migration/test_{resources,portable_bindings,portability_runner}.py` files | New real-filesystem/real-byte and constructor contract tests. |
| `requirements/`, `docs/portability/` | Environment constraints, inventory, source locators, regression receipts and this report. |
| `README.md` | English resource/environment setup links. |

`IMPLEMENTATION_GROUPS.md` documents implementation groups, dependencies and test
gates. The static dependency audit records 4,834 line findings against cb01614;
raw machine paths are omitted. Its executable candidates are not all reachable
runtime dependencies. `RESOURCE_AUDIT.md` provides the manually reviewed consumer
map and distinguishes real home/CWD/import dependencies from historical records,
comments, URLs and synthetic negative-test paths.

## 4. Software environment

The qualified main runtime remains Python 3.10.20, NumPy 2.2.6, SciPy 1.15.3,
PyBullet 3.2.5, google-genai 1.74.0, Pydantic 2.13.3 and pytest 9.1.1. Visualization
versions and responsibility groups are in environment_specification.json.

A separate CAD runtime was recorded as Python 3.11.16, CadQuery 2.8.0 and Conda
ocp 7.9.3.1. Metadata is not native execution qualification. The original YAML
has older/different pins, including Python 3.10.16 and PyBullet 3.2.7; it remains
unchanged and is not presented as the current lock.

53 main Python distributions and 37 main Conda records are recorded, together
with separate main/CAD Conda version/build specifications and grouped requirements.
No install, upgrade, global configuration change or fresh environment solve was
performed. These are reproducibility specifications/constraints, not proof of a
portable native lock, wheel installation or cross-platform execution.

## 5. External resources and necessary conditions

The manifest has 35 benchmark resources, 32 CAD files, 40 robot/model files,
five JSON configurations, one tracked test fixture, seven experimental inputs
under results/ and two preserved external Fanuc originals. Case groups are
conservative inventories, not exact minimal closures for every historical runner.

A clean clone initially verifies six registered tracked resources and reports
116 unavailable resources. Provisioning only the 114 local-only imported paths
and two Fanuc originals copies 114,572,269 bytes and verifies all 122 resources.
No experiment tree was copied wholesale. Reference hashes come from preserved
Phase3A import provenance and the independently verified Fanuc supplement.

Licenses/redistribution rights remain unqualified for the local assets. They
remain ignored and were not committed or published. Keep URDF-relative mesh
structure intact. A separately configured meshes root does not rewrite URDFs.
CAD interpreter existence alone does not qualify its native environment.

An explicit `config/resources.local.json` was prepared in the active checkout
and is ignored by Git. It references already available Fanuc inputs and the CAD
interpreter; all 122 hashes and interpreter existence were checked. Its machine
paths are not included in shareable reports or commits. No global env was changed.

## 6. Regression results

Final measured qualification:

| Check | Result |
|---|---|
| Final full baseline, different CWD, historical/active roots forbidden | 440 passed, 2 skipped, 3 subtests passed in 159.84s (0:02:39) |
| New features in isolated copy, historical/active/Downloads roots forbidden | 46 passed in 1.87s |
| Final audit events | Zero; one interpreter-added forbidden import path removed |
| Available registered resources | 122 exact hashes verified |


See `regression_summary.json` and per-test JSON receipts for final measured
counts, durations, skipped reasons and exact guard outcomes. Qualified selectors
remain the same 193 from Phase3A; the entire historical suite was not run.

The active pre-change baseline was 440 passed, 2 skipped, 3 subtests passed
(162.32s). The active checkout with different CWD also passed 440/2/3 (150.62s).
An initial clone run with historical/active roots forbidden passed 440/2/3
(175.91s). Those earlier guarded runs recorded one blocked os.listdir caused by
the interpreter-added historical import path; it was not a successful source read.
Final runs additionally remove that path in the child before collection.

The stricter diagnostic forbidding Downloads as well produced 429 passed,
5 failed, 6 setup errors, 2 skipped and 3 subtests passed. The eleven affected
tests read the unchanged Fanuc RCP/hash-chain input from Downloads. This failed
attempt remains evidence of the limit and is not relabeled PASS. New resource
features pass independently with Downloads forbidden.

The two baseline skips are unchanged: a test needing a separate Python process
and a historical P2 checkpoint/STEP closure not yet qualified. Fake constructor
checks establish argument forwarding, not physical/CAD behavior.

## 7. Portability actually demonstrated

- Invocation and qualified offline tests from a CWD different from the checkout.
- Independent no-hardlink Git clone with exact imported scientific source bytes.
- Clear failure for missing resources in the clean clone, then hash-qualified
  bounded local provisioning.
- Full offline baseline with historical thesis and active checkout reads denied
  in the isolated copy; no successful fallback to either source tree.
- New resource/binding/runner tests also work with Downloads denied.
- Robot URDF/mesh tree relocation and corruption detection using real bytes.
- Explicit input preparation without a username/Desktop/Conda-name dependency.

The final isolated copy consists of clone revision 6920818 plus a hash-verified
infrastructure-only guard overlay from 8adc2c9. Scientific sources stay unchanged;
`isolated_guard_overlay.json` records its exact identity. This is disclosed as an
isolated-copy qualification, not a clean clone of the later report-only commit.

The same Windows machine and existing qualified interpreter were used. No Linux,
macOS, fresh solver, installed wheel, hardware, native physics/CAD or complete
replay equivalence was demonstrated. Historical RCP still requires its original
external locations; full campaign portability has not been achieved.

## 8. Local commits

Implementation commits:

1. `ead1018` ? central explicit resource management and hash inventory.
2. `8e704d2` ? explicit runtime bindings and environment specifications.
3. `962bac8` ? arbitrary-CWD offline execution and configuration qualification.
4. `f30b2e8` ? Git checkout byte fidelity for frozen source/configuration inputs.
5. `6920818` ? Windows argument-file invocation with unchanged selectors.
6. `8adc2c9` ? isolation of interpreter-added historical import paths.

A subsequent documentation-only commit records final results and evidence;
its hash is available through git log. No remote/push was performed. Staging
was selective throughout; git add . was never used.

## 9. Integrity, residual risks and scientific boundaries

All 480 original imported paths still match Phase3A hashes in the historical
thesis project. In the active repository, 479 remain byte-identical; only the
imported infrastructure .gitattributes was intentionally extended. All 365
tracked imported scientific/input files checked in the clone match references.
No original source/result/checkpoint/manifest was moved or rewritten.

The resource manager is adopted only at explicit new boundaries. Historical
scene loaders, RCP source identities, fingerprinting and nested CAD worker
construction remain incomplete integration work. In particular, changing Fanuc
RCP paths can change provenance included in the profile/hash. The user explicitly
confirmed leaving that branch unchanged in Phase4A and proposing versioned
integration in Phase4B. No replacement profile or checkpoint compatibility claim
was introduced autonomously.

Other limits: local assets/inputs are not shipped; reference input sets are not
a universal campaign closure; output freshness does not replace protocol-specific
locks/recovery; source/asset checksums establish identity, not CAD validity or
scientific equivalence. Definitive thesis conformance was not re-audited. No
apparent discrepancy was resolved by changing methodology/results. The separate
Phase3A backup recovery-key independence risk is not resolved by these commits.

## 10. Proposed Phase 4B

1. Freeze this resource contract and the new offline receipts as migration gates.
2. Design a versioned resource context for the historical RCP/Fanuc hash chain,
   separating canonical logical provenance from physical location. Preserve
   historical code and checkpoint rejection rules; obtain approval for any new
   prompt/profile identity before scientific use.
3. Add explicit robot/resource parameters to new versioned scene-loading and
   nested CAD boundaries. Characterize argument/byte identity offline first;
   qualify physics separately only within an explicitly authorized test scope.
4. Extract operational dependencies from diagnostic scripts under source-identity
   regression gates, keeping old entry points available for historical evidence.
5. Qualify fixture packaging and a fresh separate environment; only then propose
   installable packaging and broader platform tests. Namespace stays thesis until
   a separate approved migration step.

No experiment, API request, V5 recovery, expensive simulation/CAD or full replay
was run during Phase4A. The original thesis repository and environment were not
modified, and no asset was published.
