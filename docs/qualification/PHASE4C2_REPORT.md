# Phase 4C.2 - Persistence and checkpointing report

Starting revision: `77829ee`. Qualified implementation: `35e5ccc` (the final
report/audit commit adds documentation and a read-only audit tool only).
The definitive thesis remains the scientific reference. This is a technical
qualification, not a campaign, historical resume or research replication.

## 1. Architecture before and after

Previously reusable mechanisms lived inside optimizer checkpoint code, benchmark
checkpoint modules and operational scripts. Their similar-looking JSON writers
had different formats, ordering and interruption/retry semantics. Policy also
spans versioned protocol controllers, immutable seals, compact retention and
journal reconciliation; it cannot safely become one generic recovery manager.

The new subsystem extracts mechanisms only:

```text
src/thesis/persistence/
    __init__.py
    serialization.py
    integrity.py
    atomic_io.py
    checkpoints/
        __init__.py
        objects_v2.py
```

Existing owners retain checkpoint validation, manifests, experiment accounting,
source identities, intent/receipt classification, action/state capture and restore,
RNG acceptance policy, budget semantics and campaign recovery. Compatibility
wrappers retain the old imports and signatures. No empty manifest/tracking/recovery
framework was added. Those responsibilities remain versioned until a demonstrated
safe extraction is justified.

[Architecture and lifecycle](PHASE4C2_ARCHITECTURE.md) documents the writer graph,
semantic inventory, write-order table and failure-state decisions.
[Formats and recovery reference](PHASE4C2_FORMATS.md) documents schemas, results,
checkpoint fields, journal behavior, compatibility and known limitations.

## 2. Extracted modules and responsibilities

| Module | Responsibility | Explicit boundary |
|---|---|---|
| `persistence/serialization.py` | exact sorted compact finite-only UTF-8 codec; Python Random getstate/setstate JSON codec | no float rounding, new schema, pickle, algorithm policy or cross-Python guarantee |
| `persistence/integrity.py` | existing 1 MiB streamed SHA-256 file digest | content integrity, not authentication or proof of experiment execution |
| `persistence/atomic_io.py` | binary atomic publication; separate Case1 and Case2-v1 text writers; bounded Windows JSON/status replace/read retries | distinct byte/parent/serialization/retry contracts retained |
| `persistence/checkpoints/objects_v2.py` | Case2-v2 object paths, digest/length verification and immutable hard-link publication | not WF20 seals/retention, no pruning, no replacement of published evidence |

Only six existing production files changed: Random checkpoint codec wrappers;
Case2 v1/v2 checkpoint helpers and current source closure; journal IO wrappers;
pilot current source closure; Case1 runner snapshot wrapper. Existing optimizer
search loops, evaluator implementations, scientific objective/domain/decoder,
protocols, planner tolerances and native budgets are unchanged.

## 3. OLD PATH -> NEW PATH

Paths are relative to the active LAYOUTgineer root; old symbols remain wrappers.

| Old owner / symbol | New owner / symbol |
|---|---|
| `src/thesis/optimization/random_checkpoint.py::encode_rng`, `restore_rng` | `src/thesis/persistence/serialization.py::encode_rng`, `restore_rng` |
| `src/thesis/benchmarks/case2_cycle_checkpoint_v2.py::_encode` | `src/thesis/persistence/serialization.py::canonical_json_bytes` |
| `scripts/case2/journal_windows_v2.py::encode` | same canonical JSON codec |
| `case2_cycle_checkpoint_v2.py::file_sha` | `persistence/integrity.py::file_sha256` |
| `case2_cycle_checkpoint_v2.py::_atomic` | `persistence/atomic_io.py::atomic_bytes` |
| `journal_windows_v2.py::atomic_json`, `read_status` | `persistence/atomic_io.py::atomic_json_windows_v2`, `read_json_windows_v2` |
| `scripts/industrial_kitting/run_industrial_kitting_experiment.py::atomic_write_json` | `persistence/atomic_io.py::atomic_result_json` |
| `src/thesis/benchmarks/case2_cycle_checkpoint.py::write` (IO portion) | `persistence/atomic_io.py::atomic_text_json_v1`; envelope/parent order stays at old owner |
| `case2_cycle_checkpoint_v2.py::_object_path`, `_verify`, `_put` | `persistence/checkpoints/objects_v2.py::object_path`, `verify`, `put` |

Non-production additions: three targeted test files, frozen stdlib-only function
fixture from Git `77829ee`, two new explicit offline runner suites, bounded owned
process-fault supervisor, read-only source audit, offline example and English docs.
No existing assertion or original offline selector was changed.

## 4. Historical contracts preserved

- Result/checkpoint schema/version, fields/nulls, JSON options and wire newline
  behavior are unchanged. Case1's historical NaN acceptance is explicitly retained;
  the stricter canonical codec is not substituted into its snapshot writer.
- The Random codec preserves the internal state and Gaussian cache exactly;
  Python/configuration acceptance, pending candidates and budget/record validation
  stay in the original checkpoint owner.
- VLM batch/lineage, campaign reservation/accounting, sealed prefixes, provider
  retry and uncertain-dispatch rules remain in versioned owners.
- V1 envelope creation occurs after parent creation and before temporary JSON IO.
  V2 blobs precede manifest replacement; pending/caller context is updated only
  after publication. Existing callback/fault points and cleanup order remain.
- Object publication is hard-link create-if-absent, with existing/racing object
  verification; it is never converted into overwrite/replace semantics.
- Windows journal IO serializes/fsyncs once and retries only replace on Windows
  errors 5/32/33 using unchanged finite delays. Journal chain/lock/intent/status
  behavior stays in the unchanged Journal class.
- No historical checkpoint, manifest, result, cache, source snapshot or native
  evidence was rewritten, converted or opened for campaign recovery.

Evidence is byte/state comparison against frozen primitive definitions plus
fresh fixture roundtrips and existing qualified tests. This is not a blanket
claim of historical resume compatibility. Source identity remains strict.

## 5. Software identity changes

Extraction changes runtime source hashes. Case2 current checkpoint identity and
pilot source manifests now include every Python helper under
`src/thesis/persistence`. Absolute-path keys and strict equality are preserved;
the old explicit migration allowlist is unchanged. Current source identities are
therefore intentionally different from pre-phase identities. Nothing substitutes
new hashes into an old checkpoint or auto-accepts a relocated artifact.

Case1 Random's historical schema lacks full evaluator/source pinning; its validator
alone cannot certify scientific continuity. Several historical controller pin
closures remain protocol-specific and are not universally closed by this phase.
Format preservation and scientific/software identity are different properties.

The read-only source audit checks AST bodies against `77829ee`: only the declared
IO/codec/identity functions differ. The Journal class, checkpoint read/validate/
capture/restore/migrate and Random best/history/validation bodies are unchanged.
The IO-call inventory indexes 531 functions with source hashes and line numbers;
it is an index, not proof of dynamic closure. See `phase4c2/source_audit.json`.

## 6. Regression and native reference results

| Suite | Before extraction | Final isolated result | Final process wall |
|---|---:|---:|---:|
| Original offline baseline | 440 passed | 440 passed | 161.289 s |
| Phase 4A | 46 passed | 46 passed | 4.617 s |
| Phase 4B | 20 passed | 20 passed | 5.112 s |
| New Phase 4C.2 | not present | 62 passed | 4.559 s |

Final total: **568 main tests passed** (506 previous + 62 new), **2 skipped**,
**3 subtests passed**. All final guard event lists are empty. The 107-test
contract subset passed after both extraction groups; it is a subset of the
506 previous tests, not an additional independent 214 tests. Four real-process
fault checks and the native reference evaluation are reported separately.


Final execution uses an independent no-hardlink local clone of `35e5ccc`,
provisioned through the existing resolver/native qualification harness with only
the registered resources. All final offline suites run from `C:/Windows/Temp`,
with the active checkout, original thesis and Downloads forbidden. API/network,
actual physics and nested subprocess entry points are blocked for offline pytest.
The four process-fault fixtures use a separate constrained supervisor.

The isolated checkout retained all **522 protected source/input hashes**,
with zero drift after native and offline execution. Portable clone execution
uses the explicit `fanuc_resources_v1` contract; the registered 122-resource
manifest is unchanged. Evidence: [regression summary](phase4c2/regression_summary.json),
[per-test reports](phase4c2/regression_per_test.json), [isolation](phase4c2/isolation.json),
[process faults](phase4c2/process_faults.json), [native comparison](phase4c2/native_reference_comparison.json)
and [evidence hashes](phase4c2/evidence_manifest.json).

The two original skips remain: a subprocess-isolation test incompatible with the
blanket offline child guard, and a historical P2 checkpoint/STEP dependency closure
not qualified by the baseline. Three pytest subtests are additional to main test
counts. Three known native scene assertion failures from Phase4C.1 remain documented
as failures, not relabeled or rewritten: complete scene/object-ID assumptions,
nine-body count and station position. They are outside the approved offline set.
The earlier excluded cylinder assertion remains unqualified. The P1 N09 attempt
remains inconclusive (`path_search_exhausted/task_max_wall_time_s`), with no
installation commit and null M/A/J; it was not resumed or rerun.

The single saved Case1 evaluation was repeated natively with unchanged input and
parameters. It passed in **207.343 s**, within the existing 300 s external cap.
The ENTIRE evaluation dictionary equals the saved reference, including all 27
waypoint and 28 segment records, manipulability and bounding box; no differing key.
The unchanged fixture `results/industrial_kitting/final_v1_ga_seed7_budget100.json`
has SHA-256 `39f7d64d5bd1924bf9b5e444a78989d0c0ab787963668294b928b5df75546e54`.

| Metric | Identical reference/current value |
|---|---:|
| Cycle time T (s) | 28.449804744423595 |
| Area A (m2) | 0.37958308457696843 |
| Objective J | 0.10744694361912022 |
| T_hat | 0.3074852899161616 |
| A_hat | -0.09259140267792114 |

No clamp or methodology adjustment was introduced. This is one reference-layout
technical check, not an independent campaign replicate or a native persistence
roundtrip. Its JSON alone does not prove which historical source revision produced
it. Durable raw evidence is under `outputs/phase4c2/final_isolated`; the existing
native controller also recorded its fresh attempt under
`outputs/phase4c1/attempt_20261223T124132006009Z` without overwriting earlier attempts.

The existing main environment was used without installation/update: Python
3.10.20, pytest 9.1.1, NumPy 2.2.6, SciPy 1.15.3, PyBullet 3.2.5. The extracted
modules add only stdlib dependencies. The CAD environment was not modified and
no new CAD worker operation was needed for persistence qualification.

## 7. Fault tolerance and restoration evidence

| Tested property | Observed behavior / scope |
|---|---|
| Invalid canonical JSON, finite numbers/nulls/SE(3) | exact baseline bytes, no normalization; invalid NaN/Inf/non-JSON values rejected by the strict codec |
| RNG JSON roundtrip | exact state including Gaussian cache and subsequent uniform/integer/Gaussian streams for three seeds |
| IO open/partial write/flush/fsync/callback/replace failures | old complete manifest survives before replace; new complete manifest after a replace that succeeds before an injected exception; caught-exception temp cleanup retained |
| Windows sharing errors and exhaustion | same bounded retry sequence/callbacks/delays as baseline; fsync once, unrelated errors not retried; malformed JSON never retried |
| Real process termination after fsync / after replace | four baseline/current checks passed on local NTFS; old/new manifest respectively; one unpublished owned temp retained before replace, none after |
| Immutable object re-publication/race/corruption | equal refs/bytes and unchanged existing-object timestamp; valid race verifies, corrupt race fails without replacement |
| Missing object, wrong bytes/size/hash/path digest | explicit rejection, no repair or invented evidence |
| Incomplete/corrupt/schema/identity/cursor/budget manifest | rejection on fresh synthetic fixtures; existing tests reject before fake backend dispatch |
| Evidence published but manifest not replaced | prior boundary remains readable, pending payload/context unchanged; orphan evidence retained |
| Interrupted journal prepare/append/status/cleanup | repeated journal-only repair publishes one event/status and retains counts/verified state |
| Partial append with matching prepared intent | repaired to the exact intended row; no operation redispatch |
| Corrupt chain/status/intent and duplicate receipt line | rejected rather than deduplicated silently |
| New equal event / competing writer | new call appends a new sequence; second same-process writer fails the real Windows lock |
| Budget/cursor/record accounting | existing Random/VLM/Case2 mock regressions retain counts, RNG and skip completed work; fixture restoration spends no work |
| Offline example | synthetic pending checkpoint, exact RNG stream restoration, zero completed evaluations/budget 3, null M/A/J; existing output directory rejected |

All filesystem faults target NEW fixture directories. Mock-based resume tests do
not qualify physical/API recovery. Real process killing is not a power-loss test.
The example is `examples/offline_persistence.py`; guarded execution is included
in the 62 new tests. No real provider, campaign, V5 recovery or historical resume ran.

## 8. Local commits and preservation

- `44cfa2d`: primitive codecs/hash/atomic IO, compatibility wrappers/current source
  closure and characterization; 27 new + 107 existing contract tests passed.
- `bcd5579`: immutable Case2 object storage and distinct legacy text writers;
  60 new + 107 existing contract tests passed.
- `35e5ccc`: bounded real-process fault controller, offline example and explicit
  source-pin/restore tests; 62 new tests and four process-fault checks passed.
- The final documentation/audit commit records these reports, per-test receipts,
  integrity checks and Phase4D proposal. Identify its hash with `git log`; it is
  not part of the production/library delta qualified above.

All **480 original files** listed by the preservation manifests were read-only
SHA-256 checked against their recorded values: 480 matched. This verifies that
specific preservation set, not every file or backup of the entire original tree.
The registered inputs/assets and qualified clone sources showed no drift. No
asset is newly staged or redistributed. No environment, branch, remote or original
repository was changed; no push, merge, reset or namespace rename was performed.

## 9. Residual limitations

No power-loss/directory-fsync, remote filesystem, broad multi-process concurrency,
hardware, provider transport or exactly-once physics/API guarantee is established.
A real terminated writer can leave an orphan temp/blob; automatic cleanup was not
introduced. Existing corrupt/missing evidence fails closed rather than being
reconstructed. Historical weak validation/source-closure behavior is documented,
not silently tightened, widened or repaired.

This phase does not qualify native checkpoint serialization/close/reopen/apply,
a completed new Case2 operation boundary, seven-task replay or campaign continuity.
N07's earlier native state apply/read check and the mock persistence tests are
separate evidence. N09 partial state must not be used as a resumable boundary.
Legacy direct resource defaults and machine/path-bound historical identities stay
versioned; clone execution covers the explicit portable contract, not all callers,
clean installs, a distributable wheel or other operating systems.

No scientific or persistence-semantic correction was required. The implementation
is an extraction with explicit current software-identity changes, not approval of
checkpoint conversion or of future stricter validators.

## 10. Proposed Phase 4D

[PHASE4D_PLAN.md](PHASE4D_PLAN.md) proposes NEW-RUN lifecycle/orchestration adapters,
protocol-specific pending/unknown/sealed views, an independently reviewed opt-in
provenance envelope and a separately bounded native initial-state disk roundtrip.
It includes per-step tests, completion criteria, strict compatibility gates and
rollback through reviewed additive commits in the NEW repository.

Approval is needed for that next scope, the first controller to extract and any
new provenance/native-state gate. No further refactoring or native campaign is
started by this proposal. Historical recovery and V5 remain excluded.
