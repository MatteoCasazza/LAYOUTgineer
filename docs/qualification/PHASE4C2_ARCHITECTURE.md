# Persistence architecture and compatibility contracts

The starting point is commit `77829ee`, approved by the Phase 4C.2 request.
The older `PHASE4C2_PLAN.md` referred to library `9037dc0`; its proposal is not
proof of execution. This phase implements bounded offline extraction, not a
campaign migration. No historical checkpoint is opened for recovery or rewritten.

## Responsibilities before extraction

| Owner | Mechanism | Policy retained at the owner |
|---|---|---|
| `optimization/random_checkpoint.py` | JSON-compatible Random state | Python patch-version acceptance, record order, budget, pending candidate, best history |
| `optimization/vlm_checkpoint.py` | JSON state and callback commits | proposal-before-evaluation, lineage, generation/batch cursor, consumed evaluations; uncertain external calls are not exactly-once |
| `scripts/industrial_kitting/run_industrial_kitting_experiment.py` | indented result snapshot | wrapper/protocol/config validation and output choice |
| `benchmarks/case2_cycle_checkpoint.py` | text JSON envelope and payload fingerprint | state boundary, action prefix, inventory, clock, budget, source identity, state application |
| `benchmarks/case2_cycle_checkpoint_v2.py` | binary manifest, content-addressed operation blobs | evidence prefix/counts, action capture, lazy history, explicit migration allowlist |
| `scripts/case2/journal_windows_v2.py` | replace retries and hash-linked JSONL | writer lock, prepared journal intent, status publication, local journal repair |
| `scripts/case2/diagnostics/run_case2_nominal_cold_start.py` | older append/status writer and base Journal | legacy logging; not silently upgraded to the v2 transaction contract |
| `experiments/wf20_compact_schema_v1.py` and `_v2.py` | sealed immutable objects, storage guard | deliberately lossy exports, reserve accounting, pruning limits, non-resumable archived trajectories |
| `scripts/case2/ga_industrial_fast_v1.py` | immutable attempts/records, journal reconciliation | consumed vs sealed, persisted RNG, physical dispatch, censorship and operator review |
| `scripts/case2/pilot_v1.py`, `vlm_loop_v1.py`, `final_campaign_v1.py`, `final_campaign_v3.py` and versioned continuations | source/input manifests, provider intents/receipts, slot seals and result summaries | protocol-specific reservations, retry/unknown dispatch, raw draws and terminal outcomes |

Campaign implementations are not interchangeable. `vlm_loop_v1.api_accounting`
counts durable attempt/response files and reservations; its totals and null billed
cost are not the Random evaluation budget or the GA consumed/sealed pair.
`ga_industrial_fast_v1.recover` distinguishes saved physical results from uncertain
dispatch and requires explicit review; generic IO must not dispatch work for it.
The v2 compact schema reuses v1 primitives but carries its own storage semantics.

## Extracted mechanisms

`thesis.persistence.serialization` owns the existing sorted compact UTF-8 JSON
codec (default ASCII escaping, finite values only) and the existing Python Random
codec. This is Python's legacy JSON encoding, not an RFC 8785 implementation.
Null metrics, negative/unclamped scientific values and binary64 numbers retain
ordinary JSON behavior. No float rounding, pickle, new schema or normalization.

`thesis.persistence.integrity.file_sha256` retains the 1 MiB streamed file hash.
A content hash is neither authentication nor evidence of physical execution.

`thesis.persistence.atomic_io` initially owns separate byte publication and
Windows JSON/status IO. Old module names/signatures delegate through wrappers.
Module-level `os`, `tempfile` and `json` still denote the same stdlib modules;
existing fault-injection hooks remain exercised by the qualified old tests.

The extraction does not relocate evaluator, optimizer search loops, checkpoint
validators, schemas, campaign accounting, journals or recovery policy. Additional
subpackages are introduced only when an actual responsibility is extracted;
empty manifests/checkpoints/tracking/recovery frameworks provide no guarantee.

## Write contracts that must stay separate

| Caller | Bytes and failure order | Parent creation / replacement |
|---|---|---|
| Case1 snapshot | `json.dump(indent=2)`, insertion order, historical default `allow_nan=True`, text-mode newline conversion, no final newline | caller creates parent; dot-prefixed same-directory temp; fsync then single replace |
| Case2 v1 boundary | schema/payload/fingerprint envelope; compact insertion-order JSON, finite-only; text newline | parent before envelope; temp before dump; fsync then single replace |
| Case2 v2 boundary | sorted compact finite-only UTF-8 bytes; no newline | parent creation; fsync/close; callback; single replace |
| Windows v2 journal/status | sorted compact finite-only UTF-8 bytes plus LF; serialization before temp IO | no parent creation; serialize/write/fsync once, retry only replace on Windows errors 5/32/33 using unchanged finite delays |
| Case2 v2 objects | canonical bytes, SHA-256 name and byte size | fsync temp, hard-link create-if-absent; existing/racing object must verify; never replace it |

Do not infer strict-finite Case1 results from the newer serializer: the old writer
accepts NaN, and changing that acceptance is outside this extraction. Validators
remain responsible for valid checkpoint state. The old v1 boundary validator
also retains its existing comparisons; this phase does not silently tighten them.

No directory fsync, power-loss durability, cross-volume/network filesystem
atomicity, multi-file transaction, multiwriter support or physical exactly-once
claim follows from the file-level fsync/replace tests on local NTFS.

## Identity and historical compatibility

Data schemas are unchanged. Existing absolute-path identity keys are preserved.
Current Case2 checkpoint identities and the pilot source closure explicitly hash
all Python files under `src/thesis/persistence`; source changes therefore change
software identity. Parent campaign hash closures that delegate to the pilot
inherit those pins. Other historical pin implementations are not universally
closed; their general qualification remains out of scope.

No old identity is substituted, no new-file allowlist is inserted into the explicit
historical v1-to-v2 migration policy, and no archived manifest is regenerated.
Pre-phase/current source identities are different and strict reader rejection
remains intentional. Format compatibility is demonstrated on newly constructed
fixtures and baseline primitive definitions, not by resuming historical campaigns.
Case1's Random schema has Python version checks but not a full evaluator/source
pin; passing its validator alone cannot establish scientific identity.

The frozen characterization fixture contains only selected function definitions
from Git `77829ee`, file hashes and paths, with no executable runner or credentials.
Tests execute only those stdlib-only definitions in an explicit namespace; they
never import the historical controller or use an original checkpoint as a target.

## Incremental qualification

Group 1: 27 new byte/RNG/hash/fault tests passed; 107 existing qualified
persistence callers passed. Receipts: `outputs/phase4c2/group1_primitives` and
`outputs/phase4c2/group1_contracts`. Before extraction all 506 qualified offline
tests passed (440 original, 46 resources, 20 simulation; two skips, three subtests).

## Object storage extraction and lifecycle

`persistence.checkpoints.objects_v2` owns only the old Case2 v2 object path,
size/hash verification and hard-link create-if-absent publication. Its error
codes, lowercase digest names, symlink checks, race verification and temporary
cleanup are copied from the old helpers; old names remain wrappers. WF20's
immutable publisher stays separate: it seals a payload, appends LF and verifies
exact bytes of an existing named record, with additional path/retention policy.

The v1 checkpoint envelope is still constructed after parent creation and before
its temporary file; `atomic_text_json_v1` writes that envelope without sorting
wire keys. The Case1 runner delegates to `atomic_result_json`, which retains its
separate indented/default-NaN contract. Existing callers, validation and output
selection remain in the original modules.

Case2 v2 order is unchanged: capture pending action evidence -> publish immutable
blobs -> optional after-evidence fault point -> verify all refs -> write/fsync
manifest temp -> before-replace fault point -> replace manifest -> mutate caller
refs/pop pending/context. A failure before replacement cannot mark pending work
as durably committed in memory. An orphan blob is retained; there is no implicit
rollback, deletion or replacement of immutable evidence.

Journal v2 order remains: validate serializability -> writer lock -> repair only
a prior pending journal event -> prepare hash-linked row and status -> publish
pending intent -> append/fsync log -> publish status -> remove pending -> advance
in-memory sequence. Recovery validates prefix/hash/offset/status and can complete
a partial append matching its intent. A malformed/conflicting prefix is rejected.
Calling recovery twice is journal-idempotent; calling write twice is a NEW event
each time, even with equal operation IDs. There is no generic receipt deduplicator.

| Durable state | Meaning and allowed next operation |
|---|---|
| Proposal intent, dispatch uncertain, no terminal response | preserve evidence; protocol/operator review; no automatic generic resend |
| Response in memory, no durable batch | no claim of committed batch or free replacement request |
| Durable Case1 pending batch | existing validated fixture resume consumes saved proposals; no new generation for those entries |
| Physics dispatched, no terminal result | unknown physical outcome; no generic retry or checkpoint-boundary inference |
| Physical result/terminal receipt, missing derived summary | protocol-specific bookkeeping may be repairable; not permission to rerun physics |
| Sealed slot | immutable; verify exact identity/hash; do not dispatch it again |
| Valid cycle boundary | action-prefix/state/consumed budget/source checks before state apply; no in-edge planner continuation |
| Lossy compact export | archival proof with declared omitted trajectories; not physical replay/checkpoint continuity |

These are ownership rules, not a new cross-protocol recovery engine. This phase
executes existing mock-based validators/resume tests and fresh journal repair
fixtures only; historical operator controllers and V5 remain untouched.

Group 2: all 60 new tests and the same 107 existing contract tests passed.
Receipts: `outputs/phase4c2/group2_faults` and `outputs/phase4c2/group2_contracts`.
Controlled real-process termination was separately checked on fresh local NTFS
fixtures, for both baseline and extracted binary writers, after temp fsync and
after replacement (four successful checks). Before replace the old manifest
survives and one owned temp remains; after replace the new manifest survives.
This differs deliberately from caught-exception cleanup and proves no power-loss
or filesystem crash guarantee. No orphan cleanup is performed automatically.

## Offline example and execution

`examples/offline_persistence.py` constructs a synthetic Random checkpoint,
persists a pending fixture candidate, roundtrips JSON, validates the unchanged
schema and verifies subsequent uniform/Gaussian/integer draws exactly. The
checkpoint retains zero completed evaluations and budget 3, with null M/A/J.
No candidate evaluator, provider, physics or historical campaign is invoked.
Existing output directories are rejected. The example is an illustration of the
existing codec/schema, not a new experiment or a validated robot layout.

From PowerShell, with the qualified interpreter and an explicit checkout:

```powershell
$env:PYTHONPATH = Join-Path (Get-Location) 'src'
python -B examples/offline_persistence.py outputs/my_new_offline_fixture
```

For guard-enforced execution from another working directory, use the new explicit
`--suite persistence` in `tools/run_offline_baseline.py`, with the portable
resource contract/config and forbidden original/Downloads roots as in the final
report. This executes the example against a NEW pytest temporary directory.
The unchanged historical selectors are available as `--suite baseline`,
`resources`, `simulation`; `persistence-contracts` selects only already-qualified
nodeids from the eight documented caller test files.

`tools/qualification/run_persistence_faults.py` is a separate Windows supervisor:
it terminates only its owned Job Object after explicit readiness markers. Four
stdlib-only child fixtures compare baseline/current writers, with 15-second
readiness caps. It never grants the general offline pytest guard child-process
permission. All writes are confined to newly created fault directories; owned
orphan temps are kept as evidence. Run with a NEW `--output` under
`outputs/phase4c2`. Network and nested subprocess calls are denied in children.

Group 3: 62 new tests passed, including explicit persistence-source pins and the
offline example/output protection. The independent four real-process fault checks
also passed. These checks do not qualify provider/physics retry or native boundary
restoration; those remain protocol-specific and require their own gates.
