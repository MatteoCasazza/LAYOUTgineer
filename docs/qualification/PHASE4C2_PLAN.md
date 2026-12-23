# Proposed Phase 4C.2 ? Persistence and checkpointing

This is a proposal, not authorization or evidence of execution. No historical
campaign resume/recovery, provider request or migration of old checkpoints is
part of this proposal. Keep namespace thesis and original research conditions.

## Preconditions and scope

Freeze the Phase4C.1 library baseline (9037dc0), qualification-tool commits,
resource manifest, actual Python/native versions and code/content hashes. Record
an explicit output/run ID and resource contract. Use fresh ignored output roots.
Keep original thesis, Downloads and historical experiment trees read-only/denied.
No format conversion, source-hash substitution or tolerance change is implicit.

Use the native-checked N07 initial state for a first native roundtrip. Do NOT use
N09's partial state as a resumable task boundary: its planner exhausted the
original task wall budget before any commit; logical state is not a terminal
physical receipt. No complete P1 operation was qualified. A larger P1 diagnostic
would need its own approved budget/protocol; it is not a prerequisite for initial
state persistence and must not be used to reinterpret the inconclusive attempt.

## 1. Persistence contract and data inventory (read-only first)

Map writers/readers and durable contracts before editing:

- optimization random/genetic/VLM records and callbacks;
- case2_cycle_checkpoint.py / case2_cycle_checkpoint_v2.py;
- immutable objects/content-addressed storage, manifests and summary files;
- journal_windows_v2.py and compact export/storage helpers;
- cycle action/portfolio identity and RNG/cursor state;
- provider request intents/receipts, API cost accounting and sealed slots.

Distinguish a result, checkpoint, source snapshot, compact export, administrative
summary and live recoverable state. A summary is not a terminal execution receipt.
A compact artifact with pruned trajectories is not an original replay trace.
Document OLD/NEW schema ownership and the actual code dependency closure.

Deliverable: schema/identity table, writer graph, failure-state matrix and exact
source/data references. No speculative checkpoint compatibility declarations.

## 2. Canonical serialization and immutable identity tests (offline)

Start with the existing explicit tests in:
`test_case2_checkpoint_v2.py`, `test_case2_cycle_portfolio_resume.py`,
`test_random_resume.py`, `test_vlm_resume.py` and relevant cycle-action tests.
Inspect their bodies and use only qualified explicit nodeids, not whole-suite
execution or historical runners.

Add missing contracts using small fresh fixtures:

- exact JSON roundtrip for finite float64 joint vectors/SE(3), enum/schema values,
  nulls, booleans and valid explicit timing;
- no conversion of null M/A/J into zeros, partial clocks into makespan, or
  incomplete/uncertain outcomes into feasible records;
- candidate/resource/profile/evaluator revision, seed, budget and timing identity;
- logical content IDs separated from explicit physical location receipts;
- rejection of source/model/frame/schema/timing mismatches, missing objects,
  corrupted hashes, stale prefixes and mixed revisions;
- preserve RNG/cursor and reserved/evaluated/sealed counts; never give free
  retries, generation, deduplication, repairs or physics on reload.

Compare values and identities, not merely two PASS flags. Keep the current strict
legacy readers frozen unless a separately versioned contract is approved.

## 3. Atomic writes and process-fault tests (offline filesystem)

Use one explicit local NTFS test directory. Inject faults only in NEW writers and
NEW output fixtures. Test interruption before temporary write, during write,
before/after fsync and before/after atomic replace. A reader must see a complete
old version, a complete new version, or an explicit unsupported/incomplete state.
It must not silently accept partial JSON or recreate missing scientific evidence.

Qualify append-journal chain/hash consistency and sealed-prefix immutability.
Preserve every failed attempt and receipt. Test duplicate write/idempotency and
writer/lock ownership explicitly; do not assume Windows locking/atomicity or
network/FAT32 behavior from a local NTFS test.

Process kills must affect only owned test process trees. No original file is a
fault-injection target. No recursive cleanup or offload of historical data.

## 4. Transactions, unknown intents and replay policy (mock/offline)

Model separately: proposal intent persisted; uncertain HTTP dispatch; response
received without durable record; physics started without terminal receipt;
terminal result/receipt present but summary missing; sealed slot; committed cycle
boundary with RNG/ledger state; interrupted unresolved action.

Use mocks to qualify policy and contracts, with labels identifying them as mocks.
No API transport or live research runner is invoked. Never infer exactly-once
execution across a provider, filesystem and physics engine. Do not retry uncertain
requests or incomplete native work automatically. Recovery semantics remain
protocol-specific; do not transfer Case1 policy to Case2 V3/V5.

Deliverable: explicit fail-closed classification for each state and allowed next
operation. Unknown states require an operator decision, not a guessed repair.

## 5. Bounded native initial-state save/load (separate gate)

After offline persistence tests pass, use the same validated resources and native
versions from Phase4C.1. Create a fresh scene and read/check both robots and all
part poses. Save an explicitly versioned INITIAL-STATE qualification checkpoint,
close the scene, reopen a fresh scene, verify all content/source identities,
apply the decoded state and read back again using the existing unchanged bounds.

Compare raw joint/part/inventory/tool/attachment values and measured residuals;
report any normalization differences rather than silently rounding or clamping.
There is no P1 commit, seven-task completion, historical resume or valid cycle
M/A/J from this initial-state test. All benchmark metrics remain unqualified/null.
Do not treat simulated open/close state as hardware gripper execution.

If a later task-boundary fixture is desired, first qualify a genuinely completed
current native operation and preserve its own paths/terminal receipts. The N09
partial search is not such a fixture. A complete-cycle replay is a separate scope.

## 6. Incremental implementation and commits

A. Documentation/schema and dependency inventory; characterize existing behavior.
B. Versioned serializer/storage boundary only where a demonstrated gap exists.
C. Atomic write/lock/journal contracts and controlled fault tests.
D. Transaction-state classification with mock provider/physics receipts.
E. Bounded native INITIAL-STATE roundtrip after the prior gates pass.
F. Final regression, integrity, residual-limit and rollback report.

Each group gets a separate reviewed path list, tests, provenance and local commit.
Preserve public signatures/wrappers and old data. Do not weaken existing assertions
or validators to make migrated artifacts pass. No broad checkpoint refactor is
authorized by this proposal alone.

## 7. Rollback and completion criteria

Keep implementation changes isolated and reversible through subsequent selective
commits; do not reset/check out or modify the original project. New data always
uses a distinct schema/output root. A failed gate leaves that new fixture labeled
failed/incomplete, never substituted into a historical run.

Completion requires:

- original project/assets/results/receipts and all sealed prefixes unchanged;
- exact old/new schema and source provenance, with explicit incompatibilities;
- successful applicable offline tests and original 440/2/3 + 46 + 20 regression;
- controlled failure cases rejected with reasons, without silent reconstruction;
- bounded native initial-state roundtrip values/residuals reported separately
  from mocks and from any unqualified task/cycle behavior;
- all outputs fresh and all process/worker cleanup accounted for;
- no API, historical resume/recovery, campaign or unapproved data publication;
- a self-contained report and restore procedure for the NEW fixtures.

## Decisions to approve before starting

Approve the intended persistence formats/modules and fault-injection scope after
the inventory is reviewable. Confirm a native execution budget for the optional
initial-state roundtrip (proposal: existing per-job 5min and aggregate30min caps,
with scientific internal budgets unchanged). Treat any P1 budget extension or
complete-cycle qualification as a distinct approval, not automatic Phase4C.2 work.
No claim of complete framework/campaign/hardware reproducibility follows from
successful persistence of one isolated state.
