# Result, checkpoint and recovery contract reference

This reference describes inspected owners and fixture-qualified behavior. It is
not a claim that arbitrary historical checkpoints can resume with current code.
See PHASE4C2_ARCHITECTURE.md for exact write order and identity changes.

## Industrial Kitting

The runner writes the existing experiment document, including protocol/method,
seed, budget, records, best result, effective configuration and optional embedded
checkpoint. The document is indented JSON with insertion order and the historical
writer's default special-float acceptance. No extra checksum/envelope/schema was
added to old results. An external file hash can identify exact result bytes;
that alone does not establish evaluator revision or experiment independence.

Random checkpoint schema `random_search`, integer version 1, owns:

- Python implementation and exact three-part version; method `random`, seed,
  budget and effective configuration;
- RNG version, internal list and Gaussian cache (`null` or a number);
- pending candidate, operation (`ready`, `candidate_pending`, `complete`),
  completed evaluation count, records and best-history fields.

`new_checkpoint` initializes RNG from the seed; the unchanged validator checks
Python/configuration and record/best/cursor consistency and returns a deep copy.
The extracted codec reconstructs `random.Random.setstate`, including the Gaussian
cache, without changing sampling or selection. It does not claim NumPy RNG,
other Python-version compatibility or persistence of arbitrary plugin RNGs.

VLM checkpoint schema `vlm_search`, version 1, retains seed/budget/config/context,
operation (`awaiting_proposal`, `evaluating_pending_batch`, `complete`), generation,
records/count, generation metadata/history, pending batch/cursor and lineage.
Lineage declares missing legacy metadata rather than inventing it. Validation
rejects malformed or contradictory pending/history/config/context state before
external work. Committing a batch precedes its evaluations. A provider call with
no durable result is not globally exactly-once; mock resume tests do not authorize
retrying an uncertain historical HTTP operation. No VLM transport runs in this phase.

## Dual-Robot Assembly

V1 boundary envelope: `schema=case2_cycle_boundary_checkpoint_v1`, `payload`,
`sha256=fingerprint(payload)`. The payload contains identity, next-action index,
completed-action IDs, persistent robot/part/inventory/clock state, consumed work,
history and resume semantics. Its text wire order differs from the canonical
payload encoding used for the fingerprint.

V2 envelope: `schema=case2_cycle_boundary_checkpoint_v2`, `payload`, `sha256`.
The small payload includes the same boundary/state/consumed identity, summaries
of actions/commits, history counts, ordered evidence refs and optional metadata.
Each ref is SHA-256, byte length, action ID and per-history-field counts.
Operation evidence schema is `case2_operation_evidence_v2`. Object names are
`objects/<lowercase-sha256>.json`; SHA and size are verified before state use.
A reference's action/count summary is checked by the existing validator; object
JSON history is not decoded by the lazy reader. Explicit expand validates and
materializes history. Lazy integrity checking is not full semantic revalidation
of every archived trajectory or a new native replay.

No new envelope version was needed because the represented data and writing
behavior are retained. The SOURCE identity is nevertheless different. It pins
candidate/domain/profile/CAD, seed, planning policy, task/candidate budgets,
backend and absolute source-file hash keys. Current source closure now includes
persistence helpers. A previous identity remains a previous identity; exact-key
and value comparisons are not weakened to permit relocation or new software.

Only completed task/parking boundaries qualify. The validators retain checks for
action prefix, inventory/commit prefix, released parts, empty/open tools, clocks,
nonnegative consumed counts and evidence summaries. A partial planner state or
endpoint IK is not a completed boundary. Backend application still checks installed
goals. Ledger restoration remains in the existing evaluator/cycle construction,
not the generic storage writer; reading or applying state must not reset its cost.
The helper restore itself applies state/history; it does not invent an RNG/ledger.

The explicit v1-to-v2 migration function remains at the old path with its exact
source-hash allowlist and destination checks. It is exercised only with newly
constructed mock checkpoints. No historical format conversion was run, nor was
the allowlist expanded to bypass the Phase4C.2 source-identity difference.

## Journal, immutable records and manifests

Journal intent schema `case2_durable_journal_intent_v2` seals an offset, row and
status with a digest. Rows include strictly advancing `journal_sequence`, previous
hash and current hash; the zero predecessor starts the chain. Status points to
the same last row and preserves verified state/counts. One Windows nonblocking
file lock plus an in-process RLock serializes the writer. Tests prove contention
between two writers in one process, not arbitrary multi-process coordination.

An interrupted append can be completed only from its matching durable intent.
A log truncated without an intent, duplicate sequence line, wrong chain hash,
invalid pending hash or inconsistent status is rejected. A repaired intent is
not appended twice by repeated journal recovery. A newly requested equal event
is appended as a new sequence; logical receipt deduplication belongs to the
versioned campaign policy. Journal-local repair never executes a robot or provider.

WF20 sealed records retain their separate payload/hash/LF representation and
immutable named publication. Compact storage is explicitly lossy: pruned paths
cannot be recreated and declared original. Capacity guards are estimates/pauses,
not hard disk reservations. Original result/manifest/seal objects remain unchanged.

Experiment manifests stay with protocol owners. There is deliberately no new
universal manifest validator or campaign-accounting schema: identities, reserved
slots, raw draws, retries, terminal failures, consumed/sealed counts and censors
have different meanings in each protocol. Moving a primitive does not unify them.

## Observed limits and failure handling

A caught IO exception cleans its owned temporary file using the original behavior.
After a real process termination, a complete unpublished temp can remain; readers
continue to use the old manifest. After replacement the new manifest survives.
This local NTFS evidence does not simulate power interruption or prove metadata
flush/directory durability, remote storage behavior, concurrent object garbage
collection, filesystem rollback or exactly-once external actions.

Known historical v1 acceptance behavior is preserved rather than silently
hardened. In particular Case1 writer special floats and incomplete source pinning
are limitations; passing a checksum or two tests is not a scientific equivalence
proof. Future stricter validation/identity schemes require explicit versions and
migration review. No automatic repair, upgrading or conversion of historical
checkpoints is introduced.
