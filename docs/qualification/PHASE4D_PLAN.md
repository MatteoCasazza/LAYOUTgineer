# Proposed Phase 4D: experiment lifecycle interfaces and versioned provenance

This is a proposal requiring approval, not authorization to execute a campaign,
resume historical work, rename namespaces or alter scientific conditions.

## Goal and preconditions

Reduce controller coupling through explicit experiment/persistence boundaries,
while keeping both benchmark evaluators and all algorithm/protocol semantics
unchanged. Start from the final Phase4C.2 commits and their offline/native
qualification receipts. Preserve compatibility wrappers, read historical data
only through their versioned contracts, and keep the original thesis immutable.

The first decision is whether the next phase targets only NEW runs (recommended)
or also a particular historical recovery contract. The latter requires a separate
scope identifying exact protocol, source snapshot, input hashes, sealed prefix,
remaining budget, unresolved intents and permitted actions. V5 remains excluded.

## Proposed incremental work

| Step | Concrete change | Regression and completion gate |
|---|---|---|
| D0 | Freeze current source/fixture/resource identities; classify controller entry points and side effects; map caller graph beyond AST alone | 506 previous tests plus 62 Phase4C.2 tests and unchanged known limitations; strict difference audit |
| D1 | Specify read-only lifecycle views for pending/committed/unknown/sealed states for each protocol, without a common retry policy | fixtures distinguish no-dispatch from uncertain HTTP/physics; no hidden zero costs or successful metrics |
| D2 | Extract explicit adapter interfaces for snapshot sinks and immutable-object readers, retaining callback order and old entry signatures | baseline byte/state comparisons and injected publication faults; old imports remain callable |
| D3 | Introduce an opt-in NEW-RUN provenance envelope if approved: separate logical identities from locators, declare transitive software/resource closure and format versions | explicit mismatch/reject tests; no acceptance widening for old envelopes; a written compatibility matrix |
| D4 | Move one new-run controller's orchestration responsibilities at a time behind fixtures/fake backends; do not move scientific selection/evaluation logic | exact candidate/record/order/RNG/budget streams and golden output comparisons; one commit per reviewed group |
| D5 | Qualify native INITIAL-STATE serialization/reopen/readback with a dedicated fixture schema and unchanged native tolerances | same robot/mesh/frame identities, raw state comparison and measured residuals; bounded new output, no P1/cycle success inferred |
| D6 | Final isolated-clone offline gates and one relevant saved Case1 evaluation if its path changed; source/result integrity audit and documentation | complete per-test receipts, explicit unsupported states, no original/source/asset drift |

D5 should first reproduce the Phase4C.1 N07 initial state. Its earlier apply/read
qualification does not prove a disk checkpoint/reopen roundtrip. Do not use N09's
partial P1 as a boundary. A completed native operation/boundary save-load or
complete-cycle replay requires a separate approved budget and genuine paths and
terminal receipts; it cannot be substituted with a mocked success.

No generic exactly-once claim is permitted. An intent without terminal evidence
stays unknown unless its protocol explicitly provides a reviewed disposition.
Do not share Case1 provider retry logic with Case2 campaigns by analogy.

## Scope and approval decisions

Approve the lifecycle/orchestration focus and which NEW-RUN controller to extract
first (Industrial Kitting is the smaller initial scope). Approve any proposed
new provenance envelope independently; do not make strict legacy readers lax.
Approve a bounded initial-state native roundtrip separately if included (proposed
five minutes/test and thirty minutes aggregate, unchanged scientific parameters).
Network storage, power-loss durability, provider transports and broad multiwriter
support need separate requirements and infrastructure; they are not prerequisites
for this limited local framework phase.

## Rollback and completion

Each extraction gets explicit caller/owner mapping, relevant old/new tests, source
identity deltas and a separate local commit. Rollback uses reviewed additive
revert commits in the NEW repository; no reset, rewrite or original-file rollback.
New artifacts remain under dedicated output paths even when a gate fails.

Completion requires unchanged public benchmark/algorithm behavior, exact fixture
state/output comparisons rather than PASS-only equivalence, all applicable offline
gates, documented native scope and unsupported recovery states, source/asset
integrity verification, no unresolved unintended working-tree changes and an
operator-facing report. No public release, dependency upgrades or broad repository
reorganization is implicit in this proposal.
