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
