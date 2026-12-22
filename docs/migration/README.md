# Migration record

Phase3A: byte-preserving compatibility import. The original thesis project is the immutable scientific/historical reference. No namespace rename, evaluator refactor, objective change or rewriting of frozen manifests is part of this phase.

The initial source is the Phase2 allowlist with472 paths. Original paths and SHA256 are recorded per file in import_provenance.json. Additional files require a documented dependency and their own hash. Local-only assets/data are not automatically distributable.

Checkpoint identities contain runtime source and absolute paths. Relocation is not permission to resume old campaigns. V5 remains archived. Missing original trajectories cannot be recreated as historical evidence.

Rollback applies only to commits in this new repository. Never reset, move or overwrite original thesis sources/results. Use explicit staging lists, never git add .

Packaging is deferred: runtime loads diagnostics by filesystem path, uses repository-root resources and reads a qualified pc5 historical reference. A conventional wheel would not yet include/resolve that closure reliably. Dependencies below are observations, not a newly solved lock.
