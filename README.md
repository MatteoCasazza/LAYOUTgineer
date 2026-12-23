# LAYOUTgineer

Private local research framework bootstrap for Industrial Kitting and Dual-Robot Assembly.

This checkout preserves the original `src/thesis` namespace, relative paths and source bytes. Modularization and the final `layoutgineer` namespace have not started. The completed thesis is the scientific reference; discrepancies must be recorded before any methodological change.

## Status

- Source-checkout execution only; no clean-install/wheel portability claim.
- Original evaluation formulas, collision policies, planning budgets and scientific results unchanged.
- No VLM calls, campaigns, V5 recovery, expensive simulation or full replay authorized by this bootstrap.
- Assets under `assets/` and `src/thesis/models/`, and historical fixture/model inputs under `results/`, are local-only pending rights/privacy qualification and are intentionally ignored by Git. A clone alone is not executable without them. See the import register and asset registry.
- External Fanuc originals remain outside the repository. CAD uses a separately qualified environment.

## Offline baseline

The selected offline tests use an explicit nodeid allowlist and an isolation guard. See `docs/migration/` for results, skips and provenance. A fake backend validates contracts, not physical feasibility. Do not execute the entire legacy test suite or historical runner defaults.

No remote is configured. No project-wide software or asset license is inferred; review is pending.

## Classification review

Two conservative contact-pattern flags were reviewed as Python matrix-multiplication syntax. Their source bytes remain unchanged and are eligible for the local source commit; see `classification_review.json`. The remaining114 initial local-only paths are assets and historical model/fixture inputs.


## Resource configuration and portability

See [resource setup](docs/portability/RESOURCE_MANAGEMENT.md),
[dependency audit](docs/portability/RESOURCE_AUDIT.md) and
[qualified environment](docs/portability/ENVIRONMENT.md). Resource identities and
SHA-256 references are in `config/resources.manifest.json`. Local-only robot/CAD
assets and experimental inputs are not included in Git. Configure them explicitly;
new resource-aware entry points never search a sibling thesis or Downloads.
Historical direct callers retain their documented legacy defaults and pins.

Phase 4A outcomes and limits: [technical report](docs/portability/PHASE4A_REPORT.md).


Phase 4B: [simulation architecture and RCP resource contracts](docs/simulation/PHASE4B_REPORT.md).
For explicitly portable offline development, use `--resource-contract fanuc_resources_v1`
and an explicit `--resource-config` with the offline runner. Legacy remains the
unchanged lookup default; no historical resume compatibility is implied.


Native qualification: [Phase 4C.1 report](docs/qualification/PHASE4C1_REPORT.md),
[bounded test controller](tools/qualification/README.md), and
[Phase 4C.2 persistence proposal](docs/qualification/PHASE4C2_PLAN.md).
The report preserves three incompatible historical scene assertions and an
inconclusive P1 attempt; it does not claim complete campaign/hardware reproducibility.


Persistence qualification: [Phase 4C.2 report](docs/qualification/PHASE4C2_REPORT.md),
[format contracts](docs/qualification/PHASE4C2_FORMATS.md),
[offline example](examples/offline_persistence.py), and
[proposed Phase 4D](docs/qualification/PHASE4D_PLAN.md).


Architecture: [Phase 4D report](docs/architecture/PHASE4D_REPORT.md),
[package responsibilities and extension guide](docs/architecture/ARCHITECTURE.md),
and [Phase 4E packaging/CLI/namespace proposal](docs/architecture/PHASE4E_PLAN.md).
Historical imports remain compatible; pinned numerical owners retain their source bytes.
