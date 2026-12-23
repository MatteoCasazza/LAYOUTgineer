# CLI reference

Both `layoutgineer` and `python -m layoutgineer` dispatch the same thin CLI. Help, version, listing, synthetic example and draft planning work without numerical/provider packages. Missing optional imports exit with an explicit error and never install packages automatically.

| Command | Behavior / dependency | Side effects |
| --- | --- | --- |
| `--help`, `--version` | stdlib metadata | None |
| `benchmarks` | IDs and actual qualification scopes | None |
| `resources check [--config FILE] [--group case1\|case2]` | Verify registered existence and SHA-256 | None; exit 1 if unavailable |
| `resources prepare-runtime --source-root ROOT [--config FILE]` | Explicit checked local input staging in a dedicated installed Windows venv | New installation-local resources/support/junctions/receipt; never overwrite different bytes |
| `candidate sample --benchmark industrial-kitting --seed N [--output FILE]` | Existing deterministic sampler, core extra | Fresh optional JSON fixture |
| `candidate reference --benchmark dual-robot-assembly [--output FILE]` | Existing packaged nominal input | Fresh optional JSON fixture |
| `validate-layout FILE --benchmark ID` | Existing schema/domain contract, core; explicit Case2 resource contract | No physics or writes; exit 1 on invalid domain |
| `inspect-result FILE` | Read a whitelist of existing JSON fields | None |
| `example --output DIR` | Synthetic RNG/checkpoint demonstration, stdlib | Fresh directory only |
| `plan [--config FILE] --seed N --budget N --protocol ID --output FILE` | Current configuration and draft identity, stdlib | Exclusive fresh JSON proposal |

Planning also accepts `--benchmark`, `--method`, `--resource-config`, `--resource-root`. Defaults and precedence are in CONFIGURATION.md. Other commands do not implicitly consume run-plan settings. Their `--help` is authoritative.

Case2 domain CLI requires `LAYOUTGINEER_RCP_CONTRACT=fanuc_resources_v1`; it refuses the legacy Downloads branch. No command dispatches optimization, provider HTTP, scientific evaluation, recovery, resume, or an unqualified protocol. Exit 2 reports configuration/resource/optional dependency errors. `inspect-result` is a bounded reader, not a full analysis or plotting suite.
