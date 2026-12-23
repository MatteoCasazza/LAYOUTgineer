# Reproducing technical checks

Use the explicit selected nodeids, never the entire historical test tree. The qualified baseline comprises 440 original tests, 46 Phase4A, 20 Phase4B, 62 Phase4C2 and 76 Phase4D main tests: 644, plus two original skips and three subtests. Phase4E adds 38 namespace/packaging/CLI/configuration checks. Commands run in a fresh clone with hash-verified registered inputs, an external CWD and read guards denying the active/original repositories and Downloads.

```powershell
python tools/run_offline_baseline.py --suite baseline --resource-contract fanuc_resources_v1 --resource-config ABSOLUTE_RESOURCE_JSON --working-directory EXISTING_EXTERNAL_DIR
```

Repeat with resources, simulation, persistence, architecture and packaging; each invocation must use a fresh output directory (the runner generates one by default). Read execution receipts and XML counts rather than assuming successful collection. The packaging tests check wrappers, actual ownership, strict configuration, offline commands, immutable output, missing extras, contract identity and forbidden Downloads behavior. Frozen scientific body assertions remain unchanged; their helper follows the current alias's implementation file.

`tools/qualification/run_installed.py` is a bounded private technical qualifier, not a public experiment entry point. It installs a specified wheel in a new venv, stages registered inputs, checks installed module paths, denies checkout code fallback, enforces external time limits, and records dual smoke, CAD IPC and complete dictionary equality for the one Case1 reference. It requires the qualified scientific/CAD libraries and prepared local test/fixture workspace. Do not launch it as a new campaign.

The native Case1 input is the unchanged final_v1 GA seed7 budget100 stored best candidate, result SHA-256 `39f7d64d5bd1924bf9b5e444a78989d0c0ab787963668294b928b5df75546e54`. It was re-evaluated once per source/installed qualification, not re-optimized. Equality covers the full saved evaluation dictionary; it does not establish universal evaluator equivalence. Dual smoke/CAD IPC are subsystem qualifications, not a full seven-installation cycle.

Actual versions, timings, artifact hashes, failed historical assertions and the inconclusive P1 outcome are in PHASE4E_REPORT.md and its linked evidence. Reusing the existing scientific packages read-only is not equivalent to a fresh dependency solve. No VLM request, optimization campaign, historical recovery, or full replay is included.
