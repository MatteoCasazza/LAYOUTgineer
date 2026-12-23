# Quick start

Run in the chosen installed environment. These operations are offline, not thesis experiments:

```powershell
python -c "import layoutgineer; print(layoutgineer.__version__)"
layoutgineer benchmarks
layoutgineer example --output synthetic-checkpoint-example
layoutgineer plan --benchmark industrial-kitting --method random --seed 7 --budget 3 --protocol offline_example_v1 --output draft-plan.json
```

The example creates a fresh directory, serializes synthetic state, restores RNG and checks the next draw. It performs zero evaluations and retains null scientific metrics. The plan is explicitly non-executable; its budget is proposed metadata, not permission to run it. Existing output paths are refused.

With the `core` extra and configured resources:

```powershell
layoutgineer resources check --config resource-config.json --group case1
layoutgineer candidate sample --benchmark industrial-kitting --seed 7 --output sample.json
layoutgineer validate-layout sample.json --benchmark industrial-kitting
layoutgineer candidate reference --benchmark dual-robot-assembly --output dual-reference.json
$env:LAYOUTGINEER_RCP_CONTRACT = 'fanuc_resources_v1'
layoutgineer validate-layout dual-reference.json --benchmark dual-robot-assembly
```

Case2 additionally needs its configured Fanuc resource identity; see RESOURCE_SETUP.md. The emitted candidates carry `fixture_only: true`. Domain validation does not establish IK, collision, path or cycle feasibility. The deterministic sample is not a new qualified scientific result.

For an already authorized local result file use `layoutgineer inspect-result path/to/result.json`. This reads selected fields only, without replay, recovery, reconstruction or file writes. Results and models are not distributed with the package. CLI_REFERENCE.md describes command-specific dependencies and scope.
