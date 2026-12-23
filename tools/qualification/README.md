# Bounded native qualification

Use the qualified main Python/Conda environment from docs/qualification/environment.json.
No installation, API, optimization, full Case2 cycle or historical resume is part
of this tool. Read docs/qualification/native_plan.json before execution.

Configure the Phase4A resource manifest inputs and the separate qualified CAD
Python in an ignored resource JSON. Then explicitly invoke, on Windows:

```text
python -B tools/qualification/run_native.py --resource-config /absolute/resources.local.json
python -B tools/qualification/run_native.py --resource-config /absolute/resources.local.json --only N05 N07
```

The controller clones the committed library without hardlinks, provisions only
registered resources, and overlays the explicitly listed qualification tools/tests.
It does not copy an experiment tree. The active/historical trees and Downloads
are forbidden in test processes. Clone-only sitecustomize loads the audit guard
also inside the CAD child, despite the worker's own PYTHONPATH. A guard startup
failure now exits 78 before application code. Installed environments are unchanged.

A Windows Job Object owns each test's process tree (kill-on-close). External caps
are 300 seconds per job and 1800 cumulative native child-wall seconds, carrying
forward completed receipt totals across attempts. No scientific budget/tolerance
is reduced. Outputs are fresh; failures and earlier attempts remain. Timeout
means unqualified/terminated, never geometric or scientific infeasibility.

The N01 selection intentionally preserves three existing assertions that fail
against the already-established six-body/logical-station scene. N08 independently
checks the authoritative scene and native positions. Neither changes those tests.
Do not interpret the controller's completion as all jobs passing: inspect statuses,
per-test receipts and the qualification report.

N04 uses the CAD interpreter directly. Other jobs use the main interpreter and
native pytest plugin. Only the exact qualified CAD executable/script combinations
can spawn from tests; network/provider calls and source/input writes are blocked.
urllib3's import-time local IPv6 bind probe is blocked and recorded; it is not a
VLM request. Native C++ file opens are not fully observable through Python audit
hooks. Resource validation, explicit native filenames and input hashes supplement
the audit; this is not an OS filesystem sandbox or cross-platform certification.

The initial failed instrumentation attempt is retained but excluded from isolation
qualification. No scientific library correction was needed. See the report for
actual native properties, stale tests, metrics, durations and remaining limits.
