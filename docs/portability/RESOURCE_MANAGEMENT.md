# Resource management (Phase 4A)

The Python namespace is still `thesis`. Use `thesis.resources.ResourceManager` for
new resource-aware entry points. This boundary does not monkey-patch historical
loaders, rewrite source constants, retarget checkpoint pins or edit asset bytes.

## Configure a checkout

1. Activate the qualified Python environment (see `environment_specification.json`).
2. Add the absolute checkout `src` directory to PYTHONPATH, or let the offline
   runner configure its child process. Installation as a wheel is not qualified.
3. Keep licensed local resources outside Git. Their relative paths and reference
   SHA-256 values are in `config/resources.manifest.json`; distribution rights are
   in `docs/migration/asset_license_registry.json` and remain unresolved.
4. Copy `config/resources.example.json` to ignored `config/resources.local.json`.
   Set `LAYOUTGINEER_RESOURCE_CONFIG` to that file's **absolute** path. No local
   configuration is discovered silently. JSON paths are relative to that JSON
   file. Set `files` to map logical manifest IDs to explicitly chosen file paths.
5. For the preserved Fanuc originals, set `LAYOUTGINEER_FANUC_URDF` and
   `LAYOUTGINEER_FANUC_VISUAL_ZIP` to absolute file paths, or configure the external
   root with the `fanuc/` subtree. No Downloads directory is searched.
6. If needed, set `LAYOUTGINEER_CAD_PYTHON` to an explicitly qualified interpreter.
   Existence checks do not certify its Python/packages or execute a CAD worker.

Run `python -B -m thesis.resources --group case1` or `--group case2`. This performs
only file/hash checks. A nonzero exit means missing/corrupt resources or invalid
configuration, never a scientifically infeasible layout. No downloads, provider
clients, simulations or automatic repairs are performed.

## Resolution contract

Roots: `config`, `robots`, `meshes`, `cad`, `benchmark`, `inputs`, `outputs`,
`fixtures`, `external`, `source`. Defaults are anchored to the checkout; config
means `src/thesis/configs`, while the resource manifest itself lives in `config/`.
Explicit constructor roots override `LAYOUTGINEER_<CATEGORY>_ROOT`, which override
JSON roots, which override checkout defaults. Explicit/env roots must be absolute.
`LAYOUTGINEER_ROOT` optionally overrides the checkout root. A file-specific env
variable overrides a JSON `files` entry, which overrides the category location.

`resource(id)` verifies exact reference bytes and returns a receipt containing
logical ID, location, hash and provenance. `resolve(category, relative)` is for
unregistered paths and explicitly **does not** assert reference integrity.
Traversal and root escapes are rejected. Reading/resolving does not create paths.
`create_output(name)` explicitly creates a fresh directory, refusing an existing
one. Callers must still respect experiment output protocols and writer locks.

The independent `meshes` root is available to future loaders; current URDFs embed
relative mesh references and must retain their sibling directory structure. Do
not assume that setting the meshes root rewrites a URDF or changes Bullet lookup.

## Historical compatibility and current boundaries

Historical evaluator, proposer, robot config, diagnostic helpers, manifests and
checkpoint loaders remain byte-identical to cb01614. Their direct entry points
retain old defaults, source hashes and path-keyed provenance. They do **not**
automatically consume new environment variables. Resource-aware bindings are
explicit new entry points; do not resume a historical campaign with them.

The manifest covers imported resource identities and two preserved external
Fanuc inputs. Its case groups conservatively include optional assets and prior
experimental inputs; a group validation is an inventory check, not a proof of
complete execution closure for every archived runner. Missing historical results
are never reconstructed. The definitive thesis remains the scientific reference.

## Explicit bindings

`thesis.portable.robot_config(existing_config, resources=manager)` returns a copy
and resource receipts; all non-path fields remain identical. It validates all
embedded mesh paths against registered reference bytes. URDF sibling structure
is mandatory even when robot roots are relocated.

`fanuc_inputs(resources=manager)` returns verified URDF/visual receipts.
`cycle_session(candidate, ledger, resources=manager)` and
`single_task_validator(resources=manager, **options)` feed those paths into
existing explicit constructor arguments. `cad_worker(expected_input_sha256=...,
resources=manager)` supplies the configured interpreter to the existing worker.
These functions construct objects only; they do not execute or qualify physics.
The existing strict worker input-hash check remains intact.

Remaining integration limits are deliberate and explicit: the historical scene,
RCP, fingerprint and nested CAD paths still use checkout assets/old direct
configuration. Arbitrary external benchmark/CAD roots are resolved and validated
by ResourceManager but are not automatically honored by those legacy consumers.
The resource bindings are NOT a fully portable campaign launcher. Qualifying and
routing those consumers is a separate regression-gated Phase 4B task.

## Offline portability checks

The checked-in runner can itself be invoked from any CWD:

```text
python -B /absolute/checkout/tools/run_offline_baseline.py --working-directory /another/directory --output /fresh/output --forbid-root /historical/thesis
python -B /absolute/checkout/tools/run_offline_baseline.py --suite resources --output /another/fresh/output --forbid-root /historical/thesis
```

Paths on the command line are explicit; relative arguments are resolved at the
call site. No original repository needs to exist. Forbidden roots are an audit
barrier for the child test process, not an operating-system access-control claim.
`--suite baseline` always uses the preserved 193 selectors. `--suite resources`
selects only the three new resource/binding/runner test files. All outputs,
console logs, per-test timings, skip/failure reasons and receipts are kept in a
fresh directory. Existing outputs are refused. No shell is used for child pytest.
