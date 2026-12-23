# Package structure

```text
src/layoutgineer/
  __init__.py, __main__.py, _compat.py
  cli.py, configuration.py, contracts.py, examples.py, installation.py
  core/                         shared data contracts
  benchmarks/industrial_kitting/
  benchmarks/dual_robot_assembly/
  geometry/, kinematics/, planning/
  optimization/strategies/, providers/
  persistence/                 IO, integrity, tracking, recovery primitives
  resources.py, portable.py
src/thesis/                    aliases plus retained, pinned scientific owners
scripts/                       orchestration and operational compatibility support
config/                        current resource, namespace and support manifests
```

53 previously unpinned implementation/package files now live under layoutgineer. The exact OLD PATH -> NEW PATH map, before/current hashes and package-path exceptions are in ../../config/namespace_migration.manifest.json. Remaining numerical/native/evaluator/state owners are not falsely advertised as fully migrated: current imports alias the same retained owner. Legacy flat adapters from Phase4D still resolve the current implementation.

The wheel contains current and compatibility namespaces, required JSON configurations and a hash-allowlisted `_runtime` support template closure. Model/mesh/CAD/result/checkpoint assets are excluded. Explicit runtime preparation materializes compatibility files only within the new environment; it does not fork scientific source in the repository. See DEVELOPER_GUIDE.md and HISTORICAL_COMPATIBILITY.md.
