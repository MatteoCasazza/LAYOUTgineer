# LAYOUTgineer

Private research framework for Industrial Kitting (UR5e/Hand-E) and Dual-Robot Assembly (UR5e/Fanuc). The completed thesis is the scientific reference; original results, objective functions and experimental conditions are preserved.

Version **0.1.0.dev0** provides an installable `layoutgineer` namespace, `thesis` compatibility imports and an offline CLI. Python 3.10.20 on Windows is qualified; CAD uses a separately configured Python 3.11.16 environment. This is a development package, not a fully reproducible public research release.

```powershell
python -m pip install .
layoutgineer --help
layoutgineer benchmarks
layoutgineer example --output new-synthetic-example
```

Use a new environment. Base CLI installation needs only the standard library; numerical domain work needs the core extra. See the [installation guide](docs/packaging/INSTALLATION.md), [quick start](docs/packaging/QUICK_START.md), [CLI reference](docs/packaging/CLI_REFERENCE.md), [configuration](docs/packaging/CONFIGURATION.md) and [external resource setup](docs/packaging/RESOURCE_SETUP.md). Assets, meshes, CAD and historical result/fixture inputs are excluded from distributions pending rights/privacy review. Installing the package alone does not provision a scientific environment.

The CLI lists benchmarks, validates resource identities, emits deterministic/example candidates, checks schema/domain, reads selected result fields, demonstrates synthetic checkpoint restoration and writes explicitly non-executable experiment plans. It does not launch optimization, VLM requests, recovery or historical campaigns. Domain checks do not prove physical feasibility.

Current architecture and scope: [package structure](docs/packaging/PACKAGE_STRUCTURE.md), [developer guide](docs/packaging/DEVELOPER_GUIDE.md), [historical compatibility](docs/packaging/HISTORICAL_COMPATIBILITY.md), [reproducibility](docs/packaging/REPRODUCIBILITY.md) and [known limitations](docs/packaging/KNOWN_LIMITATIONS.md). Numerical/native owners with frozen byte identities remain under the compatible thesis namespace. Current software identities do not authorize reuse of old checkpoints.

The [Phase4E report](docs/packaging/PHASE4E_REPORT.md) records regression, isolated-install and bounded native evidence. Earlier evidence remains in [migration](docs/migration/), [resources](docs/portability/PHASE4A_REPORT.md), [simulation](docs/simulation/PHASE4B_REPORT.md), [native qualification](docs/qualification/PHASE4C1_REPORT.md), [persistence](docs/qualification/PHASE4C2_REPORT.md) and [architecture](docs/architecture/PHASE4D_REPORT.md). Known historical failures and incomplete Case2 qualification remain documented.

No remote publication or project-wide redistribution grant is implied. License/third-party attribution review remains a release gate; metadata is LicenseRef-Proprietary. The original thesis repository is preserved independently.
