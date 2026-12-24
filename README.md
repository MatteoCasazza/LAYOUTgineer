# LAYOUTgineer

*LAYOUTgineer: Vision-Language Model-Guided Robotic Workcell Layout Optimization.*

**Robot work-cell layout generation with independent geometric, kinematic and motion validation.**

LAYOUTgineer studies how Random Search, genetic algorithms and vision-language models propose robotic work-cell layouts, and how robot/task context and evaluator feedback inform subsequent proposals. Developed from a Master's thesis at Politecnico di Milano, it supports Industrial Kitting and Dual-Robot Assembly. The completed thesis remains the scientific reference for methodology, results and conclusions.

**Status:** [private research repository](https://github.com/MatteoCasazza/LAYOUTgineer), package `0.1.0.dev0`; no formal release. The uncertain UR analytical-IK lineage is documented conservatively with complete component notices in [NOTICE.md](NOTICE.md); numerical implementation and historical scientific hashes are unchanged. Windows CPython 3.10.20 and separate CAD Python 3.11.16 retain their qualified scope. See [current readiness](docs/release/READINESS.md).

## Research motivation and contribution

A plausible layout is not necessarily executable. This framework separates proposal generation from independent feasibility evaluation, retaining the different scientific contracts of its two benchmarks. Robot Context Prompting (RCP) adds a Robot Capability Profile describing robot chains, limits, HOME, tools and task-local poses to the proposer; it does not certify feasibility.

The research contribution is the benchmark/evaluation and experimental integration documented in the thesis. Packaging, compatibility adapters and software tests provide engineering infrastructure; they are not additional scientific evidence for superiority of a method. LAYOUTgineer builds on the historical VLMgineer reference; see [attribution](THIRD_PARTY_NOTICES.md).

## Key features and framework architecture

- Separate candidate/domain, simulation, planning, objective and feedback responsibilities.
- Random, GA and VLM research implementations with benchmark-specific contracts.
- Explicit resource IDs, reference hashes and configurable external asset locations.
- Persistence primitives with immutable objects, integrity checks and versioned checkpoint/recovery boundaries.
- Installable layoutgineer package, thesis compatibility imports and a safe offline CLI.

```mermaid
flowchart LR
    C[Configuration and registered resources] --> G[Candidate proposer]
    R[Robot Capability Profile] -. optional context .-> G
    G --> D[Benchmark domain checks]
    D --> E[Independent benchmark evaluator]
    E --> F[Structured feedback and valid metrics]
    F --> G
    E --> P[Versioned persistence and provenance]
```

This describes the research architecture, not a CLI campaign command. [Seven detailed diagrams](docs/architecture/FRAMEWORK.md) distinguish current software boundaries, benchmark evaluation and historical execution contracts.

## Industrial Kitting

UR5e with Robotiq Hand-E, three CAD components and five planar resource poses (15 variables). Evaluation combines domain geometry, analytical IK alternatives, dynamic-programming selection of discrete joint alternatives, sampled joint-motion collision validation and its original time/area objective. It does not use RRT. [Benchmark guide](docs/benchmarks/INDUSTRIAL_KITTING.md).

## Dual-Robot Assembly

UR5e and Fanuc CRX-10iA/L, a fixed base part and seven installations, persistent inventory/tool/robot state, parking/handoff, endpoint IK, sampled motion planning, CAD queries and final replay requirements. A valid endpoint is not a valid complete cycle. The two benchmark objectives are distinct. [Benchmark guide](docs/benchmarks/DUAL_ROBOT_ASSEMBLY.md).

## Installation

Use a new environment; do not modify thesis environments:

```powershell
python -m venv .venv
.venv/Scripts/python -m pip install .
.venv/Scripts/python -m layoutgineer --version
```

Base installation has no third-party runtime dependency. Numerical domain operations use `.[core]`; PyBullet uses `.[simulation]`. Other optional groups are vlm, visualization, and dev. CAD is a separately configured environment, not an interchangeable pip extra. [Installation details and exact compatibility pins](docs/packaging/INSTALLATION.md).

## Quick Start and CLI usage

With the chosen environment activated, use fresh output names:

```powershell
layoutgineer --help
layoutgineer benchmarks
layoutgineer example --output new-synthetic-example
layoutgineer plan --seed 7 --budget 3 --protocol offline_example_v1 --output new-draft.json
```

The example is synthetic RNG/checkpoint restoration with zero evaluations. The plan is explicitly NON-EXECUTABLE and does not authorize a campaign. With the core extra:

```powershell
layoutgineer candidate sample --benchmark industrial-kitting --seed 7 --output new-candidate.json
layoutgineer validate-layout new-candidate.json --benchmark industrial-kitting
```

Candidate/domain checks do not establish IK, collision or cycle feasibility. Additional commands validate resources and inspect selected fields of authorized local results. No CLI command launches optimization, VLM requests, historical recovery or resume. [CLI reference](docs/packaging/CLI_REFERENCE.md) and [full quick start](docs/packaging/QUICK_START.md).

## Python API examples

This base-package example needs no robot assets, simulation or provider:

```python
import layoutgineer
from layoutgineer.benchmarks.dual_robot_assembly.candidate import PlanarPose
from layoutgineer.persistence.serialization import canonical_json_bytes

pose = PlanarPose(0.1, 0.2, -0.3)
payload = {"fixture_only": True, "pose": [pose.x, pose.y, pose.yaw]}
print(layoutgineer.__version__)
print(canonical_json_bytes(payload).decode("utf-8"))
```

Run `python examples/offline_api.py` for the maintained example. These values are synthetic data, not a feasible assembly layout. [Developer guide](docs/packaging/DEVELOPER_GUIDE.md).

## External resource configuration

Robot URDF/meshes, CAD, historical results and some fixtures are excluded from Git and distributions pending rights/privacy review. A clone alone is insufficient for scientific execution. Resource identity is defined by the unchanged 122-entry manifest, not by a username, Downloads path or asset substitute.

```powershell
layoutgineer resources check --config resource-config.json --group case1
```

For wheel-native compatibility, explicitly prepare a NEW installed Windows venv using authorized hash-matching inputs. This stages registered data and checked support files locally; it does not download assets. Configure separate CAD Python and fanuc_resources_v1 for the portable Fanuc branch. [Resource setup](docs/packaging/RESOURCE_SETUP.md).

## Repository structure

```text
src/layoutgineer/   current public namespace and migrated responsibilities
src/thesis/        compatibility adapters and retained pinned scientific owners
scripts/           research orchestration and operational helpers
examples/          explicitly synthetic offline examples
config/            current resource/support/namespace manifests
tests/             selected research regressions and asset-free release checks
tools/             bounded qualification and release audit tools
docs/              user/developer/benchmark/reference/history documentation
```

Start with the [documentation index](docs/README.md), [external researcher walkthrough](docs/user/REPRODUCING.md) and [package structure](docs/packaging/PACKAGE_STRUCTURE.md). Earlier phase reports remain in migration history, rather than forming the main usage guide.

## Experimental results

Original thesis campaigns are preserved separately with protocol, seed, budget, evaluator/source/asset identities and durable results. They are not distributed as example data and are not recreated by installation. Access and interpretation: [protocols and results](docs/reproducibility/RESULTS.md).

A narrow technical reference is the stored Case1 final_v1 GA seed7/budget100 best layout: estimated cycle time 28.449804744423595 s, area 0.37958308457696843 m2 and J=0.10744694361912022. Phase4E reproduced its complete saved evaluation dictionary from isolated source and an installed wheel. This is one reference re-evaluation, not a new optimization or replicated comparison of methods. No cross-benchmark comparison of J is valid.

## Reproducibility

The approved Phase4E baseline has 682 main tests passed, two skips and three passing subtests. Bounded native checks cover the one Case1 reference, dual-robot endpoint smoke and real CAD worker IPC. Software tests, mock contracts, native subsystem checks and thesis campaign evidence are distinct. [Reproduction steps](docs/user/REPRODUCING.md) and [qualification scope](docs/packaging/REPRODUCIBILITY.md).

The GitHub workflow passed its **10 asset-free checks** on the first private push: [actual successful run](https://github.com/MatteoCasazza/LAYOUTgineer/actions/runs/51624524076). This does not replace the asset-dependent 682-test research baseline or native qualification. No speculative CI badge is used. See [private bootstrap report](docs/release/PHASE5_REPORT.md) and [Phase4F qualification](docs/release/PHASE4F_REPORT.md).

## Known limitations

Complete Case2 cycle/campaign reproduction, historical resume compatibility, arbitrary-CWD native URDF execution and fresh full scientific environment reproduction are not claimed. Three historical scene assertions remain failed; P1/N09 remains inconclusive with null canonical M/A/J. The historical Case1 V2 guard retains 13 inherited mismatches and blocks that identity. Draft new research contracts remain non-executable. [Known limitations](docs/packaging/KNOWN_LIMITATIONS.md) and [historical compatibility](docs/packaging/HISTORICAL_COMPATIBILITY.md).

## Citation

The completed thesis is the scientific reference:

**Matteo Casazza (2026). LAYOUTgineer: Vision-Language Model-Guided Robotic Workcell Layout Optimization.** Master's degree in Mechanical Engineering, Politecnico di Milano. Academic year 2025-2026.

[CITATION.cff](CITATION.cff) records software metadata and a separate preferred thesis citation. No DOI, ORCID or future article reference is invented. Software authorship and academic supervision are distinct.

## Acknowledgements

Thesis author: Matteo Casazza. Advisor: **Prof. Andrea Maria Zanchettin**. Co-advisors: **Christian Cella, Marco Faroni, Prof. Paolo Rocco**. Institution: Politecnico di Milano. These academic roles do not automatically establish co-authorship of the code or of a future scientific article. Future article authorship will be agreed separately.

VLMgineer is acknowledged as a scientific reference and source of inspiration. The targeted comparison found no substantial exact Python file/function/block matches against the preserved VLMgineer reference, including historical source versions. The [UR5e IK provenance evidence](docs/release/PHASE5_IK_PROVENANCE.md) is accompanied conservatively by the full upstream copyright/conditions/disclaimer in [NOTICE.md](NOTICE.md); direct lineage remains unestablished. No project-wide open-source license or institutional endorsement is implied.
