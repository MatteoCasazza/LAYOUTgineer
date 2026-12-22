# Case 1 industrial-kitting core freeze

Date: 2026-10-07. Local branch: `freeze/case1-industrial-kitting`. Intended tag after approval: `case1-core-v1.0`.

## Commit identity

Base commit SHA: `8490700ab509a42e483218c658a2432dfc6fa729`.
The freeze includes the current working-tree core changes and untracked case assets/modules. This base SHA alone does not identify those changes. The freeze commit is identified by the annotated tag `case1-core-v1.0`; resolve its SHA with `git rev-parse case1-core-v1.0^{commit}`. The base SHA above identifies its parent, not the freeze itself.

## Scope and frozen benchmark

This freezes the existing Case 1 core, not the final experimental protocol. VLM with visual input is explicitly outside this freeze. Future visual-input experiments require separate protocol/version documentation.

The benchmark optimizes 15 variables: x, y and yaw for robot, station_A, station_B, station_C and tray. It uses the UR5e + Hand-E kitting model, three CAD-derived components, deterministic grasp/place waypoints, analytical IK and joint-space collision validation. HOME starts and ends the continuous sequence. Table: 1.20 x 0.80 m, surface z = 0.75 m.

Benchmark sources remain unchanged: `src/thesis/benchmarks/industrial_kitting_*.py`, the industrial sequence validator, robot configuration and robot models. The normalized cycle-time/area objective and calibration references remain exactly as implemented in the working tree.

## Existing protocols (historical, not final study design)

`pilot_v1`: budget 30. `final_v1`: budget 100. The latter is an existing protocol identifier, not a declaration that the final experimental design is frozen. Random, GA, text/structured VLM baseline and text/structured VLM + RCP remain supported.

Existing final_v1 configuration:

```json
{
  "name": "final_v1",
  "budget": 100,
  "methods": {
    "random": {},
    "ga": {
      "population_size": 10,
      "tournament_size": 3,
      "mutation_probability": 0.3,
      "mutation_fraction": 0.1
    },
    "vlm": {
      "mode": "baseline",
      "model": "gemini-3.1-flash-lite",
      "temperature": 0.8,
      "batch_size": 6,
      "top_k": 2,
      "max_failed": 3,
      "api_max_attempts": 5,
      "api_retry_seconds": 15.0
    }
  }
}
```

## Available pilot results

These are single-seed engineering pilot results, not a repeated-run statistical comparison. All retain their existing paths and bytes.

- `results/industrial_kitting/final_v1_ga_seed7_budget100.json`: status=complete, seed=7, budget=100, records=100; SHA-256 `39f7d64d5bd1924bf9b5e444a78989d0c0ab787963668294b928b5df75546e54`.
- `results/industrial_kitting/final_v1_random_seed7_budget100.json`: status=complete, seed=7, budget=100, records=100; SHA-256 `6c91d0dedf21199290f4de3ae3eef7835210699ff09e6e950e105dc6188985e0`.
- `results/industrial_kitting/final_v1_vlm_baseline_seed7_budget100.json`: status=complete, seed=7, budget=100, records=100; SHA-256 `c439bf12d06c5ff9d3505ecc7a3191fbe98a3bb150a1389454070004d32f0c3b`.
- `results/industrial_kitting/final_v1_vlm_rcp_seed7_budget100.json`: status=complete, seed=7, budget=100, records=100; SHA-256 `a1e63a5603123004d6c5f36c1d1d37efa5897d03eed66a14d389619f2a81371a`.
- `results/industrial_kitting/ga_seed1_budget4.json`: status=complete, seed=1, budget=4, records=4; SHA-256 `b86b309e35cadb54373d598c5bdc5ac9b0548921d43e66f1c53f9f2ee1d60cee`.
- `results/industrial_kitting/random_seed1_budget2.json`: status=complete, seed=1, budget=2, records=2; SHA-256 `c2b60bd577fd6bfc7dad53d8c2f90b3d4fc903d6c0b1472dc6f6c9f4499bc446`.

Calibration output: `results/industrial_kitting_calibration_seed2026_n50.json`. Pilot plots remain in `results/industrial_kitting/figures/`. Results are ignored by Git (except layout_sample.json); preserve an external copy of these files alongside this manifest.

## Human baseline

Canonical evaluated version: `results/industrial_kitting/human_baseline/evaluated/human_baseline_evaluated_v2_p07_replaced.json`. Canonical analysis: `analysis_v2_p07_replaced/`.

Preserve V1, its analysis, all ten original raw sessions, the replacement raw P07 session, and V2. V2 reuses 90 evaluations and replaces the ten P07 evaluations; its provenance refers to V1 and the replacement raw session. Do not rewrite those provenance paths.

- `human_baseline_evaluated_v1.json` SHA-256: `94e66870e04fd4b2567d29214da60db0d1cdef2b98e5118e492e616319fc826b`.
- `human_baseline_evaluated_v2_p07_replaced.json` SHA-256: `d7e589345aa8ed049be63153711f09af00b311d4d7420e697d42e33328072c0c`.

## Asset and core integrity

SHA-256 hashes computed from file bytes. Preserve separate visual/collision roles even where meshes are identical.

| Path | SHA-256 |
| --- | --- |
| `assets/industrial_kitting/cad/source/07160-12X80.stp` | `b3d468f0030a453eaf6f8b4f52bbe222c3e12439eadc89125ec8c90ff251b9e8` |
| `assets/industrial_kitting/cad/source/22004-051524.stp` | `9550d7f53678e6d38f556012a2e0e61c8b85570ba6e9162d7202919d13de826c` |
| `assets/industrial_kitting/cad/source/K2060.0030.stp` | `569c26d028c505dc0ab45189019123bb9ffb5281a906e22dfd867f9a33f45940` |
| `assets/industrial_kitting/meshes/collision/07160-12X80.stl` | `d5980a51e301b455da73eff50eb161496284216657e18510998b5dbd96d6b704` |
| `assets/industrial_kitting/meshes/collision/22004-051524.stl` | `b81192a9d4f2cc3f3a4cdc83b166b70caf366151e360d8c040938dcb8bb627c2` |
| `assets/industrial_kitting/meshes/collision/K2060.0030.stl` | `9c98c4134d124bf0f005d6b4b147c51b64c225908a12ce8d8eeace57a8b66f9c` |
| `assets/industrial_kitting/meshes/mesh_manifest.json` | `611b0ab450b89c7440f75f34620bc49fba43796fef123c22f6d82d7d78f0591f` |
| `assets/industrial_kitting/meshes/visual/07160-12X80.stl` | `d5980a51e301b455da73eff50eb161496284216657e18510998b5dbd96d6b704` |
| `assets/industrial_kitting/meshes/visual/22004-051524.stl` | `b81192a9d4f2cc3f3a4cdc83b166b70caf366151e360d8c040938dcb8bb627c2` |
| `assets/industrial_kitting/meshes/visual/K2060.0030.stl` | `9c98c4134d124bf0f005d6b4b147c51b64c225908a12ce8d8eeace57a8b66f9c` |
| `src/thesis/benchmarks/industrial_kitting_benchmark.py` | `ccc62ba082bd2f098f9941341ead006842c53de1bd1e715e5880f1f4f82ad4d9` |
| `src/thesis/benchmarks/industrial_kitting_calibration.py` | `24e671598d924843b9f71b99d17e9c4055b4a38e189913fc42a797c9935558a8` |
| `src/thesis/benchmarks/industrial_kitting_components.py` | `a83c07d599958435b6c2959deb7c5fe953ef7156fa92fef76bdf17834c190333` |
| `src/thesis/benchmarks/industrial_kitting_domain.py` | `62a2813050cbccf12c2dbd16f8632168aae2913e2966febd2b4e606237a7d94e` |
| `src/thesis/benchmarks/industrial_kitting_layout.py` | `5ad42285d379a95ff283e6b14e8d6b47544b0328e5edf77c1c76dc80abd4247f` |
| `src/thesis/benchmarks/industrial_kitting_metrics.py` | `9c43ad49139d043c9f9e370e919119329b2f787203174c120da2a362ad50f7c1` |
| `src/thesis/benchmarks/industrial_kitting_objective.py` | `574a9af1e1e28c81a2110a7fa0f8596b887d9635247b2b5070b00ff31c614c74` |
| `src/thesis/benchmarks/industrial_kitting_problem.py` | `7040948c8c52e9b277e65f02a2f9a31329cdefd840c911d098e9af53499c496a` |
| `src/thesis/benchmarks/industrial_kitting_pybullet.py` | `111d368f0331cea3cc6efa83896c9211e4853ea2d34e1274d481b63bff6061ce` |
| `src/thesis/benchmarks/industrial_kitting_references.py` | `e5ca7417698a47dbf9b6c1c67a90849d79080fd3aa75c5c9bd9bd7530dcf728c` |
| `src/thesis/benchmarks/industrial_kitting_sampling.py` | `69d74ebdf9f09c634dd0df370f74f6f7705945d52f0b6e5556bbf93899be612c` |
| `src/thesis/benchmarks/industrial_kitting_scene.py` | `6bb353e6b92068ccebc13b0e22aa86825b6d9b021e52398354c41f9dc95c0d9c` |
| `src/thesis/benchmarks/industrial_kitting_search_space.py` | `079d937d7c7eeba9881df1494d099ec4217211252c577ab68d396531a6302fd3` |
| `src/thesis/benchmarks/industrial_kitting_task.py` | `bfa699976e23e61a0b2f76970b56b0f0a35d229f40fc553f07e1a36c410101b2` |
| `src/thesis/benchmarks/industrial_kitting_waypoints.py` | `d882798a006144412ac85f123d06d2493295b7d40ecdc6f36770b6febd7a3bdc` |
| `src/thesis/configs/robot_config.py` | `a7866b48cdbd42a940346a49832b7d989d46120d04e722234b65f273fa60776e` |
| `src/thesis/evaluator/industrial_kitting_sequence_validator.py` | `7e4550f025f2ab6532885b0c734543d2d98c8df56ef047a7e54e25f09ae22243` |
| `src/thesis/evaluator/waypoint_motion_validator.py` | `1a2f136bc8b2c2331d01e7cbdd7cd69fd9dcb04d9a85222443914eb4ebe9d359` |
| `src/thesis/models/robots/ur5e_hande/meshes/hande/finger.dae` | `2e46fbe8009e78322e5649db7d0483ca8f4abbaff099929036b31f10b2b36e97` |
| `src/thesis/models/robots/ur5e_hande/meshes/hande/finger_collision.dae` | `144f0c4e86b358c3de5fcf50484592ce0be13bd3257eb808e7cb8dc944fbb2aa` |
| `src/thesis/models/robots/ur5e_hande/meshes/hande/hande.dae` | `5d5ed4d659d3e7196c0e7d22fc3ebe759d4f87641094cb558122960c5d867358` |
| `src/thesis/models/robots/ur5e_hande/meshes/hande/io_coupler.dae` | `fb079afc378f772744ed791f704876c0962b3b8d351c67af62399bcf295e0c68` |
| `src/thesis/models/robots/ur5e_hande/meshes/ur5e/collision/base.stl` | `9a145e0d46f2130afdf2a2e8825a00a929870c4c3d6d8e4d1adc5f04db3aac1b` |
| `src/thesis/models/robots/ur5e_hande/meshes/ur5e/collision/forearm.stl` | `2e7423cab807c34160ec4f770daee5e747d70e777eb01b7beeace2b8c5751816` |
| `src/thesis/models/robots/ur5e_hande/meshes/ur5e/collision/shoulder.stl` | `ceb92532177daa77682f5fbd628e01c2137d168f949a7a706ce1dabe9f002387` |
| `src/thesis/models/robots/ur5e_hande/meshes/ur5e/collision/upperarm.stl` | `ee893044caf00075cb55b4cf666d1f1311c7979786212a501009f33bee945209` |
| `src/thesis/models/robots/ur5e_hande/meshes/ur5e/collision/wrist1.stl` | `f8c9f9337b6fd98c75f052e96de10e14a107ddb6874ba6b904e546f8a4e4f43a` |
| `src/thesis/models/robots/ur5e_hande/meshes/ur5e/collision/wrist2.stl` | `2964a63f60ce3e3cf3ad55bcf190d7876d50e373cb64b70a57cea5885eaf3c86` |
| `src/thesis/models/robots/ur5e_hande/meshes/ur5e/collision/wrist3.stl` | `83b3666b4ae2badd54af0d2c25a921682ecbc29e849eec646c3ed55fb74c78a3` |
| `src/thesis/models/robots/ur5e_hande/meshes/ur5e/visual/base.dae` | `a7d37bb19bd062ca80ea00dfcd758b1145455c5cfad87d41756b101ac5b2a8a4` |
| `src/thesis/models/robots/ur5e_hande/meshes/ur5e/visual/forearm.dae` | `6cb2f094ffba59f124f70881cabea985abfd399f2fbbe76fba7c18d2ece943b9` |
| `src/thesis/models/robots/ur5e_hande/meshes/ur5e/visual/shoulder.dae` | `b2b58abbef50ce03d4704465d3b619a7da5b2ecb2efc236eadfd221116cbbef0` |
| `src/thesis/models/robots/ur5e_hande/meshes/ur5e/visual/upperarm.dae` | `6486526456e11585a41080958b97a0c8821da856e93b2059c74b07f8102bf6cd` |
| `src/thesis/models/robots/ur5e_hande/meshes/ur5e/visual/wrist1.dae` | `c36649cf4deec6da427d72d45163a059dcb668eb61aac760d5f2f979948fa13a` |
| `src/thesis/models/robots/ur5e_hande/meshes/ur5e/visual/wrist2.dae` | `c99f5538357a7b42a9b207a12e52e713dd3eb7e587645144bde7ab31c1cfc76b` |
| `src/thesis/models/robots/ur5e_hande/meshes/ur5e/visual/wrist3.dae` | `9f5d4f544ae72698a41f75ed4897a76386a91b814dff22e30e93a5bd105a717c` |
| `src/thesis/models/robots/ur5e_hande/urdf/ur5e_hande.urdf` | `7733e47c9b7ecafdd58102507b0e37edb7ca276570b6947bb77bd60094eb2b56` |
| `src/thesis/models/robots/ur5e_hande/urdf/ur5e_hande_kitting.urdf` | `c2bfa2cebdde8d6910ea5b6e8ac3f65dcb770d8eab2ef63912f0c2c0db7a499c` |

## Reproduction commands

Run from the repository root in the existing Conda environment. CAD tools need the separate CAD environment/dependency (CadQuery). Online VLM runs use the existing provider credentials and are not offline checks. Commands below can create outputs; use new output paths rather than overwrite the preserved pilots.

```powershell
conda activate vlmgineer
$env:PYTHONPATH = 'src'
python -B scripts/industrial_kitting/run_industrial_kitting_nominal_validation.py
python -B scripts/industrial_kitting/run_industrial_kitting_experiment.py --help
python -B scripts/industrial_kitting/run_industrial_kitting_experiment.py --protocol final_v1 --method random --seed 7 --output results/industrial_kitting/reproduction_random_seed7.json
python -B scripts/industrial_kitting/run_industrial_kitting_experiment.py --protocol final_v1 --method ga --seed 7 --output results/industrial_kitting/reproduction_ga_seed7.json
python -B scripts/industrial_kitting/run_industrial_kitting_experiment.py --protocol final_v1 --method vlm --vlm-mode baseline --seed 7 --output results/industrial_kitting/reproduction_vlm_baseline_seed7.json
python -B scripts/industrial_kitting/run_industrial_kitting_experiment.py --protocol final_v1 --method vlm --vlm-mode rcp --seed 7 --output results/industrial_kitting/reproduction_vlm_rcp_seed7.json
python -B scripts/industrial_kitting/visualization/plot_industrial_kitting_pilot_convergence.py --output-dir results/industrial_kitting/reproduction_figures
python -B scripts/industrial_kitting/human_baseline/evaluate_industrial_kitting_human_baseline.py --check-only
python -B scripts/industrial_kitting/human_baseline/analyze_industrial_kitting_human_baseline.py --evaluated results/industrial_kitting/human_baseline/evaluated/human_baseline_evaluated_v2_p07_replaced.json --output-dir results/industrial_kitting/reproduction_human_analysis_v2
python -B -m pytest -p no:cacheprovider --basetemp <new-empty-temporary-directory> tests/test_industrial_kitting_runner.py tests/test_random_resume.py tests/test_vlm_resume.py tests/test_industrial_kitting_protocol.py tests/test_industrial_kitting_rcp.py tests/test_industrial_kitting_collision_sync.py -q
```

Human canonical analysis should be invoked with the V2 evaluated input and a new output directory; see the CLI help. The evaluator default remains V1 for historical compatibility. The replacement tool remains available for provenance/reproduction; both evaluated versions are retained.

## Review and validation

Scripts were relocated without staging. Only runner path references and the VLM resume fixture/test are changed in tests; no test is removed. The fixture contains synthetic data and never reads an ignored pilot JSON. Core, CAD assets, robot models, historical benchmarks and all results remain unchanged. Staging, commit and the annotated tag were authorized by the user on 2026-10-07.


Validation on 2026-10-07: 114 tests and 2 subtests passed (39.18 s) in the focused suite above. Runner CLI, read-only P07 replacement provenance and RCP diagnostics passed. All 26 relocated scripts parse successfully; git diff --check passed. SHA-256 tree comparisons confirmed unchanged core, assets, legacy, reference implementation and results.

The broader tests/ run was stopped after the temporary-directory permission problem was identified; no full-suite pass is claimed. Existing __pycache__ directories were removed. Removal of .pytest_cache remains blocked by Windows access-denied errors, including an ownership-recovery attempt; the directory remains explicitly ignored. At the validation checkpoint, no staging, commit or tag had been performed.

Verification status:
- Relevant suite: 114 tests and 2 subtests passed.
- Full suite not run because of a temporary Windows permission issue.
- .pytest_cache remains ignored and does not affect the frozen source tree.