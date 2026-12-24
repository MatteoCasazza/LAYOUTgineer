# External researcher walkthrough

This is a staged technical reproduction path. The repository is private at https://github.com/MatteoCasazza/LAYOUTgineer. Obtain access from the maintainer; no collaborator invitation has been issued automatically.

## 1. Obtain code and record identity

Clone the approved source URL, enter its root and record commit/version/artifact hashes. Local qualification clones do not imply a remote exists. No API credentials are required.

## 2. Create and install a NEW environment

On qualified Windows CPython 3.10.20:

```powershell
python -m venv .venv
.venv/Scripts/python -m pip install .
.venv/Scripts/python -m layoutgineer --version
.venv/Scripts/layoutgineer benchmarks
```

Editable development uses pip install -e . in a new environment. Base is stdlib-only; numerical operations need core, native simulation needs simulation plus separate CAD Python3.11.16. [Installation](../packaging/INSTALLATION.md) distinguishes observed pins from an unqualified fresh transitive solve.

## 3. Verify asset-free functionality and examples

Activate the new environment or prefix commands with its Scripts path. Run `python -m unittest discover -s tests/release -v`, `python examples/offline_api.py`, `layoutgineer example --output NEW_DIRECTORY`, and `layoutgineer plan --seed 7 --budget 3 --protocol offline_example_v1 --output NEW_FILE.json`. These are synthetic/non-executable, not campaigns.

The GitHub workflow runs only this asset-free subset, without provider credentials/proprietary assets/physics. Its first hosted run passed all ten checks; actual run evidence is linked in the Phase5 report. It does not replace the research baseline.

## 4. Configure authorized resources

Request only resources permitted for the collaborator, preserve exact manifest hashes/layout and never substitute robot models or regenerate pinned data. [Resource setup](../packaging/RESOURCE_SETUP.md) covers categories, file overrides and explicit CAD interpreter. Run resources check with an absolute resource config; missing/corrupt data is a setup failure, not infeasibility.

For wheel-native compatibility, use explicit prepare-runtime in a NEW installed Windows venv, capture generated runtime root/config and set the documented environment variables. No Downloads/original-thesis fallback is part of the portable path. The input workspace supplies bytes, not library code.

## 5. Run qualified offline research tests

With authorized fixtures/assets and scientific libraries, use tools/run_offline_baseline.py for baseline, resources, simulation, persistence, architecture and packaging, with fanuc_resources_v1, explicit absolute resource config, a different existing working directory and fresh output. [Selectors/scope](../packaging/REPRODUCIBILITY.md). Target: 682 main passes, two existing skips and three subtests, not the entire historical test tree. Some mocked tests still need asset dimensions/input identities.

## 6. Numerical examples and result access

With core, sample one Case1 candidate using explicit seed and check domain. For Case2 use the nominal reference with fanuc_resources_v1. These do not run physics. inspect-result reads selected fields of authorized local JSON without replay. [CLI](../packaging/CLI_REFERENCE.md), [original data access](../reproducibility/RESULTS.md).

## 7. Scoped simulation verification

Use bounded qualification controllers only in their documented disposable setup. Selected gates are test_case2_endpoint_smoke_from_resolver, test_CAD_worker_real_IPC_and_nominal_pair and test_case1_one_frozen_best_layout. They need external registered inputs, numerical/PyBullet libraries and real CAD Python; they do not belong in asset-free CI. Installed qualification uses tools/qualification/run_installed.py with explicit wheel, prepared asset/test workspace and fresh Phase4E output namespace retained by that controller.

Controllers cap a job externally at 300 seconds and cumulative native accounting at 1800 seconds; never lower internal scientific budgets/tolerances to fit. Legacy native Case1 sets runtime Lib CWD. Phase4F does not rerun native physics. Obtain separate authorization if new-platform/full-native work requires another budget. A smoke does not qualify a complete Case2 cycle.

## 8. Interpret evidence

Read [limitations](../packaging/KNOWN_LIMITATIONS.md), [compatibility](../packaging/HISTORICAL_COMPATIBILITY.md), [protocols](../reproducibility/RESULTS.md) and [release report](../release/PHASE4F_REPORT.md). Keep software PASS, native reference equality, historical replay and thesis comparisons separate. Original results require separate authorized access/identity verification; installation is not archive recovery/resume.
