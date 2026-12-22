# Verified implementation groups

## Group 1: resource boundary and inventory

New files: `src/thesis/resources.py`, `config/resources.manifest.json`,
`config/resources.example.json`, `tests/migration/test_resources.py`, and this
portability documentation. `.gitignore` adds machine-local config/external assets.
The static audit records source locators against cb01614; executable path
candidates are explicitly distinguished from documentation and comments. Static
regex/AST scanning does not prove runtime branch reachability.

Callers: new resource CLI and explicit ResourceManager users only. Dependencies:
Python standard library. Existing scientific signatures, call sites and pins are
unchanged. Group 1 tests cover relocated CWD, precedence, checksums, missing
resources, invalid manifests/configuration, output non-overwrite and traversal.
The first attempt exposed one erroneous new test assumption about the config
root; the test fixture was corrected. No existing assertion was changed.

## Group 2: explicit bindings and environment constraints

New `src/thesis/portable.py` prepares unchanged explicit parameters for
`PyBulletCycleSession`, `PyBulletSingleTaskBatchValidator`, and
`PartPairCADWorker`; it never enters a scene or starts the worker. `robot_config`
returns a dataclass copy changing only the verified URDF location and verifies
all 20 embedded mesh references. It does not patch the industrial scene loader,
which still reads the historical global robot config. Callers must explicitly
choose these new boundaries; historical direct callers stay unchanged.

Dependencies: resource manager + stdlib; legacy modules are lazy imports.
Environment specs/pins were read from actual installed metadata and compared
with the preserved Phase3A environments and historical YAML. No installation.
New tests use real URDF/mesh bytes for relocation/corruption and fake constructors
for parameter forwarding (no claims of simulated behavior). 33 targeted tests
passed, including all 27 Group 1 tests. All 122 configured resource hashes passed.
The bootstrap .gitignore append was normalized to LF after a whitespace check
reported CRLF on newly added lines; no scientific file was normalized.

## Group 3: portable offline execution and configuration qualification

Changed `tools/run_offline_baseline.py` accepts fresh output, different CWD,
explicit forbidden roots and separate fixed resource-test selectors. Original
193 scientific selectors and two skip reasons are unchanged; selectors become
absolute only on the command line. The runner uses sys.executable, not a username
or environment name, and adjusts only its child environment. The guard now
blocks reads/listings of multiple forbidden trees and retains native/provider,
network, subprocess and imported-input write barriers. No scientific test was
changed. New pure tests qualify command construction and root exclusion.

ResourceManager additionally rejects ill-typed configuration/manifest metadata
with ResourceError. Native environment identity is corrected to actual Conda
`ocp`, with explicit main/CAD Conda version/build specs. New guard/CWD run:
45 resource/runner tests passed. Full qualified baseline from C:/Windows/Temp:
440 passed, 2 skipped, 3 subtests passed (150.62s); no guard events. The starting
pre-change rerun was 440/2/3 (162.32s). All 480 imported paths remain byte-identical
in the active repository AND original thesis against Phase3A references.

## Group 4: Git checkout byte fidelity

The first independent clone stopped at preflight: default Git EOL conversion
changed tracked import bytes, including two registered JSON configurations.
All mismatches were proven EOL-only against the active checkout. No asset copy or
scientific tests were launched there. `.gitattributes` now disables EOL conversion
for source, scripts, tests/fixtures, the historical fixture document and original
environment YAML. Working scientific files stay unchanged. This is a repository
transport fix; no pin is rewritten to accept altered content. A fresh clone will
be compared against all tracked imported hashes before qualification.

## Group 5: Windows long-path test invocation

The second clone passed resource preflight and all 45 targeted tests. Launching
193 absolute baseline selectors in its longer path hit Windows CreateProcess
error 206 before pytest started. The runner now writes the unchanged ordered
selectors to a fresh argument file, using pytest's supported @file input
(qualified pytest 9.1.1). Launch failures also get an explicit receipt. A targeted
test verifies complete ordered selector preservation and refusal to overwrite
an argument file. No scientific assertion or nodeid selection is modified.
