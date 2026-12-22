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
