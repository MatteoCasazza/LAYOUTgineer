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
