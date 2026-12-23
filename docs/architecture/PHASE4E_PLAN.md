# Proposed Phase 4E: packaging, CLI and namespace migration

This proposal requires approval. No packaging installation, CLI execution,
namespace rename, campaign or public release is authorized by this document.

## Goal and preflight

Make the qualified framework installable and approachable while preserving the
`thesis` compatibility surface, historical JSON/source identities and native
resource provenance. Begin from the final Phase4D commits and recorded receipts.
Freeze expected imports, public signatures, 568 previous + 76 Phase4D tests,
resource manifest, licensed/external assets, native fixtures and environment.
A wheel is not yet claimed executable: private script loads and file-relative
resource/literal paths must be inventoried and deliberately packaged or retained.

## Stages and concrete gates

| Stage | Work | Verification / exit criterion |
|---|---|---|
| E0 | Inventory static/dynamic imports, canonical/legacy aliases, required configs/CAD/mesh/script paths and source-pin readers | every required runtime path classified as packaged, external or unsupported; no guessed fallback |
| E1 | Add pyproject build metadata with scientifically compatible optional dependency groups; build artifacts in fresh output | inspect wheel/sdist contents, license exclusions and dependency metadata; no original environment installation |
| E2 | Install into a NEW isolated environment with approved dependencies; prove imports outside checkout/CWD | qualified import tests from wheel, no sibling thesis/Downloads/editable-source leak; registered external asset checks |
| E3 | Introduce a non-executing-by-default CLI for resource validation, environment/audit info and explicit offline qualification | --help and validation commands launch no physics/API/campaign; errors identify missing resources; outputs must be explicit/fresh |
| E4 | Design `layoutgineer` namespace ownership and a tested `thesis` compatibility bridge, one package at a time | old/new object identity, monkeypatch/import/pickle introspection tests; no duplicated modules/global registries; source identities explicitly versioned |
| E5 | Move remaining operational private helpers only when package data/resource roots are explicit | unchanged algorithm/prompt/config byte contracts and native worker IPC/frame checks; no diagnostic fallback |
| E6 | Qualify installed artifact with all offline tests and bounded native Case1/dual-robot scope | exact reference evaluation, no protected input drift, explicit unsupported historical resumes and complete-cycle limits |
| E7 | Review release readiness, docs and artifacts separately | private local review first; no public GitHub publication or asset redistribution without explicit approval |

Do not start by globally replacing `thesis` strings: runtime source IDs,
module aliases, checkpoint backend labels, historical source references, private
module names, JSON fixture provenance and pickle paths need different treatment.
The literal UR5e kinematics source is also pinned by preflights: a future split
requires a separately versioned pin contract, not an updated historical checksum.
Canonical aliases currently rely on sys.modules identity; two independently
imported implementations under new/old namespaces would break patch/registry/class
identity. Qualify import order in separate bounded processes before switching.

## CLI boundaries

First expose safe diagnostics and validation, with explicit resource config and
category roots. Retain historical runner invocations as documented/versioned
entry points; do not make `resume` or a default command select an old campaign.
Later scientific commands require explicit protocol, seed/budget/output and
separate authorized native/API cost limits. Unknown intents are never retried by
a generic CLI. Config migration must not normalize old scientific conditions.

## Compatibility and provenance

Separate data schema/version, logical experiment identity, source implementation
hashes and physical package/resource locations. A wheel and namespace move change
software identity; preserve strict old readers and frozen source snapshots.
New opt-in provenance envelopes or historical conversion need separate approval;
never rewrite a pinned manifest or make an old hash check permissive. Archived
RCP source reference strings need versioned treatment, not silent replacement.

The 122 registered resources include local-only assets/inputs. Include only files
with established redistribution rights; external manifest/hash validation remains
supported. Do not bundle Conda interpreters, original results/checkpoints,
credentials, recovery keys or large CAD/mesh archives into distribution artifacts.
Environment pins are observations from qualified installations; a clean lock or
new Python/native-version matrix requires actual independent verification.

The historical Case1 V2 48-file freeze gate is not operational against the
migrated tree: 13 source paths now contain aliases. Keep its checks unchanged.
Before exposing that campaign via a new CLI, choose explicitly between preserved
historical source execution and an opt-in NEW provenance/protocol version with
canonical source closure. Never just replace the 13 checksums or hash wrappers
while omitting their implementation files. This is a separate approval decision,
not a packaging side effect.

## Tests, rollback and approval decisions

Keep each stage as a small local commit after pertinent verification. Retain
legacy selectors/assertions and the three historical native scene failures/P1
inconclusive result. Add artifact/import-order/CLI side-effect/resource-root tests
without weakening scientific assertions. Use fresh environments and output roots,
never mutate original environments without approval. Use reviewed additive revert
commits for rollback in the new repository; preserve failed qualification output.

Approval decisions: packaging-first before rename (recommended); supported
Python/platform/environment matrix; dependency installation budget/environment;
which CLI commands to expose first; namespace bridge/pickle compatibility scope;
asset distribution rights; and native/API scope for any later execution commands.
No API transport or campaign qualification is implied by installing the package.
