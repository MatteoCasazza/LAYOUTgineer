# Historical and explicit Fanuc resource contracts

The preserved case2_rcp_v1.py remains byte-identical to 3fd67fb. Its payload uses
`external:fanuc_crx_10ia_l.urdf`, not the home/Downloads filename, as the external
source identity. JSON canonicalization/fingerprint and all model/math fields are
unchanged. Before helper extraction the entire legacy and relocated profile
were equal, including SHA256 (see rcp_relocation_equivalence.json).

The new RCPResourceContext invokes that SAME trusted function code in a PRIVATE
namespace differing only in FANUC. No globals, legacy function or AST are patched.
It uses Phase4A exact hash validation. Two locations with the same bytes produce
the same profile in a given source revision. Receipt locations are separate from
the canonical prompt payload and are not experimental compatibility certificates.

`LAYOUTGINEER_RCP_CONTRACT=legacy_v1` (default) retains historical external lookup.
`fanuc_resources_v1` explicitly routes fanuc_rcp_context_v2 and reused pilot hash
inventories through configured resources. Pilot inventory keys were physically
path-bound; the portable map has logical external IDs plus an explicit contract
fingerprint. Seven hashes() consumers now distinguish these references from files.
No checkpoint validator is changed to accept old or mixed identities. All source
edits change current source fingerprints: old manifests fail strict checks and
must use the frozen historical revision. No manifest/checkpoint was regenerated.

An initial attempt treating logical keys as files failed; the failure is retained.
The erroneous empty-selector collection also remains documented (zero call
reports). The harness now rejects empty selections before launch. The final
Group1 check passes 18 tests: seven new contracts plus all eleven prior failing
nodes, with Downloads and historical source reads forbidden. No API/physics.

After operational extraction, current implementation/source metadata may change
the profile hash; scientific fields must remain equal to rcp_reference.json.
Never transplant those current hashes into historical results. The legacy source,
original project, Phase4A Git revision and preserved backup remain references.

Offline use: `tools/run_offline_baseline.py --resource-contract fanuc_resources_v1
--resource-config /absolute/config.json ...`. Only the child environment changes.
This resource version is not authorization for a campaign, resume or new prompt
study. Namespace, budgets, proposals, feasibility and physics remain unchanged.
