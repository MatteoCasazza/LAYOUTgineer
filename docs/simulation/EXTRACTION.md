# Case2 operational extraction

Old-to-new symbol mapping and AST fingerprints are in extraction_map.json.
35 functions/classes were extracted; 29 bodies have exactly identical ASTs.
Six declared exceptions are resource-boundary or worker CLI/reference namespace
plumbing, not geometry, threshold, release, planner or Boolean algorithm changes.

home.py owns robot HOME/mapping and measured contact queries; release.py owns
exact-goal release and exact-pose cache; release_contact.py owns P1 terminal-lip
qualification; cad_primitives.py owns lazy two-order CAD primitives; cad_worker.py
owns STEP provenance and IPC loop. p1_fallback.py / p3_fallback.py retain their
separate historical target scopes. cad_reference.py keeps the SAME frozen sweep
inputs; it does not fabricate missing historical reports. Case1 is not merged.

Simulation resources and private loading are separate modules. Private home
instances remain independent: backend-local base_poses changes bind to that
instance's function globals, not a shared imported singleton. This invariant has
an explicit test. Core backend path references now name library modules directly.
Old diagnostic paths still route to private library modules for compatibility.
Diagnostic scripts import/reexport operational implementations; two legacy CAD
launch wrappers remain CLI entry points, not sources of Boolean/physics logic.
The preview base_poses literal bridge remains for old AST readers; current
capability frames read the library's identical literal instead.

Provenance includes new simulation source files in capability-frame and runtime
identity inventories. This necessarily changes CURRENT source/profile hashes;
scientific profile fields remain equal to the frozen reference. Strict historical
runtime/manifest compatibility is NOT claimed; no pin is rewritten or checkpoint
validator relaxed. New native source inputs are not silently omitted from hashes.

Offline tests cover AST identity, real input checksums, private namespace binding,
contact threshold boundaries, null distances and Boolean call order using fakes.
They do not certify actual Bullet loading, CAD subprocess execution, performance
under wall budgets, full-cycle equivalence or checkpoint recovery. Those need
separate qualified execution scope. No native CAD/simulation was run here.
