# Developer guide

Begin with PACKAGE_STRUCTURE.md, namespace_migration.manifest.json and the Phase4D responsibility map. Modify only the active LAYOUTgineer repository. Original thesis sources, frozen inputs/results/manifests/checkpoints remain immutable references. Use explicit staging and local commits; do not push or auto-run historical runners.

`layoutgineer._compat` installs a bidirectional finder. A physical current owner wins; otherwise the current spelling aliases a retained legacy owner. `AliasLoader.create_module` returns the existing owner module; no second scientific implementation executes. Package path extensions expose retained legacy children without copying them. Test both import orders in fresh processes, monkeypatch visibility, class identity and multiprocessing spawn when modifying routing. Reflection location of migrated classes intentionally differs.

Literal source/model pins must not be moved or rehashed casually. The FK bridge reexports the byte-pinned owner. The source-location helper in architecture tests resolves wrappers only to find the implementation; it does not relax frozen function-body assertions. Keep provider execution out of strategy modules and CLI transport out of the domain.

Packaging `setup.py` builds operational compatibility templates from 146 explicit files in runtime_support.manifest.json, failing on hash drift. They contain own operational code and the unchanged historical freeze document, not external assets. Do not widen this allowlist with a repository glob. Runtime preparation is explicit, immutable, local to a dedicated installed venv and independent of code in the asset source workspace.

For code changes run the pertinent selected suite, then all 644 historical-qualified plus Phase4E tests. Preserve failed receipts. Build in an isolated output; inspect wheel/sdist members, forbidden data and absolute private paths before sharing. Only synthetic trusted fixture pickles may be used in examples. Source metadata changes require artifact identity recording even when executable payload is identical.

No new run/recovery CLI may be introduced until a versioned executable scientific contract has been qualified separately. Tests/mocks qualify logic; native references qualify only their actual inputs and scopes. See the Phase4F proposal for release preparation gates.
