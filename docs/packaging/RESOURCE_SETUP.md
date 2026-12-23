# External resource setup

The unchanged `config/resources.manifest.json` registers 122 inputs with category, relative path, reference SHA-256, groups and provenance. Local robot/CAD meshes, experimental inputs and several fixtures are intentionally outside Git/wheel/sdist. Do not substitute assets or publish them before rights review. A source clone alone is insufficient for scientific execution.

Configure a local schema-1 JSON, outside shared configuration if it contains private paths:

```json
{
  "schema": 1,
  "roots": {
    "robots": "local-assets/robots",
    "meshes": "local-assets/robots",
    "cad": "local-assets/cad",
    "external": "local-assets/external"
  },
  "cad_python": "ABSOLUTE_PATH_TO_QUALIFIED_CAD_PYTHON"
}
```

Paths in this example are placeholders: retain the manifest's relative layout beneath each root, or set explicit `files` mappings from registered resource IDs. JSON-relative paths resolve from its directory. Set `LAYOUTGINEER_RESOURCE_CONFIG` to the absolute JSON path and `LAYOUTGINEER_RCP_CONTRACT=fanuc_resources_v1` for the portable Fanuc branch. `LAYOUTGINEER_CAD_PYTHON` is an explicit absolute alternative. Validation reports missing/corrupt IDs and never downloads, substitutes, or regenerates them.

For wheel native compatibility use a NEW Windows wheel-installed venv, not editable/base/original environments:

```powershell
$runtime = layoutgineer resources prepare-runtime --source-root PATH_TO_QUALIFIED_INPUT_WORKSPACE --config PATH_TO_RESOURCE_JSON | ConvertFrom-Json
$env:LAYOUTGINEER_ROOT = $runtime.runtime_root
$env:LAYOUTGINEER_RESOURCE_CONFIG = $runtime.resource_config
$env:LAYOUTGINEER_RCP_CONTRACT = 'fanuc_resources_v1'
layoutgineer resources check
```

This explicit command validates all 122 references before writing. It copies only registered bytes to the new environment's `Lib` runtime layout and supplies 146 reviewed/hash-checked operational support files. The input workspace is a resource source, never an implicit source-code fallback. Approximately 114 MB of external input data are required for the registered closure; count/hash receipts are authoritative. Different existing bytes cause refusal, not replacement; equal bytes are reused idempotently. Retain failed/incomplete preparations and use a new environment after a conflict.

The adapter preserves literal historical ROOT/file pin behavior with `Lib/src/thesis` and `Lib/src/layoutgineer` NTFS junctions pointing exclusively at code inside the SAME installed venv. No original thesis/Downloads checkout is linked. Windows NTFS and writable new venv are required; non-Windows runtime staging is unqualified. The generated `installed_runtime_receipt.json` is technical provenance, with scientific_execution_qualified=false. Do not edit that flag to authorize a campaign.

Installed offline CLI commands were checked from another working directory. Legacy native Case1 URDF relative loading still requires the explicit runtime `Lib` CWD, as used by the bounded qualifier; arbitrary-CWD native APIs are not claimed. CAD uses the configured separate interpreter with installation-local support. Source/import/checkpoint identities remain distinct from physical asset locations.
