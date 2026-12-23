# Configuration reference

Current planning configuration uses `layoutgineer_run_config_v1`. It does not replace historical protocol loaders or silently change their defaults.

```json
{
  "schema": "layoutgineer_run_config_v1",
  "benchmark": "industrial-kitting",
  "method": "random",
  "seed": 7,
  "budget": 3,
  "protocol": "offline_example_v1",
  "output": "draft-plan.json",
  "provider": {}
}
```

Precedence is default < JSON file < environment < explicit CLI override. File-relative `output`, `resource_config`, `resource_root` are anchored to the file directory; CLI-relative paths use the invocation directory. Environment paths must be absolute. No username/Desktop/Conda name is inferred. Duplicate keys, non-finite numbers, unknown fields, boolean seeds and nonpositive budgets are rejected.

| Field | Default | Environment |
| --- | --- | --- |
| benchmark | industrial-kitting | LAYOUTGINEER_BENCHMARK |
| method | random | LAYOUTGINEER_METHOD |
| seed | null; required for a plan | LAYOUTGINEER_SEED |
| budget | null; required for a plan | LAYOUTGINEER_BUDGET |
| protocol | null; required for a plan | LAYOUTGINEER_PROTOCOL |
| output | null; required for a plan | LAYOUTGINEER_OUTPUT |
| resource_config | null | LAYOUTGINEER_RESOURCE_CONFIG |
| resource_root | null | LAYOUTGINEER_ROOT |
| provider | empty object | No automatic secret import |

Methods are random, ga, vlm, gaindustrial; gaindustrial is Case2-specific. Accepted method/protocol strings describe a draft proposal and do not establish executable qualification. Provider public fields are name, model, temperature, api_max_attempts, api_retry_seconds, key_environment. Store the environment VARIABLE NAME only, never a key/token value; secret fields are rejected. No credential environment value is read by planning. Historical runners retain their own versioned configuration contracts.

Resource configuration is a separate schema-1 boundary. Root precedence: explicit API roots > category environment > resource JSON > checkout defaults. Specific registered file overrides and their existing environment hooks preserve the Phase4A contract. Configure robots/meshes/CAD/benchmark/inputs/fixtures/output/source/external categories through that boundary, not by modifying a historical checkpoint identity. See RESOURCE_SETUP.md.
