# Known limitations

- Windows/Python 3.10.20 is the main qualified target; native CAD uses separately configured Python 3.11.16. Other platforms and fresh full dependency solves remain unqualified.
- External resource rights/privacy review is incomplete. Wheels/sdists intentionally omit robot/CAD models and historical data. No public release/license grant is implied by packaging.
- 53 modules are migrated; pinned numerical/native/evaluator/state owners remain in the compatibility namespace. Mixed package paths and literal filesystem runtime adapters are deliberate, documented transitional constraints.
- Installed native compatibility requires a new writable Windows venv, NTFS junction support and explicit resource staging. Arbitrary-CWD native URDF operations are not qualified; the compatibility launcher sets the runtime CWD.
- Three historical scene/object-ID, nine-body and station-position assertions remain failed, outside the qualified offline allowlist. They were not changed for a PASS. The excluded cylinder check remains unqualified.
- Case2 P1/N09 remains inconclusive (path_search_exhausted/task_max_wall_time_s), with no completed installation and canonical M/A/J null. Do not infer impossibility or resume it automatically.
- Dual smoke, native robot loading/FK/IK/collision and CAD IPC do not qualify a complete persistent cycle, hardware safety or continuous mathematical collision freedom.
- The historical Case1 V2 freeze still has 13 inherited mismatches. No current CLI runs that protocol. Draft current contracts are non-executable and not compatible with historical resume.
- Provider requests, uncertainty/retry semantics and paid services were not exercised. A synthetic RNG/checkpoint example does not validate scientific run reproducibility.
