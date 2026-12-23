# Industrial Kitting

UR5e + Robotiq Hand-E manipulate three CAD components into a tray. The robot base, three source stations and tray each contribute x/y/yaw: 15 variables. Stations are logical source frames; do not invent physical fixtures to repair historical nine-body assertions.

Domain/task/sampling/objective owners are exposed under layoutgineer.benchmarks.industrial_kitting. Native evaluator, sequence validators and byte-pinned numerical owners remain behind compatible thesis imports. [Architecture](../architecture/FRAMEWORK.md), [namespace map](../../config/namespace_migration.manifest.json).

The original evaluator uses analytical IK alternatives, discrete DP and sampled joint segments, not RRT. Industrial release is geometric, not dynamic grasp/drop simulation. Time and area retain the original normalization; negative normalized values are not clamped. Domain acceptance does not guarantee motion feasibility. Motion-infeasible domain-valid layouts may retain diagnostic area with null objective.

Phase4E reproduced the full saved evaluation of one final_v1 GA seed7/budget100 reference (result SHA-256 39f7d64d5bd1924bf9b5e444a78989d0c0ab787963668294b928b5df75546e54). This is a technical reference, not a new GA run, replicated comparison or proof of its producing revision.

Offline use: deterministic sample and schema/domain check with core extra. Native use: external URDF/meshes/CAD/reference input, exact qualified parameters and documented runtime CWD. The historical V2 guard retains 13 inherited mismatches and blocks that identity. [Protocols/results](../reproducibility/RESULTS.md).
