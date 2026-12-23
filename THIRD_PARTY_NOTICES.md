# Third-party notices and unresolved rights

This records evidence and outstanding review. It does not select an open-source license for LAYOUTgineer, grant redistribution rights or resolve ownership. Metadata remains LicenseRef-Proprietary for the existing private development package. [Release gates](docs/release/READINESS.md).

| Component | Verified evidence | Outstanding decision |
| --- | --- | --- |
| Thesis-derived code/docs | Preserved import provenance; completed-thesis context; no project-wide license grant selected | Author/institution/supervisors confirm ownership, contributor list and permitted private/public sharing |
| VLMgineer reference | Local README names Vision Language Models as Robotic Toolsmiths and links vlmgineer/vlmgineer; MIT badge observed | Establish exact copied/derived scope and applicable notice/license text; a badge is insufficient clearance |
| Analytical IK / inherited numerical code | Byte-pinned source preserved; no header establishes project-wide rights | Determine derivation/authorship and notices before distributing affected source/binary |
| UR5e / Robotiq Hand-E models | Original hashes and local-only registry | Manufacturer/upstream package attribution and mesh/URDF redistribution terms |
| Fanuc CRX-10iA/L URDF/visual.zip | Explicit registered original hashes, external-only | Source/license and derivative collision-model permissions |
| Kitting / electronic-control-box CAD | Versioned original hashes | Author/source ownership and permission for CAD/mesh/render sharing |
| Main dependencies | Local installed metadata and actual notice hashes | Review direct/transitive/bundled-library obligations for chosen delivery |
| Separate CAD environment | Preserved Python3.11/CadQuery/OCP provenance | Separate native/transitive license review; no inferred pip equivalence |
| Media and participant data | Original provenance retained; no media/data copied | Approve render derivation/captions, consent/anonymization and access policy |

The public [VLMgineer repository](https://github.com/vlmgineer/vlmgineer) API returned license=null and a main/LICENSE request returned 404 during read-only verification on 2026-12-23. This is a narrow observation, not proof no license exists elsewhere or a legal conclusion. The local README claim and original snapshot hash are in [initial review](docs/release/initial_scan_review.json). No upstream code/model is newly vendored by this phase.

[Dependency evidence](docs/release/dependency_licenses.json) records 13 installed direct distributions and actual notice-file hashes, plus 48 active main transitive distribution metadata records and eight selected CAD Conda declarations. Observing declared licenses is distinct from verifying all redistribution obligations. Numerical wheels may bundle other libraries.

## Decisions for Christian and supervisors

Confirm project/thesis software ownership, final author names/acknowledgements, institutional requirements, project-wide licensing strategy, upstream derivation/notice scope, robot/CAD/render sharing, collaborator access and participant policy. Decide whether a selected clean release history is appropriate; no history is rewritten here. Rights review gates private distribution as well as future public release.
