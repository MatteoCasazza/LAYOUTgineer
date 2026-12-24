# Third-party notices and unresolved rights

This records evidence and outstanding review. It does not select an open-source license for LAYOUTgineer, grant redistribution rights or resolve ownership. Metadata remains LicenseRef-Proprietary for the existing private development package. [Release gates](docs/release/READINESS.md).

| Component | Verified evidence | Outstanding decision |
| --- | --- | --- |
| Thesis-derived code/docs | Owner confirms private sharing of original thesis code with Christian; official academic credits supplied | General private-code permission resolved; public terms remain separate; specific IK item below remains open |
| VLMgineer reference | Scientific inspiration per owner; no substantial exact Python reference matches in the bounded current/history comparison; local MIT badge is not treated as a grant | No concrete VLMgineer copy identified in this comparison; do not infer universal independent authorship or conflate the separate UR solver finding |
| Analytical IK / inherited numerical code | Byte-pinned source unchanged; five normalized expressions match ROS-Industrial ur_kinematics; upstream header has BSD agreement and Georgia Tech copyright | Resolved for authorized private delivery by conservative component acknowledgement and full BSD notice accompanying source/history and packaging; direct lineage remains uncertain; see NOTICE.md |
| UR5e / Robotiq Hand-E models | Original hashes and local-only registry | Manufacturer/upstream package attribution and mesh/URDF redistribution terms |
| Fanuc CRX-10iA/L URDF/visual.zip | Explicit registered original hashes, external-only | Source/license and derivative collision-model permissions |
| Kitting / electronic-control-box CAD | Versioned original hashes | Author/source ownership and permission for CAD/mesh/render sharing |
| Main dependencies | Local installed metadata and actual notice hashes | Review direct/transitive/bundled-library obligations for chosen delivery |
| Separate CAD environment | Preserved Python3.11/CadQuery/OCP provenance | Separate native/transitive license review; no inferred pip equivalence |
| Media and participant data | Original provenance retained; no media/data copied | Approve render derivation/captions, consent/anonymization and access policy |

The public [VLMgineer repository](https://github.com/vlmgineer/vlmgineer) API returned license=null and a main/LICENSE request returned 404 during read-only verification on 2026-12-23. This is a narrow observation, not proof no license exists elsewhere or a legal conclusion. The local README claim and original snapshot hash are in [initial review](docs/release/initial_scan_review.json). No upstream code/model is newly vendored by this phase.

[Dependency evidence](docs/release/dependency_licenses.json) records 13 installed direct distributions and actual notice-file hashes, plus 48 active main transitive distribution metadata records and eight selected CAD Conda declarations. Observing declared licenses is distinct from verifying all redistribution obligations. Numerical wheels may bundle other libraries.

## Decisions for Christian and supervisors

Private original-code sharing, existing author metadata and official thesis/academic credits are confirmed by the owner in Phase5. The immediate remaining decision is the specific UR5e IK provenance/notice issue. Public project terms, permitted robot/CAD/render/data distribution and future article authorship remain separate decisions; assets/data stay excluded. Existing history is preserved, not rewritten.


## Phase5 owner confirmation and specific follow-up

The owner confirms private sharing of original thesis code with Christian Cella and permits existing author metadata subject to historical-content checks. VLMgineer is primarily scientific inspiration; the bounded current/history comparison found no substantial exact Python reference matches. This does not assert universal authorship proof.

The previously generic analytical-IK provenance item now has a [specific ROS-Industrial correspondence finding](docs/release/PHASE5_IK_PROVENANCE.md). The upstream header's BSD notice is verified, but local independent derivation versus adaptation and the appropriate component notice must be clarified before publication. No project-wide license is selected, no upstream source is newly vendored and the byte-pinned local solver is unchanged. Earlier table observations are historical evidence, not a repeated request for the owner's already-confirmed private-code or author-metadata permission.


## Authorized conservative notice resolution

The owner does not recall direct lineage and authorized evidence-based component attribution without asserting derivation. [NOTICE.md](NOTICE.md) records that uncertainty and the exact local component/import alias; [the complete upstream notice](LICENSES/ur_kinematics-BSD-3-Clause.txt) preserves copyright 2013 Georgia Institute of Technology, all BSD conditions and disclaimer. Kelsey Hawkins is acknowledged for the upstream reference, not declared co-author of the whole local implementation. License text is unchanged in the reviewed 2013/2026 headers. This notice accompanies all historical versions in the delivered main Git history; old standalone exports/binaries must carry it too. Source/binary packaging includes both files explicitly. No numerical source or historical object is edited, and no project-wide open-source license is selected. This resolution supersedes the earlier hold paragraphs, which remain evidence of the preceding review.
