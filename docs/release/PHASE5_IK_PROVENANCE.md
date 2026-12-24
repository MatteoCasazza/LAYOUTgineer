# Phase5 specific UR5e analytical-IK provenance finding

Status: PUBLICATION HOLD under the user's explicit stop-on-concrete-finding instruction. No GitHub repository, remote configuration or push was performed. Existing GitHub credentials successfully identify MatteoCasazza; target GET returned 404.

## Observed correspondence

Local file: src/thesis/kinematics/ur5e_analytic_ik.py, solve_ee_link_ik, lines 189 onward. It is an unchanged byte-pinned scientific owner.

The local solver's coordinate rearrangement and distinctive intermediate identifiers correspond to ROS-Industrial ur_kinematics. Five right-hand-side expressions have identical normalized Python ASTs against the C++ expression text, with only parameter-case/math-qualifier/branch-suffix normalization. This is stronger than common API/function-name similarity, but is NOT proof of copying, copyright infringement or complete solver behavioral equivalence. Mathematical identities and independently derived implementations can coincide; the author must clarify the actual provenance.

| Identifier | Local line | Upstream line | Normalized expression equality |
| --- | --- | --- | --- |
| x04x | 324 | 387 | true |
| x04y | 345 | 388 | true |
| p13x | 354 | 389 | true |
| p13y | 377 | 391 | true |
| q4 / q4[0] | 447 | 412 | true |

## Commit-pinned primary sources

- [Upstream implementation](https://github.com/ros-industrial/universal_robot/blob/39ad110d8f2e8f66856a201cca88aa7a7025e3eb/ur_kinematics/src/ur_kin.cpp).
- [Upstream header and license](https://github.com/ros-industrial/universal_robot/blob/39ad110d8f2e8f66856a201cca88aa7a7025e3eb/ur_kinematics/include/ur_kinematics/ur_kin.h).
- [Package metadata](https://github.com/ros-industrial/universal_robot/blob/39ad110d8f2e8f66856a201cca88aa7a7025e3eb/ur_kinematics/package.xml).

The header records author Kelsey Hawkins, copyright 2013 Georgia Institute of Technology and a BSD license agreement with source/binary notice conditions and a non-endorsement clause. Package metadata has broader BSD/Apache-2.0 declarations; do not infer one blanket license for every component. No corresponding component-specific source/notice attribution was located in the examined local scientific file and existing third-party notice record. The previously generic IK provenance question now has a specific upstream reference to resolve.

[ik_comparison.json](phase5/ik_comparison.json) records exact commit, hashes, normalization and locators, without copying upstream source/license bodies into the repository. Public source snapshots used for analysis remain ignored under outputs/phase5/upstream_review/.

## Required clarification

1. If this is an independent derivation/implementation, record the actual mathematical reference and provenance. Do not falsely label original code as a copied adaptation.
2. If adapted/translated from ur_kinematics, confirm that origin and approve a component-specific attribution and applicable full notice/conditions, covering the selected distribution/history. This does not select an open-source license for the whole framework.
3. Keep the pinned solver, model hashes, objective/evaluator behavior and historical results untouched. Do not rewrite history to hide the original missing notice or replace the solver to obtain a publishing PASS.

This finding is separate from VLMgineer: comparisons against its 47 preserved Python files found zero substantial exact matches in 438 current candidate files and 555 historical source-blob versions. That bounded result supports the user's originality statement but cannot prove universal independent authorship.

Private sharing of original code and existing author metadata was already confirmed; no repetition of those general approvals is needed. Publication resumes only after this component-specific clarification is resolved.


## Resolution authorized after the initial hold

The owner confirmed uncertainty about direct lineage and authorized component-specific copyright/attribution/notices on evidence, without asserting unsupported derivation. Private redistribution is prepared with [NOTICE.md](../../NOTICE.md) and the [full BSD text](../../LICENSES/ur_kinematics-BSD-3-Clause.txt), applicable to any corresponding upstream-derived material that may be carried. The earlier origin is not reconstructed or claimed. Historical source is one unchanged blob; complete notices accompany the delivered Git history and source/binary distributions. Older standalone snapshots must not be redistributed without those accompanying notices. See [notice_resolution.json](phase5/notice_resolution.json). No scientific code or history rewrite is needed. The initial hold is resolved for the authorized private delivery on this conservative basis; earlier findings remain preserved.
