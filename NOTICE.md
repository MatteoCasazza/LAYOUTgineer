# Component notice - UR closed-form analytical kinematics

## Scope and evidence

This notice accompanies src/thesis/kinematics/ur5e_analytic_ik.py, its public import alias layoutgineer.kinematics.ur5e_analytic_ik, and every version of that component contained in this repository's Git history.

The component uses closed-form UR analytical kinematic expressions corresponding to the published ur_kinematics reference by Kelsey Hawkins (ROS-Industrial universal_robot). Five normalized expressions, intermediate identifiers and coordinate conventions correspond. The author cannot establish whether this resulted from independent derivation or an adaptation. Direct copying, the actual revision consulted, and whole-solver behavioral equivalence are NOT asserted.

To preserve the applicable rights and conditions for any corresponding upstream-derived material that may be present, the upstream copyright, complete BSD conditions and disclaimer are supplied conservatively in [LICENSES/ur_kinematics-BSD-3-Clause.txt](LICENSES/ur_kinematics-BSD-3-Clause.txt). This acknowledgement does not assign all original Python implementation/contributions to the upstream author and does not license the entire framework as BSD.

## Reference and copyright

Upstream: ros-industrial/universal_robot, ur_kinematics. Author acknowledged: Kelsey Hawkins. Copyright (c) 2013, Georgia Institute of Technology. All rights reserved.

Reviewed reference revision: 39ad110d8f2e8f66856a201cca88aa7a7025e3eb (2026-07-20). Earliest observed implementation/header revision in that path history: e1b5f2dc6dc212cb171bd8c5bb64bba4f8c39555 (2013-05-24). The complete relevant BSD notice is textually identical after removing comment decoration and normalizing whitespace in those two headers. The reference revision is an evidence pin, not a claim that it was the revision actually used for local development.

Primary sources:

- https://github.com/ros-industrial/universal_robot/blob/39ad110d8f2e8f66856a201cca88aa7a7025e3eb/ur_kinematics/src/ur_kin.cpp
- https://github.com/ros-industrial/universal_robot/blob/39ad110d8f2e8f66856a201cca88aa7a7025e3eb/ur_kinematics/include/ur_kinematics/ur_kin.h
- https://github.com/ros-industrial/universal_robot/blob/e1b5f2dc6dc212cb171bd8c5bb64bba4f8c39555/ur_kinematics/include/ur_kinematics/ur_kin.h

## Distribution and historical Git coverage

The copyright notice, conditions and disclaimer accompany the complete source/Git-history distribution at the delivered main tip. The checked historical component has one unique blob. No solver or old commit is changed. The notice applies to that historical blob wherever present; older snapshots may predate this notice and must not be exported/redistributed independently without carrying this NOTICE and the full license text alongside them.

For source redistribution retain the copyright, conditions and disclaimer with the component. For binary redistribution reproduce them in documentation or other accompanying materials. Do not use the institution/contributors' names to endorse or promote derived products without specific prior written permission. Wheel/sdist metadata explicitly includes this notice and full license. Any future isolated historical snapshot, bundle or binary must preserve the same accompanying notices; no earlier wheel/sdist is uploaded by this private bootstrap.

Project-wide licensing remains unchanged (LicenseRef-Proprietary metadata; no open-source license selected). Other third-party rights are not overridden. See [the resolution evidence](docs/release/phase5/notice_resolution.json) and [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
