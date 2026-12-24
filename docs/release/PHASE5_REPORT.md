# Phase5 - Private GitHub bootstrap suspended on a specific provenance finding

Date: 2026-12-24. Approved starting HEAD: 3e73b1e. Private creation/push was authorized conditionally on sharing checks. The user explicitly required publication to stop if a concrete historical or third-party-derived-code issue emerged. That stop instruction is active: no repository, remote configuration, invitation or push was performed.

## 1. Actual repository URL

None: no repository was created. Authorized target is MatteoCasazza/LAYOUTgineer. An authenticated GET returned 404 before creation; no pre-existing remote repository was modified.

## 2. Visibility

No remote visibility exists to verify. PRIVATE remains the only authorized creation setting. There was no POST/PATCH/PUT remote mutation and no public repository creation.

## 3. Published branch

None. Local branch remains main; no checkout, reset or branch change occurred. Only that branch is authorized for eventual normal push; no force/all/mirror push.

## 4. Local and remote commit SHA

Remote SHA: not applicable. Source audit was performed at 3e73b1ee627f4943d15fa60a0959fb22c9f9e292. A subsequent local-only documentation/citation commit records this report and the finding. Resolve its exact SHA with git log -1 -- docs/release/PHASE5_REPORT.md. Scientific library, scripts/configs/tests and byte-pinned owners remain unchanged.

## 5. Commits transferred

Zero. All 37 commits reachable from the approved pre-update main were examined: 1005 unique blobs, including 555 historical source-blob versions. Existing author/committer metadata sharing is explicitly approved by the owner; values are not copied into reports. New local documentation does not rewrite any existing commit.

## 6. Repository size

Remote size: not applicable. Approved local snapshot before these documentation changes: 812 tracked files and 12,351,537 logical bytes, distinct from ignored assets/build/test outputs. No historical blob exceeds 5 MiB. Largest historical object is the retained resource-dependency audit (1,998,041 bytes), not a binary archive. No backup/archive/wheel/sdist was staged for upload. Closing local size/HEAD is recorded under outputs/phase5/closing_local_state.json; these are logical contents, not NTFS physical allocation or backup capacity.

## 7. Security and provenance checks

Existing local Git Credential Manager authentication was used without installing gh, starting a login or exposing tokens. GitHub API identifies MatteoCasazza, matching the authorized owner. Credentials were held only in process memory for read-only identity/target requests; no credential values were saved in evidence.

[Security summary](phase5/security_summary.json) records zero high-confidence secret detections and 30 reviewed false-positive pattern hits for the source/history-only scan (the earlier 35-hit audit additionally scanned artifacts). This is not a guarantee of universal absence of confidential data.

[Whole-history content/provenance check](phase5/history_content_and_reference_comparison.json) examines all reachable main blobs for excluded root paths, model/CAD/archive/key/binary asset extensions and byte hashes of 114 registered excluded inputs. No forbidden path or exact excluded-asset byte match was found. Original campaign result/checkpoint files remain local; tracked synthetic fixtures and generated technical qualification receipts are distinct and may contain reference candidates/metrics as documented, not the original campaign archives.

The user confirms active code is original and VLMgineer is primarily scientific inspiration. Comparison with 47 preserved VLMgineer Python reference files found no substantial exact whole-file, >=50-node function-AST or >=12-significant-line/300-character block matches in 438 current candidate files or 555 historical source versions. This bounded evidence cannot prove independent authorship across all possible sources.

A targeted analytical-IK follow-up found five normalized expression correspondences with ROS-Industrial ur_kinematics (x04x, x04y, p13x, p13y, q4), plus matching coordinate conventions/identifiers. The upstream header records a BSD agreement, author Kelsey Hawkins and copyright 2013 Georgia Institute of Technology. No corresponding local component notice/provenance record was identified. [Exact finding](PHASE5_IK_PROVENANCE.md) and [commit-pinned comparison](phase5/ik_comparison.json) document it. This is a concrete provenance/attribution question, not proof of copying/infringement or full solver equivalence. Publication is suspended, not silently fixed or approved.

## 8. GitHub Actions and remote presentation

Not started: no remote/push exists. No workflow failure or PASS is claimed; no badge was added. Existing asset-free workflow is unchanged. Remote README, folders/links, Mermaid, citation display, description/topics and commit history cannot be checked before creation; they remain unperformed rather than reported as success.

Locally, official citation YAML parses and allowed/required root/reference fields were checked against the retrieved official CFF schema. Full jsonschema validation was not run because that validator is absent; no dependencies were installed into any environment. Ten installed-base release checks pass after README/citation edits; scientific src/scripts/config/tests diff is empty. The 682-test/2-skip/3-subtest approved scientific offline baseline is carried unchanged, not represented as a new Phase5 run. No native simulation or VLM request was executed.

## 9. Materials remaining local

Original thesis repository; original robot/CAD/mesh/Fanuc resources; original results, manifests/checkpoints and participant archives; actual render/video files; local caches/builds/wheels/sdists/backups; credential stores; diagnostic upstream source snapshots under ignored outputs/phase5/upstream_review/. No collaborator invitation occurred; Christian's GitHub username remains unknown.

Official thesis metadata is completed in CITATION.cff and README: Matteo Casazza; Politecnico di Milano; Master's degree in Mechanical Engineering; 2026, academic year 2025-2026; advisor Prof. Andrea Maria Zanchettin; co-advisors Christian Cella, Marco Faroni, Prof. Paolo Rocco. Academic roles are explicitly separate from software and future article authorship. No DOI/ORCID/article reference or project-wide open-source license was invented. Version remains 0.1.0.dev0, with no tag/formal release.

## 10. Decision needed to resume; public-release limitations

Clarify whether the local analytical IK is an independent derivation or an adaptation/translation of ur_kinematics or another reference. If independent, record the actual mathematical/source provenance without falsely labeling it copied. If adapted, confirm origin and approve a component-specific attribution/applicable notice for the selected distribution/history; this does not license the entire framework as BSD. Do not edit the pinned solver, change scientific hash guards, alter methodology or rewrite history as an attribution workaround.

The existing private-code, author-metadata, owner/target, main-only normal push and asset-free CI permissions are already registered; no repeat of those general approvals is requested. Only the specific new provenance issue suspends publication under Task1. Future public visibility, project terms, media/data rights, wider environment/scientific claims and full notices remain separately reviewable. No public visibility change is authorized.


## Authorized resumption after conservative component-notice resolution

The owner subsequently authorized evidence-based component attribution without asserting direct derivation. NOTICE.md and LICENSES/ur_kinematics-BSD-3-Clause.txt preserve the upstream copyright, complete conditions and disclaimer for any corresponding upstream-derived material potentially present, while explicitly retaining lineage uncertainty. The text is identical in relevant 2013/2026 headers after comment-decoration/whitespace normalization. The notice accompanies every historical solver version in the delivered main Git history; old standalone exports must carry it too. No source or old object is edited. Source/binary packaging includes the notices. Ten final installed-base checks pass and every scientific runtime member remains byte-identical to Phase4F. The earlier halt is resolved for the authorized private delivery; the preceding sections record the initial stopped attempt and will be supplemented by actual remote/Actions outcomes.
