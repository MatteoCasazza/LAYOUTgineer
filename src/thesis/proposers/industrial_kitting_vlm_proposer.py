import copy
import json

from pydantic import BaseModel

from thesis.benchmarks.industrial_kitting_references import (
    INDUSTRIAL_KITTING_OBJECTIVE_REFERENCES,
)


RESOURCE_NAMES = (
    "robot",
    "station_A",
    "station_B",
    "station_C",
    "tray",
)

SUPPORTED_MODES = (
    "baseline",
    "rcp",
)


class ResourcePoseProposal(
    BaseModel
):
    x: float
    y: float
    yaw: float


class IndustrialKittingCandidateProposal(
    BaseModel
):
    candidate_name: str

    robot: ResourcePoseProposal
    station_A: ResourcePoseProposal
    station_B: ResourcePoseProposal
    station_C: ResourcePoseProposal
    tray: ResourcePoseProposal

    proposal_rationale: str


class IndustrialKittingGenerationResponse(
    BaseModel
):
    optimization_analysis: str
    candidates: list[
        IndustrialKittingCandidateProposal
    ]


def proposal_to_candidate(
    proposal,
):
    """
    Convert one structured VLM proposal into the exact candidate
    representation expected by IndustrialKittingProblem.

    No repair, clamping, rounding, or projection is performed.
    Invalid proposals must be judged by the common benchmark.
    """

    if isinstance(
        proposal,
        BaseModel,
    ):
        data = proposal.model_dump()
    else:
        data = dict(
            proposal
        )

    candidate = {}

    for resource_name in (
        RESOURCE_NAMES
    ):
        pose = data[
            resource_name
        ]

        candidate[
            resource_name
        ] = {
            "x": float(
                pose["x"]
            ),
            "y": float(
                pose["y"]
            ),
            "yaw": float(
                pose["yaw"]
            ),
        }

    return candidate


def compact_parent(
    item,
):
    metadata = item.get(
        "candidate_metadata",
        {},
    )
    evaluation = item[
        "evaluation"
    ]

    return {
        "candidate": item[
            "candidate"
        ],
        "objective": item[
            "objective"
        ],
        "cycle_time_s": evaluation.get(
            "cycle_time_s"
        ),
        "workcell_area_m2": evaluation.get(
            "workcell_area_m2"
        ),
        "T_hat": evaluation.get(
            "T_hat"
        ),
        "A_hat": evaluation.get(
            "A_hat"
        ),
        "candidate_name": metadata.get(
            "candidate_name"
        ),
    }


def compact_failed(
    item,
):
    metadata = item.get(
        "candidate_metadata",
        {},
    )

    evaluation = item[
        "evaluation"
    ]

    return {
        "candidate_name": metadata.get(
            "candidate_name"
        ),
        "candidate": item[
            "candidate"
        ],
        "in_domain": evaluation.get(
            "in_domain"
        ),
        "motion_feasible": evaluation.get(
            "motion_feasible"
        ),
        "failure_reasons": list(
            evaluation.get(
                "failure_reasons",
                [],
            )
        ),
    }

def build_legacy_base_prompt(
    *,
    count,
):
    references = (
        INDUSTRIAL_KITTING_OBJECTIVE_REFERENCES
    )

    return f"""
INDUSTRIAL ROBOTIC KITTING WORK-CELL LAYOUT OPTIMIZATION

You are proposing complete layouts for a robotic pre-assembly / kitting
work-cell.

Return exactly {count} distinct candidate layouts.

TASK

A table-mounted UR5e equipped with a Robotiq Hand-E must execute one
continuous deterministic cycle:

HOME
-> pick component A -> place A in tray slot A
-> pick component B -> place B in tray slot B
-> pick component C -> place C in tray slot C
-> HOME

There is no intermediate HOME reset.

The three components are initially located at three separate stations.
Placed components remain physically present during later task steps.

COMPONENTS

Component A:
- shaft-like cylindrical object
- diameter 0.020 m
- length 0.080 m

Component B:
- collar / spacer-like cylindrical object
- diameter 0.040 m
- height 0.020 m

Component C:
- pulley-like cylindrical object
- diameter 0.045 m
- height 0.015 m

WORK-CELL RESOURCES

Table:
- size 1.20 m x 0.80 m
- fixed
- centered at world coordinates (0.0, 0.0)
- table x extent: -0.60 m <= x <= +0.60 m
- table y extent: -0.40 m <= y <= +0.40 m
- not optimized

All resource x and y coordinates are expressed in this same
table-centered world frame.

Optimized resources:
- robot
- station_A
- station_B
- station_C
- tray

Each optimized resource has exactly three decision variables:
- x
- y
- yaw

Therefore each candidate contains exactly 15 optimization variables.

Station A, B, and C:
- rectangular footprint 0.18 m x 0.14 m

Tray:
- rectangular footprint 0.30 m x 0.20 m
- contains three deterministic slots

Robot:
- table mounted
- circular mounting footprint
- diameter 0.149 m

FOOTPRINT CONTAINMENT

The complete footprint of every optimized resource must remain inside:

-0.60 <= x <= +0.60
-0.40 <= y <= +0.40

These limits describe the table boundary, not the admissible resource-center
range. The resource center must be farther inside whenever required by its
physical footprint and yaw.

For the circular robot footprint with radius 0.0745 m:

-0.5255 <= robot.x <= +0.5255
-0.3255 <= robot.y <= +0.3255

For rectangular stations and the tray, account for their rotated footprint
at the proposed yaw.

Do not place a resource center directly on a table boundary unless its full
physical footprint remains inside the table.

LAYOUT DOMAIN

For every optimized resource:
- yaw must satisfy -pi <= yaw < +pi
- the complete physical footprint must remain on the table

Different optimized resource footprints must not have strict interior
overlap.

Exact boundary contact is permitted by the benchmark.

Do not invent:
- safety margins
- tolerances
- geometric padding
- numerical penalties
- rounding rules

Do not repair or silently modify a proposal after generating it.

The common benchmark evaluator will determine exact domain validity,
kinematic feasibility, collisions, cycle time, and work-cell area.

OBJECTIVE

For feasible candidates minimize:

J = 0.5 * T_hat + 0.5 * A_hat

where:

T_hat =
(T - {references["T_ref_min_s"]!r})
/
({references["T_ref_max_s"]!r}
 - {references["T_ref_min_s"]!r})

A_hat =
(A - {references["A_ref_min_m2"]!r})
/
({references["A_ref_max_m2"]!r}
 - {references["A_ref_min_m2"]!r})

Lower J is better.

Normalization is not clamped.
T_hat, A_hat, and J may be below 0 or above 1.

Infeasible candidates have no objective value.

T is the estimated validated HOME-to-HOME kinematic cycle time.

A is the axis-aligned 2D bounding-box area containing only the five
optimized physical resources:
- robot
- station_A
- station_B
- station_C
- tray

The table and transported components do not independently contribute
to A.

Manipulability is diagnostic only and is not part of J.

OUTPUT

For every candidate return:
- candidate_name
- robot: x, y, yaw
- station_A: x, y, yaw
- station_B: x, y, yaw
- station_C: x, y, yaw
- tray: x, y, yaw
- proposal_rationale

Also return one short optimization_analysis describing the strategy used.

Generate meaningfully different candidates.
Reason about both motion efficiency and compact work-cell layout.
Do not simply repeat the same geometry with tiny numerical changes.
""".strip()



def build_base_prompt(*, count):
    """CAD-correct common prompt prepared for visual_rcp_v2.

    Existing runners deliberately use build_legacy_base_prompt until the new
    campaign is activated separately. No RCP manipulation data is included.
    """
    from pathlib import Path
    from thesis.benchmarks.industrial_kitting_components import (
        get_industrial_kitting_component_spec,
    )

    manifest_path = (Path(__file__).resolve().parents[3]
                     / "assets/industrial_kitting/meshes/mesh_manifest.json")
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    descriptions = (
        ("A", "socket-head cap screw", "M12 x 80; 80 mm is the nominal shaft length, not the overall length"),
        ("B", "DIN 981 slotted round nut", "M30 x 1.5 thread"),
        ("C", "HTD 5M toothed timing pulley", "24 teeth"),
    )
    blocks = []
    for label, identity, nominal in descriptions:
        name = f"component_{label}"
        spec = get_industrial_kitting_component_spec(name)
        entry = manifest["components"][name]
        if (entry["part_number"] != spec.part_number
                or entry["manufacturer"] != spec.manufacturer):
            raise ValueError(f"CAD manifest identity mismatch for {name}.")
        dimensions = " x ".join(
            f"{value:.2f}" for value in entry["canonical_brep_bbox"]["size_mm"]
        )
        blocks.append(
            f"Component {label}:\n"
            f"- {spec.manufacturer} {spec.part_number}: {identity}\n"
            f"- nominal designation: {nominal}\n"
            f"- canonical CAD bounding box (X x Y x Z): approximately {dimensions} mm"
        )
    components = (
        "Bounding boxes below are overall CAD extents in the canonical component\n"
        "frame, not nominal thread or shaft dimensions. Tessellated collision and\n"
        "visual mesh bounds may differ slightly from the CAD bounding boxes.\n\n"
        + "\n\n".join(blocks)
    )
    legacy = build_legacy_base_prompt(count=count)
    prefix, remainder = legacy.split("\nCOMPONENTS\n\n", 1)
    _, suffix = remainder.split("\n\nWORK-CELL RESOURCES\n", 1)
    prompt = prefix + "\nCOMPONENTS\n\n" + components + "\n\nWORK-CELL RESOURCES\n" + suffix
    return prompt.replace(
        "Station A, B, and C:\n- rectangular footprint 0.18 m x 0.14 m",
        "Station A, B, and C:\n"
        "- logical task source regions, not physical station or fixture bodies\n"
        "- rectangular layout footprint 0.18 m x 0.14 m used for domain and area calculations\n"
        "- the simulator represents the source components, without station bodies",
    )


def build_refinement_prompt(
    *,
    parents,
    failed,
    generation,
    count,
):
    compact_parents = [
        compact_parent(
            item
        )
        for item in parents
    ]

    compact_failures = [
        compact_failed(
            item
        )
        for item in failed
    ]

    return f"""
VLM-GUIDED REFINEMENT

You are generating refinement generation {generation}.

Return exactly {count} new candidate layouts.

FEASIBLE PARENTS FROM THE IMMEDIATELY PREVIOUS GENERATION

{json.dumps(
    compact_parents,
    indent=2,
)}

FAILED CANDIDATES FROM THE IMMEDIATELY PREVIOUS GENERATION

{json.dumps(
    compact_failures,
    indent=2,
)}

REFINEMENT POLICY

- Feasible candidates above are the only allowed parents.
- Lower objective J is better.
- Failed candidates are negative examples only.
- Never use a failed candidate as a parent.
- Failure reasons should guide geometric correction.
- Preserve useful geometric patterns from feasible parents.
- Explore meaningful changes in robot, stations, tray, and yaw values.
- When multiple feasible parents exist, combinations of useful spatial
  patterns may be proposed.
- Do not automatically copy or reinsert the global best.
- Do not assume the best previous layout must appear again.
- Preserve diversity among the new proposals.
- Continue optimizing both cycle time and work-cell area.
- Do not invent tolerances, margins, penalties, or additional constraints.
- Do not clamp, round, or repair coordinates.

CRITICAL CONSISTENCY RULES

- The structured x, y, yaw values are the authoritative proposal.
- The proposal_rationale must describe the coordinates actually returned.
- Never claim that a resource was moved unless its returned coordinates
  actually changed accordingly.
- If a previous failure reports overlap between two resources, the next
  proposal must modify at least one of those two resource poses.
- Do not repeat the exact same pose pair that produced the overlap.
- Before returning the structured candidate, verify that the returned
  coordinates implement the geometric correction described in the rationale.
""".strip()


def build_rcp_section(
    robot_capability_profile,
):
    if not robot_capability_profile:
        raise ValueError(
            "RCP mode requires a non-empty "
            "robot_capability_profile."
        )

    return f"""
ROBOT CAPABILITY PROFILE

Use the following robot-specific information as additional reasoning
context when proposing layouts:

{robot_capability_profile}

The capability profile provides additional robot knowledge only.
It does not modify the benchmark domain, evaluator, task definition,
objective, or feasibility rules.
""".strip()


class IndustrialKittingVLMProposer:
    """
    Industrial-kitting-specific VLM proposal layer.

    Responsibilities:
        - define the structured 15D response schema;
        - build initial and refinement prompts;
        - optionally append a Robot Capability Profile;
        - convert structured responses into benchmark candidates.

    The proposer does not evaluate candidates and does not repair them.

    The injected generator is responsible only for structured model
    inference.
    """

    def __init__(
        self,
        *,
        generator,
        mode="baseline",
        robot_capability_profile=None,
        attachment=None,
        campaign=None,
    ):
        mode = str(
            mode
        ).strip().lower()

        if mode not in SUPPORTED_MODES:
            raise ValueError(
                f"Unsupported proposer mode {mode!r}. "
                f"Supported modes: {SUPPORTED_MODES}"
            )

        if (
            mode == "rcp"
            and not robot_capability_profile
        ):
            raise ValueError(
                "RCP mode requires a non-empty "
                "robot_capability_profile."
            )

        from thesis.experiments.industrial_kitting_v2 import PROTOCOL_NAME
        if campaign not in (None, PROTOCOL_NAME):
            raise ValueError("Unknown proposer campaign.")
        if campaign == PROTOCOL_NAME and attachment is None:
            raise ValueError("V2 requires the initial image attachment.")
        self.campaign = campaign
        if attachment is not None:
            from thesis.llm.image_attachment import ImageAttachment
            if not isinstance(attachment, ImageAttachment):
                raise ValueError("Expected an ImageAttachment.")
            if mode != "baseline" and campaign != PROTOCOL_NAME:
                raise ValueError("RCP + image requires the separate V2 campaign.")
        self.attachment = attachment
        self.generator = generator
        self.last_generate_telemetry = None
        self.mode = mode
        self.robot_capability_profile = (
            robot_capability_profile
        )

    def _complete_prompt(
        self,
        base_prompt,
        refinement_prompt=None,
    ):
        parts = [
            base_prompt,
        ]

        if self.mode == "rcp":
            parts.append(
                build_rcp_section(
                    self.robot_capability_profile
                )
            )

        if refinement_prompt:
            parts.append(
                refinement_prompt
            )

        return "\n\n".join(
            parts
        )

    def _generate(
        self,
        *,
        prompt,
        count,
        seed,
        generation,
    ):
        request_provenance = None
        if self.campaign is not None:
            from thesis.experiments.industrial_kitting_v2_provenance import authorize_proposer
            request_provenance = authorize_proposer(
                self, prompt=prompt, generation=generation, count=count, seed=seed)
        self.last_generate_telemetry = None
        try:
            response = self.generator.generate(
                prompt=prompt,
                response_schema=(
                    IndustrialKittingGenerationResponse
                ),
                seed=int(seed),
                **({"attachment": self.attachment} if self.attachment is not None else {}),
            )
        finally:
            telemetry = getattr(self.generator, "last_generate_telemetry", None)
            if telemetry is not None:
                self.last_generate_telemetry = copy.deepcopy(telemetry)
                self.last_generate_telemetry["generation"] = int(generation)

        if isinstance(
            response,
            IndustrialKittingGenerationResponse,
        ):
            parsed = response
        else:
            parsed = (
                IndustrialKittingGenerationResponse.model_validate(
                    response
                )
            )

        if len(
            parsed.candidates
        ) != int(count):
            raise RuntimeError(
                "VLM generator returned "
                f"{len(parsed.candidates)} candidates; "
                f"expected exactly {count}."
            )

        return {
            "candidates": [
                {
                    "candidate": (
                        proposal_to_candidate(
                            proposal
                        )
                    ),
                    "metadata": {
                        "candidate_name": (
                            proposal.candidate_name
                        ),
                        "proposal_rationale": (
                            proposal.proposal_rationale
                        ),
                    },
                }
                for proposal in parsed.candidates
            ],
            "generation_metadata": {
                **({"vlm_request": request_provenance} if request_provenance is not None else {}),
                **({"gemini_telemetry": copy.deepcopy(self.last_generate_telemetry)}
                   if self.last_generate_telemetry is not None else {}),
                "optimization_analysis": (
                    parsed.optimization_analysis
                ),
            },
        }

    def propose_initial(
        self,
        *,
        problem,
        count,
        seed,
    ):
        del problem

        builder = build_base_prompt if self.campaign is not None else build_legacy_base_prompt
        base_prompt = builder(
            count=count,
        )

        prompt = self._complete_prompt(
            base_prompt
        )
        if self.campaign is not None:
            self._v2_feedback = {}

        return self._generate(
            prompt=prompt,
            count=count,
            seed=seed,
            generation=0,
        )

    def propose_refined(
        self,
        *,
        problem,
        parents,
        failed,
        generation,
        count,
        seed,
    ):
        del problem

        builder = build_base_prompt if self.campaign is not None else build_legacy_base_prompt
        base_prompt = builder(
            count=count,
        )

        refinement_prompt = (
            build_refinement_prompt(
                parents=parents,
                failed=failed,
                generation=generation,
                count=count,
            )
        )

        prompt = self._complete_prompt(
            base_prompt,
            refinement_prompt,
        )
        if self.campaign is not None:
            self._v2_feedback = {"parents": copy.deepcopy(parents), "failed": copy.deepcopy(failed)}

        return self._generate(
            prompt=prompt,
            count=count,
            seed=seed,
            generation=generation,
        )