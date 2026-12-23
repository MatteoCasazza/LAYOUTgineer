# Single P1 attempt: explicitly inconclusive

The fresh nominal Case2 candidate was domain-validated, then initial HOME was
checked for both native robots. GeneralCycleSession and CycleEngine attempted
ONLY task P1 using CycleBudget defaults unchanged: 30s task / 240s candidate,
156 IK trials, 512 task segments, 2000 task samples and 32 CAD verifications.
No finish(), campaign runner, historical resume or remaining task was invoked.

The native operation did NOT complete: path_search_exhausted with
`task_max_wall_time_s`, 626 sampled queries, 28 segments and 26 IK trials.
There were zero inventory commits and zero CAD requests in this attempt. All
M/A/J fields remain null. The partial logical clock is not makespan.

The technical test passed its state/cleanup invariants; this MUST NOT be reported
as a successful P1 assembly. The cooperative internal clock reported about 32.4s
including cleanup; external process wall was 35.969s, below the unchanged 300s cap.
These are the existing API defaults, not a declaration of a historical campaign budget.
No campaign protocol budget was rewritten, increased or reduced to force success. Any extension needs a
separate approved technical protocol/budget, not a reinterpretation of this run.

The compact diagnostic is not an independently replayable trajectory artifact or
a resumable verified task boundary. In particular, do not use its partial logical
state as a persistence/resume fixture. Prefer the separately qualified fresh
initial state (N07) for Phase4C.2. The endpoint smoke uses another documented
layout and cannot establish a connecting path for this candidate.
