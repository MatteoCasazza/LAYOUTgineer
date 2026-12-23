# Framework architecture

These diagrams describe implemented responsibilities and historical research flow, not commands exposed by the offline CLI. See [package map](../packaging/PACKAGE_STRUCTURE.md). Pinned/native/evaluator/state owners retain thesis aliases.

## 1. End-to-end framework

```mermaid
flowchart TD
  CLI[Offline CLI and explicit configuration] --> RM[ResourceManager: IDs, roots, hashes]
  CFG[Versioned research configuration] --> O[Benchmark orchestration]
  RM --> O
  O --> S[Strategy or versioned campaign controller]
  S --> B[Domain and independent evaluator]
  B --> SIM[Native simulation and planning]
  B --> OBJ[Benchmark-specific objective]
  O --> P[Persistence and provenance]
```

CLI planning writes drafts only; it does not dispatch orchestration. Objectives and versioned campaign controllers are not interchangeable.

## 2. Candidate generation and evaluation

```mermaid
flowchart LR
  P[Seeded proposer / VLM adapter] --> C[Candidate]
  C --> D{Schema and domain}
  D -->|accepted| E[Independent evaluator]
  D -->|rejected| R[Structured rejection]
  E --> V{Required motion / cycle complete?}
  V -->|yes| M[Valid benchmark metrics]
  V -->|no or inconclusive| N[Null objective; preserve diagnostics and costs]
```

Case1 motion failure may retain diagnostic area. Incomplete Case2 canonical M/A/J stay null. Search exhaustion does not demonstrate impossibility.

## 3. Optimization and feedback

```mermaid
flowchart TD
  I[Seed, budget and method state] --> G[Generate candidate]
  G --> W[Persist proposal and RNG under versioned contract]
  W --> E[Evaluate]
  E --> R[Record result, cost, status and feedback]
  R --> B{Budget / terminal condition}
  B -->|continue| F[Method-specific selection / prompt context]
  F --> G
  B -->|finish| T[Terminal result / receipt / summary]
```

Conceptual flow: write order, budget units, intents and retry rules differ between generic optimizers and Case2 V3/V5. Do not transfer policies implicitly.

## 4. Robot Capability Profile integration

```mermaid
flowchart LR
  A[Qualified robot and tools] --> R[Robot Capability Profile]
  T[Task-local frames / operational context] --> R
  R --> P[Versioned prompt construction]
  H[Evaluated feedback] --> P
  P --> V[VLM proposer]
  V --> C[Candidate]
  C --> E[Independent evaluator]
```

RCP supplies information, not a feasibility certificate. Frozen prompt/profile identities cannot be retroactively changed.

## 5. Benchmark-specific evaluation

```mermaid
flowchart TD
  C[Candidate] --> K[Kitting domain]
  K --> IK[Analytical IK alternatives]
  IK --> DP[Discrete DP and sampled joint segments]
  DP --> KO[Original time / area objective]
  C --> D[Dual domain and cycle state]
  D --> EP[Endpoint IK and task primitives]
  EP --> MP[Versioned planner / CAD contact policies]
  MP --> RE[Required complete-cycle replay]
  RE --> DO[Distinct makespan / area objective if complete]
```

Kitting has no RRT. Seven-installation persistent assembly cannot be qualified by endpoint checks alone.

## 6. Simulation and motion planning

```mermaid
flowchart LR
  R[Hash-verified URDF, meshes and CAD] --> L[Existing robot / scene loaders]
  L --> PB[PyBullet DIRECT geometry / collision queries]
  PB --> IK[FK / IK and sampled motion queries]
  IK --> CP[Case-specific path / contact validation]
  CP --> CW[Explicit IPC to separate CAD Python]
  CW --> Q[Reliable clear / collision or unresolved]
```

Native smoke is not hardware or complete-cycle certification. Installation-local support preserves pins without original-checkout fallback.

## 7. Persistence and experiment lifecycle

```mermaid
flowchart TD
  I[Immutable identity and input references] --> P[Proposal / intent and RNG]
  P --> E[Evaluation or provider operation]
  E --> O[Immutable content-addressed objects where supported]
  O --> C[Atomic versioned checkpoint / manifest]
  C --> R[Durable result / receipt and accounting]
  R --> T[Terminal summary]
  C --> V[Explicit compatibility / integrity verification]
  V --> X[Authorized protocol-specific recovery boundary]
```

Generic primitives live in layoutgineer.persistence; policy remains versioned and benchmark-specific. Uncertain external intents are not automatically repeatable or exactly-once. Phase4F performs no recovery.
