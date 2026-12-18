---
name: isaac-sim-workflow
description: "Define acceptance criteria, assumptions, and evidence for planning-only or underspecified Isaac Sim requests. Produce a contract and hand off implementation."
license: Apache-2.0
metadata:
  author: Aaron Young <info@nvidia.com>
---

# Isaac Sim Workflow

## Purpose

Scope library deliverables, demos, and captures before implementation when the contract is missing or the user requests planning only: define acceptance criteria, evidence, and routed handoffs. An approved request to build and deliver a demo belongs to `isaac-sim-orchestrator`; its phase 1 uses the given criteria directly.

## Prerequisites

- Library-only deliverables need a source checkout or installed library environment.
- Kit and GPU prerequisites apply only to routes that use them.

## Limitations

- Kit-specific guidance targets Isaac Sim 6 / Kit 110 unless stated otherwise.
- Does not replace official NVIDIA documentation for unsupported edge cases.

## Troubleshooting

| Error / symptom | Cause | Solution |
|---|---|---|
| Kit extension not found | Wrong `$ISAAC_SIM_DIR` or stale build | Point env vars at `_build/linux-x86_64/release` or rebuild |
| Black or empty frames | Missing lights or non-RTX render mode | Add dome/key light; confirm RTX / PathTracing settings |
| Hang on stage load or first render | MDL compile or oversized stage | Follow isolation steps in `isaac-sim-troubleshooting` |

Process skill for turning an Isaac Sim demo request into an implementation
contract. This skill owns scoping, acceptance criteria, evidence requirements,
and handoff. `isaac-sim-orchestrator` owns ordered multi-skill execution;
technique-specific implementation belongs in the routed specialist skills.

## Classify the deliverable

Determine the primary output before building:

| Output type | Typical request | Required result |
|---|---|---|
| Presentation capture | video, stills, partner review, showcase | behavior is visible, legible, framed, lit, and captured from the actual scene |
| Technical reference | runnable how-to, API workflow, autonomy behavior | behavior is reproducible, measured, and backed by the routed technique skill's validation gates |
| Library API or SDK | Python/native API, wheel, SDK | public facade or headers work without Kit; package and consumer checks pass |
| Library in Kit | expose a library to Kit | stage its wheel and SDK in an extension; keep implementation in the library |
| Hybrid | presentation asset plus working script | technical gates pass first; then package a presentation-quality capture |

Clarifying questions are opt-in. Ask them only when the user explicitly asks
for questions, asks to plan before building, or asks to reach consensus first.
If the user asks the agent to make assumptions or not ask for input, choose the
least misleading interpretation and record the assumptions in the handoff. Only
stop for a question when an undiscoverable answer is a hard blocker.

## Consensus Questions

Ask only when the user explicitly requests planning, interviewing, or shared
understanding. Ask one question at a time. Resolve enough to form a demo
contract:

- What final artifact should be delivered?
- What exact behavior or claim must it prove?
- Which subjects, assets, scene elements, or APIs are fixed?
- What assumptions may the agent choose?
- What shortcuts or outcomes are unacceptable?
- What evidence counts as success?

End by restating the agreed acceptance criteria, assumptions, and planned
artifacts. Hand implementation to `isaac-sim-orchestrator` when execution is requested;
a planning-only request ends with the contract. Reuse authorization already supplied.

If a question can be answered by exploring the codebase, explore the codebase instead.

## Define acceptance criteria

For end-to-end authoring, synthetic data generation (SDG), or software-in-the-loop (SIL),
carry these fields into the handoff to `isaac-sim-orchestrator`:

| Workflow | Fixed inputs and observable gate |
|---|---|
| Authoring | Asset sources, units/up axis, prim paths, layer/dependency layout; saved USD reopens and required physics behavior is measured |
| SDG | Static/mobile route, modalities, taxonomy/writer, camera, frame count, seeds; frame IDs pair across modalities and visible labels/boxes are correct |
| SIL | Robot/task and matched software artifacts, observation/action schema, timing/reset; measured task behavior, failure response, and cleanup |

Define expected tolerances and evidence before implementation. Reuse supplied values; do not replace
the requested policy, annotations, contacts, or collisions with a visually similar shortcut.

Convert the prompt into concrete checks:

- subject: robot, sensor, environment, object, or behavior being demonstrated
- claim: what the demo proves or illustrates
- output artifact: script, scene, screenshots, video, or a combination
- success condition: measured behavior, visible state change, or required frame
  content
- constraints: physics/collisions, controller/API requirements, asset source,
  runtime budget, capture resolution, or deployment target

Do not add constraints that are only stylistic preferences. Do preserve
constraints that affect truthfulness, reproducibility, or the user's stated
goal.

When the user corrects an attempt, convert the correction into a measurable
negative gate before continuing. A rejection like "not from above" or "not with
that contact surface" must become validation, not only a visual preference.

## Integrity rules

- Do not present teleported, kinematic, pose-written, or scripted motion as
  controller-driven autonomy or physics-based interaction. Only use non-physics-based interactions when the user has explicitly stated it is acceptable.
- If contact, collision, navigation, manipulation, sensing, or dynamics is part
  of the claim, enable the relevant simulation behavior and verify it with
  evidence from the run.
- Non-physical animation or presentation-only assistance is acceptable only when
  the request is explicitly illustrative and the handoff states what was
  assisted.
- Debug visuals are opt-in and must be omitted when the user says no debug visuals.
- Technical references must satisfy the validation gates of the routed
  technique skill.

## Produce the implementation handoff

Deliver the contract as a planning artifact with:

- Fixed inputs and constraints, separated from chosen assumptions.
- Unresolved decisions that actually block implementation.
- Observable success and rejection conditions, with numerical tolerances when supplied.
- The owner of each implementation stage and its required input/output artifact.
- Planned validation commands or measurements and required evidence paths.

Keep unexecuted checks `not_run`. Do not launch the simulator, author the scene, or capture a video
to satisfy a planning-only request. The execution owner chooses its launch mode and performs the
measurements; this skill defines what that evidence must demonstrate.

## Route implementation work

| Need | Skill |
|---|---|
| Overall Isaac Sim build phases | `isaac-sim-orchestrator` |
| Annotated static-scene capture and pilot validation | `data-collection-sim` |
| Scene composition and USD structure | `usd-pipeline`, `usd-composition-architecture` |
| Mobile or wheeled navigation | `navigation-primitives`, `isaac-sim-robot-navigation` |
| Arm manipulation and obstacle-aware motion | `motion-generation`, `manipulation-ik` |
| Physics, rigid bodies, collisions, materials | `physics-simulation` |
| Sensors and cameras | `isaac-sim-sensor`, `isaac-camera` |
| Rendering, camera placement, video capture | `isaac-sim-rendering` |
| Live Python-server execution | `isaac-sim-remote` |
| Output validation | `isaac-sim-validator` |
