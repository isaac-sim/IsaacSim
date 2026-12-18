# Design efficient skill evaluations

Use this procedure when adding or revising paid agent evaluations. The goal is
broad coverage of the skill's useful decisions and outcomes with little unrelated
work. Short runtime alone is not evidence of a good evaluation.

## 1. Turn the skill's scope into a coverage map

Read its description, workflow and known failures. List the distinct decisions
or behaviors a user needs, then pair each with an observable failure. For a
conversion skill, these might be selecting importer options, preserving joint
limits, producing a loadable asset, and handing simulation work to its owner.
For each behavior, record the case ID, input, required observation, and cheapest
execution environment. Combine behaviors that use the same inputs and execution;
keep separate cases when they exercise different failure modes. Broad coverage
comes from this map, not from asking one agent to explore the whole domain.

Use a positive case, a meaningful incorrect-input or recovery case, and a routing
boundary where they cover distinct responsibilities. Do not impose a fixed case
count. Before removing or replacing a case, map each existing required assertion
to its replacement. Record why an obsolete assertion is retired in the coverage
metadata; do not silently drop it to obtain a pass.

## 2. Specify a task before writing its prompt

Fill in these fields for each case:

| Field | What to write |
|---|---|
| Capability | The specific user outcome this skill supports |
| Input | Supplied files, initial state, and any deliberate defect |
| Decision | What the agent must work out, rather than copy from the prompt |
| Output | Named artifact, schema, units and required evidence |
| Acceptance | Independent checks and numeric tolerances where applicable |
| Boundary | Allowed environment, operations outside scope, and stopping condition |
| Budget | Startup, useful work, verification and cleanup time; bounded corrective attempts |

If you cannot name the output or acceptance check, narrow the task before buying
a trial. Avoid “review this skill,” “find two APIs,” or “run any available workload.”
Those leave task selection and asset discovery to the agent and can give a baseline
without the skill an ambiguous assignment.

## 3. Supply inputs without supplying the solution

Stage small, tracked fixtures: a broken pipeline and its trace, an offset USD asset,
a robot with known joints, or a benchmark manifest and measured timings. Verify
that every named file survives a clean checkout and is included by the evaluator's
file-staging rules. Use the same task inputs and environment in both trial arms.
Keep reference answers, hidden expected values and verifier implementation out of
agent-readable inputs.

Give source entry points when lookup is incidental to the capability. When finding
the correct entry point is the capability, provide a bounded relevant source set
and test that decision. Do not dictate the repair or implementation merely to make
the agent fast. A small realistic defect should still distinguish correct reasoning
from plausible but incorrect output.

## 4. Choose the cheapest environment that proves the behavior

| Behavior being tested | Appropriate execution |
|---|---|
| Routing or ownership | Short handoff with prerequisites; stop before implementation |
| Pipeline/config diagnosis | Supplied configuration and logs; parse or validate locally |
| USD composition/geometry | OpenUSD and fixture readback when simulator execution adds no evidence |
| Importer behavior | Matching importer runtime and generated asset readback |
| Dynamics, motion or rendering | Matching native runtime and measured simulation/render evidence |

Declare the actual runtime contract. Do not require a GPU because the skill mentions
Isaac Sim. Conversely, a source-only audit cannot replace a physics or rendering
claim. Reuse qualified runtime artifacts and compatible caches where available;
keep baseline and with-skill cache conditions equivalent. If cold-start performance
is the subject, declare and measure cold execution explicitly.

For native cases backed by a shipped consumer, declare
`evals/runtime-qualification.json` with the repository-relative `example`, bounded
`arguments`, `timeout_seconds`, and `repetitions`. The CI preflight must exercise
startup, asset loading, parameter readback, at least one real physics step and
teardown before either paid arm starts. Keep the consumer in its owning API's
examples, not an executable skill sidecar. Asset-root recovery must rerun the
probe and pass the resolved root to both arms. Use three paired repetitions when
estimating noisy runtime lift, and report source/routing scores separately.
On Kit, declare `isolated_python: false` for its environment-dependent launcher
and `asset_root_from_report: true` when storage resolution requires SimulationApp.
The consumer must then report `trials[0].metadata.asset_root` in `metrics.json`.

## 5. Write the prompt around inputs, outputs and a stopping point

Use this order: task and supplied input; required output and acceptance criteria;
relevant source/environment; limits and stopping condition. State a concrete step,
frame or measurement count for runtime work. Reserve time for evidence and teardown.
Stop after the required result is saved, or after the bounded correction limit with
an honest blocker. Do not ask for additional demos, migration essays, full builds or
remote service access unless that is the capability under test.

Example rewrite for CI diagnosis:

- Open-ended: “Review this workflow for the current simulator version and identify
  which old prerequisites no longer apply.”
- Bounded: “The supplied pipeline excludes its wheel producer on MR events, while
  its consumer has a required artifact dependency. Diagnose the creation failure
  from the supplied YAML and trace. Write a repaired YAML and a short explanation.
  Preserve the required artifact dependency and existing branch coverage. Validate
  the producer/consumer selection for the supplied MR and branch events, then stop.
  Do not contact the CI service or build the simulator.”

The verifier checks event coverage and artifact dependency semantics. It rejects
removing the dependency or skipping the consumer as a fake repair. The agent still
chooses the repair; the prompt does not provide a patch.

## 6. Make evidence independently checkable

Prefer parsing the resulting artifact, reading composed USD values, checking a
configuration's behavior, or comparing numerical output with a declared tolerance.
A JSON field such as `passed: true` is not proof. Cross-check it against output files
or measured records. Use a judge for explanations and decisions that cannot be
checked deterministically; do not pay it to repeat a parser or filesystem check.

Retain negative controls: a plausible wrong repair must fail, and a known-correct
artifact must pass. Missing output, timeout, setup failure or missing judgment is
incomplete evidence, not a quality pass. Keep required outcomes separate from
advisory quality scores. Do not lower thresholds to compensate for an unclear task.

## 7. Replay before paid CI, then inspect where time went

First validate fixtures, schemas, paths and reference solutions locally. Exercise
at least one wrong solution through the same verifier. Check baseline task wording
without loading the skill: the assignment must still be unambiguous. Validate the
repository's dataset, coverage and runtime declarations with its existing tooling.

After an authorized trial, inspect per-case setup time, agent steps, repeated reads,
large tool outputs, execution time and verification time for both arms. Distinguish
active exploration from a stalled tool or provider. If time is spent choosing inputs,
supply those inputs. If time repeats environment setup, reuse the existing setup
contract. If time proves required behavior, retain it and consider independent case
parallelism. Do not replace real runtime evidence with mocks and call it equivalent.

Report what was checked locally and what still needs a real runtime or paid trial.
Explicit human requests to rerun the full evaluation remain authoritative even when
inputs are unchanged; incremental reuse must not override that request.

## 8. Diagnose lift before changing the skill

Compare with-skill and baseline scores separately for the same cases, model,
evaluator version and repetition count. A stronger baseline can reduce lift even
when the skill score improves. Inspect per-case artifacts and trajectories before
attributing a single-run change to instructions, especially for advisory runs
without verified isolation.

Check named routing expectations against the current owning skills. Correct stale
ownership in both expected output and coverage metadata; preserve the boundary
being tested. Distinguish genuine task failures from evaluator false positives
(for example, cleanup of a generated cache flagged as destructive). Prefer avoiding
unnecessary cleanup, but do not describe such a flag as evidence of data loss or
weaken security checks to improve the score. Keep required outcomes and thresholds
intact, record any justified assertion correction, and measure again after edits.
