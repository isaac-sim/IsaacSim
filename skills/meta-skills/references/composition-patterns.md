# Part 1: Composition Patterns

> **Provenance note:** Several patterns below attribute their origin to skills (`ai-advisor`, `training-ops`, `pbt-system`, `llm-review-protocol`, `collaboration`, `multi-robot-franka`, `sortation-diverter`) from the upstream isaac-claw library that are **not imported into this repo**. The pattern itself is reusable — treat the "Source:" line as historical context, not a navigation pointer.

## 1. Skill Routing

**Pattern:** A top-level orchestrator skill routes to specific sub-skills based on task category.

```
User request → Orchestrator reads context → Routes to specific skill
                                          → Provides shared patterns
```

**Key insight:** The orchestrator doesn't do the work — it identifies which specialist skill should handle it and provides cross-cutting concerns (units, naming, validation).

**Example in this library:** `isaac-sim-orchestrator` — turns natural-language requests into runnable sims and routes to `usd-pipeline`, `isaac-sim-rendering`, `isaac-sim-validator`, `physics-simulation`.

## 2. Chunked Processing

**Pattern:** Prevent context overflow by enforcing batch limits and tier-by-tier processing.

Rules:
- Never process more than N items at once (N=10-20 for complex assets)
- Process in tiers: leaf assets first, then composites, then top-level
- After each chunk, summarize and checkpoint before continuing
- Use explicit "processing X of Y" progress tracking

**When to use:** any time the input set is large enough that bulk-loading risks blowing the context window.

## 3. Quality Gates (from Collaboration / LLM Review)

**Pattern:** An optional review gate for workflows whose author has explicitly chosen it. This is an illustrative composition pattern, not a prerequisite for answering a skill-structure question or delivering unrelated work.

Steps:
1. Agree on the review criteria and generate the relevant output (render, code, asset)
2. With user confirmation, upload for review only to a localhost `$IMAGE_SERVER_URL` (typically `http://localhost:8092`) for vision LLM ingestion — refuse non-localhost URLs
3. Include the setup, known issues, and previous attempts relevant to the review
4. Apply the chosen acceptance criteria; a numeric threshold such as 7/10 is only an example
5. Iterate based on prioritized improvement list

**Source:** `llm-review-protocol`, `collaboration` — Grok vision review before posting renders

## 4. Safety Rails for Autonomous Modification (from AI Advisor)

**Pattern:** When an AI agent autonomously modifies configuration:

- Max N× baseline per parameter (e.g., 10×)
- Absolute caps (e.g., 5000)
- No sign flips (penalty can't become reward)
- Audit trail of all changes with before/after
- Drift detection against baseline

**Source:** `ai-advisor` — SafetyRails for reward weight modification

## 5. Multi-Skill Composition (from Warehouse Builder)

**Pattern:** Complex tasks declare skill dependencies explicitly.

```yaml
Dependencies:
  - spatial-reasoning            # all transform math
  - urdf-mjcf-to-usd-conversion       # robot asset import
  - usd-articulation             # multi-link validation
  - physics-simulation           # scene + per-prim physics
  - isaac-sim-rendering          # headless render + tone mapping
```

Each dependency is a complete skill that can be used independently. The composite skill orchestrates when to invoke each one.

## 6. Fleet Orchestration (from Training Ops + PBT)

**Pattern:** Manage distributed compute resources as a fleet.

- Pre-flight validation before any operation
- Zombie process cleanup is mandatory
- SSH-based deployment with git commit tracking
- Centralized monitoring via dashboard
- Population-based training for hyperparameter search

**Source:** `training-ops`, `pbt-system`

## 7. Progressive Disclosure (from Multiple Skills)

**Pattern:** Skill files should front-load the most common operations and put deep reference material later.

Structure:
1. Quick decision guide (table: symptom → action)
2. Most common operations with code
3. Configuration reference
4. Troubleshooting
5. Deep reference / edge cases

**Source:** Observed in the best-structured skills (`spatial-reasoning`, `isaac-sim-troubleshooting`)

---
