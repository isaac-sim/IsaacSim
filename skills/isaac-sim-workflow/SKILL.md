---
name: isaac-sim-workflow
description: "Clarify an underspecified request into an acceptance contract before implementation: deliverable, fixed inputs, observable success criteria, and unresolved decisions. Use for requirements gathering or planning, not execution of an already scoped task."
license: Apache-2.0
metadata:
  author: Aaron Young <info@nvidia.com>
---

# Scope an Isaac Sim deliverable

Identify the intended artifact: library API, wheel, native SDK, runnable example, application,
or captured output. Reuse requirements already given by the user and inspect the owning module
and examples before asking for missing information.

Define the observable behavior, fixed inputs, accepted assumptions, validation command, and
required evidence. For a package, include public imports or native consumption and relocation.
For a simulation, include initial state, steps, and expected state or measurements. For a capture,
include its actual scene and output criteria.

Use the [repository quick start](/README.md) for build and example commands and
[TESTING.md](/TESTING.md) to choose validation. Check the owning module's `docs/index.rst`
for its public API and usage contract. Hand an approved implementation to `isaac-sim-orchestrator` with the
acceptance criteria and required artifacts. Preserve the user's chosen scope.
