<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Borrow an open stage (python)

Build a `LocalContext` over a stage that another owner opened, such as a `UsdContext`. Pass
the stage's identifier and backend to `make_local_context(stage_id, backend)`. The owner keeps
the stage: the context never closes it. There is no physics or GPU.

| Borrowed stage | Starting phase | `finalize()` | `close()` or release |
| --- | --- | --- | --- |
| OpenUSD | Authoring, in place on the owner's stage | Loads it into an OVStage stage the context owns, and detaches the owner's stage | Detaches |
| OVStage | Simulation, on the owner's stage | No effect; already simulating | Detaches |

## Application API

An editor opens an OpenUSD stage from a string. The context borrows it and defines `/World/Sphere`,
which the editor reads at once, since both use one stage. `finalize()` then moves the authored
content to an OVStage stage that the context owns, and the editor's stage stays open.

A runtime that already simulates an OVStage stage shares it the same way. The context starts in the
simulation phase on the runtime's stage, with the same `stage_id`. Prims that the context defines
are on the runtime's stage, and stay there after `close()`.

Keep a borrowed stage open while the context uses it. An identifier is only unique within one
backend; `make_local_context` raises `StatusError` with NOT_FOUND if no open stage of the
backend has it.

The output ends with what the runtime reads after the context closed:

```text
runtime still reads ['Cube', 'Sphere']
```

`test.py` runs the example and checks that both owners read the prims that the borrowing contexts
authored. Run it through the example test runner.
