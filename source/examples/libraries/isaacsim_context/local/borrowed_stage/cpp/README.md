<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Borrow an open stage (cpp)

Build a `LocalContext` over a stage that another owner opened, such as a `usd::UsdContext`.
Pass the stage's identifier and backend to `makeLocalContext(stageId, backend)`. The owner
keeps the stage: the context never closes it. There is no physics or GPU.

| Borrowed stage | Starting phase | `finalize()` | `close()` or release |
| --- | --- | --- | --- |
| OpenUSD | Authoring, in place on the owner's stage | Loads it into an OVStage stage the context owns, and detaches the owner's stage | Detaches |
| OVStage | Simulation, on the owner's stage | No effect; already simulating | Detaches |

## Application API

An editor opens an OpenUSD stage from `interfaces::SerializedUsd` text. The context borrows it and
defines `/World/Sphere`, which the editor reads at once, since both use one stage. `finalize()`
then moves the authored content to an OVStage stage that the context owns, and the editor's stage
stays open after `close()`.

A runtime that already simulates an OVStage stage shares it the same way. The context starts in the
simulation phase on the runtime's stage, with the same stage identifier. Prims that the context
defines are on the runtime's stage, and stay there after the context is released.

`makeLocalContext` and each stage operation return a `Result`; `getValue()` unwraps it or
throws `StatusError`. Keep a borrowed stage open while the context uses it. An identifier is only
unique within one backend; `makeLocalContext` returns `StatusCode::eNotFound` if no open stage
of the backend has it.

The output ends with what the runtime reads after the context was released:

```text
runtime still reads [Cube, Sphere]
```

`test.py` runs the executable and checks what each owner and context reads at each step.
