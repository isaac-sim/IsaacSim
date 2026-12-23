<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Component rates and reactive orchestration (cpp)

Use `Simulation` and `SimulationView` to run a 60 Hz producer and a 30 Hz reporter.
A reactive controller runs at time zero and whenever the producer publishes data.
These participants exchange data through attributes on an in-memory OVStage stage.
The example requires neither a physics engine nor a GPU.

| Component | Scheduling | Work |
| --- | --- | --- |
| Producer | 60 Hz | Write `/Sensor.observation`. Repeat output, `NoOutput`, output, output. |
| Controller | Producer writes | Read the observation and write `/Controller.command = observation * 10`. |
| Reporter | 30 Hz | Read the latest command. |

## Application API

Attach participants with pipeline positions and reactive dependencies. Then bind views with
`interfaces::SimulationViewContext`. Each application worker loops on `view->step().getValue()`.
`getValue()` unwraps the returned `Result` or throws `StatusError` on failure. The loop ends when
the run stops. The next `step()` completes its previous activation before it waits for another.
All participants begin at time zero.

A `LocalContext` first authors the stage with `/Sensor` and `/Controller` prims. Then
`finalize()` moves the stage to OVStage, which the simulation borrows. Between two `step()` calls,
`view->read()` reads the activation's input: every output published at earlier pipeline coordinates.
`view->write()` stages the activation's output.

The next `step()` completes the activation and publishes its output at the activation's time. Only
writes trigger reactive consumers. An activation without writes is `NoOutput` and does not trigger
the controller. After the run, `localContext.read()` reads the result through the context over the
stage. A context reads a number per prim as a column, `(prims, 1)`, so the example takes the single
value with `item<int>()`.

The outside caller advances the run with `simulation->step(Duration)` with a nanosecond `Duration`
of 100 ms. It waits for completed work, then leaves the simulation paused at 100 ms. The example
stops and joins all application workers before it finishes.

Workers run asynchronously to the outside control call. Because the stage keeps only the latest
value of each attribute, activations run in timestamp and pipeline order. An activation starts after
all outputs that it could read are published and earlier readers have finished. The example does not
show multiple processes or network transport.

Rates use exact rational timestamps and virtual time, with no wall-clock pacing. Startup and
activation timeout budgets measure elapsed wall-clock time only while execution runs. A worker error
fails the run and wakes other waiting views.

The final line reports the activation counts:

```text
producer=7 activations, controller=5 activations, reporter=4 activations
```

`test.py` runs the executable and checks the activation counts, the controller commands at the
publication times, and the skipped `NoOutput` activations. The program also exits with an error if
the bounded run does not reach 100 ms.
