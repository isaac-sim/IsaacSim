<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Component rates and reactive orchestration (python)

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
`SimulationViewContext`. Each application worker uses a `while view.step()` loop. The next `step()`
completes its previous activation before it waits for another. All participants begin at time zero.

A `LocalContext` first authors the stage with `/Sensor` and `/Controller` prims. Then
`finalize()` moves the stage to OVStage, which the simulation borrows. Between two `step()` calls,
`view.read()` reads the activation's input: every output published at earlier pipeline coordinates.
`view.write()` stages the activation's output.

The next `step()` completes the activation and publishes its output at the activation's time. Only
writes trigger reactive consumers. An activation without writes is `NoOutput` and does not trigger
the controller. After the run, `local_context.read()` reads the result through the context over the
stage. A context reads a number per prim as a column, `(prims, 1)`, so the example flattens it with
`ravel()`.

The outside caller advances the run with `simulation.step(100_000_000)`. It waits for completed
work, then leaves the simulation paused at 100 ms. The example stops and joins all application
workers before it returns results.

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

`test.py` runs the example and examines timestamps, skipped outputs, command values, ordering, and
bounded completion. Run it through the example test runner.
