# Physics Sensors benchmark

Measure one IMU, joint state sensor, or contact sensor with the sensor participant.
Each frame advances physics by one step, updates the sensor, and reads its output on the host.
Use `--capture-collector` to time each phase of the frame separately.

The IMU and contact sensors sit on a cube that rests on a ground plane. The joint state sensor reads the
SimpleArticulation robot, which stands still. Setup simulates half a second first, so every measured frame sees a body
at rest.

## Options

| Option | Default | Meaning |
|---|---|---|
| `--sensor` | `imu` | `imu`, `joint_state`, `contact`, or `all` |
| `--engine` | `physx` | `physx`, `newton`, or `all` |
| `--physics-device` | `cpu` | `cpu` or `gpu` |
| `--mode` | `full` | `physics`: physics only. `sensors`: add the sensor participant. `full`: also read the output |
| `--placement` | `in-process` | `in-process`, or `remote`: run the sensor participant in a process of its own |
| `--time-step` | `0.005` | Physics step and simulated time per frame, in seconds |
| `--sensor-rate` | physics rate | Sensor rate in Hz, at most the physics rate |
| `--warmup-frames` | `100` | Frames run before measurement |
| `--measured-frames`, `--num-frames` | `1000` | Frames measured |
| `--benchmark-id` | See below | Override the result ID for one in-process sensor and engine |
| `--output` | see below | Result JSON path |
| `--capture-collector` | off | Save the collector capture and print the phase report |

Compare `--mode physics` and `--mode sensors` to see what the sensor participant adds to a frame.

In-process results use `benchmarks.sensors.physics` by default.
Without `--output`, the result is saved as `physics_sensors_<sensor>_<engine>_result.json` in
`ISAACSIM_BENCHMARK_OUTPUT_DIR`, or in `isaacsim-benchmarks` under the system temporary directory. Remote runs add
`_remote` to the name.

## Remote placement

With `--placement remote`, the benchmark serves its simulation with a `SimulationServer` and starts `sensors.py`. That
process authors the same scene, joins the run over a `RemoteContext`, and runs the same sensor participant in the
sensors' slot, reading the engine through the benchmark's server. Physics and the host read of the output stay in the
benchmark's process, so a frame then also covers the sensor process's activation and its engine reads. Remote results
have their own ID, `benchmarks.sensors.physics.remote`. Both placements sample the same frames, bit for bit, on either
engine. `--mode physics` has no sensors to place and refuses `remote`.

With `--capture-collector`, the sensor process records its own regions, saves them beside the result as
`*.<run>.remote.json`, which the benchmark's collector capture names, and the phase report adds them to the benchmark's,
on the benchmark's clock. The phase report and the combination table therefore have the same rows in both placements,
apart from the remote residual's label. In remote runs, the untimed rows around the sensor participant also hold the
transport between the processes: the activation of the sensors' slot sent to the sensor process and its reply, over
gRPC.

## Phase report

Libraries record how long their main operations take, on the thread that runs them. With `--capture-collector`, the
benchmark saves these records with the result, assigns each one to the frame that contains it, and prints a tree of
phases. A phase sits under the phase that contains it. Each line shows the calls per frame and the per-frame median,
mean, and 95th percentile in milliseconds. An `(untimed)` line is the part of its parent that no child covers, such as
the handoff between participants. The report is saved beside the result as `*.phases.json`.

## Compare combinations

With `--sensor all` or `--engine all`, the benchmark runs each combination in its own process, with the collector
capture, and prints one Markdown table of their median phases per frame. The other options apply to every run.
`--output` names the results directory, where the table is also saved as `physics_sensors_table.md`, or as
`physics_sensors_remote_table.md` for remote runs. After the frame total, the rows follow a frame in time: the untimed
wait before physics starts, the physics solve, pose write, and the rest of its work, the untimed handover to the
sensors, the sensor participant, the untimed wait after the sensors finish, the host read of the output, and the untimed
rest of the frame outside the step. These rows cover the whole frame, and the rows under a row cover that row, so each
adds up to its total, give or take the difference between a sum of medians and a median of sums.

Each gap between participants includes stage sealing (`WorldState.advanceWriteFloor`). The table reports seal
spans within that gap from the same collector capture, plus the remaining overhead. It computes these durations
per frame before taking their medians; the remaining overhead can include scheduling and other uninstrumented work.
In remote runs it also holds the transport between the processes, and the remote table labels it
`transport and remaining overhead`. No separate Nsight capture is needed. Missing seal records are shown as `n/a`,
rather than assumed to take zero time.

Newton's step covers host work. With the GPU device, its kernels may finish after the step ends.

On Newton, the joint state sensor's Efforts need the solver to compute the joint forces
(`NewtonSolverOutputConfig.link_incoming_joint_force`), which adds solver work to every step. The benchmark sets it for
that combination only, and the table marks its column with `*`.

Use `--help` for all options.
