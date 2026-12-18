# Overview

## System Identification

> **Beta:** This extension is in beta. Its run contracts, exported run specifications, and APIs are not guaranteed to stay future compatible.

The `isaacsim.robot_setup.sysid` extension identifies robot simulation parameters from recorded motion. It provides the data contracts, telemetry ingestion, parameter models, optimizers, and simulator bridges used to reduce the difference between measured and simulated trajectories.

The extension is the headless backend for the interactive `isaacsim.robot_setup.sysid.ui` extension. Use the UI for guided identification in Isaac Sim, or use the Python API and command-line tools for repeatable and automated runs.

Headless integrations import `run_sysid` from `isaacsim.robot_setup.sysid.execution` and call
`await run_sysid(spec, ...)`. The command-line tools start a headless `SimulationApp`; Isaac Sim stage,
PhysX, Fabric, and direct Newton execution all use that Kit runtime. Enable this extension in Isaac Sim
or use the bundled Python launcher for headless jobs.

For a complete Kit-hosted lifecycle,
{func}`run_headless_sysid_job <isaacsim.robot_setup.sysid.headless_job.run_headless_sysid_job>` loads the stage and
telemetry, runs preflight and preparation, starts the timeline, and executes the solve without creating or
closing `SimulationApp`.
{class}`SysIdJobService <isaacsim.robot_setup.sysid.job_service.SysIdJobService>` serializes these jobs for automation clients that
reuse one headless Kit process through `isaacsim.code_editor.python_server`.

## Key components

### Telemetry and checks

- {func}`load_trajectory <isaacsim.robot_setup.sysid.ingest.load_trajectory>` loads CSV, ROS 2 bag, MCAP, or LeRobot telemetry into the common trajectory model.
- {func}`build_sysid_check_report <isaacsim.robot_setup.sysid.host.check_report.build_sysid_check_report>` checks telemetry quality and parameter identifiability before optimization.
- {func}`build_parameter_confidence_report <isaacsim.robot_setup.sysid.calibration.analysis.build_parameter_confidence_report>` estimates a local sensitivity range around each identified parameter.

### Optimization and simulation

- {class}`ParameterSpace <isaacsim.robot_setup.sysid.calibration.parameter_space.ParameterSpace>` maps bounded optimizer variables to physical robot parameters.
- {func}`create_optimizer <isaacsim.robot_setup.sysid.calibration.optimizers.create_optimizer>` provides Levenberg-Marquardt, CMA-ES, Bayesian, and Adam gradient-descent backends.
- {class}`IsaacSimSysIdBridge <isaacsim.robot_setup.sysid.runtimes.isaac_sim.IsaacSimSysIdBridge>` evaluates candidates in an Isaac Sim-hosted rollout.
- {class}`NewtonSysIdBridge <isaacsim.robot_setup.sysid.runtimes.newton_mujoco.NewtonSysIdBridge>` and {class}`NewtonDifferentiableSysIdBridge <isaacsim.robot_setup.sysid.runtimes.newton_featherstone.NewtonDifferentiableSysIdBridge>` provide direct Newton MuJoCo and differentiable Featherstone rollouts inside Isaac Sim.

## Local LeRobot-format telemetry

PyArrow is not bundled while its third-party approval is pending. To use this optional loader, provide
PyArrow 24.0.0 in the active environment. CSV, MCAP, and ROS bag ingestion do not require PyArrow.

The local dataset must contain `meta/info.json` and Parquet files under `data/`. Joint positions must use a
recognized signal such as `observation.state` or `observation.qpos`; SysID does not guess joint state from
unrelated numeric columns. The dataset's own license and usage terms remain the user's responsibility.

## Trajectory ingestion and quality checks

Use `TrajectoryLoadConfig` with `load_trajectory` to select CSV, MCAP, ROS 2 bag, or local LeRobot
ingestion. CSV sources can use an explicit column map or the compact built-in layout. MCAP and ROS 2
bag sources require a JSON or YAML topic map. Topic-based loaders align optional channels to position
timestamps using bounded nearest-neighbor matching and record alignment diagnostics in trajectory
provenance.

When a topic map explicitly names a command channel, that channel must decode and align successfully.
The loader reports an error instead of substituting measured positions. Position-only sources may omit
command mapping and intentionally use positions as the command fallback.

Example mapping files ship under `isaacsim/robot_setup/sysid/resources/config/`: `column_map_example.json`
for CSV columns and `topic_map_schema.yaml` for MCAP and ROS 2 bag topics. See
{ref}`isaac_sim_robot_setup_sysid_telemetry` for the signal, column, and mapping reference.

Nearby phase-event and collection-manifest files can supply train and validation chunks when their
timestamps overlap the loaded trajectory. Unrelated or stale event logs are ignored rather than rebased
onto a recording. Preflight and telemetry-quality reports validate channel shapes, finiteness, strictly
increasing timestamps, chunk coverage, excitation, and command alignment.

## Analytical presolve and checks

For fixed-base robots, the optional analytical presolve builds a compact USD-derived
recursive Newton-Euler model and uses torque-domain least squares to seed supported
parameters. Joint context must be ordered from base to tip, USD joint bodies must resolve
unambiguously, the active regressor must be full rank and well conditioned, and unconstrained
solutions must remain inside the configured parameter bounds. If any gate fails, the original
seed is retained and the check report explains why.

Torque telemetry must declare `torque_semantics` explicitly as `link_side` or `external`.
Only link-side transmitted joint torque is used for inertial and friction seeding. External or
unspecified torque channels are excluded rather than guessed.

The pre-solve check report combines telemetry quality with per-parameter identifiability and
uses `unknown` when a stage or compatible analytical equation is unavailable. Unknown verdicts
do not produce an `ok` result, but they do not block a solve:
{meth}`SysIdCheckReport.decision <isaacsim.robot_setup.sysid.host.check_report.SysIdCheckReport.decision>` blocks only
on telemetry errors and non-identifiable parameters. The UI and `run_sysid` both enforce that decision:
a blocked run raises
{class}`SysIdCheckBlockedError <isaacsim.robot_setup.sysid.host.check_report.SysIdCheckBlockedError>`.
Set `solver.ignore_check_blockers` in the run spec to solve anyway. The run report records configuration, optimizer status, paired
untuned/tuned validation metrics and artifacts, delay quantization, tuning assessment, and parameter sensitivity. The
reported `sens. span` is the parameter offset associated with a 10% modeled cost rise; it is not
a statistical confidence interval.

Both reports have versioned JSON schemas under `resources/schemas/`. The run report retains measured
assessment checks; version 5 removed canned next-parameter/action recommendations and schematic animation
artifacts, and version 6 removed the duplicate tuned validation fields and added `cancelled`.
Tuning assessment schema version 3 contains the checks, issues, metrics, and parameter summary.

## Cost and sensitivity conventions

Each enabled residual signal contributes `sqrt(w) * s_t * (simulated - measured)` for every sample `t`, where
`w` is the signal weight (`residuals.position_weight` and its siblings) and `s_t` is the per-sample weight. A
chunk's cost is `0.5 * ||r||^2`, so a signal weight scales cost linearly while a per-sample weight scales that
sample's contribution by `s_t^2`. `s_t` is the product of `residuals.sample_weights` and the time weights that
resampling attaches to a resampled trajectory. To scale one sample's cost contribution by `k`, set its sample
weight to `sqrt(k)`.

With one training chunk, the optimizer cost is that chunk's full sum, so it grows with the chunk's length and number
of residual channels. With several training chunks, each chunk's cost is divided by its residual dimension and
multiplied by its `weight` normalized so the chunk weights sum to one, making the total a weighted per-residual
mean. Compare raw optimizer costs only between runs with the same chunk layout; use the validation
`normalized_cost` (cost divided by residual dimension) and per-signal RMSE values to compare across layouts.

"Confidence" in {func}`build_parameter_confidence_report <isaacsim.robot_setup.sysid.calibration.analysis.build_parameter_confidence_report>`,
`outputs.compute_parameter_confidence`, and the Results panel refers to local sensitivity: the offset from each
identified value at which the modeled cost rises 10%, estimated from cost curvature with one parameter varied at a
time. It does not capture correlated parameters or model error, and it is neither a statistical confidence interval
nor a full identifiability analysis.

## Recipes and validation artifacts

Bundled recipes configure parameter families, solver settings, chunking, and compatible residual
channels for common robot classes. A recipe, a workflow preset in the UI, and the `--recipe` option of the
headless solve tool are the same thing. Changing parameter-space flags clears an existing selection so
stale parameter rows cannot survive a recipe change. Optional validation artifacts include
position, velocity, effort, and angle-delta plots and grouped untuned/tuned RMSE summaries. After optimization, validation replays both the authored launch values and the accepted values on
the identical chunk sequence. Generated artifact paths are contained beneath the configured artifact directory.

## Interactive workflow

Enable `isaacsim.robot_setup.sysid.ui`, then open **Tools > Robotics > Asset Editors > System Identification**. The UI guides you through five steps:

1. **Robot** selects the articulation, simulation engine, device, and clone layout.
2. **Parameters** selects the joints and links to identify and each parameter's initial value and bounds.
3. **Motion Data** loads telemetry, aligns commands, and defines training and validation segments. Validating the step runs the Check, which evaluates data quality and identifiability before spending rollout time.
4. **Solve** repeats preflight and the Check on the whole setup; errors and Check blockers prevent the solve. It then runs the optimizer with progress and cancellation.
5. **Results** compares authored and identified parameter values with their sensitivity-based confidence and validation metrics, and exports the run report.

A built-in recipe from the workflow preset menu sets solver and residual settings for common robot classes while leaving every setting editable.

## Headless quick start

Synthesize a complete run specification from a robot, telemetry source, and recipe. The tools ship
with the extension under its `tools/` directory and run through the Isaac Sim Python launcher
(`python.sh` on Linux, `python.bat` on Windows). From the Isaac Sim installation directory:

```bash
./python.sh exts/isaacsim.robot_setup.sysid/tools/headless_sysid_solve.py --robot /World/Robot --telemetry data.csv --recipe drive_calibration_inair --stage robot.usd
```

The command synthesizes a complete run spec, saves it as `sysid_run_spec_synthesized.json` for later
editing, prints the pre-solve check, and runs the solve. The Check validates telemetry quality and per-parameter
identifiability before any rollouts are spent. The run report lists each identified value with a
sensitivity range and a verdict (well or weakly constrained) so you can tell which parameters to trust.
Quick-start parallel cloning is disabled unless `--source-env` identifies a cloneable environment
prim such as `/World/envs/env_0`. The tool exits with a non-zero status when the run fails, when the
Check refuses it, and when `--save-stage` is requested and the stage cannot be saved. See
{ref}`isaac_sim_robot_setup_sysid_headless` for every option.

Filesystem paths stored in a RunSpec are portable: relative stage, telemetry, mapping, manifest, and output
paths resolve from the directory containing the RunSpec JSON file, independent of the shell's working directory.
Absolute paths and asset URLs are preserved by both the command-line tools and persistent job service.

## Persistent headless jobs

Launch one headless Kit process with `isaacsim.code_editor.python_server` and this backend enabled. Remote
clients submit a JSON-safe
{class}`SysIdServiceJobRequest <isaacsim.robot_setup.sysid.job_service.SysIdServiceJobRequest>` through
{func}`submit_sysid_job <isaacsim.robot_setup.sysid.job_service.submit_sysid_job>`, then use
{func}`get_sysid_job_status <isaacsim.robot_setup.sysid.job_service.get_sysid_job_status>` or
{func}`cancel_sysid_job <isaacsim.robot_setup.sysid.job_service.cancel_sysid_job>`. The singleton service runs one trial at
a time because the USD context, timeline, and active physics engine are process-wide. By default it stops
simulation and creates a clean empty stage after each terminal job.

The Python server is a trusted-code interface, not an authentication or sandbox boundary. Its process-wide
job service rejects all filesystem-backed requests until the host calls
`get_sysid_job_service(allowed_roots=["C:/trusted/sysid"])` before the first submission. Every request,
run-spec, telemetry, stage, mapping, provenance, and result path that addresses the local filesystem
must resolve beneath one of those roots; paths escaping through `..`, symlinks, or `file://` URLs are rejected.
Keep the server bound to trusted clients and grant the Kit process only the filesystem permissions it needs.

The `tools/headless_sysid_solve.py` command uses the same public headless job API while continuing
to own `SimulationApp` only at its outer process boundary.

## Fast offline PhysX stepping

Isaac Sim rollouts default to `simulation.offline_stepping = true`. In this mode the bridge advances PhysX
directly with `SimulationManager.step()` and does not render or pump a complete Kit frame for every physics
step. If the timeline is stopped, the bridge starts it long enough to initialize physics automatically. The
bridge then pauses timeline-driven updates before calling `SimulationManager.step()` so physics has exactly
one step owner. Set `offline_stepping` to `false` to use the timeline-driven path for interactive playback
and debugging.

## Physics backend and actuator compatibility

The rollout host, physics backend, and actuator implementation are independent run-spec axes.
`simulation.engine` selects `isaac_sim` or direct `newton`; `simulation.physics_backend`
selects `auto`, `physx`, or `newton`; and `simulation.actuator_runtime` selects `auto`,
`implicit_drive`, `newton_explicit`, or `mixed`. Isaac Sim + Newton requires the optional
`isaacsim.physics.newton` extension and switches through `SimulationManager`. Direct Newton uses the
Newton 1.9 dependency set bundled by `isaacsim.pip.newton` to own its model and solver inside the same Kit application.

For direct Newton, `mixed` is the recommended actuator mode. Existing USD Newton actuator prims own only their
target joints; the remaining joints continue to use implicit USD drives. Stateful parameters
such as PID integral gain and `actuator_command_delay_seconds` can promote only the selected joints into temporary
session-layer actuator prims by setting `explicit_actuator_policy` to `promote_selected`.
Promotion is non-destructive during a run. Accepted results are copied to the root layer only
when actuator writeback is requested and both validation passes succeed; cancellation, validation failure,
writeback failure, or cleanup discards/restores the session edits.

The interactive Robot step sets the engine, the solver, and the PhysX control method. The remaining axes are set in the run specification.
`auto` resolves to implicit drives for in-app Isaac Sim, mixed ownership for direct Newton MuJoCo,
and explicit ownership for differentiable Featherstone. The pre-solve Check rejects unsupported combinations
instead of silently changing the selected runtime.

Direct Newton MuJoCo requires uniformly spaced telemetry timestamps. With sampling set to `auto` or
`always`, run preparation resamples irregular chunks onto a uniform grid at the recording's sample period,
including mild timestamp jitter. The rollout takes as many physics steps between two samples as that period
needs, so `solver.max_rollout_steps` counts samples of the recording, not physics steps. With sampling `off`, irregular chunks are rejected; enable sampling or supply uniformly sampled
telemetry. Direct bridge callers must resample irregular trajectories before rollout.

### Backend capability boundaries

- **Isaac Sim + PhysX** supports every parameter family and position, velocity, torque, end-effector pose,
  and contact-force residuals. Integral gain and command delay still require an explicit or mixed actuator runtime.
- **Isaac-hosted Newton** supports the same parameter families except joint friction. Its current hosted tensor
  interface provides position, velocity, and end-effector pose for residuals, but does not provide projected joint
  force or incoming link force. Commanded actuator effort is not substituted for those missing measurements, so
  torque and contact-force residuals are rejected.
- **Direct Newton MuJoCo** supports joint friction, drive gains, integral gain, armature, command delay, mass,
  center of mass, and inertia. Joint-limit scales, end-effector pose residuals, and contact-force residuals are not
  supported by this bridge.
- **Differentiable Newton Featherstone** supports joint friction/stiffness/damping, link mass, center-of-mass
  offsets, and log-Cholesky inertia. It produces position, velocity, and applied-torque residuals. It is
  contact-free and rejects armature, integral gain, command delay, joint-limit scales, end-effector pose, and
  contact-force residuals.

These boundaries are one shared contract used by quick-start recipe synthesis, preflight, and the runtime bridges.
An unsupported selection therefore fails before rollout instead of reaching a late bridge error.

## Paired untuned and tuned validation

When validation chunks exist, the session evaluates them twice: first with the values authored in the RunSpec,
before analytical presolve or optimization, and then with the accepted optimizer output. Both passes use the
same resampled chunks, horizons, signal weights, and rollout reset path. Analytical presolve may change the
optimizer seed, but it never changes the reported untuned baseline.

Per-chunk and overall comparisons report untuned RMSE, tuned RMSE, absolute delta, percentage improvement,
and an improved/unchanged/regressed verdict for every available signal. Overall RMSE uses pooled sample-count
weighting. `outputs.validation_relative_change_threshold` (default 1%) and
`outputs.validation_absolute_change_threshold` (default `1e-12`) define the numerical-noise band. Percentage
improvement is intentionally unavailable when the untuned RMSE is zero. If no independent
validation chunk is configured, the same comparison replays every prepared training chunk, but reports and the UI
label it **training-data replay (not a holdout)**.

In the run report, `untuned_validation_metrics` describes the authored launch values before analytical
presolve, while `tuned_validation_metrics` describes the selected accepted optimizer output. Report schema
version 6 removes the `validation_metrics` and `validation_summary` fields, which repeated the tuned ones. A true
`parameters_written` value means authoring to the requested USD edit targets succeeded; it does not prove that the
layers were saved or reopened. `extra.writeback.live_parameters_applied` separately records verified mutation of the
current live articulation. Save and reopen the USD in a fresh process when durable composition is required evidence.

Telemetry timing correction is a separate operation. `telemetry.command_alignment_seconds`
shifts the imported command series once to remove common recording/transport offset. The actuator
parameter is per-DOF plant behavior, is applied once inside the explicit actuator during rollout,
and is persisted as integer `newton:delaySteps`.

Supported mutable explicit actuator schemas include PD, PID, physics-step delay, maximum-effort
and DC-motor clamping. Direct Newton can execute already-authored neural controllers, but they
are not mutable SysID parameter targets; the Isaac Sim compatibility adapter rejects them.
Position clamping is also rejected because this extension does not yet expose a compatible
optimization contract. A joint has exactly one control owner: explicit joints have
their native drive gains disabled for the rollout, while all other joints retain their authored
drive behavior.

Example run-spec fragment:

```json
{
  "simulation": {
    "engine": "isaac_sim",
    "physics_backend": "newton",
    "actuator_runtime": "mixed",
    "explicit_actuator_policy": "promote_selected"
  },
  "parameters": {
    "space": {
      "include_basic": true,
      "include_command_delay": true
    }
  }
}
```

## Newton MuJoCo CUDA graph capture

Direct Newton MuJoCo rollouts enable `simulation.newton.cuda_graph_capture` by default on CUDA devices.
The first rollout for a fixed trajectory and population shape runs uncaptured to compile kernels and allocate
solver storage. The bridge then captures that shape and reuses the graph for later optimizer evaluations.
Capture failures are reported and fall back to the uncaptured path; CPU execution is unchanged.

Each captured and uncaptured rollout starts by resetting MuJoCo's rollout-local acceleration warm-start,
actuator-activation, applied-force, and control buffers before restoring the requested initial joint state.
This prevents solver history from a preceding candidate batch from changing the next rollout. Captured and
uncaptured CUDA results should be compared with numerical tolerances rather than bitwise equality because GPU
kernel execution can still introduce small floating-point differences.

Graph replay amortizes capture setup over repeated evaluations with the same trajectory and population shape.
Set `simulation.newton.cuda_graph_capture` to `false` when diagnosing an individual rollout.

## Newton MuJoCo stability

MuJoCo integrates drive damping implicitly but drive stiffness explicitly. A drive of stiffness `k` on an
effective inertia `I` is stable only when `h * sqrt(k / I)` stays well below 2, where `h` is the physics
step. By default the bridge takes one MuJoCo step per telemetry sample. Set `simulation.newton.mujoco_substeps`
in the run specification to split each sample into equal physics steps. Commands and explicit
actuators still update once per sample, so substeps do not stabilize a DOF owned by an explicit actuator.

After every physics step, each candidate world is checked for non-finite joint state or joint rates above
`1e4` rad/s or m/s. A diverged world is reset to its initial state so MuJoCo never runs collision detection on
runaway poses, which previously surfaced as CUDA error 700. The world is then scored as an invalid
candidate, and a warning reports the stiffest drive and the recommended substep count. When every world in a
rollout diverges, the rollout fails with that estimate instead of returning a sentinel cost. Check the
asset's drive gains first: USD angular drive stiffness is per degree, so a gain meant per radian is 57.3x too
stiff.

Gravity and inverse-dynamics feedforward require a fixed-base articulation of revolute, prismatic, and fixed
joints. A fully locked generic (`D6`) joint with no free coordinates is treated as fixed. Any other joint type
is reported by name and model joint index.

## Differentiable Newton bridge (contact-free)

Setting `simulation.newton.solver = "featherstone_diff"` in the run spec selects a
differentiable Newton bridge that rolls trajectories with `SolverFeatherstone` recorded on a
Warp tape. Rollout costs then backpropagate to the parameters, and the `gradient_descent`
(Adam) optimizer backend — chosen automatically in `auto` mode — obtains the exact gradient of
all selected parameters from a single backward pass per iteration. This makes high-dimensional
identification (per-link mass via `parameters.space.include_per_link_mass`, per-link CoM
offsets, and log-Cholesky inertia) tractable where finite differences are not.

The bridge is contact-free by construction (no contact solve is executed): record trajectories
with the robot fixed-based or in the air, following the PACE identification protocol
(arXiv:2509.06342). Supported parameters are joint friction/stiffness/damping, link mass, CoM
offsets, and log-Cholesky inertia; `joint_armature`, `actuator_command_delay_seconds`, integral gains,
and joint-limit scales are rejected with a pointer to the MuJoCo Newton
bridge or the derivative-free backends. Each taped substep owns its Featherstone
factorization workspace, so the mass matrix is rebuilt at the current configuration without
overwriting values required by the reverse pass. Mapped-joint PD, feedforward, friction, and
maximum-effort limiting are evaluated together, and the reported torque is the torque applied
to the simulated plant.

Joint friction is modelled as `-friction * tanh(qd * eps)`. Although that torque saturates, its
linearization near zero velocity is an effective damping of `friction * eps`, which the symplectic
integrator must still carry on every substep, and which the reverse pass propagates even when the
forward rollout stays bounded. The bridge therefore measures the mapped joints' inverse mass matrix
once per robot and caps `eps` inside the torque kernel so that the combined slope of Newton's passive
joint damping, the drive damping, and friction stays inside the integrator's stability limit for
whichever friction the optimizer proposes.

Three properties of that bound are worth knowing when reading the logs. It is sized against the
*coupled* modes rather than each joint independently, because a chain of three or more identified
joints can breach the limit collectively while every joint is inside its own budget. It is sized
against the lowest inertials a candidate can reach rather than the authored ones, so identifying
link mass, center of mass (each axis at both ends of its default range), or inertia alongside
friction tightens it further. And when that inertia is so low that the authored and passive damping
would leave friction less than half the budget, the bridge raises `featherstone_substeps` on its own,
up to 16, and logs the count it uses. `LINK_INERTIA_LOG_CHOLESKY` admits near-singular inertia
tensors that no affordable substep count can integrate, so past that cap the budget is sized at the
inertia that still leaves friction half of it. A candidate that really reaches a lower inertia can
then diverge, and is rejected when its rollout or gradient turns non-finite.

A capped `eps` makes friction behave viscously below the resulting knee velocity, which biases
identified friction low; the bridge logs that knee together with the substep count that would carry
the full scale. Raise `simulation.newton.featherstone_substeps` or author `physxJoint:armature` to
recover the sharper Coulomb transition. If a candidate's drive damping grows until it would leave
friction no influence at all, the run fails rather than reporting a friction value the result never
depended on.

## Architecture

The UI and the headless entry points share one run path. The package is organized by responsibility; paths
below are relative to `isaacsim/robot_setup/sysid/`.

- **Entry points** (top level): `execution.py` (`run_sysid`), `run_spec.py` and `schema_validation.py`,
  `headless_job.py`, and `job_service.py`.
- **`contracts/`**: neutral types shared across the other packages: parameter descriptors, torque semantics,
  actuator and backend capabilities, recorded trajectories, authored link/joint properties, the environment
  bridge protocol, rollout results, schema issues, cooperative scheduling, and diagnostic logging.
- **`calibration/`**: numerical work: parameter spaces and their application, residuals, rollout evaluation,
  analytical presolve, telemetry quality, sensitivity analysis, and `optimizers/`.
- **`ingest/`**: telemetry loaders (CSV, ROS 2 bag, MCAP, LeRobot), mapping files and companion-file discovery,
  resampling, and chunk segmentation.
- **`usd/`**: articulation discovery, kinematics, and USD parameter reads and writes.
- **`runtimes/`**: simulation runtimes that execute candidates: the Isaac Sim hosted bridge, the direct Newton
  MuJoCo and Featherstone bridges, and the Kit application, stage, and physics services they run on
  (`kit_services.py`).
- **`host/`**: the Isaac Sim workflow: preparation, session phases, authoring and rollback, Check and run reports,
  provenance, preflight, recipes, and presets.

<div align="center">

```{mermaid}
flowchart TD
    ui["UI panels"] --> controller["host: controller"]
    job["Headless job / run_sysid"] --> controller
    controller --> preparation["host: preparation"]
    check["host: Check report"] --> preparation
    ui --> session["host: session"]
    job --> session
    session --> optimizer["calibration: optimizer"]
    optimizer --> evaluator["calibration: rollout evaluator"]
    session --> evaluator
    session --> analysis["calibration: sensitivity analysis"]
    analysis --> evaluator
    evaluator --> residuals["calibration: residual engine"]
    evaluator --> bridge["runtimes: bridge"]
    session --> authoring["host: authoring"]
    authoring --> usd["usd: parameters, host: provenance"]
    job --> save["Host stage save"]
```

</div>

- **Preparation** (`host/controller.py`, `host/preparation.py`): the controller loads and validates inputs, then
  assembles the parameter space, chunks, optimizer, and bridge into a prepared run. Parameter ordering, USD
  baselines, and initial/bound vectors live in `host/preparation.py`, which `host/check_report.py` also uses.
- **Session** (`host/session.py`): orders the solve, replay, analysis, and authoring phases, selects the accepted
  candidate, and cleans up the bridge in a `finally` block.
- **Optimizers** (`calibration/optimizers/`): choose candidates and stopping rules. Each optimizer
  owns one `RolloutEvaluator` (`calibration/rollout_evaluator.py`, reached through `optimizer.get_evaluator()`)
  and calls it directly. The evaluator owns trajectory and weight
  caches, chunk costs, and validation replay. Session replay and sensitivity analysis reuse that evaluator instead
  of creating a second simulation runtime.
- **Bridges** (`contracts/env_bridge.py` and `runtimes/`): step the simulation and return observations. Optional
  callbacks such as asynchronous cleanup and stop requests are resolved once when the bridge is attached.
- **Authoring** (`host/authoring.py`): resolves write targets, snapshots affected layers, writes accepted values,
  optionally refreshes the live articulation, and writes provenance. Snapshots are restored if the run fails or
  is cancelled before its result is built. Provenance sidecar files are not rolled back.
- **Host**: the stage, timeline, and disk saves belong to the UI or the headless job; authoring only changes
  in-memory layers.

Dependencies point inward: `contracts/` depends on nothing else, `ingest/` on `contracts/`, `calibration/` on
`contracts/` and `ingest/`, `usd/` on `contracts/` and `calibration/`, and `runtimes/` on all of these. `host/`
may use every package. `contracts/`, `ingest/`, and `calibration/` do not import Kit, Carbonite, or USD, so the
numerical code can be read and tested without a stage. Where calibration needs stage data, the work is split:

- {class}`ParameterSpace <isaacsim.robot_setup.sysid.calibration.parameter_space.ParameterSpace>` turns authored
  link/joint properties into baselines (`set_baselines_from_snapshots`) and plans the values to persist
  (`plan_baseline_writeback`); `usd/parameter_io.py` reads and writes them on the stage
  (`read_parameter_baselines`, `write_parameter_baselines`).
- `calibration/analytical_presolve.py` fits the torque regressor from an `AnalyticalDynamicsContext`;
  `usd/dynamics_context.py` builds that context from the articulation's joints and frames.
- `calibration/validation_summary.py` pools validation metrics for both sensitivity analysis and the run report.

Host services that inner packages need are reached through `contracts/` hooks that `runtimes/kit_services.py`
installs when the extension is imported:

- Optimizers and rollout loops yield between steps through `contracts/scheduling.py`, which advances the Kit
  application. Tests and embedding applications can override it with `set_yield_hook`.
- Calibration and ingest code logs through `contracts/log.py`, which writes to the Carbonite log. Outside Kit,
  messages go to the standard `logging` module.

`tests/test_package_boundaries.py` enforces these rules; any import that crosses a boundary fails it.

### Resource lifetime and failure handling

| Resource | Owner and acquisition | Successful release or handoff | Failure and cancellation |
|---|---|---|---|
| Kit application, stage and timeline | The embedding caller or CLI owns application startup; the job host opens the stage and optionally starts playback. | The host decides when to stop/reset/close. `SysIdJobService` performs the requested runtime reset after each job. | The session does not close the application or save the stage during cleanup. |
| Bridge, models and clones | `host/controller.py` owns the bridge from successful construction. Concrete bridges own their allocations. | A successfully returned `SysIdPreparedRun` transfers cleanup responsibility to the optimizer/session. A caller that prepares but never executes must release the optimizer's bridge itself. | Any exception or cancellation before that handoff invokes synchronous cleanup once (through the optimizer when attached, otherwise through the bridge), including attachment, configuration and Check failures. A secondary cleanup exception is logged without replacing the original failure. Constructor failures remain the constructor's responsibility. |
| Evaluation tensors and caches | The optimizer's single `RolloutEvaluator` owns trajectory/weight caches and the attached runtime. | Replay and sensitivity borrow the same evaluator. Bridge cleanup clears the attachment and caches. | Session `finally` invokes asynchronous cleanup when supported, otherwise synchronous cleanup. |
| Differentiation tapes, captured graphs and backward buffers | The differentiable bridge owns allocations and their backward lifetime. | After optimization, the session asks the bridge to release rollout memory before forward validation and sensitivity. | Final bridge cleanup remains responsible for remaining buffers; a failed early memory-release request is logged. |
| Temporary actuator/session opinions | The concrete runtime owns its temporary simulation changes. | Runtime cleanup restores owned temporary state; session layers are not durable output. | Cleanup must also run when solving, validation or authoring raises. |
| USD snapshots and live parameter state | `host/authoring.py` captures snapshots before modifying affected layers and tracks live application. | Snapshots cover the run until the session constructs its result. | Authoring/session failure or cancellation restores snapshots and attempts live-state rollback. A later host save failure occurs after this transaction and does not roll back the completed solve. |
| Provenance sidecar files | Authoring writes them only when requested. | The result reports the path. | Sidecars retain their existing nontransactional behavior and are not removed by USD rollback. |
| Durable stage files | `headless_job.py` owns an explicitly requested save after session completion. | Save all dirty contributing non-session layers, including neutral and solver payload layers. This includes preexisting dirty opinions in those layers. | Reject anonymous roots or dirty anonymous non-session layers before writing. Exceptions or remaining dirty layers indicate failure; the service records `failed`, keeps any available summary and continues its queue. Saving several files is not atomic: some files may already have been written when another fails. |

Stage saving follows [USD's layer save semantics](https://openusd.org/release/api/class_usd_stage.html): session
layers and their sublayers remain temporary. Direct durable parameter/provenance edits to file-backed,
non-session layers. `parameters_written`, `live_parameters_applied` and `stage_saved` describe different
outcomes; a successful solve or an in-memory authored value does not prove a saved/reopened result.
A false save result retains the completed-run summary. If saving raises before the job outcome is built,
the service records the exception and failure fields without a completed-run summary.

### Making a change

Use the canonical package paths; keep existing defaults when extending them.

| Change | Implementation path | Verification |
|---|---|---|
| Add a parameter | Extend `contracts/parameter_types.py` (type, category, bounds and spec builders), decode it in `calibration/parameter_apply.py` and the differentiable path when supported, then implement runtime application. Put authored baselines/property I/O in `contracts/articulation_properties.py` and `usd/parameter_io.py`. Update `contracts/backend_capabilities.py` only for combinations actually supported. Update relevant UI selectors, recipes and schemas. | Test decoding/bounds, candidate isolation, backend rejection/fallback and selective USD write/save/reopen behavior. |
| Add an optimizer option | Define the serialized field in `run_spec.SolverRunSpec`, convert it in `to_backend_config`, carry it in `calibration/optimizers/optimizer_config.py`, and consume it in its algorithm. Update the run-spec schema and UI solver panel/request assembly where exposed. Keep default values and Auto selection stable unless the behavior change is explicitly intended. | Extend run-spec/schema and optimizer tests with an observable effect of the option, plus existing default-behavior fixtures. |
| Add a diagnostic | Put numerical calculation in `calibration/`; adapt stage inputs in `usd/` or `host/`. Present the result through `host/check_report.py` or `host/run_report.py` and the UI as appropriate. Update report/schema versions when the serialized contract changes. Keep an advisory diagnostic distinct from execution/Apply policy. | Exercise the numerical fixture and the report/UI consumer; test any explicitly changed policy separately. |
| Add a bridge capability | Extend the mandatory protocol in `contracts/env_bridge.py` only when every runtime must provide it. For optional operations, extend `BridgeCapabilities` with its typed callback, resolve it at attachment, implement supporting runtimes and retain the unsupported fallback. Keep USD saving and acceptance policy in the host. | Test both supporting and nonsupporting runtimes, repeated rollout/replay, cancellation and cleanup. Derivative capabilities also require forward/backward lifetime tests. |

Every rollout must retain the row convention in `contracts/env_bridge.py`: row 0 is the measured initial
state, command row `k` advances state to row `k+1`, and the last command does not drive another step. Preserve
the documented weighting/normalization conventions when changing residuals or chunk preparation.

### Tests by boundary

All paths in this table are relative to the backend's `tests/` directory, except the UI rows.

| Boundary | Tests | What they establish |
|---|---|---|
| Shared preparation and acquisition ownership | `test_run_preparation.py`, `test_preflight_validation.py`, `test_check_report.py` | Parameter ordering/bounds, supported inputs, shared preparation, cleanup on early failure/cancellation and successful ownership transfer. |
| Shared evaluation | `test_rollout_evaluator.py`, `test_optimizer_backends.py`, `test_residual_engine.py`, `test_presolve_multichunk.py` | One evaluator/cache owner that optimizers call directly, residuals, weighting and multi-chunk behavior. |
| End-to-end solve and environment | `test_end_to_end_solve.py`, `test_newton_stack_available.py` | A real Newton MuJoCo solve with USD writeback, and a failure instead of a skip when the Newton stack is unavailable. |
| Numerical/runtime contracts | `test_runtime_bridge_adapter.py`, `test_bridge_capabilities.py`, `test_rollout_row_convention.py` | Optional callback fallbacks, runtime timing and row alignment. |
| Newton execution and differentiation | `test_newton_mujoco_bridge.py`, `test_newton_diff_bridge.py`, `test_gradient_descent_optimizer.py` | Candidate isolation, reset/graph reuse, supported parameters and gradient-buffer lifetime on the available CPU/GPU backends. |
| Run transaction and USD application | `test_execution.py`, `test_parameter_space_integration.py`, `test_usd_parameter_io.py`, `test_usd_write_layer.py` | Phase order, cancellation, selective authoring, live verification and rollback. |
| Job save and service state | `test_headless_job_service.py` | Supplied/current-stage saving, multiphysics disk reopen with fresh layer identifiers, anonymous-layer rejection, save failures, service summaries/JSON, queue continuation and cancellation. |
| Import layering | `test_package_boundaries.py` | Permitted import directions and fresh-process evaluator imports. |
| UI workflow and solve wiring | UI extension: `test_solve_runner.py`, `test_solve_readiness.py`, `test_solve_page.py`, `test_backend_adapter.py` | Preflight and Check findings gate the solve, run preparation and cancellation, results and report export, and run-spec edits. |

Run the full backend and UI suites from the repository root using a matching staged Repo/Premake build. Replace `<asset-root>` with the Isaac Sim asset root available to you:

```bash
ISAACSIM_ASSET_ROOT=<asset-root> \
  _build/linux-x86_64/release/tests/tests-isaacsim.robot_setup.sysid.sh \
  --/persistent/isaac/asset_root/default=<asset-root>

ISAACSIM_ASSET_ROOT=<asset-root> \
  _build/linux-x86_64/release/tests/tests-isaacsim.robot_setup.sysid.ui.sh \
  --/persistent/isaac/asset_root/default=<asset-root>
```

For a focused job/save check, add `-f '*test_headless_job_service*'` to the backend command; similarly use
`-f '*test_run_preparation*'` for preparation ownership. Report unavailable hardware/backend cases as skips,
not passes. A pure import or fake runtime fixture does not establish simulator parity or physical accuracy.
