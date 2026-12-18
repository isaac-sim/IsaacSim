# When tuning becomes system identification

Gain Tuner chooses a useful response for a model. SysID fits simulation to
recorded behavior. Route to `isaacsim.robot_setup.sysid` when the goal is matching
hardware or another simulator, or when friction, armature, delay, inertial
parameters or controller mismatch explain the residuals. Do not fit the plant
just to conceal a wrong controller, units, timestamp alignment or collision model.
SysID is beta; use the run contract in the installed build.

## Use the existing API and recipes

The core extension owns telemetry ingestion, capability checks, preparation,
optimization, validation and writeback. No skill-side optimizer or runner is
needed. In an existing Kit process, require a passing pre-solve check before
spending rollout time (the headless helper reports checks but does not itself
reject every non-OK identifiability verdict):

```python
def require_checked(prepared, preflight, telemetry_quality, schema_issues):
    report = prepared.check_report
    if report is None or not report.ok:
        raise RuntimeError("Resolve the SysID check report before optimization")
```

A complete, reviewed run specification then uses:

```python
from isaacsim.robot_setup.sysid.headless_job import (
    HeadlessSysIdJobRequest, run_headless_sysid_job,
)
from isaacsim.robot_setup.sysid.run_spec import SysIdRunSpec

spec = SysIdRunSpec.from_dict(run_spec_payload)
outcome = await run_headless_sysid_job(
    HeadlessSysIdJobRequest(spec=spec, raw_spec_payload=run_spec_payload, save_stage=False),
    on_prepared=require_checked,
)
```

`save_stage=False` prevents this API from saving the stage; it does not disable
all in-memory parameter writeback. Review the run spec's output/writeback choices
and use an isolated copy for experiments. The helper owns preflight and timeline
preparation but not creation/closure of `SimulationApp`. Persistent clients can
use the extension's `SysIdJobService`; do not implement a competing lifecycle.

For a first run, the extension-owned `tools/headless_sysid_solve.py` accepts
`--robot`, `--telemetry`, `--stage`, and `--recipe`, then writes a synthesized run
spec. Inspect and narrow that spec before a costly solve. Recipes are editable
starting points, not evidence that every selected family is identifiable:

| Recipe | Intended starting point | Important gate |
|---|---|---|
| `drive_calibration_inair` | Contact-free drive/friction calibration | Defaults to differentiable Featherstone; rejects armature, Ki, delay and limit scales |
| `manipulator` | Free-space arm, drives and rigid-body parameters | Needs excitation; enable end-effector residuals only with compatible tracking/backend |
| `quadruped` | Legged drives and inertial/contact behavior | Supported contact residuals and base motion; begin with a smaller parameter subset |
| `dexterous_hand` | Finger-group calibration | Tendon/mimic mapping, selected groups and supported force measurements |
| `contact_rich` | Grippers and contact fixtures | Validate collision geometry, force frames and signs before fitting |
| `full_inertial_inair` | Advanced contact-free inertial fit | Require sufficient excitation and the recipe's backend constraints |

## Query capabilities instead of inferring them from the engine name

```python
from isaacsim.robot_setup.sysid.actuator_compatibility import resolve_simulation_compatibility
from isaacsim.robot_setup.sysid.backend_capabilities import resolve_backend_capabilities

compatibility = resolve_simulation_compatibility(spec.simulation)
capabilities = resolve_backend_capabilities(spec.simulation)
if capabilities is None:
    raise ValueError("Unsupported SysID execution configuration")
print(compatibility.actuator_runtime, sorted(capabilities.residual_channels))
```

The release/6.3 SysID contract is narrower than general solver capability:

| Rollout | Supported residuals | Parameter restrictions |
|---|---|---|
| Isaac Sim + PhysX | Position, velocity, torque, end-effector pose, contact force | All registered families; Ki/delay require explicit or mixed ownership |
| Isaac-hosted Newton | Position, velocity, end-effector pose | Joint friction excluded; torque/contact-force residuals rejected by this bridge |
| Direct Newton MuJoCo | Position, velocity, torque | Drives, friction, Ki, armature, delay, mass/COM/inertia; no joint-limit scales |
| Differentiable Newton Featherstone | Position, velocity, applied torque | Contact-free; drives, friction, mass/COM/inertia; no armature, Ki, delay or limit scales |

These are bridge contracts, not claims that Newton can never expose joint/contact
forces. Do not substitute commanded actuator effort for a missing measured
link-side force signal. Do not add XPBD, VBD or Kamino to the direct SysID solver
menu merely because the stage adapter registry recognizes them.

`auto` resolves to implicit drives for hosted Isaac Sim, mixed ownership for
direct MuJoCo, and explicit PD for differentiable Featherstone. `mixed` gives
existing explicit actuators only their target joints. Selecting Ki or physical
command delay can require `explicit_actuator_policy=promote_selected`; make that
model change intentional. The bridge uses temporary session-layer promotion and
validation-gated writeback rather than replacing every joint's drive.

## Data and parameter gates

1. Match telemetry names/order to actual DOFs and separate commands from measured
   states. Check timestamps, units, finite values and train/validation chunks.
   A position-only command fallback may be supported, but it cannot establish a
   missing real controller's command/response relation.
2. Use `build_sysid_check_report` and the headless preflight. Unknown
   identifiability is not a pass. Tune a small identifiable parameter family
   first; hold masses/inertias fixed for a drive-only calibration unless the
   data can distinguish the effects.
3. Many optimizer entries scale authored baselines: multiplying zero stiffness,
   damping or friction cannot identify a nonzero value. Read zero-baseline
   verdicts; deliberately seed a physically supported baseline or remove the
   parameter. Never silently change a velocity/effort joint into a position one.
4. Analytical inertial/friction seeding requires appropriate fixed-base topology,
   excitation, a well-conditioned/full-rank regressor, bounded solutions and
   explicitly declared link-side torque semantics. External or unknown torque
   is not interchangeable with transmitted joint torque.
5. Treat telemetry command alignment as a recording-time correction. Physical
   actuator delay is a per-DOF plant parameter, quantized to physics steps and
   persisted as `newton:delaySteps`; do not count both offsets twice.
6. Direct MuJoCo requires uniform sampling. Run preparation can resample; direct
   bridge callers must provide that grid. Record physics/command sampling and
   substeps. Held/unmapped joints can still destabilize the whole rollout.

## Acceptance and writeback

Compare authored launch values and accepted fitted values on the **same**
independent validation chunks, resets, limits, timing and residual weights.
Report per-joint and overall error, saturation/divergence, and regressions as
well as improvements. Without a holdout, label the result training-data replay.
A small optimizer cost alone is not an acceptance criterion.

Sensitivity span is not a statistical confidence interval. Keep weakly
identified parameters qualified. `parameters_written` means authoring succeeded;
`live_parameters_applied` is separate, and neither proves durable disk
persistence. Save/reopen and repeat acceptance on the deployment engine/solver,
controller runtime and timestep, particularly when fitting with a different
bridge. Preserve physics variants and relative payloads.

Implementation owners: `isaacsim.robot_setup.sysid` modules
`actuator_compatibility`, `backend_capabilities`, `recipes`, `check_report`,
`headless_job`, `execution`, `usd_parameter_io`, and the three runtime bridges.
The recipe definitions are under its `resources/presets/` directory.
