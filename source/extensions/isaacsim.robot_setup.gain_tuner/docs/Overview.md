# Overview

The `isaacsim.robot_setup.gain_tuner` extension tunes robot joint gains, runs validation tests, and saves authored parameters to USD. The interactive window lives in `isaacsim.robot_setup.gain_tuner.ui`.

```{image} ../../../../source/extensions/isaacsim.robot_setup.gain_tuner/data/preview.png
---
align: center
---
```

## Core API

{class}`GainTuner <isaacsim.robot_setup.gain_tuner.GainTuner>` manages articulation setup, joint discovery, effective inertia, registered tests, and recorded results.

| Module | Purpose |
| --- | --- |
| {mod}`isaacsim.robot_setup.gain_tuner.gain_sources` | Resolve active DriveAPI, Newton actuator, or MuJoCo-native gains. |
| {mod}`isaacsim.robot_setup.gain_tuner.joint_drive_attrs` | Inspect drive gains and control modes. |
| {mod}`isaacsim.robot_setup.gain_tuner.joint_schema_attrs` | Resolve and author advanced joint parameters. |
| {mod}`isaacsim.robot_setup.gain_tuner.usd_layer_utils` | Resolve physics layers and collect USD edits. |
| {mod}`isaacsim.robot_setup.gain_tuner.discretization_sweep` | Measure tracking accuracy across physics timesteps. |

Use `resolve_joint_gains()` to inspect the active source and `build_gain_save_plan()` / `apply_gain_save_plan()` to persist edits. MuJoCo mirroring is opt-in; Newton actuator gains save to their actuator layer.

## Test home positions

Load a robot at `/World/MyRobot`, press **Play**, and wait for its physics view to initialize:

```python
from isaacsim.robot_setup.gain_tuner import GainTuner

tuner = GainTuner()
tuner.setup("/World/MyRobot")
home = tuner.get_home_positions()
# Edit this copy within the corresponding joint limits.
tuner.set_home_positions(home)
```

`get_home_positions()` returns a copy in articulation DOF order: radians for angular DOFs and stage distance units for linear DOFs. `set_home_positions()` validates the values without moving the robot. Use `capture_home_pose()` to replace them with live positions, or `stop_test()` to apply the home at rest and stop an active test.

Each test sequence restores the selected home with zero root and joint velocities and zero joint efforts. Reinitialization and engine changes on the same robot retain it. A home outside the commanded travel triggers a warning because the initial movement contributes to Peak/RMS error.

`store_home_pose()` writes the home to the stage root layer; save that layer to retain it after reopening. Stored positions follow robot-relative joint paths and DOF identities across backend naming or ordering changes. Invalid or incompatible stored data warns and falls back to a live capture. This home applies only to Gain Tuner tests, not other applications' startup poses.

See {ref}`isaac_gain_tuner_test_home` for the interactive workflow.

## Advanced parameters and saving

`resolve_joint_param()` reports the effective value, authored opinions, and edit support; `author_joint_param()` writes a supported edit.

- **Single-axis joints:** armature, friction effort, and velocity limits use shared `NewtonJointAPI` settings under both engines. Edits maintain PhysX axis compatibility mirrors. PhysX reads axis overrides first, then legacy armature/velocity values, then shared values.
- **Rotational D6 axes under PhysX:** pass `drive_axis` to address an independent `rotX`, `rotY`, or `rotZ` instance of `PhysxJointAxisAPI`. Translational D6 axes and Newton D6 advanced parameters are unsupported.
- **Friction:** edits set equal static and dynamic efforts. Unequal PhysX pairs are read-only under PhysX; Newton can edit shared friction without flattening them. Legacy friction coefficients and passive damping remain unchanged.

Reads and saves do not author defaults. Shared parameters save to the selected physics layer; PhysX axis values and API instances save to the PhysX overlay when available, otherwise their defining layer. PhysX applies supported edits on the next step; restart playback to apply Newton edits. `copy_joint_param_to_backend()` remains a compatibility no-op because single-axis settings are shared.

See {ref}`isaac_gain_tuner_advanced_params` for schema resolution and runtime-value diagnostics, and {ref}`isaac_gain_tuner_save_targets` for save targets.


## Bounded controller comparisons

`GainCandidate`, `GainTrial`, `JointSample`, and `compare_gains` are available from
`isaacsim.robot_setup.gain_tuner`. They reuse the Kit-independent controller library;
there is no duplicate skill implementation. Supply a context-managed adapter that
initializes its controller, reads active parameters, advances one physics step,
and releases resources. The runner verifies sample timing, bounds and readback,
then saves CSV and recomputed JSON metrics. Missing measurements are never zeros.

See `standalone_examples/api/isaacsim.robot_setup.gain_tuner/compare_explicit_pd.py`
for a named Franka DOF driven by an explicit PD owner. `--steps 1` is a setup probe;
normal comparisons use `--steps 120`. Runtime changes do not persist into USD.

`format_gain_report(report)` renders measured counts, units, gain readbacks,
bounds and cleanup status for the experiment log. Retain the raw CSV/JSON too.
