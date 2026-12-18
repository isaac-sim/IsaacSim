# Overview

The `isaacsim.robot_setup.gain_tuner.ui` extension provides the interactive Gain Tuner. Open **Tools > Robotics > Gain Tuner**. Core tuning and test execution live in `isaacsim.robot_setup.gain_tuner`.

```{image} ../../../../source/extensions/isaacsim.robot_setup.gain_tuner.ui/data/preview.png
---
align: center
---
```

## Window layout

The sticky header shows the robot, active backend, solver, and two tabs. Switching tabs returns the scrollable page body to the top.

| Tab | Controls |
| --- | --- |
| **Gain Settings** | Joint table, focused-joint detail editor, current test results, and save targets. |
| **Test Gains** | Test mode, per-joint selection and sequencing, test home, run/cancel controls, results, and charts. |

The gain table supports search, a column picker, **Ctrl**-click toggles, and **Shift**-click ranges. Editing a selected cell applies to every selected editable row; unsupported cells are skipped. Selecting one row exposes its detail editor. Mimic joints are excluded.

Only the active gain source is editable: Newton actuator, MuJoCo-native gains under the Newton MuJoCo solver, or DriveAPI. Other authored sources remain available for inspection. Editable PhysX DriveAPI gains also offer **Natural Frequency / Damping Ratio** tuning using effective joint inertia.

## Advanced joint parameters

**Advanced Actuator Parameters** exposes armature, force and velocity limits, and friction effort. Single-axis armature, friction, and velocity settings are shared between engines; edits maintain PhysX compatibility mirrors. Rotational D6 parameters under PhysX belong only to the selected axis. Translational D6 axes and Newton D6 advanced parameters are read-only.

Defaults are marked `(default)` and are not authored by inspection. The detail panel explains ignored legacy opinions, unequal friction efforts, and runtime mismatches. Newton requires restarting playback after parameter edits. See {ref}`isaac_gain_tuner_advanced_params` for units, schema precedence, and limitations.

## Testing and charts

Choose **Snap to Limits**, **Sinusoidal**, **Step Function**, **Stress**, or **dt Sweep**. Enable joints and assign sequences: joints in one sequence run together; each sequence starts at the selected home at rest. **Run Test** starts playback if needed and becomes **Cancel Test** while running.

**Test Gains Settings > Test home positions** starts collapsed. After initialization, edit the home fields in degrees or stage distance units. **Capture current** reads the live pose, **Apply home** moves the robot there at rest, and **Store in USD** writes it to the stage root layer. Use **File > Save** to persist it; saving gains separately does not save the home. Controls are disabled during a test. See {ref}`isaac_gain_tuner_test_home`.

| Test modes | Result display |
| --- | --- |
| **Sinusoidal**, **Step Function** | Metric blocks for joints selected in the chart picker. |
| **Snap to Limits**, **Stress**, **dt Sweep** | Overall verdict and a row per tested joint. |

Charts show commanded and observed positions; Effort appears only when the backend reports measured forces. Range handles and numeric bounds control the view, resizing preserves the selected time range, and **Fit Frame View** restores the full extent. **Value Readout** reports selected joints at the hovered time. dt Sweep also plots settling time and steady-state error against timestep.

Engine changes rebuild the controls and clear old results while retaining the same robot's selected home. Re-run tests after changing engines or solvers. See {ref}`isaac_gain_tuner` for test settings and result interpretation.

## Saving

The **Save Target** row writes DriveAPI gains and shared joint settings to the selected physics layer, defaulting to `physics.usda`. PhysX axis settings retain their API instances on the PhysX overlay when available. MuJoCo mirroring is **off by default**; Newton actuator writeback uses the actuator's layer. See {ref}`isaac_gain_tuner_save_targets`.

## Implementation

`UIBuilder` connects window, timeline, physics, and stage events. `gain_table_model` and `gain_display` resolve row values and editability; `BackendContext` detects the active engine, solver, and save targets. `home_pose_widget`, `test_table_widget`, and the chart widgets provide the corresponding controls. The UI uses the core extension's tuning and save APIs.
