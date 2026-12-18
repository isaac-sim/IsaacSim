# Overview

The isaacsim.replicator.teleop.ui extension provides the desktop UI for VR teleoperation in Isaac Sim. It creates a window accessible from **Tools > Replicator > Teleop** that exposes all configuration and control surfaces for the `isaacsim.replicator.teleop` runtime.

Live input support comes from [Isaac Capture](https://github.com/NVIDIA/IsaacCapture), formerly distributed as Isaac Teleop. Isaac Teleop remains the name of its robot-in-the-loop teleoperation component. This release uses the `isaaccapture` command and import paths.

On platforms without the Isaac Capture native-input package, including Windows, the same
window remains available for profiles, target axes, UI input, visual cues,
and supported controllers. The live **Connect** button is disabled with an
availability explanation; open **Session > Manual Control > Enable** to drive targets from viewport
markers and the synthetic input controls. MCAP replay and live OpenXR input are
unavailable without the `isaaccapture` package, and PINK is omitted from the IK solver list
when its optional backend is absent.

Teleop uses the shared core interactive runtime. Teleop Setup independently inspects the current stage
without acquiring input resources or configuring controllers.

## Teleop Setup

Open **Tools > Replicator > Teleop Setup** to check stage prims. Choose a **Check type**, load the required paths
with the stage-selection **+** buttons or by typing, and click **Check**. Reset dots restore field defaults.
The window contains controller checks and findings only; physics authoring and controller configuration are manual.

Floating requires the exact **Rigid body** and an **Articulation / asset** root or containing Xform. The check
names each articulation and its enabled fixed-joint attachment, and verifies that the assembly is unanchored.
For IK, provide **Articulation root** and **End-effector body**. These name the arm's root component and the
rigid-body link positioned by IK, usually the link carrying the TCP. Label tooltips explain the selections;
the check looks for a movable joint chain between the arm and that body. Articulation structure accepts a rigid link,
a child of a link, a connected joint, or the articulation root. A placement Xform containing independent robots
is not an unambiguous link selection. Other checks use the appropriate hand scope or base / tracking-origin prim.

**Arm / gripper attachment** takes an **Arm** root, link, or containing Xform and a **Gripper asset** Xform
containing all hand links. It reports the enabled fixed joint or joint chain and its arm / gripper endpoints.
The arm's world anchor is allowed, while extra world, static, or kinematic gripper mounts are flagged. Merged
articulations and excluded fixed mounts between separate articulations are supported. This checks physical
attachment independently of IK binding, finger control, and object grasping.

Articulation structure and Base / locomotion group root annotations only when they describe identical connected
bodies, the same base, and the same anchors. Reports list the annotations and explain that they describe one
assembly. Conflicting bases and disconnected assemblies remain errors. Native IK binding retains stricter root
requirements; internal links remain ineligible for base-velocity control.

Checks leave USD, playback, profiles, and input sessions unchanged. Findings appear in the window and terminal
with concise explanations and copyable paths. Editing a field discards old findings; stage changes mark results
stale. A passing check establishes USD prerequisites, so test native binding, motion, contacts, and object holding
independently in Teleop. Prepare missing physics with the Physics authoring tools.

See {ref}`isaac_sim_app_tutorial_replicator_teleop_setup` for sample paths, selection requirements, and expected check findings.

## Key Components

### {class}`TeleopUIExtension <isaacsim.replicator.teleop.ui.TeleopUIExtension>`

**Kit extension entry point.** Registers the **Tools > Replicator > Teleop** menu item and manages the lifecycle of the {class}`TeleopWindow`.

### {class}`TeleopWindow <isaacsim.replicator.teleop.ui.teleop_window.TeleopWindow>`

**Main window** with **Session** and **Controllers** tabs, in that order. Session starts with the **Connect** / **Disconnect** action and live status above the profile selector, followed by **Visuals**, **Tracking Space**, and collapsed **Manual Control** settings. **Connect** is disabled while manual control is enabled. Controllers lists Floating, IK, Grasp, and Locomotion as vertical panels that are collapsed by default, allowing additional controller types without expanding horizontal navigation. Expanding or switching panels preserves configuration, including independent Left/Right paths, gains, solvers, and offsets. Use Isaac Sim's timeline to start and stop motion. The core interactive runtime supplies {class}`TeleopManager <isaacsim.replicator.teleop.TeleopManager>`, {class}`MarkersManager <isaacsim.replicator.teleop.MarkersManager>`, and all four controllers to this window. Teleop Setup independently inspects USD without acquiring that runtime. Settings persist under `/persistent/exts/isaacsim.replicator.teleop/`.

Recording and replay live in the standalone `isaacsim.replicator.episode_recorder.ui` extension (*Tools > Replicator > Episode Recorder*). While `TeleopManager` is alive it installs a session-injector (see {func}`install_teleop_session_injector <isaacsim.replicator.teleop.install_teleop_session_injector>`) so the standalone Episode Recorder window automatically attaches teleop controller and head-pose channels to any session it opens — no teleop-specific code in the recorder UI is required.

## UI Panels

### Profiles in Session

Save, load, delete, and validate unified {class}`TeleopProfile <isaacsim.replicator.teleop.TeleopProfile>` YAML files that capture the complete state of every panel — including each controller's desired enabled state. Profiles are stored in a configurable directory (defaults to the built-in `data/teleop_profiles/`). Expand **Manage profiles** to access **Save as**, **Delete**, and **Profile location**.

- **Load** restores all panel values and resolves prim paths when the current stage is ready. If the stage is unavailable, values and desired enabled states are retained without activating stage resources; load again after opening the target stage.
- **Save as** opens the name field; **Save** collects the current panel state (using desired-enabled intent, not runtime state) with overwrite confirmation.
- **Delete** removes a selected profile from disk.
- **Validate** runs {func}`resolve_teleop_profile <isaacsim.replicator.teleop.resolve_teleop_profile>` against the open stage for enabled controllers and visual cues, and reports errors and warnings inline. Disabled controllers retain their settings without stage-readiness warnings. Connect and Manual Control are not required.

Loading a profile prepares controllers; it does not connect input or hold a floating gripper in place.
Profiles targeting the built-in tracking origin prepare it automatically for Locomotion; custom base prims must already exist.
Tutorial presets enable visual cues on their used motion sides. Cues follow the authored TCP where known;
the Dex3 tutorial hand uses its palm frame. Unused sides stay hidden.
While stopped, enable **Session > Manual Control** or connect VR, then press **Play**.
Gravity still acts on dynamic bodies when no controller is driving them, including an attached gripper
whose handle alone has gravity disabled. A prepared Floating controller remains in standby until input is enabled.

The current profile is checkpointed when a stage closes and when the window closes. Use **Load** to restore a saved profile. Stage validation is user-triggered. Profile loading also checks file types and values, reports malformed fields, and rejects unsupported schema versions before controller changes. Schema 2 is required; old versions and step-based settings block loading with replacement names, units, and defaults. Unknown fields produce warnings. Saving validates first and atomically replaces the destination. Automatic checkpointing preserves incompatible existing autosaves so they can be updated manually.

### Session Panel

The input action at the top of **Session** connects VR or ends the active input. Ending input stops motion and resets the input markers while retaining controller configuration and display settings on the current stage. Replacing the stage releases connections, controllers, generated `/Teleop` content, the XR anchor, input values, and stage-derived diagnostics. Profile values remain visible but inactive, with an explicit prompt to load or validate them for the new stage. Retained visual-cue intent does not recreate geometry until the profile is loaded or cues are enabled again.

#### Start live VR input

Start CloudXR externally before connecting:

1. In one terminal, run `python -m isaaccapture.cloudxr.service run --accept-eula` and leave it running.
2. Open another terminal and source the environment file whose path the launcher prints:

   ```bash
   source ~/.cloudxr/run/cloudxr.env
   ```

3. From that same terminal, start the stereo VR experience:

   ```bash
   ./isaac-sim.xr.vr.sh
   ```

4. Connect the headset client, then click **Connect** in the Teleop window.

Kit selects the OpenXR runtime when the XR application starts. If you started the stereo VR experience without sourcing `cloudxr.env`, restart it from the configured terminal; clicking **Connect** cannot change Kit's active runtime afterward. The standard 2D Isaac Sim experience does not require this pre-launch step because Teleop applies the generated environment before opening its headless OpenXR session.

For complete runtime setup and troubleshooting, see [Load CloudXR environment variables](https://nvidia.github.io/IsaacCapture/main/references/cloudxr.html#load-cloudxr-environment-variables) in the Isaac Capture documentation.

**Visuals** offers **Controller meshes** first, enabled by default, followed by **Target axes** and their scale, and an inline **Visual cues** checkbox with compact **Ground Z**, **Opacity**, and **Scale** fields. Controller meshes use Kit's generic hand models from the installed XR assets without enabling XR. They stay at physical size, align to the target aim frame, and select the editable hand target when you click their geometry. Mesh visibility is a persistent user preference that profile loading preserves; when assets are unavailable the control is disabled with an explanation and target axes remain available. Axis visibility does not change input activation or remove editable target prims. Visual cues default to `/Teleop/Markers/TrackingOrigin/Left` and `/Teleop/Markers/TrackingOrigin/Right`; explicit profile paths override those sources. Reset restores a side's default marker, while trash clears the path and disables that side. **Tracking Space** holds source-coordinate conversion, custom anchoring, position offset, rotation mode, smoothing, fixed-height lock, and transform backend; stop the timeline to change these settings. Coordinate conversion and anchor pose controls transform live VR and replay headset/controller poses. Manual Control targets are already world-space and bypass those transforms, although Custom anchor remains available to locomotion's Carry Tracking Space.

**Custom anchor** selects the tracking reference, which defaults to the editable `/Teleop/Markers/TrackingOrigin`. **Use Default** returns to that built-in origin while preserving the typed custom path for later; trash clears the path and immediately uses the built-in origin. During connected VR tracking with a custom scene reference, Teleop updates `TrackingOrigin` to display the resolved origin, so direct edits to that marker are overwritten. `/World/XRAnchor` is the generated rendering output used by Kit XR in either case. Teleop owns this prim: do not move, rotate, delete, or deactivate it while connected. The label and path tooltips explain the source and output roles.

Choose the control for your task:

- **Move the workspace:** use **Offset**, or move the default `TrackingOrigin` while no Custom anchor is active. With a custom reference, move that scene prim or adjust its local offset.
- **Align tracking with a workcell:** select a persistent scene Xform such as `/World/TeleopAnchor` in **Custom anchor**, click **Set**, and choose whether to hold or follow its yaw.
- **Use a headset view:** launch `isaacsim.exp.base.xr.vr.kit`; Teleop configures the rendering anchor automatically. The desktop `isaacsim.exp.full.kit` experience supports physical VR controllers or Manual Control.
- **Diagnose alignment:** inspect the resolved output while Kit XR is active, then change Tracking Space settings or the selected source. If the generated output was deleted, disconnect and reconnect to recreate it without clearing the custom reference.

**Manual Control > Enable** replaces VR input with editable viewport targets and aligned Left/Right trigger and squeeze values. Disconnect VR and stop the timeline before enabling it. Each hand has one **Trigger (Grasp)** slider, one **Grip (Squeeze)** slider, and independent **Thumbstick X**/**Thumbstick Y** sliders. **Primary Button** uses X on Left and A on Right; **Secondary Button** uses Y on Left and B on Right. All inputs remain editable while stopped or paused, and Play consumes their current values. **Center Thumbsticks** stops analog movement. Each analog slider also has a reset glyph that returns only that input to zero. Reset glyphs on axis scale, cue appearance, tracking offsets, and smoothing restore the defaults shown in their tooltips. The default locomotion mapping uses Left X/Y for sideways/forward movement, Right X for turning, Right A/B for down/up, and Left X button for Carry Origin; Right thumbstick Y, Left Y button, and thumbstick presses have no default action. Movement releases when Manual Control is disabled, its controls are hidden, the Session page is left, or the stage closes. The panel retains one **Enable**/**Disable** button while active. **Connect** stays visible and disabled with a **Manual control enabled** status; disabling manual control restores it. Under **Tracking Space**, the **Transform backend** dropdown selects USD, USD-RT, or Fabric for teleop transform operations; rigid-body velocity commands use Tensor or USD independently.

### Recording & Replay

Recording and replay are not built into the Teleop window. Open *Tools > Replicator > Episode Recorder* to drive an {class}`EpisodeRecorder <isaacsim.replicator.episode_recorder.EpisodeRecorder>` / {class}`EpisodeReplayer <isaacsim.replicator.episode_recorder.EpisodeReplayer>` against the current stage. The Teleop window shares the session through two hooks:

- **Session injector** — {class}`TeleopManager <isaacsim.replicator.teleop.TeleopManager>` auto-installs a session injector (see {func}`install_teleop_session_injector <isaacsim.replicator.teleop.install_teleop_session_injector>`) so any session opened from the Episode Recorder window picks up `teleop/left`, `teleop/right`, and (when the backend reports a head pose) `teleop/head` channels automatically.
- **VR button** — the Meta Quest left-**Y** button is still wired to the `toggle` command via {class}`VRRecordingButton <isaacsim.replicator.teleop.VRRecordingButton>`, dispatched through the shared `EPISODE_CMD_EVENT` bus. The Episode Recorder window listens on the same bus, so the VR button starts / ends the active session without the Episode Recorder UI needing focus.

Aim / head-pose capture is controlled by carb settings (`/persistent/exts/isaacsim.replicator.teleop/record/record_aim_pose` and `.../record_head_pose`, both default `True`).

### Floating Controller Panel

Per-side (left/right) controls for {class}`FloatingRigidBodyController <isaacsim.replicator.teleop.FloatingRigidBodyController>`: prim path field validated by **Apply**, position and orientation PD gain fields (live-editable during Play), numeric XYZ rotation fields and a **Target offset** position row, enable/disable toggle, with save/load through Session profiles.

### IK Controller Panel

Per-side controls for {class}`RobotIKController <isaacsim.replicator.teleop.RobotIKController>`: articulation prim path with auto-populated end-effector link dropdown, solver selection across the four IK back-ends, method / gain / damping controls where applicable, PINK QP solver selection (`daqp` or `osqp`) with advanced PINK tuning rows, numeric XYZ rotation fields and a **Target offset** position row, enable/disable toggle, with save/load through Session profiles. During Play the **Arm** row reports the live tracking verdict. Diagnostics sample only while the Teleop window is visible, Controllers is selected, and IK Controller is expanded. A target must hold both position and orientation steady before the panel classifies failure to arrive. Workspace measurements are cached; base translation or rotation beyond tolerance, or an unreadable base pose, invalidates their reach verdict. PINK supports floating-base articulations; the Jacobian-based solvers require a fixed base.

### Grasp Controller Panel

Per-side controls for {class}`GraspController <isaacsim.replicator.teleop.GraspController>`: prim path field, built-in YAML config selector, and configure/enable/disable buttons. Profiles also carry the side's grasp drive mode. The default `trigger` mode drives every configured joint from one trigger value; `retargeted/trihand` independently maps trigger and squeeze to semantic thumb, index, and middle outputs, then resolves them to USD joints through profile `joint_aliases`. The built-in `floating_xarm_dex3_retargeted.yaml` profile configures this mode for the right Dex3 hand. **Validate** reports unsupported semantics and aliases missing from the grasp config or current USD stage.

### Locomotion Panel

Controls for {class}`LocomotionController <isaacsim.replicator.teleop.controllers.LocomotionController>`: target prim path, drive mode, linear speed (m/s), angular speed (rad/s), and enable/disable toggle. Horizontal movement is projected onto the world ground plane using the prim's heading, so axes remain correct regardless of the target prim's local frame orientation. Two workflows are supported:

- **Robot base** — set the prim path to a robot base link. Use the left primary controller button or **Session > Manual Control > Carry Origin** to toggle Carry Tracking Space and co-move the VR origin with the robot.
- **VR origin** — set the prim path to the built-in tracking-space origin marker. Carry is implicit because the locomotion prim *is* the VR origin. Use this for floating grippers that have no physical base.

The UI uses **Manual Control** terminology. Programmatic marker-driven input remains available through the runtime's `debug_tracking_enabled`, `set_debug_tracking`, and `set_debug_*` interfaces; the input-mode value remains `"debug"`.

IK **Solver tuning** shows step scale for position/LM solvers and damping for LM or the DLS inversion method.
Unsupported controls are hidden, while saved preferences remain available when switching back. Velocity target
filtering now affects the running solver. Reach and tracking verdicts continue to use measured arm diagnostics.

Teleop commands are applied before physics steps. IK **Smoothing (s)** is a time constant;
**Joint rate** is a target-rate cap in rad/s or m/s, and PINK **Rate (1/s)** sets task response.
Locomotion **Lin Speed** and **Ang Speed** apply to both Teleport and Velocity modes.
All motion integration uses the active physics timestep, independently of the experience's default rate.
Schema 2 profiles require physical-unit settings; unsupported schema versions and step-based keys block loading with update instructions.

A live grasp-binding failure disables only the affected side and displays recovery guidance in Grasp.
Stop playback, review the prim and grasp map, then Apply and Enable that side to resume.
