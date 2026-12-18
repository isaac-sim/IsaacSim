# Virtual Gantry

The Virtual Gantry suspends a robot from an anchor point during bring-up and
policy testing — like a crane holding the robot so it does not fall over while
you iterate on locomotion or system identification.

It is a *runtime constraint only*: a one-sided spring-damper "rope" applied as a
per-physics-step external wrench to a single articulation body. There is no USD
joint and no kinematic anchor; all six base DOFs stay free. The rope applies no
force until the body drops past the rope length, then it pulls the body back
toward the anchor.

## Usage

1. **Create > Robotics > Virtual Gantry** authors an `IsaacVirtualGantry` prim
   (an `Xform` whose world position is the anchor), placed above the selected
   prim by default. You can also script it with
   `isaacsim.robot_setup.virtual_gantry.create_virtual_gantry(stage, path)`.
2. Set the prim's **Attach Body** relationship to the link the rope pulls on
   (e.g. the torso) and the **Articulation** relationship to the robot's
   articulation root. Move the prim to place the anchor.
3. Tune **Rope Length**, **Stiffness**, **Damping** in the property panel; a
   rope length of `-1` auto-derives from the body's height on the first step.
4. Enable and wire the gantries you want before pressing **Play**. Disable a
   running rope with **Enable / Disable** or **`G`**; shorten / lengthen it with
   **`[`** / **`]`** (the viewport must have keyboard focus). Enable new ropes
   while stopped or paused, then Play or advance a frame to admit them.

## Notes

- Discovery runs only while physics is inactive. Play captures enabled, wired
  gantries; created or newly enabled gantries wait for the next pause/resume or
  Stop/Play boundary. Disabling or deleting a running gantry removes it on the
  next physics step. Empty, disabled and unwired stages have no gantry physics
  callback; failed builds are attempted once per start boundary.
- Attribute values are read when needed; attribute edits do not drive discovery
  notices. Gains, rope length and visualization changes apply to admitted ropes
  during playback. Rewiring an admitted rope takes effect at the next start.
- Pause preserves surviving rope lengths and state; Stop releases physics views.
  The **`G`** hotkey toggles discovered gantries while inactive and admitted ropes
  while playing. Loading this extension during playback waits for an inactive
  boundary before discovering gantries.
- Rope and anchor overlays belong to each gantry's viewport scene and do not
  clear other extensions' debug drawings. No USD visuals are authored, and
  headless operation does not require a viewport.

- Backend: PhysX and Newton. The rope reads the attach link's pose and applies
  its wrench through the articulation tensor view (`get_link_transforms` /
  `apply_forces_and_torques_at_position`); that view is engine-agnostic, so no
  backend-specific code is needed. Launch `isaac-sim.sh` (Linux) or `isaac-sim.bat`
  (Windows), then select PhysX or Newton in the viewport with the timeline stopped.
- The anchor uses the prim's position only; orientation is reserved for a future
  6-DOF "soft fixture" mode.
- The force law matches the established MuJoCo virtual-gantry behavior, so a
  policy behaves the same whether suspended in MuJoCo or Isaac Sim.
