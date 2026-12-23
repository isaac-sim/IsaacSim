---
name: motion-generation
description: "Develop standalone robot motion controllers and cuMotion workflows through the library APIs and consumer examples."
license: Apache-2.0
metadata:
  author: Aaron Young <info@nvidia.com>
---

# Standalone motion generation

The registered APIs live under `source/libraries/isaacsim/robot_motion/`:
`isaacsim.robot_motion.controllers`, `isaacsim.robot_motion.cumotion`, and
`isaacsim.robot_motion.motion_generation`.

Read their module docs and tests to establish supported behavior. Use
`source/examples/series/motion_generation/` for standalone installed-package consumers.
Run through the configured library environment or matching wheels and SDKs.

Use the generic motion-generation substrate for controller-independent workflow and select
the concrete controller from its declared capabilities. Confirm solver-specific behavior,
robot description, obstacle representation, collision checking, and stepping integration in
the corresponding example. Namespace registration alone does not establish solver parity.

Keep reusable controller code in the library and use public facades in examples. Validate
observable robot state, target convergence, and collision constraints for the requested task.

Build measurements and setpoints inline with the controller’s `RobotSpec.joint_state` or
`RobotSpec.spatial_state`, using `as_robot_state=True`. Omit `names` when arrays cover the full joint or site
space in spec order. Supply names for subsets or reordered arrays. Pass only the inputs the
controller uses to `reset` and `forward`. Omit absent inputs so their defaults apply.

For a controller-only checkpoint, keep rendering out of the measured loop. The follow-target
example's `main(visible=False)` still constructs a viewer and renders offscreen; it is not a
physics-only entry point. Inspect its controller setup, joint-name/index mapping, stepping,
and target-error calculation to build a bounded probe with the public APIs. Check initial
and final tool error from measured joint positions and release the controller/world, physics
manager, and simulation context in their supported order. Do not claim contact grasping from
an IK convergence test. Use the example's asset-root contract; do not replace its HTTPS assets
with a legacy Nucleus server or modify the shared installed runtime.
