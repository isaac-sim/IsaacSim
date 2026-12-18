# Overview

The `isaacsim.robot_motion.leapp_deploy` extension runs policies exported with
[LEAPP](https://nvidia-isaac.github.io/leapp/) through the Motion Generation API.
Use it to connect an exported policy's joint, named-frame, and signal tensors to
`RobotState` inputs and outputs. This integration is experimental.

## Key Components

- **{class}`LeappController <isaacsim.robot_motion.leapp_deploy.LeappController>`**
  loads the exported policy, reads its required values from measured and setpoint
  states, and returns its commands in a desired state. `reset()` restores exported
  feedback values at an episode boundary.
- **{func}`create_minimal_robot_spec <isaacsim.robot_motion.leapp_deploy.create_minimal_robot_spec>`**
  reads an export's YAML to create the smallest required joint, frame, and signal
  specification. It does not load the model or read the simulation scene.

## Usage

Enable `isaacsim.robot_motion.leapp_deploy`. Keep the exported YAML and its referenced
model files together. Given an existing export at `policy/policy.yaml`:

```python
from isaacsim.robot_motion.leapp_deploy import LeappController, create_minimal_robot_spec

export_path = "policy/policy.yaml"
spec = create_minimal_robot_spec(export_path)
controller = LeappController(export_path, robot_spec=spec)
controller.reset(t=0.0)
```

Use `spec` to create measured and setpoint states matching the export, then pass
those states to `controller.forward()`. Your application applies the returned
commands to the simulated robot. The controller does not move the robot directly.

## Input and Output Conventions

Tensor semantics determine joint and frame names, component ordering, and whether
an input reads measured or setpoint state. Missing or incompatible inputs cause
`forward()` to return `None` with a warning; inference failures propagate to the caller.

Supply spatial values in the conventions expected by the export. The controller
does not transform reference frames or convert between link-origin and center-of-mass
quantities. Ambiguous implicit-frame inputs are rejected during initialization.

The extension includes the inference dependencies. ONNX export tooling and graph
visualization dependencies are not included.
