# Overview

The isaacsim.robot_motion.experimental.motion_generation extension provides APIs for interfacing external motion generation code with Isaac Sim. This extension enables developers to build motion planning systems by providing core components for trajectory generation, controller composition, obstacle representation, and world synchronization.

<div align="center">

```{mermaid}
graph TD
    %% Inheritance relationships
    BaseController --> SelectableController
    BaseController --> CombinedController
    BaseController --> ChainedController
    BaseController --> TrajectoryFollower
```

</div>

## Key Components

### Controllers

The extension provides a flexible controller framework built around the {class}`BaseController <isaacsim.robot_motion.experimental.motion_generation.BaseController>` interface. The {class}`SelectableController <isaacsim.robot_motion.experimental.motion_generation.SelectableController>` enables runtime switching between different controllers using selection keys, while {class}`CombinedController <isaacsim.robot_motion.experimental.motion_generation.CombinedController>` runs multiple controllers simultaneously and combines their outputs. The {class}`ChainedController <isaacsim.robot_motion.experimental.motion_generation.ChainedController>` chains controllers together, feeding the output of one controller as the setpoint to the next.

The {class}`TrajectoryFollower <isaacsim.robot_motion.experimental.motion_generation.TrajectoryFollower>` controller implements trajectory execution, requiring a trajectory to be set before use and handling timing bounds automatically. Its required scalar boolean completion signal is False alongside target commands while running and True in signal-only outputs after completion. Completion persists until a new trajectory is set; None indicates an error.

### State Representation

Both `estimated_state` and `setpoint_state` may be `None`. Each controller decides which inputs it needs.
Open-loop controllers can run without an estimate; missing required feedback causes `reset()` to return
`False` and `forward()` to return `None`. Both arguments must still be passed explicitly, for example `controller.forward(None, setpoint, t)`.

A shared {class}`RobotSpec <isaacsim.robot_motion.experimental.motion_generation.RobotSpec>` declares the ordered joint and site names used by states, controllers, and trajectories. Specs compare by their ordered joint and site names and their signal declarations (name, dtype, and shape). Signal declaration order does not matter. Independently constructed specs with identical layouts are compatible; different names or ordering are rejected.

{class}`RobotState <isaacsim.robot_motion.experimental.motion_generation.RobotState>` carries optional {class}`JointState <isaacsim.robot_motion.experimental.motion_generation.JointState>` and {class}`SpatialState <isaacsim.robot_motion.experimental.motion_generation.SpatialState>` data. Their full layouts must match the spec, but individual states can supply only a subset of quantities. Root, link, and tool frames are all named sites; `RootState` and the `root`/`links` fields are removed.

```python
spec = RobotSpec(joint_space=["shoulder", "elbow"], site_space=["base", "tool"])
state = RobotState(
    robot_spec=spec,
    joints=JointState.from_name(
        robot_joint_space=spec.joint_space,
        positions=(["elbow"], wp.array([0.5], dtype=wp.float32)),
    ),
)
```

### State Construction Helpers

Use the shared spec to construct states without repeating joint/site spaces or passing the spec again.
Shared `names` apply to all supplied arrays. Without names, bare arrays use spec order; `(names, array)` tuples select subsets independently
for each quantity. Shared names cannot be mixed with per-field tuples. The existing constructors remain available.

```python
spec = RobotSpec(joint_space=["shoulder", "elbow"], site_space=["base", "tool"])

# No names needed when providing every joint in spec order.
q = wp.array([0.0, 0.5], dtype=wp.float32)
estimated = spec.joint_state(positions=q, as_robot_state=True)

# A named subset supplies just the tool position.
target = spec.spatial_state(
    names=["tool"],
    positions=wp.array([[0.4, 0.0, 0.3]], dtype=wp.float32),
    as_robot_state=True,
)

# Without as_robot_state=True, helpers return substates that can be combined.
state = spec.state(
    joints=spec.joint_state(positions=q),
    sites=spec.spatial_state(
        linear_velocities=(["base"], wp.array([[0.1, 0.0, 0.0]], dtype=wp.float32)),
    ),
)
```

`as_robot_state` defaults to `False`. The helpers use the existing state constructors' validation,
including array shapes, dtypes, name membership, and duplicate names. They do not infer missing quantities.

### Typed Signals

Declare additional controller data with `SignalKey`, then include those keys in the shared `RobotSpec`.
Each key specifies a Warp scalar dtype and per-robot shape. `int` and `float` are accepted as aliases
for `wp.int32` and `wp.float32`; equivalent declarations compare equal. Scalars have shape `()`; their values are
arrays of shape `(1,)`. Only one robot is supported. Images can have shape `(1, 3, height, width)`.

```python
import warp as wp
from isaacsim.robot_motion.experimental.motion_generation import RobotSpec, RobotState, SignalKey

spec = RobotSpec(signals=[
    SignalKey("enabled", dtype=wp.bool),
    SignalKey("wrist_image", dtype=wp.uint8, shape=(3, 224, 224)),
])
enabled = spec.signals["enabled"]
image = spec.signals["wrist_image"]
state = RobotState(spec, signals={
    enabled: wp.array([True], dtype=wp.bool),
    image: wp.zeros((1, 3, 224, 224), dtype=wp.uint8),
})
pixels = state.signals[image]
```

Keys compare by name, dtype, and shape; an independently constructed equivalent key is also accepted.
States must have equal `RobotSpec` declarations. States may omit signals; omitted values are absent from
`state.signals`. Dtype and shape must match exactly; values are not converted or copied, and remain
on their original device. Signal mappings are returned as copies, while the arrays remain mutable.
Combining states merges disjoint signals and rejects duplicate keys, even if their values match.

The `spec.state()` helper also accepts signal keywords or a mapping of declared signal names. This resolves names to the spec's keys;
it does not change array shape, dtype, or device.

```python
image = SignalKey("wrist_image", dtype=wp.uint8, shape=(3, 224, 224))
spec = RobotSpec(signals=[image])
pixels = wp.zeros((1, 3, 224, 224), dtype=wp.uint8)
state = spec.state(wrist_image=pixels)
assert state.signals[image] is pixels
```

Use the explicit mapping for names containing punctuation or colliding with arguments,
such as `spec.state(signals={"camera.rgb": pixels})` when that signal is declared.
Unknown names are rejected. A signal cannot be supplied twice, including through both a keyword and the mapping.

### {class}`Trajectory <isaacsim.robot_motion.experimental.motion_generation.Trajectory>` and {class}`Path <isaacsim.robot_motion.experimental.motion_generation.Path>` Planning

The {class}`Path <isaacsim.robot_motion.experimental.motion_generation.Path>` class represents joint-space waypoints connected linearly and provides conversion to minimal-time trajectories using velocity and acceleration constraints. The abstract {class}`Trajectory <isaacsim.robot_motion.experimental.motion_generation.Trajectory>` interface defines continuous-time trajectories with duration and state sampling capabilities.

### Obstacle Management

The {class}`ObstacleStrategy <isaacsim.robot_motion.experimental.motion_generation.ObstacleStrategy>` system manages obstacle representations for planning. {class}`ObstacleConfiguration <isaacsim.robot_motion.experimental.motion_generation.ObstacleConfiguration>` pairs representation types with safety tolerances, while {class}`ObstacleRepresentation <isaacsim.robot_motion.experimental.motion_generation.ObstacleRepresentation>` enumerates supported geometric primitives including spheres, cubes, capsules, meshes, and oriented bounding boxes.

Not every {class}`WorldInterface <isaacsim.robot_motion.experimental.motion_generation.WorldInterface>` backend implements every representation for every shape type. If a backend raises `NotImplementedError` while adding a shape (e.g. `add_meshes not implemented`), use `ObstacleStrategy.set_default_configuration()` before initializing the {class}`WorldBinding <isaacsim.robot_motion.experimental.motion_generation.WorldBinding>` to remap that shape to a legal representation the backend supports. Some shapes, such as planes, have no alternative representation. Check the backend's own documentation for which shape/representation pairs it implements.

### World Interface

The {class}`WorldBinding <isaacsim.robot_motion.experimental.motion_generation.WorldBinding>` class initializes planning-world obstacles from USD stage objects through the {class}`WorldInterface <isaacsim.robot_motion.experimental.motion_generation.WorldInterface>`. It can then synchronize the positions and orientations of tracked obstacles; shape properties and collision-enabled state are read only after initialization.

The {class}`SceneQuery <isaacsim.robot_motion.experimental.motion_generation.SceneQuery>` class provides spatial queries against the USD stage, enabling searches for objects with specific APIs within axis-aligned bounding boxes.

## Integration

The extension integrates with isaacsim.core.experimental.objects for shape definitions and isaacsim.core.experimental.utils for core functionality. The {class}`WorldBinding <isaacsim.robot_motion.experimental.motion_generation.WorldBinding>` component specifically bridges USD scene data with motion planning algorithms by tracking CollisionAPI and RigidBodyAPI objects defined by {class}`TrackableApi <isaacsim.robot_motion.experimental.motion_generation.TrackableApi>`.
