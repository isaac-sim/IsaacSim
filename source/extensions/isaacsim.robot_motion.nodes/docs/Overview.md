# Overview

The `isaacsim.robot_motion.nodes` extension adapts experimental motion-generation
`BaseController` implementations to OmniGraph. **Create Controller** constructs
controllers, and **Controller Runtime** runs them. Graph adapters pass handles to the
same `RobotState` objects, including their joints, sites, and typed custom signals.

Use the `combined` factory to construct motion-generation `CombinedController`
structures from child factory/parameters recipes. One `ControllerRuntime` executes
the complete tree and one `ApplyJointState` submits its combined output. Child
controllers share the spec and inputs; reset propagation, conflicts, and missing
outputs follow the motion-generation structure's behavior.

## Key Components

{class}`ObjectSlot <isaacsim.robot_motion.nodes.ObjectSlot>` publishes Python objects
through transient, graph-scoped handles. Producers own their slots and close them on
reset and removal. {func}`resolve_object <isaacsim.robot_motion.nodes.resolve_object>`
checks graph instance, object type, and optional simulation timestamp. Handle values
are process-local and must be recreated after loading a saved graph. Custom OGN
producers use `(node.get_graph().get_path_to_graph(), graph_instance_id)` as their scope.

{func}`register_controller_factory <isaacsim.robot_motion.nodes.register_controller_factory>`
registers trusted constructors receiving `robot_spec` and keyword parameters. Factories
can capture models, world bindings, and other dependencies that cannot be encoded as
pins. Each call must return a fresh controller. Register factories before executing
the graph, and remove registrations with
{func}`unregister_controller_factory <isaacsim.robot_motion.nodes.unregister_controller_factory>`
when their owning extension shuts down. The built-in factories are `differential_drive`,
`holonomic`, `ackermann`, and `combined`.

```python
from isaacsim.robot_motion.controllers import DifferentialDriveController
from isaacsim.robot_motion.nodes import register_controller_factory

register_controller_factory(
    "configured_drive",
    lambda *, robot_spec: DifferentialDriveController(
        robot_spec=robot_spec,
        left_wheel_joint="left_wheel",
        right_wheel_joint="right_wheel",
        wheel_radius=0.03,
        wheel_base=0.1125,
    ),
)
```

## Integration

To create the graph from Python, call
{func}`create_controller_graph <isaacsim.robot_motion.nodes.create_controller_graph>`
on a stopped stage. It scans the selected articulation's joint names and wires
a joint or spatial goal with optional joint feedback. Set the factory, any site
names, and the setpoint before starting playback.

Use `ComposeRobotStateFromJointState` for joint-only inputs and
`ComposeRobotStateFromSpatialState` for site-only inputs. These nodes wrap
`RobotSpec.joint_state(..., as_robot_state=True)` and
`RobotSpec.spatial_state(..., as_robot_state=True)` respectively, with optional
`names` selecting a shared subset and empty arrays omitting quantities. Supply at
least one quantity. Use `ComposeRobotState` for mixed joint and site data or to add
disjoint quantities to a `baseState` produced at the current simulation time.

Every controller and state in a coordinated robot shares an equal `RobotSpec` with
complete ordered joint and site spaces. Controllers can populate different subsets
and different quantities; position, velocity, and effort commands can coexist. State
composition rejects overlapping joint/quantity entries, site/quantity entries, and
signal keys. It does not silently choose a controller priority.

Use one simulation clock throughout the graph. Chain execution through all required
producers, controller calls, composition, conversion, and final articulation application.
Current estimates and merged command states must have the current timestamp. Setpoints
may be retained across ticks. Missing required output suppresses downstream execution;
it does not issue a zero command or clear a previously applied articulation target.
Applications needing a watchdog or another failure response must implement that policy.

`ApplyJointState` accepts a current `RobotState`, `robotPath`, and `time`, and resolves
joint names against the articulation. It submits position/velocity drive targets and
joint efforts through physics; it does not teleport the robot or directly overwrite
measured joint states or root poses. Only supplied quantities are commanded, and
`execOut` means commands were submitted, not that the robot reached the targets.

Keep `RobotStateToJointCommands` when inspecting/processing command arrays or using
Articulation Controller's conditioning inputs. The articulation conversion uses full
spec joint order, an empty array for an absent quantity, and NaN for uncommanded
entries in a present quantity. Connect the execution
output along with the names and all three command arrays to Articulation Controller.
Configure robot drives consistently with the commanded quantities, particularly effort
control. Spatial measurement supplies world-frame site poses; other spatial quantities
and custom signals come from application-specific producers.

Controller execution resets before first use, on a reset rising edge, time rewind,
controller replacement, or Stop/Play. Graph instances own separate resources, and a
controller instance cannot be executed by multiple runtimes. Pause retains history.
The deprecated `isaacsim.core.api.controllers.BaseController` interface needs an adapter.

The standalone example
`standalone_examples/api/isaacsim.robot_motion.nodes/so101_controller_graph.py` copies a
local SO101 package, authors a graph with arm position and gripper effort controllers,
and records rendered motion with measured joint traces. Pass `--asset` and an
`--output` directory outside the robot package. Use `--extension-path` when running
against a separately staged extension. Rerun the example to create a new demo
session and register its factory. The example authors drive settings in the output scene.
