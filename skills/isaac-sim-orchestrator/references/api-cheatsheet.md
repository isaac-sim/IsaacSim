# Isaac Sim 7.x — API Cheatsheet

Public library APIs for orchestrating a simulation in a normal Python process. No Kit application or
`SimulationApp` is involved. Each snippet is taken from a runnable example; read the example for full context.

## Simulate (from `source/examples/series/falling_cube/simulate_cube/main.py`)

```python
from contextlib import ExitStack

import isaacsim.physics_engines.physx  # noqa: F401  -- registers the engine
from isaacsim.client.prims.composites import GroundPlane
from isaacsim.client.prims.physics import ColliderBody, RigidBody
from isaacsim.client.prims.physics_scenes import PhysxScene
from isaacsim.client.prims.shapes import Cube
from isaacsim.client.stage import Stage
from isaacsim.context.local import make_local_context
from isaacsim.physics.manager import PhysicsConfig, make_physics
from isaacsim.simulation import FrameClock, PythonParticipant, RationalRate, make_simulation

RATE = RationalRate(60)


def run(context):
    cube = RigidBody(context, "/World/Cube")
    initial = float(cube.get_world_poses()[0].numpy()[0, 2])
    for _ in range(120):
        yield  # one physics activation
    return initial, float(cube.get_world_poses()[0].numpy()[0, 2])


physics_config = PhysicsConfig()
physics_config.rate = RATE
with ExitStack() as cleanup:
    context = make_local_context()
    context.create()
    cleanup.callback(context.close)
    Stage(context).define_prim("/World")
    GroundPlane.define(context, "/World/Ground", sizes=10.0)
    Cube.define(context, "/World/Cube", sizes=1.0).set_local_poses(translations=[0.0, 0.0, 2.0])
    scene = PhysxScene.define(context, "/World/PhysicsScene")  # default Earth gravity
    scene.set_enabled_gpu_dynamics(False)
    scene.set_broadphase_types("MBP")
    ColliderBody.apply(context, "/World/Cube")
    RigidBody.apply(context, "/World/Cube")
    context.finalize()  # move the authored stage to OVStage

    simulation = make_simulation(context.stage_id)
    cleanup.enter_context(simulation)
    simulation.create()
    control = PythonParticipant(lambda _: run(context), rate=RATE)
    simulation.attach_participant("physics", make_physics(physics_config), position=1)
    simulation.attach_participant("control", control, position=2)
    clock = FrameClock(RATE)  # pass realtime=True to pace an interactive loop
    while not control.done:
        simulation.step(clock.next_interval_ns())
initial_height, final_height = control.result
```

`isaacsim.physics_engines.newton` is the Newton/Warp engine; see `physics-simulation` before switching.

## Reference an asset and add a viewport (from `series/motion_generation/differential_drive/main.py`)

```python
import posixpath
from isaacsim.client.prims.lights import DistantLight
from isaacsim.client.prims.sensors.rendered import CameraSensor
from isaacsim.client.stage import Stage
from isaacsim.rendering.lite.gl import RENDERER_ID
from isaacsim.storage.native import get_asset_root_path
from isaacsim.viewports import CameraNavigation, RenderProductSource, Viewport

CAMERA_PATH = "/Viewer/Camera"
PRODUCT_PATH = f"{CAMERA_PATH}/RenderProduct"

asset_root = get_asset_root_path()
stage = Stage(context)
DistantLight.define(context, "/World/KeyLight").set_intensities([[3500.0]])
# Defines the camera and its RenderProduct, with an LdrColor output, at PRODUCT_PATH.
camera = CameraSensor.define(context, CAMERA_PATH, provider=RENDERER_ID)
camera.get_render_products().set_resolutions([1280, 720])
camera.get_cameras().set_fields_of_view([60.0])  # 60 degrees across
stage.add_reference(
    posixpath.join(
        asset_root, "Isaac/Robots_Multiphysics/Turtlebot/Turtlebot3/turtlebot3_burger/turtlebot3_burger.usda"
    ),
    "/turtlebot3",
    variants={"Physics": "physics"},
)

# Add PRODUCT_PATH to the renderer config's render_products. After `context.finalize()` and `simulation.create()`,
# show it through `context`; a Viewer registers the viewport.
viewport = Viewport(
    RenderProductSource(context, PRODUCT_PATH),
    navigation=CameraNavigation(path=CAMERA_PATH, eye=(-0.67, -0.75, 0.44), target=(0.2, 0.15, 0.08)),
)
```

Articulations come from `isaacsim.client.prims.physics.Articulation`; controllers from
`isaacsim.robot_motion.controllers` and `isaacsim.robot_motion.motion_generation` (`motion-generation`).

## Import a robot (from `series/robot_import/import_urdf/main.py`)

```python
from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig

config = URDFImporterConfig(
    urdf_path="robot.urdf",
    usd_path="out/usd",
    fix_base=True,
    run_asset_transformer=True,  # package with Physics variants
)
usd_path = URDFImporter(config).import_urdf()
```

MJCF uses `isaacsim.asset.importer.mjcf`; see `urdf-mjcf-to-usd-conversion`.

## Run and test examples

```bash
isaacsim-cli list --available
isaacsim-cli run --source-root . falling_cube.simulate_cube
```

Module tests: `./build.sh libraries -r --test-only --test-regex '<pattern>'`.
