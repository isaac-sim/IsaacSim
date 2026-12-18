# Adding a Robot

## Overview

A robot in MobilityGen is a Python class registered on `ROBOTS` plus a YAML file that holds all
its parameters.  At import time, `__init_subclass__` reads the YAML and populates every class
attribute automatically — no boilerplate `__init__` required.

**Two base classes — choose based on how the robot is controlled:**

`WheeledMultiSensorRobot` — differential-drive robots (Jetbot, DD100).  `build()` spawns
the USD asset, creates an `Articulation` at the configured `articulation_path` under the robot root, and wraps it with a
`DifferentialController`.  Wheel DOF names, wheelbase, and radius come from the `wheel:` section
of the YAML.

```python
@ROBOTS.register()
class DD100MultiSensorRobot(WheeledMultiSensorRobot):
    robot_config_path = "data/robots/dd100.yaml"

    @classmethod
    def build_sensor_rig(cls, prim_path: str) -> Module | None:
        stage = get_current_stage(backend="usd")
        stage.GetPrimAtPath(prim_path).GetVariantSets().GetVariantSet("Sensors").SetVariantSelection("Enabled")
        stage.Load(prim_path)
        return super().build_sensor_rig(prim_path)
```

`PolicyMultiSensorRobot` — policy-driven humanoids and quadrupeds (H1, Spot). The articulation
is not created directly; `build()` creates a `RobotPolicyRunner` and uses the articulation returned by
`runner.spawn()`. Implement `build_policy()` alongside `robot_config_path`.

```python
import numpy as np
from isaacsim.robot.policy.examples import RobotPolicyRunner, get_h1_spec

@ROBOTS.register()
class H1MultiSensorRobot(PolicyMultiSensorRobot):
    robot_config_path = "data/robots/h1.yaml"

    @classmethod
    def build_policy(cls, prim_path: str) -> RobotPolicyRunner:
        return RobotPolicyRunner(
            get_h1_spec(),
            prim_path=prim_path,
            position=np.array([0.0, 0.0, cls.controller_z_offset]),
        )
```

Both inherit from `MobilityGenMultiSensorRobot` (defined in
`isaacsim.replicator.experimental.mobility_gen`).  The sensor rig, chase camera, occupancy map,
and control parameters are identical and come entirely from the YAML.

---

## Step 1 — Write the YAML

Use the shipped `data/robots/dd100.yaml` as a complete differential-drive example. Paths are relative to the configured Isaac asset root:

```yaml
asset_path: /Isaac/Robots/Clearpath/DD100/dd100.usda
articulation_path: Geometry/base_link/chassis_link
physics_dt: 0.005
z_offset: 0.1

chase_camera:
  base_path: Geometry/base_link/chassis_link
  x_offset: -1.0
  z_offset: 0.7
  tilt_angle: 60.0

occupancy_map:
  radius: 0.4
  collision_radius: 0.35
  z_min: 0.05
  z_max: 0.5
  cell_size: 0.05

control:
  keyboard_linear_velocity_gain: 0.5
  keyboard_angular_velocity_gain: 1.0
  gamepad_linear_velocity_gain: 0.5
  gamepad_angular_velocity_gain: 1.0

random_action:
  linear_velocity_range: [-0.3, 0.5]
  angular_velocity_range: [-0.75, 0.75]
  linear_acceleration_std: 1.0
  angular_acceleration_std: 5.0
  grid_pose_sampler_grid_size: 5.0

path_following:
  speed: 0.5
  angular_gain: 1.0
  stop_distance_threshold: 0.5
  forward_angle_threshold: 0.7853981633974483
  target_point_offset_m: 1.0

wheel:
  dof_names:
    - front_left_wheel_joint
    - front_right_wheel_joint
  base_m: 0.4523
  radius_m: 0.049
  chassis_subpath: Geometry/base_link/chassis_link

sensor_rig:
  sensors:
    - name: zed_x_left
      type: camera
      sensor_prim_path: Geometry/base_link/chassis_link/front_0_mount/post_0_link/post_0_mount/camera_0_camera_link/zed_x_mount/zed_x/base_link/ZED_X/CameraLeft
      width_px: 960
      height_px: 600
    - name: zed_x_right
      type: camera
      sensor_prim_path: Geometry/base_link/chassis_link/front_0_mount/post_0_link/post_0_mount/camera_0_camera_link/zed_x_mount/zed_x/base_link/ZED_X/CameraRight
      width_px: 960
      height_px: 600
```

## Step 2 — Scaffold the sensor_rig section

Run `generate_sensor_rigs.py` to discover all `UsdGeom.Camera` prims in the robot USD and
write their prim paths into a separate local inventory. The script resolves the configured asset root,
so run it from the repo root with absolute YAML paths:

```bash
BUILD=./_build/linux-x86_64/release
SCRIPT=source/extensions/isaacsim.replicator.mobility_gen.examples/scripts/generate_sensor_rigs.py
DATA=source/extensions/isaacsim.replicator.mobility_gen.examples/isaacsim/replicator/mobility_gen/examples/data/robots

# Inspect without writing:
"$BUILD/python.sh" "$SCRIPT" --list "$DATA/dd100.yaml"

# Write a local inventory without changing the reviewed config:
"$BUILD/python.sh" "$SCRIPT" --output-dir /tmp/dd100-sensor-inventory "$DATA/dd100.yaml"
```

The local inventory lists supported cameras and comments out unsupported sensors. Keep the reviewed `zed_x_left` and `zed_x_right` names and 960×600 resolutions from `dd100.yaml`. Do not replace other robots' configs.

### Why only width_px / height_px — not focal length, aperture, or distortion?

`width_px` and `height_px` control the **render product resolution**: the pixel buffer
`MobilityGenCamera` allocates when it calls `rep.create.render_product(prim_path, (width, height))`.
This is a MobilityGen-specific rendering parameter that is not stored anywhere in the USD prim.

All other camera parameters — focal length, apertures, distortion coefficients, extrinsics — are
**already stored in the USD camera prim** and travel with the robot USD asset.  MobilityGen reads
them directly from the stage at render time, so there is nothing to configure in the YAML.  If you
need to override them (e.g. apply measured calibration on top of the nominal USD values), use
`save_sensor_overrides` / `apply_sensor_overrides` from `isaacsim.replicator.experimental.mobility_gen`.

## Step 3 — Write the class

The DD100 asset uses a `Sensors` variant. Enable it before binding its existing cameras. Add this class in `isaacsim.replicator.mobility_gen.examples/robots.py`:

```python
@ROBOTS.register()
class DD100MultiSensorRobot(WheeledMultiSensorRobot):
    robot_config_path = "data/robots/dd100.yaml"

    @classmethod
    def build_sensor_rig(cls, prim_path: str) -> Module | None:
        stage = get_current_stage(backend="usd")
        stage.GetPrimAtPath(prim_path).GetVariantSets().GetVariantSet("Sensors").SetVariantSelection("Enabled")
        stage.Load(prim_path)
        return super().build_sensor_rig(prim_path)
```

`__init_subclass__` reads the YAML at import time and populates all class attributes
automatically.  The robot is immediately available by name in the UI and in `load_scenario()`.
