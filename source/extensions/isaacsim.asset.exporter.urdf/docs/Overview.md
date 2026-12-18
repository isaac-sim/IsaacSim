# Overview

```{image} ../../../../source/extensions/isaacsim.asset.exporter.urdf/data/preview.png
```

The isaacsim.asset.exporter.urdf extension exports USD robot assets to URDF (Unified Robot Description Format) files. It extracts joint hierarchies, link geometries, inertia properties, and physics parameters from USD stages and writes them in standard URDF XML format for use with ROS and other robotics frameworks.

## Functionality

- **USD to URDF conversion**: Exports articulated robot assets with proper joint types, limits, and dynamics
- **Inertia extraction**: Retrieves mass, center of mass, and inertia tensors from USD physics properties or PhysX-computed values
- **Mesh export**: Exports visual and collision meshes with configurable path prefixes (`file://`, `package://`, or relative paths) for ROS package compatibility
- **Collision visualization**: Supports visualization of exported collision geometry for validation
- **Variant composition**: Resolves variant selections from a configurable variant root prim regardless of request
  order. The variant root defaults to the articulation root when specified, then the stage default prim, and can be
  configured independently.
- **URDF version selection**: Exports the recommended URDF 1.2 format by default. URDF 1.0 compatibility output
  approximates capsules as bounding cylinders, omits unsupported acceleration, deceleration, and jerk limits, and
  supplies placeholder effort and velocity values when the source omits them.

## Python API

Use `variant_root_prim_path` when variant sets are authored on a prim other than the articulation root:

```python
from isaacsim.asset.exporter.urdf import UsdToUrdfConverter

converter = UsdToUrdfConverter(
    stage,
    root_prim_path="/Asset/Robot",
    variant_root_prim_path="/Asset",
    variant_selections={"Configuration": "Franka"},
)
converter.convert("robot.urdf")
```
