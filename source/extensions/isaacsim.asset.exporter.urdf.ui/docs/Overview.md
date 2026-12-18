# Overview

The isaacsim.asset.exporter.urdf.ui extension provides the **File > URDF Exporter** dialog for exporting USD
articulated robots to URDF format.

Uses the `isaacsim.asset.exporter.urdf` extension for the conversion API.

## Export Roots

- **Root Prim Path** selects the robot articulation to export. It defaults to the stage default prim.
- **Variant Root Prim Path** selects the prim containing the variant sets shown under **Variant Sets**. It independently
  defaults to the stage default prim, allowing variants on an asset wrapper to configure a nested robot articulation.
