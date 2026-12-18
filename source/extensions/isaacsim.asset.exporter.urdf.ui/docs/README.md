# USD to URDF Exporter UI

Provides the UI for exporting USD articulated robots to URDF format.

Uses the `isaacsim.asset.exporter.urdf` extension for the conversion API.

To export, go to **File > URDF Exporter** in the menu bar.

Use **Root Prim Path** to select the robot articulation or an ancestor that contains it. Use **Variant Root Prim Path**
to select the prim that owns the displayed variant sets. The variant root defaults to the stage default prim and can
differ from the articulation root.
