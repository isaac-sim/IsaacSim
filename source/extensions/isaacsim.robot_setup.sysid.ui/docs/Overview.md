# Overview

## System Identification UI

> **Beta:** This extension is in beta. Its workflow and APIs are not guaranteed to stay future compatible.

This extension is the interactive front end for the `isaacsim.robot_setup.sysid` backend. Open it from
**Tools > Robotics > Asset Editors > System Identification**.

The window guides a run through five steps. Each of the first three is validated before the next one unlocks, and its validation
report includes the backend's findings about that step's settings:

1. **Robot** selects the articulation root and the simulation engine, device, and clone layout.
2. **Parameters** selects the joints and links to identify and each parameter's initial value and bounds.
3. **Motion Data** loads recorded telemetry, aligns commands, and defines the training and validation segments.
   Only the part of the recording that the segments span is analyzed and solved. Validating the step runs the
   backend Check, which reports parameters that cannot be identified from the training segments.
4. **Solve** checks the whole setup again when the step opens and lists anything that blocks the solve, warnings
   about its own settings, and suggested fixes above the Start button. Preflight errors and Check blockers
   prevent the solve. The step then prepares and runs the identification, reports progress, and can be
   cancelled. When the run specification requests it, the selected parameters are written to the stage; save
   the stage to keep them.
5. **Results** lists each parameter's authored and identified values with its sensitivity-based confidence,
   summarizes validation, and exports the run report next to the telemetry, or to your home directory for the
   bundled sample recording and for a setup that has neither a recording nor a saved stage.

The window builds the same `SysIdRunSpec` that the backend's headless tools accept, so a run configured here
can be repeated from the Python API or command line. A workflow preset in the **Options** menu is one of the
backend's bundled recipes. See {ref}`isaac_sim_robot_setup_sysid_workflow` for the step-by-step reference.
