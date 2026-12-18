# Overview

The `isaacsim.gui.stage_variables` extension provides a layers-and-checkmark button with a **Stage Features** tooltip
immediately to the right of the viewport's PhysX/Newton selector. It exposes selected boolean USD expression variables,
starting with **ROS**.
The menu appears when an expression in the stage's loaded layers uses a registered variable.
Undefined variables appear off; displaying the menu does not author a value.

## Functionality

Stop simulation before changing stage variables in the active stage. Controls are disabled during playback and pause.

- Toggle a variable to author an opinion on the root layer, regardless of the current edit target.
  Other variables and their USD types are preserved. Changes remain unsaved until the stage is saved.
- Use the application's Undo/Redo actions to restore or reapply a toggle.
- The menu follows each viewport's USD context and stays icon-only at every window size.
- External edits, payload loading/unloading, and layer muting update the controls. A session-layer override or read-only root
  disables editing with an explanatory tooltip. Non-boolean variables are never coerced.
- Referenced assets can supply defaults. Differing defaults display **(mixed)**; clicking authors
  a common root-layer value. Only loaded layers participate; unloaded payloads are not discovered.
- Composition failures produce a notification; the authored opinion can be undone.
  Toggling ROS controls USD composition; it does not start simulation or enable the ROS bridge.
- Changes that would unload a layer with unsaved edits are blocked. Use **Save Layer** for the reported layer first.

A temporary USD workaround in `usd_workaround.py` guards changes to the override source.
When adding or removing a root opinion, it temporarily mutes dependent referenced layer stacks,
authors the edit, and unmutes them to rebuild their composition. This covers mixed and undefined
defaults, undo/redo, and replacements with the same sublayer count. These references briefly
leave and re-enter the stage during the command; ordinary changes to an existing root value
do not use the guard. Unsaved layers are retained; asset files are not edited or reloaded.
Guarding before the write also avoids a native USD crash that a post-write retry cannot catch.
Once USD passes the regression tests unaided, remove that module and unwrap the two
`guard_expression_variable_edit` call sites in `model.py`.

## Configure a ROS layer

Open a saved robot asset and author its ROS graphs in a separate sublayer, such as `Payloads/Ros/ros.usd`.
Save the graph layer and keep the physical robot in the base asset.
With simulation stopped, select **Tools > Robotics > ROS Layer Setup**. Confirm the automatically selected graph layer,
or use **Browse** when a choice is needed, set **Enable ROS by default**, and click **Apply**. Save the stage to keep the setup.
The command adds the ROS variable and conditional sublayer path without moving graph content or saving files.
Validation errors appear in the dialog. Save pending graph-layer edits before setup so unloading cannot discard them.
If validation finds joint simulation-state attributes outside the graphs, it asks whether you clicked Play with the ROS
layer as the Authoring Layer. Remove unintended state edits or move intended state settings to the base layer while
preserving the graphs, then save the corrected layer. Select Root Layer as the Authoring Layer before playing again.
Empty folders created by the graph tools can stay with the graphs in the ROS layer.
The picker uses Kit's USD format support, including ASCII/binary `.usd`, `.usda`, `.usdc`, and `.usdz` graph packages,
with an **All files** option. A robot stored in a format that cannot be edited in place needs a writable referencing stage.
Use **Stage Features > ROS** to toggle the graphs while stopped. Apply and toggling both support Undo/Redo.

## Expose another variable

Call {func}`register_variable <isaacsim.gui.stage_variables.register_variable>` on Kit's main thread.
Registration controls presentation and does not author variables into the stage.
The registry is independent of value type: future value editors can reuse the same API.
Only boolean toggles are implemented today; other value types remain read-only.

```python
from isaacsim.gui.stage_variables import register_variable, unregister_variable

register_variable("SENSORS", label="Sensors", tooltip="Include optional sensor assets.")
# Remove the control when the owning extension shuts down:
unregister_variable("SENSORS")
```

Re-registering a name updates its label and tooltip. Registration is application-wide;
each viewport shows only variables used by expressions in its own stage. **ROS** is registered by default and
can also be removed through {func}`unregister_variable <isaacsim.gui.stage_variables.unregister_variable>`.

A root layer can opt into the ROS control with:

```usda
#usda 1.0
(
    subLayers = [
        @`if(defined("ROS"), if(${ROS}, "./ros.usda"))`@
    ]
)
```

The guard treats an undefined ROS as off. Toggling authors an explicit boolean on the root layer;
the control remains available while the conditional sublayer is excluded. A `defined("ROS")` check
alone tests existence, so setting ROS to false would not disable an asset guarded only by that check.
