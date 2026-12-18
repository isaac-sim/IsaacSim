# Overview

```{image} ../../../../source/extensions/isaacsim.asset.transformer.ui/data/preview.png
```

The Asset Transformer extension provides a UI for applying configurable transformation actions to USD assets. It enables users to restructure, split, and modify USD files through a pipeline of ordered actions.

## Features

- **Flexible Input Sources**: Transform the currently open stage or select a USD file from disk
- **Action Pipeline**: Build a sequence of transformation actions that execute in order
- **Drag-and-Drop Reordering**: Easily reorganize action execution order
- **Per-Action Configuration**: Each action type provides its own configuration UI
- **Preset System**: Save and load action configurations as JSON presets for reuse
- **Autoload Option**: Automatically open the transformed output file after execution

## Usage

### Opening the Window

Navigate to **Tools > Robotics > Asset Transformer** in the menu bar.

### Choosing an Input File

The **Choose Input File** section offers two modes:

1. **Organize File From Stage**: Transforms the currently open USD stage. The field displays the stage's file path, or indicators like `<Unsaved stage>` or `<No stage open>`.

2. **Organize Picked File**: Select any USD file (`.usd`, `.usda`, `.usdc`, `.usdz`) from disk using the file picker.

Specify an **Output File** path where the transformed asset will be saved.

Enable **Load Restructured File** to automatically open the output file in the stage after all actions complete successfully.

### Configuring Actions

The **Set Actions** section manages the transformation pipeline:

- **Load Preset**: Load a previously saved action configuration from a JSON file
- **Save Preset**: Save the current action list and settings to a JSON file
- **Clear All Actions**: Remove all actions from the list
- **Add Action**: Add a new transformation action to the pipeline

Each action row displays:
- **Drag Handle**: Reorder actions via drag-and-drop
- **Checkbox**: Enable or disable the action without removing it
- **Expand Triangle**: Click to reveal action-specific configuration options
- **Remove Button**: Delete the action from the list

### Executing Transformations

The **Review & Execute** section shows a summary of the files that will be generated. Click **Execute Actions** to run all enabled actions in sequence.

The Execute button is only enabled when:
- At least one action is enabled
- An output file path is specified

## Preset File Format

Presets are stored as JSON files with the following structure:

```json
{
  "version": "1.0",
  "actions": [
    {
      "type": "ActionTypeName",
      "name": "Display Name",
      "enabled": true,
      "config": {
        "option1": "value1",
        "option2": false
      }
    }
  ]
}
```

## Layer Stack authoring

Open **Window > Layer Stack** to inspect one selected prim. The upper pane shows
resolved property values, USD value-source colors, and the layer supplying each resolved
value. Hover over a source to see its full layer identifier and property spec path. The
lower pane shows contributing composition layers, mapped spec paths, arcs, and each
layer's authored opinion. Both tables have independent collapsible headers, and the
highlighted divider between them can be dragged to resize their visible area. There is
no separate editor pane.

Double-click an upper property name or VALUE cell to edit its resolved supplier in place.
Double-click a lower DETAIL value cell to edit that exact layer's local opinion, including
an opinion masked by a stronger layer. The input starts from the authored local value.
Press Enter or the checkmark to apply, or Escape or the cross to cancel without writing.
Relationship editing can select explicit, added, prepended, appended, deleted, and ordered
target-list operations; changing the mode reloads that local sublist. Connections,
time-sampled values, and unsupported opinions remain read-only with an explanation.
The portable core validates value types, occurrence mapping, target paths, and conflicts;
Kit locks and USD edit permissions are checked. A committed edit is one Kit undo command.
External stage edits and selection changes refresh the inspector through USD notices.

Right-click a lower DETAIL value and choose **Move to** or **Copy to**, then a mapped
destination layer. Drag that value anywhere onto a destination layer row to preview a move;
hold Ctrl while starting a left-button drag to
preview a copy. A right-button drag opens a Move/Copy choice at the destination. The
preview shows mapped paths, both authored values, and conflicts before a transfer can
commit. Choose Move or Copy in the review; replacing an existing destination opinion
requires an explicit Override choice. **Clear Opinion** on a DETAIL cell deletes that
exact layer's whole attribute or relationship spec, including its value and metadata;
other layers and sibling properties stay intact, and Ctrl+Z restores the spec.
The cleared DETAIL cell supports double-click to author a new value. Starting
or cancelling that draft does not create an opinion. Moving or copying into an
absent destination spec requires no Override.

The inspector is feature agnostic: it displays USD composition and layer opinions
without physics-variant selectors or feature-creation controls. Mapped move/copy
operations use the portable authoring services and check active Kit layer locks.

### Interactive Save

For a recognized Isaac Sim structured asset, **File > Save** and **Ctrl+S** open a
non-dockable **Review Save** dialog when asset fields have pending edits. Review each
attribute in the compact table. Selecting a row displays its full prim path; expand
the details panel to compare the source and destination layers in aligned rows,
including their current values and proposed results. Details start collapsed. The table's Delta column shows the chosen destination's
existing authored value and proposed value. An absent local opinion is labelled
explicitly; it is not the resolved value inherited from another layer. The transformer
route is marked as recommended, and changing the destination updates the preview.
The **Selected profile** row starts with the Isaac Sim Structure profile and its
JSON path. Use the folder button to browse for another profile, or edit the path
and press Enter to review its routes. Browsing temporarily hides the review modal;
the picker starts in the current profile folder with its filename populated. Selecting a
profile, cancelling or closing the picker restores the review. The profile fingerprint
is available in a tooltip.
Save first shows **Preparing Save** while it scans, compares,
and routes fields in cancelable batches. Select or exclude individual ready fields,
choose a reachable asset layer per field or for selected compatible fields that
share its original suggested layer, or reset a field to the suggested destination.
The review groups attributes under indented composed prim paths with centered plus/minus
expansion controls matching the Stage widget icons. One **Save to** column shows the
chosen layer with a **suggested** marker when it matches the recommendation. Overrides
are identified in Status; tooltips and details retain the original recommendation.
The destination picker uses a selectable layer list and footer actions to move only
the current field or selected fields with the same original route. Attribute leaves
use display metadata or readable Property-panel-style names; tooltips and details retain
exact property names. The destination list follows the asset
default prim's composition and deduplicates repeated references to the same layer.
Explicit profile rules supply the recommendation. Without a matching rule, existing
fields retain their validated original layer, including the unique pre-edit supplier
for an override authored on the main asset. New fields without a supplier fall back
to the profile's interface-rule base layer, or the detected base reference when
unspecified. Ambiguous mappings and unavailable required destinations remain explicit.
All choices require an editable mapping and persistence validation.
Each attribute with changed authored data is one save unit. Its authored value,
time samples, definition fields and supported metadata travel together to the
chosen layer. Display name, documentation and other metadata-only attribute edits
produce no review row. Newly authored defaults that safely match the pre-edit effective
value are also omitted, including Kit-generated unchanged transform opinions. This
filter leaves their source specs intact. Cross-layer entries are also omitted when
the proposed destination data is unchanged and already matches the saved baseline,
including after a destination override. Unsaved destination data stays reviewable.
Same-site saves remain available to persist dirty data. The tree viewport grows with
the review window, and the attribute column uses the additional width. Metadata accompanying a data edit is available in its details. Fields absent from the source spec
remain intact in the destination, and dictionary metadata preserves unrelated keys.
Source attribute cleanup follows successful destination persistence; saving to the
same site retains the spec. Prim metadata and relationships remain separate units.
An attribute with unsupported connections, path-bearing fields or incompatible time
mapping stays unresolved as a whole rather than partially losing its metadata.
Composition changes, independent API list operations and deletions retain explicit
unsupported reasons.
**Needs attention (N)** appears only when unresolved edits exist; select it to
reveal them. This disclosure does not change which edits are saved. If an asset's
physics structure cannot be resolved, Review Save stays open, shows the unresolved
reason, and writes nothing automatically. A structured asset with no pending fields
also stays open with an empty-review message. **Save Selected to Layers** validates
the selection again, then writes only the selected files and closes the review
after success. Errors and incomplete saves keep the review open. Cancel,
Escape, or closing the review writes nothing. A partial file failure retains a guarded
**Retry Incomplete Save** action.

Nucleus and supported storage URLs use `omni.client` for persisted baseline reads,
permission checks, writes and readback. The portable core remains independent of
Kit. Revision checks detect stale content before writes and verify the result,
but the client has no atomic conditional-write operation; concurrent external
writers can still race with a save. Partial failures retain recovery state.
Baseline capture reads all used persisted layers, including geometry. Later reviews
skip layers whose live contents were verified against that baseline and have not
changed. A large dirty layer can still require an expensive comparison.

**Save Main Layer** has a separate scope confirmation and saves all current fields in
that one root layer; it does not persist unresolved physics files. Save As and File
options remain native. Generic and legacy assets use
native Save. Scene-only edits without eligible asset edits also use native Save; mixed
scene edits remain pending when only selected asset fields are saved. The hook applies
to interactive File Save/Ctrl+S; scripts, autosave, and close-time persistence are not
intercepted. Native saved layers are checkpointed only when their live contents match
the file on disk. After Save As changes a layer identity, reopen the stage before a
targeted Save so a new baseline can be captured without absorbing pending edits.

Under **Edit > Preferences > Stage > Save options**, set **Save Behavior** to **Transformer profile driven**
to review File Save destinations (the default), or **Direct layer save** to use Isaac
Sim's native File Save action. **Default Save Profile** appears for profile driven saves
and selects the JSON profile used for Save review, starting with the built-in profile.
Both choices persist across sessions. Needs attention
layers are saved in place only when their persisted revision still matches the one
captured for the review; a changed file remains pending with a conflict message.

### Optional SimReady validation after Save

Review Save opens centered within the application bounds, keeping its status and save controls visible.
The validation selector initially uses **Robot Assets** when that profile is available.

The **SimReady Validation** section starts unchecked in each **Review Save**. Enable **Validate saved asset**,
choose a searchable profile and explicit version, and edit or browse the **Report** location. The validator UI is
optional; if unavailable, Save remains functional and the section explains how to enable it.
The default report is `<asset filename>.simready-validation.json`, including the root asset extension. Existing
reports at that destination are replaced; a report cannot overwrite the asset itself.

Validation reads the successfully persisted composition in a separate process. Ordinary saves show read-only
results in the validator window. Save choices before New, Open, Close, or Quit validate and persist the report
without opening that window, then continue automatically. Findings and validation/report errors do not undo a
successful save. Failed, cancelled, incomplete, or stale saves never launch post-save validation.

## Extension Settings

| Setting | Description |
|---------|-------------|
| `/exts/isaacsim.asset.transformer/visible_after_startup` | Show window automatically when extension loads |
| `/persistent/exts/isaacsim.asset.transformer.ui/save_behavior` | Choose profile-driven review or direct native File Save |
| `/persistent/exts/isaacsim.asset.transformer.ui/default_save_profile` | Default JSON transformer profile for Save review |

## Creating Custom Actions

To implement a custom transformation action, subclass `AssetTransformerAction`:

```python
from isaacsim.asset.transformer.ui.actions import AssetTransformerAction
import omni.ui as ui

class MyCustomAction(AssetTransformerAction):
    ACTION_TYPE = "MyCustomAction"
    
    def __init__(self, name: str = "My Custom Action"):
        super().__init__(name)
        self._param_model = ui.SimpleStringModel()
    
    def build_ui(self) -> None:
        """Build configuration UI shown when action row is expanded."""
        with ui.HStack(height=0):
            ui.Label("Parameter:", width=100)
            ui.StringField(model=self._param_model)
    
    def run(self) -> bool:
        """Execute the transformation. Return True on success."""
        param_value = self._param_model.get_value_as_string()
        # Implement transformation logic here
        return True
    
    def to_dict(self) -> dict:
        """Serialize action configuration for preset saving."""
        return {
            "type": self.ACTION_TYPE,
            "name": self.name,
            "enabled": self.enabled,
            "config": {
                "parameter": self._param_model.get_value_as_string()
            }
        }
    
    @classmethod
    def from_dict(cls, data: dict) -> "MyCustomAction":
        """Deserialize action from preset data."""
        instance = cls(data.get("name", "My Custom Action"))
        instance.enabled = data.get("enabled", True)
        config = data.get("config", {})
        instance._param_model.set_value(config.get("parameter", ""))
        return instance
```

## Dependencies

- `omni.kit.menu.utils`: Menu integration
- `omni.kit.window.filepicker`: File selection dialogs
- `omni.usd`: USD stage access

## Known Limitations

- The Review panel currently shows placeholder output paths; actual paths will be populated by the action implementations
- Action registry for discovering available action types is not yet implemented

## Support

For issues or feature requests, contact the Isaac Sim team or file an issue in the repository.
