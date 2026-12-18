# SimReady Profile Validation UI

The SimReady Profile Validation UI provides a guided workflow for validating the current USD stage or a selected USD
asset against the profiles bundled with the SimReady foundation tiers.

The floating window opens within the application bounds and supports resizing and docking.
**Robot Assets** is selected initially when available; otherwise the selector uses the first permitted profile.

Open **Window > SimReady Asset Validation**, choose an asset source and profile, and select **Validate Robot** or **Validate Props**. Results are
grouped by feature and requirement and include pass, failure, warning, error, and not-implemented states. Failed checks include the
validator message, affected USD location, requirement guidance, and available repair suggestions.

The configuration card contains the current-stage checkbox, asset path and folder picker, profile search field, version,
and optional features. The status bar shows live progress with a cancel icon, then status counts when validation completes.
Use the filter controls above the results tree to search or focus on failures and actionable findings. Select a result
to inspect guidance, locations, documentation, and repair actions in the panel on the right. **Export Report...**
saves the completed run as JSON.

Fixes are available only when a validator supplies an existing fix callback and a valid edit target. Fixes apply only
to the current stage and require explicit confirmation. The extension does not automatically save the stage.

## Profiles

The profile search field displays readable labels while retaining the bundled profile IDs internally:

- `Robot-Body` displays as **Robot Assets**
- `Robotics-Prop` displays as **Props**

Configure `exts."isaacsim.asset.validation.ui".profileFilter` with profile IDs to exclude from the selector. The
default hides the packaging, material, NuRec, assembly, and open-taxonomy profiles, so the UI shows the robotics
profiles: **Robot Assets**, **Props**, **Robot Gripper**, **Robot Assembly**, and **Asset Optimization**. Set the list to
`[]` to show every bundled profile.

Profiles reference SimReady features and capabilities through selectors, which the extension resolves with the
SimReady tier contract resolver. The version selector lists only profile versions whose required contracts are
installed; for example, versions that require Newton runtime features are hidden until a Newton tier is available.
Optional features and capabilities both appear as optional controls.

Override selector labels with `exts."isaacsim.asset.validation.ui".profileNames.<Profile-Id>`. Unlisted IDs keep the
generated pretty name.

Set `exts."isaacsim.asset.validation.ui".docsUrl` to change the base URL opened by **Open requirement docs**.

Click the search icon or profile field to open its attached search popup. Type a name or profile ID to filter the
permitted profiles, then select a result or press Enter. An empty query lists all permitted profiles. Escape or a click
outside the popup dismisses the search without changing the current profile. A white checkmark identifies the active profile.

## Saved-asset integration

Review Save can optionally validate a successfully persisted asset using the shared profile and version selector.
The default report is `<asset filename>.simready-validation.json` beside the root asset; its location can be changed.
A fresh worker process excludes dirty live layers and session opinions. Saved-file findings are read-only and report
export retains the original timestamp, profile, asset URI, and run outcome. Transition saves validate and write the
report without opening or focusing this window, then continue automatically after a successful save.

The public `ProfileSelector` component and `start_saved_asset_validation` API are available to enabled UI clients.
`show_results=False` performs report-only validation without touching a results window. Visual requests reserve
this window synchronously and refuse to replace a running validation.

## User Guide

See the Isaac Sim user guide page **Robot Setup > Asset Validation** for screenshots, the Robot Assets procedure, and a
control reference for every button in the window.
