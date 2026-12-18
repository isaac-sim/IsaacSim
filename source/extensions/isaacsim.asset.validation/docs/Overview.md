# Overview

The isaacsim.asset.validation extension provisions the SimReady foundation validation tiers and the `simready-validate` framework inside Isaac Sim, so Isaac Sim content can be validated against the shared SimReady requirements.

The concrete validation rules for physics, joints, drives, robot schema, and materials that previously lived in this extension have been migrated to the SimReady foundation tiers and are now the single source of truth:

- **`simready-foundation-tier-core`**: physics/geometry and robot authoring rules, including RobotCore.NoOverrides.
- **`simready-foundation-tier-isaac`**: Isaac-specific static optimization rules.

## Functionality

The extension prebundles the two tier wheels and imports their `rules_and_reqs` hubs during startup. The tier decorators register their rules with the shared `usd_validation_nvidia` registry used by `omni.asset_validator.core`, making the rules available in the **Window > Asset Validator** interface and through `simready-validate`.
This extension also registers requirement-specific authored camera, Lidar, Radar, and SPG sensor checkers. It restores their existing checker objects after registry resets so public sensor exports retain their identities.

The tiers register their rules when `usd_validation_nvidia` is first imported, which happens before `omni.asset_validator.core` resets that registry during its own startup, so this extension replays the registrations afterwards. Rules do not survive disabling and re-enabling `omni.asset_validator.core` on its own; restart Isaac Sim if that happens.

Some rules (for example the non-adjacent collision-mesh check) run a live PhysX step and therefore rely on the Isaac/Kit physics runtime, which is why this extension keeps the physics and robot-schema Kit dependencies.
