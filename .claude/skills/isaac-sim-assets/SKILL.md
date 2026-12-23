---
name: isaac-sim-assets
description: "Locate Isaac Sim 7.x assets via ISAACSIM_ASSET_ROOT, hosted or local roots, and offline packs. Use for missing or unreachable assets; not for installing Isaac Sim or authoring USD."
license: Apache-2.0
metadata:
  author: NVIDIA Isaac Sim Team <info@nvidia.com>
---

# Isaac Sim Assets

## Purpose

Point Isaac Sim 7.x library code and examples at the right asset root (hosted or local), and
diagnose assets that fail to load.

> **Planned change:** The Isaac Sim asset catalog is moving to a Hugging Face (HF) asset
> database. When that lands, asset discovery and download will change and this skill must be
> reworked. Until then, follow the conventions below.

## Prerequisites

- Isaac Sim 7.x libraries installed (wheels or `isaacsim-cli`) or a configured developer build.
- Network access to the hosted asset root, or a fully extracted local asset pack.

## How 7.x resolves assets

Use `get_asset_root_path()` from the standalone `isaacsim-storage` package. It reads
`ISAACSIM_ASSET_ROOT` on each call and returns the public Isaac 6.3 asset root when the
variable is unset, empty, or whitespace-only. Leading and trailing whitespace is removed
from an override. The function does not check availability or download assets.

Kit settings such as `/persistent/isaac/asset_root/*`, **Utilities > Check Default Assets Root Path**,
and `ISAACSIM_ASSET_REGION_PROFILE` do not exist in the standalone libraries.

Consumers append an asset-relative path, as the shipped examples do:

```python
import posixpath

from isaacsim.storage.native import get_asset_root_path

ROBOT_USD = posixpath.join(
    get_asset_root_path(),
    "Isaac/Robots_Multiphysics/Turtlebot/Turtlebot3/turtlebot3_burger/turtlebot3_burger.usda",
)
```

- `ISAACSIM_ASSET_ROOT`, when non-empty after stripping surrounding whitespace, wins. Otherwise the shared
  hosted default is used.
- The root is the **versioned** directory: it contains `Isaac/` (and `NVIDIA/` for complete
  packs). Relative asset paths are joined below it and must keep the published directory
  structure.
- The function removes trailing separators while preserving filesystem roots. Use
  `posixpath.join` for forward-slash asset paths, including URLs.
- Declare `isaacsim_storage` with the `python` surface in consumer `isaacsim.toml` manifests.
  New consumers that load external assets should use the shared function.
- Consumers using only local or generated scenes need no asset-root configuration; the Sim Viewer's
  default falling-cube scene is local.

## Remote versus local roots

`isaacsim.client.stage.Stage.add_reference` (backed by `isaacsim.usd.openusd`) accepts:

| Root | Behavior |
|---|---|
| Local directory or `file://` | Opened by OpenUSD immediately; missing files fail at reference time. |
| `https://` or `omniverse://` | Plain OpenUSD has no resolver for these. The reference is authored unresolved and resolved later by the OVStage runtime after `context.finalize()`. Variant selections are authored unchecked, with a warning. |

Consequences:

- Pure OpenUSD workflows (measuring, inspecting, importer post-processing) need a **local**
  root. Use a local asset pack for those.
- A typo in a remote path is not reported at authoring time; it surfaces only when the runtime
  resolves the stage. Verify the path against a local copy or the hosted listing first.
- The first run against a hosted root downloads assets and is slow; examples note this in
  `isaacsim.toml`.
- The asset transformer (`isaacsim.asset.transformer`) leaves remote assets as external
  references unless a client is registered with
  `isaacsim.asset.transformer.rules.services.set_remote_asset_client`.

## Workflow

### 1. Identify the access mode

- **Hosted default:** leave `ISAACSIM_ASSET_ROOT` unset.
- **Local or mirrored root:** set `ISAACSIM_ASSET_ROOT` to the versioned root.
- **Missing asset:** first find out whether the resolved root is wrong or the asset is absent
  from that root.

### 2. Use a local asset pack

Download and verify every part of the asset pack before extraction. Confirm that the
extracted versioned root contains the `Isaac` directory (and `NVIDIA` for a complete pack),
then point the variable at it:

```bash
export ISAACSIM_ASSET_ROOT="$HOME/isaacsim_assets/Assets/Isaac/VERSION_DIRECTORY"
isaacsim-cli run motion_generation.differential_drive
```

```powershell
$env:ISAACSIM_ASSET_ROOT = "C:/isaacsim_assets/Assets/Isaac/VERSION_DIRECTORY"
isaacsim-cli run motion_generation.differential_drive
```

Use a pack matching the version selected by the shared storage default (currently Isaac 6.3),
or verify that the assets expected by the consumer are compatible with your override.

### 3. Clear an override

An unexpected root almost always comes from a stale `ISAACSIM_ASSET_ROOT` in the shell or a
test environment overlay (`[test.environment]` in `isaacsim.toml`). There is no persistent
setting to reset in 7.x.

```bash
unset ISAACSIM_ASSET_ROOT
```

```powershell
Remove-Item Env:ISAACSIM_ASSET_ROOT -ErrorAction SilentlyContinue
```

### 4. Verify and diagnose

- Print the resolved root and the final asset URL or path before referencing it.
- For a local root, check that the file exists on disk.
- For a hosted root, check that the URL is reachable from the host (proxy and firewall) and
  distinguish access denied, transport errors, and missing objects.
- After `context.finalize()`, check that the referenced prim has children; an empty prim means
  the runtime could not resolve the reference.

### 5. Library tests

Library unit tests do not use the asset root; they read registered test data through
`ISAACSIM_TEST_RESOURCE_ROOT`.
See the [testing guide](/docs/isaacsim_libraries/development/testing.rst) for resource registration
and test selection.

## Limitations

- `get_asset_root_path()` resolves configuration only; it does not discover, download, or validate assets.
- Hosted regional routing (6.x Asset Region Profiles) has no 7.x equivalent.
- Asset discovery will change when the catalog moves to the Hugging Face asset database.

## Troubleshooting

| Error / symptom | Cause | Solution |
|---|---|---|
| Referenced prim is empty after `finalize()` | Remote reference could not be resolved | Check the printed asset URL and network access, or switch to a local root |
| Example loads assets from an unexpected location | Stale `ISAACSIM_ASSET_ROOT` in the shell or `isaacsim.toml` test environment | Clear the override (step 3) and re-run |
| Local file not found | Pack lacks the asset expected by the consumer | Use a pack matching the shared storage default, or verify the asset under the override root |

## Boundaries

- Do not install Isaac Sim or set up the CLI; start with the [root README](/README.md)
  for installation and source setup.
- Do not author or fix USD content; route to `usd-pipeline` or `urdf-mjcf-to-usd-conversion`.
- Do not recommend Kit-only asset APIs, settings, or menu items for 7.x code.
- Do not edit the user's `omniverse.toml`.
