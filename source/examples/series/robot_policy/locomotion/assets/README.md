<!-- SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved. -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# H1 deployment assets

The example loads these files from `assets/`:

| File | Purpose |
| --- | --- |
| `policy.onnx` | Feed-forward H1 locomotion policy trained for PhysX. |
| `physx_env.yaml` | Exported timing, initial state, joint overrides, and spawn settings. |
| `h1_physx_IO_descriptors.yaml` | Observation and action layout used to bind the policy. |
| `provenance.json` | Policy source, ONNX conversion details, model digests, and the published source of each YAML file. The model loader verifies the ONNX digest before inference. |

`physx_env.yaml` is the published export with three values changed, which `provenance.json`
lists under `environment.changes`:

- `scene.robot.spawn.usd_path` identifies the H1 USD relative to the Isaac asset root instead
  of by an absolute URL. The stage resolves the robot and its USD dependencies from that location.
- `scene.terrain.visual_material.mdl_path` and `scene.sky_light.spawn.texture_file` are null.
  The example authors its own ground and light and does not load them.

Apply the same changes when replacing the file with a new export.
`h1_physx_IO_descriptors.yaml` is the published file, unchanged. See the
[example README](../README.md) for offline setup.
