---
name: urdf-mjcf-to-usd-conversion
description: "Convert URDF and MJCF robot descriptions with standalone importer, transformer, and schema libraries."
license: Apache-2.0
metadata:
  author: Renato Gasoto <info@nvidia.com>
---

# Standalone robot description conversion

Read the importer docs and tests under `source/libraries/isaacsim/asset/importer/{urdf,mjcf,utils}`.
Use `source/examples/series/robot_import/` for public consumer commands. Transformer APIs live
under `source/libraries/isaacsim/asset/transformer`; schema distributions live under
`source/libraries/isaacsim_usd_schemas`.

Run in the configured CMake/Pixi environment or matching installed wheels and SDKs.
Keep the original description and mesh search roots as explicit inputs; write outputs to the
requested destination. Check referenced mesh availability, units, joint hierarchy and limits,
mass/inertia, collision geometry, and composed output paths.

Validate the resulting USD through `usd-articulation` and step it through `physics-simulation`
when simulation behavior is part of the requested result. Use the build and wheel commands in the
[root README](/README.md) and the validation workflow in [TESTING.md](/TESTING.md).
Do not infer importer parity without its module tests.
