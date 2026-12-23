---
name: usd-articulation
description: "Author and validate robot joint hierarchies and robot schema data in standalone USD workflows."
license: Apache-2.0
metadata:
  author: Renato Gasoto <info@nvidia.com>
---

# USD articulation

Use the standalone robot schema distribution under `source/libraries/isaacsim_usd_schemas/robot`
and public USD APIs. Read module tests to confirm supported schema operations.

Validate the articulation root, rigid-body ownership, joint body relationships, joint axes,
limits, units, and local frames. Avoid duplicate or disconnected articulation roots and ensure
joint transforms agree in world space. For multi-arm assets, keep joint ownership explicit.

Use `usd-composition-architecture` for payload and override layout and `physics-simulation`
when validation requires stepping. A schema import alone does not prove valid simulation behavior.
