---
name: usd-pipeline
description: "Inspect, measure, compose, and place USD assets with standalone Isaac Sim USD and client APIs."
license: Apache-2.0
metadata:
  author: Renato Gasoto <info@nvidia.com>
---

# Standalone USD asset pipeline

Use `source/libraries/isaacsim/{usd,client}` for supported stage, prim, and asset-client
operations. Read module docs and tests and run in a configured library or installed package
environment. Use `spatial-reasoning` for transform and bounding-box math and
`usd-composition-architecture` for layer ownership.

Before placing an asset, inspect its units, up axis, default prim, bounds, and existing transforms.
Assets may have an offset origin: calculate placement from the measured bounds rather than
assuming their origin is centered. Recompute world-space bounds after composition.

Use public APIs and parameterized asset roots. Test references, variants, and layer edits with
the selected USD backend; backend registration does not establish operation parity.
