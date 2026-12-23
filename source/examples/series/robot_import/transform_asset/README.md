<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Restructure an imported robot

`main.py` imports a one-joint arm from URDF with `run_asset_transformer=False`, which leaves a
single unstructured USD file. It then registers the built-in rules and runs the default profile
(`DEFAULT_PROFILE_PATH`) with `AssetTransformerManager`. The result has the same layout that the
importers produce by default. Geometry, materials, and physics have separate payload layers, with
`physx` and `mujoco` Physics variants. The example prints each rule's result. To select an output
directory, pass `--output-dir DIR`. Otherwise, the example writes to a new temporary directory.
