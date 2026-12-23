<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Export a robot to URDF

`main.py` imports a two-joint arm from URDF, then exports the imported USD robot as URDF 1.2 with
`UsdToUrdfConverter`. The converter selects the robot's `physx` Physics variant for export.
`test.py` checks the round trip and verifies that the exporter temporarily selects `physx` and
restores a different source selection afterward.

The exporter writes mesh files next to the URDF, although this arm uses only primitive shapes. Pass
`--output-dir DIR` to select an output directory. Otherwise, the example writes to a new temporary
directory.
