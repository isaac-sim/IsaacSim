<!-- SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved. -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- `PolicyEnvConfig` reads exported timing, initial state, materials and implicit drive settings.
  It also supports legacy Newton exports with `wxyz` rotations.
- `IsaacLabPolicyController` uses a `RobotSpec` with the same joint order as the bound policy.
  Set `root_site_name` if the root site has a name other than `"root"`.
- `load_policy_model()` loads a policy with Warp-NN (`WarpOnnxPolicyModel`), ONNX Runtime
  (`OnnxRuntimePolicyModel`) or TorchScript (`TorchScriptPolicyModel`), and `bind_policy()` resolves its joint
  order against the robot. Install the `isaacsim-robot-motion` extras `policy`, `policy-onnx`,
  `policy-onnx-cuda` or `policy-torch`. TorchScript requires a trusted model digest.
- `configure_articulation()` applies the exported implicit-drive settings, such as armature and velocity limits.
- `ArticulationPolicyAdapter` reads live root and joint state and applies commands to implicit drives.
  CUDA policies support position targets only. `BatchedArticulationPolicyAdapter` groups robots
  with the same joint order in one simulation.
- `reset_articulation()` restores exported joint state and root velocities on CPU. It preserves root placement
  unless you set `reset_root_pose=True` to apply the exported pose in world coordinates.
