<!-- SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved. -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# MicroDuck ONNX policy

`microduck/newton/policy.onnx` contains the Isaac Lab MicroDuck flat-ground velocity policy for Newton.
The source is `6.2/Isaac/IsaacLab/PretrainedCheckpoints/rsl_rl/IsaacContrib-Velocity-Flat-MicroDuck_recovery_newtonmjwarp_none_rsl_rl.pt`
(SHA-256 `80df67490fa2c2ded51cb7539c07cff50827c0a20e6426b797441e1cad219276`), exported with ONNX opset 17.
Deployment reads the bundled ONNX model directly; it does not import Torch or convert models.

The actor reads 61 values: base angular velocity, projected gravity, relative joint positions, joint
velocities delayed by one control step, the last action, the velocity command, and ten head and body
pose commands. Warp-NN supports no slicing, so the export folds these steps into the first layer:

- The observation normalizer, `(obs - mean) / (std + 0.01)`.
- The 65-value binding of `IO_descriptors.yaml`, whose joint-velocity term keeps two frames: the older
  frame gets the actor weights and the current frame (values 34 to 47) gets zero weights.
- The ten pose commands at their nominal zeros, moved into the bias.
