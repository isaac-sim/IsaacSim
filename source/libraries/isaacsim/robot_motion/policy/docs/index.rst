.. SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
.. SPDX-License-Identifier: Apache-2.0

Robot policy
============

Use ``isaacsim.robot_motion.policy`` to run an Isaac Lab robot policy with the motion-generation
``BaseController`` interface. Your application sets up the scene, selects the physics time step,
and decides how often to run the policy. You can also attach a viewer. Importing this module does
not load an inference runtime or require Kit.

Each controller operates on one articulation with float32 values and implicit physics drives.
``BatchedArticulationPolicyAdapter`` batches physics I/O for articulations that share a joint layout;
each controller still runs inference separately. Warp-NN (default), ONNX Runtime,
and TorchScript run on CPU or CUDA. CUDA control uses a same-device PhysX
DirectGPU articulation with position targets.
The application supplies matching training artifacts and physics settings.
Unsupported model layouts, action types, and actuator classes fail during preparation.
The library contains no robot assets or example setup code.

.. literalinclude:: snippets/deploy_policy.py
   :language: python
   :start-after: # [start-deploy]
   :end-before: # [end-deploy]
   :dedent: 4

``live_robot`` above is a Client ``Articulation`` over an initialized physics
context; ``command`` is a prepared CPU ``RobotState``. See the deployment guide
for asset preparation, scheduling, and validation boundaries.

.. toctree::
   :maxdepth: 2

   architecture
   api_python
   deployment
