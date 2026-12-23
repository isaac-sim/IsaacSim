..
   SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
   SPDX-License-Identifier: Apache-2.0

.. _isaacsim-common-ovstage:

=======================
Native stage contracts
=======================

``isaacsim.common.ovstage`` defines the C++ contracts shared by native OVStage participants,
simulation hosts and transform consumers. Use it to declare what a participant reads and writes,
and to interpret optional transform journals without depending on an engine implementation.
It provides no Python package and does not own a stage.

.. toctree::
   :maxdepth: 1

   api_cpp
