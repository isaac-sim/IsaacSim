.. SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
.. SPDX-License-Identifier: Apache-2.0

.. _isaacsim-application-host:

Application host
================

Use the Python host to run a simulation and serve it over HTTP. The host manages client sessions
and sends viewport frames to clients. Clients can control the simulation, read data, and edit the
scene. Start with :ref:`the host guide <isaacsim-application-host-guide>`.

.. toctree::
   :maxdepth: 1

   guide
   api_python

.. _isaacsim-application-host-ownership:

Host ownership
--------------

``ApplicationHost`` owns HTTP serving, session authorization, and lease cleanup. It creates its own
viewport manager, or borrows one that you pass, and does not own a simulation. ``AppHost`` extends
it with scene loading, simulation orchestration, data reads, and editing. The attached ``Viewer``
uses an ``ApplicationHost`` with its own manager for simulations that the caller steps. When a host
stops, it releases its own sessions and stops the manager only if it created it. You cannot restart
a host after it stops.

For contributor test selection and prerequisites, see :ref:`isaacsim-libraries-development-testing`.
