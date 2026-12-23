..
   SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
   SPDX-License-Identifier: Apache-2.0

   Licensed under the Apache License, Version 2.0 (the "License");
   you may not use this file except in compliance with the License.
   You may obtain a copy of the License at

   http://www.apache.org/licenses/LICENSE-2.0

   Unless required by applicable law or agreed to in writing, software
   distributed under the License is distributed on an "AS IS" BASIS,
   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
   See the License for the specific language governing permissions and
   limitations under the License.

.. _isaacsim-sensors-outputs-api-cpp:

=========
C++ guide
=========

.. isaacsim-libraries-api-guide-start

Find the CMake package ``isaacsim_sensors_outputs``, link ``isaacsim::sensors-outputs``, and
include ``isaacsim/sensors/outputs/OutputFrames.hpp``. The public C++ namespace is
``isaacsim::sensors::outputs``. The header documents each type. This page shows how to read frames.

``readOutputFrames`` reads the current frame of each RenderVar from any ``IData``, such as a context
over the simulated stage or a ``SimulationView``, and returns a ``Result<OutputFrames>``. The read
fails for a repeated field or RenderVar, when the data's reads fail, or when the data answers other
rows or columns than requested (``StatusCode::eInternalError``). A RenderVar whose
attributes break the output attribute contract reads as a frame of status
``OutputFrameStatus::eMalformed``, with the reason in ``OutputFrame::error``. Check each frame's
``valid()`` before you use its fields. ``OutputFrame::field()`` returns the values of a field in
their logical shape, or null when the field is not present; its default, ``g_kSimpleField``, is the
field of a simple output.

.. code-block:: cpp

    #include <isaacsim/sensors/outputs/OutputFrames.hpp>

    #include <cstdint>
    #include <iostream>

    namespace interfaces = isaacsim::common::interfaces;
    namespace outputs = isaacsim::sensors::outputs;

    // The RenderVars of two simple outputs of one IMU, read from the same state.
    auto read = outputs::readOutputFrames(
        view, interfaces::Query(std::vector<std::string>{ "/World/Imu/RenderProduct/SpecificForce",
                                                          "/World/Imu/RenderProduct/AngularVelocity" }));
    if (read) // Otherwise read.getError() says why the read failed.
    {
        for (const outputs::OutputFrame& frame : read.getValue().frames)
        {
            if (!frame.valid())
            {
                continue;
            }
            // field() is null when the frame does not hold the field.
            if (const isaacsim::common::array::Array* values = frame.field())
            {
                std::cout << frame.path << ": " << values->size() << " values\n"; // shape [3]
            }
        }
    }

To read RenderVars with different fields together, such as a simple output and a lidar's
``PointCloud``, pass one ``OutputSelection`` per RenderVar:

.. code-block:: cpp

    auto selected = outputs::readOutputFrames(
        view, { outputs::OutputSelection{ "/World/Imu/RenderProduct/SpecificForce" },
                outputs::OutputSelection{ "/World/Lidar/RenderProduct/PointCloud", { "Coordinates", "Counts" } } });
    if (selected && selected.getValue().frames[1].valid())
    {
        // field() is null when the frame does not hold the field.
        if (const isaacsim::common::array::Array* counts = selected.getValue().frames[1].field("Counts"))
        {
            std::cout << "points delivered: " << counts->flatten().get<std::vector<std::int64_t>>()[0] << "\n";
        }
    }

Each ``OutputField`` of a frame reports its ``OutputFieldStatus``, and :ref:`isaacsim-sensors-outputs`
describes every status and how a reader slices the outputs it reads.
