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

.. _isaacsim-viewports-authoring-api-cpp:

=========
C++ guide
=========

.. isaacsim-libraries-api-guide-start

All declarations are in the ``isaacsim::viewports::authoring`` namespace. The native controllers
run without a Python interpreter. Leases run on a monotonic clock in seconds: the constructors
take an optional ``std::function<double()>`` clock and default to ``std::chrono::steady_clock``.

.. code-block:: cpp

    #include <isaacsim/viewports/authoring/Inspection.hpp>
    #include <isaacsim/viewports/authoring/Manipulation.hpp>

    namespace va = isaacsim::viewports::authoring;

.. _isaacsim-viewports-authoring-api-cpp-manipulation:

Move objects during simulation
==============================

Implement ``PoseBackend`` for your scene. The controller calls it only from the participant
worker that calls ``apply`` and ``tick``. ``capture`` returns the starting ``Pose`` and any state
that ``restore`` needs to cancel the gesture. ``release`` frees per-object caches when a hold ends,
expires, or captures an invalid pose; it must not access the simulation. ``end`` and ``cancel``
call ``release`` right after their final ``hold`` or ``restore`` and before ``tick`` calls
``flush``, so ``release`` must keep the writes that are still pending:

.. code-block:: cpp

    class Bodies final : public va::PoseBackend
    {
    public:
        va::CapturedPose capture(const std::string& path) override { return { readPose(path), nullptr }; }
        void hold(const std::string& path, const va::Pose& pose, const va::Activation&) override
        {
            m_pending.insert_or_assign(path, std::make_pair(handle(path), pose)); // The last pose of each object wins.
        }
        void restore(const std::string& path, const va::CapturedPose& captured, const va::Activation&) override
        {
            m_pending.insert_or_assign(path, std::make_pair(handle(path), captured.pose));
        }
        void flush(const va::Activation&) override
        {
            writePoses(m_pending); // One write per object per activation.
            m_pending.clear();
        }
        // Drops only the cached handle; a pending write of the object still reaches flush.
        void release(const std::string& path) noexcept override { m_handles.erase(path); }

    private:
        BodyHandle handle(const std::string& path) // Looks up the body once and caches it in m_handles.
        {
            auto [cached, inserted] = m_handles.try_emplace(path);
            if (inserted)
            {
                cached->second = findBody(path);
            }
            return cached->second;
        }
        std::map<std::string, BodyHandle> m_handles;
        std::map<std::string, std::pair<BodyHandle, va::Pose>> m_pending;
    };

``LiveManipulation`` applies ordered ``GestureCommand`` values with the actions ``begin``,
``update``, ``heartbeat``, ``end``, and ``cancel``. Each command renews a lease, 3 seconds by
default. An ``Activation`` identifies the participant activation by its ``time``; ``tick`` holds
each pose at most once per activation and then flushes the backend:

.. code-block:: cpp

    va::LiveManipulation live(std::make_shared<Bodies>());
    const va::Activation activation{ simulationTimeNs, &view };
    live.apply("session-1", { "begin", "/World/Cube", "drag-1", 0, std::nullopt }, activation);
    live.apply("session-1", { "update", "/World/Cube", "drag-1", 1, va::Pose{ { 1, 0, 0 }, { 0, 0, 0, 1 } } },
               activation);
    live.tick(activation);

``apply`` throws ``std::invalid_argument`` for a malformed command, a gesture identifier that the
owner already used, an object that another gesture holds, an expired lease, a sequence that does
not increase, or a pose that ``validatePose`` rejects. A rejected command does not renew the
lease. Exceptions from the backend propagate; a failed ``hold`` or ``restore`` releases the
object. ``releaseExpired`` releases expired leases without holding or flushing, for a paused
simulation.

.. _isaacsim-viewports-authoring-api-cpp-inspection:

Publish property snapshots
==========================

``PropertyInspection`` is thread-safe. Clients renew their demand with ``request``, and the
participant that samples the scene calls ``collect`` and ``publish``:

.. code-block:: cpp

    va::PropertyInspection inspection;
    const auto result = inspection.request("inspector-1", { "/World/Cube" }, { "size" });
    if (result.wake)
    {
        // Activate a paused participant so it samples the new selection.
    }
    for (const auto& demand : inspection.collect())
    {
        inspection.publish(demand, { { "state", "ready" }, { "values", sample(demand) } });
    }

Snapshots are immutable ``manager::Metadata`` values shared between inspectors. ``publish`` skips
inspectors whose selection changed after ``collect``. Demand expires 2 seconds after its last
renewal. ``request`` throws ``std::invalid_argument`` for more than 32 inspectors, 32 objects, or
256 attribute names, for an empty or too long identifier, or for a clock time that is not finite.
