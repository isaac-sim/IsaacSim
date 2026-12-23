// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "isaacsim/sensors/physics/sensor/joint_state/JointStateSensor.hpp"

#include "../EngineRead.hpp"
#include "../Validation.hpp"
#include "isaacsim/sensors/interfaces/Sensor.hpp"
#include "isaacsim/sensors/models/joint_state/JointStateSample.hpp"

#include <isaacsim/client/prims/physics/Articulation.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/logging/Logging.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>

#include <cstddef>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace sensors
{
namespace physics
{
namespace sensor
{

using interfaces::Sample;
using interfaces::Sensor;
using interfaces::SensorSpec;

using common::array::Array;

namespace
{

const common::logging::Logger g_kLogger("isaacsim.sensors.physics.sensor");

common::array::Array readAppliedEfforts(client::prims::physics::Articulation& articulation, std::size_t dofCount)
{
    return details::readRow(articulation.getDofProjectedJointForces(), dofCount, "DOF projected joint forces");
}

// Reads the joint state, with the efforts only if @p withEfforts is true.
models::JointStateSample readJointState(client::prims::physics::Articulation& articulation,
                                        std::size_t dofCount,
                                        bool withEfforts)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.sensors.physics.sensor");
    ISAACSIM_PROFILE_REGION(
        s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "JointStateSensor.readJointState");

    // Array has no default constructor, so build the state in one aggregate initialization.
    models::JointStateSample state{ details::readRow(articulation.getDofPositions(), dofCount, "DOF positions"),
                                    details::readRow(articulation.getDofVelocities(), dofCount, "DOF velocities"),
                                    std::nullopt };
    if (withEfforts)
    {
        state.efforts = readAppliedEfforts(articulation, dofCount);
    }
    return state;
}

// A state without efforts gives a sample without Efforts, which the provider publishes as an invalid output.
Sample makeSample(const models::JointStateSample& state)
{
    Sample sample{ { { g_kJointStatePositionsName, state.positions },
                     { g_kJointStateVelocitiesName, state.velocities } } };
    if (state.efforts)
    {
        sample.tensors.push_back({ g_kJointStateEffortsName, *state.efforts });
    }
    return sample;
}

// Whether the context serves the projected joint forces of the articulation. If it does not, logs that the sensor on
// @p sensorPath reports no Efforts, and how to get them. A read that fails for any other reason throws.
bool servesAppliedEfforts(client::prims::physics::Articulation& articulation,
                          std::size_t dofCount,
                          const std::string& sensorPath,
                          const std::string& articulationPath)
{
    try
    {
        (void)readAppliedEfforts(articulation, dofCount);
        return true;
    }
    catch (const common::interfaces::StatusError& error)
    {
        if (!details::isUnserved(error.getStatus()))
        {
            throw;
        }
        ISAACSIM_LOG_WARNING(g_kLogger,
                             "the joint state sensor {} reports no Efforts, because the context does not report the "
                             "projected joint forces of the articulation {} ({}); ovphysx does, and Newton only with "
                             "NewtonConfig.solver_outputs.link_incoming_joint_force set to True",
                             sensorPath, articulationPath, error.what());
        return false;
    }
}

// Reports the joint state of one articulation.
class JointStateSensor final : public Sensor
{
public:
    JointStateSensor(std::shared_ptr<client::prims::physics::Articulation> articulation,
                     std::size_t dofCount,
                     bool reportsEfforts)
        : m_articulation(std::move(articulation)), m_dofCount(dofCount), m_reportsEfforts(reportsEfforts)
    {
    }

    std::optional<Sample> compute(common::interfaces::Duration /*elapsed*/) override
    {
        const models::JointStateSample state = readJointState(*m_articulation, m_dofCount, m_reportsEfforts);
        if (!state.isUsable(m_dofCount))
        {
            throw std::runtime_error("the engine returned a non-finite joint state");
        }
        return makeSample(state);
    }

    bool needsEveryStep() const noexcept override
    {
        // The whole sample comes from the engine's latest state and the sensor keeps no history, so a step that is not
        // due needs no read.
        return false;
    }

    void reset() noexcept override
    {
    }

    Sample invalidSample() const override
    {
        const Array zeros(std::vector<double>(m_dofCount, 0.0));
        return makeSample(models::JointStateSample{ zeros, zeros, zeros });
    }

private:
    std::shared_ptr<client::prims::physics::Articulation> m_articulation;
    std::size_t m_dofCount;
    bool m_reportsEfforts; ///< False if the context does not serve the projected joint forces.
};

} // namespace

JointState::JointState(std::string schema) : m_schema(std::move(schema))
{
    details::requireSchema(m_schema, "a joint state model");
}

const std::string& JointState::schema() const
{
    return m_schema;
}

std::unique_ptr<Sensor> JointState::create(const std::shared_ptr<common::interfaces::IContext>& context,
                                           const SensorSpec& spec) const
{
    details::requireSourceCount(spec.sources, 1, "a joint state product");
    if (!context)
    {
        throw std::invalid_argument("an articulation needs a simulation data context");
    }
    // A path that cannot name a sensor on an articulation (no such prim, or no parent) is the descriptor's fault, and
    // is reported as such.
    const std::string articulationPath = details::getParentPrimPath(context, spec.sources.front(), "articulation");
    auto articulation = std::make_shared<client::prims::physics::Articulation>(context, articulationPath);
    const auto dofCount = static_cast<std::size_t>(articulation->numDofs());
    if (dofCount == 0)
    {
        throw std::runtime_error("'" + articulationPath + "' has no degrees of freedom to report");
    }
    // Fail now, with the reason, rather than at the first step, if the engine does not simulate the articulation.
    (void)readJointState(*articulation, dofCount, false);
    const bool reportsEfforts = servesAppliedEfforts(*articulation, dofCount, spec.sources.front(), articulationPath);
    return std::make_unique<JointStateSensor>(std::move(articulation), dofCount, reportsEfforts);
}

} // namespace sensor
} // namespace physics
} // namespace sensors
} // namespace isaacsim
