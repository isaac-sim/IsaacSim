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

#pragma once

#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/sensors/interfaces/Sensor.hpp>

#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace sensors
{
namespace integration
{
namespace testing
{
using isaacsim::sensors::interfaces::Sample;
using isaacsim::sensors::interfaces::SampleTensor;
using isaacsim::sensors::interfaces::Sensor;
using isaacsim::sensors::interfaces::SensorModel;
using isaacsim::sensors::interfaces::SensorSpec;

/**
 * @brief A sensor that wraps another sensor and keeps history, for tests.
 * @details The first compute() after construction or reset() returns no sample, as a sensor that differentiates does.
 * The inner sensor still computes on that step. Later calls return the sample of the inner sensor.
 */
class WarmupSensor final : public Sensor
{
public:
    explicit WarmupSensor(std::unique_ptr<Sensor> inner) : m_inner(std::move(inner))
    {
    }

    std::optional<Sample> compute(common::interfaces::Duration elapsed) override
    {
        std::optional<Sample> sample = m_inner->compute(elapsed);
        if (!std::exchange(m_warm, true))
        {
            return std::nullopt;
        }
        return sample;
    }

    void reset() noexcept override
    {
        m_inner->reset();
        m_warm = false;
    }

    Sample invalidSample() const override
    {
        return m_inner->invalidSample();
    }

private:
    std::unique_ptr<Sensor> m_inner;
    bool m_warm = false;
};

/** @brief Creates WarmupSensor objects that wrap the sensors of another model. It uses the schema of that model. */
class WarmupModel final : public SensorModel
{
public:
    explicit WarmupModel(std::shared_ptr<const SensorModel> inner) : m_inner(std::move(inner))
    {
    }

    const std::string& schema() const override
    {
        return m_inner->schema();
    }

    std::unique_ptr<Sensor> create(const std::shared_ptr<common::interfaces::IContext>& context,
                                   const SensorSpec& spec) const override
    {
        return std::make_unique<WarmupSensor>(m_inner->create(context, spec));
    }

private:
    std::shared_ptr<const SensorModel> m_inner;
};

} // namespace testing
} // namespace integration
} // namespace sensors
} // namespace isaacsim
