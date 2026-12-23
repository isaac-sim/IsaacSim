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

/**
 * @file
 * @brief Test-only helpers shared by the sensor participant tests: a two-IMU scene imported into OVStage, its world
 * state, and reads of the output attributes the participant writes. Not installed or packaged.
 */

#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/sensors/outputs/details/OutputAttributes.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>

#include <IsaacSimTest.hpp>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace sensors
{
namespace integration
{
namespace testing
{

/** The participant's period in the tests, in seconds. */
inline constexpr double g_kDt = 1.0 / 60.0;
/** g_kDt in nanoseconds. */
inline const int64_t g_kDtNs = std::llround(g_kDt * 1e9);

/** A failed Result carrying ``message``. */
inline isaacsim::common::interfaces::Unexpected failure(std::string message)
{
    namespace interfaces = isaacsim::common::interfaces;
    return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eInternalError, std::move(message) });
}

/**
 * Two IMU prims, /World/A/Imu and /World/B/Imu, each with a RenderProduct that selects its three outputs and names the
 * provider "physics", on a stage that follows the simulation stage convention, so that a simulation can run on it.
 */
inline const char* const g_kScene = ISAACSIM_TEST_STAGE_HEADER R"usda(
def Xform "World"
{
    def Xform "A"
    {
        def Camera "Imu"
        {
        }
    }

    def Xform "B"
    {
        def Camera "Imu"
        {
        }
    }
}

def Scope "Render"
{
    def RenderProduct "AImu"
    {
        rel camera = </World/A/Imu>
        uniform token isaac:sensor:provider = "physics"
        rel orderedVars = [</Render/AImu/SpecificForce>, </Render/AImu/AngularVelocity>, </Render/AImu/Orientation>]
        def RenderVar "SpecificForce"
        {
            string sourceName = "SpecificForce"
        }
        def RenderVar "AngularVelocity"
        {
            string sourceName = "AngularVelocity"
        }
        def RenderVar "Orientation"
        {
            string sourceName = "Orientation"
        }
    }

    def RenderProduct "BImu"
    {
        rel camera = </World/B/Imu>
        uniform token isaac:sensor:provider = "physics"
        rel orderedVars = [</Render/BImu/SpecificForce>, </Render/BImu/AngularVelocity>, </Render/BImu/Orientation>]
        def RenderVar "SpecificForce"
        {
            string sourceName = "SpecificForce"
        }
        def RenderVar "AngularVelocity"
        {
            string sourceName = "AngularVelocity"
        }
        def RenderVar "Orientation"
        {
            string sourceName = "Orientation"
        }
    }
}
)usda";

/** The IMU prims of g_kScene. */
inline const std::vector<std::string> g_kImus{ "/World/A/Imu", "/World/B/Imu" };
/** The RenderProducts of g_kScene, in the order of g_kImus. */
inline const std::vector<std::string> g_kProductPaths{ "/Render/AImu", "/Render/BImu" };

/** The RenderVar of ``product`` named ``source``, as the scene authors them. */
inline std::string varOf(const std::string& product, const std::string& source)
{
    return product + "/" + source;
}

/** ``attribute`` of the prim at ``path`` in ``state`` at ``ordinal``, as float64 values. */
inline isaacsim::common::interfaces::Result<std::vector<double>> readNumbers(isaacsim::usd::ovstage::WorldState& state,
                                                                             const std::string& path,
                                                                             const std::string& attribute,
                                                                             uint64_t ordinal)
{
    namespace interfaces = isaacsim::common::interfaces;
    auto values = state.read(interfaces::Query(std::vector<std::string>{ path }), attribute, ordinal);
    if (!values)
    {
        return interfaces::Unexpected(values.getError());
    }
    const auto* numbers = std::get_if<isaacsim::common::array::Array>(&values.getValue().getStorage());
    if (!numbers || values.getValue().getBatchSize() != 1)
    {
        return failure(attribute + " on " + path + " is not one numeric value");
    }
    return numbers->flatten().get<std::vector<double>>();
}

/** One RenderVar's current frame of a simple output: its identity and, when valid, its time and value. */
struct FrameRead
{
    bool ok = false; ///< sensor:frame:valid.
    uint64_t frameId = 0; ///< sensor:frame:frameId.
    int64_t time = 0; ///< sensor:frame:frameEndTime in nanoseconds; meaningful only when ok.
    std::vector<double> values; ///< The value of a frame that is ok.
};

/** One RenderVar's current frame, read from the output attributes as a consumer reads it. */
struct OutputRead
{
    bool valid = false; ///< sensor:frame:valid.
    uint64_t frameId = 0; ///< sensor:frame:frameId.
    int64_t endTime = 0; ///< sensor:frame:frameEndTime in nanoseconds; meaningful only when valid.
    std::optional<std::vector<double>> values; ///< The field's value; no value when the attribute is absent.
    std::optional<std::vector<double>> shape; ///< The field's shape; no value when the attribute is absent.
};

/** The IMU schema on each IMU prim of g_kScene, as (prim path, applied schema). */
inline std::vector<std::pair<std::string, std::string>> imuSchemas()
{
    std::vector<std::pair<std::string, std::string>> schemas;
    for (const std::string& imu : g_kImus)
    {
        schemas.emplace_back(imu, "IsaacImuSensorAPI");
    }
    return schemas;
}

/** An imported stage and its world state, closed on destruction even when a check fails. */
class Stage
{
public:
    /** The IMU scene, or ``scene`` with ``schemas`` (prim path, applied schema) applied to its prims. */
    explicit Stage(const char* scene = g_kScene,
                   const std::vector<std::pair<std::string, std::string>>& schemas = imuSchemas())
    {
        m_id = isaacsim::usd::ovstage::importStageFromString(scene);
        REQUIRE(m_id >= 0);
        for (const auto& [prim, schema] : schemas)
        {
            REQUIRE(isaacsim::usd::ovstage::applyApi(m_id, prim, schema));
        }
        auto created = isaacsim::usd::ovstage::WorldState::create(m_id);
        REQUIRE(created.hasValue());
        state = std::move(created.getValue());
        auto floor = state->getWriteFloor();
        REQUIRE(floor.hasValue());
        initialFloor = floor.getValue();
    }

    ~Stage()
    {
        state.reset();
        if (m_id >= 0)
        {
            isaacsim::usd::ovstage::closeStage(m_id);
        }
    }

    Stage(const Stage&) = delete;
    Stage& operator=(const Stage&) = delete;

    /** An initialization of a participant on this stage, reactive when ``reactive`` is true. */
    isaacsim::common::ovstage::NativeInitialization initialization(bool reactive = false) const
    {
        isaacsim::common::ovstage::NativeInitialization result;
        result.stage = { isaacsim::usd::ovstage::getStagePtr(m_id), m_id };
        const auto floor = state->getWriteFloor();
        REQUIRE(floor.hasValue());
        result.inputOrdinal = floor.getValue();
        result.outputOrdinal = result.inputOrdinal + 1;
        result.reactive = reactive;
        return result;
    }

    /** The stage's id, to simulate it. */
    int64_t id() const noexcept
    {
        return m_id;
    }

    void seal(uint64_t ordinal)
    {
        REQUIRE(state->advanceWriteFloor(ordinal).hasValue());
    }

    /** The current frame of the simple output ``source`` on ``product``'s RenderVar of that name, at ``ordinal``. */
    FrameRead frame(const std::string& product, const std::string& source, uint64_t ordinal)
    {
        const OutputRead current = output(varOf(product, source), source, "", ordinal);
        FrameRead result;
        result.ok = current.valid;
        result.frameId = current.frameId;
        if (current.valid)
        {
            result.time = current.endTime;
            REQUIRE(current.values);
            result.values = *current.values;
        }
        return result;
    }

    /**
     * The current frame of the RenderVar at ``path``, whose AOV ``source`` has the field ``field`` (empty for a simple
     * output), at ``ordinal``.
     */
    OutputRead output(const std::string& path, const std::string& source, const std::string& field, uint64_t ordinal)
    {
        OutputRead result;
        result.valid = read(path, outputs::details::g_kFrameValidAttribute, ordinal).at(0) != 0.0;
        result.frameId = static_cast<uint64_t>(read(path, outputs::details::g_kFrameIdAttribute, ordinal).at(0));
        if (result.valid)
        {
            result.endTime = static_cast<int64_t>(read(path, outputs::details::g_kFrameEndTimeAttribute, ordinal).at(0));
        }
        auto values = readNumbers(
            *state, path, outputs::details::outputAttribute(source, field, outputs::details::g_kValueSuffix), ordinal);
        if (values)
        {
            result.values = values.getValue();
        }
        auto shape = readNumbers(
            *state, path, outputs::details::outputAttribute(source, field, outputs::details::g_kShapeSuffix), ordinal);
        if (shape)
        {
            result.shape = shape.getValue();
        }
        return result;
    }

    /** ``attribute`` of ``prim`` at ``ordinal``, which must be readable as numbers. */
    std::vector<double> read(const std::string& prim, const char* attribute, uint64_t ordinal)
    {
        auto values = readNumbers(*state, prim, attribute, ordinal);
        REQUIRE(values.hasValue());
        return values.getValue();
    }

    std::unique_ptr<isaacsim::usd::ovstage::WorldState> state; ///< The stage's world state.
    uint64_t initialFloor = 0; ///< The write floor when the stage was imported.

private:
    int64_t m_id = -1;
};

/** An activation from ``input`` to ``output`` at ``timeNs``, ``elapsedNs`` after the previous one, in ``epoch``. */
inline isaacsim::common::ovstage::NativeActivation activation(
    uint64_t input, uint64_t output, int64_t timeNs, int64_t elapsedNs, uint64_t epoch = 0)
{
    isaacsim::common::ovstage::NativeActivation result;
    result.epoch = epoch;
    result.inputOrdinal = input;
    result.outputOrdinal = output;
    result.time = timeNs;
    result.elapsed = std::chrono::nanoseconds(elapsedNs);
    return result;
}

} // namespace testing
} // namespace integration
} // namespace sensors
} // namespace isaacsim
