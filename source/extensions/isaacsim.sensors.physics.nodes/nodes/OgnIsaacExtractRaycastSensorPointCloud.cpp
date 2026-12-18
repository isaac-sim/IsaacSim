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

// clang-format off
#include <pch/UsdPCH.hpp>
// clang-format on

#include <isaacsim/core/includes/BaseResetNode.hpp>
#include <isaacsim/sensors/experimental/physics/IRaycastSensor.hpp>
#include <omni/fabric/FabricUSD.h>

#include <OgnIsaacExtractRaycastSensorPointCloudDatabase.h>
#include <algorithm>
#include <atomic>
#include <limits>
#include <vector>

namespace isaacsim
{
namespace sensors
{
namespace physics
{
namespace nodes
{

using experimental::physics::IRaycastSensor;

/** @brief Expose a meter-scaled, organized XYZ snapshot of a physics raycast sensor. */
class OgnIsaacExtractRaycastSensorPointCloud : public isaacsim::core::includes::BaseResetNode
{
public:
    /**
     * @brief Extract the latest reading into node-owned host storage.
     * @param db Node inputs, outputs, and per-instance state.
     * @return True when inputs are valid, including when the sensor has no reading yet.
     */
    static bool compute(OgnIsaacExtractRaycastSensorPointCloudDatabase& db)
    {
        auto& state = db.perInstanceState<OgnIsaacExtractRaycastSensorPointCloud>();
        _clearOutputs(db);

        if (!state.m_raycastInterface)
        {
            state.m_raycastInterface = carb::getCachedInterface<IRaycastSensor>();
            if (!state.m_raycastInterface)
            {
                db.logError("Failed to acquire IRaycastSensor interface");
                return false;
            }
        }

        const auto& sensorPrim = db.inputs.raycastSensorPrim();
        if (sensorPrim.size() != 1)
        {
            db.logError("Invalid physics raycast sensor prim: exactly one target is required");
            return false;
        }

        const auto& context = db.abi_context();
        const long stageId = context.iContext->getStageId(context);
        const auto stage = pxr::UsdUtilsStageCache::Get().Find(pxr::UsdStageCache::Id::FromLongInt(stageId));
        const auto primPath = omni::fabric::toSdfPath(sensorPrim[0]);
        const auto prim = stage ? stage->GetPrimAtPath(primPath) : pxr::UsdPrim();
        if (!prim || prim.GetTypeName() != pxr::TfToken("IsaacRaycastSensor"))
        {
            db.logError("Invalid physics raycast sensor prim");
            return false;
        }

        const auto path = primPath.GetString();
        // The backend discovers sensors on play and owns their lifetime. This node only consumes readings.
        const auto reading = state.m_raycastInterface->getSensorReading(path.c_str());
        if (!reading.isValid || !reading.hitPositions)
        {
            return true;
        }

        const uint32_t height = db.inputs.height();
        uint32_t width = db.inputs.width();
        if (height == 0 || (width == 0 && reading.rayCount % height != 0))
        {
            db.logError("Point cloud height must be positive and divide numRays when width is inferred");
            return false;
        }
        if (width == 0)
        {
            width = reading.rayCount / height;
        }
        if (static_cast<uint64_t>(height) * width != reading.rayCount)
        {
            db.logError("Point cloud height * width must equal the sensor's numRays");
            return false;
        }
        const uint64_t bufferSize = static_cast<uint64_t>(reading.rayCount) * 3 * sizeof(float);
        if (bufferSize > std::numeric_limits<uint32_t>::max())
        {
            db.logError("Raycast point cloud exceeds the supported buffer size");
            return false;
        }

        // Refresh stage units on the first valid reading after stop/play.
        if (state.m_firstFrame.exchange(false))
        {
            state.m_metersPerUnit = pxr::UsdGeomGetStageMetersPerUnit(stage);
        }
        const double metersPerUnit = state.m_metersPerUnit;
        state.m_points.resize(static_cast<size_t>(reading.rayCount) * 3);
        std::transform(reading.hitPositions, reading.hitPositions + state.m_points.size(), state.m_points.begin(),
                       [metersPerUnit](float value) { return static_cast<float>(value * metersPerUnit); });

        db.outputs.dataPtr() = reinterpret_cast<uint64_t>(state.m_points.data());
        db.outputs.bufferSize() = static_cast<uint32_t>(bufferSize);
        db.outputs.height() = height;
        db.outputs.width() = width;
        db.outputs.sensorTime() = reading.time;
        db.outputs.execOut() = kExecutionAttributeStateEnabled;
        return true;
    }

    /** @brief Refresh the cached stage units on the next valid reading after simulation stops. */
    void reset() override
    {
        m_firstFrame = true;
    }

private:
    static void _clearOutputs(OgnIsaacExtractRaycastSensorPointCloudDatabase& db)
    {
        db.outputs.execOut() = kExecutionAttributeStateDisabled;
        db.outputs.dataPtr() = 0;
        db.outputs.bufferSize() = 0;
        db.outputs.cudaDeviceIndex() = -1;
        db.outputs.height() = 1;
        db.outputs.width() = 0;
        db.outputs.isDense() = false;
        db.outputs.sensorTime() = 0.0;
    }

    IRaycastSensor* m_raycastInterface = nullptr;
    std::vector<float> m_points;
    std::atomic<bool> m_firstFrame{ true };
    double m_metersPerUnit = 1.0;
};

REGISTER_OGN_NODE()

} // namespace nodes
} // namespace physics
} // namespace sensors
} // namespace isaacsim
