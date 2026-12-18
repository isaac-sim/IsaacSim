// SPDX-FileCopyrightText: Copyright (c) 2021-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

#include "isaacsim/core/includes/UsdUtilities.hpp"

#include <carb/Framework.h>
#include <carb/logging/Log.h>

#include <isaacsim/core/includes/Buffer.hpp>
#include <isaacsim/core/includes/PhysicsEngine.hpp>
#include <isaacsim/core/simulation_manager/ISimulationManager.hpp>
#include <isaacsim/ros2/core/Ros2Node.hpp>
#include <omni/fabric/FabricUSD.h>
#include <omni/physics/tensors/IArticulationView.h>
#include <omni/physics/tensors/ISimulationView.h>
#include <omni/physics/tensors/TensorApi.h>

#include <OgnROS2PublishJointStateDatabase.h>
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

using namespace isaacsim::ros2::core;

class OgnROS2PublishJointState : public Ros2Node
{
public:
    static void initInstance(NodeObj const& nodeObj, GraphInstanceID instanceId)
    {
        auto& state = OgnROS2PublishJointStateDatabase::sPerInstanceState<OgnROS2PublishJointState>(nodeObj, instanceId);
        state.m_tensorInterface = carb::getCachedInterface<omni::physics::tensors::TensorApi>();
        if (!state.m_tensorInterface)
        {
            CARB_LOG_ERROR("Failed to acquire Tensor Api interface\n");
            return;
        }
    }

    static bool compute(OgnROS2PublishJointStateDatabase& db)
    {
        const GraphContextObj& context = db.abi_context();
        auto& state = db.perInstanceState<OgnROS2PublishJointState>();
        const auto& nodeObj = db.abi_node();

        if (!state.isInitialized())
        {
            long stageId = context.iContext->getStageId(context);
            auto stage = pxr::UsdUtilsStageCache::Get().Find(pxr::UsdStageCache::Id::FromLongInt(stageId));
            if (!stage)
            {
                db.logError("Could not find USD stage %ld", stageId);
                return false;
            }
            if (!state.initializeNodeHandle(
                    std::string(nodeObj.iNode->getPrimPath(nodeObj)),
                    collectNamespace(db.inputs.nodeNamespace(),
                                     stage->GetPrimAtPath(pxr::SdfPath(nodeObj.iNode->getPrimPath(nodeObj)))),
                    db.inputs.context()))
            {
                db.logError("Unable to create ROS2 node, please check that namespace is valid");
                return false;
            }
        }

        const bool hasSensorInputs = useSensorInputs(db);
        const auto& prim = db.inputs.targetPrim();
        const bool hasTargetPrim = !prim.empty();

        if (hasSensorInputs)
        {
            std::vector<std::string> jointNames;
            std::vector<double> positions, velocities, efforts;
            std::vector<uint8_t> dofTypes;
            double stageMetersPerUnit = 0.0;
            if (!validateAndGatherSensorInputs(
                    db, jointNames, positions, velocities, efforts, dofTypes, stageMetersPerUnit))
            {
                return false;
            }
            if (!state.m_publisher && !createPublisherForSensorPath(db, state))
            {
                return false;
            }
            return publishFromSensorInputs(
                db, state, jointNames, positions, velocities, efforts, dofTypes, stageMetersPerUnit);
        }

        if (hasTargetPrim)
        {
            if (!state.m_deprecationWarningLogged)
            {
                CARB_LOG_WARN(
                    "[ROS2 Publish Joint State] Reading from targetPrim is deprecated. Connect an Isaac Read Joint "
                    "State node and use its outputs instead.");
                state.m_deprecationWarningLogged = true;
            }
            if (!state.m_publisher && !createPublisherForLegacyPath(db, state, context))
            {
                return false;
            }
            return state.publishJointStates(db);
        }

        db.logError("Specify targetPrim or connect Isaac Read Joint State node outputs (jointNames, positions, etc.).");
        return false;
    }

    static bool useSensorInputs(OgnROS2PublishJointStateDatabase& db)
    {
        const size_t nNames = db.inputs.jointNames().size();
        const size_t nPos = db.inputs.jointPositions().size();
        const size_t nVel = db.inputs.jointVelocities().size();
        const size_t nEff = db.inputs.jointEfforts().size();
        const size_t nTypes = db.inputs.jointDofTypes().size();
        return (nNames > 0 || nPos > 0 || nVel > 0 || nEff > 0 || nTypes > 0);
    }

    static bool validateAndGatherSensorInputs(OgnROS2PublishJointStateDatabase& db,
                                              std::vector<std::string>& jointNames,
                                              std::vector<double>& positions,
                                              std::vector<double>& velocities,
                                              std::vector<double>& efforts,
                                              std::vector<uint8_t>& dofTypes,
                                              double& stageMetersPerUnit)
    {
        const size_t n = db.inputs.jointNames().size();
        if (n == 0)
        {
            db.logError(
                "Joint state from sensor: jointNames is empty. Connect all required outputs from Isaac Read Joint State.");
            return false;
        }
        if (db.inputs.jointPositions().size() != n || db.inputs.jointVelocities().size() != n ||
            db.inputs.jointEfforts().size() != n || db.inputs.jointDofTypes().size() != n)
        {
            db.logError(
                "Joint state from sensor: jointNames, jointPositions, jointVelocities, jointEfforts, and jointDofTypes "
                "must have the same length.");
            return false;
        }
        stageMetersPerUnit = static_cast<double>(db.inputs.stageMetersPerUnit());
        if (stageMetersPerUnit <= 0.0 || !std::isfinite(stageMetersPerUnit))
        {
            db.logError("Joint state from sensor: stageMetersPerUnit must be a positive finite value.");
            return false;
        }
        jointNames.resize(n);
        positions.resize(n);
        velocities.resize(n);
        efforts.resize(n);
        dofTypes.resize(n);
        for (size_t i = 0; i < n; i++)
        {
            jointNames[i] = db.tokenToString(db.inputs.jointNames()[i]);
            positions[i] = db.inputs.jointPositions()[i];
            velocities[i] = db.inputs.jointVelocities()[i];
            efforts[i] = db.inputs.jointEfforts()[i];
            dofTypes[i] = db.inputs.jointDofTypes()[i];
        }
        return true;
    }

    static bool createPublisherForSensorPath(OgnROS2PublishJointStateDatabase& db, OgnROS2PublishJointState& state)
    {
        const std::string& topicName = db.inputs.topicName();
        std::string fullTopicName = addTopicPrefix(state.m_namespaceName, topicName);
        if (!state.m_factory->validateTopicName(fullTopicName))
        {
            db.logError("Unable to create ROS2 publisher, invalid topic name");
            return false;
        }
        state.m_message = state.m_factory->createJointStateMessage();
        Ros2QoSProfile qos;
        const std::string& qosProfile = db.inputs.qosProfile();
        if (qosProfile.empty())
        {
            qos.depth = db.inputs.queueSize();
        }
        else
        {
            if (!jsonToRos2QoSProfile(qos, qosProfile))
            {
                return false;
            }
        }
        state.m_publisher = state.m_factory->createPublisher(
            state.m_nodeHandle.get(), fullTopicName.c_str(), state.m_message->getTypeSupportHandle(), qos);
        return true;
    }

    static bool createPublisherForLegacyPath(OgnROS2PublishJointStateDatabase& db,
                                             OgnROS2PublishJointState& state,
                                             const GraphContextObj& context)
    {
        long stageId = context.iContext->getStageId(context);
        auto stage = pxr::UsdUtilsStageCache::Get().Find(pxr::UsdStageCache::Id::FromLongInt(stageId));
        if (!stage)
        {
            db.logError("Could not find USD stage %ld", stageId);
            return false;
        }
        const auto& prim = db.inputs.targetPrim();
        if (prim.empty())
        {
            db.logError("Could not find target prim");
            return false;
        }
        if (!stage->GetPrimAtPath(omni::fabric::toSdfPath(prim[0])))
        {
            db.logError("The prim %s is not valid. Please specify at least one valid chassis prim",
                        omni::fabric::toSdfPath(prim[0]).GetText());
            return false;
        }
        const char* primPath = omni::fabric::toSdfPath(prim[0]).GetText();
        state.m_stage = stage;
        state.m_unitScale = UsdGeomGetStageMetersPerUnit(stage);
        if (!state.m_simView)
        {
            state.m_simView = state.m_tensorInterface->createSimulationView(
                stageId, isaacsim::core::includes::getActivePhysicsEngineName());
            if (!state.m_simView)
            {
                db.logError("Failed to create simulation view - physics backend may not be initialized");
                return false;
            }
        }
        if (state.m_articulation)
        {
            state.m_articulation->release();
        }
        state.m_articulation = state.m_simView->createArticulationView(std::vector<std::string>{ primPath });
        if (!state.m_articulation)
        {
            db.logError("Prim %s is not an articulation", primPath);
            return false;
        }
        const std::string& topicName = db.inputs.topicName();
        std::string fullTopicName = addTopicPrefix(state.m_namespaceName, topicName);
        if (!state.m_factory->validateTopicName(fullTopicName))
        {
            db.logError("Unable to create ROS2 publisher, invalid topic name");
            return false;
        }
        state.m_message = state.m_factory->createJointStateMessage();
        Ros2QoSProfile qos;
        const std::string& qosProfile = db.inputs.qosProfile();
        if (qosProfile.empty())
        {
            qos.depth = db.inputs.queueSize();
        }
        else
        {
            if (!jsonToRos2QoSProfile(qos, qosProfile))
            {
                return false;
            }
        }
        state.m_publisher = state.m_factory->createPublisher(
            state.m_nodeHandle.get(), fullTopicName.c_str(), state.m_message->getTypeSupportHandle(), qos);
        return true;
    }

    static bool publishFromSensorInputs(OgnROS2PublishJointStateDatabase& db,
                                        OgnROS2PublishJointState& state,
                                        const std::vector<std::string>& jointNames,
                                        const std::vector<double>& positions,
                                        const std::vector<double>& velocities,
                                        const std::vector<double>& efforts,
                                        const std::vector<uint8_t>& dofTypes,
                                        double stageMetersPerUnit)
    {
        if (!state.m_publishWithoutVerification && !state.m_publisher.get()->getSubscriptionCount())
        {
            return false;
        }
        double timeStamp = db.inputs.timeStamp();
        if (db.inputs.sensorTime() > 0.0f)
        {
            // sensorTime is the zero-based sensor clock (float). Add the simulation time origin in double so the
            // joint state stamps agree with /clock and the other publishers, which read the origin-shifted node time.
            using SimulationManagerInterface = isaacsim::core::simulation_manager::ISimulationManager;
            auto* simulationManager = carb::getCachedInterface<SimulationManagerInterface>();
            timeStamp = static_cast<double>(db.inputs.sensorTime()) +
                        (simulationManager ? simulationManager->getSimulationTimeOrigin() : 0.0);
        }
        state.m_message->writeData(timeStamp, jointNames, positions, velocities, efforts, dofTypes, stageMetersPerUnit);
        state.m_publisher.get()->publish(state.m_message->getPtr());
        return true;
    }

    bool publishJointStates(OgnROS2PublishJointStateDatabase& db)
    {
        if (!m_publishWithoutVerification && !m_publisher->getSubscriptionCount())
        {
            return false;
        }

        using namespace omni::physics::tensors;
        const size_t count = m_articulation->getMaxDofs();
        if (!count || !m_stage)
        {
            return false;
        }

        const int device = m_simView->getDeviceOrdinal();
        isaacsim::core::includes::ScopedDevice scopedDevice(device);
        // Pack the three state tensors together so GPU physics needs only one host copy per message.
        m_hostStates.resize(3 * count);
        float* states = m_hostStates.data();
        if (device >= 0)
        {
            m_deviceStates.setDevice(device);
            m_deviceStates.resize(m_hostStates.size());
            states = m_deviceStates.data();
            if (!states)
            {
                db.logError("Could not allocate joint state buffers on CUDA device %d", device);
                return false;
            }
        }

        const int numDofs = static_cast<int>(count);
        TensorDesc stateTensor{ device, TensorDataType::eFloat32, 1, { numDofs }, states };
        const bool hasPositions = m_articulation->getDofPositions(&stateTensor);
        const size_t velocityOffset = hasPositions ? count : 0;
        stateTensor.data = states + velocityOffset;
        const bool hasVelocities = m_articulation->getDofVelocities(&stateTensor);
        const size_t effortOffset = velocityOffset + (hasVelocities ? count : 0);
        stateTensor.data = states + effortOffset;
        const bool hasEfforts = m_articulation->getDofProjectedJointForces(&stateTensor);

        m_dofTypes.resize(count);
        TensorDesc typeTensor{ -1, TensorDataType::eUint8, 1, { numDofs }, m_dofTypes.data() };
        if ((!hasPositions && !hasVelocities) || !m_articulation->getDofTypes(&typeTensor))
        {
            db.logError("Could not read articulation joint states or DOF types");
            return false;
        }
        if (device >= 0)
        {
            const size_t numValues = effortOffset + (hasEfforts ? count : 0);
            const auto result =
                cudaMemcpy(m_hostStates.data(), states, numValues * sizeof(float), cudaMemcpyDeviceToHost);
            if (result != cudaSuccess)
            {
                db.logError("Could not copy joint states to the host: %s", cudaGetErrorString(result));
                return false;
            }
        }

        m_jointNames.resize(count);
        m_jointPositions.resize(count);
        m_jointVelocities.resize(count);
        m_jointEfforts.resize(count);
        for (size_t i = 0; i < count; ++i)
        {
            const char* path = m_articulation->getUsdDofPath(0, i);
            m_jointNames[i] = path ? isaacsim::core::includes::getName(m_stage->GetPrimAtPath(pxr::SdfPath(path))) : "";
            m_jointPositions[i] = hasPositions ? m_hostStates[i] : 0.0;
            m_jointVelocities[i] = hasVelocities ? m_hostStates[velocityOffset + i] : 0.0;
            m_jointEfforts[i] = hasEfforts ? m_hostStates[effortOffset + i] : 0.0;
        }
        m_message->writeData(db.inputs.timeStamp(), m_jointNames, m_jointPositions, m_jointVelocities, m_jointEfforts,
                             m_dofTypes, m_unitScale);
        m_publisher->publish(m_message->getPtr());
        return true;
    }

    static void releaseInstance(NodeObj const& nodeObj, GraphInstanceID instanceId)
    {
        auto& state = OgnROS2PublishJointStateDatabase::sPerInstanceState<OgnROS2PublishJointState>(nodeObj, instanceId);
        state.reset();
    }

    virtual void reset()
    {
        if (m_articulation)
        {
            m_articulation->release();
            m_articulation = nullptr;
        }
        if (m_simView)
        {
            m_simView->release(true);
            m_simView = nullptr;
        }

        m_stage = nullptr;
        m_deviceStates.clear();
        m_hostStates.clear();
        m_jointNames.clear();
        m_jointPositions.clear();
        m_jointVelocities.clear();
        m_jointEfforts.clear();
        m_dofTypes.clear();
        m_publisher.reset(); // This should be reset before we reset the handle.
        Ros2Node::reset();
    }

private:
    std::shared_ptr<Ros2Publisher> m_publisher = nullptr;
    std::shared_ptr<Ros2JointStateMessage> m_message = nullptr;

    pxr::UsdStageWeakPtr m_stage = nullptr;
    omni::physics::tensors::TensorApi* m_tensorInterface = nullptr;
    omni::physics::tensors::ISimulationView* m_simView = nullptr;
    omni::physics::tensors::IArticulationView* m_articulation = nullptr;
    isaacsim::core::includes::GenericBufferBase<float> m_deviceStates;
    std::vector<float> m_hostStates;
    std::vector<std::string> m_jointNames;
    std::vector<double> m_jointPositions;
    std::vector<double> m_jointVelocities;
    std::vector<double> m_jointEfforts;
    std::vector<uint8_t> m_dofTypes;

    double m_unitScale = 1;
    bool m_deprecationWarningLogged = false;
};

REGISTER_OGN_NODE()
