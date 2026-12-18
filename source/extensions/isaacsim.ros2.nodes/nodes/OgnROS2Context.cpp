// SPDX-FileCopyrightText: Copyright (c) 2022-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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


#include <isaacsim/core/includes/BaseResetNode.hpp>
#include <isaacsim/ros2/core/IRos2Core.hpp>
#include <isaacsim/ros2/core/Ros2Factory.hpp>

#include <OgnROS2ContextDatabase.h>

using namespace isaacsim::ros2::core;

class OgnROS2Context : public isaacsim::core::includes::BaseResetNode
{
public:
    static void initInstance(NodeObj const& nodeObj, GraphInstanceID instanceId)
    {
        auto& state = OgnROS2ContextDatabase::sPerInstanceState<OgnROS2Context>(nodeObj, instanceId);
        state.m_ros2Bridge = carb::getCachedInterface<Ros2Bridge>();
        state.m_contextHandleAddr = state.m_ros2Bridge->addHandle(&state.m_contextHandle);
    }

    static bool compute(OgnROS2ContextDatabase& db)
    {
        auto& state = db.perInstanceState<OgnROS2Context>();

        if (state.m_contextHandle && state.m_contextHandle->isValid() && !state.m_cleanUp)
        {
            return true;
        }

        size_t domainId = db.inputs.domain_id();
        const bool useDomainIDEnvVar = db.inputs.useDomainIDEnvVar();

        if (useDomainIDEnvVar)
        {
            char* domainIdStr = nullptr;

#ifdef _MSC_VER

            size_t sz = 0;
            _dupenv_s(&domainIdStr, &sz, "ROS_DOMAIN_ID");
#else
            domainIdStr = getenv("ROS_DOMAIN_ID");
#endif

            if (domainIdStr != nullptr)
            {
                domainId = strtoul(domainIdStr, nullptr, 0);

                if (domainId == (std::numeric_limits<uint32_t>::max)())
                {
                    CARB_LOG_INFO("ROS_DOMAIN_ID: %s could not be interpreted as a legal number", domainIdStr);
#ifdef _MSC_VER
                    free(domainIdStr);
#endif
                    return false;
                }
#ifdef _MSC_VER
                free(domainIdStr);
#endif
            }
            else
            {
                CARB_LOG_INFO("ROS_DOMAIN_ID not found. Using input value of %zd", domainId);
            }
        }

        const auto& globalContext =
            *reinterpret_cast<std::shared_ptr<Ros2ContextHandle>*>(state.m_ros2Bridge->getDefaultContextHandleAddr());
        const bool useGlobalContext =
            db.inputs.useGlobalContext() && globalContext->isValid() && globalContext->getDomainId() == domainId;
        if (!state.m_contextHandle || !state.m_contextHandle->isValid() || state.m_domainId != domainId ||
            state.m_isGlobalContext != useGlobalContext)
        {
            if (state.m_contextHandle && !state.m_isGlobalContext)
            {
                state.m_contextHandle->shutdown("Omnigraph ROS2 Context node resetting");
            }
            state.m_contextHandle =
                useGlobalContext ? globalContext : state.m_ros2Bridge->getFactory()->createContextHandle();
            state.m_isGlobalContext = useGlobalContext;
            state.m_domainId = domainId;
            if (!useGlobalContext)
            {
                state.m_contextHandle->init(0, nullptr, true, domainId);
            }
        }
        if (!state.m_contextHandle->isValid())
        {
            return false;
        }
        state.m_cleanUp = false;
        db.outputs.context() = state.m_contextHandleAddr;
        return true;
    }
    static void releaseInstance(NodeObj const& nodeObj, GraphInstanceID instanceId)
    {
        auto& state = OgnROS2ContextDatabase::sPerInstanceState<OgnROS2Context>(nodeObj, instanceId);
        state.reset();
        state.m_contextHandle.reset();
        state.m_ros2Bridge->removeHandle(state.m_contextHandleAddr);
    }

    void reset() override
    {
        // We cannot actually destroy the context here because downstream nodes would fail.
        // Instead perform cleanup on next frame
        m_cleanUp = true;
    }

    static bool updateNodeVersion(const GraphContextObj& context, const NodeObj& nodeObj, int oldVersion, int newVersion)
    {
        if (oldVersion < newVersion)
        {
            if (oldVersion == 1)
            {
                // We added inputs:useDomainIDEnvVar, to maintain previous behavior we should set this to false
                const bool val{ false };
                nodeObj.iNode->createAttribute(nodeObj, "inputs:useDomainIDEnvVar", Type(BaseDataType::eBool), &val,
                                               nullptr, kAttributePortType_Input, kExtendedAttributeType_Regular,
                                               nullptr);
            }
            return true;
        }
        return false;
    }

private:
    std::shared_ptr<Ros2ContextHandle> m_contextHandle = nullptr;
    bool m_cleanUp = false;
    bool m_isGlobalContext = false;
    size_t m_domainId = 0;
    uint64_t m_contextHandleAddr = 0;
    Ros2Bridge* m_ros2Bridge = nullptr;
};

REGISTER_OGN_NODE()
