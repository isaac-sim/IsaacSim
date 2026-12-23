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

/**
 * @file
 * @brief SensorParticipant::create(), which runs ready providers, keyed by token, for the RenderProducts of a host.
 */

#include "Common.hpp"

#include <isaacsim/common/interfaces/Cadence.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/sensors/interfaces/SensorProvider.hpp>
#include <isaacsim/sensors/participant/SensorParticipant.hpp>
#include <ovsensors/ovsensors_provider.h>
#include <ovsensors/ovsensors_types.h>

#include <algorithm>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>

namespace isaacsim
{
namespace sensors
{
namespace participant
{
IncomingProviders::~IncomingProviders()
{
    // The successful caller has swapped all entries into the participant. Only rejected input needs
    // this allocation-free scan. Keep the first owning handle for each context at its earliest token.
    for (auto current = m_providers.begin(); current != m_providers.end(); ++current)
    {
        const auto* provider = current->second.get();
        if (!provider || !provider->bundle.context)
        {
            continue;
        }
        auto first = std::find_if(m_providers.begin(), current,
                                  [&](const auto& entry)
                                  {
                                      const auto* earlier = entry.second.get();
                                      return earlier && earlier->bundle.context == provider->bundle.context;
                                  });
        if (first != current)
        {
            if (!first->second.get()->destroy)
            {
                std::swap(first->second, current->second);
            }
            (void)current->second.release();
        }
    }
    destroyLastFirst(m_providers);
}

interfaces::Result<void> IncomingProviders::checkDistinctContexts() const
{
    std::map<ovsensors_provider_context_t*, std::string_view> firstToken;
    std::string repeated;
    for (const auto& [token, handle] : m_providers)
    {
        const auto* provider = handle.get();
        if (provider && provider->bundle.context)
        {
            const auto [first, inserted] = firstToken.emplace(provider->bundle.context, token);
            if (!inserted)
            {
                if (!repeated.empty())
                {
                    repeated += ", ";
                }
                repeated += first->second;
                repeated += " and " + token;
            }
        }
    }
    if (!repeated.empty())
    {
        return failure("one provider is passed under more than one token (" + repeated + ")",
                       interfaces::StatusCode::eInvalidArgument);
    }
    return {};
}

interfaces::Result<std::shared_ptr<SensorParticipant>> SensorParticipant::create(
    std::shared_ptr<interfaces::IContext> context,
    std::optional<interfaces::RationalRate> rate,
    std::string name,
    Providers providers,
    Options options)
{
    IncomingProviders incoming(providers);
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.sensors.participant");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "SensorParticipant.create");

    if (auto distinct = incoming.checkDistinctContexts(); !distinct)
    {
        return prefixed((name.empty() ? std::string("sensor participant") : name) + ": ", distinct.getError());
    }
    if (!context)
    {
        return failure("sensor participant: no simulation data context", interfaces::StatusCode::eInvalidArgument);
    }
    if (name.empty())
    {
        return failure("sensor participant: the participant needs a name", interfaces::StatusCode::eInvalidArgument);
    }
    const std::string prefix = name + ": ";
    std::optional<common::interfaces::Cadence> cadence;
    if (rate)
    {
        auto created = common::interfaces::Cadence::create(*rate);
        if (!created)
        {
            return prefixed(prefix, created.getError());
        }
        cadence.emplace(std::move(created.getValue()));
    }
    if (providers.empty())
    {
        return failure(prefix + "no providers", interfaces::StatusCode::eInvalidArgument);
    }
    const auto positive = [](const std::optional<interfaces::Duration>& limit)
    { return !limit || *limit > interfaces::Duration::zero(); };
    if (!positive(options.deadline) || !positive(options.firstStepDeadline) || options.waitLimit.count() < 0 ||
        options.closeWait.count() < 0 || options.destructorWindow.count() < 0)
    {
        return failure(prefix + "the deadlines must be positive, and the other time limits not negative",
                       interfaces::StatusCode::eInvalidArgument);
    }
    for (const auto& [token, provider] : providers)
    {
        if (token.empty())
        {
            return failure(prefix + "a provider token is empty", interfaces::StatusCode::eInvalidArgument);
        }
        if (!provider.holds())
        {
            return failure(
                prefix + "the handle of the provider " + token + " is empty", interfaces::StatusCode::eInvalidArgument);
        }
        if (!provider.get()->bundle.vtable)
        {
            return failure(
                prefix + "the provider " + token + " has no dispatch table", interfaces::StatusCode::eInvalidArgument);
        }
    }
    for (const auto& [token, provider] : providers)
    {
        if (provider.get()->bind)
        {
            if (auto bound = provider.get()->bind(provider.get()->bundle, context, token); !bound)
            {
                return prefixed(prefix + "the provider " + token + ": ", bound.getError());
            }
        }
    }

    // The constructor that takes ready providers is private, so std::make_shared cannot call it. If the allocation
    // of the shared state throws, the shared_ptr deletes the participant, whose destructor destroys the providers.
    return std::shared_ptr<SensorParticipant>(
        new SensorParticipant(std::move(name), std::move(cadence), std::move(providers), options));
}

} // namespace participant
} // namespace sensors
} // namespace isaacsim
