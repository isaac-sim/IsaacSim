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
 * @brief Declares the ovsensors provider that a sensor library creates and hands to a sensor participant, and the
 * handle that owns it.
 */

#pragma once

#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <ovsensors/ovsensors_provider.h>

#include <memory>
#include <optional>
#include <string>
#include <utility>

namespace isaacsim
{
namespace sensors
{
namespace interfaces
{

/** @brief Function that destroys a provider bundle after the ovsensors instance that ran it is destroyed. */
using ProviderDestroyFunction = void (*)(ovsensors_provider_t);

/** @brief Function that gives a provider bundle a participant's context and the token that names it. */
using ProviderBindFunction = common::interfaces::Result<void> (*)(ovsensors_provider_t,
                                                                  const std::shared_ptr<common::interfaces::IContext>&,
                                                                  const std::string&);

/** @brief One ovsensors provider bundle and the function that destroys it. */
struct SensorProvider
{
    ovsensors_provider_t bundle{}; ///< The provider bundle that ovsensors runs.
    ProviderDestroyFunction destroy = nullptr; ///< Called after the ovsensors instance is destroyed. Null: not called.
    /**
     * @brief Whether the provider's sensors observe the physics bodies, such as a camera that renders them.
     *
     * @details A participant with such a provider declares the transforms of the enabled physics bodies as inputs, so
     * that, in a process joined to a host, they are where the host's physics put them.
     */
    bool observesPhysicsBodies = false;
    /**
     * @brief Whether the provider may write the stage natively, other than through the participant's
     * isaacsim::usd::ovstage::WorldState.
     *
     * @details A participant whose providers all leave the stage to it reports that each of its outputs wrote only
     * through its WorldState (isaacsim::common::ovstage::NativeOutputWrites::eWorldStateOnly), so a simulation does not
     * count its frames as scene changes that a renderer of the stage must read. A participant with a provider that may
     * write the stage reports that its outputs may have changed structure. True unless the provider says otherwise.
     */
    bool writesStage = true;
    /**
     * @brief Gives a provider made without a simulation data context or a name the participant's context, and its
     * token as its name; null for a provider that needs neither.
     * @details A sensor participant calls it once, before ovsensors reads the provider's claims. A provider keeps a
     * context or a name it was made with.
     */
    ProviderBindFunction bind = nullptr;
};

/**
 * @class SensorProviderHandle
 * @brief Owns one SensorProvider until it is released, and destroys it if it is never released.
 * @details A sensor library returns its provider in a handle, so the provider is destroyed when nobody takes it. A
 * sensor participant takes the handle by move and destroys the provider after its ovsensors instance. release() takes
 * the provider out for a caller that destroys it itself. The handle is move-only: a move transfers the provider and
 * leaves the source empty.
 */
class SensorProviderHandle
{
public:
    /** @brief Creates an empty handle. */
    SensorProviderHandle() noexcept = default;

    /**
     * @brief Creates a handle that owns @p provider.
     *
     * @param[in] provider The provider to own. The handle calls its destroy function if it still holds it when it is
     * destroyed.
     */
    explicit SensorProviderHandle(SensorProvider provider) noexcept : m_provider(provider)
    {
    }

    /** @brief Destroys the provider that the handle still holds, if any. */
    ~SensorProviderHandle()
    {
        _destroy();
    }

    /**
     * @brief Takes the provider of @p other, which becomes empty.
     *
     * @param[in,out] other The handle to take the provider from.
     */
    SensorProviderHandle(SensorProviderHandle&& other) noexcept
        : m_provider(std::exchange(other.m_provider, std::nullopt))
    {
    }

    /**
     * @brief Destroys the provider that this handle holds, then takes the provider of @p other, which becomes empty.
     *
     * @param[in,out] other The handle to take the provider from.
     * @return This handle.
     */
    SensorProviderHandle& operator=(SensorProviderHandle&& other) noexcept
    {
        if (this != &other)
        {
            _destroy();
            m_provider = std::exchange(other.m_provider, std::nullopt);
        }
        return *this;
    }

    SensorProviderHandle(const SensorProviderHandle&) = delete;
    SensorProviderHandle& operator=(const SensorProviderHandle&) = delete;

    /**
     * @brief Reports whether the handle holds a provider.
     *
     * @return `true` until the provider is released or moved out.
     */
    bool holds() const noexcept
    {
        return m_provider.has_value();
    }

    /**
     * @brief Gets the provider that the handle holds, which it keeps owning.
     *
     * @return The provider, or null if the handle is empty. The pointer is valid until the handle releases, destroys
     * or moves out its provider.
     */
    const SensorProvider* get() const noexcept
    {
        return m_provider ? &*m_provider : nullptr;
    }

    /**
     * @brief Releases the provider to the caller, who must destroy it, and empties the handle.
     *
     * @return The provider, or no value if the handle is empty.
     */
    std::optional<SensorProvider> release() noexcept
    {
        return std::exchange(m_provider, std::nullopt);
    }

private:
    void _destroy() noexcept
    {
        if (m_provider && m_provider->destroy)
        {
            m_provider->destroy(m_provider->bundle);
        }
        m_provider.reset();
    }

    std::optional<SensorProvider> m_provider;
};

} // namespace interfaces
} // namespace sensors
} // namespace isaacsim
