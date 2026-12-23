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

#include <isaacsim/common/interfaces/IParticipant.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/usd/ovstage/Export.h>

#include <memory>
#include <optional>

namespace isaacsim
{
namespace usd
{
namespace ovstage
{

/**
 * @brief Sampling rate and start time of a UsdAnimation participant.
 */
struct UsdAnimationConfig
{
    /**
     * @brief Exact sampling frequency, normally the physics rate; 60 Hz by default.
     */
    common::interfaces::RationalRate rate{};

    /**
     * @brief Animation time, in seconds, that simulation time zero samples.
     * @details Without a value, initialization reads the stage's authored `startTimeCode` and `timeCodesPerSecond`,
     * which a stage imported from USD holds on its root prim, and starts at their quotient. A stage without them, or
     * with a `timeCodesPerSecond` that is not positive, starts at zero. OpenUSD falls back to `framesPerSecond` when
     * `timeCodesPerSecond` is not authored, but the imported metadata holds its own fallback of 24 instead, so set
     * the start explicitly for such a stage.
     */
    std::optional<double> startTimeSeconds{};
};

/**
 * @class UsdAnimation
 * @brief Simulation participant that plays the time-sampled USD animation of a stage imported from USD.
 * @details Attach it to a simulation hosted on an OVStage stage, before physics and rendering. Initialization samples
 * the start time; each activation samples the start time plus its own simulation time, so animation stays aligned
 * with physics at the same rate, including at time zero. Every time-sampled attribute in the stage's USD population
 * scope is updated, such as transforms, mesh points, visibility and light properties. Each sampling waits for
 * population to finish before returning to the host. Suspend it together with physics to pause the animation.
 *
 * A participant is initialized once. It has only the native capability, so a host that is not backed by OVStage
 * rejects it when it is attached.
 */
class ISAACSIM_USD_OVSTAGE_API UsdAnimation final : public common::interfaces::IParticipant,
                                                    public common::ovstage::IOrdinalParticipant
{
public:
    ~UsdAnimation() override;
    UsdAnimation(const UsdAnimation&) = delete;
    UsdAnimation& operator=(const UsdAnimation&) = delete;

    /**
     * @brief Gets the time of the next sampling at the configured rate.
     * @return The time in nanoseconds.
     */
    common::interfaces::Result<common::interfaces::Timestamp> getNextActivationTime() const override;

    /**
     * @brief Releases the stage; later initialization and activations are refused.
     * @return Success.
     */
    common::interfaces::Result<void> close() override;

    /**
     * @brief Resolves the start time and samples it at the initialization's output ordinal.
     * @param[in] initialization Stage and ordinals of the initialization.
     * @return Success; StatusCode::eInvalidArgument for a null stage; StatusCode::ePreconditionFailed if
     * initialization was already attempted or the participant is closed; or StatusCode::eInternalError if the
     * timing metadata cannot be read or population fails.
     */
    common::interfaces::Result<void> initializeNative(const common::ovstage::NativeInitialization& initialization) override;

    /**
     * @brief Samples the start time plus the activation's simulation time at its output ordinal.
     * @param[in] activation Ordinals and time of the activation; times must follow the configured rate.
     * @return True, since every activation writes the sampled attributes; StatusCode::ePreconditionFailed before
     * initialization or after close(); the cadence's failure if the time is not on the configured rate; or
     * StatusCode::eInternalError if population fails.
     */
    common::interfaces::Result<bool> executeNative(const common::ovstage::NativeActivation& activation) override;

    /**
     * @brief Reports every output as written without range history: population samples USD time, and OVStage need not
     * keep range history for the values it writes.
     * @return True.
     */
    bool lastOutputWroteWithoutRangeHistory() const noexcept override
    {
        return true;
    }

private:
    friend ISAACSIM_USD_OVSTAGE_API common::interfaces::Result<std::shared_ptr<UsdAnimation>> makeUsdAnimation(
        const UsdAnimationConfig& config);
    class Impl;
    explicit UsdAnimation(std::unique_ptr<Impl> implementation);
    std::unique_ptr<Impl> m_impl;
};

/**
 * @brief Creates a UsdAnimation participant.
 * @param[in] config Sampling rate and optional start time.
 * @return The participant; StatusCode::eInvalidArgument for a rate that is not positive or that the cadence cannot
 * represent, or a start time that is not finite.
 */
ISAACSIM_USD_OVSTAGE_API common::interfaces::Result<std::shared_ptr<UsdAnimation>> makeUsdAnimation(
    const UsdAnimationConfig& config = {});

} // namespace ovstage
} // namespace usd
} // namespace isaacsim
