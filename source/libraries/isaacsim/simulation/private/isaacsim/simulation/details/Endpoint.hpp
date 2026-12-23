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

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/IParticipant.hpp>
#include <isaacsim/common/interfaces/Period.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/StatusError.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/simulation/details/Errors.hpp>
#include <isaacsim/simulation/details/OrdinalMapping.hpp>
#include <isaacsim/simulation/details/PublicationGate.hpp>
#include <isaacsim/simulation/details/ReactiveActivations.hpp>
#include <isaacsim/simulation/details/WriteAdmission.hpp>

#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <exception>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <variant>
#include <vector>

#if defined(__GLIBCXX__)
#    include <cxxabi.h>
#endif

namespace isaacsim
{
namespace simulation
{
namespace details
{

namespace interfaces = ::isaacsim::common::interfaces;

/** @brief One staged attribute write, subtree clone, or explicit prim removal of a participant or the owner. */
struct Output
{
    /** @brief Original selection, retaining its backend cache through publication. */
    interfaces::Query query;
    /** @brief Paths written. */
    std::vector<std::string> paths;
    /** @brief Attribute written on every path. */
    std::string attribute;
    /** @brief Owned copy of the values, one row per path. */
    interfaces::Values values{ interfaces::Values::StringList{} };
    /** @brief Prim edit output, published under the same exclusive gate as attribute output. */
    enum class Kind
    {
        eWrite,
        eClone,
        eRemove
    };
    /** @brief Operation used to publish this output to the world store. */
    Kind kind = Kind::eWrite;
    /** @brief Source subtree for a clone; empty for attribute writes and prim removals. */
    std::string source;
};

/**
 * @brief Make an endpoint serial: nonzero, and never made before within this library, so it never names another
 * endpoint of an execution this library hosts.
 * @details The counter is a function-local static of an inline function in a header with hidden visibility, so each
 * shared library that includes this header counts on its own; serials are unique within one library, not across the
 * process.
 * @return The serial.
 */
inline uint64_t makeEndpointSerial() noexcept
{
    static std::atomic<uint64_t> s_last{ 0 };
    return s_last.fetch_add(1, std::memory_order_relaxed) + 1;
}

/**
 * @brief Scheduling state of one participant attached to a LocalExecution.
 * @details Members are guarded by the owner's scheduling mutex unless they are atomic or fixed at attachment.
 */
struct Endpoint
{
    /**
     * @brief Serial of the endpoint, made when it is created for an attachment: nonzero, and never shared with
     * another endpoint made in this library, also of another execution or a later attachment of the same identity.
     */
    const uint64_t serial = makeEndpointSerial();
    /** @brief Wakes only this participant when its initialization, publication or activation can proceed. */
    std::condition_variable changed;
    /** @brief Unique participant identity. */
    std::string identity;
    /** @brief Registered stage population a native participant needs before it initializes; empty for none. */
    std::string population;
    /** @brief Pipeline position of the participant. */
    uint32_t position = 0;
    /** @brief True if the participant activates in response to producer output instead of at a fixed rate. */
    bool reactive = false;
    /** @brief True when a producer publication triggered the admitted reactive activation. */
    bool triggered = false;
    /** @brief Identities of the producers that trigger a reactive participant. */
    std::vector<std::string> producers;
    /** @brief Activation rate of a fixed-rate participant, given when its view was bound. */
    std::optional<interfaces::RationalRate> rate;

    /** @brief Requested output frequency exposed in the endpoint binding. */
    std::optional<interfaces::RationalRate> outputRate;

    /** @brief Optional output grid starting at time zero of the participant timeline. */
    std::optional<interfaces::Period> outputPeriod;
    /** @brief Next unclaimed output grid point, empty after the last representable one. */
    std::optional<interfaces::Timestamp> nextOutput{ 0 };
    /** @brief Publication time for the activation, or the minimum timestamp when it skips output. */
    std::atomic<interfaces::Timestamp> outputTime{ std::numeric_limits<interfaces::Timestamp>::min() };

    /**
     * @brief Assign output to the first activation at or after each point on the output grid.
     * @param[in] time Admitted activation on the participant's timeline, starting at zero.
     */
    void assignOutputTime(interfaces::Timestamp time)
    {
        if (outputPeriod)
        {
            if (!nextOutput || time < *nextOutput)
            {
                outputTime.store(std::numeric_limits<interfaces::Timestamp>::min());
                return;
            }
            nextOutput.reset();
            if (time < std::numeric_limits<interfaces::Timestamp>::max())
            {
                // A jump over several grid points produces once. Overflow exhausts the output grid.
                const auto index = outputPeriod->getIndexAtOrAfter(time + 1);
                if (index)
                {
                    nextOutput = outputPeriod->getTimeAt(index.getValue()).getValue();
                }
            }
        }
        outputTime.store(time);
    }

    /** @brief Get the publication time assigned to the current activation. */
    std::optional<interfaces::Timestamp> getOutputTime() const
    {
        const auto time = outputTime.load();
        return time == std::numeric_limits<interfaces::Timestamp>::min() ? std::nullopt : std::optional{ time };
    }
    /** @brief True once a view is bound, or from attachment for a native participant. */
    bool bound = false;
    /** @brief True once the participant has declared initial progress with its first step write. */
    bool started = false;
    /** @brief True from a step write until the dispatcher admits the activation it requested. */
    bool pending = false;
    /** @brief Publication acknowledgement must finish before admitting another activation. */
    bool acknowledging = false;
    /** @brief Added after the first start; startup is independent of the original roster. */
    bool dynamic = false;
    /** @brief Pending registration does not bound the running roster until its first progress declaration. */
    bool joining = false;
    /** @brief Finish already admitted work without admitting another activation. */
    bool removing = false;
    /** @brief Removed endpoints reject parked and future calls. */
    std::atomic<bool> retired{ false };
    /** @brief Publication temporarily moved out of the endpoint while the dispatcher writes it. */
    bool publishing = false;
    /** @brief Thread that owns the activation, used to reject self-removal. */
    std::thread::id activationThread;
    /**
     * @brief Made on first use while an activation is open, and reset when it completes or the run ends, so marks of
     * the threads inside it (ovstage::markActivation()) expire with it. Guarded by the host's lock.
     */
    std::shared_ptr<const void> activationToken;
    /** @brief Worker owned by this participant, if it is host driven. */
    std::thread worker;
    /** @brief The host worker has finished callbacks and stopped using its participant. */
    bool workerExited = false;
    /** @brief True when the dispatcher has admitted the participant's next activation. */
    bool ready = false;
    /** @brief True while an activation or initialization has been handed to the participant. */
    bool active = false;
    /** @brief Timeline time requested for the next activation of a fixed-rate participant. */
    std::optional<interfaces::Timestamp> requested;
    /** @brief Pending activations of a reactive participant, created at the first start. */
    std::optional<ReactiveActivations> activations;
    /** @brief Simulation time of the current activation in nanoseconds. */
    std::atomic<interfaces::Timestamp> time{ 0 };
    /** @brief Time of the current activation on the participant's timeline, in nanoseconds. */
    std::atomic<interfaces::Timestamp> localTime{ 0 };
    /** @brief Timeline epoch of the current activation. */
    std::atomic<uint64_t> activationEpoch{ 0 };
    /** @brief True while suspended: the pending activation is held and bounds nothing. */
    bool suspended = false;
    /** @brief Set by a resumption: the next pending activation moves past sealed progress if it lies behind it. */
    bool rebase = false;
    /** @brief Simulation time minus timeline time, from the latest timeline move on. */
    interfaces::Timestamp offset = 0;
    /** @brief Number of timeline moves: its own, and for a reactive participant, those in ``sourceMoves``. */
    uint64_t epoch = 0;
    /**
     * @brief Timeline moves known to the participant, keyed by the participant that moved: its own, and those it
     * received with its trigger producers' output, directly or through other reactive participants.
     */
    std::map<std::string, uint64_t> sourceMoves;
    /** @brief Timeline time at which each move took effect, and the offset from then on, in order. */
    std::vector<std::pair<interfaces::Timestamp, interfaces::Timestamp>> moves;
    /** @brief Ordinal the current activation reads at. */
    uint64_t inputOrdinal = 0;
    /** @brief Ordinal the current activation's writes are published at. */
    uint64_t outputOrdinal = 0;
    /** @brief Writes staged by the current activation. */
    std::vector<Output> outputs;
    /** @brief Writes of a completed activation that await publication. */
    std::vector<Output> publication;
    /** @brief Ordinal publication is published at. */
    uint64_t publicationOrdinal = 0;
    /** @brief Columns written by the current activation, to reject repeated writes. */
    WriteAdmission::Activation written;
    /**
     * @brief Attribute and query of each column of the last step write, by position, reused while the column at
     * that position names the same attribute and paths, so the store keeps what it learned of those paths across
     * steps.
     */
    std::vector<std::pair<std::string, interfaces::Query>> stepColumns;
    /** @brief Input lease held while active, excluding publication during the activation's reads. */
    std::optional<PublicationGate::Lease> inputs;
    /** @brief True if an application participant has an initialization activation before its first. */
    bool initialization = false;
    /** @brief Reserved initialization ordinal of a participant that initializes, assigned at the first start. */
    std::optional<uint64_t> initializationOrdinal;
    /** @brief Columns written during initialization, which precede time zero. */
    std::optional<WriteAdmission> initializationWrites;
    /** @brief Native participant driven by a host worker instead of an application view. */
    std::shared_ptr<interfaces::IParticipant> participant;
    /** @brief View capability; valid while participant is retained. */
    interfaces::IViewParticipant* view = nullptr;
    /** @brief OVStage fast path of the participant, used when the store is an OVStage stage. */
    ::isaacsim::common::ovstage::IOrdinalParticipant* native = nullptr;
    /** @brief Ordinal of the participant's previous native output, starting at its initialization ordinal. */
    uint64_t previousOutputOrdinal = 0;
    /** @brief Set once initialize() was attempted; close() is then owed even if it failed. */
    std::atomic<bool> initializeCalled{ false };
    /** @brief Set once initialize() succeeded. */
    bool initialized = false;
    /** @brief Worker-exit failure, reported once by owner close after workers have joined. */
    std::optional<interfaces::Status> stoppedFailure;
    /** @brief close() was called at least once; only an explicit owner close retries it. */
    bool closeAttempted = false;
    /** @brief True once close() of the participant has succeeded. */
    bool closed = false;
};

/**
 * @brief Report whether a participant with an initialization ordinal has not initialized yet: a native participant
 * until initialize() returns, an application participant until its first step write. Caller holds the owner's mutex.
 * @param[in] endpoint Endpoint of the participant.
 * @return True while the participant initializes or waits to.
 */
inline bool isInitializing(const Endpoint& endpoint)
{
    return endpoint.initializationOrdinal && !endpoint.initialized;
}

/**
 * @brief Convert a time on a participant's timeline to simulation time. Caller holds the owner's mutex.
 * @param[in] endpoint Endpoint of the participant.
 * @param[in] time Time on the participant's timeline, in nanoseconds.
 * @return The simulation time, after the latest timeline move that took effect at or before the time.
 */
inline interfaces::Timestamp toSimulationTime(const Endpoint& endpoint, interfaces::Timestamp time)
{
    for (auto move = endpoint.moves.rbegin(); move != endpoint.moves.rend(); ++move)
    {
        if (time >= move->first)
        {
            return time + move->second;
        }
    }
    return time;
}

/**
 * @brief Move a resumed participant's timeline so that its pending activation is not behind sealed progress.
 * @details Caller holds the owner's mutex. The activation moves to the earliest time at which its coordinate lies
 * above the write floor. Every activation and staged output that could still precede it is at or above that floor, so
 * the ordering of coordinates is kept. Moves at the same timeline time, from resumptions before the participant ran
 * again, share one entry.
 * @param[in,out] endpoint Endpoint of the resumed participant.
 * @param[in] mapping Ordinal mapping of the run, or no value before the first start.
 * @param[in] floor Write floor recorded by the dispatcher, or no value before the first start.
 * @return Success, or eInvalidArgument if the moved activation cannot be scheduled.
 */
inline interfaces::Result<void> rebaseTimeline(Endpoint& endpoint,
                                               const std::optional<OrdinalMapping>& mapping,
                                               std::optional<uint64_t> floor)
{
    endpoint.rebase = false;
    if (!mapping || !floor || !endpoint.requested)
    {
        return {};
    }
    // Initialization may still be completing. No ordinary activation can be behind this floor yet.
    if (*floor < static_cast<uint64_t>(mapping->getInitialWorldOrdinal()))
    {
        return {};
    }
    auto after = mapping->getExecutionPointAfter(static_cast<int64_t>(*floor));
    if (!after)
    {
        return makeError(interfaces::StatusCode::eInvalidArgument, "Resumed activation cannot be scheduled");
    }
    const auto point = after.getValue();
    const interfaces::Timestamp earliest = point.position <= endpoint.position ? point.time : point.time + 1;
    const interfaces::Timestamp scheduled = *endpoint.requested + endpoint.offset;
    if (scheduled >= earliest)
    {
        return {};
    }
    if (!mapping->getOrdinal({ earliest, endpoint.position }))
    {
        return makeError(interfaces::StatusCode::eInvalidArgument, "Resumed activation cannot be scheduled");
    }
    endpoint.offset += earliest - scheduled;
    ++endpoint.epoch;
    ++endpoint.sourceMoves[endpoint.identity];
    if (!endpoint.moves.empty() && endpoint.moves.back().first == *endpoint.requested)
    {
        endpoint.moves.back().second = endpoint.offset;
    }
    else
    {
        endpoint.moves.emplace_back(*endpoint.requested, endpoint.offset);
    }
    return {};
}

/**
 * @brief Report whether a producer's publications trigger a reactive consumer.
 * @param[in] producer Endpoint of the producer.
 * @param[in] consumer Endpoint of a possible consumer.
 * @return True if the consumer is reactive and names the producer.
 */
inline bool triggers(const Endpoint& producer, const Endpoint& consumer)
{
    return consumer.reactive && std::find(consumer.producers.begin(), consumer.producers.end(), producer.identity) !=
                                    consumer.producers.end();
}

/**
 * @brief Get the OVStage fast path of a participant.
 * @param[in] participant Participant to inspect.
 * @return The participant's native capability, or null if it has none.
 */
inline ::isaacsim::common::ovstage::IOrdinalParticipant* getNativeCapability(interfaces::IParticipant& participant)
{
    return dynamic_cast<::isaacsim::common::ovstage::IOrdinalParticipant*>(&participant);
}

/**
 * @brief Check whether a store can drive a participant.
 * @param[in] view View capability of the participant, or null if it has none.
 * @param[in] native Native stage capability, or null.
 * @param[in] hasStage True if the store is an OVStage stage.
 * @return True if the participant has a view capability, or a native capability and the store has a stage.
 */
inline bool isDrivable(const interfaces::IViewParticipant* view,
                       const ::isaacsim::common::ovstage::IOrdinalParticipant* native,
                       bool hasStage)
{
    return view || (hasStage && native);
}

/**
 * @brief Make the failure returned by a retired participant's endpoint.
 * @return eUnavailable.
 */
inline interfaces::Unexpected makeRemovedError()
{
    return makeError(interfaces::StatusCode::eUnavailable, "The participant was removed");
}

/**
 * @brief Make the failure of a call on a closed endpoint handle.
 * @param[in] endpoint Endpoint of the participant, or null once the host released it.
 * @return eUnavailable, naming the participant when its endpoint is known.
 */
inline interfaces::Unexpected makeClosedError(const Endpoint* endpoint)
{
    if (!endpoint)
    {
        return makeError(interfaces::StatusCode::eUnavailable, "The endpoint is closed");
    }
    return makeError(
        interfaces::StatusCode::eUnavailable, "The endpoint of participant '" + endpoint->identity + "' is closed");
}

/**
 * @brief Make a host-detected participant error, attributed like errors the participant returns.
 * @param[in] endpoint Endpoint of the participant.
 * @param[in] code Status code of the failure.
 * @param[in] message Message of the failure.
 * @return The failure, with the participant's identity in its details.
 */
inline interfaces::Unexpected makeParticipantError(const Endpoint& endpoint,
                                                   interfaces::StatusCode code,
                                                   std::string message)
{
    return interfaces::Unexpected(
        interfaces::Status{ code, std::move(message), { { "participant", endpoint.identity } } });
}

/**
 * @brief Own the borrowed storage in a value column before admitting it for later publication.
 * @param[in] values Values to copy.
 * @return Values that own their storage.
 */
inline interfaces::Values makeOwnedValues(const interfaces::Values& values)
{
    if (const auto* array = std::get_if<isaacsim::common::array::Array>(&values.getStorage()))
    {
        interfaces::Values copy(array->copy());
        copy.setTypeName(values.getTypeName());
        return copy;
    }
    if (const auto* arrays = std::get_if<interfaces::Values::ArrayList>(&values.getStorage()))
    {
        interfaces::Values::ArrayList copies;
        copies.reserve(arrays->size());
        for (const auto& item : *arrays)
        {
            copies.push_back(item.copy());
        }
        interfaces::Values copy(std::move(copies));
        copy.setTypeName(values.getTypeName());
        return copy;
    }
    return values;
}

/**
 * @brief Copy write arguments into an owned output, so later caller changes cannot alter it.
 * @param[in] query Original selection, retaining its backend cache through publication.
 * @param[in] paths Paths written.
 * @param[in] attribute Attribute written on every path.
 * @param[in] values Values, one row per path.
 * @return An attribute write output.
 */
inline Output makeOwnedOutput(const interfaces::Query& query,
                              std::vector<std::string> paths,
                              std::string_view attribute,
                              const interfaces::Values& values)
{
    return Output{ query, std::move(paths), std::string(attribute), makeOwnedValues(values), Output::Kind::eWrite, {} };
}

/**
 * @brief Call participant code, or a store call made for a participant, attributing returned errors to it and
 * converting exceptions to failures.
 * @details A thrown StatusError keeps its status; any other exception becomes eInternalError.
 * @param[in] endpoint Endpoint of the participant the call is made for.
 * @param[in] call Call that returns an interfaces::Result.
 * @return The call's result, with a failure attributed to the participant.
 */
template <class Call>
auto callGuarded(const Endpoint& endpoint, Call&& call) -> decltype(call())
{
    using Result = decltype(call());
    auto attributed = [&](interfaces::Status failure) -> Result
    {
        // The host's attribution is authoritative over any value the participant supplied.
        failure.details.insert_or_assign("participant", endpoint.identity);
        return interfaces::Unexpected(std::move(failure));
    };
    try
    {
        auto result = call();
        if (!result)
        {
            return attributed(result.getError());
        }
        return result;
    }
    catch (const interfaces::StatusError& error)
    {
        // A structured failure keeps its code and details.
        return attributed(error.getStatus());
    }
    catch (const std::exception& exception)
    {
        return attributed(interfaces::Status{ interfaces::StatusCode::eInternalError,
                                              "Participant '" + endpoint.identity + "' threw: " + exception.what() });
    }
#if defined(__GLIBCXX__)
    // Thread cancellation and interpreter shutdown unwind with this type; it must be rethrown.
    catch (const abi::__forced_unwind&)
    {
        throw;
    }
#endif
    catch (...)
    {
        return attributed(interfaces::Status{ interfaces::StatusCode::eInternalError,
                                              "Participant '" + endpoint.identity + "' threw an unknown exception" });
    }
}

} // namespace details
} // namespace simulation
} // namespace isaacsim
