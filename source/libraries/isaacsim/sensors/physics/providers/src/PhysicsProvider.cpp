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
 * @brief Implements the ovsensors provider vtable for physics sensors.
 */

#include "isaacsim/sensors/interfaces/Sensor.hpp"

#include <dlpack/dlpack.h>
#include <isaacsim/common/array/DLPack.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/common/string/String.hpp>
#include <isaacsim/sensors/interfaces/Strings.hpp>
#include <isaacsim/sensors/physics/providers/PhysicsProvider.hpp>
#include <ovsensors/ovsensors_provider.h>
#include <ovsensors/ovsensors_types.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <limits>
#include <memory>
#include <new>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <variant>
#include <vector>

namespace
{

using namespace isaacsim::sensors::interfaces;
using namespace isaacsim::sensors::physics::providers;

// Longest detail ovsensors will read from get_last_error.
constexpr std::size_t g_kDetailByteCapacity = 1024;

// The length of detail's longest prefix within kDetailByteCapacity bytes that does not end inside a UTF-8
// character.
std::size_t cappedLength(std::string_view detail) noexcept
{
    std::size_t length = std::min(detail.size(), g_kDetailByteCapacity);
    if (length == detail.size())
    {
        return length;
    }
    // A continuation byte (10xxxxxx) at the cut means the character started earlier; drop it whole.
    while (length > 0 && (static_cast<unsigned char>(detail[length]) & 0xC0) == 0x80)
    {
        --length;
    }
    return length;
}
// Slack when mapping a clock reading onto authored sample times, which need not fall on whole nanoseconds, in
// nanoseconds.
constexpr double g_kTimeToleranceNs = 100.0;

// Nanoseconds in a second.
constexpr double g_kNanosecondsPerSecond = 1e9;

// Simulation time in integer nanoseconds from ovsensors' seconds, rounded to the nearest nanosecond, or no value if it
// is not finite or does not fit.
std::optional<isaacsim::common::interfaces::Duration> toNanoseconds(double seconds) noexcept
{
    // 2^63, the first value past the range of int64, is exact in a double.
    constexpr double kLimit = 9223372036854775808.0;
    const double nanoseconds = std::round(seconds * g_kNanosecondsPerSecond);
    if (!(nanoseconds > -kLimit && nanoseconds < kLimit))
    {
        return std::nullopt;
    }
    return isaacsim::common::interfaces::Duration(static_cast<std::int64_t>(nanoseconds));
}

// ovsensors' seconds from simulation time in integer nanoseconds.
double toSeconds(isaacsim::common::interfaces::Duration time) noexcept
{
    return static_cast<double>(time.count()) / g_kNanosecondsPerSecond;
}

// `sum + value` with Neumaier compensation, so seconds summed over many steps do not drift.
double addCompensated(double sum, double value, double* compensation) noexcept
{
    const double total = sum + value;
    *compensation += std::abs(sum) >= std::abs(value) ? (sum - total) + value : (value - total) + sum;
    return total;
}

// The clock's reading: the reset origin in nanoseconds, and the seconds that ovsensors has stepped since it, summed
// with compensation. Its time is the origin plus that sum rounded to the nearest nanosecond, so it follows ovsensors'
// cumulative time whatever the step deltas, and the length of each step is the difference of two such times.
struct ClockReading
{
    isaacsim::common::interfaces::Duration origin{}; ///< The time of the last reset, in nanoseconds.
    double sinceOrigin = 0.0; ///< Seconds stepped since the origin.
    double compensation = 0.0; ///< Neumaier compensation of sinceOrigin.
    isaacsim::common::interfaces::Duration time{}; ///< The origin plus sinceOrigin, in whole nanoseconds.
};

// The clock after a step of ``seconds``, or no value if its time does not fit int64 nanoseconds.
std::optional<ClockReading> advance(const ClockReading& clock, double seconds) noexcept
{
    ClockReading next = clock;
    next.sinceOrigin = addCompensated(clock.sinceOrigin, seconds, &next.compensation);
    const std::optional<isaacsim::common::interfaces::Duration> offset =
        toNanoseconds(next.sinceOrigin + next.compensation);
    if (!offset ||
        (clock.origin.count() > 0 && offset->count() > std::numeric_limits<std::int64_t>::max() - clock.origin.count()))
    {
        return std::nullopt;
    }
    next.time = clock.origin + *offset;
    return next;
}

// Why sample cannot be served, or empty when it can: each tensor is one output, so it needs at least one tensor, and
// float64 CPU tensors with distinct, nonempty names.
std::string checkSample(const Sample& sample)
{
    if (sample.tensors.empty())
    {
        return "a sensor returned a sample without tensors";
    }
    std::unordered_set<std::string_view> names;
    for (const SampleTensor& tensor : sample.tensors)
    {
        if (tensor.name.empty())
        {
            return "a sensor returned a tensor without a name";
        }
        if (!names.insert(tensor.name).second)
        {
            return "a sensor returned two tensors named " + tensor.name + ", but each tensor is one output";
        }
        // The payload is served as host memory, so a device tensor would be read from the wrong side.
        if (!tensor.values.device().isCpu() || tensor.values.dtype() != isaacsim::common::array::Dtype::Float64())
        {
            return "tensor " + tensor.name + " is not a float64 tensor on the CPU";
        }
    }
    return {};
}

// One frame's payload: the sample's named CPU tensors, each the data of one output. Immutable and address-stable once
// built.
struct Payload
{
    Sample sample;
    std::vector<DLTensor> tensors{};

    explicit Payload(Sample value) : sample(std::move(value))
    {
        // The tensors borrow the sample's arrays, which are not touched again.
        tensors.reserve(sample.tensors.size());
        for (const SampleTensor& source : sample.tensors)
        {
            tensors.push_back(isaacsim::common::array::toDLPackBorrowed(source.values));
        }
    }

    Payload(const Payload&) = delete;
    Payload& operator=(const Payload&) = delete;
};

// One sensor: the sensor its schema's model made, and the schedule the provider keeps for it.
struct ProviderSensor
{
    std::unique_ptr<Sensor> instance{};
    double period = 0.0; ///< Nanoseconds between samples, which need not be whole; zero samples every step.
    double start = 0.0; ///< Authored start offset, nanoseconds.
    std::uint64_t nextSample = 0; ///< Index of the first sample not yet due.
    std::uint64_t lastStep = 0; ///< The last step this sensor took part in.
    std::optional<std::vector<std::string>> declared{}; ///< The outputs its invalid sample holds, once read.
};

// What one sensor produced in one step, computed when the step was taken.
struct GroupData
{
    ovsensors_provider_sensor_t* sensor = nullptr;
    std::string error{}; ///< Nonempty: the sensor failed this step.
    bool hasFrame = false;
    bool valid = false;
    std::vector<std::string> outputs{}; ///< The names of the frame's outputs, one per tensor, when there is a frame.
    std::size_t validOutputs = 0; ///< The first outputs that hold the sample; the others hold a declared output it
                                  ///< lacks.
    std::uint64_t firstOutputHandle = 0; ///< The handle of outputs[0]; the others follow in order.
};

// One output of a frame: the tensor at `tensor` of the frame's payload.
struct OutputData
{
    std::shared_ptr<Payload> payload{};
    std::size_t tensor = 0;
};

struct Operation
{
    isaacsim::common::interfaces::Duration endTime{}; ///< The end of the step on the provider's clock.
    std::vector<GroupData> groups{};
    bool fetched = false;
    /// The result vectors handed to ovsensors, built by the first fetch. Interior pointers are assigned only after
    /// all appends finish.
    std::vector<ovsensors_provider_sensor_result_t> results{};
    std::vector<ovsensors_provider_frame_t> frames{};
    std::vector<ovsensors_provider_output_t> outputs{};
};

struct Mapping
{
    std::shared_ptr<Payload> payload{};
    ovsensors_tensor_t tensor{};
};

} // namespace

// The provider's state: the definition of ovsensors' opaque context type, private to this file.
struct ovsensors_provider_context_t
{
    std::shared_ptr<isaacsim::common::interfaces::IContext> context{}; ///< What the sensors read rigid bodies
                                                                       ///< through.
    isaacsim::sensors::physics::providers::details::ProviderConfig config{};
    std::vector<ovx_string_t> schemaIds{};
    ovsensors_provider_claims_t claims{};
    std::string lastError{};
    bool attached = false;
    /// A step failed after its sensors computed, so their state and the clock may disagree: step refuses with
    /// RESET_REQUIRED until reset() succeeds.
    bool resetRequired = false;

    /// The provider's clock, whose time is the end of the last step in integer nanoseconds of simulation time.
    /// ovsensors passes seconds, which are converted where they cross the provider interface.
    ClockReading clock{};
    std::uint64_t steps = 0;
    std::uint64_t nextOpId = 0;
    std::uint64_t nextHandle = 0;

    std::unordered_map<ovsensors_provider_sensor_t*, std::unique_ptr<ProviderSensor>> sensors{};
    std::unordered_map<std::uint64_t, std::unique_ptr<Operation>> operations{};
    std::unordered_map<std::uint64_t, OutputData> payloads{}; ///< By output handle.
    std::unordered_map<std::uint64_t, std::unique_ptr<Mapping>> mappings{};

    ovsensors_api_status_t fail(ovsensors_api_status_t status, std::string_view detail) noexcept
    {
        try
        {
            lastError.assign(detail.substr(0, cappedLength(detail)));
        }
        catch (...)
        {
            lastError.clear();
        }
        return status;
    }
};

namespace
{

using Context = ovsensors_provider_context_t;

// Call ``operation(ctx, args...)``, or fail the call: any exception becomes a failure status, with its message kept in
// ``ctx.lastError``, because nothing may cross the C boundary. Clears the last error first, so a successful call
// leaves none behind.
template <class Operation, class... Args>
ovsensors_api_status_t runOrFail(Context& ctx, Operation operation, Args... args) noexcept
{
    ctx.lastError.clear();
    try
    {
        return operation(ctx, args...);
    }
    catch (const std::bad_alloc&)
    {
        return ctx.fail(OVSENSORS_API_OUT_OF_MEMORY, "out of memory");
    }
    catch (const std::exception& error)
    {
        return ctx.fail(OVSENSORS_API_INTERNAL, error.what());
    }
    catch (...)
    {
        return ctx.fail(OVSENSORS_API_INTERNAL, "unknown exception");
    }
}

// The index of the last sample at or before a non-negative elapsed count, clamped so extreme rates stay defined.
std::uint64_t toSampleIndex(double elapsed) noexcept
{
    constexpr double kMaxSampleIndex = 4.0e18;
    return static_cast<std::uint64_t>(std::floor(std::min(elapsed, kMaxSampleIndex)));
}

// The index of the first sample after origin: a sample at or before the origin falls in no step's window.
std::uint64_t firstSampleAfter(const ProviderSensor& sensor, isaacsim::common::interfaces::Duration origin) noexcept
{
    if (sensor.period <= 0.0)
    {
        return 0;
    }
    const double elapsed = (static_cast<double>(origin.count()) + g_kTimeToleranceNs - sensor.start) / sensor.period;
    if (!(elapsed >= 0.0))
    {
        return 0;
    }
    return toSampleIndex(elapsed) + 1;
}

// Whether a sample falls in (previous step end, endTime]; consumes the samples it covers.
bool sampleDue(std::uint64_t* nextSample, const ProviderSensor& sensor, isaacsim::common::interfaces::Duration endTime) noexcept
{
    if (sensor.period <= 0.0)
    {
        return true;
    }
    const double elapsed = (static_cast<double>(endTime.count()) + g_kTimeToleranceNs - sensor.start) / sensor.period;
    if (!(elapsed >= 0.0))
    {
        return false;
    }
    const std::uint64_t last = toSampleIndex(elapsed);
    if (last < *nextSample)
    {
        return false;
    }
    *nextSample = last + 1;
    return true;
}

/* -----------------------------------------------------------------------------
 * The provider vtable
 *
 * A sensor provider is a vtable (ovsensors_provider_vtable_t) of 13 function pointers, called slots, which ovsensors
 * calls to create sensors, step them and fetch results. This section implements them in two layers: the operations
 * below do each slot's work, and the slot_* functions after them are the entries that go into the vtable.
 * ----------------------------------------------------------------------------- */

// The slots' work: one operation for each slot that does more than read the context. Each may throw; the slots call
// them through runOrFail.
namespace ops
{

// One sensor's part of a step: the provider's sensor, which computes in place, and what it produced.
struct Stepped
{
    ProviderSensor* sensor = nullptr;
    GroupData group{};
    std::shared_ptr<Payload> payload{};
};

// Attach; fails if already attached. The stage ovsensors passes is not used: the sensors read the engine.
ovsensors_api_status_t attach(Context& ctx)
{
    if (ctx.attached)
    {
        return ctx.fail(OVSENSORS_API_OP_FAILED, "provider is already attached");
    }
    ctx.attached = true;
    return OVSENSORS_API_SUCCESS;
}

// Detach; refuses while any sensor, operation or mapping is alive.
ovsensors_api_status_t detach(Context& ctx)
{
    if (!ctx.attached)
    {
        return OVSENSORS_API_SUCCESS;
    }
    if (!ctx.sensors.empty() || !ctx.operations.empty() || !ctx.mappings.empty())
    {
        return ctx.fail(OVSENSORS_API_OP_FAILED, "detach requires every sensor, operation and mapping to be gone");
    }
    ctx.attached = false;
    return OVSENSORS_API_SUCCESS;
}

// The schemas that the models claim, for messages.
std::string claimedSchemas(const Context& ctx)
{
    std::string claimed;
    for (const auto& candidate : ctx.config.models)
    {
        claimed += (claimed.empty() ? "" : ", ") + candidate->schema();
    }
    return claimed;
}

// Attributes that together hold a prim's applied API schemas: the registered ones in `usd-schemas`, and every authored
// name, registered or not, in `usd-metadata:apiSchemas`. A prim applies a schema that either lists.
constexpr std::array<const char*, 2> g_kAppliedSchemaAttributes{ "usd-schemas", "usd-metadata:apiSchemas" };

// The applied schemas of one prim, each once, read through the context as the sensors read their authored settings.
// An attribute that the prim does not hold lists none. Fails with a message if the context cannot read them.
isaacsim::common::interfaces::Result<std::vector<std::string>> readAppliedSchemas(const Context& ctx,
                                                                                  const std::string& prim)
{
    namespace interfaces = isaacsim::common::interfaces;
    const auto* data = dynamic_cast<const interfaces::IData*>(ctx.context.get());
    if (data == nullptr)
    {
        return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eNotSupported,
                                                          "the context cannot read the applied schemas of a prim" });
    }
    std::vector<std::string> schemas;
    for (const char* attribute : g_kAppliedSchemaAttributes)
    {
        auto read = data->read(interfaces::Query(std::vector<std::string>{ prim }), attribute);
        if (!read)
        {
            if (interfaces::details::getAbsence(read.getError()) == interfaces::details::Absence::eAttribute)
            {
                continue;
            }
            return interfaces::Unexpected(read.getError());
        }
        // One list of names per prim; a stage reports a prim without schemas as an empty list.
        const auto* rows = std::get_if<interfaces::Values::NestedStringList>(&read.getValue().getStorage());
        if (!rows || rows->size() != 1)
        {
            return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eInternalError,
                                                              std::string(attribute) + " is not a list of names" });
        }
        for (const std::string& name : rows->front())
        {
            if (std::find(schemas.begin(), schemas.end(), name) == schemas.end())
            {
                schemas.push_back(name);
            }
        }
    }
    return schemas;
}

// Pick the model of a sensor that ovsensors routed to this provider explicitly, so with no schema: the one model
// whose schema every source prim applies. Returns null after recording why in ctx.
const SensorModel* modelForExplicitSelection(Context& ctx,
                                             const ovsensors_descriptor_t& descriptor,
                                             ovsensors_api_status_t& status)
{
    status = OVSENSORS_API_NOT_SUPPORTED;
    if (descriptor.source_count == 0)
    {
        ctx.fail(status, "the sensor has no prims, so no claimed schema can be chosen for it (claimed: " +
                             claimedSchemas(ctx) + ")");
        return nullptr;
    }
    std::vector<const SensorModel*> candidates;
    for (const auto& candidate : ctx.config.models)
    {
        candidates.push_back(candidate.get());
    }
    std::string applied;
    for (std::size_t index = 0; index < descriptor.source_count; ++index)
    {
        const std::string prim = toString(descriptor.sources[index]);
        auto schemas = readAppliedSchemas(ctx, prim);
        if (!schemas)
        {
            status = OVSENSORS_API_OP_FAILED;
            ctx.fail(status, "could not read the applied schemas of " + prim + ": " + schemas.getError().message);
            return nullptr;
        }
        const std::string names = isaacsim::common::string::join(schemas.getValue(), ", ");
        applied += (applied.empty() ? "" : "; ") + prim + " applies " + (names.empty() ? "no schema" : names);
        const auto& found = schemas.getValue();
        candidates.erase(
            std::remove_if(candidates.begin(), candidates.end(),
                           [&](const SensorModel* candidate)
                           { return std::find(found.begin(), found.end(), candidate->schema()) == found.end(); }),
            candidates.end());
    }
    if (candidates.size() != 1)
    {
        ctx.fail(status, std::string("the sensor was routed to this provider explicitly, and its prims apply ") +
                             (candidates.empty() ? "no schema" : "more than one schema") +
                             " that the provider claims (" + applied + "; claimed: " + claimedSchemas(ctx) + ")");
        return nullptr;
    }
    return candidates.front();
}

// Create a sensor from its descriptor: pick the sensor by schema, read its authored rate and start, and register it.
ovsensors_api_status_t createSensor(Context& ctx,
                                    const ovsensors_descriptor_t* descriptor,
                                    ovsensors_provider_sensor_t** outSensor)
{
    if (!ctx.attached)
    {
        return ctx.fail(OVSENSORS_API_OP_FAILED, "provider is not attached to a stage");
    }
    if (!ctx.context)
    {
        return ctx.fail(OVSENSORS_API_NOT_SUPPORTED, "the provider has no simulation data context to read through");
    }
    if (descriptor->source_count > 0 && descriptor->sources == nullptr)
    {
        return ctx.fail(OVSENSORS_API_INVALID_ARGUMENT, "a nonzero source count requires sources");
    }
    const SensorModel* model = nullptr;
    if (toString(descriptor->schema).empty())
    {
        // An explicit selection names this provider but no schema; the applied schemas of the prims choose the sensor.
        ovsensors_api_status_t status = OVSENSORS_API_SUCCESS;
        model = modelForExplicitSelection(ctx, *descriptor, status);
        if (model == nullptr)
        {
            return status;
        }
    }
    else
    {
        for (const auto& candidate : ctx.config.models)
        {
            if (toString(descriptor->schema) == candidate->schema())
            {
                model = candidate.get();
                break;
            }
        }
        if (model == nullptr)
        {
            return ctx.fail(OVSENSORS_API_NOT_SUPPORTED, "schema " + toString(descriptor->schema) +
                                                             " is not claimed (claimed: " + claimedSchemas(ctx) + ")");
        }
    }
    // ovsensors reports an absent rate as 0/0. A zero numerator over a positive denominator is the sensor schema's
    // default (omni:sensor:frameRate = (0, 1)) and, by ovsensors' contract, selects the provider's own cadence. Either
    // way the sensor samples every step.
    const bool providerCadence = descriptor->rate.num == 0 && descriptor->rate.den >= 0;
    if (!providerCadence && (descriptor->rate.num <= 0 || descriptor->rate.den <= 0))
    {
        return ctx.fail(OVSENSORS_API_INVALID_ARGUMENT, "authored rate must be positive, zero or unset");
    }

    auto sensor = std::make_unique<ProviderSensor>();
    // The authored rate is (numerator, denominator) Hz; unset samples every step.
    if (!providerCadence)
    {
        sensor->period = static_cast<double>(descriptor->rate.den) * g_kNanosecondsPerSecond /
                         static_cast<double>(descriptor->rate.num);
    }
    if (descriptor->start.den < 0 || (descriptor->start.den == 0 && descriptor->start.num != 0))
    {
        return ctx.fail(OVSENSORS_API_INVALID_ARGUMENT, "authored start must have a positive denominator or be unset");
    }
    if (descriptor->start.den > 0)
    {
        sensor->start = static_cast<double>(descriptor->start.num) * g_kNanosecondsPerSecond /
                        static_cast<double>(descriptor->start.den);
    }
    sensor->nextSample = firstSampleAfter(*sensor, ctx.clock.time);
    SensorSpec spec;
    spec.product = toString(descriptor->product);
    spec.sources.reserve(descriptor->source_count);
    for (std::size_t i = 0; i < descriptor->source_count; ++i)
    {
        spec.sources.push_back(toString(descriptor->sources[i]));
    }
    try
    {
        sensor->instance = model->create(ctx.context, spec);
    }
    catch (const std::bad_alloc&)
    {
        throw;
    }
    catch (const isaacsim::common::interfaces::StatusError& error)
    {
        return ctx.fail(error.getStatus().code == isaacsim::common::interfaces::StatusCode::eInvalidArgument ?
                            OVSENSORS_API_INVALID_ARGUMENT :
                            OVSENSORS_API_OP_FAILED,
                        error.what());
    }
    catch (const std::exception& error)
    {
        return ctx.fail(OVSENSORS_API_OP_FAILED, error.what());
    }
    if (sensor->instance == nullptr)
    {
        return ctx.fail(OVSENSORS_API_INTERNAL, "the sensor model returned no sensor");
    }

    auto* key = reinterpret_cast<ovsensors_provider_sensor_t*>(sensor.get());
    // Reserved first, so the insertion below can fail only before it takes the sensor.
    ctx.sensors.reserve(ctx.sensors.size() + 1);
    ctx.sensors.emplace(key, std::move(sensor));
    *outSensor = key;
    return OVSENSORS_API_SUCCESS;
}

// Check a step's arguments and resolve its sensors and the clock at its end; fails before any effect.
ovsensors_api_status_t resolveSensors(Context& ctx,
                                      const ovsensors_provider_step_desc_t* step,
                                      std::vector<Stepped>* stepped,
                                      ClockReading* end)
{
    if (!ctx.attached)
    {
        return ctx.fail(OVSENSORS_API_OP_FAILED, "provider is not attached to a stage");
    }
    if (ctx.resetRequired)
    {
        return ctx.fail(OVSENSORS_API_RESET_REQUIRED,
                        "an earlier step failed after its sensors computed; reset the provider before stepping it");
    }
    if (!std::isfinite(step->delta_time) || !(step->delta_time > 0.0))
    {
        return ctx.fail(OVSENSORS_API_OP_FAILED, "step delta must be finite and positive");
    }
    // The clock counts whole nanoseconds of simulation time, which a step must not take past the range of int64. A step
    // shorter than half a nanosecond can leave its time where it was: it then lasts zero nanoseconds.
    const std::optional<ClockReading> advanced = advance(ctx.clock, step->delta_time);
    if (!advanced)
    {
        return ctx.fail(OVSENSORS_API_OP_FAILED, "the step would take the clock past 292 years of nanoseconds");
    }
    *end = *advanced;
    if (step->sensor_count > 0 && step->sensors == nullptr)
    {
        return ctx.fail(OVSENSORS_API_INVALID_HANDLE, "a nonzero sensor count requires sensors");
    }

    stepped->reserve(step->sensor_count);
    std::unordered_set<ovsensors_provider_sensor_t*> seen;
    for (std::size_t i = 0; i < step->sensor_count; ++i)
    {
        const auto found = ctx.sensors.find(step->sensors[i]);
        if (found == ctx.sensors.end() || !seen.insert(step->sensors[i]).second)
        {
            return ctx.fail(OVSENSORS_API_INVALID_HANDLE, "unknown or repeated sensor in step");
        }
        stepped->push_back(Stepped{ found->second.get(), {}, {} });
        stepped->back().group.sensor = step->sensors[i];
    }
    return OVSENSORS_API_SUCCESS;
}

// Run a sensor's compute, which reads the sensor's bodies as of the engine's latest state, so this is the one time a
// step's inputs are read; a late fetch does not read them again. Returns the failure message, empty on success.
std::string runSensor(Sensor& sensor, isaacsim::common::interfaces::Duration elapsed, std::optional<Sample>* sample)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.sensors.physics.providers");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "PhysicsProvider.runSensor");

    try
    {
        *sample = sensor.compute(elapsed);
        return {};
    }
    catch (const std::bad_alloc&)
    {
        throw;
    }
    catch (const std::exception& error)
    {
        return error.what()[0] != '\0' ? error.what() : "sensor failed";
    }
    catch (...)
    {
        return "sensor failed with an unknown exception";
    }
}

// What a step is at: its index, the clock at its end, and its length, in nanoseconds of simulation time.
struct StepTiming
{
    std::uint64_t index = 0;
    ClockReading end{};
    isaacsim::common::interfaces::Duration elapsed{};
};

// Compute one sensor's sample on the sensor itself, advancing its schedule. Leaves a frame (a sample, or an invalid
// one) in ``entry`` when a sample is due, or an error when the sensor failed. Sets ``computed`` before the sensor
// changes. Throws only std::bad_alloc.
void computeSensor(Stepped& entry, const StepTiming& timing, bool* computed)
{
    ProviderSensor& sensor = *entry.sensor;
    const bool due = sampleDue(&sensor.nextSample, sensor, timing.end.time);
    const bool everyStep = sensor.instance->needsEveryStep();
    // A sensor that needs no step but the ones that are due reads nothing and keeps nothing in between.
    if (!due && !everyStep)
    {
        return;
    }
    *computed = true;
    // A sensor with history only continues from the immediately preceding step: a sensor left out of a step loses its
    // history.
    if (everyStep && sensor.lastStep + 1 != timing.index)
    {
        sensor.instance->reset();
    }
    std::optional<Sample> sample;
    entry.group.error = runSensor(*sensor.instance, timing.elapsed, &sample);
    if (entry.group.error.empty())
    {
        sensor.lastStep = timing.index;
        if (!due)
        {
            return;
        }
        const bool valid = sample.has_value();
        Sample output;
        std::size_t sampled = 0;
        try
        {
            output = valid ? std::move(*sample) : sensor.instance->invalidSample();
            // A valid sample publishes each output that the sensor declares, as its invalid sample holds them, and that
            // the sample lacks, as invalid; one with no output at all fails.
            sampled = output.tensors.size();
            const auto lacks = [&](const std::string& name)
            {
                return std::none_of(output.tensors.begin(), output.tensors.begin() + static_cast<std::ptrdiff_t>(sampled),
                                    [&](const SampleTensor& tensor) { return tensor.name == name; });
            };
            if (valid && sampled > 0 &&
                (!sensor.declared || std::any_of(sensor.declared->begin(), sensor.declared->end(), lacks)))
            {
                Sample placeholders = sensor.instance->invalidSample();
                sensor.declared.emplace();
                for (SampleTensor& tensor : placeholders.tensors)
                {
                    sensor.declared->push_back(tensor.name);
                    if (lacks(tensor.name))
                    {
                        output.tensors.push_back(std::move(tensor));
                    }
                }
            }
        }
        catch (const std::bad_alloc&)
        {
            throw;
        }
        catch (const std::exception& error)
        {
            entry.group.error = error.what()[0] != '\0' ? error.what() : "sensor failed";
        }
        catch (...)
        {
            entry.group.error = "sensor failed with an unknown exception";
        }
        if (entry.group.error.empty())
        {
            entry.group.error = checkSample(output);
        }
        if (entry.group.error.empty())
        {
            entry.payload = std::make_shared<Payload>(std::move(output));
            entry.group.hasFrame = true;
            entry.group.valid = valid;
            entry.group.validOutputs = valid ? sampled : 0;
            for (const SampleTensor& tensor : entry.payload->sample.tensors)
            {
                entry.group.outputs.push_back(tensor.name);
            }
            return;
        }
    }
    // The next step cannot continue from a missing one.
    sensor.instance->reset();
    sensor.lastStep = 0;
}

// Publish a computed step and return its operation id. Everything that can throw happens before the clock and the
// operations change, so a failure leaves no operation behind.
ovsensors_op_id_t publishStep(Context& ctx,
                              const std::vector<Stepped>& stepped,
                              const StepTiming& timing,
                              std::uint64_t handles)
{
    auto operation = std::make_unique<Operation>();
    operation->endTime = timing.end.time;
    operation->groups.reserve(stepped.size());
    for (const Stepped& entry : stepped)
    {
        operation->groups.push_back(entry.group);
    }

    const std::uint64_t newOpId = ctx.nextOpId + 1;
    std::vector<std::uint64_t> registered;
    try
    {
        for (const Stepped& entry : stepped)
        {
            if (entry.payload)
            {
                for (std::size_t tensor = 0; tensor < entry.group.outputs.size(); ++tensor)
                {
                    const std::uint64_t handle = entry.group.firstOutputHandle + tensor;
                    ctx.payloads.emplace(handle, OutputData{ entry.payload, tensor });
                    registered.push_back(handle);
                }
            }
        }
        ctx.operations.emplace(newOpId, std::move(operation));
    }
    catch (...)
    {
        for (const std::uint64_t handle : registered)
        {
            ctx.payloads.erase(handle);
        }
        throw;
    }
    ctx.clock = timing.end;
    ctx.steps = timing.index;
    ctx.nextOpId = newOpId;
    ctx.nextHandle += handles;
    return newOpId;
}

// Fail a step that failed as a whole after its sensors started computing. They compute in place, so their state may
// already be a step ahead of the clock, which the step does not advance: the provider needs a reset, and refuses to
// step until it gets one.
ovsensors_api_status_t requireReset(Context& ctx, std::string_view cause) noexcept
{
    ctx.resetRequired = true;
    try
    {
        return ctx.fail(OVSENSORS_API_RESET_REQUIRED, std::string("the step failed after its sensors computed (") +
                                                          std::string(cause) +
                                                          "); reset the provider before stepping it");
    }
    catch (...)
    {
        return ctx.fail(OVSENSORS_API_RESET_REQUIRED, "the step failed after its sensors computed");
    }
}

// Step the given sensors: compute each sample on its sensor, and queue the results.
ovsensors_api_status_t stepSensors(Context& ctx, const ovsensors_provider_step_desc_t* step, ovsensors_op_id_t* opId)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.sensors.physics.providers");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "PhysicsProvider.step");
    std::vector<Stepped> stepped;
    ClockReading end{};
    if (const ovsensors_api_status_t status = resolveSensors(ctx, step, &stepped, &end); status != OVSENSORS_API_SUCCESS)
    {
        return status;
    }
    // The step's length is the difference of two clock times, each rounded once, so the lengths do not add up errors:
    // steps of 1/120 s last 8333333 or 8333334 ns.
    const StepTiming timing{ ctx.steps + 1, end, end.time - ctx.clock.time };

    // A sensor that fails alone fails its own group. Anything that fails the whole step, which is only running out of
    // memory, asks for a reset once a sensor has started computing; before that, the step changed nothing.
    bool computed = false;
    try
    {
        const std::uint64_t firstHandle = ctx.nextHandle + 1;
        std::uint64_t handles = 0;
        for (Stepped& entry : stepped)
        {
            computeSensor(entry, timing, &computed);
            if (entry.group.hasFrame)
            {
                // One handle per output of the frame.
                entry.group.firstOutputHandle = firstHandle + handles;
                handles += entry.group.outputs.size();
            }
        }
        *opId = publishStep(ctx, stepped, timing, handles);
        return OVSENSORS_API_SUCCESS;
    }
    catch (const std::bad_alloc&)
    {
        return computed ? requireReset(ctx, "out of memory") : ctx.fail(OVSENSORS_API_OUT_OF_MEMORY, "out of memory");
    }
    catch (const std::exception& error)
    {
        return computed ? requireReset(ctx, error.what()) : ctx.fail(OVSENSORS_API_INTERNAL, error.what());
    }
    catch (...)
    {
        return computed ? requireReset(ctx, "unknown exception") : ctx.fail(OVSENSORS_API_INTERNAL, "unknown exception");
    }
}

// Return a step's per-sensor results; they were computed at step time, so this never waits.
ovsensors_api_status_t fetchResultSet(Context& ctx, ovsensors_op_id_t opId, ovsensors_provider_result_set_t* outResults)
{
    const auto found = ctx.operations.find(opId);
    if (found == ctx.operations.end())
    {
        return ctx.fail(OVSENSORS_API_INVALID_HANDLE, "unknown operation");
    }
    Operation& operation = *found->second;
    if (!operation.fetched)
    {
        // All results were computed when the step was taken, so a fetch never waits.
        std::vector<ovsensors_provider_sensor_result_t> results(operation.groups.size());
        std::vector<ovsensors_provider_frame_t> frames;
        std::vector<ovsensors_provider_output_t> outputs;
        std::vector<std::size_t> firstOutput; // per frame, the index in `outputs` of its first output
        for (std::size_t i = 0; i < operation.groups.size(); ++i)
        {
            const GroupData& data = operation.groups[i];
            if (data.hasFrame)
            {
                firstOutput.push_back(outputs.size());
                const double endTime = toSeconds(operation.endTime);
                frames.push_back({ endTime, endTime, nullptr, data.outputs.size() });
                for (std::size_t tensor = 0; tensor < data.outputs.size(); ++tensor)
                {
                    outputs.push_back({ view(data.outputs[tensor]),
                                        tensor < data.validOutputs ? OVSENSORS_OUTPUT_VALID : OVSENSORS_OUTPUT_INVALID,
                                        data.firstOutputHandle + tensor });
                }
            }
        }
        // Freeze: the vectors have stopped growing, so interior pointers are stable.
        std::size_t nextFrame = 0;
        for (std::size_t i = 0; i < operation.groups.size(); ++i)
        {
            const GroupData& data = operation.groups[i];
            ovsensors_provider_sensor_result_t& group = results[i];
            group.sensor = data.sensor;
            if (!data.error.empty())
            {
                group.status = OVSENSORS_API_OP_FAILED;
                group.error_message = { data.error.data(), cappedLength(data.error) };
            }
            else
            {
                group.status = OVSENSORS_API_SUCCESS;
                group.error_message = { nullptr, 0 };
                if (data.hasFrame)
                {
                    frames[nextFrame].outputs = &outputs[firstOutput[nextFrame]];
                    group.frames = &frames[nextFrame];
                    group.frame_count = 1;
                    ++nextFrame;
                }
            }
        }
        operation.results = std::move(results);
        operation.frames = std::move(frames);
        operation.outputs = std::move(outputs);
        operation.fetched = true;
    }
    outResults->groups = operation.results.empty() ? nullptr : operation.results.data();
    outResults->group_count = operation.results.size();
    return OVSENSORS_API_SUCCESS;
}

// Expose one output's tensor as a mapping that keeps its payload alive until unmapped.
ovsensors_api_status_t mapOutput(Context& ctx,
                                 std::uint64_t outputHandle,
                                 const ovsensors_map_output_description_t* description,
                                 ovsensors_provider_mapped_t* outMapped)
{
    // Payloads are CPU memory: the default placement is the CPU, and a CUDA request is not served.
    const ovsensors_map_device_type_t deviceType =
        description == nullptr ? OVSENSORS_MAP_DEVICE_TYPE_DEFAULT : description->device_type;
    if (deviceType != OVSENSORS_MAP_DEVICE_TYPE_DEFAULT && deviceType != OVSENSORS_MAP_DEVICE_TYPE_CPU)
    {
        return ctx.fail(
            deviceType == OVSENSORS_MAP_DEVICE_TYPE_CUDA || deviceType == OVSENSORS_MAP_DEVICE_TYPE_CUDA_ARRAY ?
                OVSENSORS_API_NOT_SUPPORTED :
                OVSENSORS_API_INVALID_ARGUMENT,
            "the physics provider serves its tensors on the CPU only");
    }
    const auto found = ctx.payloads.find(outputHandle);
    if (found == ctx.payloads.end())
    {
        return ctx.fail(OVSENSORS_API_INVALID_HANDLE, "unknown output");
    }
    auto mapping = std::make_unique<Mapping>();
    mapping->payload = found->second.payload;
    const Payload& payload = *mapping->payload;
    const std::size_t tensor = found->second.tensor;
    // The output's one tensor has the output's name.
    const std::string& name = payload.sample.tensors[tensor].name;
    // The tensor has no description.
    mapping->tensor = ovsensors_tensor_t{ view(name), &payload.tensors[tensor], ovx_string_t{ nullptr, 0 } };
    const std::uint64_t mapHandle = ctx.nextHandle + 1;
    const ovsensors_tensor_t* tensors = &mapping->tensor;
    ctx.mappings.emplace(mapHandle, std::move(mapping));
    ctx.nextHandle = mapHandle;
    *outMapped = {};
    outMapped->tensors = tensors;
    outMapped->tensor_count = 1;
    outMapped->provider_map_handle = mapHandle;
    outMapped->status = OVSENSORS_EVENT_COMPLETED;
    outMapped->name = view(name);
    return OVSENSORS_API_SUCCESS;
}

// End a mapping.
ovsensors_api_status_t unmapOutput(Context& ctx, std::uint64_t mapHandle)
{
    // Payloads are CPU memory with no asynchronous reader, so there is nothing to wait for.
    if (ctx.mappings.erase(mapHandle) == 0)
    {
        return ctx.fail(OVSENSORS_API_INVALID_HANDLE, "unknown mapping");
    }
    return OVSENSORS_API_SUCCESS;
}

// Retire a step's operation; live mappings keep their own payloads.
ovsensors_api_status_t releaseResultSet(Context& ctx, ovsensors_op_id_t opId)
{
    const auto found = ctx.operations.find(opId);
    if (found == ctx.operations.end())
    {
        return ctx.fail(OVSENSORS_API_INVALID_HANDLE, "unknown operation");
    }
    // A live mapping keeps its own reference to its payload, so it outlives this.
    for (const GroupData& group : found->second->groups)
    {
        if (group.hasFrame)
        {
            for (std::size_t tensor = 0; tensor < group.outputs.size(); ++tensor)
            {
                ctx.payloads.erase(group.firstOutputHandle + tensor);
            }
        }
    }
    ctx.operations.erase(found);
    return OVSENSORS_API_SUCCESS;
}

// Restart the clock at ``time`` and every sensor's history, which ends a required reset; refuses while any operation or
// mapping is alive.
ovsensors_api_status_t reset(Context& ctx, double seconds)
{
    const std::optional<isaacsim::common::interfaces::Duration> time = toNanoseconds(seconds);
    if (!time)
    {
        return ctx.fail(OVSENSORS_API_OP_FAILED, "reset time must be finite and within 292 years of zero");
    }
    if (!ctx.operations.empty() || !ctx.mappings.empty())
    {
        return ctx.fail(OVSENSORS_API_OP_FAILED, "reset requires every operation and mapping to be gone");
    }
    ctx.clock = ClockReading{ *time, 0.0, 0.0, *time };
    for (auto& [handle, sensor] : ctx.sensors)
    {
        sensor->instance->reset();
        sensor->lastStep = 0;
        sensor->nextSample = firstSampleAfter(*sensor, *time);
    }
    ctx.resetRequired = false;
    return OVSENSORS_API_SUCCESS;
}

// Destroy a sensor and release its sensor; refuses while a live operation still refers to it.
ovsensors_api_status_t destroySensor(Context& ctx, ovsensors_provider_sensor_t* sensor)
{
    const auto found = ctx.sensors.find(sensor);
    if (found == ctx.sensors.end())
    {
        return ctx.fail(OVSENSORS_API_INVALID_HANDLE, "unknown sensor");
    }
    for (const auto& [id, operation] : ctx.operations)
    {
        for (const GroupData& group : operation->groups)
        {
            if (group.sensor == sensor)
            {
                return ctx.fail(OVSENSORS_API_BUSY, "sensor is still referenced by a live operation");
            }
        }
    }
    ctx.sensors.erase(found);
    return OVSENSORS_API_SUCCESS;
}

} // namespace ops

/*
 * The slots: the functions that go into the vtable (g_kVtable). Each checks its C arguments, then runs its operation
 * from ops through runOrFail, so no exception crosses the C boundary. claims and get_last_error only read the
 * context.
 */

void slotGetApiVersion(const ovsensors_provider_context_t* /*context*/,
                       std::uint32_t* outMajor,
                       std::uint32_t* outMinor,
                       std::uint32_t* outPatch)
{
    if (outMajor != nullptr)
    {
        *outMajor = OVSENSORS_VERSION_MAJOR;
    }
    if (outMinor != nullptr)
    {
        *outMinor = OVSENSORS_VERSION_MINOR;
    }
    if (outPatch != nullptr)
    {
        *outPatch = OVSENSORS_VERSION_PATCH;
    }
}

const ovsensors_provider_claims_t* slotClaims(const ovsensors_provider_context_t* context)
{
    return context == nullptr ? nullptr : &context->claims;
}

ovx_string_t slotGetLastError(const ovsensors_provider_context_t* context)
{
    return context == nullptr ? ovx_string_t{ nullptr, 0 } : view(context->lastError);
}

ovsensors_api_status_t slotAttachOvstage(ovsensors_provider_context_t* context, ovstage_instance_t* stage)
{
    if (context == nullptr || stage == nullptr)
    {
        return OVSENSORS_API_INVALID_ARGUMENT;
    }
    return runOrFail(*context, ops::attach);
}

ovsensors_api_status_t slotDetachOvstage(ovsensors_provider_context_t* context)
{
    if (context == nullptr)
    {
        return OVSENSORS_API_INVALID_ARGUMENT;
    }
    return runOrFail(*context, ops::detach);
}

ovsensors_api_status_t slotCreateSensor(ovsensors_provider_context_t* context,
                                        const ovsensors_descriptor_t* descriptor,
                                        ovstage_ordinal_t /*snapshotOrdinal*/,
                                        ovsensors_provider_sensor_t** outSensor)
{
    if (context == nullptr || descriptor == nullptr || outSensor == nullptr)
    {
        return OVSENSORS_API_INVALID_ARGUMENT;
    }
    return runOrFail(*context, ops::createSensor, descriptor, outSensor);
}

ovsensors_enqueue_result_t slotStep(ovsensors_provider_context_t* context, const ovsensors_provider_step_desc_t* step)
{
    if (context == nullptr || step == nullptr)
    {
        return { OVSENSORS_API_INVALID_ARGUMENT, OVSENSORS_INVALID_OP_ID };
    }
    ovsensors_op_id_t opId = OVSENSORS_INVALID_OP_ID;
    const ovsensors_api_status_t status = runOrFail(*context, ops::stepSensors, step, &opId);
    if (status != OVSENSORS_API_SUCCESS)
    {
        return { status, OVSENSORS_INVALID_OP_ID };
    }
    return { OVSENSORS_API_SUCCESS, opId };
}

ovsensors_api_status_t slotFetchResultSet(ovsensors_provider_context_t* context,
                                          ovsensors_op_id_t opId,
                                          ovsensors_timeout_ns_t /*timeout*/,
                                          ovsensors_provider_result_set_t* outResults)
{
    if (context == nullptr || outResults == nullptr)
    {
        return OVSENSORS_API_INVALID_ARGUMENT;
    }
    return runOrFail(*context, ops::fetchResultSet, opId, outResults);
}

ovsensors_api_status_t slotMapOutput(ovsensors_provider_context_t* context,
                                     std::uint64_t outputHandle,
                                     const ovsensors_map_output_description_t* description,
                                     ovsensors_timeout_ns_t /*timeout*/,
                                     ovsensors_provider_mapped_t* outMapped)
{
    // Every non-success result leaves a supplied output zeroed, whichever way it fails, a refused context included.
    if (outMapped != nullptr)
    {
        *outMapped = {};
    }
    if (context == nullptr || outMapped == nullptr)
    {
        return OVSENSORS_API_INVALID_ARGUMENT;
    }
    return runOrFail(*context, ops::mapOutput, outputHandle, description, outMapped);
}

ovsensors_api_status_t slotUnmapOutput(ovsensors_provider_context_t* context,
                                       std::uint64_t mapHandle,
                                       ovsensors_cuda_sync_t /*consumerDone*/)
{
    if (context == nullptr)
    {
        return OVSENSORS_API_INVALID_ARGUMENT;
    }
    return runOrFail(*context, ops::unmapOutput, mapHandle);
}

ovsensors_api_status_t slotReleaseResultSet(ovsensors_provider_context_t* context, ovsensors_op_id_t opId)
{
    if (context == nullptr)
    {
        return OVSENSORS_API_INVALID_ARGUMENT;
    }
    return runOrFail(*context, ops::releaseResultSet, opId);
}

ovsensors_api_status_t slotReset(ovsensors_provider_context_t* context, double time, ovsensors_timeout_ns_t /*timeout*/)
{
    if (context == nullptr)
    {
        return OVSENSORS_API_INVALID_ARGUMENT;
    }
    return runOrFail(*context, ops::reset, time);
}

ovsensors_api_status_t slotDestroySensor(ovsensors_provider_context_t* context, ovsensors_provider_sensor_t* sensor)
{
    if (context == nullptr || sensor == nullptr)
    {
        return OVSENSORS_API_INVALID_ARGUMENT;
    }
    return runOrFail(*context, ops::destroySensor, sensor);
}

const ovsensors_provider_vtable_t g_kVtable = {
    slotGetApiVersion,    slotClaims, slotGetLastError,   slotAttachOvstage, slotDetachOvstage,
    slotCreateSensor,     slotStep,   slotFetchResultSet, slotMapOutput,     slotUnmapOutput,
    slotReleaseResultSet, slotReset,  slotDestroySensor,
};

} // namespace

namespace isaacsim
{
namespace sensors
{
namespace physics
{
namespace providers
{

ovsensors_api_status_t details::createProviderWithDiagnostic(std::shared_ptr<common::interfaces::IContext> context,
                                                             const ProviderConfig& config,
                                                             ovsensors_provider_t* outProvider,
                                                             std::string& diagnostic)
{
    try
    {
        ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.sensors.physics.providers");
        ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "PhysicsProvider.create");
        const auto invalid = [&diagnostic](std::string reason)
        {
            diagnostic = std::move(reason);
            return OVSENSORS_API_INVALID_ARGUMENT;
        };
        if (!outProvider)
        {
            return invalid("missing provider output");
        }
        if (config.models.empty())
        {
            return invalid("no sensor models");
        }
        auto ctx = std::make_unique<Context>();
        ctx->config = config;
        ctx->schemaIds.reserve(config.models.size());
        std::unordered_set<std::string_view> schemas;
        for (const auto& model : ctx->config.models)
        {
            if (!model)
            {
                return invalid("a sensor model is missing");
            }
            const std::string& schema = model->schema();
            if (schema.empty())
            {
                return invalid("a sensor model has an empty schema");
            }
            if (!schemas.insert(schema).second)
            {
                return invalid("two sensor models serve the " + schema + " schema");
            }
            ctx->schemaIds.push_back(view(schema));
        }
        ctx->claims = { view(ctx->config.name), ctx->schemaIds.data(), ctx->schemaIds.size() };
        ctx->context = std::move(context);
        *outProvider = { &g_kVtable, ctx.release() };
        return OVSENSORS_API_SUCCESS;
    }
    catch (const std::bad_alloc&)
    {
        return OVSENSORS_API_OUT_OF_MEMORY;
    }
    catch (...)
    {
        return OVSENSORS_API_INTERNAL;
    }
}

void details::bindProvider(ovsensors_provider_t provider,
                           std::shared_ptr<common::interfaces::IContext> context,
                           const std::string& name)
{
    auto& ctx = *provider.context;
    if (!ctx.context)
    {
        ctx.context = std::move(context);
    }
    if (ctx.config.name.empty())
    {
        ctx.config.name = name;
        ctx.claims.name = view(ctx.config.name);
    }
}

ovsensors_api_status_t details::destroyProvider(ovsensors_provider_t* provider) noexcept
{
    if (provider == nullptr || provider->context == nullptr)
    {
        return OVSENSORS_API_SUCCESS;
    }
    if (provider->vtable != &g_kVtable)
    {
        return OVSENSORS_API_INVALID_ARGUMENT;
    }
    delete provider->context;
    *provider = {};
    return OVSENSORS_API_SUCCESS;
}

} // namespace providers
} // namespace physics
} // namespace sensors
} // namespace isaacsim
