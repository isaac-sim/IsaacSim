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

#include "FaultInjection.hpp"

#include <ovsensors/ovsensors_types.h>

#include <chrono>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace sensors
{
namespace participant
{
namespace
{

/** The producer error of an output that an eMapProducerFailed step maps. */
constexpr char g_kProducerError[] = "injected: the producer failed";

/** The wrapper's state behind its context handle. */
struct Faulty
{
    ovsensors_provider_t inner{};
    void (*destroyInner)(ovsensors_provider_t) = nullptr;
    std::map<uint64_t, Fault> faults; // by step call
    std::map<uint64_t, ResetFault> resetFaults; // by reset call
    std::shared_ptr<std::vector<double>> resetLog; // receives the time of every reset call, when set
    std::shared_ptr<SlotFaults> cleanup; // fails cleanup calls, when set
    uint64_t stepCalls = 0;
    uint64_t resetCalls = 0;
    std::map<ovsensors_op_id_t, Fault> operations; // injected faults pending on enqueued steps
    std::map<ovsensors_op_id_t, int> stalls; // eFetchStall steps: fetches left to time out
    ovsensors_api_status_t failMaps = OVSENSORS_API_SUCCESS; // how the latest step's outputs fail to map, if they do
    std::optional<Fault> alterMaps{}; // how the latest step's outputs are altered once mapped, if they are
    // The tensors of each live eMapTwoTensors mapping, by its map handle: each stays where it is until an unmap
    // consumes that handle, as ovsensors requires of a mapping's descriptors.
    std::map<std::uint64_t, std::vector<ovsensors_tensor_t>> doubled{};
    std::string error;
    bool ownError = false; // whether the last failure was injected rather than the inner provider's
};

Faulty& self(const ovsensors_provider_context_t* context)
{
    return *reinterpret_cast<Faulty*>(const_cast<ovsensors_provider_context_t*>(context));
}

ovsensors_provider_context_t* inner(const ovsensors_provider_context_t* context)
{
    Faulty& faulty = self(context);
    faulty.ownError = false;
    return faulty.inner.context;
}

const ovsensors_provider_vtable_t& innerSlots(const ovsensors_provider_context_t* context)
{
    return *self(context).inner.vtable;
}

ovsensors_api_status_t inject(const ovsensors_provider_context_t* context,
                              ovsensors_api_status_t status,
                              const char* message)
{
    Faulty& faulty = self(context);
    faulty.error = message;
    faulty.ownError = true;
    return status;
}

/** The next status injected into a cleanup slot of the provider, if any is left. */
std::optional<ovsensors_api_status_t> injected(const ovsensors_provider_context_t* context,
                                               std::deque<ovsensors_api_status_t> SlotFaults::*slot)
{
    SlotFaults* faults = self(context).cleanup.get();
    if (!faults || (faults->*slot).empty())
    {
        return std::nullopt;
    }
    const ovsensors_api_status_t status = (faults->*slot).front();
    (faults->*slot).pop_front();
    return status;
}

const ovsensors_provider_vtable_t g_kVtable{
    [](const ovsensors_provider_context_t* context, uint32_t* major, uint32_t* minor, uint32_t* patch)
    { innerSlots(context).get_api_version(self(context).inner.context, major, minor, patch); },
    [](const ovsensors_provider_context_t* context) { return innerSlots(context).claims(self(context).inner.context); },
    [](const ovsensors_provider_context_t* context) -> ovx_string_t
    {
        const Faulty& faulty = self(context);
        if (faulty.ownError)
        {
            return { faulty.error.data(), faulty.error.size() };
        }
        return faulty.inner.vtable->get_last_error(faulty.inner.context);
    },
    [](ovsensors_provider_context_t* context, ovstage_instance_t* stage)
    { return innerSlots(context).attach_ovstage(inner(context), stage); },
    [](ovsensors_provider_context_t* context) { return innerSlots(context).detach_ovstage(inner(context)); },
    [](ovsensors_provider_context_t* context,
       const ovsensors_descriptor_t* descriptor,
       ovstage_ordinal_t ordinal,
       ovsensors_provider_sensor_t** out)
    {
        if (const auto status = injected(context, &SlotFaults::create))
        {
            *out = nullptr;
            return inject(context, *status, "injected: the create failed");
        }
        return innerSlots(context).create_sensor(inner(context), descriptor, ordinal, out);
    },
    [](ovsensors_provider_context_t* context, const ovsensors_provider_step_desc_t* step) -> ovsensors_enqueue_result_t
    {
        Faulty& faulty = self(context);
        auto found = faulty.faults.find(++faulty.stepCalls);
        faulty.failMaps = OVSENSORS_API_SUCCESS;
        faulty.alterMaps.reset();
        if (found != faulty.faults.end())
        {
            switch (found->second)
            {
            case Fault::eMapProducerFailed:
            case Fault::eMapPending:
            case Fault::eMapCudaWait:
            case Fault::eMapTwoTensors:
                faulty.alterMaps = found->second;
                break;
            case Fault::eMapFailed:
                faulty.failMaps = OVSENSORS_API_OP_FAILED;
                break;
            case Fault::eMapInternal:
                faulty.failMaps = OVSENSORS_API_INTERNAL;
                break;
            case Fault::eMapResetRequired:
                faulty.failMaps = OVSENSORS_API_RESET_REQUIRED;
                break;
            case Fault::eMapInvalidArgument:
                faulty.failMaps = OVSENSORS_API_INVALID_ARGUMENT;
                break;
            default:
                break;
            }
        }
        if (found != faulty.faults.end() && found->second == Fault::eStepReset)
        {
            return { inject(context, OVSENSORS_API_RESET_REQUIRED, "injected: time is inconsistent"),
                     OVSENSORS_INVALID_OP_ID };
        }
        const ovsensors_enqueue_result_t enqueued = innerSlots(context).step(inner(context), step);
        if (found != faulty.faults.end() && enqueued.status == OVSENSORS_API_SUCCESS)
        {
            faulty.operations[enqueued.op_index] = found->second;
            if (found->second == Fault::eFetchStall)
            {
                faulty.stalls[enqueued.op_index] = g_kStallFetches;
            }
        }
        return enqueued;
    },
    [](ovsensors_provider_context_t* context,
       ovsensors_op_id_t id,
       ovsensors_timeout_ns_t timeout,
       ovsensors_provider_result_set_t* out) -> ovsensors_api_status_t
    {
        Faulty& faulty = self(context);
        auto found = faulty.operations.find(id);
        if (found != faulty.operations.end())
        {
            switch (found->second)
            {
            case Fault::eFetchFailed:
            {
                // The provider did its work (sensor history advances), then fails to hand the results over.
                (void)innerSlots(context).fetch_result_set(inner(context), id, timeout, out);
                *out = {};
                return inject(context, OVSENSORS_API_OP_FAILED, "injected: the step failed");
            }
            case Fault::eFetchStall:
            {
                auto stall = faulty.stalls.find(id);
                if (stall != faulty.stalls.end() && stall->second > 0)
                {
                    --stall->second;
                    *out = {};
                    return inject(context, OVSENSORS_API_TIMEOUT, "injected: the step is stalled");
                }
                break;
            }
            case Fault::eFetchTimeout:
                faulty.operations.erase(found); // only the first fetch times out
                *out = {};
                return inject(context, OVSENSORS_API_TIMEOUT, "injected: the step is slow");
            case Fault::eMalformed:
            {
                const ovsensors_api_status_t fetched =
                    innerSlots(context).fetch_result_set(inner(context), id, timeout, out);
                if (fetched == OVSENSORS_API_SUCCESS)
                {
                    out->group_count = 0; // ovsensors requires one group per stepped sensor
                }
                return fetched;
            }
            case Fault::eFetchSlow:
                faulty.operations.erase(found); // only the first fetch is slow
                if (timeout < g_kSlowFetchNs)
                {
                    // A provider waits out the limit for results that come later.
                    std::this_thread::sleep_for(std::chrono::nanoseconds(timeout));
                    *out = {};
                    return inject(context, OVSENSORS_API_TIMEOUT, "injected: the step is slower than the limit");
                }
                std::this_thread::sleep_for(std::chrono::nanoseconds(g_kSlowFetchNs));
                break;
            case Fault::eStepReset:
            case Fault::eMapFailed:
            case Fault::eMapInternal:
            case Fault::eMapResetRequired:
            case Fault::eMapInvalidArgument:
            case Fault::eMapProducerFailed:
            case Fault::eMapPending:
            case Fault::eMapCudaWait:
            case Fault::eMapTwoTensors:
                break;
            }
        }
        return innerSlots(context).fetch_result_set(inner(context), id, timeout, out);
    },
    [](ovsensors_provider_context_t* context,
       uint64_t output,
       const ovsensors_map_output_description_t* description,
       ovsensors_timeout_ns_t timeout,
       ovsensors_provider_mapped_t* out) -> ovsensors_api_status_t
    {
        if (const ovsensors_api_status_t failure = self(context).failMaps; failure != OVSENSORS_API_SUCCESS)
        {
            *out = {};
            return inject(context, failure, "injected: buffer must be a raw resource");
        }
        const ovsensors_api_status_t mapped =
            innerSlots(context).map_output(inner(context), output, description, timeout, out);
        Faulty& faulty = self(context);
        if (mapped != OVSENSORS_API_SUCCESS || !faulty.alterMaps)
        {
            return mapped;
        }
        switch (*faulty.alterMaps)
        {
        case Fault::eMapProducerFailed:
            out->status = OVSENSORS_EVENT_FAILURE;
            out->error_message = { g_kProducerError, sizeof(g_kProducerError) - 1 };
            break;
        case Fault::eMapPending:
            out->status = OVSENSORS_EVENT_PENDING;
            break;
        case Fault::eMapCudaWait:
            out->cuda_sync.wait_event = 1;
            break;
        case Fault::eMapTwoTensors:
        {
            std::vector<ovsensors_tensor_t>& doubled = faulty.doubled[out->provider_map_handle];
            doubled.assign(out->tensors, out->tensors + out->tensor_count);
            doubled.insert(doubled.end(), out->tensors, out->tensors + out->tensor_count);
            out->tensors = doubled.data();
            out->tensor_count = doubled.size();
            break;
        }
        default:
            break;
        }
        return mapped;
    },
    [](ovsensors_provider_context_t* context, uint64_t map, ovsensors_cuda_sync_t done)
    {
        if (const auto status = injected(context, &SlotFaults::unmap))
        {
            return inject(context, *status, "injected: the unmap failed");
        }
        const ovsensors_api_status_t unmapped = innerSlots(context).unmap_output(inner(context), map, done);
        if (unmapped == OVSENSORS_API_SUCCESS)
        {
            self(context).doubled.erase(map);
        }
        return unmapped;
    },
    [](ovsensors_provider_context_t* context, ovsensors_op_id_t id)
    {
        const auto status = injected(context, &SlotFaults::release);
        // A provider that answers INVALID_HANDLE no longer knows the step, so it released it.
        if (status && *status != OVSENSORS_API_INVALID_HANDLE)
        {
            return inject(context, *status, "injected: the release failed");
        }
        self(context).operations.erase(id);
        self(context).stalls.erase(id);
        const ovsensors_api_status_t released = innerSlots(context).release_result_set(inner(context), id);
        return status ? inject(context, *status, "injected: the step was released already") : released;
    },
    [](ovsensors_provider_context_t* context, double time, ovsensors_timeout_ns_t timeout) -> ovsensors_api_status_t
    {
        Faulty& faulty = self(context);
        if (faulty.cleanup)
        {
            faulty.cleanup->create.clear();
        }
        if (faulty.resetLog)
        {
            faulty.resetLog->push_back(time);
        }
        auto found = faulty.resetFaults.find(++faulty.resetCalls);
        if (found != faulty.resetFaults.end())
        {
            switch (found->second)
            {
            case ResetFault::eTimeout:
                return inject(context, OVSENSORS_API_TIMEOUT, "injected: the reset is slow");
            case ResetFault::eSlow:
                if (timeout < g_kSlowResetNs)
                {
                    std::this_thread::sleep_for(std::chrono::nanoseconds(timeout));
                    return inject(context, OVSENSORS_API_TIMEOUT, "injected: the reset is slower than the limit");
                }
                std::this_thread::sleep_for(std::chrono::nanoseconds(g_kSlowResetNs));
                break;
            case ResetFault::eFailed:
                return inject(context, OVSENSORS_API_OP_FAILED, "injected: the reset failed");
            }
        }
        return innerSlots(context).reset(inner(context), time, timeout);
    },
    [](ovsensors_provider_context_t* context, ovsensors_provider_sensor_t* sensor)
    {
        if (self(context).cleanup)
        {
            ++self(context).cleanup->destroySensorCalls;
        }
        if (const auto status = injected(context, &SlotFaults::destroySensor))
        {
            return inject(context, *status, "injected: the destroy failed");
        }
        return innerSlots(context).destroy_sensor(inner(context), sensor);
    },
};

} // namespace

ovsensors_provider_t createFaultyProvider(ovsensors_provider_t inner,
                                          void (*destroyInner)(ovsensors_provider_t),
                                          std::map<uint64_t, Fault> faults,
                                          std::map<uint64_t, ResetFault> resetFaults,
                                          std::shared_ptr<std::vector<double>> resetLog,
                                          std::shared_ptr<SlotFaults> cleanup)
{
    auto* faulty = new Faulty{};
    faulty->inner = inner;
    faulty->destroyInner = destroyInner;
    faulty->faults = std::move(faults);
    faulty->resetFaults = std::move(resetFaults);
    faulty->resetLog = std::move(resetLog);
    faulty->cleanup = std::move(cleanup);
    return { &g_kVtable, reinterpret_cast<ovsensors_provider_context_t*>(faulty) };
}

void destroyFaultyProvider(ovsensors_provider_t provider)
{
    auto* faulty = reinterpret_cast<Faulty*>(provider.context);
    if (faulty->destroyInner)
    {
        faulty->destroyInner(faulty->inner);
    }
    delete faulty;
}

} // namespace participant
} // namespace sensors
} // namespace isaacsim
