// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "isaacsim/viewports/adapters/RendererOutput.hpp"

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/frames/Frame.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/viewports/manager/Frame.hpp>
#include <isaacsim/viewports/manager/ViewportManager.hpp>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
namespace isaacsim
{
namespace viewports
{
namespace adapters
{
namespace
{
namespace ci = common::interfaces;

/** Identity of a RenderVar's newest publication, and the time it was published when the context reports it. */
struct Publication
{
    common::frames::FrameMetadata identity;
    std::optional<ci::Timestamp> time;
};

// Before the first publication, a payload that exists must still be a list of frame arrays.
void checkUnpublishedPayload(const ci::IData& context, const std::string& renderVar, const std::string& attribute)
{
    auto payload = context.read(renderVar, attribute);
    if (!payload && !ci::details::isAbsent(payload.getError()) && payload.getError().code != ci::StatusCode::eOutOfRange)
    {
        throw ci::StatusError(payload.getError());
    }
    if (payload && !std::holds_alternative<ci::Values::ArrayList>(payload.getValue().getStorage()))
    {
        throw std::invalid_argument("Invalid runtime frame arrays");
    }
}

// Read the identity of the newest publication, or nothing when none is published or retained.
std::optional<Publication> readPublication(const ci::IData& context,
                                           const std::string& renderVar,
                                           const std::string& product)
{
    const auto metadataAttribute = common::frames::frameMetadataAttribute(product);
    auto timed = context.readWithTimestamps(ci::Query(ci::Paths(renderVar)), metadataAttribute);
    // Contexts without timestamps fall back to a current read of the identity alone.
    const auto metadata = timed ? ci::Result<ci::Values>(timed.getValue().values) :
                          timed.getError().code == ci::StatusCode::eNotSupported ?
                                  context.read(renderVar, metadataAttribute) :
                                  ci::Result<ci::Values>(ci::Unexpected(timed.getError()));
    if (!metadata)
    {
        const auto& error = metadata.getError();
        if (ci::details::isAbsent(error))
        {
            checkUnpublishedPayload(context, renderVar, common::frames::frameAttribute(product));
            return std::nullopt;
        }
        if (error.code == ci::StatusCode::eOutOfRange)
        {
            return std::nullopt;
        }
        throw ci::StatusError(error);
    }
    Publication publication;
    if (timed)
    {
        if (timed.getValue().timestamps.size() != 1)
        {
            throw std::invalid_argument("Invalid frame publication timestamps");
        }
        publication.time = timed.getValue().timestamps.front();
    }
    const auto* arrays = std::get_if<ci::Values::ArrayList>(&metadata.getValue().getStorage());
    if (!arrays || arrays->size() != 1)
    {
        throw std::invalid_argument("Invalid frame publication metadata");
    }
    publication.identity = common::frames::decodeFrameMetadata(arrays->front());
    return publication;
}

// Read the payload published at the given time, or nothing when it is no longer retained.
std::optional<ci::Values> readPayload(const ci::IData& context,
                                      const std::string& renderVar,
                                      const std::string& attribute,
                                      std::optional<ci::Timestamp> time)
{
    auto result = context.read(renderVar, attribute, time);
    if (!result && time && result.getError().code == ci::StatusCode::eOutOfRange)
    {
        // Initial-world publications have time zero even before the scheduler starts.
        // A current read is usable only if it still carries the exact sampled identity, which the caller checks.
        result = context.read(renderVar, attribute);
    }
    if (!result)
    {
        if (result.getError().code == ci::StatusCode::eOutOfRange)
        {
            return std::nullopt;
        }
        throw ci::StatusError(result.getError());
    }
    return std::move(result).getValue();
}
}

class RendererOutput::State
{
public:
    State(FrameReader read, DemandWriter demand, std::string memory)
        : memory(std::move(memory)), read(std::move(read)), demand(std::move(demand))
    {
    }
    mutable std::recursive_mutex lock;
    // Atomic so isClosed() can report it without waiting for a read that holds the lock.
    std::atomic<bool> closed{ false };
    uint32_t width = 1;
    uint32_t height = 1;
    std::string memory;
    FrameReader read;
    DemandWriter demand;
};
RendererOutput::RendererOutput(FrameReader read, DemandWriter demand, std::string memory)
    : m_state(std::make_unique<State>(std::move(read), std::move(demand), std::move(memory)))
{
}
RendererOutput::~RendererOutput() = default;
manager::Metadata RendererOutput::describe() const
{
    std::lock_guard<std::recursive_mutex> guard(m_state->lock);
    return { { "type", "image" }, { "memory", m_state->memory }, { "resize", bool(m_state->demand) } };
}
std::optional<manager::ViewportFrame> RendererOutput::readFrame()
{
    std::lock_guard<std::recursive_mutex> guard(m_state->lock);
    auto frame = !m_state->closed && m_state->read ? m_state->read() : std::nullopt;
    if (frame)
    {
        m_state->memory = frame->storage.memory;
    }
    return frame;
}
void RendererOutput::setDemand(bool visible, uint32_t width, uint32_t height)
{
    if (!width || !height || width > 8192 || height > 8192)
    {
        throw std::invalid_argument("Viewport dimensions " + std::to_string(width) + "x" + std::to_string(height) +
                                    " are outside [1, 8192]");
    }
    std::lock_guard<std::recursive_mutex> guard(m_state->lock);
    if (!m_state->closed && m_state->demand)
    {
        m_state->width = width;
        m_state->height = height;
        m_state->demand(visible, width, height);
    }
}
bool RendererOutput::isClosed() const
{
    return m_state->closed;
}
void RendererOutput::close()
{
    std::lock_guard<std::recursive_mutex> guard(m_state->lock);
    if (m_state->closed)
    {
        return;
    }
    m_state->closed = true;
    m_state->read = {};
    auto demand = std::exchange(m_state->demand, {});
    if (demand)
    {
        demand(false, m_state->width, m_state->height);
    }
}
manager::Metadata RendererOutput::describePreview(const std::string& sourceName, const std::string& sourceType)
{
    if (sourceType == "raw" &&
        (sourceName == "DepthSD" || sourceName == "DistanceToCameraSD" || sourceName == "DistanceToImagePlaneSD"))
    {
        return { { "data_type", "float" },
                 { "description", "Grayscale preview scaled to this frame's finite distance range" } };
    }
    if (sourceType == "raw" && sourceName == "NormalSD")
    {
        return { { "data_type", "normal3f" }, { "description", "Normals mapped from [-1, 1] to RGB" } };
    }
    return manager::Metadata::object();
}
common::array::Array RendererOutput::previewPixels(const manager::ViewportFrame& frame,
                                                   const std::string& sourceName,
                                                   const std::string& sourceType)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.viewports.adapters");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "RendererOutput.previewPixels");

    namespace ca = common::array;
    const auto raw = manager::readPixels(frame);
    const auto preview = describePreview(sourceName, sourceType);
    if (preview.empty())
    {
        return raw;
    }
    const auto pixels = raw.toDtype(ca::Dtype::Float32()).contiguous();
    const auto& shape = pixels.shape();
    const bool normal = preview.at("data_type") == "normal3f";
    if (normal ? (shape.ndim() != 3 || (shape[2] != 3 && shape[2] != 4)) :
                 (shape.ndim() != 2 && (shape.ndim() != 3 || shape[2] != 1)))
    {
        throw std::invalid_argument("Invalid preview pixel dimensions");
    }
    auto result = ca::empty(ca::Shape{ shape[0], shape[1], int64_t(3) }, ca::Dtype::Float32(), ca::Device::Cpu());
    const auto* values = static_cast<const float*>(pixels.data());
    auto* output = static_cast<float*>(result.data());
    const auto count = shape[0] * shape[1];
    const auto validDistance = [](float value)
    { return std::isfinite(value) && value > 0 && value < std::numeric_limits<float>::max(); };
    float near = std::numeric_limits<float>::max(), far = 0;
    if (!normal)
    {
        for (int64_t i = 0; i < count; ++i)
        {
            if (validDistance(values[i]))
            {
                near = std::min(near, values[i]);
                far = std::max(far, values[i]);
            }
        }
    }
    for (int64_t i = 0; i < count; ++i)
    {
        if (normal)
        {
            const auto* vector = values + i * shape[2];
            const bool valid = std::isfinite(vector[0]) && std::isfinite(vector[1]) && std::isfinite(vector[2]) &&
                               (vector[0] != 0 || vector[1] != 0 || vector[2] != 0);
            for (int channel = 0; channel < 3; ++channel)
            {
                output[i * 3 + channel] = valid ? vector[channel] * 0.5f + 0.5f : 0;
            }
        }
        else
        {
            const float value = validDistance(values[i]) ? (near == far ? 1 : 1 - (values[i] - near) / (far - near)) : 0;
            std::fill_n(output + i * 3, 3, value);
        }
    }
    return result;
}
class CameraOutput::State
{
public:
    std::shared_ptr<manager::ViewportConnection> output;
    CameraReader camera;
};
CameraOutput::CameraOutput(std::shared_ptr<manager::ViewportConnection> output, CameraReader camera)
    : RendererOutput(
          {}, [output](bool visible, uint32_t width, uint32_t height) { output->setDemand(visible, width, height); }),
      m_cameraState(std::make_unique<State>(State{ std::move(output), std::move(camera) }))
{
    if (!m_cameraState->output || !m_cameraState->camera)
    {
        throw std::invalid_argument("Camera output requires an image source and calibration reader");
    }
}
CameraOutput::~CameraOutput() = default;
std::optional<manager::ViewportFrame> CameraOutput::readFrame()
{
    std::lock_guard<std::recursive_mutex> guard(m_state->lock);
    auto frame = !m_state->closed ? m_cameraState->output->readFrame() : std::nullopt;
    if (frame)
    {
        frame->camera = m_cameraState->camera(*frame);
        manager::validateFrame(*frame);
        m_state->memory = frame->storage.memory;
    }
    return frame;
}
manager::Metadata CameraOutput::pickingCapabilities() const
{
    std::lock_guard<std::recursive_mutex> guard(m_state->lock);
    return m_state->closed ? ViewportConnection::pickingCapabilities() : m_cameraState->output->pickingCapabilities();
}
manager::Metadata CameraOutput::pick(const manager::Metadata& request)
{
    std::lock_guard<std::recursive_mutex> guard(m_state->lock);
    if (m_state->closed)
    {
        throw std::runtime_error("Camera output is closed");
    }
    return m_cameraState->output->pick(request);
}
void CameraOutput::close()
{
    std::lock_guard<std::recursive_mutex> guard(m_state->lock);
    if (m_state->closed)
    {
        return;
    }
    m_cameraState->camera = {};
    try
    {
        RendererOutput::close();
    }
    catch (...)
    {
        m_cameraState->output->close();
        throw;
    }
    m_cameraState->output->close();
}
class ContextOutput::State
{
public:
    std::shared_ptr<common::interfaces::IData> context;
    std::string renderVar;
    std::string product;
    std::optional<manager::ViewportFrame> cached;
};
ContextOutput::ContextOutput(std::shared_ptr<common::interfaces::IData> context, std::string renderVar, std::string product)
    : RendererOutput({}, {}, "native"),
      m_contextState(std::make_unique<State>(State{ std::move(context), std::move(renderVar), std::move(product), {} }))
{
    auto& state = *m_contextState;
    if (!state.context || state.renderVar.empty() || state.product.empty())
    {
        throw std::invalid_argument("Context, RenderVar and RenderProduct are required");
    }
    for (const auto& [path, attribute] : { std::make_pair(state.renderVar, std::string("sourceName")),
                                           std::make_pair(state.product, std::string("resolution")) })
    {
        auto value = state.context->read(path, attribute);
        if (!value)
        {
            throw common::interfaces::StatusError(value.getError());
        }
    }
}
void ContextOutput::selectRenderVar(std::string renderVar)
{
    if (renderVar.empty())
    {
        throw std::invalid_argument("A RenderVar is required");
    }
    std::lock_guard<std::recursive_mutex> guard(m_state->lock);
    m_contextState->renderVar = std::move(renderVar);
    m_contextState->cached.reset();
}
std::optional<manager::ViewportFrame> ContextOutput::readFrame()
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.viewports.adapters");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "ContextOutput.readFrame");

    std::lock_guard<std::recursive_mutex> guard(m_state->lock);
    if (m_state->closed)
    {
        return std::nullopt;
    }
    auto& state = *m_contextState;
    const auto attribute = common::frames::frameAttribute(state.product);
    const auto publication = readPublication(*state.context, state.renderVar, state.product);
    if (!publication)
    {
        return std::nullopt;
    }
    const auto& identity = publication->identity;
    if (state.cached && state.cached->generation == identity.generation && state.cached->frameId == identity.outputOrdinal)
    {
        return state.cached;
    }
    const auto payload = readPayload(*state.context, state.renderVar, attribute, publication->time);
    if (!payload)
    {
        return std::nullopt;
    }
    // Validates the layout and raises the producer's error for a failed output.
    auto pixels = common::frames::decodeFramePixels(*payload);
    const auto payloadIdentity =
        common::frames::decodeFrameMetadata(std::get<ci::Values::ArrayList>(payload->getStorage()).front());
    if (payloadIdentity.generation != identity.generation || payloadIdentity.outputOrdinal != identity.outputOrdinal)
    {
        return std::nullopt; // The application-stepped context advanced between the two reads.
    }
    manager::ViewportFrame frame;
    if (pixels.size())
    {
        frame.storage.pixels = std::move(pixels);
    }
    frame.storage.image = common::frames::decodeFrameImage(*payload);
    if (!frame.storage.pixels && !frame.storage.image)
    {
        return std::nullopt;
    }
    frame.storage.memory = frame.storage.pixels ? (frame.storage.pixels->device().isCuda() ? "cuda" : "cpu") : "gpu";
    frame.frameId = identity.outputOrdinal;
    frame.generation = identity.generation;
    frame.timeNanoseconds = identity.time;
    frame.inputOrdinal = identity.inputOrdinal;
    frame.outputOrdinal = identity.outputOrdinal;
    frame.captureId = identity.outputOrdinal;
    frame.source = state.product + ":" + state.renderVar;
    m_state->memory = frame.storage.memory;
    state.cached = frame;
    return frame;
}

ContextOutput::~ContextOutput()
{
    close();
}

void ContextOutput::close()
{
    std::lock_guard<std::recursive_mutex> guard(m_state->lock);
    RendererOutput::close();
    m_contextState->cached.reset();
    m_contextState->context.reset();
}

}
}
}
