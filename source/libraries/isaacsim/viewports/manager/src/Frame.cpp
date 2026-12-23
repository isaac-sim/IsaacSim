// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "isaacsim/viewports/manager/Frame.hpp"

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

namespace isaacsim
{
namespace viewports
{
namespace manager
{
void validateCamera(const CameraSnapshot& camera)
{
    if (!camera.width || !camera.height || !std::isfinite(camera.metersPerUnit) || camera.metersPerUnit <= 0)
    {
        throw std::invalid_argument("Camera dimensions and unit scale must be positive");
    }
    for (const auto* matrix : { &camera.view, &camera.projection })
    {
        for (const auto& row : *matrix)
        {
            for (double value : row)
            {
                if (!std::isfinite(value))
                {
                    throw std::invalid_argument("Camera matrices must be finite");
                }
            }
        }
    }
}

void validateFrame(const ViewportFrame& frame)
{
    for (const auto& transform : frame.transforms)
    {
        for (double value : transform.second)
        {
            if (!std::isfinite(value))
            {
                throw std::invalid_argument("Captured transforms must be finite 4 by 4 matrices");
            }
        }
    }
    if (frame.camera)
    {
        validateCamera(*frame.camera);
    }
    if (frame.depth && (frame.depth->source != frame.source || frame.depth->generation != frame.generation ||
                        frame.depth->captureId != frame.captureId.value_or(frame.frameId)))
    {
        throw std::invalid_argument("Depth must belong to the same source generation and capture");
    }
}

Metadata describeCamera(const CameraSnapshot& camera)
{
    return { { "view", camera.view },
             { "projection", camera.projection },
             { "width", camera.width },
             { "height", camera.height },
             { "meters_per_unit", camera.metersPerUnit },
             { "image_origin", "top-left" },
             { "clip_depth", "minus-one-to-one" },
             { "camera_forward", "negative-z" },
             { "vectors", "column" } };
}

Metadata describeFrame(const ViewportFrame& frame)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.viewports.manager");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "describeFrame");
    validateFrame(frame);
    const auto ordinal = [](const std::optional<uint64_t>& value) -> Metadata
    { return value ? Metadata(std::to_string(*value)) : Metadata(nullptr); };
    Metadata result = { { "source", frame.source },
                        { "generation", std::to_string(frame.generation) },
                        { "sequence", std::to_string(frame.frameId) },
                        { "capture_id", std::to_string(frame.captureId.value_or(frame.frameId)) },
                        { "time_ns", std::to_string(frame.timeNanoseconds) },
                        { "timeline", frame.timeline },
                        { "input_ordinal", ordinal(frame.inputOrdinal) },
                        { "output_ordinal", ordinal(frame.outputOrdinal) },
                        { "camera", frame.camera ? describeCamera(*frame.camera) : Metadata(nullptr) },
                        { "depth", nullptr },
                        { "transforms", Metadata::object() } };
    for (const auto& transform : frame.transforms)
    {
        result["transforms"][transform.first] = transform.second;
    }
    if (frame.depth)
    {
        result["depth"] = { { "capture_id", std::to_string(frame.depth->captureId) },
                            { "encoding", "camera-forward-meters" },
                            { "invalid", "nonpositive-or-nonfinite" },
                            { "memory", frame.depth->storage.memory } };
    }
    return result;
}

namespace
{
// Every malformed input of restoreFrame() is one kind of error: missing keys and wrong JSON types
// (Metadata::exception) and values that overflow 64 bits (std::out_of_range from std::stoull and std::stoll) become
// std::invalid_argument.
ViewportFrame restoreFields(const Metadata& metadata, FrameStorage storage, std::optional<FrameStorage> depth)
{
    const auto parseIdentity = [](const Metadata& item)
    {
        const auto text = item.get<std::string>();
        if (text.empty() || text.find_first_not_of("0123456789") != std::string::npos)
        {
            throw std::invalid_argument("Capture identities must be unsigned decimal strings");
        }
        try
        {
            return static_cast<uint64_t>(std::stoull(text));
        }
        catch (const std::out_of_range&)
        {
            throw std::invalid_argument("Capture identity " + text + " does not fit in 64 bits");
        }
    };
    ViewportFrame result;
    result.storage = std::move(storage);
    result.source = metadata.at("source").get<std::string>();
    result.generation = parseIdentity(metadata.at("generation"));
    result.frameId = parseIdentity(metadata.at("sequence"));
    result.captureId = parseIdentity(metadata.at("capture_id"));
    const auto time = metadata.at("time_ns").get<std::string>();
    const auto digits = !time.empty() && time.front() == '-' ? time.substr(1) : time;
    if (digits.empty() || digits.find_first_not_of("0123456789") != std::string::npos)
    {
        throw std::invalid_argument("Invalid capture timestamp");
    }
    try
    {
        result.timeNanoseconds = std::stoll(time);
    }
    catch (const std::out_of_range&)
    {
        throw std::invalid_argument("Capture timestamp " + time + " does not fit in 64 bits");
    }
    result.timeline = metadata.at("timeline").get<std::string>();
    if (metadata.contains("transforms"))
    {
        const auto& transforms = metadata.at("transforms");
        if (!transforms.is_object())
        {
            throw std::invalid_argument("Captured transforms must map prim paths to matrices");
        }
        for (const auto& transform : transforms.items())
        {
            if (!transform.value().is_array() || transform.value().size() != 16)
            {
                throw std::invalid_argument("Captured transforms must be finite 4 by 4 matrices");
            }
            result.transforms.emplace_back(transform.key(), transform.value().get<std::array<double, 16>>());
        }
    }
    if (!metadata.at("input_ordinal").is_null())
    {
        result.inputOrdinal = parseIdentity(metadata.at("input_ordinal"));
    }
    if (!metadata.at("output_ordinal").is_null())
    {
        result.outputOrdinal = parseIdentity(metadata.at("output_ordinal"));
    }
    if (!metadata.at("camera").is_null())
    {
        const auto& camera = metadata.at("camera");
        for (const auto* dimension : { "width", "height" })
        {
            const auto& value = camera.at(dimension);
            if (!value.is_number_integer() || value < 1 || value > UINT32_MAX)
            {
                throw std::invalid_argument("Camera dimensions must be positive 32-bit integers");
            }
        }
        for (const auto& convention :
             { std::pair{ "image_origin", "top-left" }, std::pair{ "clip_depth", "minus-one-to-one" },
               std::pair{ "camera_forward", "negative-z" }, std::pair{ "vectors", "column" } })
        {
            if (camera.contains(convention.first) && camera.at(convention.first) != convention.second)
            {
                throw std::invalid_argument("Unsupported camera convention");
            }
        }
        for (const auto* name : { "view", "projection" })
        {
            const auto& matrix = camera.at(name);
            if (!matrix.is_array() || matrix.size() != 4 ||
                !std::all_of(matrix.begin(), matrix.end(),
                             [](const Metadata& row)
                             {
                                 return row.is_array() && row.size() == 4 &&
                                        std::all_of(row.begin(), row.end(),
                                                    [](const Metadata& value) { return value.is_number(); });
                             }))
            {
                throw std::invalid_argument("Camera matrices must be 4 by 4");
            }
        }
        result.camera = CameraSnapshot{ camera.at("view").get<std::array<std::array<double, 4>, 4>>(),
                                        camera.at("projection").get<std::array<std::array<double, 4>, 4>>(),
                                        camera.at("width").get<uint32_t>(), camera.at("height").get<uint32_t>(),
                                        camera.at("meters_per_unit").get<double>() };
    }
    if (metadata.at("depth").is_null() != !depth)
    {
        throw std::invalid_argument("Depth metadata and storage must be delivered together");
    }
    if (depth)
    {
        if (metadata.at("depth").at("encoding") != "camera-forward-meters")
        {
            throw std::invalid_argument("Unsupported depth encoding");
        }
        result.depth = DepthAttachment{ std::move(*depth), result.source, result.generation,
                                        parseIdentity(metadata.at("depth").at("capture_id")) };
    }
    validateFrame(result);
    return result;
}
}

ViewportFrame restoreFrame(const Metadata& metadata, FrameStorage storage, std::optional<FrameStorage> depth)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.viewports.manager");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "restoreFrame");
    try
    {
        return restoreFields(metadata, std::move(storage), std::move(depth));
    }
    catch (const Metadata::exception& error)
    {
        throw std::invalid_argument(std::string("Malformed capture metadata: ") + error.what());
    }
}

common::array::Array readPixels(const ViewportFrame& frame)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.viewports.manager");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "readPixels");
    if (!frame.storage.pixels)
    {
        throw std::runtime_error(
            "The frame has no pixel array; its producer published none, as a renderer does "
            "without CPU readback");
    }
    if (frame.storage.waitReady)
    {
        frame.storage.waitReady();
    }
    return frame.storage.pixels->toDevice(common::array::Device::Cpu());
}
common::array::Array toRgba8(const common::array::Array& input)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.viewports.manager");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "toRgba8");
    namespace ca = common::array;
    const auto& shape = input.shape();
    if (!input.device().isCpu() || shape.ndim() != 3 || (shape[2] != 3 && shape[2] != 4) || shape[0] <= 0 ||
        shape[1] <= 0 || (!input.dtype().isFloating() && input.dtype() != ca::Dtype::UInt8()))
    {
        throw std::invalid_argument("Expected nonempty CPU RGB or RGBA uint8 or floating-point color");
    }
    const auto pixels =
        input.dtype().isFloating() ? input.toDtype(ca::Dtype::Float32()).contiguous() : input.contiguous();
    if (pixels.dtype() == ca::Dtype::UInt8() && shape[2] == 4)
    {
        return pixels;
    }
    auto rgba = ca::empty(ca::Shape{ shape[0], shape[1], int64_t(4) }, ca::Dtype::UInt8(), ca::Device::Cpu());
    auto* target = static_cast<uint8_t*>(rgba.data());
    const size_t count = size_t(shape[0]) * size_t(shape[1]);
    const size_t channels = size_t(shape[2]);
    // One loop per dtype keeps the type branch out of the per-pixel work.
    const auto convert = [&](const auto* source, auto quantize)
    {
        for (size_t pixel = 0; pixel < count; ++pixel)
        {
            for (size_t channel = 0; channel < channels; ++channel)
            {
                target[pixel * 4 + channel] = quantize(source[pixel * channels + channel]);
            }
            if (channels == 3)
            {
                target[pixel * 4 + 3] = 255;
            }
        }
    };
    if (pixels.dtype() == ca::Dtype::UInt8())
    {
        convert(static_cast<const uint8_t*>(pixels.data()), [](uint8_t value) { return value; });
    }
    else
    {
        convert(static_cast<const float*>(pixels.data()), [](float value)
                { return std::isnan(value) ? uint8_t(0) : uint8_t(std::clamp(value, 0.0f, 1.0f) * 255 + 0.5f); });
    }
    return rgba;
}

}
}
}
