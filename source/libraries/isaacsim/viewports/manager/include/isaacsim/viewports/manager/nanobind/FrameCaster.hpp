// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once

/// @cond INTERNAL_BINDINGS
// Binding support shared by the isaacsim.viewports modules' Python bindings; not a supported API for other libraries.
#include <isaacsim/viewports/manager/Frame.hpp>
#include <isaacsim/viewports/manager/nanobind/MetadataCaster.hpp>
#include <nanobind/stl/array.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/pair.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/vector.h>

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <utility>
namespace isaacsim
{
namespace viewports
{
namespace manager
{
namespace bindings
{
/** @brief Bridge existing Python image exporters at the optional language boundary. */
class PythonNativeImage final : public common::frames::NativeImage
{
public:
    explicit PythonNativeImage(nanobind::handle owner) : m_owner(retain(owner))
    {
    }
    Metadata describe() const override
    {
        return invokePython([&] { return fromPython(m_owner->attr("texture_info")); });
    }
    void retire() const override
    {
        invokePython([&] { m_owner->attr("retire_texture")(); });
    }

private:
    std::shared_ptr<nanobind::object> m_owner;
};
inline CameraSnapshot readCamera(nanobind::handle value)
{
    return { nanobind::cast<std::array<std::array<double, 4>, 4>>(value.attr("view")),
             nanobind::cast<std::array<std::array<double, 4>, 4>>(value.attr("projection")),
             nanobind::cast<uint32_t>(value.attr("width")), nanobind::cast<uint32_t>(value.attr("height")),
             nanobind::cast<double>(value.attr("meters_per_unit")) };
}
/** @brief Return the pixels of a frame or depth attachment, copying a NumPy array with negative strides. */
inline nanobind::object readPixelsObject(nanobind::handle value)
{
    nanobind::object pixels = nanobind::borrow(value.attr("pixels"));
    if (pixels.is_none() || !nanobind::hasattr(pixels, "__array_interface__") || !nanobind::hasattr(pixels, "strides"))
    {
        return pixels;
    }
    const auto strides = pixels.attr("strides");
    if (strides.is_none())
    {
        return pixels;
    }
    for (nanobind::handle stride : nanobind::cast<nanobind::tuple>(strides))
    {
        if (nanobind::cast<int64_t>(stride) < 0)
        {
            return nanobind::module_::import_("numpy").attr("ascontiguousarray")(pixels);
        }
    }
    return pixels;
}
/** @brief Whether imported pixels are exactly the retained native pixels, so the native storage can be reused. */
inline bool sameStorage(const FrameStorage& imported, const FrameStorage& native)
{
    if (!imported.pixels || !native.pixels)
    {
        return !imported.pixels && !native.pixels;
    }
    const auto& a = *imported.pixels;
    const auto& b = *native.pixels;
    return a.data() == b.data() && a.device() == b.device() && a.dtype() == b.dtype() && a.shape() == b.shape() &&
           a.strides() == b.strides();
}
/**
 * @brief Read the storage of a Python frame or depth attachment.
 * @details A value exported from a native frame keeps that frame as its owner. When its pixels are unchanged, the
 * native storage is returned, which preserves its readiness operation and not just its device pointer.
 */
inline FrameStorage readStorage(nanobind::handle value, bool depth)
{
    FrameStorage result;
    const auto pixels = readPixelsObject(value);
    if (!pixels.is_none() && nanobind::hasattr(pixels, "shape"))
    {
        result.pixels = readArray(pixels);
    }
    result.memory = nanobind::cast<std::string>(value.attr("memory"));
    result.owner = retain(value);
    const auto owner = nanobind::hasattr(value, "owner") ? nanobind::borrow(value.attr("owner")) : nanobind::none();
    if (owner.is_none())
    {
        return result;
    }
    if (nanobind::isinstance<ViewportFrame>(owner))
    {
        const auto& retained = nanobind::cast<const ViewportFrame&>(owner);
        const auto& original = depth && retained.depth ? retained.depth->storage : retained.storage;
        return sameStorage(result, original) ? original : result;
    }
    if (nanobind::hasattr(owner, "texture_info") && nanobind::hasattr(owner, "retire_texture"))
    {
        result.image = std::make_shared<PythonNativeImage>(owner);
    }
    return result;
}
inline ViewportFrame readFrame(nanobind::handle value, bool includeStorage = true)
{
    ViewportFrame frame;
    if (includeStorage)
    {
        frame.storage = readStorage(value, false);
    }
    frame.frameId = nanobind::cast<uint64_t>(value.attr("frame_id"));
    frame.timeNanoseconds = nanobind::cast<int64_t>(value.attr("time_ns"));
    frame.source = nanobind::cast<std::string>(value.attr("source"));
    frame.generation = nanobind::cast<uint64_t>(value.attr("generation"));
    frame.inputOrdinal = nanobind::cast<std::optional<uint64_t>>(value.attr("input_ordinal"));
    frame.outputOrdinal = nanobind::cast<std::optional<uint64_t>>(value.attr("output_ordinal"));
    frame.captureId = nanobind::cast<std::optional<uint64_t>>(value.attr("capture_id"));
    frame.timeline = nanobind::cast<std::string>(value.attr("timeline"));
    frame.transforms = nanobind::cast<decltype(frame.transforms)>(value.attr("transforms"));
    auto camera = value.attr("camera");
    if (!camera.is_none())
    {
        frame.camera = readCamera(camera);
    }
    auto depth = value.attr("depth");
    if (!depth.is_none())
    {
        FrameStorage storage;
        if (includeStorage)
        {
            storage = readStorage(depth, true);
        }
        else
        {
            storage.memory = nanobind::cast<std::string>(depth.attr("memory"));
        }
        frame.depth = DepthAttachment{ std::move(storage), nanobind::cast<std::string>(depth.attr("source")),
                                       nanobind::cast<uint64_t>(depth.attr("generation")),
                                       nanobind::cast<uint64_t>(depth.attr("capture_id")) };
    }
    validateFrame(frame);
    return frame;
}
inline nanobind::object exportPixels(const FrameStorage& storage)
{
    if (!storage.pixels)
    {
        return nanobind::none();
    }
    return exportArray(*storage.pixels);
}
inline nanobind::object exportFrame(const ViewportFrame& frame)
{
    auto module = nanobind::module_::import_("isaacsim.viewports.manager");
    nanobind::object camera = nanobind::none(), depth = nanobind::none();
    if (frame.camera)
    {
        const auto& c = *frame.camera;
        camera = module.attr("CameraSnapshot")(c.view, c.projection, c.width, c.height, c.metersPerUnit);
    }
    // Retain the complete frame, including mapped resources, beyond the manager's read operation.
    auto owner = nanobind::cast(std::make_shared<ViewportFrame>(frame));
    if (frame.depth)
    {
        const auto& d = *frame.depth;
        depth =
            module.attr("DepthAttachment")(exportPixels(d.storage), d.source, d.generation, d.captureId,
                                           nanobind::arg("memory") = d.storage.memory, nanobind::arg("owner") = owner);
    }
    return module.attr("ViewportFrame")(
        exportPixels(frame.storage), frame.frameId, frame.timeNanoseconds, nanobind::arg("camera") = camera,
        nanobind::arg("depth") = depth, nanobind::arg("memory") = frame.storage.memory, nanobind::arg("owner") = owner,
        nanobind::arg("source") = frame.source, nanobind::arg("generation") = frame.generation,
        nanobind::arg("input_ordinal") = frame.inputOrdinal, nanobind::arg("output_ordinal") = frame.outputOrdinal,
        nanobind::arg("capture_id") = frame.captureId, nanobind::arg("timeline") = frame.timeline,
        nanobind::arg("transforms") = frame.transforms);
}
}
}
}
}

/// @endcond
