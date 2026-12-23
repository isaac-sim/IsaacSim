// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/frames/Frame.hpp>
#include <isaacsim/viewports/manager/Export.h>
#include <nlohmann/json.hpp>

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace viewports
{
namespace manager
{
/** @brief JSON-compatible discovery and authoring metadata; never contains image storage. */
using Metadata = nlohmann::json;

/** @brief Calibration captured with an image, using column vectors and OpenGL clip depth. */
struct CameraSnapshot
{
    /** @brief World-to-camera matrix; forward is negative Z, up is positive Y. */
    std::array<std::array<double, 4>, 4> view{};
    /** @brief Camera-to-clip matrix, with normalized depth in [-1, 1]. */
    std::array<std::array<double, 4>, 4> projection{};
    /** @brief Captured width in pixels. */
    uint32_t width = 0;
    /** @brief Captured height in pixels. */
    uint32_t height = 0;
    /** @brief World coordinate scale in meters. */
    double metersPerUnit = 1.0;
};

/** @brief Producer storage lease and optional readiness operation.
 * Consumers must retain the lease until their final GPU operation completes, not merely until submission.
 * The producer's array retains its allocation; owner can additionally retain mapped images and export resources.
 */
struct FrameStorage
{
    /** @brief Optional pixels; image-only GPU exports need not expose an array. */
    std::optional<common::array::Array> pixels;
    /** @brief Additional producer resource lifetime. */
    std::shared_ptr<const void> owner;
    /** @brief Idempotent operation waiting for producer writes; empty means already ready. */
    std::function<void()> waitReady;
    /** @brief Memory domain advertised by the producer. */
    std::string memory = "cpu";
    /** @brief Optional immutable platform texture with an independent lifetime. */
    std::shared_ptr<const common::frames::NativeImage> image{};
};

/** @brief Calibrated positive camera-forward depth in meters; nonpositive/nonfinite samples are invalid. */
struct DepthAttachment
{
    /** @brief Retained depth storage. */
    FrameStorage storage;
    /** @brief Producer identifier. */
    std::string source;
    /** @brief Producer lifetime identity. */
    uint64_t generation = 0;
    /** @brief Capture shared with the color image. */
    uint64_t captureId = 0;
};

/** @brief Retained image and exact capture identity, independent of rendering and presentation engines. */
struct ViewportFrame
{
    /** @brief Image storage, top-left origin. */
    FrameStorage storage;
    /** @brief Producer image sequence, distinct from transport counters. */
    uint64_t frameId = 0;
    /** @brief Timestamp on the named timeline. */
    int64_t timeNanoseconds = 0;
    /** @brief Optional captured calibration. */
    std::optional<CameraSnapshot> camera;
    /** @brief Optional same-capture depth. */
    std::optional<DepthAttachment> depth;
    /** @brief Producer identifier. */
    std::string source;
    /** @brief Producer lifetime identity. */
    uint64_t generation = 0;
    /** @brief Stage snapshot read by the producer. */
    std::optional<uint64_t> inputOrdinal;
    /** @brief Producer publication ordinal. */
    std::optional<uint64_t> outputOrdinal;
    /** @brief Identity shared across render outputs; defaults to frameId when absent. */
    std::optional<uint64_t> captureId;
    /** @brief Timestamp clock identity. */
    std::string timeline = "participant";
    /** @brief Prim world matrices captured with the image, using row vectors and row-major storage. */
    std::vector<std::pair<std::string, std::array<double, 16>>> transforms;
};

/**
 * @brief Validate the capture metadata of a frame.
 * @details
 * Checks that every captured transform is finite, that the optional camera passes validateCamera(), and that an
 * optional depth attachment has the frame's source and generation and its capture identity (captureId, or frameId
 * when captureId is absent). Pixel storage is not inspected.
 *
 * @param[in] frame Frame to validate.
 * @throws std::invalid_argument If a transform is not finite, the camera is invalid, or the depth identity differs.
 */
ISAACSIM_VIEWPORTS_MANAGER_API void validateFrame(const ViewportFrame& frame);
/**
 * @brief Validate finite calibration, positive dimensions and unit scale.
 *
 * @param[in] camera Calibration to validate.
 * @throws std::invalid_argument If a dimension is zero, the unit scale is not finite and positive, or a matrix
 *         element is not finite.
 */
ISAACSIM_VIEWPORTS_MANAGER_API void validateCamera(const CameraSnapshot& camera);
/**
 * @brief Serialize capture metadata without accessing pixels. 64-bit identities use decimal strings.
 *
 * @param[in] frame Frame to describe.
 * @return JSON object with the source, identities, timeline, camera, depth and transform metadata.
 * @throws std::invalid_argument If validateFrame() rejects the frame.
 */
ISAACSIM_VIEWPORTS_MANAGER_API Metadata describeFrame(const ViewportFrame& frame);
/**
 * @brief Serialize camera conventions and calibration.
 *
 * @param[in] camera Calibration to describe.
 * @return JSON object with the matrices, dimensions, unit scale and fixed convention names.
 */
ISAACSIM_VIEWPORTS_MANAGER_API Metadata describeCamera(const CameraSnapshot& camera);
/**
 * @brief Restore capture metadata with retained image/depth storage, rejecting inconsistent attachments.
 *
 * @param[in] metadata Capture metadata in the describeFrame() format.
 * @param[in] storage Retained color image storage.
 * @param[in] depth Retained depth storage; required exactly when the metadata has a non-null depth entry.
 * @return Restored frame.
 * @throws std::invalid_argument If a required key is missing or has the wrong JSON type, an identity or timestamp is
 *         not a decimal string or does not fit in 64 bits, the transforms are not an object of 16-element arrays, a
 *         camera matrix is not 4 by 4, a camera dimension or convention is unsupported, the depth metadata and storage
 *         are not supplied together, the depth encoding is unsupported, or validateFrame() rejects the result.
 */
ISAACSIM_VIEWPORTS_MANAGER_API ViewportFrame restoreFrame(const Metadata& metadata,
                                                          FrameStorage storage,
                                                          std::optional<FrameStorage> depth = std::nullopt);
/**
 * @brief Wait for readiness and copy the pixels to CPU memory when they are on a device.
 * @details Blocks until the frame's waitReady operation, when present, returns.
 *
 * @param[in] frame Frame to read.
 * @return CPU array with the frame pixels.
 * @throws std::runtime_error If the frame has no pixel array.
 */
ISAACSIM_VIEWPORTS_MANAGER_API common::array::Array readPixels(const ViewportFrame& frame);
/**
 * @brief Convert CPU RGB/RGBA uint8 or floating-point color to contiguous RGBA8.
 * @details
 * Float values are clamped to [0, 1], scaled to 255 and rounded. A NaN channel becomes 0, so a NaN alpha is fully
 * transparent. RGB input gets an alpha of 255. Contiguous RGBA8 input is returned without a copy.
 *
 * @param[in] pixels Array of shape (height, width, 3 or 4).
 * @return Contiguous RGBA8 array of shape (height, width, 4).
 * @throws std::invalid_argument If the array is not on the CPU, is empty, does not have 3 or 4 channels, or is neither
 *         uint8 nor floating point.
 */
ISAACSIM_VIEWPORTS_MANAGER_API common::array::Array toRgba8(const common::array::Array& pixels);

}
}
}
