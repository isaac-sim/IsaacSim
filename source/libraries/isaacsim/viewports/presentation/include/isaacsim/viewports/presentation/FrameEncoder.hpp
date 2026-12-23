// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/viewports/presentation/Export.h>

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace isaacsim
{
namespace viewports
{
namespace presentation
{
/** @brief Compressed image bytes and the codec actually used. */
struct EncodedImage
{
    /** @brief Complete encoded image. */
    std::vector<uint8_t> bytes;
    /** @brief Codec identifier, jpeg or png. */
    std::string encoding;
};
/** @brief Encode CPU RGBA8 pixels using native codecs, with bounded resource lifetime. */
class ISAACSIM_VIEWPORTS_PRESENTATION_API FrameEncoder
{
public:
    /** @brief Optional external JPEG provider; must return a complete image or throw. */
    using EncodeFunction = std::function<std::vector<uint8_t>(const common::array::Array&)>;
    /**
     * @brief Construct a native codec. Auto prefers JPEG and permits PNG fallback; explicit codecs are strict.
     * @param[in] codec "auto", "jpeg" or "png".
     * @param[in] quality JPEG quality in [1, 100].
     * @throws std::invalid_argument If codec is unknown or quality is outside [1, 100].
     * @throws std::runtime_error If the native JPEG encoder cannot be initialized for "auto" or "jpeg".
     */
    explicit FrameEncoder(std::string codec = "auto", int quality = 90);
    /**
     * @brief Construct with an optional external provider and its resource cleanup callback.
     * @param[in] jpeg JPEG provider, or empty to encode PNG.
     * @param[in] reason Initial value reported by getJpegError(), for example why no provider is available.
     * @param[in] cleanup Callback run once by the first close().
     * @param[in] strict Whether a provider failure propagates from encode() instead of switching to PNG.
     */
    FrameEncoder(EncodeFunction jpeg,
                 std::optional<std::string> reason,
                 std::function<void()> cleanup = {},
                 bool strict = false);
    /**
     * @brief Call close(), discarding any exception it throws.
     * @details Nothing is logged, so an exception from the cleanup callback is lost; call close() first to observe it.
     */
    ~FrameEncoder();
    FrameEncoder(const FrameEncoder&) = delete;
    FrameEncoder& operator=(const FrameEncoder&) = delete;
    /**
     * @brief Encode one CPU RGBA8 image. CUDA readback must be requested explicitly by the caller.
     * @details When the encoder is not strict and JPEG encoding fails, the error is recorded for getJpegError() and
     * this and every later call encode PNG.
     * @param[in] pixels Nonempty CPU uint8 array of shape (height, width, 4).
     * @return Encoded bytes and the codec used, "jpeg" or "png".
     * @throws std::invalid_argument If pixels is not a nonempty CPU (height, width, 4) uint8 array.
     * @throws std::runtime_error If the encoder is closed or PNG encoding fails.
     * @note In strict mode, JPEG encoding errors propagate unchanged.
     */
    EncodedImage encode(const common::array::Array& pixels);
    /** @brief Return the selected codec, "jpeg" or "png"; "png" after closure or JPEG fallback. */
    std::string getEncoding() const;
    /** @brief Return why JPEG became unavailable, or std::nullopt when no reason is recorded. */
    std::optional<std::string> getJpegError() const;
    /**
     * @brief Wait for in-flight work and release resources; idempotent.
     * @details Later encode() calls throw std::runtime_error. Exceptions from the cleanup callback propagate.
     */
    void close();

private:
    class State;
    std::unique_ptr<State> m_state;
};
/**
 * @brief Encode an exact, unfiltered RGBA8 PNG using a low-latency compression setting.
 * @param[in] pixels Nonempty CPU uint8 array of shape (height, width, 4).
 * @return Complete PNG file bytes.
 * @throws std::invalid_argument If pixels is not a nonempty CPU (height, width, 4) uint8 array.
 * @throws std::runtime_error If libpng fails.
 */
ISAACSIM_VIEWPORTS_PRESENTATION_API std::vector<uint8_t> encodePng(const common::array::Array& pixels);
}
}
}
