// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <isaacsim/viewports/manager/Frame.hpp>
#include <isaacsim/viewports/video/Export.h>

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace isaacsim
{
namespace viewports
{
namespace video
{
/** @brief Low-delay NVENC H.264 or CPU VP8 encoder accepting retained CPU or CUDA image storage.
 * The codec is selected before streaming and remains fixed for the lifetime of the encoder.
 * Encoding and reporting are serialized; timestamps strictly increase on a 90 kHz clock.
 */
class ISAACSIM_VIEWPORTS_VIDEO_API VideoEncoder
{
public:
    /** @brief Configure hardware preference and frame rate.
     * @param[in] maxFps Maximum frame rate in (0, 240].
     * @param[in] encoder "auto" prefers NVENC H.264, falling back to VP8; "cpu" requires VP8.
     * @throws std::invalid_argument If @p maxFps is outside (0, 240] or @p encoder is not "auto" or "cpu".
     */
    explicit VideoEncoder(double maxFps = 60, const std::string& encoder = "auto");
    ~VideoEncoder();
    VideoEncoder(const VideoEncoder&) = delete;
    VideoEncoder& operator=(const VideoEncoder&) = delete;
    /** @brief Probe encoder availability and lock the codec before negotiating a stream.
     * @param[in] allowH264 Whether the peer accepts H.264.
     * @param[in] allowVp8 Whether the peer accepts VP8.
     * @param[in] width Initial capture width in [1, 16384], rounded up to an even encoded size.
     * @param[in] height Initial capture height in [1, 16384], rounded up to an even encoded size.
     * @param[in] device Nonnegative CUDA device ordinal for the initial capture; CPU captures use device 0.
     * @return "h264" or "vp8".
     * @throws std::invalid_argument If a dimension is outside [1, 16384], @p device is negative, or this call
     * selects VP8 and an even-rounded dimension exceeds 16383.
     * @throws std::runtime_error If no available encoder matches, or an existing choice is excluded.
     */
    std::string selectCodec(
        bool allowH264 = true, bool allowVp8 = true, uint32_t width = 1280, uint32_t height = 720, int device = 0);
    /** @brief Encode one capture, scaling odd dimensions up to the next even dimensions.
     * @param[in] frame Retained RGB8 or RGBA8 capture.
     * @param[in] timestamp Strictly increasing nonnegative timestamp on a 90 kHz clock.
     * @param[in] keyframe Whether to force a keyframe.
     * @param[in] bitrate Target bitrate in [100000, 100000000] bits per second.
     * @return Annex B H.264 or a raw VP8 frame, according to selectCodec(). If no codec was selected, the first call
     * selects one for this frame's size and device as selectCodec() does with both codecs allowed.
     * @throws std::invalid_argument If frame dimensions, format, timestamp or bitrate are invalid.
     * @throws std::runtime_error If encoding fails. When no codec was selected, the first call falls back to VP8 if
     * hardware H.264 is unavailable, and the codec it selects stays selected even if that encode fails.
     */
    std::vector<uint8_t> encode(const manager::ViewportFrame& frame,
                                int64_t timestamp,
                                bool keyframe = false,
                                uint32_t bitrate = 3000000);
    /**
     * @brief Describe the selected encoder and any hardware fallback reason.
     * @return JSON object with these keys:
     *         - "codec": "h264", "vp8", or "" before a codec is selected.
     *         - "encoder": "nvenc" (CPU input), "nvenc-cuda" (CUDA input), "vp8", or "pending" before selection.
     *         - "encoder_fallback": why hardware H.264 was unavailable, or "" when it was not probed or succeeded.
     *         - "gpu_staging": whether the last prepared capture was staged from CUDA memory.
     */
    manager::Metadata statistics() const;

private:
    class State;
    std::unique_ptr<State> m_state;
};
}
}
}
