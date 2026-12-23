// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <isaacsim/viewports/manager/Frame.hpp>
#include <isaacsim/viewports/video/Export.h>

#include <chrono>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace isaacsim
{
namespace viewports
{
namespace video
{
/** @brief Explicit ICE server configuration; credentials are never included in statistics. */
struct IceServer
{
    /** @brief ICE server URL, for example stun:host:port or turn:host:port. */
    std::string url;
    /** @brief TURN user name, or empty when none is required. */
    std::string username;
    /** @brief TURN credential, or empty when none is required. */
    std::string credential;
};
/** @brief Native, newest-capture WebRTC sender with bounded media and capture metadata.
 * Authentication and signaling transport belong to the application. The frame reader runs on
 * a media worker and must return promptly. Call close before unloading provider code.
 */
class ISAACSIM_VIEWPORTS_VIDEO_API WebRtcSession
{
public:
    /** @brief Returns the newest capture, or std::nullopt when none is available. */
    using FrameReader = std::function<std::optional<manager::ViewportFrame>()>;
    /**
     * @brief Construct without network negotiation or encoder initialization.
     * @param[in] read Callback that returns the newest capture, or std::nullopt when none is available.
     * @param[in] maxFps Maximum frame rate in (0, 240].
     * @param[in] servers ICE servers used for connectivity.
     * @param[in] encoder "auto" prefers NVENC H.264, falling back to VP8; "cpu" requires VP8.
     * @throws std::invalid_argument If read is empty, maxFps is outside (0, 240], encoder is not "auto" or "cpu",
     *         or a server url is one that libdatachannel rejects: empty, malformed (such as "stun:"), or with a
     *         scheme other than stun, stuns, turn and turns.
     */
    WebRtcSession(FrameReader read,
                  double maxFps = 60,
                  std::vector<IceServer> servers = {},
                  const std::string& encoder = "auto");
    ~WebRtcSession();
    WebRtcSession(const WebRtcSession&) = delete;
    WebRtcSession& operator=(const WebRtcSession&) = delete;
    /**
     * @brief Read the initial capture, select an offered codec, and wait for local ICE gathering.
     * @details
     * NVENC is probed with the initial image dimensions when available; otherwise the probe is 1280x720.
     * The reader can run on the caller thread during negotiation and on the media worker afterward.
     * The timeout bounds ICE gathering; applications must bound their reader's blocking time.
     * A session accepts one offer. Once a call passes the size, timeout and single-offer checks, any later failure
     * closes the session, as close() does; an offer larger than 1 MiB, a timeout outside (0, 24 h], or a call after
     * an earlier offer or after close leaves the session unchanged.
     *
     * @param[in] offer SDP offer of at most 1 MiB with a receiving VP8 or H.264 baseline (packetization-mode=1)
     *            video track.
     * @param[in] timeout Limit on the wait for ICE gathering, greater than 0 and at most 24 hours (86400000 ms).
     * @return SDP answer that sends one video track with the selected codec.
     * @throws std::invalid_argument If the offer is larger than 1 MiB, the timeout is outside (0, 24 h], the offer
     *         has no usable video track, the initial capture has invalid dimensions, or VideoEncoder::selectCodec()
     *         rejects the dimensions.
     * @throws std::runtime_error If an offer was already accepted or the session is closed, no encoder matches the
     *         offered codecs, ICE gathering times out or fails, or no answer is produced.
     * @note Exceptions from the frame reader and from SDP parsing propagate unchanged.
     */
    std::string answer(const std::string& offer, std::chrono::milliseconds timeout = std::chrono::seconds(15));
    /**
     * @brief Connection state, media counters, and hardware fallback diagnostics.
     * @return JSON object with the VideoEncoder::statistics() keys plus:
     *         - "state": "new" before answer(), then the peer connection state ("connecting", "connected",
     *           "disconnected", "failed" or "closed"); "failed" also after a media worker error, which later
     *           connection changes do not replace, and "closed" after close().
     *         - "bitrate": target bitrate in bits per second, 3000000 until the peer's bandwidth estimate (REMB)
     *           sets it, clamped to [100000, 100000000]. The estimate is the value as libdatachannel 0.23.2 decodes
     *           it, mantissa * exponent^2 instead of mantissa * 2^exponent, which is wrong for exponents other than
     *           2 and 4.
     *         - "frames_submitted", "bytes_sent", "packets_sent": frames sent, RTP payload bytes, and RTP packets.
     *         - "error": the media worker's failure message, a default message when the failure had none, or ""
     *           when the worker has not failed.
     */
    manager::Metadata statistics() const;
    /**
     * @brief Stop media, close network resources, and drain and release the frame reader. Idempotent.
     * @details Blocks until an in-progress answer() returns and the media worker exits, then destroys the reader, so
     *          a reader that refers back to the session does not keep it alive. The reader and the initial capture
     *          are destroyed after close() releases its locks, so a reader whose destructor calls close() on the
     *          same session does not deadlock.
     */
    void close();

private:
    class State;
    std::shared_ptr<State> m_state;
};
}
}
}
