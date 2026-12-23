// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "isaacsim/viewports/video/WebRtcSession.hpp"

#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/viewports/manager/Frame.hpp>
#include <isaacsim/viewports/video/VideoEncoder.hpp>
#include <rtc/plihandler.hpp>
#include <rtc/rembhandler.hpp>
#include <rtc/rtc.hpp>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace viewports
{
namespace video
{
namespace
{
using Clock = std::chrono::steady_clock;
constexpr size_t g_kMaxOfferBytes = 1024 * 1024;
constexpr std::chrono::milliseconds g_kMaxTimeout = std::chrono::hours(24);
// RFC 7741: aggregate partitions, fragment at the transport limit, and identify each picture.
class Vp8RtpPacketizer : public rtc::RtpPacketizer
{
public:
    explicit Vp8RtpPacketizer(std::shared_ptr<rtc::RtpPacketizationConfig> configuration)
        : rtc::RtpPacketizer(std::move(configuration))
    {
    }

private:
    std::vector<rtc::binary> fragment(rtc::binary data) override
    {
        std::vector<rtc::binary> fragments;
        constexpr size_t kDescriptorSize = 4;
        constexpr size_t kPayloadSize = DefaultMaxFragmentSize - kDescriptorSize;
        for (size_t offset = 0; offset < data.size(); offset += kPayloadSize)
        {
            const auto count = std::min(kPayloadSize, data.size() - offset);
            rtc::binary payload(kDescriptorSize + count);
            payload[0] = std::byte(offset == 0 ? 0x90 : 0x80); // X, S only on the first fragment, PID=0.
            payload[1] = std::byte{ 0x80 }; // PictureID present.
            payload[2] = std::byte(0x80 | (m_pictureId >> 8));
            payload[3] = std::byte(m_pictureId & 0xff);
            std::copy_n(data.begin() + offset, count, payload.begin() + kDescriptorSize);
            fragments.push_back(std::move(payload));
        }
        m_pictureId = (m_pictureId + 1) & 0x7fff;
        return fragments;
    }
    uint16_t m_pictureId = 0;
};

bool isBaselineH264(const std::string& fmtp)
{
    std::map<std::string, std::string> parameters;
    std::istringstream input(fmtp);
    std::string field;
    while (std::getline(input, field, ';'))
    {
        const auto equals = field.find('=');
        if (equals == std::string::npos)
        {
            continue;
        }
        auto trim = [](std::string value)
        {
            const auto begin = value.find_first_not_of(" \t");
            return begin == std::string::npos ? std::string{} :
                                                value.substr(begin, value.find_last_not_of(" \t") - begin + 1);
        };
        parameters[trim(field.substr(0, equals))] = trim(field.substr(equals + 1));
    }
    const auto profile = parameters.find("profile-level-id");
    return parameters["packetization-mode"] == "1" && profile != parameters.end() && profile->second.size() == 6 &&
           profile->second.substr(0, 2) == "42" &&
           std::all_of(profile->second.begin(), profile->second.end(),
                       [](unsigned char value) { return std::isxdigit(value); });
}

class TrafficCounter : public rtc::MediaHandler
{
public:
    std::atomic<uint64_t> packets{ 0 }, bytes{ 0 };
    void outgoing(rtc::message_vector& messages, const rtc::message_callback&) override
    {
        for (const auto& message : messages)
        {
            if (message->type == rtc::Message::Control || message->size() < sizeof(rtc::RtpHeader))
            {
                continue;
            }
            const auto* header = reinterpret_cast<const rtc::RtpHeader*>(message->data());
            const auto headerSize = header->getSize();
            if (headerSize > message->size())
            {
                continue;
            }
            ++packets;
            bytes += message->size() - headerSize;
        }
    }
};
}
class WebRtcSession::State
{
public:
    FrameReader read;
    std::optional<manager::ViewportFrame> initialFrame;
    VideoEncoder encoder;
    double fps;
    mutable std::mutex lock;
    std::mutex operation;
    std::condition_variable changed;
    std::shared_ptr<rtc::PeerConnection> peer;
    std::shared_ptr<rtc::Track> track;
    std::shared_ptr<rtc::DataChannel> captures;
    std::shared_ptr<rtc::RtpPacketizationConfig> rtp;
    std::shared_ptr<TrafficCounter> traffic = std::make_shared<TrafficCounter>();
    std::thread worker;
    std::atomic<bool> stopping{ false }, forceKeyframe{ true };
    std::atomic<uint32_t> bitrate{ 3000000 };
    std::atomic<uint64_t> frames{ 0 };
    bool answered = false, gathered = false, workerFailed = false;
    std::string phase = "new", error;
    State(FrameReader reader, double rate, const std::string& codec)
        : read(std::move(reader)), encoder(rate, codec), fps(rate)
    {
    }
    void run()
    {
        ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.viewports.video");
        auto started = Clock::now(), next = started, lastSent = started - std::chrono::seconds(2);
        manager::Metadata identity;
        int64_t lastTimestamp = -1;
        const auto interval = std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(1.0 / fps));
        try
        {
            while (!stopping)
            {
                {
                    std::unique_lock<std::mutex> guard(lock);
                    if (changed.wait_until(guard, next, [&] { return stopping.load(); }))
                    {
                        break;
                    }
                }
                next = std::max(next + interval, Clock::now());
                if (!track->isOpen() || track->bufferedAmount() > 1024 * 1024)
                {
                    continue;
                }
                auto frame = initialFrame ? std::exchange(initialFrame, std::nullopt) : read();
                if (!frame || stopping)
                {
                    continue;
                }
                const auto metadata = manager::describeFrame(*frame);
                const bool fresh = metadata != identity;
                const bool keyframe = forceKeyframe.exchange(false);
                if (!fresh && !keyframe && Clock::now() - lastSent < std::chrono::seconds(1))
                {
                    continue;
                }
                ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "WebRtcSession.sendFrame");
                const int64_t timestamp = std::max(
                    lastTimestamp + 1,
                    static_cast<int64_t>(std::chrono::duration<double>(Clock::now() - started).count() * 90000));
                const auto bytes = encoder.encode(*frame, timestamp, keyframe || !fresh, bitrate);
                if (stopping)
                {
                    break;
                }
                rtp->timestamp = rtp->startTimestamp + static_cast<uint32_t>(timestamp);
                track->send(reinterpret_cast<const std::byte*>(bytes.data()), bytes.size());
                lastTimestamp = timestamp;
                lastSent = Clock::now();
                identity = metadata;
                ++frames;
                std::shared_ptr<rtc::DataChannel> channel;
                {
                    std::lock_guard<std::mutex> guard(lock);
                    channel = captures;
                }
                if (channel && channel->isOpen() && channel->bufferedAmount() < 65536)
                {
                    const manager::Metadata message{ { "rtp_timestamp", rtp->timestamp }, { "capture", metadata } };
                    channel->send(message.dump());
                }
            }
        }
        catch (const std::exception& failure)
        {
            fail(failure.what());
        }
        catch (...)
        {
            fail("");
        }
    }
    // Record a media worker failure. The flag, not the message, keeps the phase "failed", and an empty message is
    // replaced so that error is never empty after a failure.
    void fail(const std::string& message)
    {
        std::lock_guard<std::mutex> guard(lock);
        if (!stopping)
        {
            workerFailed = true;
            error = message.empty() ? "WebRTC media worker failed without a message" : message;
            phase = "failed";
        }
    }
};
WebRtcSession::WebRtcSession(FrameReader read, double maxFps, std::vector<IceServer> servers, const std::string& encoder)
    : m_state(std::make_shared<State>(std::move(read), maxFps, encoder))
{
    if (!m_state->read)
    {
        throw std::invalid_argument("A WebRTC session requires a frame reader");
    }
    rtc::Configuration configuration;
    configuration.disableAutoNegotiation = true;
    for (const auto& server : servers)
    {
        rtc::IceServer entry(server.url);
        entry.username = server.username;
        entry.password = server.credential;
        configuration.iceServers.push_back(std::move(entry));
    }
    m_state->peer = std::make_shared<rtc::PeerConnection>(configuration);
    std::weak_ptr<State> weak = m_state;
    m_state->peer->onStateChange(
        [weak](rtc::PeerConnection::State phase)
        {
            if (auto state = weak.lock())
            {
                std::ostringstream name;
                name << phase;
                std::lock_guard<std::mutex> guard(state->lock);
                // A media worker failure stays reported as "failed" when the connection closes afterwards.
                if (!state->stopping && !state->workerFailed)
                {
                    state->phase = name.str();
                }
                state->changed.notify_all();
            }
        });
    m_state->peer->onGatheringStateChange(
        [weak](rtc::PeerConnection::GatheringState phase)
        {
            if (auto state = weak.lock())
            {
                std::lock_guard<std::mutex> guard(state->lock);
                state->gathered = phase == rtc::PeerConnection::GatheringState::Complete;
                state->changed.notify_all();
            }
        });
    m_state->peer->onDataChannel(
        [weak](std::shared_ptr<rtc::DataChannel> channel)
        {
            if (auto state = weak.lock())
            {
                std::lock_guard<std::mutex> guard(state->lock);
                if (!state->stopping && channel->label() == "captures" && !state->captures)
                {
                    state->captures = std::move(channel);
                    return;
                }
            }
            channel->close();
        });
}
WebRtcSession::~WebRtcSession()
{
    close();
}
std::string WebRtcSession::answer(const std::string& offer, std::chrono::milliseconds timeout)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.viewports.video");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "WebRtcSession.answer");
    if (offer.size() > g_kMaxOfferBytes)
    {
        throw std::invalid_argument("WebRTC offer is " + std::to_string(offer.size()) + " bytes; at most " +
                                    std::to_string(g_kMaxOfferBytes) + " are accepted");
    }
    if (timeout.count() <= 0 || timeout > g_kMaxTimeout)
    {
        throw std::invalid_argument("WebRTC negotiation timeout must be in (0, " + std::to_string(g_kMaxTimeout.count()) +
                                    "] ms, got " + std::to_string(timeout.count()) + " ms");
    }
    std::unique_lock<std::mutex> operation(m_state->operation);
    if (m_state->stopping)
    {
        throw std::runtime_error("WebRTC session is closed");
    }
    if (m_state->answered)
    {
        throw std::runtime_error("WebRTC session already accepted an offer; a session accepts one offer");
    }
    m_state->answered = true;
    try
    {
        rtc::Description description(offer, "offer");
        struct OfferedCodec
        {
            const rtc::Description::Media* media = nullptr;
            int payload = -1;
            std::string parameters;
        };
        OfferedCodec h264, vp8;
        for (int index = 0; index < description.mediaCount(); ++index)
        {
            auto entry = description.media(index);
            auto media = std::get_if<rtc::Description::Media*>(&entry);
            if (!media || (*media)->type() != "video" || (*media)->isRemoved() ||
                ((*media)->direction() != rtc::Description::Direction::RecvOnly &&
                 (*media)->direction() != rtc::Description::Direction::SendRecv))
            {
                continue;
            }
            for (int type : (*media)->payloadTypes())
            {
                const auto* codec = (*media)->rtpMap(type);
                if (!codec || codec->clockRate != 90000)
                {
                    continue;
                }
                if (codec->format == "VP8" && !vp8.media)
                {
                    vp8 = { *media, type, {} };
                }
                if (codec->format == "H264" && !h264.media)
                {
                    for (const auto& fmtp : codec->fmtps)
                    {
                        if (isBaselineH264(fmtp))
                        {
                            h264 = { *media, type, fmtp };
                            break;
                        }
                    }
                }
            }
        }
        if (!h264.media && !vp8.media)
        {
            throw std::invalid_argument("The offer has no receiving VP8 or H.264 baseline packetization-mode=1 track");
        }
        // Probe hardware before answering: an established RTP stream cannot change codecs on encoder failure.
        m_state->initialFrame = m_state->read();
        uint32_t width = 1280, height = 720;
        int device = 0;
        if (m_state->initialFrame && m_state->initialFrame->storage.pixels)
        {
            const auto& shape = m_state->initialFrame->storage.pixels->shape();
            if (shape.ndim() != 3 || shape[0] < 1 || shape[0] > 16384 || shape[1] < 1 || shape[1] > 16384)
            {
                throw std::invalid_argument(
                    "Initial WebRTC capture must have shape (height, width, channels) with "
                    "dimensions in [1, 16384], got " +
                    shape.toString());
            }
            width = static_cast<uint32_t>(shape[1]);
            height = static_cast<uint32_t>(shape[0]);
            const auto captureDevice = m_state->initialFrame->storage.pixels->device();
            if (captureDevice.isCuda())
            {
                device = captureDevice.ordinal();
            }
        }
        const auto selected =
            m_state->encoder.selectCodec(h264.media != nullptr, vp8.media != nullptr, width, height, device);
        const auto& offered = selected == "h264" ? h264 : vp8;
        const int payload = offered.payload;
        auto media = rtc::Description::Video(offered.media->mid(), rtc::Description::Direction::SendOnly);
        if (selected == "h264")
        {
            media.addH264Codec(payload, offered.parameters);
        }
        else
        {
            media.addVP8Codec(payload);
        }
        std::random_device random;
        const uint32_t ssrc = random();
        media.addSSRC(ssrc, "isaacsim", "isaacsim", "viewport");
        m_state->track = m_state->peer->addTrack(media);
        m_state->rtp = std::make_shared<rtc::RtpPacketizationConfig>(ssrc, "isaacsim", payload, 90000);
        std::shared_ptr<rtc::RtpPacketizer> packetizer;
        if (selected == "h264")
        {
            packetizer = std::make_shared<rtc::H264RtpPacketizer>(rtc::NalUnit::Separator::StartSequence, m_state->rtp);
        }
        else
        {
            packetizer = std::make_shared<Vp8RtpPacketizer>(m_state->rtp);
        }
        packetizer->addToChain(m_state->traffic);
        packetizer->addToChain(std::make_shared<rtc::RtcpSrReporter>(m_state->rtp));
        packetizer->addToChain(std::make_shared<rtc::RtcpNackResponder>());
        std::weak_ptr<State> weak = m_state;
        packetizer->addToChain(std::make_shared<rtc::PliHandler>(
            [weak]
            {
                if (auto state = weak.lock())
                {
                    state->forceKeyframe = true;
                }
            }));
        packetizer->addToChain(std::make_shared<rtc::RembHandler>(
            [weak](unsigned int bitrate)
            {
                if (auto state = weak.lock())
                {
                    state->bitrate = std::clamp(bitrate, 100000u, 100000000u);
                }
            }));
        m_state->track->setMediaHandler(packetizer);
        m_state->peer->setRemoteDescription(description);
        m_state->peer->setLocalDescription(rtc::Description::Type::Answer);
        {
            std::unique_lock<std::mutex> guard(m_state->lock);
            if (!m_state->changed.wait_for(
                    guard, timeout, [&] { return m_state->gathered || m_state->stopping || m_state->phase == "failed"; }))
            {
                throw std::runtime_error("WebRTC ICE gathering timed out");
            }
            if (m_state->stopping || m_state->phase == "failed")
            {
                throw std::runtime_error("WebRTC negotiation stopped");
            }
        }
        const auto answer = m_state->peer->localDescription();
        if (!answer)
        {
            throw std::runtime_error("WebRTC provider did not produce an answer");
        }
        m_state->worker = std::thread([state = m_state] { state->run(); });
        return std::string(*answer);
    }
    catch (...)
    {
        operation.unlock();
        close();
        throw;
    }
}
manager::Metadata WebRtcSession::statistics() const
{
    auto result = m_state->encoder.statistics();
    std::lock_guard<std::mutex> guard(m_state->lock);
    result.update({ { "state", m_state->phase },
                    { "bitrate", m_state->bitrate.load() },
                    { "frames_submitted", m_state->frames.load() },
                    { "bytes_sent", m_state->traffic->bytes.load() },
                    { "packets_sent", m_state->traffic->packets.load() },
                    { "error", m_state->error } });
    return result;
}
void WebRtcSession::close()
{
    {
        // Set the flag under the lock that waiters hold while they check it, so that the notification is not lost.
        std::lock_guard<std::mutex> guard(m_state->lock);
        m_state->stopping = true;
    }
    m_state->changed.notify_all();
    // The reader and the initial capture can own Python objects whose finalizers may call close() on this session.
    // They are moved out under the operation lock and destroyed when this function returns, after both locks are
    // released, so such a call does not deadlock.
    FrameReader reader;
    std::optional<manager::ViewportFrame> initialFrame;
    {
        std::lock_guard<std::mutex> operation(m_state->operation);
        if (m_state->worker.joinable())
        {
            m_state->worker.join();
        }
        // answer() checks stopping under the operation lock before it reads, so the reader is never called again.
        // Release it: a reader that refers back to its session would otherwise keep both alive.
        reader = std::exchange(m_state->read, nullptr);
        initialFrame = std::exchange(m_state->initialFrame, std::nullopt);
        m_state->peer->close();
        std::lock_guard<std::mutex> guard(m_state->lock);
        m_state->captures.reset();
        m_state->phase = "closed";
    }
}
}
}
}
