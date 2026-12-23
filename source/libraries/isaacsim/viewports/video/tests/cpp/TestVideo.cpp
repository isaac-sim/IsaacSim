// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/cuda/CudaRuntime.hpp>
#include <isaacsim/viewports/manager/Frame.hpp>
#include <isaacsim/viewports/video/VideoEncoder.hpp>
#include <isaacsim/viewports/video/WebRtcSession.hpp>
#include <rtc/rtc.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace vv = isaacsim::viewports::video;
namespace vm = isaacsim::viewports::manager;
namespace ca = isaacsim::common::array;

namespace
{
using namespace std::chrono_literals;

vm::ViewportFrame frameWith(ca::Array pixels, uint64_t frameId = 1)
{
    vm::ViewportFrame frame;
    frame.storage.pixels = std::move(pixels);
    frame.frameId = frameId;
    frame.source = "test";
    return frame;
}
vm::ViewportFrame image(uint32_t height, uint32_t width, uint64_t frameId = 1, uint32_t channels = 4)
{
    return frameWith(ca::zeros(ca::Shape{ height, width, channels }, ca::Dtype::UInt8()), frameId);
}
template <typename Exception>
std::string messageOf(const std::function<void()>& call)
{
    try
    {
        call();
    }
    catch (const Exception& error)
    {
        return error.what();
    }
    catch (const std::exception& error)
    {
        FAIL("Unexpected exception type: " << error.what());
    }
    FAIL("Expected an exception");
    return {};
}
std::string invalidArgument(const std::function<void()>& call)
{
    return messageOf<std::invalid_argument>(call);
}
// std::invalid_argument derives from std::logic_error, not std::runtime_error, so the two cannot be confused here.
std::string runtimeError(const std::function<void()>& call)
{
    return messageOf<std::runtime_error>(call);
}
bool contains(const std::string& text, const std::string& part)
{
    return text.find(part) != std::string::npos;
}

// RFC 6386 section 9.1: the frame tag's low bit is 0 for a keyframe, which also carries a start code and its size.
struct Vp8Header
{
    bool keyframe = false;
    int width = 0, height = 0;
};
Vp8Header parseVp8(const std::vector<uint8_t>& bytes)
{
    REQUIRE(bytes.size() >= 3);
    Vp8Header header;
    header.keyframe = (bytes[0] & 1) == 0;
    if (header.keyframe)
    {
        REQUIRE(bytes.size() >= 10);
        CHECK(bytes[3] == 0x9d);
        CHECK(bytes[4] == 0x01);
        CHECK(bytes[5] == 0x2a);
        header.width = (bytes[6] | (bytes[7] << 8)) & 0x3fff;
        header.height = (bytes[8] | (bytes[9] << 8)) & 0x3fff;
    }
    return header;
}

constexpr const char* g_kFingerprint =
    "AB:AB:AB:AB:AB:AB:AB:AB:AB:AB:AB:AB:AB:AB:AB:AB:AB:AB:AB:AB:AB:AB:AB:AB:AB:AB:AB:AB:AB:AB:AB:AB";
// A syntactically complete offer whose single media section is supplied by the test. No peer answers it, but local
// ICE gathering still completes, so answer() can succeed.
std::string offerWith(const std::vector<std::string>& media)
{
    std::string sdp =
        "v=0\r\no=- 1 1 IN IP4 127.0.0.1\r\ns=-\r\nt=0 0\r\na=group:BUNDLE 0\r\n"
        "a=ice-ufrag:abcd\r\na=ice-pwd:abcdefghijklmnopqrstuvwx\r\na=fingerprint:sha-256 " +
        std::string(g_kFingerprint) + "\r\na=setup:actpass\r\n";
    for (const auto& line : media)
    {
        sdp += line + "\r\n";
    }
    return sdp;
}
std::vector<std::string> videoSection(const std::string& direction, const std::vector<std::string>& codecs)
{
    std::vector<std::string> lines{ "m=video 9 UDP/TLS/RTP/SAVPF 96", "c=IN IP4 0.0.0.0", "a=mid:0", "a=" + direction,
                                    "a=rtcp-mux" };
    lines.insert(lines.end(), codecs.begin(), codecs.end());
    return lines;
}
std::string vp8Offer()
{
    return offerWith(videoSection("recvonly", { "a=rtpmap:96 VP8/90000" }));
}

// Receiver-side RTCP that can send a bandwidth estimate (REMB) with a chosen exponent. RtcpReceivingSession encodes an
// estimate with the smallest exponent that fits, so libdatachannel's decoding never exceeds 100 Mb/s through it.
class RembSender : public rtc::RtcpReceivingSession
{
public:
    // Send the next requested bitrate as this 18-bit mantissa with `exponent`, or encode it normally when negative.
    std::atomic<int> exponent{ -1 };
    bool requestBitrate(unsigned int bitrate, const rtc::message_callback& send) override
    {
        if (exponent < 0)
        {
            return rtc::RtcpReceivingSession::requestBitrate(bitrate, send);
        }
        auto message = rtc::make_message(rtc::RtcpRemb::SizeWithSSRCs(1), rtc::Message::Control);
        auto* remb = reinterpret_cast<rtc::RtcpRemb*>(message->data());
        remb->preparePacket(mSsrc, 1, 0);
        remb->setSsrc(0, mSsrc);
        // RFC draft-alvestrand-rmcat-remb: 8-bit SSRC count, 6-bit exponent, 18-bit mantissa, in network byte order.
        const uint32_t field = (1u << 24) | (static_cast<uint32_t>(exponent.load()) << 18) | (bitrate & 0x3ffffu);
        auto* bytes = reinterpret_cast<uint8_t*>(&remb->_bitrate);
        for (int index = 0; index < 4; ++index)
        {
            bytes[index] = static_cast<uint8_t>(field >> (24 - 8 * index));
        }
        send(message);
        return true;
    }
};

// A libdatachannel peer that offers to receive VP8 plus two data channels, and records what the session sends.
class Receiver
{
public:
    Receiver()
    {
        rtc::Configuration configuration;
        configuration.disableAutoNegotiation = true;
        peer = std::make_shared<rtc::PeerConnection>(configuration);
        rtc::Description::Video media("video", rtc::Description::Direction::RecvOnly);
        media.addVP8Codec(s_kPayloadType);
        track = peer->addTrack(media);
        track->setMediaHandler(rtcp);
        track->onMessage([this](rtc::binary data) { _receive(data); }, nullptr);
        captures = peer->createDataChannel("captures");
        captures->onMessage(nullptr,
                            [this](std::string message)
                            {
                                std::lock_guard<std::mutex> guard(lock);
                                metadata.push_back(std::move(message));
                                changed.notify_all();
                            });
        other = peer->createDataChannel("other");
        other->onClosed(
            [this]
            {
                std::lock_guard<std::mutex> guard(lock);
                otherClosed = true;
                changed.notify_all();
            });
        peer->onGatheringStateChange(
            [this](rtc::PeerConnection::GatheringState state)
            {
                std::lock_guard<std::mutex> guard(lock);
                gathered = state == rtc::PeerConnection::GatheringState::Complete;
                changed.notify_all();
            });
        peer->setLocalDescription(rtc::Description::Type::Offer);
        REQUIRE(waitFor([&] { return gathered; }));
    }
    ~Receiver()
    {
        peer->close();
    }
    std::string offer() const
    {
        return std::string(*peer->localDescription());
    }
    void accept(const std::string& answer)
    {
        peer->setRemoteDescription(rtc::Description(answer, "answer"));
    }
    bool waitFor(const std::function<bool()>& predicate, std::chrono::milliseconds timeout = 20s)
    {
        std::unique_lock<std::mutex> guard(lock);
        return changed.wait_for(guard, timeout, predicate);
    }

    static constexpr int s_kPayloadType = 96;
    std::shared_ptr<RembSender> rtcp = std::make_shared<RembSender>();
    std::shared_ptr<rtc::PeerConnection> peer;
    std::shared_ptr<rtc::Track> track;
    std::shared_ptr<rtc::DataChannel> captures, other;
    std::mutex lock;
    std::condition_variable changed;
    bool gathered = false, otherClosed = false;
    std::vector<bool> pictures; // Keyframe flag of each received picture, in arrival order.
    std::vector<std::string> metadata;

private:
    void _receive(const rtc::binary& data)
    {
        if (data.size() < sizeof(rtc::RtpHeader))
        {
            return;
        }
        const auto* header = reinterpret_cast<const rtc::RtpHeader*>(data.data());
        if (header->payloadType() != s_kPayloadType)
        {
            return;
        }
        const auto* body = reinterpret_cast<const uint8_t*>(header->getBody());
        const auto offset = static_cast<size_t>(body - reinterpret_cast<const uint8_t*>(data.data()));
        // The session's descriptor is 4 bytes; S marks the first packet of a picture.
        if (offset + 5 > data.size() || (body[0] & 0x10) == 0)
        {
            return;
        }
        std::lock_guard<std::mutex> guard(lock);
        pictures.push_back((body[4] & 1) == 0);
        changed.notify_all();
    }
};
}

TEST_SUITE("isaacsim.viewports.video")
{
    TEST_CASE("VideoEncoder rejects out-of-range construction and names the value")
    {
        CHECK(contains(invalidArgument([] { vv::VideoEncoder(0); }), "got 0"));
        CHECK(contains(invalidArgument([] { vv::VideoEncoder(240.5); }), "got 240.5"));
        const double nan = std::numeric_limits<double>::quiet_NaN();
        CHECK(contains(invalidArgument([&] { vv::VideoEncoder{ nan }; }), "nan"));
        CHECK(contains(invalidArgument([] { vv::VideoEncoder(60, "gpu"); }), "\"gpu\""));
        CHECK_NOTHROW(vv::VideoEncoder(240, "cpu"));
    }

    TEST_CASE("VideoEncoder codec selection follows the allowed codecs and locks the first choice")
    {
        vv::VideoEncoder unselected(60, "cpu");
        CHECK(unselected.statistics() ==
              vm::Metadata{
                  { "codec", "" }, { "encoder", "pending" }, { "encoder_fallback", "" }, { "gpu_staging", false } });
        CHECK(contains(runtimeError([&] { unselected.selectCodec(true, false); }), "No available video encoder"));
        CHECK(contains(invalidArgument([&] { unselected.selectCodec(true, true, 0, 720); }), "got 0x720"));
        CHECK(contains(invalidArgument([&] { unselected.selectCodec(true, true, 1280, 16385); }), "got 1280x16385"));
        CHECK(contains(invalidArgument([&] { unselected.selectCodec(true, true, 1280, 720, -1); }), "got -1"));
        // 16384 passes the general limit but exceeds VP8's 16383-pixel encoded size.
        CHECK(contains(invalidArgument([&] { unselected.selectCodec(true, true, 16384, 2); }), "16383"));
        CHECK(unselected.statistics()["codec"] == "");

        CHECK(unselected.selectCodec() == "vp8");
        CHECK(unselected.selectCodec(false, true) == "vp8");
        CHECK(contains(runtimeError([&] { unselected.selectCodec(true, false); }), "vp8 is not among"));
        const auto statistics = unselected.statistics();
        CHECK(statistics["codec"] == "vp8");
        CHECK(statistics["encoder"] == "vp8");
        CHECK(statistics["encoder_fallback"] == "");
    }

    TEST_CASE("VideoEncoder encodes decodable VP8 keyframes at even dimensions and honors forced keyframes")
    {
        vv::VideoEncoder encoder(30, "cpu");
        const auto first = parseVp8(encoder.encode(image(65, 97, 1), 0));
        CHECK(first.keyframe);
        CHECK(first.width == 98);
        CHECK(first.height == 66);
        CHECK_FALSE(parseVp8(encoder.encode(image(65, 97, 2), 3000)).keyframe);
        CHECK(parseVp8(encoder.encode(image(65, 97, 3), 6000, true)).keyframe);
        // A resize reopens the encoder, which starts with a keyframe of the new size.
        const auto resized = parseVp8(encoder.encode(image(32, 48, 4, 3), 9000));
        CHECK(resized.keyframe);
        CHECK(resized.width == 48);
        CHECK(resized.height == 32);
        CHECK(encoder.statistics()["encoder"] == "vp8");
        CHECK(encoder.statistics()["gpu_staging"] == false);
    }

    TEST_CASE("VideoEncoder rejects invalid captures and parameters without losing its state")
    {
        vv::VideoEncoder encoder(30, "cpu");
        CHECK(contains(invalidArgument([&] { encoder.encode(vm::ViewportFrame{}, 0); }), "no pixel array"));
        CHECK(contains(invalidArgument([&] { encoder.encode(image(8, 8), -1); }), "got -1"));
        CHECK(contains(invalidArgument([&] { encoder.encode(image(8, 8), 0, false, 99999); }), "got 99999"));
        CHECK(contains(invalidArgument([&] { encoder.encode(image(8, 8), 0, false, 100000001); }), "got 100000001"));
        auto floats = frameWith(ca::zeros(ca::Shape{ 8u, 8u, 4u }, ca::Dtype::Float32()));
        CHECK(contains(invalidArgument([&] { encoder.encode(floats, 0); }), "float32"));
        CHECK(contains(invalidArgument([&] { encoder.encode(image(8, 8, 1, 2), 0); }), "(8, 8, 2)"));
        auto flat = frameWith(ca::zeros(ca::Shape{ 8u, 8u }, ca::Dtype::UInt8()));
        CHECK(contains(invalidArgument([&] { encoder.encode(flat, 0); }), "(8, 8)"));
        CHECK(encoder.statistics()["codec"] == "");

        CHECK(parseVp8(encoder.encode(image(8, 8), 100)).keyframe);
        CHECK(contains(invalidArgument([&] { encoder.encode(image(8, 8, 2), 100); }), "previous timestamp 100"));
        // The 16384-pixel width passes frame validation, but VP8 is already selected and cannot encode it.
        CHECK(contains(invalidArgument([&] { encoder.encode(image(2, 16384, 3), 200); }), "got 16384x2"));
        CHECK_FALSE(encoder.encode(image(8, 8, 4), 300).empty());
    }

    TEST_CASE("VideoEncoder waits for CUDA producers before staging NVENC input")
    {
        const auto& cuda = isaacsim::common::cuda::CudaRuntime::getInstance();
        if (!cuda.isLoaded() || cuda.getDeviceCount() == 0)
        {
            MESSAGE("CUDA is unavailable; skipping");
            return;
        }
        vv::VideoEncoder encoder(30, "auto");
        if (encoder.selectCodec(true, true, 256, 256, 0) != "h264")
        {
            MESSAGE("NVENC is unavailable: " << encoder.statistics()["encoder_fallback"].get<std::string>());
            return;
        }
        auto frame = frameWith(ca::zeros(ca::Shape{ 256u, 256u, 4u }, ca::Dtype::UInt8(), ca::Device::Cuda(0)));
        std::atomic<int> waits{ 0 };
        frame.storage.waitReady = [&] { ++waits; };
        CHECK_FALSE(encoder.encode(frame, 0).empty());
        CHECK(waits == 1);
        CHECK(encoder.statistics()["encoder"] == "nvenc-cuda");
        CHECK(encoder.statistics()["gpu_staging"] == true);
    }

    // H.264 NAL unit types of an Annex B stream: 5 is an IDR slice, 7 a sequence parameter set.
    std::vector<int> nalTypes(const std::vector<uint8_t>& stream)
    {
        std::vector<int> types;
        for (size_t index = 0; index + 3 < stream.size(); ++index)
        {
            if (stream[index] == 0 && stream[index + 1] == 0 && stream[index + 2] == 1)
            {
                types.push_back(stream[index + 3] & 0x1F);
                index += 2;
            }
        }
        return types;
    }

    TEST_CASE("VideoEncoder applies a changed bitrate to an open NVENC session")
    {
        vv::VideoEncoder encoder(30, "auto");
        // The probe opens the session at the 3000000 default, so each bitrate below reconfigures it.
        if (encoder.selectCodec(true, true, 256, 256, 0) != "h264")
        {
            MESSAGE("NVENC is unavailable: " << encoder.statistics()["encoder_fallback"].get<std::string>());
            return;
        }
        auto frame = [](uint64_t frameId) {
            return frameWith(ca::zeros(ca::Shape{ 256u, 256u, 4u }, ca::Dtype::UInt8()), frameId);
        };
        auto types = nalTypes(encoder.encode(frame(1), 3000, true, 100000000));
        CHECK(std::find(types.begin(), types.end(), 5) != types.end());
        // The open session is reconfigured, not reopened: a new session would start with an IDR picture and a sequence
        // parameter set, while a reconfigured one continues its group of pictures with a predicted picture. The
        // group of pictures is 30 frames at 30 fps, so no scheduled IDR falls on these frames.
        for (const auto& [frameId, bitrate] : { std::pair<uint64_t, uint32_t>{ 2, 100000 }, { 3, 100000000 } })
        {
            CAPTURE(bitrate);
            types = nalTypes(encoder.encode(frame(frameId), int64_t(frameId) * 3000, false, bitrate));
            CHECK_FALSE(types.empty());
            CHECK(std::find(types.begin(), types.end(), 5) == types.end());
            CHECK(std::find(types.begin(), types.end(), 7) == types.end());
        }
        CHECK(encoder.statistics()["encoder"] == "nvenc");
    }

    TEST_CASE("WebRtcSession validates construction and keeps credentials out of statistics")
    {
        auto none = []() -> std::optional<vm::ViewportFrame> { return std::nullopt; };
        CHECK(contains(invalidArgument([] { vv::WebRtcSession({}); }), "frame reader"));
        CHECK(contains(invalidArgument([&] { vv::WebRtcSession(none, 0); }), "got 0"));
        CHECK(contains(invalidArgument([&] { vv::WebRtcSession(none, 60, {}, "gpu"); }), "\"gpu\""));
        CHECK(contains(invalidArgument([&] { vv::WebRtcSession(none, 60, { { "", "", "" } }); }), "ICE server URL"));

        vv::WebRtcSession session(none, 60, { { "turn:turn.example.com:3478", "user", "secret-credential" } }, "cpu");
        const auto statistics = session.statistics();
        CHECK(statistics["state"] == "new");
        CHECK(statistics["bitrate"] == 3000000);
        CHECK(statistics["frames_submitted"] == 0);
        CHECK(statistics["error"] == "");
        CHECK_FALSE(statistics.contains("frame_metadata"));
        CHECK_FALSE(contains(statistics.dump(), "secret-credential"));
    }

    TEST_CASE("WebRtcSession leaves the session unchanged when an offer is refused before negotiation")
    {
        std::atomic<int> reads{ 0 };
        vv::WebRtcSession session(
            [&]() -> std::optional<vm::ViewportFrame>
            {
                ++reads;
                return std::nullopt;
            },
            60, {}, "cpu");
        CHECK(contains(invalidArgument([&] { session.answer(std::string(1024 * 1024 + 1, 'v')); }), "1048577 bytes"));
        CHECK(contains(invalidArgument([&] { session.answer(vp8Offer(), 0ms); }), "(0, 86400000] ms, got 0 ms"));
        CHECK(contains(invalidArgument([&] { session.answer(vp8Offer(), 86400001ms); }), "got 86400001 ms"));
        // The largest duration must not overflow into an immediate deadline.
        CHECK(contains(invalidArgument([&] { session.answer(vp8Offer(), std::chrono::milliseconds::max()); }),
                       "got " + std::to_string(std::chrono::milliseconds::max().count()) + " ms"));
        CHECK(session.statistics()["state"] == "new");
        CHECK(reads == 0);

        session.close();
        session.close();
        CHECK(session.statistics()["state"] == "closed");
        CHECK(contains(runtimeError([&] { session.answer(vp8Offer()); }), "closed"));
        CHECK(reads == 0);
    }

    TEST_CASE("WebRtcSession rejects offers without a receiving VP8 or baseline H.264 track")
    {
        const std::vector<std::pair<std::string, std::string>> offers{
            { "send-only VP8", offerWith(videoSection("sendonly", { "a=rtpmap:96 VP8/90000" })) },
            { "VP8 at another clock rate", offerWith(videoSection("recvonly", { "a=rtpmap:96 VP8/48000" })) },
            { "H.264 packetization mode 0",
              offerWith(videoSection(
                  "recvonly", { "a=rtpmap:96 H264/90000", "a=fmtp:96 profile-level-id=42e01f;packetization-mode=0" })) },
            { "H.264 High profile",
              offerWith(videoSection(
                  "recvonly", { "a=rtpmap:96 H264/90000", "a=fmtp:96 profile-level-id=64001f;packetization-mode=1" })) },
            { "H.264 with an fmtp field lacking a value",
              offerWith(
                  videoSection("recvonly", { "a=rtpmap:96 H264/90000", "a=fmtp:96 baseline;packetization-mode=1" })) },
            { "removed video section", offerWith({ "m=video 0 UDP/TLS/RTP/SAVPF 96", "c=IN IP4 0.0.0.0", "a=mid:0",
                                                   "a=recvonly", "a=rtcp-mux", "a=rtpmap:96 VP8/90000" }) },
        };
        for (const auto& [name, offer] : offers)
        {
            CAPTURE(name);
            std::atomic<int> reads{ 0 };
            vv::WebRtcSession session(
                [&]() -> std::optional<vm::ViewportFrame>
                {
                    ++reads;
                    return std::nullopt;
                },
                60, {}, "auto");
            CHECK(contains(invalidArgument([&] { session.answer(offer); }), "no receiving VP8 or H.264"));
            // The codec check precedes the first read, and any failure after the guards closes the session.
            CHECK(reads == 0);
            CHECK(session.statistics()["state"] == "closed");
        }
    }

    TEST_CASE("WebRtcSession closes after failures while reading the initial capture or selecting a codec")
    {
        SUBCASE("The reader's exception propagates unchanged")
        {
            struct ReaderFailure : std::exception
            {
            };
            vv::WebRtcSession session([]() -> std::optional<vm::ViewportFrame> { throw ReaderFailure(); }, 60, {}, "cpu");
            CHECK_THROWS_AS(session.answer(vp8Offer()), ReaderFailure);
            CHECK(session.statistics()["state"] == "closed");
        }
        SUBCASE("A two-dimensional initial capture is rejected")
        {
            vv::WebRtcSession session(
                [] {
                    return std::optional(frameWith(ca::zeros(ca::Shape{ 4u, 4u }, ca::Dtype::UInt8())));
                },
                60, {}, "cpu");
            CHECK(contains(invalidArgument([&] { session.answer(vp8Offer()); }), "got (4, 4)"));
            CHECK(session.statistics()["state"] == "closed");
        }
        SUBCASE("The CPU encoder cannot answer an H.264-only offer")
        {
            vv::WebRtcSession session([] { return std::optional(image(8, 8)); }, 60, {}, "cpu");
            const auto h264 = offerWith(videoSection(
                "recvonly", { "a=rtpmap:96 H264/90000", "a=fmtp:96 profile-level-id=42e01f;packetization-mode=1" }));
            CHECK(contains(runtimeError([&] { session.answer(h264); }), "No available video encoder"));
            CHECK(session.statistics()["state"] == "closed");
        }
    }

    TEST_CASE("WebRtcSession accepts exactly one offer")
    {
        vv::WebRtcSession session([] { return std::optional(image(64, 96)); }, 60, {}, "cpu");
        // The longest timeout is accepted; gathering completes long before it.
        const auto answer = session.answer(vp8Offer(), std::chrono::hours(24));
        CHECK(contains(answer, "VP8/90000"));
        CHECK(contains(answer, "a=sendonly"));
        CHECK(session.statistics()["codec"] == "vp8");
        CHECK(contains(runtimeError([&] { session.answer(vp8Offer()); }), "already accepted"));
        CHECK(session.statistics()["state"] != "closed");
        session.close();
        CHECK(session.statistics()["state"] == "closed");
    }

    TEST_CASE("WebRtcSession streams to a receiver and reacts to its feedback")
    {
        // The first reads return nothing; the session keeps polling until a capture arrives. Each later capture is
        // new, so the encoder sends delta frames and only a request or its periodic interval forces a keyframe.
        std::atomic<uint64_t> reads{ 0 };
        Receiver receiver;
        vv::WebRtcSession session(
            [&]() -> std::optional<vm::ViewportFrame>
            {
                const auto read = ++reads;
                if (read <= 3)
                {
                    return std::nullopt;
                }
                return image(32, 32, read);
            },
            240, {}, "cpu");
        receiver.accept(session.answer(receiver.offer()));

        REQUIRE(receiver.waitFor([&] { return receiver.pictures.size() >= 5; }));
        CHECK(reads > 3);
        {
            std::lock_guard<std::mutex> guard(receiver.lock);
            CHECK(receiver.pictures.front());
        }
        CHECK(receiver.waitFor([&] { return receiver.otherClosed; }));
        REQUIRE(receiver.waitFor([&] { return !receiver.metadata.empty(); }));
        {
            std::lock_guard<std::mutex> guard(receiver.lock);
            const auto message = vm::Metadata::parse(receiver.metadata.front());
            CHECK(message.contains("rtp_timestamp"));
            CHECK(message["capture"]["source"] == "test");
        }

        SUBCASE("A picture loss indication forces a keyframe")
        {
            // VP8's periodic keyframe interval is 240 pictures at this rate, so a keyframe within 120 pictures of the
            // request, following a delta picture, comes from the request.
            size_t requested = 0;
            REQUIRE(receiver.waitFor(
                [&]
                {
                    requested = receiver.pictures.size();
                    return requested >= 2 && !receiver.pictures.back();
                }));
            size_t lastKeyframe = 0;
            {
                std::lock_guard<std::mutex> guard(receiver.lock);
                for (size_t index = 0; index < receiver.pictures.size(); ++index)
                {
                    lastKeyframe = receiver.pictures[index] ? index : lastKeyframe;
                }
            }
            REQUIRE(requested - lastKeyframe < 100);
            REQUIRE(receiver.track->requestKeyframe());
            CHECK(receiver.waitFor(
                [&]
                {
                    for (size_t index = requested; index < receiver.pictures.size() && index < requested + 120; ++index)
                    {
                        if (receiver.pictures[index])
                        {
                            return true;
                        }
                    }
                    return false;
                }));
        }
        SUBCASE("Bandwidth estimates set the target bitrate, clamped to its limits")
        {
            auto bitrate = [&] { return session.statistics()["bitrate"].get<uint64_t>(); };
            auto waitBitrate = [&](uint64_t expected)
            {
                const auto deadline = std::chrono::steady_clock::now() + 20s;
                while (bitrate() != expected && std::chrono::steady_clock::now() < deadline)
                {
                    std::this_thread::sleep_for(10ms);
                }
                return bitrate();
            };
            // libdatachannel 0.23.2 decodes a REMB as mantissa * exponent^2 rather than mantissa * 2^exponent, so
            // only exponents 2 and 4 round trip and exponent 0 (below 262144 b/s) decodes as 0. These values avoid the
            // others.
            REQUIRE(receiver.track->requestBitrate(2500000));
            CHECK(waitBitrate(2500000) == 2500000);
            REQUIRE(receiver.track->requestBitrate(1));
            CHECK(waitBitrate(100000) == 100000);
            // A peer that encodes with exponent 20 or more reaches the upper limit: 262143 * 20^2 is 104857200.
            receiver.rtcp->exponent = 20;
            REQUIRE(receiver.track->requestBitrate(0x3ffff));
            CHECK(waitBitrate(100000000) == 100000000);
        }

        const auto statistics = session.statistics();
        CHECK(statistics["frames_submitted"].get<uint64_t>() >= 5);
        CHECK(statistics["packets_sent"].get<uint64_t>() >= statistics["frames_submitted"].get<uint64_t>());
        CHECK(statistics["bytes_sent"].get<uint64_t>() > 0);
        session.close();
        CHECK(session.statistics()["state"] == "closed");
    }

    TEST_CASE("WebRtcSession releases the reader when it closes")
    {
        auto token = std::make_shared<int>(0);
        vv::WebRtcSession session([token]() -> std::optional<vm::ViewportFrame> { return image(16, 16); }, 60, {}, "cpu");
        CHECK(token.use_count() == 2);
        session.answer(vp8Offer());
        session.close();
        CHECK(token.use_count() == 1);
        session.close();
        CHECK(contains(runtimeError([&] { session.answer(vp8Offer()); }), "closed"));
    }

    TEST_CASE("WebRtcSession reports a reader failure on the media worker")
    {
        std::string message, expected;
        bool notStd = false;
        SUBCASE("The reader's message is reported")
        {
            message = expected = "reader failed";
        }
        SUBCASE("An empty message is replaced, and the failure still sticks")
        {
            expected = "WebRTC media worker failed without a message";
        }
        SUBCASE("An exception that is not a std::exception is reported the same way")
        {
            notStd = true;
            expected = "WebRTC media worker failed without a message";
        }
        std::atomic<int> reads{ 0 };
        Receiver receiver;
        vv::WebRtcSession session(
            [&]() -> std::optional<vm::ViewportFrame>
            {
                if (++reads == 1)
                {
                    return image(16, 16);
                }
                if (notStd)
                {
                    throw 42;
                }
                throw std::runtime_error(message);
            },
            60, {}, "cpu");
        receiver.accept(session.answer(receiver.offer()));
        const auto deadline = std::chrono::steady_clock::now() + 20s;
        while (session.statistics()["state"] != "failed" && std::chrono::steady_clock::now() < deadline)
        {
            std::this_thread::sleep_for(10ms);
        }
        const auto statistics = session.statistics();
        CHECK(statistics["state"] == "failed");
        CHECK(statistics["error"] == expected);
        // The initial capture was sent before the worker's first read failed.
        CHECK(statistics["frames_submitted"] == 1);

        // The receiver leaving changes the connection state, but the failure stays reported.
        receiver.peer->close();
        const auto settle = std::chrono::steady_clock::now() + 3s;
        while (session.statistics()["state"] == "failed" && std::chrono::steady_clock::now() < settle)
        {
            std::this_thread::sleep_for(10ms);
        }
        CHECK(session.statistics()["state"] == "failed");
        session.close();
        CHECK(session.statistics()["state"] == "closed");
        CHECK(session.statistics()["error"] == expected);
    }
}
