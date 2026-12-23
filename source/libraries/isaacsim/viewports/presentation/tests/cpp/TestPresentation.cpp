// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/cuda/CudaRuntime.hpp>
#include <isaacsim/common/system/SharedLibrary.hpp>
#include <isaacsim/viewports/manager/Frame.hpp>
#include <isaacsim/viewports/presentation/FrameEncoder.hpp>
#include <isaacsim/viewports/presentation/LocalTextureServer.hpp>
#include <isaacsim/viewports/presentation/NvJpegEncoder.hpp>
#include <isaacsim/viewports/presentation/Presentation.hpp>
#include <isaacsim/viewports/presentation/SharedFrameBuffer.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
#if defined(__linux__)
#    include <sys/mman.h>
#    include <sys/socket.h>
#    include <sys/stat.h>
#    include <sys/types.h>
#    include <sys/un.h>

#    include <fcntl.h>
#    include <stdlib.h> // mkdtemp, setenv, unsetenv
#    include <unistd.h>
#endif

namespace vp = isaacsim::viewports::presentation;
namespace vm = isaacsim::viewports::manager;
namespace ca = isaacsim::common::array;

namespace
{
ca::Array rgba(uint32_t height, uint32_t width)
{
    return ca::zeros(ca::Shape{ height, width, uint32_t(4) }, ca::Dtype::UInt8());
}
vm::ViewportFrame frameWith(ca::Array pixels)
{
    vm::ViewportFrame frame;
    frame.storage.pixels = std::move(pixels);
    frame.frameId = 1;
    frame.source = "test";
    return frame;
}
std::string invalidArgument(const std::function<void()>& call)
{
    try
    {
        call();
    }
    catch (const std::invalid_argument& error)
    {
        return error.what();
    }
    FAIL("Expected std::invalid_argument");
    return {};
}
std::string runtimeError(const std::function<void()>& call)
{
    try
    {
        call();
    }
    catch (const std::invalid_argument& error)
    {
        FAIL("Expected std::runtime_error, got std::invalid_argument: " << error.what());
    }
    catch (const std::runtime_error& error)
    {
        return error.what();
    }
    FAIL("Expected std::runtime_error");
    return {};
}

// CTest passes the stand-in's path at run time, so the tests still find it when CI runs them from another directory.
std::string fakeNvJpegLibrary()
{
    const char* path = std::getenv("ISAACSIM_TEST_FAKE_NVJPEG_LIBRARY");
    REQUIRE_MESSAGE(
        (path != nullptr && *path != '\0'), "Run through CTest, which sets ISAACSIM_TEST_FAKE_NVJPEG_LIBRARY");
    return path;
}

class Session final : public vp::PresentationSession
{
public:
    void close() override
    {
        closed = true;
    }
    bool closed = false;
};
}

TEST_CASE("Native shared capture survives transport destruction and feeds image codecs")
{
    std::optional<vm::ViewportFrame> received;
    {
        vp::SharedFrameBuffer producer(4096, 2);
        vp::SharedFrameBuffer consumer(producer.getHandles());
        auto frame = frameWith(rgba(16, 16));
        frame.frameId = UINT64_MAX;
        REQUIRE(producer.publish(frame));
        received = consumer.readFrame();
        REQUIRE(received);
        CHECK(received->frameId == UINT64_MAX);
        // Both slots remain readable while leased; publication drops instead of overwriting them.
        REQUIRE(producer.publish(frame));
        auto second = consumer.readFrame();
        REQUIRE(second);
        CHECK_FALSE(producer.publish(frame));
    }
    auto pixels = vm::readPixels(*received);
    vp::FrameEncoder jpeg("jpeg");
    const auto encoded = jpeg.encode(pixels);
    CHECK(encoded.encoding == "jpeg");
    REQUIRE(encoded.bytes.size() > 2);
    CHECK(encoded.bytes[0] == 0xff);
    CHECK(encoded.bytes[1] == 0xd8);
    const auto png = vp::encodePng(pixels);
    REQUIRE(png.size() > 8);
    CHECK(png[0] == 0x89);
    CHECK(png[1] == 'P');
}

TEST_CASE("Native encoder fallback reports the codec actually delivered")
{
    auto pixels = rgba(8, 8);
    vp::FrameEncoder encoder(
        [](const ca::Array&) -> std::vector<uint8_t> { throw std::runtime_error("Encoder unavailable"); }, std::nullopt);
    CHECK(encoder.encode(pixels).encoding == "png");
    CHECK(encoder.getJpegError()->find("Encoder unavailable") != std::string::npos);
}

TEST_CASE("A strict provider failure propagates and keeps JPEG selected")
{
    int calls = 0;
    vp::FrameEncoder encoder(
        [&](const ca::Array&) -> std::vector<uint8_t>
        {
            ++calls;
            throw std::runtime_error("provider failed");
        },
        std::nullopt, {}, true);
    CHECK(runtimeError([&] { encoder.encode(rgba(2, 2)); }) == "provider failed");
    CHECK(runtimeError([&] { encoder.encode(rgba(2, 2)); }) == "provider failed");
    CHECK(calls == 2);
    CHECK(encoder.getEncoding() == "jpeg");
    CHECK_FALSE(encoder.getJpegError());
}

TEST_CASE("Encoder cleanup runs once; close rethrows its exception and the destructor swallows it")
{
    int calls = 0;
    auto cleanup = [&]
    {
        ++calls;
        throw std::runtime_error("cleanup failed");
    };
    {
        vp::FrameEncoder encoder({}, std::nullopt, cleanup);
        CHECK(runtimeError([&] { encoder.close(); }) == "cleanup failed");
        encoder.close();
        CHECK(runtimeError([&] { encoder.encode(rgba(2, 2)); }).find("closed") != std::string::npos);
    }
    CHECK(calls == 1);
    {
        vp::FrameEncoder encoder({}, std::nullopt, cleanup);
    }
    CHECK(calls == 2);
}

TEST_CASE("Native codecs reject unknown codecs, quality and pixel layouts by name")
{
    CHECK(invalidArgument([] { vp::FrameEncoder("webp"); }).find("got webp") != std::string::npos);
    CHECK(invalidArgument([] { vp::FrameEncoder("jpeg", 0); }).find("got 0") != std::string::npos);
    CHECK(invalidArgument([] { vp::FrameEncoder("jpeg", 101); }).find("got 101") != std::string::npos);
    const auto rgb = ca::zeros(ca::Shape{ uint32_t(2), uint32_t(2), uint32_t(3) }, ca::Dtype::UInt8());
    CHECK(invalidArgument([&] { vp::encodePng(rgb); }).find("(2, 2, 3) uint8 on cpu") != std::string::npos);
    vp::FrameEncoder png("png");
    CHECK(png.getEncoding() == "png");
    CHECK(png.encode(rgba(2, 2)).encoding == "png");
}

TEST_CASE("nvJPEG validates its arguments before loading and names unloadable libraries")
{
    CHECK(invalidArgument([] { vp::NvJpegEncoder({ "missing" }, { "missing" }, 0); }).find("got 0") != std::string::npos);
    CHECK(invalidArgument([] { vp::NvJpegEncoder({ "missing" }, { "missing" }, 90, -1); }).find("got -1") !=
          std::string::npos);
    const auto missing = runtimeError([] { vp::NvJpegEncoder({ "isaacsim-missing-nvjpeg" }, { "missing" }); });
    CHECK(missing.find("nvJPEG library is not loadable") != std::string::npos);
    CHECK(missing.find("isaacsim-missing-nvjpeg") != std::string::npos);
#if defined(__linux__)
    // The C library loads but exports no nvJPEG function.
    CHECK(runtimeError([] { vp::NvJpegEncoder({ "libc.so.6" }, { "libc.so.6" }); }).find("nvjpegCreateSimple") !=
          std::string::npos);
    // Empty candidate lists fall back to the toolkit search, which tries the override first.
    const char* previous = std::getenv("ISAACSIM_NVJPEG_LIBRARY");
    const std::optional<std::string> saved = previous ? std::optional<std::string>(previous) : std::nullopt;
    setenv("ISAACSIM_NVJPEG_LIBRARY", "/isaacsim-missing/libnvjpeg-override.so", 1);
    try
    {
        vp::NvJpegEncoder encoder;
        encoder.close();
        MESSAGE("nvJPEG loaded from the platform search; the override's failure is not reported");
    }
    catch (const std::runtime_error& error)
    {
        CHECK(std::string(error.what()).find("libnvjpeg-override.so") != std::string::npos);
    }
    if (saved)
    {
        setenv("ISAACSIM_NVJPEG_LIBRARY", saved->c_str(), 1);
    }
    else
    {
        unsetenv("ISAACSIM_NVJPEG_LIBRARY");
    }
#endif
}

TEST_CASE("nvJPEG sets the requested quality on the requested device and reports a missing device as runtime_error")
{
    // The fake library stands in for both nvJPEG and the CUDA runtime; the device is selected through the real CUDA
    // runtime.
    const std::string fake = fakeNvJpegLibrary();
    auto library = isaacsim::common::system::SharedLibrary::openFirst({ std::filesystem::u8path(fake) });
    REQUIRE(library.isLoaded());
    const auto quality = library.getFunction<int (*)()>("fakeNvJpegQuality");

    // A device that does not exist is a std::runtime_error, not the CUDA runtime's own exception type, whether or not
    // CUDA is available.
    const auto missingDevice = runtimeError([&] { vp::NvJpegEncoder({ fake }, { fake }, 90, 4096); });
    CHECK_FALSE(missingDevice.empty());

    const auto& cuda = isaacsim::common::cuda::CudaRuntime::getInstance();
    if (!cuda.isLoaded() || cuda.getDeviceCount() == 0)
    {
        MESSAGE("CUDA is unavailable; skipping the encoder on device 0");
        return;
    }
    const auto devices = static_cast<int>(cuda.getDeviceCount());
    vp::NvJpegEncoder encoder({ fake }, { fake }, 37, 0);
    CHECK(quality() == 37);
    CHECK(encoder.encode(ca::zeros(ca::Shape{ uint32_t(2), uint32_t(2), uint32_t(3) }, ca::Dtype::UInt8())).empty());
    // The stand-in reads the current device from the real CUDA driver, as the multi-device test relies on.
    CHECK(library.getFunction<int (*)()>("fakeNvJpegCopyDevice")() == 0);
    // The last device exists, so only the ordinal decides whether construction succeeds.
    vp::NvJpegEncoder last({ fake }, { fake }, 64, devices - 1);
    CHECK(quality() == 64);
    CHECK_FALSE(runtimeError([&] { vp::NvJpegEncoder({ fake }, { fake }, 90, devices); }).empty());
    encoder.close();
    CHECK(library.getFunction<int (*)()>("fakeNvJpegFreeDevice")() == 0);
    last.close();
}

TEST_CASE("nvJPEG encodes and releases on the constructed device, not on the caller's current device")
{
    const auto& cuda = isaacsim::common::cuda::CudaRuntime::getInstance();
    if (!cuda.isLoaded() || cuda.getDeviceCount() < 2)
    {
        MESSAGE(
            "Fewer than two CUDA devices; with one device the constructed device is always the current one, so "
            "the device used by encode and close cannot be told apart");
        return;
    }
    const std::string fake = fakeNvJpegLibrary();
    auto library = isaacsim::common::system::SharedLibrary::openFirst({ std::filesystem::u8path(fake) });
    REQUIRE(library.isLoaded());
    const auto copyDevice = library.getFunction<int (*)()>("fakeNvJpegCopyDevice");
    const auto freeDevice = library.getFunction<int (*)()>("fakeNvJpegFreeDevice");
    // Earlier cases leave the recorded devices set; clear them so that the checks below see only this case's calls.
    library.getFunction<void (*)()>("fakeNvJpegReset")();

    const int target = static_cast<int>(cuda.getDeviceCount()) - 1;
    vp::NvJpegEncoder encoder({ fake }, { fake }, 90, target);
    // The caller's current device is another one; encode and close select the constructed device around their calls.
    REQUIRE(cuda.setDevice(0));
    CHECK(encoder.encode(ca::zeros(ca::Shape{ uint32_t(2), uint32_t(2), uint32_t(3) }, ca::Dtype::UInt8())).empty());
    CHECK(copyDevice() == target);
    encoder.close();
    CHECK(freeDevice() == target);
    int current = -1;
    REQUIRE(cuda.getDevice(&current));
    CHECK(current == 0);
}

TEST_CASE("Negotiation follows the deployment's transport order, then the codec order")
{
    const std::vector<vp::PresentationOffer> offers{
        { "http", "png" },        { "webrtc", "h264" },
        { "shared_cpu", "none" }, { "shared_gpu", "none", "cuda" },
        { "direct", "none" },     { "direct_gpu", "none", "cuda" },
    };
    CHECK(offers[vp::negotiate(offers, offers, vp::Deployment::eInProcess)].transport == "direct_gpu");
    CHECK(offers[vp::negotiate(offers, offers, vp::Deployment::eLocal)].transport == "shared_gpu");
    CHECK(offers[vp::negotiate(offers, offers, vp::Deployment::eRemote)].transport == "webrtc");
    // Only offers that the consumer lists identically qualify.
    const std::vector<vp::PresentationOffer> consumer{ offers[0], offers[2], { "direct_gpu", "none", "cpu" } };
    CHECK(offers[vp::negotiate(offers, consumer, vp::Deployment::eInProcess)].transport == "shared_cpu");
    vp::PresentationRequest request;
    request.transport = "http";
    CHECK(vp::negotiate(offers, offers, vp::Deployment::eInProcess, request) == 0);

    std::vector<vp::PresentationOffer> codecs{
        { "http", "png" }, { "http", "jpeg" }, { "http", "av1" }, { "http", "h264" }, { "http", "none" }
    };
    std::vector<std::string> order;
    while (!codecs.empty())
    {
        const auto index = vp::negotiate(codecs, codecs, vp::Deployment::eRemote);
        order.push_back(codecs[index].codec);
        codecs.erase(codecs.begin() + static_cast<std::ptrdiff_t>(index));
    }
    CHECK(order == std::vector<std::string>{ "none", "h264", "av1", "jpeg", "png" });
    // An unknown codec ranks last; the first of equally ranked offers wins.
    const std::vector<vp::PresentationOffer> ties{ { "http", "x" }, { "http", "y" }, { "http", "x" } };
    CHECK(vp::negotiate(ties, ties, vp::Deployment::eRemote) == 0);

    request = {};
    request.lossless = true;
    const std::vector<vp::PresentationOffer> lossy{ { "http", "jpeg", "cpu", false, false } };
    CHECK(invalidArgument([&] { vp::negotiate(lossy, lossy, vp::Deployment::eRemote, request); }).find("lossless=true") !=
          std::string::npos);
    CHECK(invalidArgument([&] { vp::negotiate(lossy, lossy, static_cast<vp::Deployment>(7)); }).find("7") !=
          std::string::npos);
}

TEST_CASE("The registry runs only the selected factory and reports invalid providers")
{
    vp::PresentationRegistry registry;
    CHECK(registry.getOffers().empty());
    std::vector<std::string> calls;
    vm::Metadata received;
    auto session = std::make_shared<Session>();
    const vp::PresentationOffer local{ "shared_cpu", "none" }, remote{ "http", "png" }, empty{ "http", "jpeg" };
    registry.registerProvider(local,
                              [&](const vm::Metadata&)
                              {
                                  calls.push_back("local");
                                  return session;
                              });
    registry.registerProvider(remote,
                              [&](const vm::Metadata& options)
                              {
                                  calls.push_back("remote");
                                  received = options;
                                  return session;
                              });
    registry.registerProvider(empty, [](const vm::Metadata&) { return std::shared_ptr<vp::PresentationSession>(); });
    const auto offers = registry.getOffers();
    REQUIRE(offers.size() == 3);
    CHECK(offers[0].transport == "shared_cpu");
    CHECK(offers[1].transport == "http");
    CHECK(offers[2].codec == "jpeg");

    const auto [offer, opened] =
        registry.open({ local, remote }, vp::Deployment::eRemote, {}, vm::Metadata{ { "width", 4 } });
    CHECK(offer.codec == "png");
    CHECK(opened == session);
    CHECK(calls == std::vector<std::string>{ "remote" });
    CHECK(received == vm::Metadata{ { "width", 4 } });
    CHECK(invalidArgument([&] { registry.registerProvider(local, [](const vm::Metadata&) { return nullptr; }); })
              .find("already registered") != std::string::npos);
    CHECK(invalidArgument(
              [&] {
                  registry.registerProvider({ "webrtc", "h264" }, {});
              })
              .find("webrtc") != std::string::npos);
    CHECK(registry.getOffers().size() == 3);
    CHECK(runtimeError([&] { registry.open(std::vector<vp::PresentationOffer>{ empty }, vp::Deployment::eRemote); })
              .find("returned no session") != std::string::npos);
    CHECK(invalidArgument([&] { registry.open(std::vector<vp::PresentationOffer>{ local }, vp::Deployment::eRemote); })
              .find("No compatible") != std::string::npos);
    const vp::PresentationOffer failing{ "webrtc", "h264" };
    registry.registerProvider(failing,
                              [](const vm::Metadata&) -> std::shared_ptr<vp::PresentationSession>
                              { throw std::logic_error("factory failed"); });
    CHECK_THROWS_AS(
        registry.open(std::vector<vp::PresentationOffer>{ failing }, vp::Deployment::eRemote), std::logic_error);
}

TEST_CASE("Shared buffers reject out-of-range layouts and unsupported frames")
{
    CHECK(invalidArgument([] { vp::SharedFrameBuffer(0); }).find("got 0") != std::string::npos);
    CHECK(invalidArgument([] { vp::SharedFrameBuffer(512 * 1024 * 1024 + 1); }).find("got 536870913") !=
          std::string::npos);
    CHECK(invalidArgument([] { vp::SharedFrameBuffer(64, 1); }).find("got 1") != std::string::npos);
    CHECK(invalidArgument([] { vp::SharedFrameBuffer(64, 17); }).find("got 17") != std::string::npos);
    vp::SharedFrameBuffer buffer(4096, 2);
    CHECK_FALSE(buffer.readFrame());

    auto frame = frameWith(rgba(4, 4));
    for (int index = 0; index < 64; ++index)
    {
        std::array<double, 16> identity{};
        frame.transforms.emplace_back("/World/" + std::string(64, 'p') + std::to_string(index), identity);
    }
    CHECK(invalidArgument([&] { buffer.publish(frame); }).find("4096 bytes") != std::string::npos);

    const auto rgb = ca::zeros(ca::Shape{ uint32_t(4), uint32_t(4), uint32_t(3) }, ca::Dtype::UInt8());
    CHECK(invalidArgument([&] { buffer.publish(frameWith(rgb)); }).find("(4, 4, 3)") != std::string::npos);
    CHECK(invalidArgument([&] { buffer.publish(frameWith(rgba(64, 64))); }).find("capacity") != std::string::npos);

    frame = frameWith(rgba(4, 4));
    frame.depth = vm::DepthAttachment{ {}, "test", 0, 1 };
    frame.depth->storage.pixels = ca::zeros(ca::Shape{ uint32_t(4), uint32_t(4) }, ca::Dtype::Float32());
    frame.depth->storage.memory = "cuda";
    CHECK(invalidArgument([&] { buffer.publish(frame); }).find("in memory cuda") != std::string::npos);
    frame.depth->storage.memory = "cpu";
    int waits = 0;
    frame.depth->storage.waitReady = [&] { ++waits; };
    REQUIRE(buffer.publish(frame));
    CHECK(waits == 1);
    const auto received = buffer.readFrame();
    REQUIRE(received);
    REQUIRE(received->depth);
    CHECK(received->depth->storage.pixels->shape() == ca::Shape{ uint32_t(4), uint32_t(4) });
}

#if defined(__linux__)
namespace
{
int memfd(size_t size, bool sealed)
{
    const int fd = memfd_create("isaacsim-test", MFD_CLOEXEC | MFD_ALLOW_SEALING);
    REQUIRE(fd >= 0);
    REQUIRE(ftruncate(fd, static_cast<off_t>(size)) == 0);
    if (sealed)
    {
        REQUIRE(fcntl(fd, F_ADD_SEALS, F_SEAL_SHRINK | F_SEAL_GROW) == 0);
    }
    return fd;
}
}

TEST_CASE("Attaching validates the transferred mapping")
{
    CHECK(invalidArgument(
              [] {
                  vp::SharedFrameBuffer(vp::SharedBufferHandles{ -1, -1 });
              })
              .find("-1") != std::string::npos);

    vp::SharedFrameBuffer producer(4096, 2);
    const int source = static_cast<int>(producer.getHandles().memory);
    struct stat info
    {
    };
    REQUIRE(fstat(source, &info) == 0);
    const auto headerSize = static_cast<size_t>(info.st_size) - 2 * 4096;

    int fd = memfd(0, true);
    CHECK(invalidArgument(
              [&] {
                  vp::SharedFrameBuffer(vp::SharedBufferHandles{ fd, -1 });
              })
              .find("mapping size: 0") != std::string::npos);
    ::close(fd);
    fd = memfd(headerSize, false);
    CHECK(invalidArgument(
              [&] {
                  vp::SharedFrameBuffer(vp::SharedBufferHandles{ fd, -1 });
              })
              .find("sealed") != std::string::npos);
    ::close(fd);
    fd = memfd(headerSize, true);
    CHECK(invalidArgument(
              [&] {
                  vp::SharedFrameBuffer(vp::SharedBufferHandles{ fd, -1 });
              })
              .find("format") != std::string::npos);
    ::close(fd);

    // A copy of a valid header whose mapping lacks the slots it describes.
    std::vector<char> header(headerSize);
    REQUIRE(pread(source, header.data(), header.size(), 0) == static_cast<ssize_t>(header.size()));
    fd = memfd_create("isaacsim-test", MFD_CLOEXEC | MFD_ALLOW_SEALING);
    REQUIRE(fd >= 0);
    REQUIRE(write(fd, header.data(), header.size()) == static_cast<ssize_t>(header.size()));
    REQUIRE(fcntl(fd, F_ADD_SEALS, F_SEAL_SHRINK | F_SEAL_GROW) == 0);
    CHECK(invalidArgument(
              [&] {
                  vp::SharedFrameBuffer(vp::SharedBufferHandles{ fd, -1 });
              })
              .find("Truncated") != std::string::npos);
    ::close(fd);
}

namespace
{
struct RuntimeDirectory
{
    RuntimeDirectory()
    {
        std::array<char, 32> name{};
        std::strncpy(name.data(), "/tmp/isaacsim-XXXXXX", name.size() - 1);
        REQUIRE(mkdtemp(name.data()));
        path = name.data();
        const char* previous = std::getenv("XDG_RUNTIME_DIR");
        saved = previous ? std::optional<std::string>(previous) : std::nullopt;
        setenv("XDG_RUNTIME_DIR", path.c_str(), 1);
    }
    ~RuntimeDirectory()
    {
        if (saved)
        {
            setenv("XDG_RUNTIME_DIR", saved->c_str(), 1);
        }
        else
        {
            unsetenv("XDG_RUNTIME_DIR");
        }
        rmdir((path + "/.isaacsim-gpu").c_str());
        rmdir(path.c_str());
    }
    std::string path;
    std::optional<std::string> saved;
};
std::string request(const std::string& path, const std::string& body, int* descriptor = nullptr)
{
    const int client = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0);
    REQUIRE(client >= 0);
    sockaddr_un address{};
    address.sun_family = AF_UNIX;
    std::strncpy(address.sun_path, path.c_str(), sizeof(address.sun_path) - 1);
    REQUIRE(connect(client, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0);
    REQUIRE(send(client, body.data(), body.size(), 0) == static_cast<ssize_t>(body.size()));
    std::array<char, 8192> reply{};
    iovec input{ reply.data(), reply.size() };
    alignas(cmsghdr) std::array<char, CMSG_SPACE(sizeof(int))> control{};
    msghdr message{};
    message.msg_iov = &input;
    message.msg_iovlen = 1;
    message.msg_control = control.data();
    message.msg_controllen = control.size();
    const auto count = recvmsg(client, &message, MSG_CMSG_CLOEXEC);
    ::close(client);
    REQUIRE(count >= 0);
    if (descriptor)
    {
        auto* header = CMSG_FIRSTHDR(&message);
        REQUIRE(header);
        std::memcpy(descriptor, CMSG_DATA(header), sizeof(int));
    }
    return std::string(reply.data(), static_cast<size_t>(count));
}
}

TEST_CASE("The texture server transfers descriptors and reports reader failures to the client")
{
    RuntimeDirectory runtime;
    CHECK(invalidArgument([] { vp::LocalTextureServer server(vp::LocalTextureServer::Reader{}); }).find("read callback") !=
          std::string::npos);

    const int exported = memfd(16, true);
    vp::LocalTextureServer server(
        [&](const vm::Metadata& requested)
        {
            if (requested.value("fail", false))
            {
                throw 42;
            }
            return vp::TextureResponse{ { { "frame", requested.at("frame") } }, { exported }, nullptr };
        });
    CHECK(server.getPath().rfind(runtime.path + "/.isaacsim-gpu/gpu-", 0) == 0);
    int received = -1;
    CHECK(vm::Metadata::parse(request(server.getPath(), R"({"frame": 7})", &received)) == vm::Metadata{ { "frame", 7 } });
    REQUIRE(received >= 0);
    CHECK(received != exported);
    struct stat info
    {
    };
    REQUIRE(fstat(received, &info) == 0);
    CHECK(info.st_size == 16);
    ::close(received);
    CHECK(request(server.getPath(), R"({"fail": true})") == R"({"error":"Texture provider failed"})");
    CHECK(vm::Metadata::parse(request(server.getPath(), "[1]")).at("error").get<std::string>().find("got array") !=
          std::string::npos);
    const auto directory = server.getPath().substr(0, server.getPath().rfind('/'));
    server.close();
    struct stat removed
    {
    };
    CHECK(stat(directory.c_str(), &removed) != 0);
    ::close(exported);
}
#endif
