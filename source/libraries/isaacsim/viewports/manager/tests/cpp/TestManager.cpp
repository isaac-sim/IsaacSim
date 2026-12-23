// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include <doctest/doctest.h>
#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/viewports/manager/Frame.hpp>
#include <isaacsim/viewports/manager/ViewportManager.hpp>

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace
{
namespace vm = isaacsim::viewports::manager;
namespace ca = isaacsim::common::array;
using namespace std::chrono_literals;
struct Connection : vm::ViewportConnection
{
    std::atomic<int> closes{ 0 };
    std::atomic<int> width{ 0 };
    vm::Metadata describe() const override
    {
        return { { "type", "image" } };
    }
    void setDemand(bool, uint32_t w, uint32_t) override
    {
        width = w;
    }
    std::optional<vm::ViewportFrame> readFrame() override
    {
        vm::ViewportFrame frame;
        frame.source = "producer";
        frame.frameId = 8;
        frame.inputOrdinal = uint64_t(1) << 60;
        return frame;
    }
    void close() override
    {
        ++closes;
    }
};
struct Manager : vm::ViewportManager
{
    ~Manager()
    {
        stop();
        CHECK(waitStopped(5s));
    }
};
template <typename Predicate>
bool waitFor(Predicate predicate)
{
    auto deadline = std::chrono::steady_clock::now() + 5s;
    while (std::chrono::steady_clock::now() < deadline)
    {
        if (predicate())
        {
            return true;
        }
        std::this_thread::sleep_for(1ms);
    }
    return false;
}
bool waitReady(Manager& manager, const std::string& id)
{
    return waitFor([&] { return manager.getState(id, "owner").at("phase") == "ready"; });
}
}
TEST_CASE("Native capture metadata retains 64-bit identity and rejects mixed depth")
{
    vm::ViewportFrame frame;
    frame.source = "camera";
    frame.frameId = (uint64_t(1) << 60) + 1;
    frame.generation = UINT64_MAX;
    frame.timeNanoseconds = INT64_MIN;
    frame.outputOrdinal = UINT64_MAX;
    const auto metadata = vm::describeFrame(frame);
    CHECK(metadata.at("sequence") == "1152921504606846977");
    CHECK(vm::describeFrame(vm::restoreFrame(metadata, {})) == metadata);
    frame.depth = vm::DepthAttachment{ {}, "different", frame.generation, frame.frameId };
    CHECK_THROWS_AS(vm::validateFrame(frame), std::invalid_argument);
}
TEST_CASE("Native capture metadata preserves gizmo transforms and accepts older captures")
{
    vm::ViewportFrame frame;
    frame.transforms.emplace_back("/Cube", std::array<double, 16>{ 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 3, 4, 5, 1 });
    auto metadata = vm::describeFrame(frame);
    CHECK(vm::restoreFrame(metadata, {}).transforms == frame.transforms);
    metadata["transforms"]["/Cube"] = { 1, 2, 3 };
    CHECK_THROWS_AS(vm::restoreFrame(metadata, {}), std::invalid_argument);
    metadata.erase("transforms");
    CHECK(vm::restoreFrame(metadata, {}).transforms.empty());
    frame.transforms[0].second[0] = std::numeric_limits<double>::quiet_NaN();
    CHECK_THROWS_AS(vm::describeFrame(frame), std::invalid_argument);
}
TEST_CASE("Native subscriptions share providers and preserve owner boundaries")
{
    // Declared before the manager, so they outlive a connect that runs during teardown.
    auto output = std::make_shared<Connection>();
    std::atomic<int> connects{ 0 };
    Manager manager;
    manager.registerSource({ "camera", "Camera", "test",
                             [&]
                             {
                                 ++connects;
                                 return output;
                             } });
    auto first = manager.open("camera", "owner").at("id").get<std::string>();
    auto second = manager.open("camera", "owner").at("id").get<std::string>();
    REQUIRE(waitReady(manager, first));
    CHECK(connects == 1);
    CHECK_THROWS_AS(manager.getState(first, "intruder"), vm::PermissionError);
    CHECK_THROWS_AS(manager.unregisterSource("camera"), std::invalid_argument);
    manager.update(first, "owner", true, 2560, 1440);
    CHECK(waitFor([&] { return output->width == 2560; }));
    auto frame = manager.readFrame(second, "owner");
    REQUIRE(frame);
    CHECK(frame->source == "camera");
    CHECK(frame->generation > 0);
    CHECK(frame->inputOrdinal == uint64_t(1) << 60);
    manager.close(first, "owner");
    CHECK(output->closes == 0);
    manager.close(second, "owner");
    manager.stop();
    REQUIRE(manager.waitStopped(5s));
    CHECK(output->closes == 1);
}
TEST_CASE("Stopping a native manager during connection cleans up the late provider")
{
    // Declared before the manager, so they outlive a connect that runs during teardown.
    auto output = std::make_shared<Connection>();
    std::mutex lock;
    std::condition_variable ready;
    bool started = false, proceed = false;
    Manager manager;
    manager.registerSource({ "camera", "Camera", "test",
                             [&]
                             {
                                 std::unique_lock<std::mutex> guard(lock);
                                 started = true;
                                 ready.notify_all();
                                 ready.wait(guard, [&] { return proceed; });
                                 return output;
                             } });
    manager.open("camera", "owner");
    {
        std::unique_lock<std::mutex> guard(lock);
        CHECK(ready.wait_for(guard, 5s, [&] { return started; }));
    }
    manager.stop();
    CHECK_FALSE(manager.waitStopped(1ms));
    {
        std::lock_guard<std::mutex> guard(lock);
        proceed = true;
        ready.notify_all();
    }
    REQUIRE(manager.waitStopped(5s));
    CHECK(output->closes == 1);
}
TEST_CASE("Stopping releases registered factories before reporting completion")
{
    Manager manager;
    auto lifetime = std::make_shared<int>(1);
    std::weak_ptr<int> retained = lifetime;
    manager.registerSource({ "camera", "Camera", "test", [lifetime] { return std::make_shared<Connection>(); } });
    lifetime.reset();
    auto pane = manager.open("camera", "owner").at("id").get<std::string>();
    REQUIRE(waitReady(manager, pane));
    manager.stop();
    REQUIRE(manager.waitStopped(5s));
    CHECK(retained.expired());
}
TEST_CASE("Demand updates keep a connected viewport ready")
{
    Manager manager;
    auto output = std::make_shared<Connection>();
    manager.registerSource({ "camera", "Camera", "test", [output] { return output; } });
    auto pane = manager.open("camera", "owner").at("id").get<std::string>();
    REQUIRE(waitReady(manager, pane));
    CHECK(manager.update(pane, "owner", true, 640, 480).at("phase") == "ready");
    CHECK(manager.getState(pane, "owner").at("phase") == "ready");
    CHECK(waitFor([&] { return output->width == 640; }));
    CHECK(manager.getState(pane, "owner").at("phase") == "ready");
}
TEST_CASE("Reads return not-connected results while the source connects")
{
    std::mutex lock;
    std::condition_variable ready;
    bool started = false, proceed = false;
    auto finishConnect = [&]
    {
        std::lock_guard<std::mutex> guard(lock);
        proceed = true;
        ready.notify_all();
    };
    auto output = std::make_shared<Connection>();
    Manager manager;
    // Destroyed before the manager waits for its worker, which this releases on every exit path.
    std::shared_ptr<void> release(nullptr, [&](void*) { finishConnect(); });
    manager.registerSource({ "camera", "Camera", "test",
                             [&]
                             {
                                 std::unique_lock<std::mutex> guard(lock);
                                 started = true;
                                 ready.notify_all();
                                 ready.wait(guard, [&] { return proceed; });
                                 return output;
                             } });
    auto pane = manager.open("camera", "owner").at("id").get<std::string>();
    {
        std::unique_lock<std::mutex> guard(lock);
        CHECK(ready.wait_for(guard, 5s, [&] { return started; }));
    }
    CHECK(manager.getState(pane, "owner").at("phase") == "starting");
    CHECK(manager.update(pane, "owner", true, 640, 480).at("phase") == "starting");
    // Read on another thread so a blocked read fails the check instead of hanging the test.
    std::atomic<bool> finished{ false };
    std::optional<vm::ViewportFrame> frame{ vm::ViewportFrame{} };
    vm::Metadata capabilities;
    bool pickRejected = false;
    std::thread reader(
        [&]
        {
            frame = manager.readFrame(pane, "owner");
            capabilities = manager.pickingCapabilities(pane, "owner");
            try
            {
                manager.pick(pane, "owner", { { "x", 0.5 }, { "y", 0.5 } });
            }
            catch (const vm::ResourceNotFound&)
            {
                pickRejected = true;
            }
            catch (...)
            {
                // Report a wrong exception as a failed check instead of terminating the test binary.
            }
            finished = true;
        });
    CHECK(waitFor([&] { return finished.load(); }));
    finishConnect();
    reader.join();
    CHECK_FALSE(frame);
    CHECK(capabilities == vm::Metadata::object());
    CHECK(pickRejected);
    REQUIRE(waitReady(manager, pane));
    CHECK(manager.readFrame(pane, "owner"));
}
TEST_CASE("RGBA8 conversion pads, clamps and passes through")
{
    auto rgb = ca::empty(ca::Shape{ int64_t(1), int64_t(2), int64_t(3) }, ca::Dtype::Float32(), ca::Device::Cpu());
    const float values[] = { -1.0f, 0.5f, 2.0f, std::nanf(""), 1.0f, 0.0f };
    std::memcpy(rgb.data(), values, sizeof(values));
    const auto converted = vm::toRgba8(rgb);
    REQUIRE(converted.shape() == ca::Shape{ int64_t(1), int64_t(2), int64_t(4) });
    const auto* bytes = static_cast<const uint8_t*>(converted.data());
    CHECK(std::vector<uint8_t>(bytes, bytes + 8) == std::vector<uint8_t>{ 0, 128, 255, 255, 0, 255, 0, 255 });
    auto rgba = ca::zeros(ca::Shape{ int64_t(2), int64_t(2), int64_t(4) }, ca::Dtype::UInt8());
    CHECK(vm::toRgba8(rgba).data() == rgba.data());
    auto rgb8 = ca::empty(ca::Shape{ int64_t(1), int64_t(1), int64_t(3) }, ca::Dtype::UInt8(), ca::Device::Cpu());
    std::memcpy(rgb8.data(), "\x01\x02\x03", 3);
    const auto converted8 = vm::toRgba8(rgb8);
    const auto* padded = static_cast<const uint8_t*>(converted8.data());
    CHECK(std::vector<uint8_t>(padded, padded + 4) == std::vector<uint8_t>{ 1, 2, 3, 255 });
    CHECK_THROWS_AS(vm::toRgba8(ca::zeros(ca::Shape{ int64_t(2), int64_t(2), int64_t(2) }, ca::Dtype::UInt8())),
                    std::invalid_argument);
    CHECK_THROWS_AS(vm::toRgba8(ca::zeros(ca::Shape{ int64_t(2), int64_t(2), int64_t(4) }, ca::Dtype::Int32())),
                    std::invalid_argument);
    CHECK_THROWS_AS(vm::toRgba8(ca::zeros(ca::Shape{ int64_t(0), int64_t(2), int64_t(4) }, ca::Dtype::UInt8())),
                    std::invalid_argument);
}
TEST_CASE("Reading pixels waits for the producer and requires a pixel array")
{
    vm::ViewportFrame frame;
    CHECK_THROWS_AS(vm::readPixels(frame), std::runtime_error);
    int waits = 0;
    frame.storage.pixels = ca::zeros(ca::Shape{ int64_t(2), int64_t(2), int64_t(4) }, ca::Dtype::UInt8());
    frame.storage.waitReady = [&] { ++waits; };
    CHECK(vm::readPixels(frame).data() == frame.storage.pixels->data());
    CHECK(waits == 1);
}
TEST_CASE("Camera and depth metadata round-trip and reject malformed input")
{
    vm::CameraSnapshot camera;
    camera.view[0][0] = camera.view[1][1] = camera.view[2][2] = camera.view[3][3] = 1;
    camera.projection = camera.view;
    camera.width = 64;
    camera.height = 48;
    camera.metersPerUnit = 0.01;
    CHECK(vm::describeCamera(camera).at("vectors") == "column");
    vm::ViewportFrame frame;
    frame.source = "camera";
    frame.generation = 3;
    frame.frameId = 9;
    frame.camera = camera;
    frame.depth = vm::DepthAttachment{ {}, "camera", 3, 9 };
    const auto metadata = vm::describeFrame(frame);
    const auto restored = vm::restoreFrame(metadata, {}, vm::FrameStorage{});
    REQUIRE(restored.camera);
    CHECK(restored.camera->width == 64);
    CHECK(restored.camera->metersPerUnit == 0.01);
    REQUIRE(restored.depth);
    CHECK(restored.depth->captureId == 9);
    CHECK(vm::describeFrame(restored) == metadata);
    // Depth metadata and storage travel together.
    CHECK_THROWS_AS(vm::restoreFrame(metadata, {}), std::invalid_argument);
    const auto rejects = [&](auto change)
    {
        auto changed = metadata;
        change(changed);
        CHECK_THROWS_AS(vm::restoreFrame(changed, {}, vm::FrameStorage{}), std::invalid_argument);
    };
    rejects([](vm::Metadata& value) { value["camera"]["width"] = 0; });
    rejects([](vm::Metadata& value) { value["camera"]["vectors"] = "row"; });
    rejects([](vm::Metadata& value) { value["camera"]["view"] = { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } }; });
    rejects([](vm::Metadata& value) { value["depth"]["encoding"] = "millimeters"; });
    rejects([](vm::Metadata& value) { value["sequence"] = "-1"; });
    rejects([](vm::Metadata& value) { value["time_ns"] = "1.5"; });
    rejects([](vm::Metadata& value) { value["generation"] = "99999999999999999999"; });
    rejects([](vm::Metadata& value) { value["time_ns"] = "-99999999999999999999"; });
    rejects([](vm::Metadata& value) { value["transforms"] = vm::Metadata::array(); });
    // Missing keys and wrong JSON types are malformed input too, not JSON library errors.
    rejects([](vm::Metadata& value) { value.erase("timeline"); });
    rejects([](vm::Metadata& value) { value["source"] = 5; });
    rejects([](vm::Metadata& value) { value["camera"].erase("meters_per_unit"); });
    camera.width = 0;
    CHECK_THROWS_AS(vm::validateCamera(camera), std::invalid_argument);
    camera.width = 64;
    camera.view[0][1] = NAN;
    CHECK_THROWS_AS(vm::validateCamera(camera), std::invalid_argument);
}
TEST_CASE("Manager rejects invalid sources, viewports and requests")
{
    Manager manager;
    auto output = std::make_shared<Connection>();
    const auto connect = [output] { return output; };
    CHECK_THROWS_AS(manager.registerSource({ "", "Camera", "test", connect }), std::invalid_argument);
    CHECK_THROWS_AS(manager.registerSource({ "camera", "Camera", "test", {} }), std::invalid_argument);
    manager.registerSource({ "camera", "Camera", "test", connect, { "pick" }, "sim" });
    manager.registerSource({ "other", "Other", "test", connect });
    CHECK_THROWS_AS(manager.registerSource({ "camera", "Camera", "test", connect }), std::invalid_argument);
    const auto sources = manager.listSources();
    REQUIRE(sources.size() == 2);
    CHECK(sources[0] == vm::Metadata{ { "id", "camera" },
                                      { "label", "Camera" },
                                      { "provider", "test" },
                                      { "capabilities", { "pick" } },
                                      { "clock", "sim" } });
    CHECK_THROWS_AS(manager.unregisterSource("missing"), vm::ResourceNotFound);
    CHECK_THROWS_AS(manager.open("camera", ""), std::invalid_argument);
    CHECK_THROWS_AS(manager.open("camera", "owner", std::string(129, 'x')), std::invalid_argument);
    CHECK_THROWS_AS(manager.open("missing", "owner"), vm::ResourceNotFound);
    manager.open("camera", "owner", "pane");
    CHECK_THROWS_AS(manager.open("other", "owner", "pane"), std::invalid_argument);
    CHECK_THROWS_AS(manager.open("camera", "intruder", "pane"), vm::PermissionError);
    CHECK_THROWS_AS(manager.update("pane", "owner", true, 0, 10), std::invalid_argument);
    CHECK_THROWS_AS(manager.update("pane", "owner", true, 10, 8193), std::invalid_argument);
    CHECK_THROWS_AS(manager.update("missing", "owner", true, 10, 10), vm::ResourceNotFound);
    CHECK_FALSE(manager.isVisible("other"));
    CHECK(manager.isVisible("camera"));
    manager.update("pane", "owner", false, 10, 10);
    CHECK_FALSE(manager.isVisible("camera"));
    CHECK(manager.hasSubscription("pane", "owner", "camera"));
    CHECK_FALSE(manager.hasSubscription("pane", "intruder", "camera"));
    CHECK_FALSE(manager.hasSubscription("pane", "owner", "other"));
    CHECK_FALSE(manager.hasSubscription("missing", "owner", "camera"));
    CHECK_THROWS_AS(manager.expire(-1), std::invalid_argument);
    CHECK_THROWS_AS(manager.expire(NAN), std::invalid_argument);
    for (int index = 1; index < 128; ++index)
    {
        manager.open("camera", "owner");
    }
    CHECK_THROWS_AS(manager.open("camera", "owner"), std::invalid_argument);
    manager.stop();
    CHECK_THROWS_AS(manager.registerSource({ "late", "Late", "test", connect }), std::runtime_error);
    CHECK_THROWS_AS(manager.open("camera", "owner"), std::runtime_error);
}
namespace
{
struct PickingConnection : Connection
{
    vm::Metadata result = { { "hits", vm::Metadata::array() } };
    vm::Metadata pickingCapabilities() const override
    {
        return { { "point", true }, { "region", true } };
    }
    vm::Metadata pick(const vm::Metadata&) override
    {
        return result;
    }
};
}
TEST_CASE("Picking validates requests and provider results")
{
    Manager manager;
    auto output = std::make_shared<PickingConnection>();
    manager.registerSource({ "camera", "Camera", "test", [output] { return output; } });
    auto pane = manager.open("camera", "owner").at("id").get<std::string>();
    REQUIRE(waitReady(manager, pane));
    const vm::Metadata point = { { "x", 0.5 }, { "y", 0.5 } };
    CHECK(manager.pick(pane, "owner", point) == output->result);
    CHECK(manager.pick(pane, "owner", { { "left", 0.1 }, { "top", 0.1 }, { "right", 0.2 }, { "bottom", 0.2 } }) ==
          output->result);
    for (const auto& request : std::vector<vm::Metadata>{
             vm::Metadata::array(),
             { { "x", 0.5 }, { "y", 0.5 }, { "left", 0.1 } },
             { { "x", 0.5 }, { "y", 0.5 }, { "maximum_hits", 5000 } },
             { { "left", 0.2 }, { "top", 0.1 }, { "right", 0.2 }, { "bottom", 0.3 } },
         })
    {
        CHECK_THROWS_AS(manager.pick(pane, "owner", request), std::invalid_argument);
    }
    output->result = vm::Metadata::object();
    CHECK_THROWS_AS(manager.pick(pane, "owner", point), std::invalid_argument);
    output->result = { { "hits", { { { "object_id", 7 } } } } };
    CHECK_THROWS_AS(manager.pick(pane, "owner", point), std::invalid_argument);
    manager.close(pane, "owner");
    CHECK_THROWS_AS(manager.pick(pane, "owner", point), vm::ResourceNotFound);
    CHECK_THROWS_AS(manager.readFrame(pane, "owner"), vm::ResourceNotFound);
}
namespace
{
struct FailingClose : Connection
{
    bool unknown = false;
    void close() override
    {
        ++closes;
        if (unknown)
        {
            throw 1;
        }
        throw std::runtime_error("device lost");
    }
};
}
namespace
{
struct Untyped : Connection
{
    vm::Metadata describe() const override
    {
        return { { "url", "http://127.0.0.1" } };
    }
};
}
TEST_CASE("Provider failures are reported in the viewport state or contained")
{
    Manager manager;
    // A factory without a subscription and a connection without a presentation type fail the viewport.
    manager.registerSource({ "empty", "Empty", "test", [] { return std::shared_ptr<vm::ViewportConnection>(); } });
    auto untyped = std::make_shared<Untyped>();
    manager.registerSource({ "untyped", "Untyped", "test", [untyped] { return untyped; } });
    for (const auto& [source, error] :
         { std::pair{ "empty", "A connection factory returned no subscription" },
           std::pair{ "untyped", "A viewport connection must describe its presentation type" } })
    {
        auto failed = manager.open(source, "owner").at("id").get<std::string>();
        CHECK(waitFor([&] { return manager.getState(failed, "owner").at("phase") == "failed"; }));
        CHECK(manager.getState(failed, "owner").at("error") == error);
    }
    manager.registerSource({ "unknown", "Unknown", "test", []() -> std::shared_ptr<vm::ViewportConnection> { throw 1; } });
    auto pane = manager.open("unknown", "owner").at("id").get<std::string>();
    CHECK(waitFor([&] { return manager.getState(pane, "owner").at("phase") == "failed"; }));
    CHECK(manager.getState(pane, "owner").at("error") == "Unknown provider exception");
    // A close that throws is contained, and the source can connect again afterwards.
    for (bool unknown : { false, true })
    {
        auto output = std::make_shared<FailingClose>();
        output->unknown = unknown;
        const std::string source = unknown ? "unknown-close" : "close";
        manager.registerSource({ source, source, "test", [output] { return output; } });
        auto first = manager.open(source, "owner").at("id").get<std::string>();
        REQUIRE(waitReady(manager, first));
        manager.close(first, "owner");
        CHECK(waitFor([&] { return output->closes == 1; }));
        auto second = manager.open(source, "owner").at("id").get<std::string>();
        CHECK(waitReady(manager, second));
    }
}
