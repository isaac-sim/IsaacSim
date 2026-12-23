// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <doctest/doctest.h>
#include <isaacsim/viewports/manager/Frame.hpp>
#include <isaacsim/viewports/manager/ViewportManager.hpp>
#include <isaacsim/viewports/visualizers/CommandLedger.hpp>
#include <isaacsim/viewports/visualizers/VisualizerManager.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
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
#include <vector>

namespace
{
namespace vm = isaacsim::viewports::manager;
namespace vz = isaacsim::viewports::visualizers;
using namespace std::chrono_literals;

class Backend final : public vz::VisualizerBackend
{
public:
    std::atomic<int> closes{ 0 };
    std::atomic<int> deliveries{ 0 };
    std::atomic<bool> rejectScenes{ false };
    // While set, describe() waits; it runs on the connection thread after the backend received its first scene.
    std::atomic<bool> holdDescribe{ false };
    // Called with each scene the backend stores, outside its lock.
    std::function<void(const vm::Metadata&)> onScene;
    mutable std::atomic<bool> describing{ false };
    vm::Metadata describe() const override
    {
        describing = true;
        while (holdDescribe)
        {
            std::this_thread::sleep_for(100us);
        }
        return { { "type", "embedded" } };
    }
    void setDemand(bool, uint32_t, uint32_t) override
    {
    }
    void replaceScene(const vm::Metadata& objects) override
    {
        ++deliveries;
        if (rejectScenes)
        {
            throw std::runtime_error("Scene rejected");
        }
        {
            std::lock_guard<std::mutex> guard(m_lock);
            m_scene = objects;
        }
        if (onScene)
        {
            onScene(objects);
        }
    }
    std::optional<vm::ViewportFrame> readFrame() override
    {
        vm::ViewportFrame frame;
        frame.source = "backend";
        frame.frameId = 3;
        return frame;
    }
    void close() override
    {
        ++closes;
    }
    vm::Metadata getScene()
    {
        std::lock_guard<std::mutex> guard(m_lock);
        return m_scene;
    }

private:
    std::mutex m_lock;
    vm::Metadata m_scene;
};

// Stops the viewport manager, and drains its connection threads, after each test.
struct Viewports
{
    std::shared_ptr<vm::ViewportManager> manager = std::make_shared<vm::ViewportManager>();
    ~Viewports()
    {
        manager->stop();
        CHECK(manager->waitStopped(5s));
    }
};

template <typename Predicate>
bool waitFor(Predicate predicate)
{
    const auto deadline = std::chrono::steady_clock::now() + 5s;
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

std::string waitSettled(vm::ViewportManager& manager, const std::string& viewport)
{
    std::string phase;
    waitFor(
        [&]
        {
            phase = manager.getState(viewport, "owner").at("phase").get<std::string>();
            return phase != "starting";
        });
    return phase;
}

template <typename Function>
std::string messageOf(Function function)
{
    try
    {
        function();
    }
    catch (const std::exception& error)
    {
        return error.what();
    }
    return {};
}

vm::Metadata applied(const std::string&, const std::string&, const vm::Metadata&, uint64_t)
{
    return { { "applied", true } };
}
}

TEST_SUITE("CommandLedger")
{
    TEST_CASE("Native receipts deduplicate concurrent submissions and retain pending work")
    {
        vz::CommandLedger ledger(1);
        auto reservation = ledger.reserve("edit", "position");
        CHECK(reservation.first);
        CHECK_FALSE(reservation.evicted);
        std::thread retry(
            [&]
            {
                auto duplicate = ledger.reserve("edit", "position");
                CHECK(duplicate.receipt == reservation.receipt);
                CHECK_FALSE(duplicate.first);
                CHECK_FALSE(duplicate.evicted);
                reservation.receipt->resolve({ { "applied", true } });
            });
        const bool completed = reservation.receipt->wait(5s);
        retry.join();
        REQUIRE(completed);
        CHECK_THROWS_AS(ledger.reserve("edit", "rotation"), std::invalid_argument);
        CHECK(ledger.status("edit").at("state") == "applied");
        auto next = ledger.reserve("next", "rotation");
        CHECK(next.evicted == "edit");
        CHECK(ledger.status("edit").at("state") == "unknown");
        CHECK(messageOf([&] { ledger.reserve("third", "scale"); }) ==
              "Too many pending scene commands: all 1 retained commands are pending");
        next.receipt->reject("Scene generation changed");
        CHECK(ledger.status("next") == vm::Metadata{ { "state", "failed" }, { "error", "Scene generation changed" } });
    }

    TEST_CASE("Eviction removes the oldest completed command and skips pending ones")
    {
        vz::CommandLedger ledger(3);
        auto pending = ledger.reserve("a", "").receipt;
        ledger.reserve("b", "").receipt->resolve(1);
        ledger.reserve("c", "").receipt->resolve(2);
        CHECK(ledger.reserve("d", "").evicted == "b");
        CHECK(ledger.reserve("e", "").evicted == "c");
        CHECK(ledger.status("a").at("state") == "pending");
        pending->resolve(0);
        CHECK(ledger.reserve("f", "").evicted == "a");
    }

    TEST_CASE("Receipts complete once and report a wait timeout")
    {
        vz::CommandReceipt receipt;
        CHECK_FALSE(receipt.wait(1ms));
        receipt.resolve({ { "moved", true } });
        CHECK(receipt.wait(0ms));
        CHECK_THROWS_AS(receipt.resolve(1), std::logic_error);
        CHECK_THROWS_AS(receipt.reject("late"), std::logic_error);
        vz::CommandReceipt rejected;
        rejected.reject("failed");
        CHECK_THROWS_AS(rejected.resolve(1), std::logic_error);
        CHECK_THROWS_AS(rejected.reject("again"), std::logic_error);
        CHECK(rejected.status() == vm::Metadata{ { "state", "failed" }, { "error", "failed" } });
    }

    TEST_CASE("Capacity and identifier limits are validated in bytes")
    {
        CHECK(messageOf([] { vz::CommandLedger(0); }) == "Command capacity must be at least 1, got 0");
        vz::CommandLedger ledger;
        CHECK(messageOf([&] { ledger.reserve("", "signature"); }) ==
              "Command identifiers must have 1 to 128 bytes, got 0");
        CHECK(ledger.reserve(std::string(128, 'x'), "signature").first);
        CHECK_THROWS_AS(ledger.reserve(std::string(129, 'x'), "signature"), std::invalid_argument);
        std::string twoByteCharacters;
        for (int index = 0; index < 64; ++index)
        {
            twoByteCharacters += "\xc3\xa9";
        }
        CHECK(ledger.reserve(twoByteCharacters, "signature").first);
        CHECK(messageOf([&] { ledger.reserve(twoByteCharacters + "\xc3\xa9", "signature"); }) ==
              "Command identifiers must have 1 to 128 bytes, got 130");
        CHECK(messageOf([&] { ledger.reserve(twoByteCharacters, "other"); }) ==
              "Command identifier '" + twoByteCharacters + "' was already used with different arguments");
    }

    TEST_CASE("Concurrent reservations evict only completed commands and report every eviction")
    {
        constexpr size_t capacity = 64;
        vz::CommandLedger ledger(capacity);
        std::mutex lock;
        std::vector<std::string> evicted;
        std::vector<std::shared_ptr<vz::CommandReceipt>> held;
        std::atomic<size_t> firsts{ 0 };
        std::vector<std::thread> threads;
        for (int thread = 0; thread < 8; ++thread)
        {
            threads.emplace_back(
                [&]
                {
                    for (int command = 0; command < 200; ++command)
                    {
                        auto reservation = ledger.reserve(std::to_string(command), "signature");
                        if (reservation.evicted)
                        {
                            std::lock_guard<std::mutex> guard(lock);
                            evicted.push_back(*reservation.evicted);
                        }
                        if (!reservation.first)
                        {
                            continue;
                        }
                        ++firsts;
                        // Every tenth command stays pending until the end, so eviction must skip it.
                        if (command % 10 == 0)
                        {
                            std::lock_guard<std::mutex> guard(lock);
                            held.push_back(reservation.receipt);
                        }
                        else
                        {
                            reservation.receipt->resolve(command);
                        }
                    }
                });
        }
        for (auto& thread : threads)
        {
            thread.join();
        }
        // The ledger ends full, so every first reservation beyond its capacity evicted exactly one command.
        CHECK(firsts == evicted.size() + capacity);
        for (const auto& id : evicted)
        {
            CHECK_MESSAGE(std::stoi(id) % 10 != 0, "pending command " << id << " was evicted");
        }
        CHECK(held.size() == 20);
        for (int command = 0; command < 200; command += 10)
        {
            CHECK(ledger.status(std::to_string(command)).at("state") == "pending");
        }
        for (const auto& receipt : held)
        {
            receipt->resolve(0);
        }
    }
}

TEST_SUITE("VisualizerManager")
{
    TEST_CASE("Construction and registration validate their inputs")
    {
        Viewports viewports;
        CHECK_THROWS_AS(vz::VisualizerManager(nullptr), std::invalid_argument);
        vz::VisualizerManager visualizers(viewports.manager);
        auto factory = [] { return std::make_shared<Backend>(); };
        CHECK_THROWS_AS(visualizers.registerVisualizer("", factory, "Debug", "test"), std::invalid_argument);
        CHECK_THROWS_AS(visualizers.registerVisualizer("debug", nullptr, "Debug", "test"), std::invalid_argument);
        CHECK_THROWS_AS(visualizers.registerVisualizer("debug", factory, "", "test"), std::invalid_argument);
        CHECK_THROWS_AS(visualizers.snapshot("debug"), vm::ResourceNotFound);
        CHECK(visualizers.registerVisualizer("debug", factory, "Debug", "test") == "visualizer:debug");
        CHECK(messageOf([&] { visualizers.registerVisualizer("debug", factory, "Debug", "test"); }) ==
              "Visualizer 'debug' is already registered");
        viewports.manager->stop();
        CHECK_THROWS_AS(visualizers.registerVisualizer("late", factory, "Late", "test"), std::runtime_error);
        CHECK_THROWS_AS(visualizers.snapshot("late"), vm::ResourceNotFound);
    }

    TEST_CASE("Missing visualizers, objects and edits are ResourceNotFound and name the visualizer")
    {
        Viewports viewports;
        vz::VisualizerManager visualizers(viewports.manager, {}, applied);
        auto factory = [] { return std::make_shared<Backend>(); };
        visualizers.registerVisualizer("first", factory, "First", "test");
        visualizers.registerVisualizer("second", factory, "Second", "test");
        visualizers.putObject("first", "marker", { { "value", 0 } });
        CHECK(messageOf([&] { visualizers.snapshot("third"); }) == "Unknown visualizer 'third'");
        CHECK(messageOf([&] { visualizers.removeObject("second", "marker"); }) ==
              "Unknown object 'marker' in visualizer 'second'");
        CHECK_THROWS_AS(visualizers.removeObject("second", "marker"), vm::ResourceNotFound);
        CHECK_THROWS_AS(visualizers.bindProperty("second", "marker", "/World/Marker", "size"), vm::ResourceNotFound);
        CHECK_THROWS_AS(visualizers.beginEdit("second", "marker", "owner"), vm::ResourceNotFound);
        CHECK(messageOf([&] { visualizers.updateEdit("first", "missing", 1, "owner"); }) ==
              "Unknown edit 'missing' in visualizer 'first'");
        CHECK_THROWS_AS(visualizers.commitEdit("first", "missing", "owner"), vm::ResourceNotFound);
        CHECK_THROWS_AS(visualizers.removeObject("third", "marker"), vm::ResourceNotFound);
        CHECK(visualizers.snapshot("first").at("objects").contains("marker"));
    }

    TEST_CASE("Unregister removes only the manager's own visualizers without open viewports")
    {
        Viewports viewports;
        vz::VisualizerManager visualizers(viewports.manager);
        auto backend = std::make_shared<Backend>();
        viewports.manager->registerSource({ "visualizer:direct", "Direct", "test", [backend] { return backend; } });
        CHECK(messageOf([&] { visualizers.unregisterVisualizer("direct"); }) == "Unknown visualizer 'direct'");
        CHECK(viewports.manager->listSources().size() == 1);

        visualizers.registerVisualizer(
            "debug", [backend] { return backend; }, "Debug", "test");
        const auto viewport = viewports.manager->open("visualizer:debug", "owner").at("id").get<std::string>();
        REQUIRE(waitSettled(*viewports.manager, viewport) == "ready");
        CHECK_THROWS_AS(visualizers.unregisterVisualizer("debug"), std::invalid_argument);
        viewports.manager->close(viewport, "owner");
        CHECK(waitFor(
            [&]
            {
                try
                {
                    visualizers.unregisterVisualizer("debug");
                    return true;
                }
                catch (const std::invalid_argument&)
                {
                    return false;
                }
            }));
        CHECK_THROWS_AS(visualizers.snapshot("debug"), vm::ResourceNotFound);
        CHECK(visualizers.registerVisualizer(
                  "debug", [backend] { return backend; }, "Debug", "test") == "visualizer:debug");
    }

    TEST_CASE("Objects, bindings and edits reject invalid values")
    {
        Viewports viewports;
        vz::VisualizerManager unbound(viewports.manager);
        unbound.registerVisualizer(
            "debug", [] { return std::make_shared<Backend>(); }, "Debug", "test");
        CHECK_THROWS_AS(unbound.putObject("debug", "", { { "value", 0 } }), std::invalid_argument);
        CHECK(messageOf([&] { unbound.putObject("debug", "marker", 1); }) ==
              "Debug object 'marker' must be a JSON object, got number");
        const vm::Metadata nonFinite = { { "value", { 0.0, std::numeric_limits<double>::infinity() } } };
        CHECK_THROWS_AS(unbound.putObject("debug", "marker", nonFinite), std::invalid_argument);
        unbound.putObject("debug", "marker", { { "value", 0 } });
        CHECK_THROWS_AS(unbound.bindProperty("debug", "marker", "/World/Marker", "size"), std::invalid_argument);
        CHECK_THROWS_AS(unbound.beginEdit("debug", "marker", ""), std::invalid_argument);
        const auto edit = unbound.beginEdit("debug", "marker", "owner");
        CHECK_THROWS_AS(unbound.updateEdit("debug", edit, std::nan(""), "owner"), std::invalid_argument);

        vz::VisualizerManager bound(viewports.manager, {}, applied);
        bound.registerVisualizer(
            "scene", [] { return std::make_shared<Backend>(); }, "Scene", "test");
        bound.putObject("scene", "marker", { { "value", 0 } });
        CHECK(messageOf([&] { bound.bindProperty("scene", "marker", "World/Marker", "size"); }) ==
              "A binding requires an absolute prim path and a non-empty attribute, got path 'World/Marker' and "
              "attribute 'size'");
        CHECK_THROWS_AS(bound.bindProperty("scene", "marker", "/World/Marker", ""), std::invalid_argument);
        bound.bindProperty("scene", "marker", "/World/Marker", "size");
        CHECK(messageOf(
                  [&] {
                      bound.putObject("scene", "marker", { { "value", 1 } });
                  }) == "Object 'marker' is bound to a scene property; change it with an edit");
    }

    TEST_CASE("Edits are owner scoped, bounded and expire on the manager's clock")
    {
        Viewports viewports;
        double now = 0;
        vz::VisualizerManager visualizers(viewports.manager, {}, {}, [&] { return now; });
        visualizers.registerVisualizer(
            "debug", [] { return std::make_shared<Backend>(); }, "Debug", "test");
        visualizers.putObject("debug", "marker", { { "value", 0 } });
        const auto edit = visualizers.beginEdit("debug", "marker", "owner");
        CHECK(messageOf([&] { visualizers.cancelEdit("debug", edit, "other"); }) ==
              "Edit '" + edit + "' belongs to another owner");
        CHECK_THROWS_AS(visualizers.commitEdit("debug", edit, "other"), vm::PermissionError);
        visualizers.cancelEdit("debug", "unknown", "owner");
        for (int index = 1; index < 16; ++index)
        {
            visualizers.beginEdit("debug", "marker", "owner");
        }
        CHECK(messageOf([&] { visualizers.beginEdit("debug", "marker", "owner"); }) ==
              "Too many pending edits in visualizer 'debug': a visualizer holds at most 128 and an owner at most 16");
        now = 60;
        CHECK(messageOf([&] { visualizers.commitEdit("debug", edit, "owner"); }) ==
              "Edit '" + edit + "' expired after 60 seconds without an update; start a new edit");
        // An expired edit is discarded.
        CHECK_THROWS_AS(visualizers.updateEdit("debug", edit, 1, "owner"), vm::ResourceNotFound);
        CHECK(visualizers.previews("debug", "owner").empty());
        visualizers.beginEdit("debug", "marker", "owner");
    }

    TEST_CASE("An edit whose scene generation changed stays until it is canceled")
    {
        Viewports viewports;
        uint64_t generation = 1;
        vz::VisualizerManager visualizers(
            viewports.manager, [&] { return generation; }, applied);
        visualizers.registerVisualizer(
            "debug", [] { return std::make_shared<Backend>(); }, "Debug", "test");
        visualizers.putObject("debug", "marker", { { "value", 0 } });
        visualizers.bindProperty("debug", "marker", "/World/Marker", "size");
        const auto edit = visualizers.beginEdit("debug", "marker", "owner");
        generation = 2;
        CHECK(messageOf([&] { visualizers.commitEdit("debug", edit, "owner"); }) ==
              "The scene or object 'marker' changed during edit '" + edit + "'; start a new edit");
        CHECK(visualizers.previews("debug", "owner").contains(edit));
        CHECK(messageOf([&] { visualizers.beginEdit("debug", "marker", "owner"); }) ==
              "Object 'marker' was bound in scene generation 1, and the scene is now at generation 2; rebind it before "
              "editing");
        visualizers.cancelEdit("debug", edit, "owner");
        CHECK(visualizers.previews("debug", "owner").empty());
    }

    TEST_CASE("A failing writer consumes the edit and releases the object")
    {
        Viewports viewports;
        vz::VisualizerManager visualizers(viewports.manager, {},
                                          [](const std::string&, const std::string&, const vm::Metadata&,
                                             uint64_t) -> vm::Metadata { throw std::runtime_error("Write failed"); });
        visualizers.registerVisualizer(
            "debug", [] { return std::make_shared<Backend>(); }, "Debug", "test");
        visualizers.putObject("debug", "marker", { { "value", 0 } });
        visualizers.bindProperty("debug", "marker", "/World/Marker", "size");
        const auto edit = visualizers.beginEdit("debug", "marker", "owner");
        visualizers.updateEdit("debug", edit, 5, "owner");
        CHECK(messageOf([&] { visualizers.commitEdit("debug", edit, "owner"); }) == "Write failed");
        CHECK_THROWS_AS(visualizers.commitEdit("debug", edit, "owner"), vm::ResourceNotFound);
        CHECK(visualizers.snapshot("debug").at("objects").at("marker").at("value") == 0);
        visualizers.removeObject("debug", "marker");
    }

    TEST_CASE("The connected backend receives scenes, and a failed delivery after commit is reported")
    {
        Viewports viewports;
        vz::VisualizerManager visualizers(viewports.manager);
        auto backend = std::make_shared<Backend>();
        visualizers.registerVisualizer(
            "debug", [backend] { return backend; }, "Debug", "test");
        visualizers.putObject("debug", "marker", { { "value", 0 } });
        const auto viewport = viewports.manager->open("visualizer:debug", "owner").at("id").get<std::string>();
        REQUIRE(waitSettled(*viewports.manager, viewport) == "ready");
        CHECK(backend->getScene() == vm::Metadata{ { "marker", { { "value", 0 } } } });
        const auto frame = viewports.manager->readFrame(viewport, "owner");
        REQUIRE(frame);
        CHECK(frame->frameId == 3);
        CHECK(viewports.manager->pickingCapabilities(viewport, "owner").at("point") == false);

        const auto edit = visualizers.beginEdit("debug", "marker", "owner");
        visualizers.updateEdit("debug", edit, 2, "owner");
        backend->rejectScenes = true;
        const auto receipt = visualizers.commitEdit("debug", edit, "owner");
        CHECK(receipt ==
              vm::Metadata{ { "applied", true }, { "target", "debug" }, { "presentation_error", "Scene rejected" } });
        CHECK(visualizers.snapshot("debug").at("objects").at("marker").at("value") == 2);
        CHECK_THROWS_WITH_AS(
            visualizers.putObject("debug", "line", { { "value", 1 } }), "Scene rejected", std::runtime_error);
        CHECK(visualizers.snapshot("debug").at("objects").contains("line"));
        CHECK_THROWS_WITH_AS(visualizers.removeObject("debug", "line"), "Scene rejected", std::runtime_error);
        CHECK_FALSE(visualizers.snapshot("debug").at("objects").contains("line"));
    }

    TEST_CASE("A factory without a backend, or a backend that rejects the first scene, fails the viewport")
    {
        Viewports viewports;
        vz::VisualizerManager visualizers(viewports.manager);
        visualizers.registerVisualizer(
            "empty", [] { return std::shared_ptr<vz::VisualizerBackend>(); }, "Empty", "test");
        auto viewport = viewports.manager->open("visualizer:empty", "owner").at("id").get<std::string>();
        REQUIRE(waitSettled(*viewports.manager, viewport) == "failed");
        CHECK(viewports.manager->getState(viewport, "owner").at("error") ==
              "The factory of visualizer 'empty' returned no backend");

        auto backend = std::make_shared<Backend>();
        backend->rejectScenes = true;
        visualizers.registerVisualizer(
            "rejecting", [backend] { return backend; }, "Rejecting", "test");
        viewport = viewports.manager->open("visualizer:rejecting", "owner").at("id").get<std::string>();
        REQUIRE(waitSettled(*viewports.manager, viewport) == "failed");
        CHECK(viewports.manager->getState(viewport, "owner").at("error") == "Scene rejected");
        CHECK(backend->closes == 1);
        // The failed backend is detached, so a later scene change is not delivered to it.
        visualizers.putObject("rejecting", "marker", { { "value", 0 } });
    }

    TEST_CASE("Concurrent object changes and edits on several visualizers keep each scene consistent")
    {
        Viewports viewports;
        vz::VisualizerManager visualizers(viewports.manager);
        std::vector<std::shared_ptr<Backend>> backends;
        std::vector<std::string> viewportIds;
        for (int index = 0; index < 2; ++index)
        {
            auto backend = std::make_shared<Backend>();
            backends.push_back(backend);
            const auto name = "scene-" + std::to_string(index);
            visualizers.registerVisualizer(
                name, [backend] { return backend; }, name, "test");
            viewportIds.push_back(viewports.manager->open("visualizer:" + name, "owner").at("id").get<std::string>());
        }
        std::atomic<int> missing{ 0 };
        std::vector<std::thread> threads;
        for (int thread = 0; thread < 6; ++thread)
        {
            threads.emplace_back(
                [&, thread]
                {
                    const auto name = "scene-" + std::to_string(thread % 2);
                    const auto object = "object-" + std::to_string(thread);
                    const auto owner = "owner-" + std::to_string(thread);
                    for (int step = 0; step < 100; ++step)
                    {
                        visualizers.putObject(name, object, { { "value", step } });
                        const auto edit = visualizers.beginEdit(name, object, owner);
                        visualizers.updateEdit(name, edit, step + 1, owner);
                        CHECK(visualizers.commitEdit(name, edit, owner).at("applied") == true);
                        visualizers.removeObject(name, object);
                        try
                        {
                            visualizers.removeObject(name, object);
                        }
                        catch (const vm::ResourceNotFound&)
                        {
                            ++missing;
                        }
                    }
                    visualizers.putObject(name, object, { { "value", -1 } });
                });
        }
        for (auto& thread : threads)
        {
            thread.join();
        }
        CHECK(missing == 600);
        for (int index = 0; index < 2; ++index)
        {
            const auto name = "scene-" + std::to_string(index);
            const auto objects = visualizers.snapshot(name).at("objects");
            CHECK(objects.size() == 3);
            REQUIRE(waitSettled(*viewports.manager, viewportIds[index]) == "ready");
            CHECK(backends[index]->getScene() == objects);
        }
    }

    TEST_CASE("Removing an object ends its edits, and a new object with the same id starts fresh")
    {
        Viewports viewports;
        vz::VisualizerManager visualizers(viewports.manager);
        visualizers.registerVisualizer(
            "debug", [] { return std::make_shared<Backend>(); }, "Debug", "test");
        visualizers.putObject("debug", "marker", { { "value", 0 } });
        visualizers.putObject("debug", "other", { { "value", 0 } });
        const auto stale = visualizers.beginEdit("debug", "marker", "owner");
        const auto unrelated = visualizers.beginEdit("debug", "other", "owner");
        for (int round = 0; round < 3; ++round)
        {
            visualizers.removeObject("debug", "marker");
            visualizers.putObject("debug", "marker", { { "value", round } });
        }
        CHECK_THROWS_AS(visualizers.updateEdit("debug", stale, 1, "owner"), vm::ResourceNotFound);
        const auto fresh = visualizers.beginEdit("debug", "marker", "owner");
        visualizers.putObject("debug", "marker", { { "value", 5 } });
        CHECK_THROWS_WITH_AS(visualizers.commitEdit("debug", fresh, "owner"), doctest::Contains("changed during edit"),
                             std::invalid_argument);
        const auto current = visualizers.beginEdit("debug", "marker", "owner");
        visualizers.updateEdit("debug", current, 6, "owner");
        CHECK(visualizers.commitEdit("debug", current, "owner").at("applied") == true);
        CHECK(visualizers.snapshot("debug").at("objects").at("marker").at("value") == 6);
        CHECK(visualizers.commitEdit("debug", unrelated, "owner").at("applied") == true);
    }

    TEST_CASE("Concurrent changes to one bound object, with a slow writer and viewports reconnecting, stay consistent")
    {
        Viewports viewports;
        std::atomic<int> writes{ 0 };
        vz::VisualizerManager visualizers(
            viewports.manager, [] { return uint64_t{ 1 }; },
            [&](const std::string&, const std::string&, const vm::Metadata&, uint64_t) -> vm::Metadata
            {
                ++writes;
                std::this_thread::sleep_for(100us);
                return { { "applied", true } };
            });
        std::mutex lock;
        std::vector<std::shared_ptr<Backend>> backends;
        visualizers.registerVisualizer(
            "shared",
            [&]
            {
                auto backend = std::make_shared<Backend>();
                std::lock_guard<std::mutex> guard(lock);
                backends.push_back(backend);
                return backend;
            },
            "Shared", "test");
        // With a viewport kept open, its one backend must receive every change made during the churn. Without one,
        // each reconnect creates a backend whose first scene races the changes.
        bool keepOpen = false;
        SUBCASE("a viewport stays open")
        {
            keepOpen = true;
        }
        SUBCASE("viewports reconnect")
        {
        }
        std::shared_ptr<Backend> connected;
        if (keepOpen)
        {
            const auto persistent = viewports.manager->open("visualizer:shared", "owner").at("id").get<std::string>();
            REQUIRE(waitSettled(*viewports.manager, persistent) == "ready");
            std::lock_guard<std::mutex> guard(lock);
            REQUIRE(backends.size() == 1);
            connected = backends.front();
        }

        std::atomic<bool> stop{ false };
        std::array<std::atomic<int>, 4> succeeded{};
        std::vector<std::string> unexpected;
        const auto record = [&](const std::string& message)
        {
            std::lock_guard<std::mutex> guard(lock);
            unexpected.push_back(message);
        };
        std::vector<std::thread> threads;
        for (int thread = 0; thread < 6; ++thread)
        {
            threads.emplace_back(
                [&, thread]
                {
                    const auto owner = "owner-" + std::to_string(thread);
                    for (int step = 0; step < 200; ++step)
                    {
                        const auto operation = (step + thread) % 4;
                        try
                        {
                            switch (operation)
                            {
                            case 0:
                                visualizers.putObject("shared", "object", { { "value", step } });
                                break;
                            case 1:
                                visualizers.bindProperty("shared", "object", "/World/Object", "value");
                                break;
                            case 2:
                            {
                                const auto edit = visualizers.beginEdit("shared", "object", owner);
                                try
                                {
                                    visualizers.updateEdit("shared", edit, step, owner);
                                    visualizers.commitEdit("shared", edit, owner);
                                }
                                catch (...)
                                {
                                    // A conflicting edit stays until it expires; cancel it so it does not use up
                                    // the owner's edit budget.
                                    visualizers.cancelEdit("shared", edit, owner);
                                    throw;
                                }
                                break;
                            }
                            default:
                                visualizers.removeObject("shared", "object");
                            }
                            ++succeeded[operation];
                        }
                        // Conflicts and a concurrently removed object are expected; nothing else is.
                        catch (const std::invalid_argument& error)
                        {
                            const std::string message = error.what();
                            if (message.find("has a commit in progress") == std::string::npos &&
                                message.find("changed during edit") == std::string::npos &&
                                message.find("is bound to a scene property") == std::string::npos)
                            {
                                record(message);
                            }
                        }
                        catch (const vm::ResourceNotFound&)
                        {
                        }
                        catch (const std::exception& error)
                        {
                            record(error.what());
                        }
                    }
                });
        }
        std::thread reconnecting(
            [&]
            {
                while (!stop)
                {
                    try
                    {
                        const auto viewport =
                            viewports.manager->open("visualizer:shared", "viewer").at("id").get<std::string>();
                        std::this_thread::sleep_for(200us);
                        viewports.manager->close(viewport, "viewer");
                    }
                    catch (const std::exception& error)
                    {
                        record(error.what());
                    }
                }
            });
        for (auto& thread : threads)
        {
            thread.join();
        }
        stop = true;
        reconnecting.join();
        CHECK(unexpected.empty());
        for (size_t operation = 0; operation < succeeded.size(); ++operation)
        {
            CHECK_MESSAGE(succeeded[operation] > 0, "operation " << operation << " never succeeded");
        }
        CHECK(writes > 0);
        if (connected)
        {
            CHECK(connected->closes == 0);
            CHECK(connected->getScene() == visualizers.snapshot("shared").at("objects"));
        }
        else
        {
            {
                std::lock_guard<std::mutex> guard(lock);
                CHECK(backends.size() > 1);
            }
            const auto last = viewports.manager->open("visualizer:shared", "owner").at("id").get<std::string>();
            REQUIRE(waitSettled(*viewports.manager, last) == "ready");
            // Released connections may still be closing; once they are, the backend left open must get new changes.
            std::shared_ptr<Backend> live;
            REQUIRE(waitFor(
                [&]
                {
                    std::lock_guard<std::mutex> guard(lock);
                    const auto isOpen = [](const auto& backend) { return backend->closes == 0; };
                    live = std::count_if(backends.begin(), backends.end(), isOpen) == 1 ?
                               *std::find_if(backends.begin(), backends.end(), isOpen) :
                               nullptr;
                    return live != nullptr;
                }));
            visualizers.putObject("shared", "after", { { "value", 1 } });
            CHECK(live->getScene() == visualizers.snapshot("shared").at("objects"));
        }
    }

    TEST_CASE("A viewport reopened before its previous connection is released keeps receiving scenes")
    {
        for (int round = 0; round < 100; ++round)
        {
            Viewports viewports;
            vz::VisualizerManager visualizers(viewports.manager);
            std::mutex lock;
            std::vector<std::shared_ptr<Backend>> backends;
            visualizers.registerVisualizer(
                "debug",
                [&]
                {
                    auto backend = std::make_shared<Backend>();
                    std::lock_guard<std::mutex> guard(lock);
                    backends.push_back(backend);
                    return backend;
                },
                "Debug", "test");
            const auto first = viewports.manager->open("visualizer:debug", "owner").at("id").get<std::string>();
            viewports.manager->close(first, "owner");
            const auto second = viewports.manager->open("visualizer:debug", "owner").at("id").get<std::string>();
            REQUIRE(waitSettled(*viewports.manager, second) == "ready");
            std::shared_ptr<Backend> live;
            REQUIRE(waitFor(
                [&]
                {
                    std::lock_guard<std::mutex> guard(lock);
                    if (backends.size() != 2 || backends[0]->closes + backends[1]->closes != 1)
                    {
                        return false;
                    }
                    live = backends[0]->closes ? backends[1] : backends[0];
                    return true;
                }));
            visualizers.putObject("debug", "marker", { { "value", round } });
            REQUIRE(live->getScene() == vm::Metadata{ { "marker", { { "value", round } } } });
        }
    }

    TEST_CASE("While two connections are open, every backend receives scenes even when one rejects them")
    {
        Viewports viewports;
        vz::VisualizerManager visualizers(viewports.manager);
        std::mutex lock;
        std::vector<std::shared_ptr<Backend>> backends;
        visualizers.registerVisualizer(
            "debug",
            [&]
            {
                auto backend = std::make_shared<Backend>();
                std::lock_guard<std::mutex> guard(lock);
                // Hold the first connection open after it connected, so the reopened viewport connects beside it.
                backend->holdDescribe = backends.empty();
                backends.push_back(backend);
                return backend;
            },
            "Debug", "test");
        const auto first = viewports.manager->open("visualizer:debug", "owner").at("id").get<std::string>();
        std::shared_ptr<Backend> stale;
        REQUIRE(waitFor(
            [&]
            {
                std::lock_guard<std::mutex> guard(lock);
                stale = backends.empty() ? nullptr : backends.front();
                return stale && stale->describing;
            }));
        // Release the held connection thread even when a REQUIRE below ends the test early.
        const std::unique_ptr<Backend, void (*)(Backend*)> releaseHold(
            stale.get(), [](Backend* backend) { backend->holdDescribe = false; });
        viewports.manager->close(first, "owner");
        const auto second = viewports.manager->open("visualizer:debug", "owner").at("id").get<std::string>();
        REQUIRE(waitSettled(*viewports.manager, second) == "ready");
        std::shared_ptr<Backend> live;
        {
            std::lock_guard<std::mutex> guard(lock);
            REQUIRE(backends.size() == 2);
            live = backends.back();
        }

        // The stale backend is first in the list and throws; the live one still receives the scene.
        stale->rejectScenes = true;
        CHECK_THROWS_WITH_AS(
            visualizers.putObject("debug", "x", { { "value", 1 } }), "Scene rejected", std::runtime_error);
        CHECK(visualizers.snapshot("debug").at("objects").contains("x"));
        CHECK(live->getScene() == vm::Metadata{ { "x", { { "value", 1 } } } });
        const auto edit = visualizers.beginEdit("debug", "x", "owner");
        visualizers.updateEdit("debug", edit, 2, "owner");
        CHECK(visualizers.commitEdit("debug", edit, "owner").at("presentation_error") == "Scene rejected");
        CHECK(live->getScene() == vm::Metadata{ { "x", { { "value", 2 } } } });
        const int liveDeliveries = live->deliveries;
        CHECK_THROWS_WITH_AS(visualizers.removeObject("debug", "x"), "Scene rejected", std::runtime_error);
        CHECK(live->deliveries == liveDeliveries + 1);
        CHECK(live->getScene() == vm::Metadata::object());

        // Once the first connection is released, its backend receives nothing more.
        stale->holdDescribe = false;
        REQUIRE(waitFor([&] { return stale->closes == 1; }));
        const int staleDeliveries = stale->deliveries;
        visualizers.putObject("debug", "y", { { "value", 3 } });
        CHECK(stale->deliveries == staleDeliveries);
        CHECK(live->getScene() == vm::Metadata{ { "y", { { "value", 3 } } } });
        CHECK(live->closes == 0);
    }

    TEST_CASE("A backend that changes the scene while receiving it leaves every backend with the newer scene")
    {
        Viewports viewports;
        vz::VisualizerManager visualizers(viewports.manager);
        std::mutex lock;
        std::vector<std::shared_ptr<Backend>> backends;
        visualizers.registerVisualizer(
            "debug",
            [&]
            {
                auto backend = std::make_shared<Backend>();
                std::lock_guard<std::mutex> guard(lock);
                backend->holdDescribe = backends.empty();
                backends.push_back(backend);
                return backend;
            },
            "Debug", "test");
        const auto first = viewports.manager->open("visualizer:debug", "owner").at("id").get<std::string>();
        std::shared_ptr<Backend> stale;
        REQUIRE(waitFor(
            [&]
            {
                std::lock_guard<std::mutex> guard(lock);
                stale = backends.empty() ? nullptr : backends.front();
                return stale && stale->describing;
            }));
        const std::unique_ptr<Backend, void (*)(Backend*)> releaseHold(
            stale.get(), [](Backend* backend) { backend->holdDescribe = false; });
        viewports.manager->close(first, "owner");
        const auto second = viewports.manager->open("visualizer:debug", "owner").at("id").get<std::string>();
        REQUIRE(waitSettled(*viewports.manager, second) == "ready");
        std::shared_ptr<Backend> live;
        {
            std::lock_guard<std::mutex> guard(lock);
            REQUIRE(backends.size() == 2);
            live = backends.back();
        }

        // `changer` adds an object when it receives "x" with the trigger value; the nested delivery reaches both
        // backends, and the outer one must not then send the remaining backend the scene without it.
        std::shared_ptr<Backend> changer = stale;
        std::shared_ptr<Backend> other = live;
        int trigger = 1;
        bool swallowNestedError = false;
        bool changerThrows = false;
        bool rejectOuter = false;
        const auto change = [&](const vm::Metadata& objects)
        {
            if (objects.contains("x") && objects.at("x").at("value") == trigger && !objects.contains("nested"))
            {
                try
                {
                    visualizers.putObject("debug", "nested", { { "value", 2 } });
                }
                catch (const std::exception&)
                {
                    if (!swallowNestedError)
                    {
                        throw;
                    }
                }
                if (changerThrows)
                {
                    throw std::runtime_error("changer");
                }
            }
        };
        // Rejects the nested scene with "inner", and, when `rejectOuter` is set, the outer scene with "outer".
        const auto rejectNested = [&](const vm::Metadata& objects)
        {
            if (objects.contains("nested"))
            {
                throw std::runtime_error("inner");
            }
            if (rejectOuter && objects.contains("x"))
            {
                throw std::runtime_error("outer");
            }
        };
        const auto clear = [](Backend* backend) { backend->onScene = nullptr; };
        const std::unique_ptr<Backend, void (*)(Backend*)> clearStale(stale.get(), clear);
        const std::unique_ptr<Backend, void (*)(Backend*)> clearLive(live.get(), clear);
        const auto expected = [&] {
            return vm::Metadata{ { "nested", { { "value", 2 } } }, { "x", { { "value", trigger } } } };
        };

        SUBCASE("the first backend changes the scene and no backend throws")
        {
            stale->onScene = change;
            visualizers.putObject("debug", "x", { { "value", 1 } });
            CHECK(live->getScene() == expected());
        }
        SUBCASE("the first backend changes the scene and lets the second backend's rejection propagate")
        {
            stale->onScene = change;
            live->rejectScenes = true;
            CHECK_THROWS_WITH_AS(
                visualizers.putObject("debug", "x", { { "value", 1 } }), "Scene rejected", std::runtime_error);
        }
        SUBCASE("the first backend changes the scene and swallows the second backend's rejection")
        {
            stale->onScene = change;
            live->rejectScenes = true;
            swallowNestedError = true;
            CHECK_THROWS_WITH_AS(
                visualizers.putObject("debug", "x", { { "value", 1 } }), "Scene rejected", std::runtime_error);
        }
        SUBCASE("the last backend changes the scene and swallows the first backend's rejection")
        {
            std::swap(changer, other);
            live->onScene = change;
            stale->onScene = rejectNested;
            swallowNestedError = true;
            CHECK_THROWS_WITH_AS(visualizers.putObject("debug", "x", { { "value", 1 } }), "inner", std::runtime_error);
        }
        SUBCASE("an earlier backend's rejection of the outer scene is reported before the nested delivery's")
        {
            std::swap(changer, other);
            live->onScene = change;
            stale->onScene = rejectNested;
            swallowNestedError = true;
            rejectOuter = true;
            CHECK_THROWS_WITH_AS(visualizers.putObject("debug", "x", { { "value", 1 } }), "outer", std::runtime_error);
        }
        SUBCASE("a nested rejection is reported before the error of the backend that swallowed it")
        {
            stale->onScene = change;
            live->onScene = rejectNested;
            swallowNestedError = true;
            changerThrows = true;
            CHECK_THROWS_WITH_AS(visualizers.putObject("debug", "x", { { "value", 1 } }), "inner", std::runtime_error);
        }
        SUBCASE("a commit reports a rejection that the backend changing the scene swallowed")
        {
            std::swap(changer, other);
            visualizers.putObject("debug", "x", { { "value", 1 } });
            trigger = 2;
            live->onScene = change;
            stale->onScene = rejectNested;
            swallowNestedError = true;
            const auto edit = visualizers.beginEdit("debug", "x", "owner");
            visualizers.updateEdit("debug", edit, 2, "owner");
            CHECK(visualizers.commitEdit("debug", edit, "owner").at("presentation_error") == "inner");
        }
        CHECK(visualizers.snapshot("debug").at("objects") == expected());
        CHECK(changer->getScene() == expected());
        // The other backend received the connection's first scene, the scene with "x" set to 1 before the commit,
        // the outer delivery only when it comes before the backend that changed the scene, and the nested delivery.
        const int outer = changer == live ? 1 : 0;
        CHECK(other->deliveries == 1 + (trigger - 1) + outer + 1);
        if (!other->rejectScenes)
        {
            CHECK(other->getScene() == expected());
        }
    }

    TEST_CASE("A factory that returns the same backend keeps it receiving scenes after a viewport is reopened")
    {
        for (int round = 0; round < 100; ++round)
        {
            Viewports viewports;
            vz::VisualizerManager visualizers(viewports.manager);
            auto backend = std::make_shared<Backend>();
            visualizers.registerVisualizer(
                "debug", [backend] { return backend; }, "Debug", "test");
            const auto first = viewports.manager->open("visualizer:debug", "owner").at("id").get<std::string>();
            viewports.manager->close(first, "owner");
            const auto second = viewports.manager->open("visualizer:debug", "owner").at("id").get<std::string>();
            REQUIRE(waitSettled(*viewports.manager, second) == "ready");
            REQUIRE(waitFor([&] { return backend->closes == 1; }));
            visualizers.putObject("debug", "marker", { { "value", round } });
            REQUIRE(backend->getScene() == vm::Metadata{ { "marker", { { "value", round } } } });
        }
    }
}
