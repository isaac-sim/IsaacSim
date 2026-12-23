// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/frames/Frame.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>
#include <isaacsim/viewports/adapters/EmbeddedVisualizer.hpp>
#include <isaacsim/viewports/adapters/GizmoOverlay.hpp>
#include <isaacsim/viewports/adapters/RendererOutput.hpp>
#include <isaacsim/viewports/manager/Frame.hpp>
#include <isaacsim/viewports/manager/ViewportManager.hpp>
#include <isaacsim/viewports/visualizers/VisualizerManager.hpp>

#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

namespace
{
namespace va = isaacsim::viewports::adapters;
namespace vm = isaacsim::viewports::manager;
namespace vz = isaacsim::viewports::visualizers;
namespace ca = isaacsim::common::array;
namespace ci = isaacsim::common::interfaces;
namespace frames = isaacsim::common::frames;

constexpr const char* g_kProduct = "/Render/Product";
constexpr const char* g_kVar = "/Render/Product/LdrColor";
constexpr ci::Timestamp g_kTime = 5;

ci::Status failure(ci::StatusCode code)
{
    return ci::Status{ code, "injected failure", {} };
}
ci::Status absent()
{
    return ci::details::makeAbsent(g_kVar, ci::details::Absence::eAttribute, "absent");
}
// Frame publication of a 2x3 RGBA8 image at the given identity.
ci::Values publication(uint64_t generation, uint64_t ordinal, ca::Shape shape = ca::Shape{ 2, 3, 4 })
{
    return frames::frameValues(ca::zeros(shape, ca::Dtype::UInt8()), generation, ordinal, ordinal, 7);
}
// The metadata attribute holds only the first array of a publication.
ci::Values metadataOf(const ci::Values& values)
{
    return ci::Values(ci::Values::ArrayList{ std::get<ci::Values::ArrayList>(values.getStorage()).front() });
}

/** @brief Data context whose reads return injected results; an attribute without one is absent. */
class FakeData final : public ci::IData
{
public:
    using ci::IData::read;
    using Key = std::pair<std::string, std::string>;

    ci::Result<ci::Values> read(const ci::Query& query,
                                std::string_view attribute,
                                std::optional<ci::Timestamp> time) const override
    {
        const auto* paths = ci::details::QueryAccess::pathList(query);
        REQUIRE(paths);
        REQUIRE(paths->size() == 1);
        const Key key{ paths->front(), std::string(attribute) };
        reads.emplace_back(key.second, time);
        if (time)
        {
            if (auto found = atTime.find(key); found != atTime.end())
            {
                return found->second;
            }
        }
        if (auto found = current.find(key); found != current.end())
        {
            return found->second;
        }
        return ci::Unexpected(absent());
    }
    ci::Result<ci::TimestampedValues> readWithTimestamps(const ci::Query& query,
                                                         std::string_view attribute,
                                                         std::optional<ci::Timestamp> time) const override
    {
        if (!timed)
        {
            return ci::IData::readWithTimestamps(query, attribute, time);
        }
        return *timed;
    }
    ci::Result<void> write(const ci::Query&, std::string_view, ci::Values, std::optional<ci::Timestamp>) override
    {
        return ci::Unexpected(failure(ci::StatusCode::eNotSupported));
    }

    // Author the product attributes the constructor reads, and publish identity (generation, ordinal) currently.
    void publish(uint64_t generation, uint64_t ordinal)
    {
        const auto values = publication(generation, ordinal);
        current.insert_or_assign({ g_kVar, frames::frameAttribute(g_kProduct) }, values);
        current.insert_or_assign({ g_kVar, frames::frameMetadataAttribute(g_kProduct) }, metadataOf(values));
    }
    // Publish identity (generation, ordinal) at g_kTime through the timestamped read.
    void publishTimed(uint64_t generation, uint64_t ordinal)
    {
        const auto values = publication(generation, ordinal);
        timed = ci::Result<ci::TimestampedValues>(ci::TimestampedValues{ metadataOf(values), { g_kTime } });
        atTime.insert_or_assign({ g_kVar, frames::frameAttribute(g_kProduct) }, values);
    }
    size_t payloadReads() const
    {
        size_t count = 0;
        for (const auto& [attribute, time] : reads)
        {
            count += attribute == frames::frameAttribute(g_kProduct);
        }
        return count;
    }

    std::map<Key, ci::Result<ci::Values>> current{
        { { g_kVar, "sourceName" }, ci::Values(std::string("LdrColor")) },
        { { g_kProduct, "resolution" }, ci::Values(ca::zeros(ca::Shape{ 1, 2 }, ca::Dtype::Int32())) },
    };
    std::map<Key, ci::Result<ci::Values>> atTime;
    std::optional<ci::Result<ci::TimestampedValues>> timed;
    mutable std::vector<std::pair<std::string, std::optional<ci::Timestamp>>> reads;
};

std::shared_ptr<FakeData> data()
{
    return std::make_shared<FakeData>();
}
std::string payloadAttribute()
{
    return frames::frameAttribute(g_kProduct);
}
std::string metadataAttribute()
{
    return frames::frameMetadataAttribute(g_kProduct);
}

/** @brief Connection that records demand and closes, and can fail its hidden demand. */
struct Connection : vm::ViewportConnection
{
    vm::Metadata describe() const override
    {
        return { { "type", "image" } };
    }
    void setDemand(bool visible, uint32_t width, uint32_t height) override
    {
        demands.emplace_back(visible, width, height);
        if (!visible && failHiddenDemand)
        {
            throw std::runtime_error("hidden demand failed");
        }
    }
    std::optional<vm::ViewportFrame> readFrame() override
    {
        vm::ViewportFrame frame;
        frame.storage.pixels = ca::zeros(ca::Shape{ 2, 2, 4 }, ca::Dtype::UInt8());
        frame.frameId = ++reads;
        frame.source = "producer";
        return frame;
    }
    vm::Metadata pickingCapabilities() const override
    {
        return { { "point", true } };
    }
    vm::Metadata pick(const vm::Metadata& request) override
    {
        return { { "echo", request } };
    }
    void close() override
    {
        ++closes;
    }
    std::vector<std::tuple<bool, uint32_t, uint32_t>> demands;
    bool failHiddenDemand = false;
    uint64_t reads = 0;
    int closes = 0;
};

vm::CameraSnapshot camera(uint32_t width)
{
    vm::CameraSnapshot snapshot;
    for (size_t index = 0; index < 4; ++index)
    {
        snapshot.view[index][index] = 1;
        snapshot.projection[index][index] = 1;
    }
    snapshot.width = width;
    snapshot.height = 2;
    return snapshot;
}
}

TEST_SUITE("EmbeddedVisualizer")
{
    TEST_CASE("Accepts only loopback HTTP URLs with a valid port")
    {
        for (const char* url :
             { "http://127.0.0.1", "HTTP://127.0.0.1:8080/view?x=1#y", "http://127.0.0.1:65535", "http://127.0.0.1/a" })
        {
            CAPTURE(url);
            CHECK_NOTHROW(va::EmbeddedVisualizer{ url });
        }
        for (const char* url :
             { "http://127.0.0.1:65536", "http://127.0.0.1:", "http://127.0.0.1:123456", "http://127.0.0.1:80a",
               "http://127.0.0.1/a\\b", "http://127.0.0.1/a\nb", "http://127.0.0.1/\x7f",
               "http://127.0.0.1@example.com", "http://localhost", "https://127.0.0.1", "" })
        {
            CAPTURE(url);
            CHECK_THROWS_AS(va::EmbeddedVisualizer{ url }, std::invalid_argument);
        }
    }

    TEST_CASE("Forwards scenes until close, which runs the cleanup once")
    {
        std::vector<vm::Metadata> scenes;
        int cleanups = 0;
        va::EmbeddedVisualizer viewer(
            "http://127.0.0.1:8000", [&](const vm::Metadata& objects) { scenes.push_back(objects); },
            [&] { ++cleanups; });
        CHECK(viewer.describe() ==
              vm::Metadata{ { "type", "embedded" }, { "url", "http://127.0.0.1:8000" }, { "scene_updates", true } });
        viewer.setDemand(true, 64, 32);
        viewer.replaceScene({ { "point", { { "value", { 1, 2, 3 } } } } });
        REQUIRE(scenes.size() == 1);
        CHECK(scenes[0].at("point").at("value") == vm::Metadata{ 1, 2, 3 });
        viewer.close();
        viewer.close();
        CHECK(cleanups == 1);
        viewer.replaceScene({ { "point", {} } });
        CHECK(scenes.size() == 1);
    }

    TEST_CASE("Without a writer, only an empty scene is accepted")
    {
        va::EmbeddedVisualizer viewer("http://127.0.0.1");
        CHECK(viewer.describe().at("scene_updates") == false);
        viewer.replaceScene(vm::Metadata::object());
        CHECK_THROWS_AS(viewer.replaceScene({ { "point", {} } }), std::invalid_argument);
        viewer.close();
        CHECK_NOTHROW(viewer.replaceScene({ { "point", {} } }));
    }
}

TEST_SUITE("RendererOutput")
{
    TEST_CASE("Demand dimensions are validated and close hides the last size once")
    {
        std::vector<std::tuple<bool, uint32_t, uint32_t>> demands;
        va::RendererOutput output(
            {}, [&](bool visible, uint32_t width, uint32_t height) { demands.emplace_back(visible, width, height); });
        for (auto [width, height] : { std::pair<uint32_t, uint32_t>{ 0, 1 }, { 1, 0 }, { 8193, 1 }, { 1, 8193 } })
        {
            CAPTURE(width);
            CAPTURE(height);
            CHECK_THROWS_AS(output.setDemand(true, width, height), std::invalid_argument);
        }
        CHECK(demands.empty());
        output.setDemand(true, 8192, 1);
        output.setDemand(true, 640, 480);
        CHECK_FALSE(output.isClosed());
        output.close();
        output.close();
        CHECK(output.isClosed());
        output.setDemand(true, 32, 32);
        CHECK(demands == std::vector<std::tuple<bool, uint32_t, uint32_t>>{
                             { true, 8192, 1 }, { true, 640, 480 }, { false, 640, 480 } });
        CHECK_FALSE(output.readFrame());
    }

    TEST_CASE("The memory domain follows the frames read")
    {
        va::RendererOutput output(
            []
            {
                vm::ViewportFrame frame;
                frame.storage.pixels = ca::zeros(ca::Shape{ 1, 1, 4 }, ca::Dtype::UInt8());
                frame.storage.memory = "cpu";
                frame.source = "callback";
                return std::optional<vm::ViewportFrame>(frame);
            },
            {}, "cuda");
        CHECK(output.describe() == vm::Metadata{ { "type", "image" }, { "memory", "cuda" }, { "resize", false } });
        CHECK(output.readFrame());
        CHECK(output.describe().at("memory") == "cpu");
    }

    TEST_CASE("Previews reject mismatched shapes and frames without pixels")
    {
        CHECK(va::RendererOutput::describePreview("LdrColor").empty());
        CHECK(va::RendererOutput::describePreview("DepthSD", "lpe").empty());
        CHECK(va::RendererOutput::describePreview("NormalSD").at("data_type") == "normal3f");
        vm::ViewportFrame frame;
        frame.source = "camera";
        frame.storage.pixels = ca::zeros(ca::Shape{ 2, 2, 2 }, ca::Dtype::Float32());
        CHECK_THROWS_AS(va::RendererOutput::previewPixels(frame, "DepthSD"), std::invalid_argument);
        CHECK_THROWS_AS(va::RendererOutput::previewPixels(frame, "NormalSD"), std::invalid_argument);
        CHECK(va::RendererOutput::previewPixels(frame, "LdrColor").shape() == frame.storage.pixels->shape());
        frame.storage.pixels.reset();
        CHECK_THROWS_AS(va::RendererOutput::previewPixels(frame, "DepthSD"), std::runtime_error);
    }
}

TEST_SUITE("CameraOutput")
{
    TEST_CASE("Requires an output and a camera reader")
    {
        auto connection = std::make_shared<Connection>();
        CHECK_THROWS_AS(
            va::CameraOutput(nullptr, [](const vm::ViewportFrame&) { return std::nullopt; }), std::invalid_argument);
        CHECK_THROWS_AS(va::CameraOutput(connection, {}), std::invalid_argument);
    }

    TEST_CASE("Attaches the camera the reader returns for each exact frame")
    {
        auto connection = std::make_shared<Connection>();
        std::vector<uint64_t> asked;
        va::CameraOutput output(connection,
                                [&](const vm::ViewportFrame& frame) -> std::optional<vm::CameraSnapshot>
                                {
                                    asked.push_back(frame.frameId);
                                    if (frame.frameId == 2)
                                    {
                                        return std::nullopt;
                                    }
                                    return camera(frame.frameId == 3 ? 0 : 640);
                                });
        auto first = output.readFrame();
        REQUIRE(first);
        REQUIRE(first->camera);
        CHECK(first->camera->width == 640);
        auto second = output.readFrame();
        REQUIRE(second);
        CHECK_FALSE(second->camera);
        // A zero-width snapshot is invalid calibration for that frame.
        CHECK_THROWS_AS(output.readFrame(), std::invalid_argument);
        CHECK(asked == std::vector<uint64_t>{ 1, 2, 3 });
        CHECK(output.pickingCapabilities().at("point") == true);
        CHECK(output.pick({ { "x", 1 } }).at("echo").at("x") == 1);
        output.close();
        CHECK_FALSE(output.readFrame());
        CHECK(output.pickingCapabilities().value("point", false) == false);
        CHECK_THROWS_AS(output.pick({}), std::runtime_error);
        CHECK(connection->closes == 1);
    }

    TEST_CASE("Close still closes the wrapped output when the hidden demand fails")
    {
        auto connection = std::make_shared<Connection>();
        connection->failHiddenDemand = true;
        va::CameraOutput output(connection, [](const vm::ViewportFrame&) { return std::nullopt; });
        output.setDemand(true, 64, 32);
        CHECK_THROWS_WITH_AS(output.close(), "hidden demand failed", std::runtime_error);
        CHECK(connection->closes == 1);
        CHECK(output.isClosed());
        output.close();
        CHECK(connection->closes == 1);
        CHECK(connection->demands ==
              std::vector<std::tuple<bool, uint32_t, uint32_t>>{ { true, 64, 32 }, { false, 64, 32 } });
    }
}

TEST_SUITE("ContextOutput")
{
    TEST_CASE("Construction validates its arguments and reads the product")
    {
        CHECK_THROWS_AS(va::ContextOutput(nullptr, g_kVar, g_kProduct), std::invalid_argument);
        CHECK_THROWS_AS(va::ContextOutput(data(), "", g_kProduct), std::invalid_argument);
        CHECK_THROWS_AS(va::ContextOutput(data(), g_kVar, ""), std::invalid_argument);
        auto context = data();
        context->current.erase({ g_kProduct, "resolution" });
        CHECK_THROWS_AS(va::ContextOutput(context, g_kVar, g_kProduct), ci::StatusError);
        va::ContextOutput output(data(), g_kVar, g_kProduct);
        CHECK_THROWS_AS(output.selectRenderVar(""), std::invalid_argument);
    }

    TEST_CASE("Contexts without timestamps read the current publication once per identity")
    {
        auto context = data();
        context->publish(9, 4);
        va::ContextOutput output(context, g_kVar, g_kProduct);
        auto frame = output.readFrame();
        REQUIRE(frame);
        CHECK(frame->generation == 9);
        CHECK(frame->frameId == 4);
        CHECK(frame->captureId == 4);
        CHECK(frame->timeNanoseconds == 7);
        CHECK(frame->storage.memory == "cpu");
        CHECK(frame->source == std::string(g_kProduct) + ":" + g_kVar);
        CHECK(frame->storage.pixels->shape() == ca::Shape{ 2, 3, 4 });
        CHECK(context->payloadReads() == 1);
        // The same identity is served from the retained frame.
        REQUIRE(output.readFrame());
        CHECK(context->payloadReads() == 1);
        context->publish(9, 5);
        REQUIRE(output.readFrame());
        CHECK(output.readFrame()->frameId == 5);
        CHECK(context->payloadReads() == 2);
        // A switch drops the retained frame, so the next read reads the payload again.
        output.selectRenderVar(g_kVar);
        REQUIRE(output.readFrame());
        CHECK(context->payloadReads() == 3);
        output.close();
        CHECK_FALSE(output.readFrame());
    }

    TEST_CASE("Timestamped contexts read the payload at the published time")
    {
        auto context = data();
        context->publishTimed(3, 8);
        va::ContextOutput output(context, g_kVar, g_kProduct);
        auto frame = output.readFrame();
        REQUIRE(frame);
        CHECK(frame->frameId == 8);
        CHECK(context->reads.back() ==
              std::pair<std::string, std::optional<ci::Timestamp>>{ payloadAttribute(), g_kTime });
    }

    TEST_CASE("A payload no longer retained at its time falls back to a current read with the same identity")
    {
        auto context = data();
        context->publishTimed(3, 8);
        context->atTime.insert_or_assign(
            { g_kVar, payloadAttribute() }, ci::Unexpected(failure(ci::StatusCode::eOutOfRange)));
        context->current.insert_or_assign({ g_kVar, payloadAttribute() }, publication(3, 8));
        va::ContextOutput output(context, g_kVar, g_kProduct);
        REQUIRE(output.readFrame());
        CHECK(context->reads.back() ==
              std::pair<std::string, std::optional<ci::Timestamp>>{ payloadAttribute(), std::nullopt });
    }

    TEST_CASE("A context that advanced between the two reads reports no frame")
    {
        auto context = data();
        context->publishTimed(3, 8);
        context->atTime.insert_or_assign({ g_kVar, payloadAttribute() }, publication(3, 9));
        va::ContextOutput output(context, g_kVar, g_kProduct);
        CHECK_FALSE(output.readFrame());
        context->atTime.insert_or_assign({ g_kVar, payloadAttribute() }, publication(4, 8));
        CHECK_FALSE(output.readFrame());
    }

    TEST_CASE("Before the first publication there is no frame, and a malformed payload is rejected")
    {
        auto context = data();
        va::ContextOutput output(context, g_kVar, g_kProduct);
        CHECK_FALSE(output.readFrame());
        context->current.insert_or_assign(
            { g_kVar, payloadAttribute() }, ci::Unexpected(failure(ci::StatusCode::eOutOfRange)));
        CHECK_FALSE(output.readFrame());
        context->current.insert_or_assign({ g_kVar, payloadAttribute() }, ci::Values(std::string("not arrays")));
        CHECK_THROWS_AS(output.readFrame(), std::invalid_argument);
        context->current.insert_or_assign(
            { g_kVar, payloadAttribute() }, ci::Unexpected(failure(ci::StatusCode::eInternalError)));
        CHECK_THROWS_AS(output.readFrame(), ci::StatusError);
    }

    TEST_CASE("Metadata read failures report no frame only when the data is not retained")
    {
        auto context = data();
        va::ContextOutput output(context, g_kVar, g_kProduct);
        context->timed = ci::Result<ci::TimestampedValues>(ci::Unexpected(failure(ci::StatusCode::eOutOfRange)));
        CHECK_FALSE(output.readFrame());
        context->timed = ci::Result<ci::TimestampedValues>(ci::Unexpected(failure(ci::StatusCode::eInternalError)));
        CHECK_THROWS_AS(output.readFrame(), ci::StatusError);
        // The current-read fallback reports its own failures the same way.
        context->timed.reset();
        context->current.insert_or_assign(
            { g_kVar, metadataAttribute() }, ci::Unexpected(failure(ci::StatusCode::eOutOfRange)));
        CHECK_FALSE(output.readFrame());
        context->current.insert_or_assign(
            { g_kVar, metadataAttribute() }, ci::Unexpected(failure(ci::StatusCode::eInternalError)));
        CHECK_THROWS_AS(output.readFrame(), ci::StatusError);
    }

    TEST_CASE("Malformed metadata and timestamps are rejected")
    {
        auto context = data();
        va::ContextOutput output(context, g_kVar, g_kProduct);
        const auto metadata = metadataOf(publication(1, 1));
        context->timed = ci::Result<ci::TimestampedValues>(ci::TimestampedValues{ metadata, { 1, 2 } });
        CHECK_THROWS_WITH_AS(output.readFrame(), "Invalid frame publication timestamps", std::invalid_argument);
        context->timed = ci::Result<ci::TimestampedValues>(ci::TimestampedValues{ publication(1, 1), { 1 } });
        CHECK_THROWS_WITH_AS(output.readFrame(), "Invalid frame publication metadata", std::invalid_argument);
        context->timed = ci::Result<ci::TimestampedValues>(ci::TimestampedValues{ ci::Values(std::string("x")), { 1 } });
        CHECK_THROWS_WITH_AS(output.readFrame(), "Invalid frame publication metadata", std::invalid_argument);
    }

    TEST_CASE("Payload read failures report no frame only when the data is not retained")
    {
        auto context = data();
        context->publish(2, 3);
        va::ContextOutput output(context, g_kVar, g_kProduct);
        context->current.insert_or_assign(
            { g_kVar, payloadAttribute() }, ci::Unexpected(failure(ci::StatusCode::eOutOfRange)));
        CHECK_FALSE(output.readFrame());
        context->current.insert_or_assign(
            { g_kVar, payloadAttribute() }, ci::Unexpected(failure(ci::StatusCode::eInternalError)));
        CHECK_THROWS_AS(output.readFrame(), ci::StatusError);
    }

    TEST_CASE("A publication with no pixels and no native image is not a frame")
    {
        auto context = data();
        context->publish(2, 3);
        context->current.insert_or_assign({ g_kVar, payloadAttribute() }, publication(2, 3, ca::Shape{ 0, 3, 4 }));
        va::ContextOutput output(context, g_kVar, g_kProduct);
        CHECK_FALSE(output.readFrame());
    }
}

TEST_SUITE("GizmoOverlay")
{
    TEST_CASE("Construction, unknown events and a released manager are rejected")
    {
        auto viewports = std::make_shared<vm::ViewportManager>();
        auto visualizers = std::make_shared<vz::VisualizerManager>(viewports);
        CHECK_THROWS_AS(va::GizmoOverlay(nullptr, "scene"), std::invalid_argument);
        CHECK_THROWS_AS(va::GizmoOverlay(visualizers, ""), std::invalid_argument);
        CHECK_THROWS_AS(va::GizmoOverlay(visualizers, "scene", ""), std::invalid_argument);
        auto overlay = std::make_shared<va::GizmoOverlay>(visualizers, "scene");
        CHECK(overlay->describe().at("type") == "overlay");
        for (const char* event : { "moved", "Up", "" })
        {
            CAPTURE(event);
            CHECK_THROWS_AS(overlay->pointer(event, 0.5, 0.5), std::invalid_argument);
        }
        CHECK_FALSE(overlay->pointer("up", 0.5, 0.5));
        vm::ViewportFrame frame;
        frame.source = "camera";
        frame.storage.pixels = ca::zeros(ca::Shape{ 4, 4, 4 }, ca::Dtype::UInt8());
        visualizers.reset();
        CHECK_THROWS_WITH_AS(overlay->compose(frame, *frame.storage.pixels), "The visualizer manager has been released",
                             std::runtime_error);
        viewports->stop();
    }

    // A manager with one overlay scene "scene" whose factory returns the overlay without keeping it alive.
    struct OverlayScene
    {
        std::shared_ptr<vm::ViewportManager> viewports = std::make_shared<vm::ViewportManager>();
        std::shared_ptr<vz::VisualizerManager> visualizers = std::make_shared<vz::VisualizerManager>(viewports);
        std::shared_ptr<va::GizmoOverlay> overlay = std::make_shared<va::GizmoOverlay>(visualizers, "scene");
        vm::ViewportFrame frame;

        OverlayScene()
        {
            std::weak_ptr<va::GizmoOverlay> weak = overlay;
            visualizers->registerVisualizer(
                "scene", [weak]() -> std::shared_ptr<vz::VisualizerBackend> { return weak.lock(); }, "Scene", "overlay");
            frame.source = "camera";
            frame.storage.pixels = ca::zeros(ca::Shape{ 10, 10, 4 }, ca::Dtype::UInt8());
        }
        ~OverlayScene()
        {
            viewports->stop();
        }
        // Draw the scene into the frame's pixels.
        void compose()
        {
            overlay->compose(frame, *frame.storage.pixels);
        }
    };

    TEST_CASE("Scene updates and demand change nothing, and close cancels an unfinished edit")
    {
        OverlayScene scene;
        scene.visualizers->putObject("scene", "cube", { { "space", "screen" }, { "value", { 0.5, 0.5, 0.0 } } });
        scene.compose();
        const auto handles = scene.overlay->getHandles();
        REQUIRE(handles.contains("cube"));
        scene.overlay->replaceScene(vm::Metadata::object());
        scene.overlay->setDemand(false, 1, 1);
        CHECK(scene.overlay->getHandles() == handles);
        REQUIRE(scene.overlay->pointer("down", 0.5, 0.5));
        CHECK(scene.overlay->pointer("move", 0.6, 0.6));
        scene.overlay->close();
        // No edit remains to commit, and the scene keeps its value.
        CHECK_FALSE(scene.overlay->pointer("up", 0.6, 0.6));
        CHECK(scene.visualizers->snapshot("scene").at("objects").at("cube").at("value") ==
              vm::Metadata({ 0.5, 0.5, 0.0 }));
    }

    TEST_CASE("The destructor discards an error from canceling the edit")
    {
        OverlayScene scene;
        scene.visualizers->putObject("scene", "cube", { { "space", "screen" }, { "value", { 0.5, 0.5, 0.0 } } });
        scene.compose();
        REQUIRE(scene.overlay->pointer("down", 0.5, 0.5));
        // Canceling the edit now fails, since its scene is gone.
        scene.visualizers->unregisterVisualizer("scene");
        CHECK_NOTHROW(scene.overlay.reset());
    }

    TEST_CASE("A world drag at a depth that unprojects to infinity is rejected")
    {
        OverlayScene scene;
        // Column-vector perspective projection with near 1 and far 100; a handle 1e13 in front of the camera has a
        // clip depth whose unprojection has a homogeneous coordinate of 1e-13.
        const double near = 1, far = 100;
        vm::CameraSnapshot camera;
        camera.view = { { { 1, 0, 0, 0 }, { 0, 1, 0, 0 }, { 0, 0, 1, 0 }, { 0, 0, 0, 1 } } };
        camera.projection = { { { 1, 0, 0, 0 },
                                { 0, 1, 0, 0 },
                                { 0, 0, (near + far) / (near - far), 2 * near * far / (near - far) },
                                { 0, 0, -1, 0 } } };
        camera.width = 10;
        camera.height = 10;
        scene.frame.camera = camera;
        scene.visualizers->putObject("scene", "far", { { "space", "world" }, { "value", { 0.0, 0.0, -1e13 } } });
        scene.compose();
        REQUIRE(scene.overlay->getHandles().contains("far"));
        REQUIRE(scene.overlay->pointer("down", 0.5, 0.5));
        CHECK_THROWS_WITH_AS(scene.overlay->pointer("move", 0.6, 0.6),
                             "Pointer cannot be unprojected to a finite position", std::invalid_argument);
        CHECK(scene.overlay->pointer("cancel", 0, 0));
    }
}
