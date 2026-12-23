// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// The adapter OpenGL renders the provider core's scene through: the private-stage mirror it fills from the core's scene
// inputs, and direct publication of the core's transform graph. The scene inputs are complete named snapshots over a
// real OVStage, whose dictionary interns their tokens, as the core binds them.

#include "adapter/SceneMirror.hpp"

#include <doctest/doctest.h>
#include <ovstage/ovstage.h>
#include <ovx/path_dictionary/path_dictionary.h>
#include <provider/frame_storage.h>
#include <provider/render_output.h>
#include <provider/renderer_interface.h>
#include <provider/scene/renderer_updates.h>
#include <provider/scene/transform_builder.h>
#include <provider/scene/transform_state.h>
#include <provider/scene/transform_transaction.h>
#include <provider/scene/visibility_state.h>
#include <provider/source/attribute_snapshot.h>
#include <provider/source/scene_attribute_view.h>
#include <provider/source/scene_read_context.h>
#include <provider/source/scene_reader_context.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <optional>
#include <stdlib.h> // POSIX setenv and unsetenv, Windows _putenv_s; <cstdlib> declares only the standard C functions.
#include <string>
#include <utility>
#include <vector>

namespace
{
using isaacsim::rendering::lite::gl::adapter::MirrorUpdate;
using isaacsim::rendering::lite::gl::adapter::placeInstance;
using isaacsim::rendering::lite::gl::adapter::RefreshScope;
using isaacsim::rendering::lite::gl::adapter::SceneMirror;
using ovr::scene::Transform;
using ovr::source::PulledColumn;
using ovr::source::PulledScene;
using ovr::source::SceneReadContext;

constexpr char g_kCube[] = "/World/Cube";
constexpr char g_kStageInfo[] = "/__Fabric_StageInfo";

/** @brief An empty OVStage whose dictionary interns the snapshot's tokens. */
struct SourceStage
{
    ovstage_instance_t* stage = nullptr;

    SourceStage()
    {
        ovstage_instance_desc_t description{};
        description.name = "lite-gl-mirror-test-source";
        REQUIRE(ovstage_create_instance(&description, &stage) == OVSTAGE_OK);
    }
    SourceStage(const SourceStage&) = delete;
    SourceStage& operator=(const SourceStage&) = delete;
    ~SourceStage()
    {
        ovstage_destroy_instance(stage);
    }

    uint64_t token(const std::string& name) const
    {
        ovx_token_t token = OVX_INVALID_TOKEN;
        const ovx_string_t text{ name.data(), name.size() };
        auto* dictionary = ovstage_get_path_dictionary(stage);
        REQUIRE(path_dictionary_create_tokens_from_strings(dictionary, &text, 1, &token).status == OVX_API_SUCCESS);
        return token.raw_id;
    }
};

template <class Value>
PulledColumn column(const Value* data, size_t count, DLDataType dtype, ovstage_attribute_semantic_t meaning, bool array)
{
    PulledColumn result;
    const auto* bytes = reinterpret_cast<const uint8_t*>(data);
    result.bytes.assign(bytes, bytes + count * sizeof(Value));
    result.dtype = dtype;
    result.semantic = meaning;
    result.is_array = array;
    result.ordinal = 1;
    return result;
}

Transform translation(double x, double y, double z)
{
    Transform world = ovr::scene::identity();
    world[12] = x;
    world[13] = y;
    world[14] = z;
    return world;
}

/** @brief A unit cube with a displayColor at @p world, and FabricStageInfo at @p time. */
PulledScene makeScene(const SourceStage& source, const Transform& world, double time, float red = 1.f)
{
    PulledScene scene;
    const uint64_t cube = source.token("Cube");
    const uint64_t info = source.token("FabricStageInfo");
    const double size = 1.0;
    const float color[3] = { red, 0.f, 0.f };
    auto& prim = scene[g_kCube];
    prim["usd-prim-type"] = column(&cube, 1, { kDLUInt, 64, 1 }, OVSTAGE_SEMANTIC_NONE, false);
    prim["size"] = column(&size, 1, { kDLFloat, 64, 1 }, OVSTAGE_SEMANTIC_NONE, false);
    prim["primvars:displayColor"] = column(color, 3, { kDLFloat, 32, 3 }, OVSTAGE_SEMANTIC_NONE, true);
    prim["omni:fabric:worldMatrix"] = column(world.data(), 16, { kDLFloat, 64, 16 }, OVSTAGE_SEMANTIC_MATRIX, false);
    auto& stageInfo = scene[g_kStageInfo];
    stageInfo["usd-prim-type"] = column(&info, 1, { kDLUInt, 64, 1 }, OVSTAGE_SEMANTIC_NONE, false);
    stageInfo["lastGlobalTime"] = column(&time, 1, { kDLFloat, 64, 1 }, OVSTAGE_SEMANTIC_NONE, false);
    return scene;
}

/** @brief The world matrix the private stage holds for @p path at @p ordinal. */
Transform privateWorld(const SceneMirror& mirror, const std::string& path)
{
    const SceneReadContext reader(mirror.getStage(), mirror.getOrdinal());
    ovr::source::SceneAttribute value;
    std::string error;
    REQUIRE(reader.read(path, "omni:fabric:worldMatrix", value, error) == ovr::source::SceneReadStatus::Valid);
    REQUIRE(value.bytes.size() == sizeof(Transform));
    Transform world{};
    std::memcpy(world.data(), value.bytes.data(), sizeof(world));
    return world;
}

} // namespace

TEST_SUITE("isaacsim.rendering.lite.gl scene mirror")
{
    TEST_CASE("Mirrors a snapshot once and then writes only what changed")
    {
        SourceStage source;
        SceneMirror mirror;
        mirror.create("lite-gl-mirror-test");

        const auto first = makeScene(source, translation(0, 0, 0), 1.0);
        const MirrorUpdate initial = mirror.mirrorScene(SceneReadContext(source.stage, 1, first));
        CHECK(initial.written);
        CHECK(initial.geometry);
        // The cube and FabricStageInfo are mirrored; lastGlobalTime is not.
        CHECK(initial.worlds == 2);
        REQUIRE(mirror.findWorld(g_kCube));
        CHECK(*mirror.findWorld(g_kCube) == translation(0, 0, 0));

        SUBCASE("An unchanged snapshot writes nothing")
        {
            const auto ordinal = mirror.getOrdinal();
            const MirrorUpdate again = mirror.mirrorScene(SceneReadContext(source.stage, 2, first));
            CHECK_FALSE(again.written);
            CHECK(again.ordinal == ordinal);
        }
        SUBCASE("lastGlobalTime alone neither writes nor rebuilds")
        {
            const auto later = makeScene(source, translation(0, 0, 0), 2.0);
            const MirrorUpdate update = mirror.mirrorScene(SceneReadContext(source.stage, 2, later));
            CHECK_FALSE(update.written);
            CHECK_FALSE(update.geometry);
            CHECK_FALSE(update.materials);
            CHECK(update.worlds == 0);
        }
        SUBCASE("A world change writes the world and asks for no rebuild")
        {
            const auto moved = makeScene(source, translation(3, 0, 0), 2.0);
            const MirrorUpdate update = mirror.mirrorScene(SceneReadContext(source.stage, 2, moved));
            CHECK(update.written);
            CHECK_FALSE(update.geometry);
            CHECK(update.worlds == 1);
            CHECK(update.columns == 0);
            CHECK(privateWorld(mirror, g_kCube) == translation(3, 0, 0));
        }
        SUBCASE("A resolved world comes before the snapshot's world column")
        {
            ovr::scene::TransformState empty;
            const std::vector<std::string> paths{ g_kCube };
            ovr::scene::TransformBuilder builder(empty, paths);
            builder.set(0, "", { translation(5, 0, 0), ovr::scene::Authority::World, false });
            const auto worlds = std::move(builder).finish();
            const MirrorUpdate update = mirror.mirrorScene(SceneReadContext(source.stage, 2, first, &worlds));
            CHECK(update.worlds == 1);
            CHECK(privateWorld(mirror, g_kCube) == translation(5, 0, 0));
        }
        SUBCASE("A displayColor change refreshes that mesh's material")
        {
            const auto recolored = makeScene(source, translation(0, 0, 0), 1.0, 0.5f);
            const MirrorUpdate update = mirror.mirrorScene(SceneReadContext(source.stage, 2, recolored));
            CHECK(update.written);
            CHECK_FALSE(update.geometry);
            CHECK(update.colorPaths == std::vector<std::string>{ g_kCube });
        }
        SUBCASE("A geometry value change asks for a rebuild")
        {
            auto resized = first;
            const double size = 2.0;
            resized[g_kCube]["size"] = column(&size, 1, { kDLFloat, 64, 1 }, OVSTAGE_SEMANTIC_NONE, false);
            const MirrorUpdate update = mirror.mirrorScene(SceneReadContext(source.stage, 2, resized));
            CHECK(update.written);
            CHECK(update.geometry);
        }
        SUBCASE("A removed column is deleted and asks for a rebuild")
        {
            auto plain = first;
            plain[g_kCube].erase("primvars:displayColor");
            const MirrorUpdate update = mirror.mirrorScene(SceneReadContext(source.stage, 2, plain));
            CHECK(update.written);
            CHECK(update.geometry);
            CHECK_FALSE(mirror.mirrorScene(SceneReadContext(source.stage, 3, plain)).written);
        }
        SUBCASE("A removed prim is deleted from the private stage")
        {
            auto without = first;
            without.erase(g_kCube);
            const MirrorUpdate update = mirror.mirrorScene(SceneReadContext(source.stage, 2, without));
            CHECK(update.written);
            CHECK(update.geometry);
            CHECK(mirror.findWorld(g_kCube) == nullptr);
            const SceneReadContext reader(mirror.getStage(), mirror.getOrdinal());
            ovr::source::SceneAttribute value;
            std::string error;
            CHECK(reader.read(g_kCube, "size", value, error) != ovr::source::SceneReadStatus::Valid);
            CHECK_FALSE(mirror.mirrorScene(SceneReadContext(source.stage, 3, without)).written);
        }
        SUBCASE("A refresh writes changed worlds and refuses a new prim")
        {
            const auto moved = makeScene(source, translation(0, 2, 0), 1.0);
            const char* changed[] = { g_kCube };
            const MirrorUpdate update =
                mirror.refresh(SceneReadContext(source.stage, 2, moved), changed, 1, RefreshScope::ePaths);
            CHECK_FALSE(update.rebuild);
            CHECK(update.written);
            CHECK(update.worlds == 1);
            CHECK(privateWorld(mirror, g_kCube) == translation(0, 2, 0));

            auto added = moved;
            added["/World/Other"] = added[g_kCube];
            const char* addedPath[] = { "/World/Other" };
            const MirrorUpdate refused =
                mirror.refresh(SceneReadContext(source.stage, 3, added), addedPath, 1, RefreshScope::ePaths);
            CHECK(refused.rebuild);
            CHECK_FALSE(refused.written);
        }
        SUBCASE("A prim that changes its type is reclassified")
        {
            const uint64_t xform = source.token("Xform");
            const uint64_t light = source.token("SphereLight");
            auto typed = first;
            typed["/World/P"]["usd-prim-type"] = column(&xform, 1, { kDLUInt, 64, 1 }, OVSTAGE_SEMANTIC_NONE, false);
            REQUIRE(mirror.mirrorScene(SceneReadContext(source.stage, 2, typed)).written);
            CHECK(mirror.getLightPaths().empty());

            auto retyped = typed;
            retyped["/World/P"]["usd-prim-type"] = column(&light, 1, { kDLUInt, 64, 1 }, OVSTAGE_SEMANTIC_NONE, false);
            const char* changed[] = { "/World/P" };
            const MirrorUpdate refused =
                mirror.refresh(SceneReadContext(source.stage, 3, retyped), changed, 1, RefreshScope::ePaths);
            CHECK(refused.rebuild);
            const MirrorUpdate update = mirror.mirrorScene(SceneReadContext(source.stage, 3, retyped));
            CHECK(update.geometry);
            CHECK(mirror.getLightPaths() == std::vector<std::string>{ "/World/P" });
        }
        SUBCASE("After a reset the next update rewrites every value")
        {
            mirror.reset();
            const MirrorUpdate update = mirror.mirrorScene(SceneReadContext(source.stage, 2, first));
            CHECK(update.written);
            CHECK(update.geometry);
        }
    }
}

namespace
{
/**
 * @brief An OpenGL renderer driven through the adapter's renderer functions, as the provider core drives it.
 * @details It renders s_kScale times the 32 x 24 grid its callers address and samples a pixel at each grid cell's
 * center. On NVIDIA L40 CI hosts (GLES 3.2, driver 595.58.03) a 32 x 24 render sampled near-black, colorless cube
 * pixels, which does not reproduce elsewhere; the larger frame tests the hypothesis that the tiny framebuffer caused
 * it.
 */
struct AdapterRenderer
{
    static constexpr int s_kScale = 4;
    static constexpr int s_kWidth = 32 * s_kScale;
    static constexpr int s_kHeight = 24 * s_kScale;

    ovgl_renderer_t* renderer = nullptr;
    SourceStage core;

    AdapterRenderer()
    {
        const ovgl_renderer_desc_t description{ 0, 1, 1, "lite-gl-direct-test" };
        REQUIRE(ovgl_create_renderer(&description, &renderer).status == 0);
        REQUIRE(ovgl_attach_ovstage(renderer, core.stage).status == 0);
        ovgl_camera_t camera{};
        camera.eye[2] = 5;
        camera.up[1] = 1;
        camera.fov_y_rad = 1.0;
        camera.image_width = s_kWidth;
        camera.image_height = s_kHeight;
        REQUIRE(ovgl_set_camera(renderer, &camera).status == 0);
    }
    AdapterRenderer(const AdapterRenderer&) = delete;
    AdapterRenderer& operator=(const AdapterRenderer&) = delete;
    ~AdapterRenderer()
    {
        ovgl_destroy_renderer(renderer);
    }

    /**
     * @brief Render the core's @p ordinal with @p context bound; the RGB of the pixel at @p row, @p column of the
     * 32 x 24 grid.
     */
    std::array<int, 3> pixel(ovstage_ordinal_t ordinal, const SceneReadContext* context, int row, int column)
    {
        _render(ordinal, context);
        const int y = row * s_kScale + s_kScale / 2;
        const int x = column * s_kScale + s_kScale / 2;
        const auto* rgba = m_frame.data() + (y * s_kWidth + x) * 4;
        return { rgba[0], rgba[1], rgba[2] };
    }

    /** @brief Render the core's @p ordinal with @p context bound; the red channel sampled at grid cell (12, 16), near
     * the frame center. */
    int render(ovstage_ordinal_t ordinal, const SceneReadContext* context)
    {
        return pixel(ordinal, context, 12, 16)[0];
    }

    /**
     * @brief The last frame's drawn (non-black) pixel count, their bounding box and per-channel maximum, for
     * diagnostics: no drawn pixels means the cube was not drawn; a cube-sized count with equal channel maxima
     * means it was drawn without color.
     */
    std::string summary() const
    {
        REQUIRE(m_frame.size() == static_cast<std::size_t>(s_kWidth * s_kHeight * 4));
        int drawn = 0;
        int left = s_kWidth, top = s_kHeight, right = -1, bottom = -1;
        std::array<int, 3> maximum{};
        for (int y = 0; y < s_kHeight; ++y)
        {
            for (int x = 0; x < s_kWidth; ++x)
            {
                const auto* rgba = m_frame.data() + (y * s_kWidth + x) * 4;
                if (rgba[0] == 0 && rgba[1] == 0 && rgba[2] == 0)
                {
                    continue;
                }
                ++drawn;
                left = std::min(left, x);
                right = std::max(right, x);
                top = std::min(top, y);
                bottom = std::max(bottom, y);
                for (int channel = 0; channel < 3; ++channel)
                {
                    maximum[channel] = std::max<int>(maximum[channel], rgba[channel]);
                }
            }
        }
        return "drawn " + std::to_string(drawn) + " of " + std::to_string(s_kWidth * s_kHeight) + " in x " +
               std::to_string(left) + ".." + std::to_string(right) + ", y " + std::to_string(top) + ".." +
               std::to_string(bottom) + "; max " + std::to_string(maximum[0]) + ", " + std::to_string(maximum[1]) +
               ", " + std::to_string(maximum[2]);
    }

private:
    void _render(ovstage_ordinal_t ordinal, const SceneReadContext* context)
    {
        const auto previous = ovr_set_scene_inputs(renderer, { context, nullptr });
        REQUIRE(m_frame.resizeForOverwrite(s_kWidth * s_kHeight * 4));
        const auto result = ovr_render_frame(renderer, ordinal, &m_frame, s_kWidth, s_kHeight, nullptr);
        ovr_set_scene_inputs(renderer, previous);
        REQUIRE(result.status == 0);
    }

    ovrtx_ovgl_detail::FrameBuffer m_frame;
};

std::vector<std::string> consumers(ovgl_renderer_t* renderer)
{
    std::vector<std::string> paths;
    const bool visited = ovr_visit_world_consumers(
        renderer, [](void* user, const char* path) { static_cast<std::vector<std::string>*>(user)->push_back(path); },
        &paths);
    return visited ? paths : std::vector<std::string>{};
}
/** @brief Set OpenGL's debug visualization, which a renderer reads when it creates its GPU, for one scope. */
class ScopedDebugView
{
public:
    explicit ScopedDebugView(const char* mode)
    {
        if (const char* previous = std::getenv(s_kName))
        {
            m_previous = previous;
        }
        _set(mode);
    }
    ~ScopedDebugView()
    {
        _set(m_previous ? m_previous->c_str() : nullptr);
    }
    ScopedDebugView(const ScopedDebugView&) = delete;
    ScopedDebugView& operator=(const ScopedDebugView&) = delete;

private:
    static constexpr const char* s_kName = "NU_OPENGL_DEBUG_MODE";

    static void _set(const char* value)
    {
#ifdef _WIN32
        _putenv_s(s_kName, value ? value : "");
#else
        if (value)
        {
            setenv(s_kName, value, 1);
        }
        else
        {
            unsetenv(s_kName);
        }
#endif
    }

    std::optional<std::string> m_previous;
};

/**
 * @brief The red cube's pixel under OpenGL's base color, base color input, ambient and direct
 * light debug views, for diagnostics: it tells a missing displayColor from missing light on hosts where the cube
 * renders colorless.
 */
std::string debugViews()
{
    std::string views;
    for (const char* mode : { "1", "5", "6", "28", "29", "30" })
    {
        const ScopedDebugView view(mode);
        AdapterRenderer adapter;
        const auto scene = makeScene(adapter.core, translation(0, 0, 0), 1.0);
        const SceneReadContext context(adapter.core.stage, 1, scene);
        const auto rgb = adapter.pixel(1, &context, 12, 16);
        views += std::string("; view ") + mode + ": " + std::to_string(rgb[0]) + ", " + std::to_string(rgb[1]) + ", " +
                 std::to_string(rgb[2]);
    }
    return views;
}

} // namespace

TEST_SUITE("isaacsim.rendering.lite.gl direct publication")
{
    TEST_CASE(
        "An instance places its prototype's prims relative to the prototype root, unless that root is singular or "
        "non-finite")
    {
        // A quarter turn about z at the given position, in the row-vector convention.
        const auto quarterTurn = [](double x, double y)
        {
            Transform turn = translation(x, y, 0);
            turn[0] = 0;
            turn[1] = 1;
            turn[4] = -1;
            turn[5] = 0;
            return turn;
        };
        // The prim is turned once and lies 1 along y from its prototype root at (3, 2); in an instance turned once at
        // (10, 0), it is turned twice and lies 1 along the instance's y axis, at (9, 0). Every other order of the three
        // matrices places it elsewhere.
        const Transform prototype = translation(3, 2, 0);
        const Transform backing = quarterTurn(3, 3);
        const auto placed = placeInstance(backing, prototype, quarterTurn(10, 0));
        REQUIRE(placed.has_value());
        Transform halfTurn = translation(9, 0, 0);
        halfTurn[0] = -1;
        halfTurn[5] = -1;
        CHECK(*placed == halfTurn);

        Transform flat = prototype;
        flat[10] = 0;
        CHECK_FALSE(placeInstance(backing, flat, quarterTurn(10, 0)).has_value());
        Transform undefined = prototype;
        undefined[12] = std::numeric_limits<double>::quiet_NaN();
        CHECK_FALSE(placeInstance(backing, undefined, quarterTurn(10, 0)).has_value());
    }

    TEST_CASE("Publishes the core's transform graph directly and keeps the mirror coherent")
    {
        AdapterRenderer adapter;
        const auto scene = makeScene(adapter.core, translation(0, 0, 0), 1.0);
        ovr::scene::TransformState empty;
        const std::vector<std::string> paths{ g_kCube };
        ovr::scene::TransformBuilder builder(empty, paths);
        builder.set(0, "", { translation(0, 0, 0), ovr::scene::Authority::World, false });
        auto worlds = std::move(builder).finish();
        const auto visibility =
            ovr::scene::VisibilityState{}.prepare({ { 0, ovr::scene::TransformState::noParent } }, worlds.generation());
        const SceneReadContext context(adapter.core.stage, 1, scene, &worlds);

        // Nothing is seeded before the first render, so the core keeps to the mirror.
        CHECK_FALSE(ovr_direct_scene_ready(adapter.renderer, worlds.generation()));
        CHECK(ovr_world_consumer_revision(adapter.renderer) == 0);

        ovr_set_direct_scene(adapter.renderer, &worlds, &visibility, nullptr, 0, false);
        const int background = [&]
        {
            auto away = scene;
            away.erase(g_kCube);
            AdapterRenderer empty;
            const SceneReadContext emptyContext(empty.core.stage, 1, away);
            return empty.render(1, &emptyContext);
        }();
        const int cube = adapter.render(1, &context);
        REQUIRE(cube != background);
        CHECK(ovr_direct_scene_ready(adapter.renderer, worlds.generation()));
        CHECK_FALSE(ovr_direct_scene_ready(adapter.renderer, worlds.generation() + 1));
        CHECK(ovr_world_consumer_revision(adapter.renderer) != 0);
        CHECK(consumers(adapter.renderer) == std::vector<std::string>{ g_kCube });
        CHECK(ovr_direct_lights_ready(adapter.renderer, &worlds));

        ovr::scene::TransformWorkspace workspace;
        const auto move = [&](const Transform& world)
        {
            auto transaction = ovr::scene::TransformTransaction::prepare(
                worlds, workspace, worlds.generation(), { { 0, world, ovr::scene::Authority::World } });
            transaction.commit();
        };

        SUBCASE("A sparse publication moves the changed mesh")
        {
            move(translation(100, 0, 0));
            const uint32_t changed[] = { 0 };
            ovr_set_direct_scene(adapter.renderer, &worlds, &visibility, changed, 1, true);
            REQUIRE(ovr_publish_direct_scene(adapter.renderer, 3, true) == 0);
            CHECK(adapter.render(3, nullptr) == background);
            CHECK(ovr_direct_scene_ready(adapter.renderer, worlds.generation()));
        }
        SUBCASE("A full publication moves every mesh, and the next mirror update keeps the published pose")
        {
            move(translation(100, 0, 0));
            ovr_set_direct_scene(adapter.renderer, &worlds, &visibility, nullptr, 0, false);
            REQUIRE(ovr_publish_direct_scene(adapter.renderer, 3, true) == 0);
            CHECK(adapter.render(3, nullptr) == background);

            // An ordinary step mirrors the scene again; the private stage still holds the old world column.
            const SceneReadContext next(adapter.core.stage, 4, scene, &worlds);
            CHECK(adapter.render(5, &next) == background);

            // Back at the origin through the mirror alone: the stage rows the direct publication bypassed are current.
            move(translation(0, 0, 0));
            const SceneReadContext back(adapter.core.stage, 6, scene, &worlds);
            CHECK(adapter.render(7, &back) == cube);
        }
        SUBCASE("A refused publication revokes readiness and the mirror recovers")
        {
            const auto hidden = ovr::scene::VisibilityState{}.prepare(
                { { 0, ovr::scene::TransformState::noParent, true } }, worlds.generation());
            ovr_set_direct_scene(adapter.renderer, &worlds, &hidden, nullptr, 0, false);
            CHECK(ovr_publish_direct_scene(adapter.renderer, 3, true) != 0);
            CHECK_FALSE(ovr_direct_scene_ready(adapter.renderer, worlds.generation()));
            ovr_set_direct_scene(adapter.renderer, &worlds, &visibility, nullptr, 0, false);
            CHECK(adapter.render(3, &context) == cube);
            CHECK(ovr_direct_scene_ready(adapter.renderer, worlds.generation()));
        }
        SUBCASE("A new graph generation is not ready until a render seeds it")
        {
            ovr::scene::TransformBuilder rebuilt(worlds, paths);
            rebuilt.set(0, "", { translation(0, 0, 0), ovr::scene::Authority::World, false });
            const auto next = std::move(rebuilt).finish();
            CHECK_FALSE(ovr_direct_scene_ready(adapter.renderer, next.generation()));
        }
        ovr_set_direct_scene(adapter.renderer, nullptr, nullptr, nullptr, 0, false);
    }

    TEST_CASE("A sparse publication moves only the listed nodes, and a dome that moves refuses direct lights")
    {
        AdapterRenderer adapter;
        // Cube A at the image center, cube B to its right, and a dome, which OpenGL cannot re-pose directly.
        auto scene = makeScene(adapter.core, translation(0, 0, 0), 1.0);
        scene["/World/B"] = scene[g_kCube];
        const uint64_t domeType = adapter.core.token("DomeLight");
        const float intensity = 1000.f;
        auto& dome = scene["/World/Dome"];
        dome["usd-prim-type"] = column(&domeType, 1, { kDLUInt, 64, 1 }, OVSTAGE_SEMANTIC_NONE, false);
        dome["inputs:intensity"] = column(&intensity, 1, { kDLFloat, 32, 1 }, OVSTAGE_SEMANTIC_NONE, false);
        const std::vector<std::string> paths{ g_kCube, "/World/B", "/World/Dome" };
        ovr::scene::TransformState empty;
        ovr::scene::TransformBuilder builder(empty, paths);
        builder.set(0, "", { translation(0, 0, 0), ovr::scene::Authority::World, false });
        builder.set(1, "", { translation(1.5, 0, 0), ovr::scene::Authority::World, false });
        builder.set(2, "", { translation(0, 0, 0), ovr::scene::Authority::World, false });
        auto worlds = std::move(builder).finish();
        constexpr auto root = ovr::scene::TransformState::noParent;
        const auto visibility =
            ovr::scene::VisibilityState{}.prepare({ { 0, root }, { 1, root }, { 2, root } }, worlds.generation());
        const SceneReadContext context(adapter.core.stage, 1, scene, &worlds);
        ovr_set_direct_scene(adapter.renderer, &worlds, &visibility, nullptr, 0, false);
        const auto a = adapter.pixel(1, &context, 12, 16);
        const auto b = adapter.pixel(1, &context, 12, 22);
        REQUIRE(ovr_direct_scene_ready(adapter.renderer, worlds.generation()));
        // Consumers are reported in path order.
        CHECK(consumers(adapter.renderer) == std::vector<std::string>{ "/World/B", g_kCube, "/World/Dome" });
        CHECK(ovr_direct_lights_ready(adapter.renderer, &worlds));

        ovr::scene::TransformWorkspace workspace;
        const auto move = [&](std::vector<ovr::scene::TransformEdit> edits)
        { ovr::scene::TransformTransaction::prepare(worlds, workspace, worlds.generation(), edits).commit(); };
        move({ { 0, translation(100, 0, 0), ovr::scene::Authority::World },
               { 1, translation(100, 0, 0), ovr::scene::Authority::World } });

        // Only A is listed as changed: B keeps its resident pose.
        const uint32_t changed[] = { 0 };
        ovr_set_direct_scene(adapter.renderer, &worlds, &visibility, changed, 1, true);
        REQUIRE(ovr_publish_direct_scene(adapter.renderer, 3, true) == 0);
        CHECK(adapter.pixel(3, nullptr, 12, 16) != a);
        CHECK(adapter.pixel(3, nullptr, 12, 22) == b);

        // A complete publication moves B too.
        ovr_set_direct_scene(adapter.renderer, &worlds, &visibility, nullptr, 0, false);
        REQUIRE(ovr_publish_direct_scene(adapter.renderer, 5, true) == 0);
        CHECK(adapter.pixel(5, nullptr, 12, 22) != b);

        // The dome cannot move through a direct publication.
        move({ { 2, translation(0, 3, 0), ovr::scene::Authority::World } });
        CHECK_FALSE(ovr_direct_lights_ready(adapter.renderer, &worlds));
        ovr_set_direct_scene(adapter.renderer, nullptr, nullptr, nullptr, 0, false);
    }

    TEST_CASE("A displayColor change recolors a mesh without a bound material")
    {
        AdapterRenderer adapter;
        const auto red = makeScene(adapter.core, translation(0, 0, 0), 1.0, 1.f);
        const SceneReadContext redContext(adapter.core.stage, 1, red);
        const auto before = adapter.pixel(1, &redContext, 12, 16);
        const std::string beforeFrame = adapter.summary() + (before[0] > before[1] ? std::string() : debugViews());
        INFO("before ", before[0], ", ", before[1], ", ", before[2], "; ", beforeFrame);
        CHECK(before[0] > before[1]);

        auto green = red;
        const float color[3] = { 0.f, 1.f, 0.f };
        green[g_kCube]["primvars:displayColor"] = column(color, 3, { kDLFloat, 32, 3 }, OVSTAGE_SEMANTIC_NONE, true);
        const SceneReadContext greenContext(adapter.core.stage, 2, green);
        const auto after = adapter.pixel(2, &greenContext, 12, 16);
        const std::string afterFrame = adapter.summary();
        INFO("after ", after[0], ", ", after[1], ", ", after[2], "; ", afterFrame);
        CHECK(after[1] > after[0]);
    }

    TEST_CASE("A displayColor change recolors only its mesh, beside a mesh of the same color")
    {
        AdapterRenderer adapter;
        // Two meshes of one color can share material state, so the refresh must keep the other mesh's color.
        auto red = makeScene(adapter.core, translation(0, 0, 0), 1.0, 1.f);
        const Transform right = translation(1.5, 0, 0);
        red["/World/Other"] = red[g_kCube];
        red["/World/Other"]["omni:fabric:worldMatrix"] =
            column(right.data(), 16, { kDLFloat, 64, 16 }, OVSTAGE_SEMANTIC_MATRIX, false);
        const SceneReadContext redContext(adapter.core.stage, 1, red);
        const auto cube = adapter.pixel(1, &redContext, 12, 16);
        const auto other = adapter.pixel(1, &redContext, 12, 23);
        const std::string redFrame = adapter.summary();
        INFO("cube ", cube[0], ", ", cube[1], ", ", cube[2], "; other ", other[0], ", ", other[1], ", ", other[2], "; ",
             redFrame);
        CHECK(cube[0] > cube[1]);
        CHECK(other[0] > other[1]);

        auto green = red;
        const float color[3] = { 0.f, 1.f, 0.f };
        green[g_kCube]["primvars:displayColor"] = column(color, 3, { kDLFloat, 32, 3 }, OVSTAGE_SEMANTIC_NONE, true);
        const SceneReadContext greenContext(adapter.core.stage, 2, green);
        const auto recolored = adapter.pixel(2, &greenContext, 12, 16);
        const auto unchanged = adapter.pixel(2, &greenContext, 12, 23);
        const std::string greenFrame = adapter.summary();
        INFO("recolored ", recolored[0], ", ", recolored[1], ", ", recolored[2], "; unchanged ", unchanged[0], ", ",
             unchanged[1], ", ", unchanged[2], "; ", greenFrame);
        CHECK(recolored[1] > recolored[0]);
        CHECK(unchanged == other);
    }
}
