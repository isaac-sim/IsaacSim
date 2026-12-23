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

// The OpenGL renderer library, loaded by path with its symbols kept local, as the renderer participant loads it.

#include "GlSettings.h"

#include <doctest/doctest.h>
#include <isaacsim/common/system/SharedLibrary.hpp>
#include <isaacsim/rendering/lite/gl/GlConfig.hpp>
#include <isaacsim/rendering/registration/DmaBufOutput.h>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <ovr/extensions.h>
#include <ovrtx/ovrtx.h>
#include <ovstage/ovstage.h>
#include <ovstage/ovstage_api/ovstage_api_utils.h>
#include <ovstage/ovstage_population.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cstdint>
#include <cstring>
#include <functional>
#include <iterator>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

namespace
{

namespace system = isaacsim::common::system;

// NOLINTBEGIN(readability-identifier-naming)
#define ISAACSIM_TEST_OVRTX_FUNCTIONS(X)                                                                               \
    X(add_performance_metric_value)                                                                                    \
    X(add_performance_metric_value_with_custom_execution_id)                                                           \
    X(add_performance_metric_value_with_thread_execution_id)                                                           \
    X(add_usd_reference_from_file)                                                                                     \
    X(add_usd_reference_from_string)                                                                                   \
    X(attach_ovstage)                                                                                                  \
    X(clear_history)                                                                                                   \
    X(clone_usd)                                                                                                       \
    X(create_attribute_binding)                                                                                        \
    X(create_renderer)                                                                                                 \
    X(data_notify_changed)                                                                                             \
    X(destroy_attribute_binding)                                                                                       \
    X(destroy_renderer)                                                                                                \
    X(destroy_results)                                                                                                 \
    X(detach_ovstage)                                                                                                  \
    X(enqueue_pick_query)                                                                                              \
    X(fetch_query_results)                                                                                             \
    X(fetch_read_result)                                                                                               \
    X(fetch_results)                                                                                                   \
    X(get_last_error)                                                                                                  \
    X(get_path_dictionary)                                                                                             \
    X(get_performance_data_update)                                                                                     \
    X(get_performance_data_update_as_json)                                                                             \
    X(initialize)                                                                                                      \
    X(library_telemetry_opt_out)                                                                                       \
    X(map_attribute)                                                                                                   \
    X(map_render_var_output)                                                                                           \
    X(open_usd_from_file)                                                                                              \
    X(open_usd_from_string)                                                                                            \
    X(query_extension)                                                                                                 \
    X(query_op_status)                                                                                                 \
    X(query_prims)                                                                                                     \
    X(read_attribute)                                                                                                  \
    X(register_data_provider)                                                                                          \
    X(release_op_status)                                                                                               \
    X(release_performance_data_update)                                                                                 \
    X(release_query_results)                                                                                           \
    X(release_read_result)                                                                                             \
    X(remove_usd)                                                                                                      \
    X(reset)                                                                                                           \
    X(reset_stage)                                                                                                     \
    X(set_pickable)                                                                                                    \
    X(set_pickable_strings)                                                                                            \
    X(set_selection_group_styles)                                                                                      \
    X(set_selection_outline_group)                                                                                     \
    X(set_selection_outline_group_strings)                                                                             \
    X(shutdown)                                                                                                        \
    X(start_profiling)                                                                                                 \
    X(step)                                                                                                            \
    X(step_with_stage)                                                                                                 \
    X(stop_profiling)                                                                                                  \
    X(unmap_attribute)                                                                                                 \
    X(unmap_render_var_output)                                                                                         \
    X(unregister_data_provider)                                                                                        \
    X(update_from_stage)                                                                                               \
    X(update_stage_from_usd_time)                                                                                      \
    X(wait_op)                                                                                                         \
    X(write_attribute)

/** @brief The OpenGL renderer library's entry points. */
struct Api
{
    system::SharedLibrary library;
#define ISAACSIM_TEST_DECLARE(name) decltype(&::ovrtx_##name) name = nullptr;
    ISAACSIM_TEST_OVRTX_FUNCTIONS(ISAACSIM_TEST_DECLARE)
#undef ISAACSIM_TEST_DECLARE

    // Opened as the renderer participant opens it: the library GlConfig names, with its own directory searched for
    // its dependencies.
    Api() : library(isaacsim::rendering::lite::gl::GlConfig().openLibrary())
    {
        REQUIRE_MESSAGE(library.isLoaded(), library.getError());
        // Renderer libraries stay loaded for the rest of the process, as the renderer participant keeps them.
        library.keepLoaded();
#define ISAACSIM_TEST_LOAD(name) name = library.getFunction<decltype(name)>("ovrtx_" #name);
        ISAACSIM_TEST_OVRTX_FUNCTIONS(ISAACSIM_TEST_LOAD)
#undef ISAACSIM_TEST_LOAD
        const ovrtx_config_t empty{};
        REQUIRE(initialize(&empty).status == OVRTX_API_SUCCESS);
    }

    std::string error() const
    {
        const auto text = get_last_error();
        return std::string(text.ptr ? text.ptr : "", text.length);
    }

    template <class Table>
    const Table* extension(const char* name) const
    {
        const void* table = nullptr;
        return query_extension(name, &table).status == OVRTX_API_SUCCESS ? static_cast<const Table*>(table) : nullptr;
    }
};
// NOLINTEND(readability-identifier-naming)

const Api& api()
{
    static const Api s_kApi;
    return s_kApi;
}

/** @brief Destroys a renderer detached, which also frees its stage for the next renderer. */
struct DetachAndDestroy
{
    void operator()(ovrtx_renderer_t* renderer) const
    {
        // A test may have detached it already, so a failed detach is expected.
        api().detach_ovstage(renderer);
        api().destroy_renderer(renderer);
    }
};

/** @brief A stage populated and sealed at one ordinal, 1 unless given, with a cube in front of a camera, and a renderer
 * attached to it. */
struct Fixture
{
    int64_t stageId{ -1 };
    ovstage_instance_t* stage{ nullptr };
    ovrtx_renderer_t* renderer{ nullptr };

    explicit Fixture(const std::string& orderedVars = "</AuthoredColor>, </Depth>", ovstage_ordinal_t populated = 1)
    {
        std::string scene = R"usd(#usda 1.0
(metersPerUnit = 1)
def Cube "Cube"
{
    double size = 1
}
def Camera "Camera"
{
    double3 xformOp:translate = (0, 0, 5)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
def RenderVar "AuthoredColor"
{
    string sourceName = "LdrColor"
}
def RenderVar "Depth"
{
    string sourceName = "DistanceToImagePlaneSD"
}
def RenderProduct "Product"
{
    rel camera = </Camera>
    rel orderedVars = [ORDERED_VARS]
    int2 resolution = (64, 48)
}
def Camera "SideCamera"
{
    double3 xformOp:translate = (3, 0, 5)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
def RenderProduct "Side"
{
    rel camera = </SideCamera>
    rel orderedVars = [</AuthoredColor>]
    int2 resolution = (32, 24)
}
)usd";
        scene.replace(scene.find("ORDERED_VARS"), std::strlen("ORDERED_VARS"), orderedVars);
        // Create the stage as applications do, which registers the bundled schemas before any population in this
        // process; a raw instance would read the schema registry first and leave later stages without those schemas.
        stageId = isaacsim::usd::ovstage::createStage();
        stage = static_cast<ovstage_instance_t*>(isaacsim::usd::ovstage::getStagePtr(stageId));
        REQUIRE(stage);
        ovstage_population_desc_t population{};
        population.domains = OVSTAGE_POPULATION_DOMAIN_RENDERING;
        const ovx_string_t metadata{ "metersPerUnit", 13 };
        population.stage_metadata_paths = &metadata;
        population.stage_metadata_path_count = 1;
        const auto opened = ovstage_population_open_usd_from_string_with_desc(
            stage, { scene.data(), scene.size() }, populated, 0, &population, 1);
        REQUIRE(opened.status == OVSTAGE_OK);
        REQUIRE(ovstage_population_wait_op(stage, opened.op_index, OVSTAGE_TIMEOUT_INFINITE, nullptr) == OVSTAGE_OK);
        seal(populated);
        const ovrtx_config_t configuration{};
        REQUIRE(api().create_renderer(&configuration, &renderer).status == OVRTX_API_SUCCESS);
        REQUIRE(api().attach_ovstage(renderer, stage).status == OVRTX_API_SUCCESS);
    }

    /** @brief Seal the stage's snapshots up to @p ordinal. */
    void seal(ovstage_ordinal_t ordinal) const
    {
        ovstage_write_floor_desc_t floor{};
        floor.ordinal = ordinal;
        floor.scope = OVSTAGE_SCOPE_ALL;
        const auto sealed = ovstage_advance_write_floor(stage, &floor);
        REQUIRE(sealed.status == OVSTAGE_OK);
        REQUIRE(ovstage_wait_op(stage, sealed.op_index, OVSTAGE_TIMEOUT_INFINITE, nullptr) == OVSTAGE_OK);
        ovstage_release_op(stage, sealed.op_index);
    }

    ~Fixture()
    {
        if (renderer)
        {
            DetachAndDestroy{}(renderer);
        }
        if (stageId >= 0)
        {
            isaacsim::usd::ovstage::closeStage(stageId);
        }
    }

    /** @brief Render the product once and return the step result and its first frame. */
    std::pair<ovrtx_step_result_handle_t, ovrtx_render_product_frame_output_t> render() const
    {
        const ovx_string_t product{ "/Product", 8 };
        ovrtx_step_result_handle_t result{};
        const auto step = api().step_with_stage(renderer, { &product, 1 }, 0.0, 1, &result);
        INFO(api().error());
        REQUIRE(step.status == OVRTX_API_SUCCESS);
        ovrtx_render_product_set_outputs_t outputs{};
        REQUIRE(api().fetch_results(renderer, result, { 0 }, &outputs).status == OVRTX_API_SUCCESS);
        REQUIRE(outputs.output_count == 1);
        REQUIRE(outputs.outputs[0].output_frame_count == 1);
        return { result, outputs.outputs[0].output_frames[0] };
    }
};

std::string text(const ovx_string_t& value)
{
    return std::string(value.ptr ? value.ptr : "", value.length);
}

const ovrtx_map_output_description_t g_kCpu{ OVRTX_MAP_DEVICE_TYPE_CPU, 0 };

/** @brief The prim path ids a pick answer holds, nearest first. */
std::vector<ovx_primpath_t> pickedPaths(ovrtx_renderer_t* renderer, ovrtx_render_var_output_handle_t output)
{
    ovrtx_render_var_output_t mapped{};
    REQUIRE(api().map_render_var_output(renderer, output, &g_kCpu, { 0 }, &mapped).status == OVRTX_API_SUCCESS);
    uint32_t hitCount = UINT32_MAX;
    for (size_t index = 0; index < mapped.num_params; ++index)
    {
        if (text(mapped.params[index].name) == "hitCount")
        {
            hitCount = *static_cast<const uint32_t*>(mapped.params[index].dl.data);
        }
    }
    REQUIRE(hitCount != UINT32_MAX);
    REQUIRE(text(*mapped.tensors[0].name) == "primPath");
    const auto* ids = static_cast<const ovx_primpath_t*>(mapped.tensors[0].dl->data);
    std::vector<ovx_primpath_t> paths(ids, ids + hitCount);
    CHECK(api().unmap_render_var_output(renderer, mapped.map_handle, {}).status == OVRTX_API_SUCCESS);
    return paths;
}

/** @brief The id of a prim path in a renderer's path dictionary. */
ovx_primpath_t pathId(ovrtx_renderer_t* renderer, const std::string& path)
{
    path_dictionary_instance_t dictionary{};
    REQUIRE(api().get_path_dictionary(renderer, &dictionary).status == OVRTX_API_SUCCESS);
    const ovx_string_t value{ path.data(), path.size() };
    ovx_primpath_t id = OVX_INVALID_PRIMPATH;
    REQUIRE(dictionary.vtable->create_paths_from_strings(dictionary.context, &value, 1, &id).status == OVX_API_SUCCESS);
    return id;
}

/** @brief Whether @p error names the OVRTX entry point @p name, or the provider call of the same name it forwards to.
 */
bool namesEntryPoint(const std::string& error, const std::string& name)
{
    // The name must be a whole identifier, so ovrtx_step does not match ovrtx_step_with_stage. Every name the callers
    // pass starts with "ovrtx_".
    const auto names = [&](const std::string& candidate)
    {
        for (auto at = error.find(candidate); at != std::string::npos; at = error.find(candidate, at + 1))
        {
            const auto identifier = [&](size_t index)
            { return std::isalnum(static_cast<unsigned char>(error[index])) || error[index] == '_'; };
            const size_t end = at + candidate.size();
            if ((at == 0 || !identifier(at - 1)) && (end == error.size() || !identifier(end)))
            {
                return true;
            }
        }
        return false;
    };
    return names(name) || names("provider_" + name.substr(std::strlen("ovrtx_")));
}

} // namespace

TEST_SUITE("OpenGL renderer library")
{
    TEST_CASE("rejects invalid configuration and handles")
    {
        ovrtx_renderer_t* renderer = nullptr;
        CHECK(api().create_renderer(nullptr, &renderer).status == OVRTX_API_ERROR);
        CHECK(renderer == nullptr);
        const ovrtx_config_t unsupported{ nullptr, 1 };
        CHECK(api().create_renderer(&unsupported, &renderer).status == OVRTX_API_ERROR);
        CHECK(api().destroy_renderer(nullptr).status == OVRTX_API_ERROR);
        CHECK(namesEntryPoint(api().error(), "ovrtx_destroy_renderer"));
        const void* table = nullptr;
        CHECK(api().query_extension("unknown.extension", &table).status == OVRTX_API_ERROR);
        CHECK(table == nullptr);
    }

    TEST_CASE("every entry point it refuses fails with an error that names it")
    {
        Fixture fixture;
        auto* renderer = fixture.renderer;
        const ovx_string_t text{ "/Cube", 5 };
        const std::vector<std::pair<const char*, std::function<ovrtx_api_status_t()>>> calls{
            { "ovrtx_add_usd_reference_from_file",
              [&] { return api().add_usd_reference_from_file(renderer, text, text, nullptr).status; } },
            { "ovrtx_add_usd_reference_from_string",
              [&] { return api().add_usd_reference_from_string(renderer, text, text, nullptr).status; } },
            { "ovrtx_clone_usd", [&] { return api().clone_usd(renderer, text, &text, 1).status; } },
            { "ovrtx_create_attribute_binding",
              [&] { return api().create_attribute_binding(renderer, nullptr, nullptr).status; } },
            { "ovrtx_destroy_attribute_binding",
              [&] { return api().destroy_attribute_binding(renderer, ovrtx_attribute_binding_handle_t{ 1 }).status; } },
            { "ovrtx_map_attribute", [&] { return api().map_attribute(renderer, nullptr, {}, nullptr).status; } },
            { "ovrtx_unmap_attribute",
              [&] { return api().unmap_attribute(renderer, ovrtx_map_handle_t{ 1 }, {}).status; } },
            { "ovrtx_read_attribute", [&] { return api().read_attribute(renderer, nullptr, nullptr, nullptr).status; } },
            { "ovrtx_fetch_read_result",
              [&] { return api().fetch_read_result(renderer, ovrtx_read_handle_t{ 1 }, { 0 }, nullptr).status; } },
            { "ovrtx_release_read_result",
              [&] { return api().release_read_result(renderer, ovrtx_read_handle_t{ 1 }, {}).status; } },
            { "ovrtx_write_attribute", [&] { return api().write_attribute(renderer, nullptr, nullptr, {}).status; } },
            { "ovrtx_open_usd_from_file", [&] { return api().open_usd_from_file(renderer, text).status; } },
            { "ovrtx_open_usd_from_string", [&] { return api().open_usd_from_string(renderer, text).status; } },
            { "ovrtx_remove_usd", [&] { return api().remove_usd(renderer, ovrtx_usd_handle_t{ 1 }).status; } },
            { "ovrtx_reset_stage", [&] { return api().reset_stage(renderer).status; } },
            { "ovrtx_step", [&] { return api().step(renderer, {}, 0.0, nullptr).status; } },
            { "ovrtx_update_stage_from_usd_time", [&] { return api().update_stage_from_usd_time(renderer, 0.0).status; } },
            { "ovrtx_query_prims", [&] { return api().query_prims(renderer, nullptr, nullptr).status; } },
            { "ovrtx_fetch_query_results",
              [&] { return api().fetch_query_results(renderer, ovrtx_query_handle_t{ 1 }, { 0 }, nullptr).status; } },
            { "ovrtx_release_query_results",
              [&] { return api().release_query_results(renderer, ovrtx_query_handle_t{ 1 }).status; } },
            { "ovrtx_clear_history", [&] { return api().clear_history(renderer, {}, 0, nullptr, nullptr).status; } },
            { "ovrtx_start_profiling", [&] { return api().start_profiling(nullptr).status; } },
            { "ovrtx_get_performance_data_update",
              [&]
              {
                  ovrtx_performance_data_update_t update{};
                  return api().get_performance_data_update(&update).status;
              } },
            { "ovrtx_get_performance_data_update_as_json",
              [&]
              {
                  ovrtx_performance_data_update_t update{};
                  return api().get_performance_data_update_as_json(&update).status;
              } },
            { "ovrtx_release_performance_data_update",
              [&]
              {
                  ovrtx_performance_data_update_t update{};
                  return api().release_performance_data_update(&update).status;
              } },
        };
        for (const auto& [name, call] : calls)
        {
            const std::string entryPoint(name);
            CAPTURE(entryPoint);
            CHECK(call() == OVRTX_API_ERROR);
            CHECK(namesEntryPoint(api().error(), name));
        }
        for (const auto& status : { api().register_data_provider(nullptr, nullptr, nullptr),
                                    api().unregister_data_provider(ovrtx_data_provider_id_t{ 1 }),
                                    api().data_notify_changed(ovrtx_data_provider_id_t{ 1 }, nullptr, 0) })
        {
            CHECK(status == OVRTX_DATA_UNSUPPORTED);
        }
    }

    TEST_CASE("pickability, selection outline and reset calls succeed")
    {
        // OpenGL draws no selection outlines, but takes the calls as the provider core does.
        Fixture fixture;
        auto* renderer = fixture.renderer;
        const std::vector<std::pair<const char*, std::function<ovrtx_api_status_t()>>> calls{
            { "ovrtx_reset", [&] { return api().reset(renderer, 0.0).status; } },
            { "ovrtx_set_pickable", [&] { return api().set_pickable(renderer, nullptr, 0, nullptr).status; } },
            { "ovrtx_set_pickable_strings",
              [&] { return api().set_pickable_strings(renderer, nullptr, 0, nullptr).status; } },
            { "ovrtx_set_selection_group_styles",
              [&] { return api().set_selection_group_styles(renderer, nullptr, nullptr, 0).status; } },
            { "ovrtx_set_selection_outline_group",
              [&] { return api().set_selection_outline_group(renderer, nullptr, 0, nullptr).status; } },
            { "ovrtx_set_selection_outline_group_strings",
              [&] { return api().set_selection_outline_group_strings(renderer, nullptr, 0, nullptr).status; } },
        };
        for (const auto& [name, call] : calls)
        {
            const std::string entryPoint(name);
            CAPTURE(entryPoint);
            CHECK(call() == OVRTX_API_SUCCESS);
        }
        // The renderer still renders afterwards.
        const auto [result, frame] = fixture.render();
        CHECK(frame.render_var_count == 2);
        CHECK(api().destroy_results(renderer, result).status == OVRTX_API_SUCCESS);
    }

    TEST_CASE("telemetry opt-out, metric injection, and stopping profiling succeed")
    {
        // OpenGL sends no telemetry, reports no performance data, and never captures a profile: nothing here can fail.
        REQUIRE(api().start_profiling(nullptr).status == OVRTX_API_ERROR);
        const auto earlier = api().error();
        REQUIRE_FALSE(earlier.empty());
        api().library_telemetry_opt_out();
        CHECK(api().error() == earlier);
        api().add_performance_metric_value(OVRTX_PERFORMANCE_PREDEFINED_METRIC_UID_FPS, 60.0);
        CHECK(api().error() == earlier);
        api().add_performance_metric_value_with_thread_execution_id(OVRTX_PERFORMANCE_PREDEFINED_METRIC_UID_FPS, 60.0);
        CHECK(api().error() == earlier);
        api().add_performance_metric_value_with_custom_execution_id(OVRTX_PERFORMANCE_PREDEFINED_METRIC_UID_FPS, 60.0, 7);
        CHECK(api().error() == earlier);
        // No capture is ever active, and stopping without one succeeds.
        CHECK(api().stop_profiling().status == OVRTX_API_SUCCESS);
    }

    TEST_CASE("mappings outlive their result, and color and depth keep their RenderVar identity")
    {
        Fixture fixture;
        CHECK(api().attach_ovstage(fixture.renderer, fixture.stage).status == OVRTX_API_ERROR);
        const auto update = api().update_from_stage(fixture.renderer, 1);
        REQUIRE(update.status == OVRTX_API_SUCCESS);
        // A product listed twice renders once, as OVRTX folds a step's duplicate paths.
        const ovx_string_t paths[]{ { "/Product", 8 }, { "/Product", 8 } };
        ovrtx_step_result_handle_t result{};
        const auto step = api().step_with_stage(fixture.renderer, { paths, 2 }, 0.25, 1, &result);
        INFO(api().error());
        REQUIRE(step.status == OVRTX_API_SUCCESS);
        CHECK(step.op_index > update.op_index);
        ovrtx_op_wait_result_t waited{};
        CHECK(api().wait_op(fixture.renderer, step.op_index, { 0 }, &waited).status == OVRTX_API_SUCCESS);
        CHECK(waited.num_error_ops == 0);
        ovrtx_op_status_t status{};
        REQUIRE(api().query_op_status(fixture.renderer, step.op_index, &status).status == OVRTX_API_SUCCESS);
        CHECK(status.state == OVRTX_EVENT_COMPLETED);
        CHECK(api().release_op_status(fixture.renderer, &status).status == OVRTX_API_SUCCESS);
        ovrtx_render_product_set_outputs_t outputs{};
        REQUIRE(api().fetch_results(fixture.renderer, result, { 0 }, &outputs).status == OVRTX_API_SUCCESS);
        REQUIRE(outputs.output_count == 1);
        CHECK(outputs.simulation_end_time == doctest::Approx(0.25));
        auto& frame = outputs.outputs[0].output_frames[0];
        REQUIRE(frame.render_var_count == 2);
        CHECK(text(frame.output_render_vars[0].render_var_path) == "/AuthoredColor");
        const auto color = frame.output_render_vars[0].output_handle;
        const auto depth = frame.output_render_vars[1].output_handle;
        const ovrtx_map_output_description_t cuda{ OVRTX_MAP_DEVICE_TYPE_CUDA, 0 };
        ovrtx_render_var_output_t mapped{}, mappedDepth{}, secondMap{};
        CHECK(api().map_render_var_output(fixture.renderer, color, &cuda, { 0 }, &mapped).status == OVRTX_API_ERROR);
        REQUIRE(api().map_render_var_output(fixture.renderer, color, &g_kCpu, { 0 }, &mapped).status == OVRTX_API_SUCCESS);
        REQUIRE(api().map_render_var_output(fixture.renderer, color, &g_kCpu, { 0 }, &secondMap).status ==
                OVRTX_API_SUCCESS);
        REQUIRE(api().map_render_var_output(fixture.renderer, depth, &g_kCpu, { 0 }, &mappedDepth).status ==
                OVRTX_API_SUCCESS);
        REQUIRE(api().destroy_results(fixture.renderer, result).status == OVRTX_API_SUCCESS);
        CHECK(api().destroy_results(fixture.renderer, result).status == OVRTX_API_ERROR);
        ovrtx_render_var_output_t stale{};
        CHECK(api().map_render_var_output(fixture.renderer, color, &g_kCpu, { 0 }, &stale).status == OVRTX_API_ERROR);
        REQUIRE(mapped.num_tensors == 1);
        CHECK(mapped.tensors[0].dl->shape[0] == 48);
        CHECK(mapped.tensors[0].dl->shape[1] == 64);
        CHECK(mapped.tensors[0].dl->shape[2] == 4);
        CHECK(mapped.tensors[0].dl->dtype.code == kDLUInt);
        CHECK(mappedDepth.tensors[0].dl->dtype.code == kDLFloat);
        CHECK(mappedDepth.tensors[0].dl->shape[2] == 1);
        const auto* depthValues = static_cast<const float*>(mappedDepth.tensors[0].dl->data);
        CHECK(depthValues[24 * 64 + 32] == doctest::Approx(4.5).epsilon(0.01));
        const auto pixel = static_cast<const uint8_t*>(mapped.tensors[0].dl->data)[0];
        CHECK(api().unmap_render_var_output(fixture.renderer, mapped.map_handle, {}).status == OVRTX_API_SUCCESS);
        CHECK(static_cast<const uint8_t*>(secondMap.tensors[0].dl->data)[0] == pixel);
        CHECK(api().unmap_render_var_output(fixture.renderer, mapped.map_handle, {}).status == OVRTX_API_ERROR);
        CHECK(api().unmap_render_var_output(fixture.renderer, secondMap.map_handle, {}).status == OVRTX_API_SUCCESS);
        CHECK(api().unmap_render_var_output(fixture.renderer, mappedDepth.map_handle, {}).status == OVRTX_API_SUCCESS);
        CHECK(api().detach_ovstage(fixture.renderer).status == OVRTX_API_SUCCESS);
        CHECK(api().detach_ovstage(fixture.renderer).status == OVRTX_API_ERROR);
    }

    TEST_CASE("a mapped output keeps its pixels while later steps render, and released storage is reused")
    {
        Fixture fixture;
        const auto mapColor = [&](ovrtx_render_var_output_t* mapped)
        {
            const auto [result, frame] = fixture.render();
            REQUIRE(frame.render_var_count == 2);
            REQUIRE(api()
                        .map_render_var_output(
                            fixture.renderer, frame.output_render_vars[0].output_handle, &g_kCpu, { 0 }, mapped)
                        .status == OVRTX_API_SUCCESS);
            REQUIRE(api().destroy_results(fixture.renderer, result).status == OVRTX_API_SUCCESS);
            REQUIRE(mapped->num_tensors == 1);
            return static_cast<uint8_t*>(mapped->tensors[0].dl->data);
        };
        // The scene is static, so mark the held pixels: a render into reused storage would overwrite the mark.
        static constexpr uint8_t s_kMark = 0xA5;
        const auto byteCount = [](const ovrtx_render_var_output_t& mapped)
        {
            const auto* tensor = mapped.tensors[0].dl;
            REQUIRE((tensor->ndim == 3 && tensor->dtype.bits == 8));
            const auto* shape = tensor->shape;
            return static_cast<size_t>(shape[0] * shape[1] * shape[2]);
        };
        ovrtx_render_var_output_t first{}, second{}, third{}, afterAttach{};
        auto* firstPixels = mapColor(&first);
        const size_t bytes = byteCount(first);
        std::fill(firstPixels, firstPixels + bytes, s_kMark);
        const auto marked = [&](const uint8_t* pixels)
        { return std::all_of(pixels, pixels + bytes, [](uint8_t value) { return value == s_kMark; }); };
        const auto* secondPixels = mapColor(&second);
        CHECK(secondPixels != firstPixels);
        CHECK(marked(firstPixels));

        // Reattaching clears retained storage, but a held mapping keeps its own. The final reuse check below proves the
        // clear: without it, the first mapping's released buffer would come back instead of the reattached one.
        REQUIRE(api().detach_ovstage(fixture.renderer).status == OVRTX_API_SUCCESS);
        REQUIRE(api().attach_ovstage(fixture.renderer, fixture.stage).status == OVRTX_API_SUCCESS);
        const auto* attachedPixels = mapColor(&afterAttach);
        CHECK(attachedPixels != firstPixels);
        CHECK(marked(firstPixels));
        CHECK(api().unmap_render_var_output(fixture.renderer, afterAttach.map_handle, {}).status == OVRTX_API_SUCCESS);

        CHECK(api().unmap_render_var_output(fixture.renderer, first.map_handle, {}).status == OVRTX_API_SUCCESS);
        CHECK(api().unmap_render_var_output(fixture.renderer, second.map_handle, {}).status == OVRTX_API_SUCCESS);
        // Once released, a later step reuses retained storage rather than allocating again.
        const auto* thirdPixels = mapColor(&third);
        CHECK(thirdPixels == attachedPixels);
        CHECK(api().unmap_render_var_output(fixture.renderer, third.map_handle, {}).status == OVRTX_API_SUCCESS);
    }

    TEST_CASE("a renderer serves calls from any thread, and keeps its GL work on its own")
    {
        Fixture fixture;
        // Created on this thread, rendered and detached from others, and destroyed here again.
        for (int round = 0; round < 2; ++round)
        {
            std::thread other(
                [&]
                {
                    const auto [result, frame] = fixture.render();
                    CHECK(frame.render_var_count == 2);
                    CHECK(api().destroy_results(fixture.renderer, result).status == OVRTX_API_SUCCESS);
                });
            other.join();
        }
        std::thread detacher([&] { CHECK(api().detach_ovstage(fixture.renderer).status == OVRTX_API_SUCCESS); });
        detacher.join();
        CHECK(api().attach_ovstage(fixture.renderer, fixture.stage).status == OVRTX_API_SUCCESS);
    }

    TEST_CASE("answers a pick at the product's next render with path-dictionary ids")
    {
        Fixture fixture("</AuthoredColor>");
        const ovrtx_pick_query_desc_t outside{ { "/Product", 8 }, 0.5f, 0.5f, 1.5f, 0.6f, 0 };
        CHECK(api().enqueue_pick_query(fixture.renderer, &outside).status == OVRTX_API_ERROR);
        // The last query of a product wins: this one misses, the next one hits the cube in the middle.
        const ovrtx_pick_query_desc_t corner{ { "/Product", 8 }, 0.0f, 0.0f, 0.01f, 0.01f, 0 };
        REQUIRE(api().enqueue_pick_query(fixture.renderer, &corner).status == OVRTX_API_SUCCESS);
        const ovrtx_pick_query_desc_t center{ { "/Product", 8 }, 0.49f, 0.49f, 0.51f, 0.51f, 0 };
        REQUIRE(api().enqueue_pick_query(fixture.renderer, &center).status == OVRTX_API_SUCCESS);
        const auto [result, frame] = fixture.render();
        REQUIRE(frame.render_var_count == 2);
        const auto& pick = frame.output_render_vars[1];
        CHECK(text(pick.render_var_path) == OVRTX_RENDER_VAR_PICK_HIT);
        ovrtx_render_var_output_t mapped{};
        REQUIRE(api().map_render_var_output(fixture.renderer, pick.output_handle, &g_kCpu, { 0 }, &mapped).status ==
                OVRTX_API_SUCCESS);
        const auto param = [&](const char* name) -> uint32_t
        {
            for (size_t index = 0; index < mapped.num_params; ++index)
            {
                if (text(mapped.params[index].name) == name)
                {
                    return *static_cast<const uint32_t*>(mapped.params[index].dl.data);
                }
            }
            FAIL("missing pick param " << name);
            return 0;
        };
        CHECK(param("magic") == OVRTX_PICK_HIT_MAGIC);
        CHECK(param("version") == OVRTX_PICK_HIT_VERSION);
        REQUIRE(param("hitCount") == 1);
        REQUIRE(mapped.num_tensors == 5);
        CHECK(text(*mapped.tensors[0].name) == "primPath");
        const auto hit = *static_cast<const ovx_primpath_t*>(mapped.tensors[0].dl->data);
        path_dictionary_instance_t dictionary{};
        REQUIRE(api().get_path_dictionary(fixture.renderer, &dictionary).status == OVRTX_API_SUCCESS);
        const ovx_string_t cube{ "/Cube", 5 };
        ovx_primpath_t expected = OVX_INVALID_PRIMPATH;
        REQUIRE(dictionary.vtable->create_paths_from_strings(dictionary.context, &cube, 1, &expected).status ==
                OVX_API_SUCCESS);
        CHECK(hit == expected);
        CHECK(api().unmap_render_var_output(fixture.renderer, mapped.map_handle, {}).status == OVRTX_API_SUCCESS);
        CHECK(api().destroy_results(fixture.renderer, result).status == OVRTX_API_SUCCESS);

        // An answered pick is not answered again.
        const auto [next, nextFrame] = fixture.render();
        CHECK(nextFrame.render_var_count == 1);
        CHECK(api().destroy_results(fixture.renderer, next).status == OVRTX_API_SUCCESS);
    }

    TEST_CASE("settings apply through the settings extension")
    {
        Fixture fixture("</AuthoredColor>");
        const auto* settings = api().extension<isaacsim_lite_gl_settings_v1>(ISAACSIM_RENDERING_LITE_GL_SETTINGS_V1);
        REQUIRE(settings);
        CHECK(settings->version == 1);
        REQUIRE(settings->set_ambient_occlusion(fixture.renderer, 0, 60.0f, 0.5f, 2.0f, 0.25f).status ==
                OVRTX_API_SUCCESS);
        int enabled = -1;
        float radius = 0, bias = 0, intensity = 0, strength = 0;
        REQUIRE(settings->get_ambient_occlusion(fixture.renderer, &enabled, &radius, &bias, &intensity, &strength).status ==
                OVRTX_API_SUCCESS);
        CHECK(enabled == 0);
        CHECK(radius == 60.0f);
        CHECK(bias == 0.5f);
        CHECK(intensity == 2.0f);
        CHECK(strength == 0.25f);
        CHECK(settings->set_grid_overlay(fixture.renderer, 1).status == OVRTX_API_SUCCESS);
        CHECK(settings->set_grid_overlay(nullptr, 1).status == OVRTX_API_ERROR);
    }

    TEST_CASE("identifies its backend, and offers DMA-BUF output only on Linux")
    {
        const auto* identity = api().extension<ovr_provider_identity_v1>(OVR_EXTENSION_PROVIDER_V1);
        REQUIRE(identity);
        CHECK(identity->version == 1);
        CHECK(std::string(identity->backend) == "opengl");
        // The rendering manager presents through the renderer's table, or the host pixels of a provider without one.
        CHECK_FALSE(api().extension<void>(ISAACSIM_RENDERING_DMA_BUF_OUTPUT_V1));
        CHECK_FALSE(api().extension<void>(OVR_EXTENSION_VULKAN_OUTPUT_V1));
#if defined(__linux__)
        CHECK(api().extension<ovr_dma_buf_output_extension_v1>(OVR_EXTENSION_DMA_BUF_OUTPUT_V1));
        CHECK(api().extension<ovr_dma_buf_output_extension_v2>(OVR_EXTENSION_DMA_BUF_OUTPUT_V2));
#else
        CHECK_FALSE(api().extension<void>(OVR_EXTENSION_DMA_BUF_OUTPUT_V1));
        CHECK_FALSE(api().extension<void>(OVR_EXTENSION_DMA_BUF_OUTPUT_V2));
        // Frames keep their host pixels.
        Fixture fixture("</AuthoredColor>");
        const auto [result, frame] = fixture.render();
        ovrtx_render_var_output_t mapped{};
        REQUIRE(api()
                    .map_render_var_output(
                        fixture.renderer, frame.output_render_vars[0].output_handle, &g_kCpu, { 0 }, &mapped)
                    .status == OVRTX_API_SUCCESS);
        CHECK(mapped.tensors[0].dl->data != nullptr);
        CHECK(api().unmap_render_var_output(fixture.renderer, mapped.map_handle, {}).status == OVRTX_API_SUCCESS);
        CHECK(api().destroy_results(fixture.renderer, result).status == OVRTX_API_SUCCESS);
#endif
    }

#if defined(__linux__)
    TEST_CASE("leases exported images that outlive the result and the renderer")
    {
        const auto* output = api().extension<ovr_dma_buf_output_extension_v2>(OVR_EXTENSION_DMA_BUF_OUTPUT_V2);
        REQUIRE(output);
        CHECK(output->version == 2);
        Fixture fixture("</AuthoredColor>");

        // Exported with host pixels: both mappings agree.
        REQUIRE(output->set_enabled(fixture.renderer, 1).status == OVRTX_API_SUCCESS);
        auto [result, frame] = fixture.render();
        const auto handle = frame.output_render_vars[0].output_handle;
        ovrtx_render_var_output_t mapped{};
        REQUIRE(api().map_render_var_output(fixture.renderer, handle, &g_kCpu, { 0 }, &mapped).status ==
                OVRTX_API_SUCCESS);
        const auto* pixels = static_cast<const uint8_t*>(mapped.tensors[0].dl->data);
        const std::vector<uint8_t> host(pixels, pixels + 64 * 48 * 4);
        CHECK(api().unmap_render_var_output(fixture.renderer, mapped.map_handle, {}).status == OVRTX_API_SUCCESS);
        // A failed acquisition leaves no stale field.
        ovr_dma_buf_output_v1 stale{};
        std::memset(&stale, 0xFF, sizeof(stale));
        stale.fd = 123;
        CHECK(output->acquire(fixture.renderer, ovrtx_render_var_output_handle_t{ ~handle.raw_id }, { 0 }, &stale).status !=
              OVRTX_API_SUCCESS);
        CHECK(stale.lease == nullptr);
        CHECK(stale.fd == -1);
        CHECK(stale.width == 0);
        CHECK(stale.height == 0);
        CHECK(stale.row_pitch_bytes == 0);
        CHECK(stale.drm_format == 0);
        CHECK(stale.modifier == 0);
        CHECK(stale.allocation_bytes == 0);
        CHECK(std::all_of(
            std::begin(stale.device_uuid), std::end(stale.device_uuid), [](uint8_t byte) { return byte == 0; }));
        ovr_dma_buf_output_v1 image{};
        if (output->acquire(fixture.renderer, handle, { 0 }, &image).status != OVRTX_API_SUCCESS)
        {
            // Hosts without DMA-BUF export, such as Mesa's software device, render host pixels instead; nothing was
            // leased.
            MESSAGE("DMA-BUF export is unavailable: " << api().error());
            CHECK(image.lease == nullptr);
            CHECK(image.fd == -1);
            CHECK(api().destroy_results(fixture.renderer, result).status == OVRTX_API_SUCCESS);
            return;
        }
        CHECK(image.fd >= 0);
        CHECK(image.width == 64);
        CHECK(image.height == 48);
        CHECK(image.drm_format == ISAACSIM_DMA_BUF_OUTPUT_DRM_FORMAT);
        CHECK(image.row_pitch_bytes >= 64 * 4);
        CHECK(image.allocation_bytes >= uint64_t{ image.row_pitch_bytes } * 48);
        CHECK(api().destroy_results(fixture.renderer, result).status == OVRTX_API_SUCCESS);
        std::vector<uint8_t> copied(host.size());
        CHECK(output->copy_to_host(image.lease, copied.data(), copied.size() - 1).status == OVRTX_API_ERROR);
        REQUIRE(output->copy_to_host(image.lease, copied.data(), copied.size()).status == OVRTX_API_SUCCESS);
        CHECK(copied == host);

        // Leased before production completes: the lease reads the image once waited for. Host pixels may stay
        // mappable.
        std::tie(result, frame) = fixture.render();
        const auto deferredHandle = frame.output_render_vars[0].output_handle;
        ovr_dma_buf_output_v1 deferred{};
        REQUIRE(output->acquire_deferred(fixture.renderer, deferredHandle, &deferred).status == OVRTX_API_SUCCESS);
        CHECK(output->wait(deferred.lease, { 0 }).status == OVRTX_API_SUCCESS);
        if (api().map_render_var_output(fixture.renderer, deferredHandle, &g_kCpu, { 0 }, &mapped).status ==
            OVRTX_API_SUCCESS)
        {
            const auto* exported = static_cast<const uint8_t*>(mapped.tensors[0].dl->data);
            CHECK(std::vector<uint8_t>(exported, exported + host.size()) == host);
            CHECK(api().unmap_render_var_output(fixture.renderer, mapped.map_handle, {}).status == OVRTX_API_SUCCESS);
        }
        CHECK(api().destroy_results(fixture.renderer, result).status == OVRTX_API_SUCCESS);
        // Leases outlive the renderer and still read back packed pixels, whatever the image's layout; an abandoned
        // allocation is released as usual.
        REQUIRE(api().detach_ovstage(fixture.renderer).status == OVRTX_API_SUCCESS);
        CHECK(api().destroy_renderer(std::exchange(fixture.renderer, nullptr)).status == OVRTX_API_SUCCESS);
        std::fill(copied.begin(), copied.end(), uint8_t{ 0 });
        REQUIRE(output->copy_to_host(deferred.lease, copied.data(), copied.size()).status == OVRTX_API_SUCCESS);
        CHECK(copied == host);
        CHECK(output->abandon(deferred.lease).status == OVRTX_API_SUCCESS);
        output->release(deferred.lease);
        output->release(image.lease);
        output->release(nullptr);
    }
#endif

    TEST_CASE("answers the picks of several products in one step, misses included")
    {
        Fixture fixture("</AuthoredColor>");
        // The main camera looks at the cube; the side camera, three units over, sees nothing at its center.
        const ovrtx_pick_query_desc_t product{ { "/Product", 8 }, 0.49f, 0.49f, 0.51f, 0.51f, 0 };
        const ovrtx_pick_query_desc_t side{ { "/Side", 5 }, 0.49f, 0.49f, 0.51f, 0.51f, 0 };
        REQUIRE(api().enqueue_pick_query(fixture.renderer, &product).status == OVRTX_API_SUCCESS);
        REQUIRE(api().enqueue_pick_query(fixture.renderer, &side).status == OVRTX_API_SUCCESS);
        const ovx_string_t paths[]{ { "/Side", 5 }, { "/Product", 8 } };
        ovrtx_step_result_handle_t result{};
        REQUIRE(api().step_with_stage(fixture.renderer, { paths, 2 }, 0.0, 1, &result).status == OVRTX_API_SUCCESS);
        ovrtx_render_product_set_outputs_t outputs{};
        REQUIRE(api().fetch_results(fixture.renderer, result, { 0 }, &outputs).status == OVRTX_API_SUCCESS);
        REQUIRE(outputs.output_count == 2);
        std::map<std::string, std::vector<ovx_primpath_t>> answers;
        for (size_t index = 0; index < outputs.output_count; ++index)
        {
            const auto& frame = outputs.outputs[index].output_frames[0];
            for (size_t variable = 0; variable < frame.render_var_count; ++variable)
            {
                if (text(frame.output_render_vars[variable].render_var_path) == OVRTX_RENDER_VAR_PICK_HIT)
                {
                    answers[text(outputs.outputs[index].render_product_path)] =
                        pickedPaths(fixture.renderer, frame.output_render_vars[variable].output_handle);
                }
            }
        }
        REQUIRE(answers.size() == 2);
        CHECK(answers["/Product"] == std::vector<ovx_primpath_t>{ pathId(fixture.renderer, "/Cube") });
        CHECK(answers["/Side"].empty());
        CHECK(api().destroy_results(fixture.renderer, result).status == OVRTX_API_SUCCESS);
    }

    TEST_CASE("a stage takes one renderer at a time, and another once the first detaches")
    {
        Fixture fixture("</AuthoredColor>");
        ovrtx_renderer_t* created = nullptr;
        const ovrtx_config_t configuration{};
        REQUIRE(api().create_renderer(&configuration, &created).status == OVRTX_API_SUCCESS);
        const std::unique_ptr<ovrtx_renderer_t, DetachAndDestroy> owned(created);
        ovrtx_renderer_t* const other = owned.get();
        const auto renders = [](ovrtx_renderer_t* renderer)
        {
            const ovx_string_t product{ "/Product", 8 };
            ovrtx_step_result_handle_t result{};
            ovrtx_render_product_set_outputs_t outputs{};
            const bool rendered =
                api().step_with_stage(renderer, { &product, 1 }, 0.0, 1, &result).status == OVRTX_API_SUCCESS &&
                api().fetch_results(renderer, result, { 0 }, &outputs).status == OVRTX_API_SUCCESS &&
                outputs.output_count == 1 && outputs.outputs[0].output_frame_count == 1 &&
                outputs.outputs[0].output_frames[0].render_var_count == 1;
            return api().destroy_results(renderer, result).status == OVRTX_API_SUCCESS && rendered;
        };

        // The refusal leaves the attached renderer rendering, and the refused one attached to nothing.
        CHECK(api().attach_ovstage(other, fixture.stage).status == OVRTX_API_ERROR);
        CHECK(api().error().find("stage is already attached to another ovrtx renderer") != std::string::npos);
        CHECK(renders(fixture.renderer));
        CHECK(api().detach_ovstage(other).status == OVRTX_API_ERROR);

        REQUIRE(api().detach_ovstage(fixture.renderer).status == OVRTX_API_SUCCESS);
        REQUIRE(api().attach_ovstage(other, fixture.stage).status == OVRTX_API_SUCCESS);
        CHECK(renders(other));
        CHECK(api().attach_ovstage(fixture.renderer, fixture.stage).status == OVRTX_API_ERROR);
        CHECK(api().error().find("stage is already attached to another ovrtx renderer") != std::string::npos);

        CHECK(api().detach_ovstage(other).status == OVRTX_API_SUCCESS);
        REQUIRE(api().attach_ovstage(fixture.renderer, fixture.stage).status == OVRTX_API_SUCCESS);
        CHECK(renders(fixture.renderer));
    }

    TEST_CASE("two renderers render their own stages of one scene at the same time from their own threads")
    {
        // A stage takes one renderer of the library at a time, so each renderer gets its own stage of the same scene.
        Fixture fixture("</AuthoredColor>, </Depth>");
        Fixture other("</AuthoredColor>, </Depth>");
        std::atomic<int> failures{ 0 };
        std::atomic<int> ready{ 0 };
        const auto renderMany = [&](ovrtx_renderer_t* renderer)
        {
            // Both threads start rendering together, so their frames overlap.
            ++ready;
            while (ready < 2)
            {
                std::this_thread::yield();
            }
            const ovx_string_t product{ "/Product", 8 };
            for (int frame = 0; frame < 8; ++frame)
            {
                ovrtx_step_result_handle_t result{};
                ovrtx_render_product_set_outputs_t outputs{};
                if (api().step_with_stage(renderer, { &product, 1 }, 0.0, 1, &result).status != OVRTX_API_SUCCESS ||
                    api().fetch_results(renderer, result, { 0 }, &outputs).status != OVRTX_API_SUCCESS ||
                    outputs.output_count != 1 || outputs.outputs[0].output_frames[0].render_var_count != 2 ||
                    api().destroy_results(renderer, result).status != OVRTX_API_SUCCESS)
                {
                    ++failures;
                }
            }
        };
        std::thread first(renderMany, fixture.renderer);
        std::thread second(renderMany, other.renderer);
        first.join();
        second.join();
        CHECK(failures == 0);
    }

    TEST_CASE("updates and steps render ordinals at and before zero, and refuse the ordinals the stage has not sealed")
    {
        // OVStage orders writes by signed ordinals, so a stage can hold data at zero and below.
        Fixture fixture("</AuthoredColor>, </Depth>", -1);
        const ovx_string_t product{ "/Product", 8 };
        for (const ovstage_ordinal_t ordinal : { ovstage_ordinal_t{ -1 }, ovstage_ordinal_t{ 0 } })
        {
            CAPTURE(ordinal);
            fixture.seal(ordinal);
            CHECK(api().update_from_stage(fixture.renderer, ordinal).status == OVRTX_API_SUCCESS);
            ovrtx_step_result_handle_t result{};
            const auto step = api().step_with_stage(fixture.renderer, { &product, 1 }, 0.0, ordinal, &result);
            INFO(api().error());
            REQUIRE(step.status == OVRTX_API_SUCCESS);
            ovrtx_render_product_set_outputs_t outputs{};
            REQUIRE(api().fetch_results(fixture.renderer, result, { 0 }, &outputs).status == OVRTX_API_SUCCESS);
            REQUIRE(outputs.output_count == 1);
            CHECK(outputs.outputs[0].output_frame_count == 1);
            CHECK(api().destroy_results(fixture.renderer, result).status == OVRTX_API_SUCCESS);
        }
        ovrtx_step_result_handle_t uncommitted{ 12345 };
        CHECK(api().step_with_stage(fixture.renderer, { &product, 1 }, 0.0, 1, &uncommitted).status == OVRTX_API_ERROR);
        CHECK(api().error().find("exceeds the attached stage's write floor") != std::string::npos);
        CHECK(uncommitted == OVRTX_INVALID_STEP_RESULT_HANDLE);
    }

    TEST_CASE("a renderer without a stage rejects updates and steps")
    {
        ovrtx_renderer_t* renderer = nullptr;
        const ovrtx_config_t configuration{};
        REQUIRE(api().create_renderer(&configuration, &renderer).status == OVRTX_API_SUCCESS);
        const ovx_string_t product{ "/Product", 8 };
        ovrtx_step_result_handle_t result{};
        CHECK(api().update_from_stage(renderer, 1).status == OVRTX_API_ERROR);
        CHECK(api().error().find("no stage is attached") != std::string::npos);
        CHECK(api().step_with_stage(renderer, { &product, 1 }, 0.0, 1, &result).status == OVRTX_API_ERROR);
        CHECK(api().error().find("not attached to an ovstage") != std::string::npos);
        CHECK(result == OVRTX_INVALID_STEP_RESULT_HANDLE);
        CHECK(api().destroy_renderer(renderer).status == OVRTX_API_SUCCESS);
    }

    TEST_CASE("the system counts its references, and renderers need none")
    {
        // api() took one reference. Another user of the library takes and releases its own.
        const ovrtx_config_t empty{};
        REQUIRE(api().initialize(&empty).status == OVRTX_API_SUCCESS);
        REQUIRE(api().shutdown().status == OVRTX_API_SUCCESS);
        {
            // A live renderer keeps rendering after the last reference is released.
            Fixture live("</AuthoredColor>");
            REQUIRE(api().shutdown().status == OVRTX_API_SUCCESS);
            CHECK(api().shutdown().status == OVRTX_API_ERROR);
            CHECK(api().error().find("not initialized") != std::string::npos);
            const auto [result, frame] = live.render();
            CHECK(frame.render_var_count == 1);
            CHECK(api().destroy_results(live.renderer, result).status == OVRTX_API_SUCCESS);
        }
        {
            // Creating a renderer needs no reference.
            Fixture fresh("</AuthoredColor>");
            const auto [result, frame] = fresh.render();
            CHECK(frame.render_var_count == 1);
            CHECK(api().destroy_results(fresh.renderer, result).status == OVRTX_API_SUCCESS);
        }
        REQUIRE(api().initialize(&empty).status == OVRTX_API_SUCCESS);
    }

    TEST_CASE("an attached renderer refuses to be destroyed and keeps serving another thread that calls it")
    {
        Fixture fixture("</AuthoredColor>");
        // OVRTX lets a renderer be destroyed while attached; the shared provider core refuses it, and the refusal
        // leaves the renderer whole. Check it first with no other caller, so that a renderer destroyed by mistake is
        // never used again, not even by the fixture.
        const auto destroyed = api().destroy_renderer(fixture.renderer).status;
        if (destroyed == OVRTX_API_SUCCESS)
        {
            fixture.renderer = nullptr;
        }
        REQUIRE(destroyed == OVRTX_API_ERROR);
        CHECK(api().error().find("detach") != std::string::npos);

        std::atomic<bool> calling{ false };
        std::atomic<bool> stop{ false };
        std::atomic<int> succeeded{ 0 };
        std::atomic<int> failed{ 0 };
        std::thread caller(
            [&]
            {
                while (!stop)
                {
                    if (api().update_from_stage(fixture.renderer, 1).status == OVRTX_API_SUCCESS)
                    {
                        ++succeeded;
                    }
                    else
                    {
                        ++failed;
                    }
                    calling = true;
                }
            });
        while (!calling)
        {
            std::this_thread::yield();
        }
        // Refused again while the other thread calls it, the renderer keeps serving that thread.
        const bool refused = api().destroy_renderer(fixture.renderer).status == OVRTX_API_ERROR;
        if (!refused)
        {
            // The renderer is gone. The other thread may already have called it; stop it and call it no more.
            stop = true;
            caller.join();
            fixture.renderer = nullptr;
            FAIL("destroying an attached renderer succeeded while another thread called it");
        }
        const int succeededBeforeRefusal = succeeded;
        while (succeeded <= succeededBeforeRefusal && failed == 0)
        {
            std::this_thread::yield();
        }
        stop = true;
        caller.join();
        CHECK(failed == 0);
        CHECK(api().update_from_stage(fixture.renderer, 1).status == OVRTX_API_SUCCESS);
        // A detached renderer can be destroyed. Like an OVRTX handle, a destroyed one must not be used again.
        REQUIRE(api().detach_ovstage(fixture.renderer).status == OVRTX_API_SUCCESS);
        CHECK(api().destroy_renderer(std::exchange(fixture.renderer, nullptr)).status == OVRTX_API_SUCCESS);
    }

#if defined(__linux__)
    TEST_CASE("export-only frames always have an exported image or host pixels")
    {
        // Hosts that export take the first branch; others, such as Mesa's software device, the second.
        const auto* output = api().extension<ovr_dma_buf_output_extension_v2>(OVR_EXTENSION_DMA_BUF_OUTPUT_V2);
        REQUIRE(output);
        Fixture fixture("</AuthoredColor>");
        REQUIRE(output->set_enabled(fixture.renderer, 1).status == OVRTX_API_SUCCESS);
        for (int frame = 0; frame < 3; ++frame)
        {
            CAPTURE(frame);
            const auto [result, rendered] = fixture.render();
            const auto handle = rendered.output_render_vars[0].output_handle;
            ovr_dma_buf_output_v1 image{};
            if (output->acquire(fixture.renderer, handle, { 0 }, &image).status == OVRTX_API_SUCCESS)
            {
                output->release(image.lease);
            }
            else
            {
                // Not exported, the first time or after: the frame still has host pixels.
                ovrtx_render_var_output_t mapped{};
                REQUIRE(api().map_render_var_output(fixture.renderer, handle, &g_kCpu, { 0 }, &mapped).status ==
                        OVRTX_API_SUCCESS);
                CHECK(mapped.tensors[0].dl->data != nullptr);
                CHECK(api().unmap_render_var_output(fixture.renderer, mapped.map_handle, {}).status == OVRTX_API_SUCCESS);
            }
            CHECK(api().destroy_results(fixture.renderer, result).status == OVRTX_API_SUCCESS);
        }
    }
#endif
}
