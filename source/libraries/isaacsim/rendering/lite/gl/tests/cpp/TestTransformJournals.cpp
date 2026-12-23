// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/frames/Frame.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/common/ovstage/TransformJournal.hpp>
#include <isaacsim/common/system/SharedLibrary.hpp>
#include <isaacsim/rendering/lite/gl/GlConfig.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>
#include <ovr/extensions.h>
#include <ovrtx/ovrtx.h>
#include <ovstage/ovstage.h>
#include <ovstage/ovstage_population.h>
#include <ovx/path_dictionary/path_dictionary.h>
#include <provider/backend_interface.h>
#include <provider/scene/transform_state.h>
#include <provider/source/stage_api.h>
#include <provider/stage/context.h> // IWYU pragma: keep, the complete be_ctx.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <stdlib.h> // setenv() and unsetenv() are POSIX, and _putenv_s() is Windows; neither is in <cstdlib>.
#include <string>
#include <utility>
#include <vector>

namespace
{

/** @brief Set an environment variable for the lifetime of the scope, then restore its previous value. */
class ScopedEnvironment
{
public:
    ScopedEnvironment(const char* name, const char* value) : m_name(name)
    {
        const char* previous = std::getenv(name);
        m_previous = previous ? previous : "";
        _set(value);
    }
    ~ScopedEnvironment()
    {
        _set(m_previous.c_str());
    }
    ScopedEnvironment(const ScopedEnvironment&) = delete;
    ScopedEnvironment& operator=(const ScopedEnvironment&) = delete;

private:
    void _set(const char* value)
    {
#if defined(_WIN32)
        _putenv_s(m_name.c_str(), value);
#else
        if (*value)
        {
            setenv(m_name.c_str(), value, 1);
        }
        else
        {
            unsetenv(m_name.c_str());
        }
#endif
    }

    std::string m_name;
    std::string m_previous;
};

/** @brief OpenGL LdrColor image read back to the host. */
struct Frame
{
    /** @brief Pixel width. */
    uint32_t width = 0;
    /** @brief Pixel height. */
    uint32_t height = 0;
    /** @brief RGBA8 bytes. */
    std::vector<std::byte> rgba;

    const std::byte* data() const
    {
        return rgba.data();
    }

    size_t size() const
    {
        return rgba.size();
    }
};

constexpr const char* g_kSceneSuffix = R"usda(
def DistantLight "SceneLight"
{
    float inputs:intensity = 3000
}

def Camera "Camera"
{
    float2 clippingRange = (0.1, 1000)
    float focalLength = 18.147562
    float horizontalAperture = 20.955
    matrix4d xformOp:transform = ((1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0), (0, 0, 10, 1))
    uniform token[] xformOpOrder = ["xformOp:transform"]
}

def RenderVar "Color"
{
    uniform token dataType = "color4f"
    string sourceName = "LdrColor"
}

def RenderProduct "Product"
{
    rel camera = </Camera>
    rel orderedVars = [</Color>]
    int2 resolution = (128, 128)
}
)usda";

// Two native instances of a prototype with a nested cube.
constexpr const char* g_kTwoInstanceScene = R"usda(
def Xform "Prototype" (
    instanceable = true
)
{
    def Xform "Nested"
    {
        def Cube "Cube"
        {
            color3f[] primvars:displayColor = [(1, 1, 1)]
            double size = 1
        }
    }
}

def Xform "Left" (
    instanceable = true
    prepend references = </Prototype>
)
{
    double3 xformOp:translate = (-2, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}

def Xform "Right" (
    instanceable = true
    prepend references = </Prototype>
)
{
    double3 xformOp:translate = (2, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
)usda";

class Stage final
{
public:
    /**
     * @brief Populate @p text at @p populationOrdinal and seal the stage through the earlier of that ordinal and 1.
     * @details A negative population ordinal leaves the timeline unsealed for further baseline writes before seal().
     */
    explicit Stage(const std::string& text, ovstage_ordinal_t populationOrdinal = 1)
    {
        // Register the bundled schemas before any raw population builds OVStage's schema registry.
        m_stageId = isaacsim::usd::ovstage::createStage();
        m_stage = static_cast<ovstage_instance_t*>(isaacsim::usd::ovstage::getStagePtr(m_stageId));
        if (!m_stage)
        {
            throw std::runtime_error("Unable to create OVStage test instance");
        }
        const ovx_string_t source{ text.c_str(), text.size() };
        const ovx_string_t stageMetadata[]{ { "metersPerUnit", 13 }, { "upAxis", 6 } };
        ovstage_population_desc_t populationDescription{};
        populationDescription.domains = OVSTAGE_POPULATION_DOMAIN_RENDERING;
        populationDescription.stage_metadata_paths = stageMetadata;
        populationDescription.stage_metadata_path_count = 2;
        const ovstage_population_enqueue_result_t population = ovstage_population_open_usd_from_string_with_desc(
            m_stage, source, populationOrdinal, 0.0, &populationDescription, 1);
        if (population.status != OVSTAGE_OK ||
            ovstage_population_wait_op(m_stage, population.op_index, OVSTAGE_TIMEOUT_INFINITE, nullptr) != OVSTAGE_OK)
        {
            isaacsim::usd::ovstage::closeStage(m_stageId);
            m_stage = nullptr;
            throw std::runtime_error("Unable to populate OVStage test instance");
        }

        ovstage_write_floor_desc_t floorDescription{};
        floorDescription.ordinal = std::min<ovstage_ordinal_t>(populationOrdinal, 1);
        floorDescription.scope = OVSTAGE_SCOPE_ALL;
        const ovstage_enqueue_result_t floor = ovstage_advance_write_floor(m_stage, &floorDescription);
        if (floor.status != OVSTAGE_OK ||
            ovstage_wait_op(m_stage, floor.op_index, OVSTAGE_TIMEOUT_INFINITE, nullptr) != OVSTAGE_OK)
        {
            isaacsim::usd::ovstage::closeStage(m_stageId);
            m_stage = nullptr;
            throw std::runtime_error("Unable to seal populated OVStage test instance");
        }
        (void)ovstage_release_op(m_stage, floor.op_index);

        auto world = isaacsim::usd::ovstage::WorldState::create(m_stageId);
        if (!world)
        {
            isaacsim::usd::ovstage::closeStage(m_stageId);
            m_stage = nullptr;
            throw std::runtime_error("Unable to access the OVStage test instance's world state");
        }
        m_world = std::move(world.getValue());
    }

    ~Stage()
    {
        // The world state borrows the stage, so it goes first.
        m_world.reset();
        if (m_stageId >= 0)
        {
            isaacsim::usd::ovstage::closeStage(m_stageId);
        }
    }

    Stage(const Stage&) = delete;
    Stage& operator=(const Stage&) = delete;

    ovstage_instance_t* get() const
    {
        return m_stage;
    }

    /** @brief Seal every write through @p ordinal. */
    void seal(ovstage_ordinal_t ordinal)
    {
        ovstage_write_floor_desc_t floorDescription{};
        floorDescription.ordinal = ordinal;
        floorDescription.scope = OVSTAGE_SCOPE_ALL;
        if (!_complete(ovstage_advance_write_floor(m_stage, &floorDescription)))
        {
            throw std::runtime_error("Unable to seal the OVStage test instance");
        }
    }

    int64_t getStageId() const
    {
        return m_stageId;
    }

    /** @brief The stage's attribute values, for writes that the helpers here do not cover. */
    isaacsim::usd::ovstage::WorldState& getWorld()
    {
        return *m_world;
    }

    /** @brief The stage's attribute values, for reads. */
    const isaacsim::usd::ovstage::WorldState& getWorld() const
    {
        return *m_world;
    }

    /** @brief The ordinal through which every write is sealed. */
    uint64_t getWriteFloor() const
    {
        return m_world->getWriteFloor().getValue();
    }

    void setTranslation(const std::string& path,
                        const char* attributeName,
                        double x,
                        double y,
                        double z,
                        ovstage_ordinal_t ordinal,
                        bool seal = true)
    {
        setTranslation(_getPath(path), attributeName, x, y, z, ordinal, seal);
    }

    void setTranslation(ovx_primpath_t path,
                        const char* attributeName,
                        double x,
                        double y,
                        double z,
                        ovstage_ordinal_t ordinal,
                        bool seal = true)
    {
        std::array<double, 16> matrix{ 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, x, y, z, 1 };
        int64_t shape = 1;
        DLTensor tensor{};
        tensor.data = matrix.data();
        tensor.device = DLDevice{ kDLCPU, 0 };
        tensor.ndim = 1;
        tensor.dtype = DLDataType{ kDLFloat, 64, 16 };
        tensor.shape = &shape;
        ovstage_write_data_t data{};
        data.tensors = &tensor;
        data.tensor_count = 1;
        data.semantic = OVSTAGE_SEMANTIC_MATRIX;
        _writeAttribute(path, attributeName, ordinal, data, seal);
    }

    /** @brief Write @p tensor as @p path's @p attributeName at @p ordinal through OVStage, without sealing it. */
    void writeNatively(const std::string& path, const char* attributeName, const DLTensor& tensor, ovstage_ordinal_t ordinal)
    {
        ovstage_write_data_t data{};
        data.tensors = &tensor;
        data.tensor_count = 1;
        _writeAttribute(_getPath(path), attributeName, ordinal, data, false);
    }

    /** @brief Write @p path's primvars:displayColor as one color, in the layout population gives it. */
    void setDisplayColor(
        const std::string& path, float red, float green, float blue, ovstage_ordinal_t ordinal, bool seal = true)
    {
        std::array<float, 3> color{ red, green, blue };
        int64_t shape = 1;
        DLTensor tensor{};
        tensor.data = color.data();
        tensor.device = DLDevice{ kDLCPU, 0 };
        tensor.ndim = 1;
        tensor.dtype = DLDataType{ kDLFloat, 32, 3 };
        tensor.shape = &shape;
        ovstage_write_data_t data{};
        data.tensors = &tensor;
        data.tensor_count = 1;
        data.semantic = OVSTAGE_SEMANTIC_NONE;
        data.is_array = true;
        _writeAttribute(_getPath(path), "primvars:displayColor", ordinal, data, seal);
    }

    /**
     * @brief Write @p path's world translation as physics publishes a body pose: as its @c omni:xform, with
     * @c omni:resetXformStack written with the first pose.
     * @details OVStage derives @c omni:fabric:worldMatrix from these inputs, so the prim's descendants follow it. Once
     * the reset is written, every later @c omni:xform of @p path is a world transform. The stage writes the reset only
     * the first time this helper poses @p path and does not see resets written by other means: after a reset of
     * false written another way, later poses of @p path are read as local transforms.
     */
    void setPhysicsPose(const std::string& path, double x, double y, double z, ovstage_ordinal_t ordinal, bool seal = true)
    {
        if (m_resetPaths.insert(path).second)
        {
            setResetXformStack(path, true, ordinal, false);
        }
        setTranslation(path, "omni:xform", x, y, z, ordinal, seal);
    }

    /**
     * @brief Write @p path's @c omni:resetXformStack at @p ordinal.
     * @details Writes through OVStage directly because @c WorldState::write refuses instance proxy paths.
     */
    void setResetXformStack(const std::string& path, bool reset, ovstage_ordinal_t ordinal, bool seal = true)
    {
        uint8_t value = reset ? 1 : 0;
        int64_t shape = 1;
        DLTensor tensor{};
        tensor.data = &value;
        tensor.device = DLDevice{ kDLCPU, 0 };
        tensor.ndim = 1;
        tensor.dtype = DLDataType{ kDLBool, 8, 1 };
        tensor.shape = &shape;
        ovstage_write_data_t data{};
        data.tensors = &tensor;
        data.tensor_count = 1;
        _writeAttribute(_getPath(path), "omni:resetXformStack", ordinal, data, seal);
    }

    void setTransformJournal(const std::string& driverPath,
                             double x,
                             double y,
                             double z,
                             ovstage_ordinal_t base,
                             ovstage_ordinal_t ordinal,
                             bool publishPose = false)
    {
        // A producer publishes the driver's pose with its journal; without publishPose only the journal is written.
        if (publishPose)
        {
            setPhysicsPose(driverPath, x, y, z, ordinal, false);
        }
        setTransformJournal({ { driverPath, { x, y, z } } }, base, ordinal);
    }

    /**
     * @brief Write a transform journal at @p ordinal that lists each driver path with its world translation, and seal
     * it unless @p seal is false.
     */
    void setTransformJournal(const std::vector<std::pair<std::string, std::array<double, 3>>>& drivers,
                             ovstage_ordinal_t base,
                             ovstage_ordinal_t ordinal,
                             bool seal = true)
    {
        using isaacsim::common::ovstage::g_kTransformJournalAttribute;
        using isaacsim::common::ovstage::g_kTransformJournalPrimPath;
        using isaacsim::common::ovstage::TransformJournalEntry;
        using isaacsim::common::ovstage::TransformJournalHeader;
        TransformJournalHeader header{};
        header.generation = 1;
        header.baseOrdinal = base;
        header.ordinal = ordinal;
        header.entryCount = drivers.size();
        std::vector<uint8_t> payload(sizeof(header) + drivers.size() * sizeof(TransformJournalEntry));
        std::memcpy(payload.data(), &header, sizeof(header));
        for (size_t index = 0; index < drivers.size(); ++index)
        {
            const auto& [path, translation] = drivers[index];
            TransformJournalEntry entry{};
            entry.primPath = _getPath(path).raw_id;
            const std::array<double, 16> matrix{
                1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, translation[0], translation[1], translation[2], 1
            };
            std::copy(matrix.begin(), matrix.end(), entry.worldMatrix);
            std::memcpy(payload.data() + sizeof(header) + index * sizeof(entry), &entry, sizeof(entry));
        }

        int64_t shape[2] = { 1, static_cast<int64_t>(payload.size()) };
        DLTensor tensor{};
        tensor.data = payload.data();
        tensor.device = DLDevice{ kDLCPU, 0 };
        tensor.ndim = 2;
        tensor.dtype = DLDataType{ kDLUInt, 8, 1 };
        tensor.shape = shape;
        ovstage_write_data_t data{};
        data.tensors = &tensor;
        data.tensor_count = 1;
        data.semantic = OVSTAGE_SEMANTIC_NONE;
        data.is_array = true;
        _writeAttribute(_getPath(g_kTransformJournalPrimPath), g_kTransformJournalAttribute, ordinal, data, seal);
    }

    ovx_primpath_t getPrototypeChildPath(const std::string& instanceRoot, const char* childName)
    {
        path_dictionary_instance_t* dictionary = ovstage_get_path_dictionary(m_stage);
        if (!dictionary || !dictionary->vtable)
        {
            throw std::runtime_error("Unable to get the OVStage path dictionary");
        }

        const ovx_primpath_t instancePath = _getPath(instanceRoot);
        ovx_primpath_t prototypePath = OVX_INVALID_PRIMPATH;
        if (ovstage_instancing_get_prototype_root(m_stage, instancePath, &prototypePath) != OVSTAGE_OK ||
            prototypePath == OVX_INVALID_PRIMPATH)
        {
            throw std::runtime_error("Unable to resolve the OVStage prototype root");
        }

        std::vector<ovx_token_t> tokenBuffer(16);
        ovx_token_t* prototypeTokens = nullptr;
        size_t prototypeTokenCount = 0;
        size_t processedPathCount = 0;
        if (dictionary->vtable
                    ->get_tokens_from_paths(dictionary->context, &prototypePath, 1, tokenBuffer.data(), tokenBuffer.size(),
                                            &prototypeTokens, &prototypeTokenCount, &processedPathCount)
                    .status != OVX_API_SUCCESS ||
            processedPathCount != 1 || !prototypeTokens || prototypeTokenCount == 0)
        {
            throw std::runtime_error("Unable to resolve the OVStage prototype path tokens");
        }

        const ovx_string_t childString{ childName, std::strlen(childName) };
        ovx_token_t childToken = OVX_INVALID_TOKEN;
        if (dictionary->vtable->create_tokens_from_strings(dictionary->context, &childString, 1, &childToken).status !=
                OVX_API_SUCCESS ||
            childToken == OVX_INVALID_TOKEN)
        {
            throw std::runtime_error("Unable to create an OVStage prototype child token");
        }

        std::vector<ovx_token_t> childPathTokens(prototypeTokens, prototypeTokens + prototypeTokenCount);
        childPathTokens.push_back(childToken);
        const size_t childPathTokenCount = childPathTokens.size();
        ovx_primpath_t childPath = OVX_INVALID_PRIMPATH;
        if (dictionary->vtable
                    ->create_paths_from_tokens(
                        dictionary->context, childPathTokens.data(), &childPathTokenCount, 1, &childPath)
                    .status != OVX_API_SUCCESS ||
            childPath == OVX_INVALID_PRIMPATH)
        {
            throw std::runtime_error("Unable to create the OVStage prototype child path");
        }
        return childPath;
    }

private:
    ovx_primpath_t _getPath(const std::string& path)
    {
        path_dictionary_instance_t* dictionary = ovstage_get_path_dictionary(m_stage);
        if (!dictionary || !dictionary->vtable)
        {
            throw std::runtime_error("Unable to get the OVStage path dictionary");
        }
        const ovx_string_t pathString{ path.c_str(), path.size() };
        ovx_primpath_t result = OVX_INVALID_PRIMPATH;
        if (dictionary->vtable->create_paths_from_strings(dictionary->context, &pathString, 1, &result).status !=
                OVX_API_SUCCESS ||
            result == OVX_INVALID_PRIMPATH)
        {
            throw std::runtime_error("Unable to create an OVStage path");
        }
        return result;
    }

    void _writeAttribute(ovx_primpath_t path,
                         const char* attributeName,
                         ovstage_ordinal_t ordinal,
                         const ovstage_write_data_t& data,
                         bool seal = true)
    {
        path_dictionary_instance_t* dictionary = ovstage_get_path_dictionary(m_stage);
        if (!dictionary)
        {
            throw std::runtime_error("Unable to get the OVStage path dictionary");
        }
        ovx_primpath_list_t pathList = OVX_INVALID_PRIMPATH_LIST;
        if (path_dictionary_create_path_list_from_paths(dictionary, &path, 1, &pathList).status != OVX_API_SUCCESS ||
            pathList == OVX_INVALID_PRIMPATH_LIST)
        {
            throw std::runtime_error("Unable to create an OVStage path list");
        }

        ovstage_query_handle_t query = OVSTAGE_INVALID_QUERY_HANDLE;
        if (ovstage_query_from_path_list(m_stage, pathList, &query) != OVSTAGE_OK || query == OVSTAGE_INVALID_QUERY_HANDLE)
        {
            path_dictionary_release_path_list_reference(dictionary, pathList);
            throw std::runtime_error("Unable to create an OVStage path query");
        }

        ovx_token_or_string_t attribute{};
        attribute.token = OVX_INVALID_TOKEN;
        attribute.string = ovx_string_t{ attributeName, std::strlen(attributeName) };
        const bool wrote =
            _complete(ovstage_write_attribute(m_stage, query, attribute, ordinal, data, OVSTAGE_PRIM_MODE_UPSERT));
        const bool releasedQuery = _complete(ovstage_release_query(m_stage, query));
        const bool releasedPaths =
            path_dictionary_release_path_list_reference(dictionary, pathList).status == OVX_API_SUCCESS;
        if (!wrote || !releasedQuery || !releasedPaths)
        {
            throw std::runtime_error("Unable to write an OVStage test attribute");
        }

        if (!seal)
        {
            return;
        }
        ovstage_write_floor_desc_t floorDescription{};
        floorDescription.ordinal = ordinal;
        floorDescription.scope = OVSTAGE_SCOPE_ALL;
        if (!_complete(ovstage_advance_write_floor(m_stage, &floorDescription)))
        {
            throw std::runtime_error("Unable to seal an OVStage test attribute");
        }
    }

    bool _complete(ovstage_enqueue_result_t operation)
    {
        if (operation.status != OVSTAGE_OK || operation.op_index == OVSTAGE_INVALID_OP_ID)
        {
            return false;
        }
        ovstage_op_wait_result_t wait{};
        const bool waited = ovstage_wait_op(m_stage, operation.op_index, OVSTAGE_TIMEOUT_INFINITE, &wait) == OVSTAGE_OK &&
                            wait.error_op_id_count == 0;
        const bool released = ovstage_release_op(m_stage, operation.op_index) == OVSTAGE_OK;
        return waited && released;
    }

    ovstage_instance_t* m_stage{ nullptr };
    int64_t m_stageId = -1;
    std::unique_ptr<isaacsim::usd::ovstage::WorldState> m_world;
    std::set<std::string> m_resetPaths;
};

/**
 * @brief The renderer library the fixture drives: OpenGL, or the provider library that
 * @c ISAACSIM_TEST_RENDERER_LIBRARY names.
 * @details tests-isaacsim-rendering-lite-gl-lite-vk-instance-placement runs the instance placement cases against
 * Vulkan's provider this way, so both libraries are held to the same placement.
 */
isaacsim::common::system::SharedLibrary openRendererLibrary()
{
    if (const char* path = std::getenv("ISAACSIM_TEST_RENDERER_LIBRARY"); path && *path)
    {
        isaacsim::common::system::LoadOptions options;
        options.scope = isaacsim::common::system::SymbolScope::eGlobal;
        return isaacsim::common::system::SharedLibrary::open(path, options);
    }
    return isaacsim::rendering::lite::gl::GlConfig().openLibrary();
}

/**
 * @brief The OpenGL renderer library, attached to a stage, rendering its latest sealed state through the OVRTX C ABI.
 * @details Frames are read back to the host and not published into the stage.
 */
class OpenGLFrames final
{
public:
    explicit OpenGLFrames(const Stage& stage)
        : m_library(openRendererLibrary()),
          m_world(isaacsim::usd::ovstage::WorldState::create(stage.getStageId()).getValue())
    {
        if (!m_library.isLoaded())
        {
            throw std::runtime_error("Unable to load the OpenGL renderer library: " + m_library.getError());
        }
        // Renderer libraries stay loaded for the rest of the process, as the renderer participant keeps them.
        m_library.keepLoaded();
#define ISAACSIM_TEST_LOAD(name) m_##name = m_library.getFunction<decltype(&::ovrtx_##name)>("ovrtx_" #name);
        ISAACSIM_TEST_LOAD(create_renderer)
        ISAACSIM_TEST_LOAD(destroy_renderer)
        ISAACSIM_TEST_LOAD(attach_ovstage)
        ISAACSIM_TEST_LOAD(detach_ovstage)
        ISAACSIM_TEST_LOAD(step_with_stage)
        ISAACSIM_TEST_LOAD(fetch_results)
        ISAACSIM_TEST_LOAD(destroy_results)
        ISAACSIM_TEST_LOAD(map_render_var_output)
        ISAACSIM_TEST_LOAD(unmap_render_var_output)
        ISAACSIM_TEST_LOAD(get_last_error)
        ISAACSIM_TEST_LOAD(query_extension)
        ISAACSIM_TEST_LOAD(update_from_stage)
#undef ISAACSIM_TEST_LOAD
        // Renderers need no library reference, and taking one here would outlive this fixture in the shared process.
        const ovrtx_config_t empty{};
        _check(m_create_renderer(&empty, &m_renderer).status, "renderer creation");
        _check(m_attach_ovstage(m_renderer, stage.get()).status, "stage attachment");
    }

    ~OpenGLFrames()
    {
        if (m_renderer)
        {
            m_detach_ovstage(m_renderer);
            m_destroy_renderer(m_renderer);
        }
    }

    OpenGLFrames(const OpenGLFrames&) = delete;
    OpenGLFrames& operator=(const OpenGLFrames&) = delete;

    /**
     * @brief Render the product's LdrColor as of the stage's write floor after the standard stage update there, as the
     * renderer participant does every frame.
     */
    Frame renderUpdated(const std::string& product)
    {
        _check(m_update_from_stage(m_renderer, m_world->getWriteFloor().getValue()).status, "stage update");
        return render(product);
    }

    /** @brief Declare the stage notification contract (ovrtx.raster.stage_notifications.v1) the renderer relies on. */
    void declareNotifications(uint32_t contract)
    {
        const void* table = nullptr;
        _check(m_query_extension(OVR_EXTENSION_STAGE_NOTIFICATIONS_V1, &table).status, "extension query");
        _check(static_cast<const ovr_stage_notifications_v1*>(table)->declare(m_renderer, contract).status,
               "stage notification declaration");
    }

    /** @brief Render the product's LdrColor as of the stage's write floor. */
    Frame render(const std::string& product)
    {
        const uint64_t ordinal = m_world->getWriteFloor().getValue();
        const ovx_string_t path{ product.data(), product.size() };
        ovrtx_step_result_handle_t result{};
        _check(m_step_with_stage(m_renderer, { &path, 1 }, 0.0, ordinal, &result).status, "render");
        ovrtx_render_product_set_outputs_t outputs{};
        const auto fetched = m_fetch_results(m_renderer, result, s_kResultTimeout, &outputs).status;
        Frame frame;
        try
        {
            _check(fetched, "result fetch");
            if (outputs.output_count != 1 || outputs.outputs[0].output_frame_count != 1)
            {
                throw std::runtime_error("Expected one OpenGL frame");
            }
            const auto& rendered = outputs.outputs[0].output_frames[0];
            for (size_t index = 0; index < rendered.render_var_count; ++index)
            {
                const auto& variable = rendered.output_render_vars[index];
                if (std::string(variable.source_name.ptr, variable.source_name.length) != "LdrColor")
                {
                    continue;
                }
                const ovrtx_map_output_description_t cpu{ OVRTX_MAP_DEVICE_TYPE_CPU, 0 };
                ovrtx_render_var_output_t mapped{};
                const auto mapping =
                    m_map_render_var_output(m_renderer, variable.output_handle, &cpu, s_kResultTimeout, &mapped);
                _check(mapping.status, "output mapping");
                const DLTensor& tensor = *mapped.tensors[0].dl;
                frame.height = static_cast<uint32_t>(tensor.shape[0]);
                frame.width = static_cast<uint32_t>(tensor.shape[1]);
                const auto* bytes = static_cast<const std::byte*>(tensor.data);
                frame.rgba.assign(bytes, bytes + size_t{ frame.width } * frame.height * 4);
                m_unmap_render_var_output(m_renderer, mapped.map_handle, {});
            }
        }
        catch (...)
        {
            m_destroy_results(m_renderer, result);
            throw;
        }
        m_destroy_results(m_renderer, result);
        if (frame.width == 0)
        {
            throw std::runtime_error("Expected an OpenGL LdrColor output");
        }
        return frame;
    }

private:
    /** @brief How long to wait for a frame: OpenGL renders synchronously, and other renderer libraries may not. */
    static constexpr ovrtx_timeout_t s_kResultTimeout{ 60'000'000'000 };

    void _check(ovrtx_api_status_t status, const std::string& operation) const
    {
        if (status != OVRTX_API_SUCCESS)
        {
            const auto error = m_get_last_error();
            throw std::runtime_error("OpenGL " + operation + " failed: " + std::string(error.ptr, error.length));
        }
    }

    isaacsim::common::system::SharedLibrary m_library;
    std::unique_ptr<isaacsim::usd::ovstage::WorldState> m_world;
    ovrtx_renderer_t* m_renderer = nullptr;
    // NOLINTBEGIN(readability-identifier-naming)
    decltype(&::ovrtx_create_renderer) m_create_renderer = nullptr;
    decltype(&::ovrtx_destroy_renderer) m_destroy_renderer = nullptr;
    decltype(&::ovrtx_attach_ovstage) m_attach_ovstage = nullptr;
    decltype(&::ovrtx_detach_ovstage) m_detach_ovstage = nullptr;
    decltype(&::ovrtx_step_with_stage) m_step_with_stage = nullptr;
    decltype(&::ovrtx_fetch_results) m_fetch_results = nullptr;
    decltype(&::ovrtx_destroy_results) m_destroy_results = nullptr;
    decltype(&::ovrtx_map_render_var_output) m_map_render_var_output = nullptr;
    decltype(&::ovrtx_unmap_render_var_output) m_unmap_render_var_output = nullptr;
    decltype(&::ovrtx_get_last_error) m_get_last_error = nullptr;
    decltype(&::ovrtx_query_extension) m_query_extension = nullptr;
    decltype(&::ovrtx_update_from_stage) m_update_from_stage = nullptr;
    // NOLINTEND(readability-identifier-naming)
};

/** @brief Renders /Product on each call and keeps the latest frame, as a hidden viewport would. */
class ProductRenderer final
{
public:
    explicit ProductRenderer(const Stage& stage) : m_frames(stage)
    {
    }

    const Frame& render()
    {
        m_frame = m_frames.render("/Product");
        return m_frame;
    }

    /** @brief Render after the standard stage update; see OpenGLFrames::renderUpdated(). */
    const Frame& renderUpdated()
    {
        m_frame = m_frames.renderUpdated("/Product");
        return m_frame;
    }

    /** @brief See OpenGLFrames::declareNotifications(). */
    void declareNotifications(uint32_t contract)
    {
        m_frames.declareNotifications(contract);
    }

private:
    OpenGLFrames m_frames;
    Frame m_frame;
};

/**
 * @brief A stage and its twin, populated from the same text, that take every edit at the same ordinals.
 * @details OVRTX attaches a stage to at most one renderer of a library, so a running renderer attaches to main() while
 * renderFresh() renders with a new renderer attached to the identically edited twin. Edits resolve paths through the
 * stage they write, since each stage has its own path dictionary.
 */
class TwinStage final
{
public:
    explicit TwinStage(const std::string& text) : m_main(text), m_twin(text)
    {
    }

    /** @brief The stage that the running renderer attaches to. */
    const Stage& main() const
    {
        return m_main;
    }

    /** @brief The identically edited stage that renderFresh() and reference renderers attach to. */
    const Stage& twin() const
    {
        return m_twin;
    }

    /** @brief Call @p apply with the main stage, then with the twin. */
    template <typename Edit>
    void edit(const Edit& apply)
    {
        apply(m_main);
        apply(m_twin);
    }

    /** @brief The main stage's write floor, which edits base their ordinals on. */
    uint64_t getWriteFloor() const
    {
        return m_main.getWriteFloor();
    }

    /** @brief Advance both stages' write floors to @p ordinal through their world states. */
    void advanceWriteFloor(uint64_t ordinal)
    {
        edit([&](Stage& stage) { REQUIRE(stage.getWorld().advanceWriteFloor(ordinal)); });
    }

    /**
     * @brief Make the main stage's world state write the stage input record at each of its seals, as a simulation
     * stage's does.
     */
    void recordStageInputs()
    {
        m_main.getWorld().recordStageInputs();
    }

    /**
     * @brief Seal both stages through @p ordinal, which only their world states and the foreign writes recorded with
     * recordForeignWrites() wrote, as a simulation seals.
     */
    void seal(uint64_t ordinal)
    {
        edit(
            [&](Stage& stage) {
                REQUIRE(
                    stage.getWorld().advanceWriteFloor(ordinal, isaacsim::usd::ovstage::SealedWrites::eWorldStateOnly));
            });
    }

    /** @brief Record a write outside the world states at @p ordinal on both stages, as a simulation records an output.
     */
    void recordForeignWrites(uint64_t ordinal, bool withoutRangeHistory, isaacsim::common::ovstage::ForeignWriteKind kind)
    {
        edit([&](Stage& stage) { stage.getWorld().recordForeignWrites(ordinal, withoutRangeHistory, kind); });
    }

    /** @brief Stage::setTranslation() on both stages. */
    void setTranslation(const std::string& path,
                        const char* attributeName,
                        double x,
                        double y,
                        double z,
                        ovstage_ordinal_t ordinal,
                        bool seal = true)
    {
        edit([&](Stage& stage) { stage.setTranslation(path, attributeName, x, y, z, ordinal, seal); });
    }

    /** @brief Stage::setPhysicsPose() on both stages. */
    void setPhysicsPose(const std::string& path, double x, double y, double z, ovstage_ordinal_t ordinal, bool seal = true)
    {
        edit([&](Stage& stage) { stage.setPhysicsPose(path, x, y, z, ordinal, seal); });
    }

    /** @brief Stage::setResetXformStack() on both stages. */
    void setResetXformStack(const std::string& path, bool reset, ovstage_ordinal_t ordinal, bool seal = true)
    {
        edit([&](Stage& stage) { stage.setResetXformStack(path, reset, ordinal, seal); });
    }

    /** @brief Translate the child @p childName of the prototype that @p instanceRoot instances, on both stages. */
    void setPrototypeChildTranslation(const std::string& instanceRoot,
                                      const char* childName,
                                      const char* attributeName,
                                      double x,
                                      double y,
                                      double z,
                                      ovstage_ordinal_t ordinal)
    {
        edit(
            [&](Stage& stage) {
                stage.setTranslation(
                    stage.getPrototypeChildPath(instanceRoot, childName), attributeName, x, y, z, ordinal);
            });
    }

    /** @brief Stage::setTransformJournal() on both stages. */
    void setTransformJournal(const std::string& driverPath,
                             double x,
                             double y,
                             double z,
                             ovstage_ordinal_t base,
                             ovstage_ordinal_t ordinal,
                             bool publishPose = false)
    {
        edit([&](Stage& stage) { stage.setTransformJournal(driverPath, x, y, z, base, ordinal, publishPose); });
    }

    /** @brief Stage::setTransformJournal() with several drivers, on both stages. */
    void setTransformJournal(const std::vector<std::pair<std::string, std::array<double, 3>>>& drivers,
                             ovstage_ordinal_t base,
                             ovstage_ordinal_t ordinal,
                             bool seal = true)
    {
        edit([&](Stage& stage) { stage.setTransformJournal(drivers, base, ordinal, seal); });
    }

    /** @brief Set the world translation of @p path through the public pose setter, on both stages. */
    void setWorldPose(const std::string& path, double x, double y, double z)
    {
        edit(
            [&](Stage& stage)
            {
                isaacsim::usd::ovstage::setXformWorldPoses(
                    stage.getStageId(), { path },
                    isaacsim::common::array::Array(std::vector<std::vector<double>>{ { x, y, z } }), std::nullopt);
            });
    }

    /** @brief Render /Product with a new renderer attached to the twin, which must be sealed as far as the main stage.
     */
    Frame renderFresh() const
    {
        REQUIRE(m_twin.getWriteFloor() == m_main.getWriteFloor());
        return ProductRenderer(m_twin).render();
    }

private:
    Stage m_main;
    Stage m_twin;
};

// A body whose visual is a native instance, and a separate cube.
constexpr const char* g_kJournalBodyScene = R"usda(
def Xform "Prototype" (
    instanceable = true
)
{
    def Cube "Cube"
    {
        color3f[] primvars:displayColor = [(1, 1, 1)]
        double size = 1
    }
}

def Xform "Body"
{
    double3 xformOp:translate = (-2, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]

    def Xform "Visual" (
        instanceable = true
        prepend references = </Prototype>
    )
    {
    }
}

def Xform "Other"
{
    double3 xformOp:translate = (0, 2.5, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]

    def Cube "Cube"
    {
        color3f[] primvars:displayColor = [(1, 0, 0)]
        double size = 1
    }
}
)usda";

// Two bodies, one inside the other, whose visuals instance a prototype that a static instance shares, and a plain body.
constexpr const char* g_kJournalBodiesScene = R"usda(
def Xform "Prototype" (
    instanceable = true
)
{
    def Cube "Cube"
    {
        color3f[] primvars:displayColor = [(1, 1, 1)]
        double size = 0.8
    }
}

def Xform "Outer"
{
    double3 xformOp:translate = (-3, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]

    def Xform "Visual" (
        instanceable = true
        prepend references = </Prototype>
    )
    {
    }

    def Xform "Inner"
    {
        double3 xformOp:translate = (0, 2, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]

        def Xform "Visual" (
            instanceable = true
            prepend references = </Prototype>
        )
        {
        }
    }
}

def Xform "Static" (
    instanceable = true
    prepend references = </Prototype>
)
{
    double3 xformOp:translate = (0, -2.5, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}

def Cube "Plain"
{
    color3f[] primvars:displayColor = [(0, 1, 0)]
    double size = 0.6
    double3 xformOp:translate = (3, 2.5, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
)usda";

// Without native instances: a body whose cube and nested body move with it, and a root kinematic body that keeps its
// stack, as physics publishes them.
constexpr const char* g_kJournalNestedScene = R"usda(
def Xform "Outer"
{
    double3 xformOp:translate = (-3, 0, 0)
    uniform token[] xformOpOrder = ["!resetXformStack!", "xformOp:translate"]

    def Cube "Cube"
    {
        color3f[] primvars:displayColor = [(1, 1, 1)]
        double size = 0.8
    }

    def Xform "Inner"
    {
        double3 xformOp:translate = (0, 2, 0)
        uniform token[] xformOpOrder = ["!resetXformStack!", "xformOp:translate"]

        def Cube "Cube"
        {
            color3f[] primvars:displayColor = [(0, 0, 1)]
            double size = 0.6
        }
    }
}

def Cube "Kinematic"
{
    color3f[] primvars:displayColor = [(0, 1, 0)]
    double size = 0.6
    double3 xformOp:translate = (3, 2.5, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
)usda";

// Without native instances: two cube bodies whose stacks reset as physics bodies' do, and a cube in an unmoved prim.
constexpr const char* g_kJournalCubesScene = R"usda(
def Cube "Left"
{
    color3f[] primvars:displayColor = [(1, 1, 1)]
    double size = 0.8
    double3 xformOp:translate = (-2, 0, 0)
    uniform token[] xformOpOrder = ["!resetXformStack!", "xformOp:translate"]
}

def Cube "Right"
{
    color3f[] primvars:displayColor = [(0, 0, 1)]
    double size = 0.8
    double3 xformOp:translate = (2, 0, 0)
    uniform token[] xformOpOrder = ["!resetXformStack!", "xformOp:translate"]
}

def Xform "Other"
{
    double3 xformOp:translate = (0, 2.5, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]

    def Cube "Cube"
    {
        color3f[] primvars:displayColor = [(1, 0, 0)]
        double size = 1
    }
}
)usda";

// A body that is itself a cube, without native instances, whose stack resets as a physics body's does.
constexpr const char* g_kJournalPlainScene = R"usda(
def Cube "Body"
{
    color3f[] primvars:displayColor = [(1, 1, 1)]
    double size = 1
    double3 xformOp:translate = (-2, 0, 0)
    uniform token[] xformOpOrder = ["!resetXformStack!", "xformOp:translate"]
}
)usda";

/**
 * @brief Frames of a simulation over a TwinStage, as the renderer participant renders them after a physics participant
 * that publishes /Body: the main stage records its stage inputs, every write is a world state write or a recorded
 * foreign write, and each frame seals through a world state and renders after the standard stage update.
 */
class JournalWindows final
{
public:
    using ForeignWriteKind = isaacsim::common::ovstage::ForeignWriteKind;

    /** @brief Record the main stage's inputs from now on, and read it completely. */
    JournalWindows(TwinStage& stage, ProductRenderer& renderer) : m_stage(stage), m_renderer(renderer)
    {
        m_stage.recordStageInputs();
        m_renderer.renderUpdated();
    }

    /** @brief One physics publication at @p ordinal: /Body's stack-resetting local pose and the journal listing it. */
    void publish(double x, uint64_t ordinal)
    {
        publish({ { "/Body", { x, 0.0, 0.0 } } }, ordinal);
    }

    /**
     * @brief One physics publication at @p ordinal: each body's world pose as its local transform, with
     * omni:resetXformStack on the first publication of each body but the @p kinematic ones, and the journal listing
     * them. It continues the previous publication's journal when it lists the same bodies; otherwise, such as the
     * first one, it is recorded as a write that may change structure, as the physics participant reports it.
     */
    void publish(const std::vector<std::pair<std::string, std::array<double, 3>>>& bodies,
                 uint64_t ordinal,
                 const std::set<std::string>& kinematic = {})
    {
        std::set<std::string> published;
        for (const auto& [path, translation] : bodies)
        {
            published.insert(path);
            if (kinematic.count(path))
            {
                m_stage.setTranslation(
                    path, "omni:xform", translation[0], translation[1], translation[2], ordinal, false);
            }
            else
            {
                m_stage.setPhysicsPose(path, translation[0], translation[1], translation[2], ordinal, false);
            }
        }
        _journal(bodies, std::move(published), ordinal);
    }

    /**
     * @brief One physics publication at @p ordinal that writes each body's world pose as its world matrix
     * (omni:fabric:worldMatrix) and leaves its local transform as it was, as a continued transform journal may, and
     * the journal listing the bodies.
     * @pre publish() posed the same bodies before, so their stacks reset.
     */
    void publishWorlds(const std::vector<std::pair<std::string, std::array<double, 3>>>& bodies, uint64_t ordinal)
    {
        std::set<std::string> published;
        for (const auto& [path, translation] : bodies)
        {
            published.insert(path);
            m_stage.setTranslation(
                path, "omni:fabric:worldMatrix", translation[0], translation[1], translation[2], ordinal, false);
        }
        _journal(bodies, std::move(published), ordinal);
    }

    /** @brief Resize /Other/Cube at @p ordinal through the world states, an edit that no journal lists. */
    void resizeOther(uint64_t ordinal)
    {
        m_stage.edit(
            [&](Stage& each)
            {
                REQUIRE(each.getWorld().write(
                    std::string("/Other/Cube"), "size",
                    isaacsim::common::interfaces::Values(isaacsim::common::array::Array(std::vector<double>{ 2.0 })),
                    ordinal));
            });
        _wrote(ordinal);
    }

    /**
     * @brief Resize /Other/Cube at @p ordinal outside the world states, recorded as a continued transform journal
     * although it is none: a stage input record that certifies what no journal lists.
     */
    void resizeOtherUnreported(uint64_t ordinal)
    {
        m_stage.edit(
            [&](Stage& each)
            {
                const double size = 2.0;
                int64_t shape = 1;
                DLTensor tensor{};
                tensor.data = const_cast<double*>(&size);
                tensor.device = DLDevice{ kDLCPU, 0 };
                tensor.ndim = 1;
                tensor.dtype = DLDataType{ kDLFloat, 64, 1 };
                tensor.shape = &shape;
                each.writeNatively("/Other/Cube", "size", tensor, ordinal);
            });
        m_stage.recordForeignWrites(ordinal, false, ForeignWriteKind::eContinuedTransformJournal);
        _wrote(ordinal);
    }

    /**
     * @brief Move /Other/Cube to @p x at @p ordinal outside the world states, recorded as a continued transform
     * journal although it is none, so a certified journal step leaves the cube where it was.
     */
    void moveOtherUnreported(uint64_t ordinal, double x = 1.0)
    {
        m_stage.setTranslation("/Other/Cube", "omni:xform", x, 0.0, 0.0, ordinal, false);
        m_stage.recordForeignWrites(ordinal, false, ForeignWriteKind::eContinuedTransformJournal);
        _wrote(ordinal);
    }

    /**
     * @brief Color @p path (@p red, @p green, 0) at @p ordinal, a value write outside the world states that the main
     * stage records. The mirror folds the edit in place when @p path already authors primvars:displayColor.
     */
    void recolor(const std::string& path, uint64_t ordinal, float red, float green)
    {
        m_stage.edit([&](Stage& each) { each.setDisplayColor(path, red, green, 0.0f, ordinal, false); });
        m_stage.recordForeignWrites(ordinal, false, ForeignWriteKind::eExistingValues);
        _wrote(ordinal);
    }

    /**
     * @brief Seal the renderer's own output after the previous frame, let @p writes write from the ordinal after it,
     * seal them, and render after the standard update.
     */
    template <typename Writes>
    Frame render(const Writes& writes)
    {
        const uint64_t previous = m_stage.getWriteFloor();
        m_stage.seal(previous + 1);
        m_last = previous + 1;
        writes(previous + 2);
        m_stage.seal(m_last);
        return m_renderer.renderUpdated();
    }

private:
    void _journal(const std::vector<std::pair<std::string, std::array<double, 3>>>& bodies,
                  std::set<std::string> published,
                  uint64_t ordinal)
    {
        m_stage.setTransformJournal(bodies, ordinal - 1, ordinal, false);
        m_stage.recordForeignWrites(
            ordinal, false,
            published == m_published ? ForeignWriteKind::eContinuedTransformJournal : ForeignWriteKind::eStructure);
        m_published = std::move(published);
        _wrote(ordinal);
    }

    void _wrote(uint64_t ordinal)
    {
        m_last = std::max(m_last, ordinal);
    }

    TwinStage& m_stage;
    ProductRenderer& m_renderer;
    std::set<std::string> m_published;
    uint64_t m_last = 0;
};

/**
 * @brief Two backends linked into this test over a TwinStage: one steps the main stage as a renderer does, the other
 * steps the twin with transform journals off (OVR_TRANSFORM_JOURNAL=0), which is the ordinary incremental path.
 * @details A journal step must leave the retained snapshot and the transform graph as the ordinary path leaves them
 * (journal_ingestion.h). A new renderer cannot tell these apart: it reads every value at the step.
 */
class IncrementalTwin final
{
public:
    explicit IncrementalTwin(const TwinStage& stage, std::string product = "/Product")
        : m_stage(stage), m_product(std::move(product))
    {
        m_journal = _attach(stage.main());
        m_ordinary = _attach(stage.twin());
    }

    ~IncrementalTwin()
    {
        for (be_ctx* backend : { m_journal, m_ordinary })
        {
            if (backend)
            {
                be_detach_external_stage(backend);
                be_destroy(backend);
            }
        }
    }

    IncrementalTwin(const IncrementalTwin&) = delete;
    IncrementalTwin& operator=(const IncrementalTwin&) = delete;

    /**
     * @brief Step both backends at the stages' write floor without a stage update, as a hidden viewport renders;
     * returns whether the main backend took the journal step. With @p journal false, both take the ordinary path.
     */
    bool step(bool journal = true)
    {
        const auto ordinal = static_cast<int64_t>(m_stage.getWriteFloor());
        m_clock += 1.0;
        // These stages see no population update after their first read, so an advancing window's range read holds
        // every value; without this, both paths re-anchor every unnotified step from a complete read.
        ScopedEnvironment rangeValues("OVR_UNNOTIFIED_VALUE_REREAD", "0");
        {
            ScopedEnvironment ordinary("OVR_TRANSFORM_JOURNAL", "0");
            _step(m_ordinary, ordinal);
        }
        {
            std::optional<ScopedEnvironment> ordinary;
            if (!journal)
            {
                ordinary.emplace("OVR_TRANSFORM_JOURNAL", "0");
            }
            _step(m_journal, ordinal);
        }
        return m_journal->journal && m_journal->journal->continuesPublication(static_cast<ovstage_ordinal_t>(ordinal));
    }

    /** @brief Render @p product from the next step on. */
    void setProduct(std::string product)
    {
        m_product = std::move(product);
    }

    /**
     * @brief Step only the main backend, at @p ordinal, which may lie below the write floor; the ordinary backend
     * does not step. @return The step's error, empty when it succeeded.
     */
    std::string journalStepAt(int64_t ordinal)
    {
        m_clock += 1.0;
        ScopedEnvironment rangeValues("OVR_UNNOTIFIED_VALUE_REREAD", "0");
        char error[512] = {};
        const char* product = m_product.c_str();
        if (be_step_attached(m_journal, ordinal, &product, 1, m_clock - 1.0, m_clock, error, sizeof(error)) != 0)
        {
            return error[0] ? error : "step failed";
        }
        be_commit_sensor_history(m_journal);
        return "";
    }

    /** @brief The main backend, for assertions on its journal state. */
    be_ctx& journalBackend()
    {
        return *m_journal;
    }

    /** @brief The reference backend, for assertions on the ordinary path's state. */
    be_ctx& ordinaryBackend()
    {
        return *m_ordinary;
    }

    /**
     * @brief The retained snapshot cells, by prim path and attribute name, whose presence, bytes or ordinal differ
     * between the backends, after the main backend folds its pending journal steps; empty if none.
     */
    std::string snapshotDifference()
    {
        if (m_journal->journal && m_journal->journal->pending())
        {
            REQUIRE(
                m_journal->journal->flush(m_journal->ext, *m_journal->attached_pull, m_journal->attached_pull_ordinal));
        }
        REQUIRE(m_journal->attached_pull);
        REQUIRE(m_ordinary->attached_pull);
        const auto cells = [](be_ctx* backend)
        {
            std::map<std::string, std::pair<std::vector<uint8_t>, ovstage_ordinal_t>> result;
            auto* dictionary = ovstage_get_path_dictionary(backend->ext);
            const auto& snapshot = *backend->attached_pull;
            for (const auto& [prim, record] : snapshot.records())
            {
                const std::string* path = snapshot.primName(prim);
                REQUIRE(path);
                for (const auto& [token, value] : record)
                {
                    std::string name;
                    REQUIRE(ovr::source::dict_token_string(dictionary, token, &name));
                    const auto bytes = value.bytes();
                    result[*path + ":" + name] = { value.deleted ? std::vector<uint8_t>{} :
                                                                   std::vector<uint8_t>(bytes.begin(), bytes.end()),
                                                   value.ordinal };
                }
            }
            return result;
        };
        const auto journal = cells(m_journal);
        const auto ordinary = cells(m_ordinary);
        std::string differences;
        const auto add = [&](const std::string& difference)
        { differences += (differences.empty() ? "" : "; ") + difference; };
        for (const auto& [cell, value] : ordinary)
        {
            const auto found = journal.find(cell);
            if (found == journal.end())
            {
                add(cell + " missing");
            }
            else if (found->second.first != value.first)
            {
                add(cell + " bytes");
            }
            else if (found->second.second != value.second)
            {
                add(cell + " ordinal " + std::to_string(found->second.second) + " instead of " +
                    std::to_string(value.second));
            }
        }
        for (const auto& [cell, value] : journal)
        {
            if (!ordinary.count(cell))
            {
                add(cell + " extra");
            }
        }
        return differences;
    }

    /**
     * @brief The first of @p paths whose graph world, or local in a hierarchy graph, differs bitwise between the
     * backends; empty if none.
     * @details A world-only graph keeps only its consumers' worlds current (TransformState::worldOnly()), so when the
     * ordinary path's graph is world-only, only its consumers compare. A hierarchy graph's local shows the selected
     * authority: a node posed by its world derives its local from its parent.
     */
    std::string graphDifference(const std::vector<std::string>& paths) const
    {
        const auto& consumers = m_ordinary->world_consumers.paths;
        for (const auto& path : paths)
        {
            if (m_ordinary->direct_transforms.worldOnly() &&
                std::find(consumers.begin(), consumers.end(), path) == consumers.end())
            {
                continue;
            }
            const auto* journal = m_journal->direct_transforms.world(path);
            const auto* ordinary = m_ordinary->direct_transforms.world(path);
            if (!journal || !ordinary)
            {
                return path + " missing";
            }
            if (std::memcmp(journal->data(), ordinary->data(), sizeof(*journal)) != 0)
            {
                std::string values;
                for (size_t i = 0; i < journal->size(); ++i)
                {
                    if ((*journal)[i] != (*ordinary)[i])
                    {
                        char text[96];
                        std::snprintf(text, sizeof(text), " [%zu] %.17g vs %.17g", i, (*journal)[i], (*ordinary)[i]);
                        values += text;
                    }
                }
                return path + " world" + values;
            }
            const auto* journalLocal = m_journal->direct_transforms.local(path);
            const auto* ordinaryLocal = m_ordinary->direct_transforms.local(path);
            if (!m_ordinary->direct_transforms.worldOnly() &&
                (bool(journalLocal) != bool(ordinaryLocal) ||
                 (journalLocal && std::memcmp(journalLocal->data(), ordinaryLocal->data(), sizeof(*journalLocal)) != 0)))
            {
                return path + " local";
            }
        }
        return {};
    }

    /** @brief Whether the main backend's transform graph keeps only consumer worlds. */
    bool worldOnly() const
    {
        return m_journal->direct_transforms.worldOnly();
    }

    /** @brief Why the main backend's last journal attempt refused, if it did. */
    std::string refusal() const
    {
        return m_journal->journal ? m_journal->journal->refusal() : std::string("no journal");
    }

    /** @brief Whether the main backend's last journal attempt took a certified pose-only window. */
    bool poseOnly() const
    {
        return m_journal->journal && m_journal->journal->stats().pose_only;
    }

    /** @brief The main backend's polled worlds that its next proof compares with; none before its first journal step.
     */
    std::vector<ovr::scene::Transform> polledBaseline() const
    {
        if (!m_journal->journal)
        {
            return {};
        }
        const auto baseline = m_journal->journal->polledBaseline();
        return { baseline.begin(), baseline.end() };
    }

    /**
     * @brief The first polled world outside the pose-only set that differs from @p before (polledBaseline() before a
     * step), or a size change; empty when there is none. Fails when every polled world is in the set.
     */
    std::string baselineOutsidePoseOnly(const std::vector<ovr::scene::Transform>& before) const
    {
        REQUIRE(m_journal->journal);
        const auto after = m_journal->journal->polledBaseline();
        const auto slots = m_journal->journal->poseOnlySlots();
        CHECK(slots.size() < before.size());
        if (after.size() != before.size())
        {
            return "size " + std::to_string(after.size());
        }
        for (size_t j = 0; j < after.size(); ++j)
        {
            if (std::find(slots.begin(), slots.end(), j) == slots.end() &&
                std::memcmp(after[j].data(), before[j].data(), sizeof(ovr::scene::Transform)) != 0)
            {
                return "slot " + std::to_string(j);
            }
        }
        return "";
    }

    /** @brief Why the main backend's last pose-only attempt refused, if it made one and refused. */
    std::string poseOnlyRefusal() const
    {
        return m_journal->journal ? m_journal->journal->stats().pose_only_refusal : std::string("no journal");
    }

    /**
     * @brief graphDifference() over @p paths, after checking that each is a world consumer of the ordinary backend
     * when its graph is world-only, so that none is skipped.
     */
    std::string consumerDifference(const std::vector<std::string>& paths) const
    {
        if (m_ordinary->direct_transforms.worldOnly())
        {
            const auto& consumers = m_ordinary->world_consumers.paths;
            for (const auto& path : paths)
            {
                CAPTURE(path);
                CHECK(std::find(consumers.begin(), consumers.end(), path) != consumers.end());
            }
        }
        return graphDifference(paths);
    }

    /**
     * @brief The translation that the main backend's retained snapshot holds in @p path's matrix @p attribute, after it
     * folds its pending journal steps; nullopt if it retains none.
     */
    std::optional<std::array<double, 3>> retainedTranslation(const std::string& path, const char* attribute)
    {
        if (m_journal->journal && m_journal->journal->pending())
        {
            REQUIRE(
                m_journal->journal->flush(m_journal->ext, *m_journal->attached_pull, m_journal->attached_pull_ordinal));
        }
        auto* dictionary = ovstage_get_path_dictionary(m_journal->ext);
        const ovx_string_t name{ attribute, std::strlen(attribute) };
        ovx_token_t token = OVX_INVALID_TOKEN;
        REQUIRE(path_dictionary_create_tokens_from_strings(dictionary, &name, 1, &token).status == OVX_API_SUCCESS);
        const auto& snapshot = *m_journal->attached_pull;
        const auto value = snapshot.value(snapshot.primId(path), token);
        if (!value || value->deleted || value->bytes().size() != 16 * sizeof(double))
        {
            return std::nullopt;
        }
        std::array<double, 16> matrix{};
        std::memcpy(matrix.data(), value->bytes().data(), sizeof(matrix));
        return std::array<double, 3>{ matrix[12], matrix[13], matrix[14] };
    }

    /** @brief The attribute names the main backend's retained snapshot holds for @p path, for diagnostics. */
    std::string retainedNames(const std::string& path) const
    {
        auto* dictionary = ovstage_get_path_dictionary(m_journal->ext);
        const auto& snapshot = *m_journal->attached_pull;
        const auto record = snapshot.recordView(snapshot.primId(path));
        std::string result;
        if (!record)
        {
            return "<none>";
        }
        for (const auto& [token, value] : *record)
        {
            std::string name;
            (void)ovr::source::dict_token_string(dictionary, token, &name);
            result += name + "@" + std::to_string(value.ordinal) + " ";
        }
        return result;
    }

    /** @brief The main backend's graph world translation of @p path. */
    std::array<double, 3> translation(const std::string& path) const
    {
        const auto* world = m_journal->direct_transforms.world(path);
        REQUIRE(world);
        return { (*world)[12], (*world)[13], (*world)[14] };
    }

private:
    be_ctx* _attach(const Stage& stage)
    {
        be_ctx* backend = be_create("journal-contract-test");
        REQUIRE(backend);
        char error[512] = {};
        if (be_attach_external_stage(backend, stage.get(), error, sizeof(error)) != 0)
        {
            be_destroy(backend);
            FAIL("stage attachment failed: " << error);
        }
        return backend;
    }

    void _step(be_ctx* backend, int64_t ordinal)
    {
        char error[512] = {};
        INFO("step at " << ordinal);
        const char* product = m_product.c_str();
        REQUIRE_MESSAGE(
            be_step_attached(backend, ordinal, &product, 1, m_clock - 1.0, m_clock, error, sizeof(error)) == 0, error);
        be_commit_sensor_history(backend);
    }

    const TwinStage& m_stage;
    std::string m_product;
    be_ctx* m_journal = nullptr;
    be_ctx* m_ordinary = nullptr;
    double m_clock = 0.0;
};

Frame renderScene(const std::string& scene)
{
    Stage stage("#usda 1.0\n" + scene + g_kSceneSuffix);
    ProductRenderer renderer(stage);
    return renderer.render();
}

double getForegroundCentroidX(const Frame& frame)
{
    double weightedX = 0.0;
    size_t foregroundPixels = 0;
    for (uint32_t y = 0; y < frame.height; ++y)
    {
        for (uint32_t x = 0; x < frame.width; ++x)
        {
            const size_t offset = (static_cast<size_t>(y) * frame.width + x) * 4;
            const uint32_t brightness = std::to_integer<uint8_t>(frame.data()[offset]) +
                                        std::to_integer<uint8_t>(frame.data()[offset + 1]) +
                                        std::to_integer<uint8_t>(frame.data()[offset + 2]);
            if (brightness > 60)
            {
                weightedX += x;
                ++foregroundPixels;
            }
        }
    }
    REQUIRE_UNARY(foregroundPixels > 0);
    return weightedX / static_cast<double>(foregroundPixels);
}

size_t getForegroundPixelCount(const Frame& frame)
{
    size_t foregroundPixels = 0;
    for (uint32_t y = 0; y < frame.height; ++y)
    {
        for (uint32_t x = 0; x < frame.width; ++x)
        {
            const size_t offset = (static_cast<size_t>(y) * frame.width + x) * 4;
            const uint32_t brightness = std::to_integer<uint8_t>(frame.data()[offset]) +
                                        std::to_integer<uint8_t>(frame.data()[offset + 1]) +
                                        std::to_integer<uint8_t>(frame.data()[offset + 2]);
            if (brightness > 60)
            {
                ++foregroundPixels;
            }
        }
    }
    return foregroundPixels;
}

} // namespace

TEST_SUITE("isaacsim.rendering.lite.gl transform journals")
{
    TEST_CASE("Composes an ancestor transform")
    {
        const Frame frame = renderScene(R"usda(
def Xform "World"
{
    def Xform "Offset"
    {
        double3 xformOp:translate = (3, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]

        def Cube "Cube"
        {
            color3f[] primvars:displayColor = [(1, 1, 1)]
            double size = 1
        }
    }
}
)usda");

        CHECK_UNARY(getForegroundCentroidX(frame) > 80.0);
    }

    TEST_CASE("Composes a scene-graph instance transform")
    {
        const Frame frame = renderScene(R"usda(
def Xform "Prototype" (
    instanceable = true
)
{
    def Cube "Cube"
    {
        color3f[] primvars:displayColor = [(1, 1, 1)]
        double size = 1
    }
}

def Xform "Instance" (
    instanceable = true
    prepend references = </Prototype>
)
{
    double3 xformOp:translate = (3, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
)usda");

        CHECK_UNARY(getForegroundCentroidX(frame) > 70.0);
    }

    TEST_CASE("Refreshes only the scene-graph instance below a changed ancestor")
    {
        TwinStage stage("#usda 1.0\n" + std::string(R"usda(
def Xform "Prototype" (
    instanceable = true
)
{
    def Xform "Nested"
    {
        double3 xformOp:translate = (0.5, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]

        def Cube "Cube"
        {
            color3f[] primvars:displayColor = [(1, 1, 1)]
            double size = 1
        }
    }
}

def Xform "Left"
{
    double3 xformOp:translate = (-2, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]

    def Xform "Visual" (
        instanceable = true
        prepend references = </Prototype>
    )
    {
    }
}

def Xform "Right"
{
    double3 xformOp:translate = (2, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]

    def Xform "Visual" (
        instanceable = true
        prepend references = </Prototype>
    )
    {
    }
}
)usda") + g_kSceneSuffix);
        ProductRenderer renderer(stage.main());

        const Frame& initialFrame = renderer.render();
        const double initialCentroid = getForegroundCentroidX(initialFrame);
        const size_t initialPixelCount = getForegroundPixelCount(initialFrame);

        SUBCASE("Mixed authored and physics transforms match a fresh snapshot")
        {
            Frame warmed;
            for (uint64_t ordinal = 2; ordinal < 8; ordinal += 2)
            {
                const double offset = static_cast<double>(ordinal) * 0.25;
                stage.setPhysicsPose("/Left", offset, 1.5, 0.0, ordinal);
                stage.setTranslation("/Right", "omni:xform", -offset, -1.5, 0.0, ordinal + 1);
                warmed = renderer.render();
            }
            const Frame cold = stage.renderFresh();
            REQUIRE(warmed.size() == cold.size());
            CHECK(std::memcmp(warmed.data(), cold.data(), cold.size()) == 0);
        }

        SUBCASE("Local matrix")
        {
            // Keep the moved instance separate from the visible source prototype
            // so occlusion cannot look like a dropped instance.
            stage.setTranslation("/Left", "omni:xform", 0.0, 1.5, 0.0, 2);
            const Frame& movedFrame = renderer.render();
            const double movedCentroid = getForegroundCentroidX(movedFrame);
            const size_t movedPixelCount = getForegroundPixelCount(movedFrame);

            CAPTURE(initialCentroid);
            CAPTURE(movedCentroid);
            CAPTURE(initialPixelCount);
            CAPTURE(movedPixelCount);
            CHECK_UNARY(movedCentroid > initialCentroid + 5.0);
            CHECK_UNARY(movedPixelCount > initialPixelCount * 3 / 4);
        }

        SUBCASE("Physics pose")
        {
            stage.setPhysicsPose("/Left", 0.0, 1.5, 0.0, 2);
            const Frame& movedFrame = renderer.render();
            const double movedCentroid = getForegroundCentroidX(movedFrame);
            const size_t movedPixelCount = getForegroundPixelCount(movedFrame);

            CAPTURE(initialCentroid);
            CAPTURE(movedCentroid);
            CAPTURE(initialPixelCount);
            CAPTURE(movedPixelCount);
            CHECK_UNARY(movedCentroid > initialCentroid + 5.0);
            CHECK_UNARY(movedPixelCount > initialPixelCount * 3 / 4);
        }
    }

    // OVStage derives each instance proxy's world from the proxy's own transform inputs, which population copies from
    // the prototype. OVRTX and Vulkan place instance contents by those worlds, so a later edit of a prototype's
    // prim does not move them.
    TEST_CASE("A prototype transform change leaves its instances where their proxies' worlds place them")
    {
        TwinStage stage("#usda 1.0\n" + std::string(g_kTwoInstanceScene) + g_kSceneSuffix);
        ProductRenderer renderer(stage.main());
        const double initialCentroid = getForegroundCentroidX(renderer.render());
        stage.setPrototypeChildTranslation("/Left", "Nested", "omni:xform", 2.5, 0.0, 0.0, 2);
        const double editedCentroid = getForegroundCentroidX(renderer.render());
        const double coldCentroid = getForegroundCentroidX(stage.renderFresh());

        CAPTURE(initialCentroid);
        CAPTURE(editedCentroid);
        CAPTURE(coldCentroid);
        CHECK_UNARY(std::fabs(editedCentroid - initialCentroid) < 1.0);
        CHECK_UNARY(std::fabs(editedCentroid - coldCentroid) < 1.0);
    }

    TEST_CASE("An instance root move after a prototype transform change moves its proxies like a new renderer")
    {
        TwinStage stage("#usda 1.0\n" + std::string(g_kTwoInstanceScene) + g_kSceneSuffix);
        ProductRenderer renderer(stage.main());
        const double initialCentroid = getForegroundCentroidX(renderer.render());
        stage.setPrototypeChildTranslation("/Left", "Nested", "omni:xform", 2.5, 0.0, 0.0, 2);
        renderer.render();
        // Moving both roots right rederives every proxy's world from the proxy's own local, not the edited prototype's.
        stage.setTranslation("/Left", "omni:xform", 0.0, 0.0, 0.0, 3, false);
        stage.setTranslation("/Right", "omni:xform", 4.0, 0.0, 0.0, 3);
        const double movedCentroid = getForegroundCentroidX(renderer.render());
        const double coldCentroid = getForegroundCentroidX(stage.renderFresh());

        // The roots authored where they moved, with no prototype edit, place the cubes the same way.
        std::string authoredScene = "#usda 1.0\n" + std::string(g_kTwoInstanceScene) + g_kSceneSuffix;
        for (const auto& [from, to] : { std::pair{ "(-2, 0, 0)", "(0, 0, 0)" }, std::pair{ "(2, 0, 0)", "(4, 0, 0)" } })
        {
            const auto at = authoredScene.find(from);
            REQUIRE(at != std::string::npos);
            authoredScene.replace(at, std::strlen(from), to);
        }
        Stage authored(authoredScene);
        const double authoredCentroid = getForegroundCentroidX(ProductRenderer(authored).render());

        CAPTURE(initialCentroid);
        CAPTURE(movedCentroid);
        CAPTURE(coldCentroid);
        CAPTURE(authoredCentroid);
        CHECK_UNARY(movedCentroid > initialCentroid + 10.0);
        CHECK_UNARY(std::fabs(movedCentroid - coldCentroid) < 1.0);
        CHECK_UNARY(std::fabs(movedCentroid - authoredCentroid) < 1.0);
    }

    TEST_CASE("Keeps a producer's instance proxy pose across a complete scene read")
    {
        TwinStage stage("#usda 1.0\n" + std::string(g_kTwoInstanceScene) + g_kSceneSuffix);
        ProductRenderer renderer(stage.main());
        const double initialCentroid = getForegroundCentroidX(renderer.render());
        stage.setPhysicsPose("/Left/Nested", 0.0, 0.0, 0.0, 2);
        const double movedCentroid = getForegroundCentroidX(renderer.render());
        // The producer restates the resting pose while another placement is written in the same window.
        stage.setPhysicsPose("/Left/Nested", 0.0, 0.0, 0.0, 3, false);
        stage.setTranslation("/Right", "omni:xform", 2.0, 0.0, 0.0, 3);
        const double restingCentroid = getForegroundCentroidX(renderer.render());
        const double coldCentroid = getForegroundCentroidX(stage.renderFresh());

        CAPTURE(initialCentroid);
        CAPTURE(movedCentroid);
        CAPTURE(restingCentroid);
        CAPTURE(coldCentroid);
        CHECK_UNARY(movedCentroid > initialCentroid + 5.0);
        CHECK_UNARY(std::fabs(restingCentroid - movedCentroid) < 1.0);
        CHECK_UNARY(std::fabs(restingCentroid - coldCentroid) < 1.0);
    }

    TEST_CASE("A journal for an instance proxy without its own row poses it on neither path")
    {
        TwinStage stage("#usda 1.0\n" + std::string(g_kTwoInstanceScene) + g_kSceneSuffix);
        ProductRenderer renderer(stage.main());
        const Frame& initialFrame = renderer.render();
        const std::vector<std::byte> initial(initialFrame.data(), initialFrame.data() + initialFrame.size());
        // The journal path cannot bind a proxy that has no snapshot row, so the complete read ignores it too.
        stage.setTransformJournal("/Left/Nested", 1.0, 0.0, 0.0, 1, 2);
        const Frame actual = renderer.render();
        const Frame expected = stage.renderFresh();

        REQUIRE(actual.size() == initial.size());
        CHECK(std::memcmp(actual.data(), initial.data(), actual.size()) == 0);
        REQUIRE(actual.size() == expected.size());
        CHECK(std::memcmp(actual.data(), expected.data(), actual.size()) == 0);
    }

    TEST_CASE("A journal for an instance proxy row moves it on both paths")
    {
        TwinStage stage("#usda 1.0\n" + std::string(g_kTwoInstanceScene) + g_kSceneSuffix);
        ProductRenderer renderer(stage.main());
        renderer.render();
        // A producer's earlier pose gives the proxy its own snapshot row.
        stage.setPhysicsPose("/Left/Nested", 0.0, 0.0, 0.0, 2);
        const Frame& rowFrame = renderer.render();
        const std::vector<std::byte> row(rowFrame.data(), rowFrame.data() + rowFrame.size());
        stage.setTransformJournal("/Left/Nested", 1.0, 0.0, 0.0, 2, 3, true);
        const Frame actual = renderer.render();
        const Frame expected = stage.renderFresh();

        // The moved cube partly overlaps the visible source prototype, so compare pixels rather than centroids.
        REQUIRE(actual.size() == row.size());
        CHECK(std::memcmp(actual.data(), row.data(), actual.size()) != 0);
        REQUIRE(actual.size() == expected.size());
        CHECK(std::memcmp(actual.data(), expected.data(), actual.size()) == 0);
    }

    TEST_CASE("Journal bodies with published poses stay on the change window")
    {
        TwinStage stage("#usda 1.0\n" + std::string(R"usda(
def Cube "Ball"
{
    color3f[] primvars:displayColor = [(1, 1, 1)]
    double size = 1
}
)usda") + g_kSceneSuffix);
        ProductRenderer renderer(stage.main());
        const double initialCentroid = getForegroundCentroidX(renderer.render());
        stage.setTransformJournal("/Ball", 1.5, 0.0, 0.0, 1, 2, true);
        const Frame actual = renderer.render();
        const Frame expected = stage.renderFresh();

        CAPTURE(initialCentroid);
        CHECK_UNARY(getForegroundCentroidX(actual) > initialCentroid + 10.0);
        REQUIRE(actual.size() == expected.size());
        CHECK(std::memcmp(actual.data(), expected.data(), actual.size()) == 0);
    }

    TEST_CASE("Keeps consecutive direct transforms and mirror recovery coherent")
    {
        Stage stage("#usda 1.0\n" + std::string(R"usda(
def Xform "Mover"
{
    double3 xformOp:translate = (-2, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]

    def Cube "Cube"
    {
        color3f[] primvars:displayColor = [(1, 1, 1)]
        double size = 1
    }
}
)usda") + g_kSceneSuffix);
        ProductRenderer renderer(stage);

        const double initialCentroid = getForegroundCentroidX(renderer.render());

        stage.setPhysicsPose("/Mover", 2.0, 0.0, 0.0, 2);
        const double rightCentroid = getForegroundCentroidX(renderer.render());
        stage.setPhysicsPose("/Mover", -1.0, 0.0, 0.0, 3);
        const double returnedCentroid = getForegroundCentroidX(renderer.render());

        // Moving the camera after direct mesh updates is intentionally
        // unsupported by the batch path. It must resynchronize the stale
        // mirror before rendering this ordinal.
        stage.setTranslation("/Camera", "omni:xform", 3.0, 0.0, 10.0, 4);
        const double cameraMovedCentroid = getForegroundCentroidX(renderer.render());

        CAPTURE(initialCentroid);
        CAPTURE(rightCentroid);
        CAPTURE(returnedCentroid);
        CAPTURE(cameraMovedCentroid);
        CHECK_UNARY(rightCentroid > initialCentroid + 20.0);
        CHECK_UNARY(returnedCentroid < rightCentroid - 15.0);
        CHECK_UNARY(cameraMovedCentroid < returnedCentroid - 15.0);
    }

    TEST_CASE("Follows continuous producer poses published with transform journals")
    {
        TwinStage stage("#usda 1.0\n" + std::string(R"usda(
def Xform "Mover"
{
    double3 xformOp:translate = (-2, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]

    def Cube "Cube"
    {
        color3f[] primvars:displayColor = [(1, 1, 1)]
        double size = 1
    }
}
)usda") + g_kSceneSuffix);
        ProductRenderer renderer(stage.main());

        // The producer publishes each pose with its journal, as physics does; the poses alone place the body. The core
        // refuses these journals (for the body's residual local, or a journal ordinal it cannot take), so its change
        // window reads the poses.
        const double initialCentroid = getForegroundCentroidX(renderer.render());
        stage.setTransformJournal("/Mover", 2.0, 0.0, 0.0, 1, 2, true);
        const double rightCentroid = getForegroundCentroidX(renderer.render());
        stage.setTransformJournal("/Mover", 0.0, 0.0, 0.0, 1, 3, true);
        stage.setTransformJournal("/Mover", -1.0, 0.0, 0.0, 1, 4, true);
        const double returnedCentroid = getForegroundCentroidX(renderer.render());
        // A pose published after the journals is the stage's current pose: the renderer shows it, as a fresh one does.
        stage.setPhysicsPose("/Mover", 0.0, 0.0, 0.0, 5);
        const Frame recovered = renderer.render();
        const double recoveredCentroid = getForegroundCentroidX(recovered);
        const Frame expected = stage.renderFresh();

        CAPTURE(initialCentroid);
        CAPTURE(rightCentroid);
        CAPTURE(returnedCentroid);
        CAPTURE(recoveredCentroid);
        CAPTURE(getForegroundCentroidX(expected));
        CHECK_UNARY(rightCentroid > initialCentroid + 20.0);
        CHECK_UNARY(returnedCentroid < rightCentroid - 15.0);
        CHECK_UNARY(recoveredCentroid > returnedCentroid + 5.0);
        REQUIRE(recovered.size() == expected.size());
        CHECK(std::memcmp(recovered.data(), expected.data(), recovered.size()) == 0);
    }

    TEST_CASE("A certified journal window moves a native instance below its body like a new renderer")
    {
        TwinStage stage("#usda 1.0\n" + std::string(g_kJournalBodyScene) + g_kSceneSuffix);
        ProductRenderer renderer(stage.main());
        JournalWindows windows(stage, renderer);
        const Frame initial = renderer.render();
        Frame moved;
        for (const double x : { -1.0, 0.5, 2.0 })
        {
            moved = windows.render(
                [&](uint64_t first)
                {
                    windows.publish(x - 0.4, first);
                    windows.publish(x - 0.2, first + 1);
                    windows.publish(x, first + 2);
                });
        }
        const Frame expected = stage.renderFresh();

        REQUIRE(moved.size() == initial.size());
        CHECK(std::memcmp(moved.data(), initial.data(), moved.size()) != 0);
        REQUIRE(moved.size() == expected.size());
        CHECK(std::memcmp(moved.data(), expected.data(), moved.size()) == 0);
    }

    TEST_CASE("Certified journal windows move instance proxy bodies like a new renderer")
    {
        // A second instance of the same prototype, whose proxy is a body of its own.
        const std::string scene = std::string(g_kJournalBodyScene) + R"usda(
def Xform "Twin"
{
    double3 xformOp:translate = (2, -2, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]

    def Xform "Visual" (
        instanceable = true
        prepend references = </Prototype>
    )
    {
    }
}
)usda";
        TwinStage stage("#usda 1.0\n" + scene + g_kSceneSuffix);
        ProductRenderer renderer(stage.main());
        JournalWindows windows(stage, renderer);
        const Frame initial = renderer.render();
        Frame moved;
        // Each body's pose places its own proxy; their shared prototype's cube stays where population left it.
        for (const double x : { -1.0, 0.5, 2.0 })
        {
            moved = windows.render(
                [&](uint64_t first)
                {
                    for (uint64_t step = 0; step < 2; ++step)
                    {
                        const double at = x - 0.2 + 0.2 * static_cast<double>(step);
                        windows.publish({ { "/Body/Visual/Cube", { at, 0.0, 0.0 } },
                                          { "/Twin/Visual/Cube", { 1.0 - at, -2.0, 0.0 } } },
                                        first + step);
                    }
                });
        }
        const Frame expected = stage.renderFresh();

        REQUIRE(moved.size() == initial.size());
        CHECK(std::memcmp(moved.data(), initial.data(), moved.size()) != 0);
        REQUIRE(moved.size() == expected.size());
        CHECK(std::memcmp(moved.data(), expected.data(), moved.size()) == 0);
    }

    TEST_CASE("Certified journal windows move several bodies and the instances below them like a new renderer")
    {
        TwinStage stage("#usda 1.0\n" + std::string(g_kJournalBodiesScene) + g_kSceneSuffix);
        ProductRenderer renderer(stage.main());
        std::optional<ScopedEnvironment> declarationsOff;
        SUBCASE("declared from the journal")
        {
        }
        SUBCASE("read completely when declarations are off")
        {
            declarationsOff.emplace("OVR_JOURNAL_DECLARED_WINDOW", "0");
        }
        JournalWindows windows(stage, renderer);
        const Frame initial = renderer.render();
        Frame moved;
        for (const double x : { -2.0, -1.0, 0.5 })
        {
            moved = windows.render(
                [&](uint64_t first)
                {
                    for (uint64_t step = 0; step < 3; ++step)
                    {
                        const double at = x + 0.2 * static_cast<double>(step);
                        windows.publish({ { "/Outer", { at, 0.0, 0.0 } },
                                          { "/Outer/Inner", { at + 1.0, 2.0 - at, 0.0 } },
                                          { "/Plain", { 3.0, 2.5 - at, 0.0 } } },
                                        first + step);
                    }
                });
        }
        const Frame expected = stage.renderFresh();

        REQUIRE(moved.size() == initial.size());
        CHECK(std::memcmp(moved.data(), initial.data(), moved.size()) != 0);
        REQUIRE(moved.size() == expected.size());
        CHECK(std::memcmp(moved.data(), expected.data(), moved.size()) == 0);
    }

    TEST_CASE("A certified journal window on a scene without native instances renders like a new renderer")
    {
        TwinStage stage("#usda 1.0\n" + std::string(g_kJournalPlainScene) + g_kSceneSuffix);
        ProductRenderer renderer(stage.main());
        JournalWindows windows(stage, renderer);
        Frame moved;
        for (const double x : { -1.0, 0.5, 2.0 })
        {
            moved = windows.render(
                [&](uint64_t first)
                {
                    windows.publish(x - 0.4, first);
                    windows.publish(x - 0.2, first + 1);
                    windows.publish(x, first + 2);
                });
        }
        const Frame expected = stage.renderFresh();

        REQUIRE(moved.size() == expected.size());
        CHECK(std::memcmp(moved.data(), expected.data(), moved.size()) == 0);
    }

    TEST_CASE("Certified journal windows take the journal step for several bodies without native instances")
    {
        TwinStage stage("#usda 1.0\n" + std::string(g_kJournalCubesScene) + g_kSceneSuffix);
        ProductRenderer renderer(stage.main());
        JournalWindows windows(stage, renderer);
        const auto publish = [&](double x, uint64_t ordinal) {
            windows.publish({ { "/Left", { x - 1.0, 0.0, 0.0 } }, { "/Right", { 1.0 - x, x, 0.0 } } }, ordinal);
        };
        for (const double x : { -1.0, 0.0 })
        {
            windows.render(
                [&](uint64_t first)
                {
                    publish(x, first);
                    publish(x + 0.3, first + 1);
                    publish(x + 0.6, first + 2);
                });
        }
        SUBCASE("matches a new renderer")
        {
            const Frame moved = windows.render(
                [&](uint64_t first)
                {
                    publish(1.0, first);
                    publish(1.5, first + 1);
                });
            const Frame expected = stage.renderFresh();
            REQUIRE(moved.size() == expected.size());
            CHECK(std::memcmp(moved.data(), expected.data(), moved.size()) == 0);
        }
        SUBCASE("skips its residual proofs")
        {
            // A certification is trusted, so a resize of /Other/Cube reported as a continued journal stays unread:
            // this shows the step ran.
            const Frame stale = windows.render(
                [&](uint64_t first)
                {
                    publish(1.0, first);
                    windows.resizeOtherUnreported(first + 1);
                    publish(1.5, first + 2);
                });
            const Frame expected = stage.renderFresh();
            REQUIRE(stale.size() == expected.size());
            CHECK(std::memcmp(stale.data(), expected.data(), stale.size()) != 0);
        }
    }

    TEST_CASE("Native world verification checks the graph of a certified journal step")
    {
        ScopedEnvironment verifyWorlds("OVR_VERIFY_NATIVE_WORLDS", "1");
        TwinStage stage("#usda 1.0\n" + std::string(g_kJournalCubesScene) + g_kSceneSuffix);
        ProductRenderer renderer(stage.main());
        JournalWindows windows(stage, renderer);
        const auto publish = [&](double x, uint64_t ordinal) {
            windows.publish({ { "/Left", { x - 1.0, 0.0, 0.0 } }, { "/Right", { 1.0 - x, x, 0.0 } } }, ordinal);
        };
        for (const double x : { -1.0, 0.0 })
        {
            windows.render(
                [&](uint64_t first)
                {
                    publish(x, first);
                    publish(x + 0.3, first + 1);
                });
        }
        // The certification is trusted, so the step keeps /Other/Cube where it was; the verifier must refuse it.
        CHECK_THROWS_WITH_AS(windows.render(
                                 [&](uint64_t first)
                                 {
                                     publish(1.0, first);
                                     windows.moveOtherUnreported(first + 1);
                                     publish(1.5, first + 2);
                                 }),
                             doctest::Contains("Native world differs from renderer: /Other/Cube"), std::runtime_error);

        SUBCASE("The next step draws the committed poses, not the refused frame's")
        {
            // The cube moves back and the bodies stay where the last kept frame put them, so nothing differs from
            // that frame: the renderer must not keep the refused frame's poses.
            const Frame next = windows.render(
                [&](uint64_t first)
                {
                    windows.moveOtherUnreported(first, 0.0);
                    publish(0.3, first + 1);
                });
            const Frame expected = stage.renderFresh();
            REQUIRE(next.size() == expected.size());
            CHECK(std::memcmp(next.data(), expected.data(), next.size()) == 0);
        }
    }

    TEST_CASE("Certified journal windows move nested and kinematic bodies without native instances like a new renderer")
    {
        TwinStage stage("#usda 1.0\n" + std::string(g_kJournalNestedScene) + g_kSceneSuffix);
        ProductRenderer renderer(stage.main());
        JournalWindows windows(stage, renderer);
        const Frame initial = renderer.render();
        Frame moved;
        for (const double x : { -2.0, -1.0, 0.5 })
        {
            moved = windows.render(
                [&](uint64_t first)
                {
                    for (uint64_t step = 0; step < 3; ++step)
                    {
                        const double at = x + 0.2 * static_cast<double>(step);
                        windows.publish({ { "/Outer", { at, 0.0, 0.0 } },
                                          { "/Outer/Inner", { at + 1.0, 2.0 - at, 0.0 } },
                                          { "/Kinematic", { 3.0, 2.5 - at, 0.0 } } },
                                        first + step, { "/Kinematic" });
                    }
                });
        }
        const Frame expected = stage.renderFresh();

        REQUIRE(moved.size() == initial.size());
        CHECK(std::memcmp(moved.data(), initial.data(), moved.size()) != 0);
        REQUIRE(moved.size() == expected.size());
        CHECK(std::memcmp(moved.data(), expected.data(), moved.size()) == 0);
    }

    TEST_CASE("A certified journal window moves an instance whose prototype holds a light like a new renderer")
    {
        // A light below a native instance is posed only by a scene build, so OpenGL keeps such scenes off direct
        // publication.
        std::string scene = g_kJournalBodyScene;
        scene.insert(scene.find("    def Cube \"Cube\""), R"usda(    def SphereLight "Lamp"
    {
        float inputs:intensity = 50000
        float inputs:radius = 0.1
        double3 xformOp:translate = (0, 0, 1)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }

)usda");
        TwinStage stage("#usda 1.0\n" + scene + g_kSceneSuffix);
        ProductRenderer renderer(stage.main());
        JournalWindows windows(stage, renderer);
        Frame moved;
        for (const double x : { -1.0, 0.5, 2.0 })
        {
            moved = windows.render(
                [&](uint64_t first)
                {
                    windows.publish(x - 0.2, first);
                    windows.publish(x, first + 1);
                });
        }
        const Frame before = moved;
        // A light below an instance has no proxy world, so OpenGL places it from its prototype, whose edit moves it.
        const uint64_t edited = stage.getWriteFloor() + 1;
        stage.setPrototypeChildTranslation("/Body/Visual", "Lamp", "omni:xform", 0.5, 0.5, 1.0, edited);
        // The body keeps its pose, so only the lamp's move can change the frame.
        moved = windows.render([&](uint64_t first) { windows.publish(2.0, first); });
        const Frame expected = stage.renderFresh();

        REQUIRE(moved.size() == before.size());
        CHECK(std::memcmp(moved.data(), before.data(), moved.size()) != 0);
        REQUIRE(moved.size() == expected.size());
        CHECK(std::memcmp(moved.data(), expected.data(), moved.size()) == 0);
    }

    TEST_CASE("A window complete in range history renders its value edits like a new renderer")
    {
        // /Body authors primvars:displayColor, so each window changes an existing value that the mirror folds in place.
        TwinStage stage("#usda 1.0\n" + std::string(g_kJournalPlainScene) + g_kSceneSuffix);
        ProductRenderer renderer(stage.main());
        JournalWindows windows(stage, renderer);
        std::function<void(uint64_t)> extra = [](uint64_t) {};
        // CheckSparseJournal.cmake counts the complete reads of each subcase.
        SUBCASE("following the renderer's previous step")
        {
        }
        // A rendered frame is no scene input, so publishing one, also for the first time, certifies the window.
        SUBCASE("with the renderer's frame in the window")
        {
            extra = [&](uint64_t ordinal)
            {
                stage.edit(
                    [&](Stage& each)
                    {
                        REQUIRE(each.getWorld().write(std::string("/Product"), "isaacsim:render:frame",
                                                      isaacsim::common::interfaces::Values(isaacsim::common::array::Array(
                                                          std::vector<double>{ static_cast<double>(ordinal) })),
                                                      ordinal));
                    });
            };
        }
        // A write that range history may miss, such as a population update, makes each window read the stage.
        SUBCASE("with a write without range history in the window")
        {
            extra = [&](uint64_t ordinal)
            { stage.recordForeignWrites(ordinal, true, JournalWindows::ForeignWriteKind::eExistingValues); };
        }
        const Frame initial = renderer.render();
        Frame recolored;
        // Each window recolors /Body, a value edit that range history records and no journal lists.
        for (const float green : { 0.25f, 0.5f, 1.0f })
        {
            recolored = windows.render(
                [&](uint64_t first)
                {
                    windows.recolor("/Body", first, 1.0f - green, green);
                    extra(first);
                });
        }
        const Frame expected = stage.renderFresh();

        REQUIRE(recolored.size() == initial.size());
        CHECK(std::memcmp(recolored.data(), initial.data(), recolored.size()) != 0);
        REQUIRE(recolored.size() == expected.size());
        CHECK(std::memcmp(recolored.data(), expected.data(), recolored.size()) == 0);
    }

    TEST_CASE("A certified journal window reads only the prims its journal lists")
    {
        TwinStage stage("#usda 1.0\n" + std::string(g_kJournalBodyScene) + g_kSceneSuffix);
        ProductRenderer renderer(stage.main());
        JournalWindows windows(stage, renderer);
        // The first window after a complete read reads every world while the provider learns its instance proxies.
        windows.render([&](uint64_t first) { windows.publish(-1.5, first); });
        // Only /Body moves; the provider still reads current worlds, so a hidden transform edit would show.
        SUBCASE("certified")
        {
            // A resize of /Other/Cube reported as a continued journal stays unread, since a certification is trusted:
            // this shows the declared path ran.
            const Frame stale = windows.render(
                [&](uint64_t first)
                {
                    windows.publish(-1.0, first);
                    windows.resizeOtherUnreported(first + 1);
                    windows.publish(1.0, first + 2);
                });
            const Frame expected = stage.renderFresh();
            REQUIRE(stale.size() == expected.size());
            CHECK(std::memcmp(stale.data(), expected.data(), stale.size()) != 0);
        }
        SUBCASE("uncertified")
        {
            // A resize through the world states breaks the pose certification.
            const Frame current = windows.render(
                [&](uint64_t first)
                {
                    windows.publish(-1.0, first);
                    windows.resizeOther(first + 1);
                    windows.publish(1.0, first + 2);
                });
            const Frame expected = stage.renderFresh();
            REQUIRE(current.size() == expected.size());
            CHECK(std::memcmp(current.data(), expected.data(), current.size()) == 0);
        }
    }

    TEST_CASE("A certified window without a journal publication of its own is read completely")
    {
        TwinStage stage("#usda 1.0\n" + std::string(g_kJournalBodyScene) + g_kSceneSuffix);
        ProductRenderer renderer(stage.main());
        JournalWindows windows(stage, renderer);
        windows.render([&](uint64_t first) { windows.publish(1.0, first); });
        // The window is certified pose-only, but its newest journal predates it, so the journal cannot name its
        // changes.
        const Frame current = windows.render([&](uint64_t first) { windows.resizeOtherUnreported(first); });
        const Frame expected = stage.renderFresh();

        REQUIRE(current.size() == expected.size());
        CHECK(std::memcmp(current.data(), expected.data(), current.size()) == 0);
    }

    TEST_CASE("Combines authored marker motion with physics journals and recovers untracked edits")
    {
        namespace usd = isaacsim::usd::ovstage;
        TwinStage stage("#usda 1.0\n" + std::string(R"usda(
def Xform "Mover" {
    def Cube "Cube" {
        double size = 1
    }
}
def Cube "Marker" {
    double size = 0.5
    double3 xformOp:translate = (0, 2, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
)usda") + g_kSceneSuffix);
        ProductRenderer renderer(stage.main());
        renderer.render();
        for (int index = 0; index < 6; ++index)
        {
            const double offset = index % 2 ? -1.5 : 1.5;
            // Catch-up can publish several authored/physics pairs before the next displayed frame.
            if (index == 2 || index == 4)
            {
                stage.setWorldPose("/Marker", 0, 2, 0);
                const auto intermediateFloor = stage.getWriteFloor();
                stage.setTransformJournal("/Mover", 0, 0, 0, intermediateFloor, intermediateFloor + 1, true);
            }
            stage.setWorldPose("/Marker", offset, 2, 0);
            // Unknown publications must force normal scene discovery.
            if (index == 3)
            {
                stage.edit(
                    [](Stage& each)
                    {
                        usd::setPrimAttributeValues(each.getStageId(), { "/Marker" }, "size",
                                                    isaacsim::common::array::Array(std::vector<double>{ 1.0 }));
                    });
            }
            const auto floor = stage.getWriteFloor();
            stage.setTransformJournal("/Mover", -offset, 0, 0, floor, floor + 1, true);
            auto physicsWorld = stage.main().getWorld().read("/Mover", "omni:fabric:worldMatrix", floor + 1);
            REQUIRE(physicsWorld);
            const auto physicsX = std::get<isaacsim::common::array::Array>(physicsWorld.getValue().getStorage())
                                      .flatten()
                                      .get<std::vector<double>>()[12];
            CAPTURE(physicsX);
            CHECK(physicsX == -offset);
            const auto actual = renderer.render();
            const auto expected = stage.renderFresh();
            CAPTURE(index);
            CAPTURE(getForegroundCentroidX(actual));
            CAPTURE(getForegroundCentroidX(expected));
            REQUIRE(actual.size() == expected.size());
            CHECK(std::memcmp(actual.data(), expected.data(), actual.size()) == 0);
        }
    }

    TEST_CASE("Camera navigation remains coherent across physics journal frames")
    {
        namespace usd = isaacsim::usd::ovstage;
        bool moveAncestor = false;
        SUBCASE("Camera local transform")
        {
        }
        SUBCASE("Camera-only ancestor transform")
        {
            moveAncestor = true;
        }
        std::string suffix = g_kSceneSuffix;
        if (moveAncestor)
        {
            const std::string cameraDefinition = "def Camera \"Camera\"";
            suffix.replace(suffix.find(cameraDefinition), cameraDefinition.size(),
                           "def Xform \"CameraRig\" { " + cameraDefinition);
            suffix.insert(suffix.find("def RenderVar"), "}\n");
            suffix.replace(suffix.find("</Camera>"), std::strlen("</Camera>"), "</CameraRig/Camera>");
        }
        TwinStage stage("#usda 1.0\n" + std::string(R"usda(
def Xform "Mover" {
    def Cube "Cube" {
        double size = 1
    }
}
)usda") + suffix);
        ProductRenderer renderer(stage.main());
        renderer.render();
        for (int index = 0; index < 8; ++index)
        {
            // Establish physics routes, start navigation, pause it, and resume it. A paused camera must keep its
            // latest pose even though subsequent journals only contain the moving body.
            if ((index >= 1 && index <= 3) || index == 6)
            {
                stage.setWorldPose(
                    moveAncestor ? "/CameraRig" : "/Camera", index == 6 ? 0.0 : 1.0, 0, moveAncestor ? 0.0 : 10.0);
            }
            if (index == 7)
            {
                // A non-transform edit still needs full discovery after the incremental physics frames.
                stage.edit(
                    [](Stage& each)
                    {
                        usd::setPrimAttributeValues(each.getStageId(), { "/Mover/Cube" }, "size",
                                                    isaacsim::common::array::Array(std::vector<double>{ 2.0 }));
                    });
            }
            const auto floor = stage.getWriteFloor();
            stage.setTransformJournal("/Mover", index % 2 ? -0.5 : 0.5, 0, 0, floor, floor + 1, true);
            const auto actual = renderer.render();
            const auto expected = stage.renderFresh();
            CAPTURE(index);
            CAPTURE(moveAncestor);
            REQUIRE(actual.size() == expected.size());
            CHECK(std::memcmp(actual.data(), expected.data(), actual.size()) == 0);
        }
    }

    // Known gap: a prim added and posed in the same window renders at the origin on the incremental path.
    TEST_CASE("Sparse physics journals preserve authored edits across scheduler gaps" * doctest::should_fail())
    {
        namespace usd = isaacsim::usd::ovstage;
        using isaacsim::common::array::Array;
        TwinStage stage("#usda 1.0\n" + std::string(R"usda(
def Xform "Mover" {
    def Cube "Cube" {
        double size = 1
        color3f[] primvars:displayColor = [(1, 1, 1)]
        matrix4d xformOp:transform = ((1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0), (0.75, 0, 0, 1))
        uniform token[] xformOpOrder = ["xformOp:transform"]
    }
}
def Cube "Marker" {
    double size = 0.5
    double3 xformOp:translate = (0, 2, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
)usda") + g_kSceneSuffix);
        ProductRenderer renderer(stage.main());
        renderer.render();

        const auto compareWithFresh = [&]
        {
            const auto actual = renderer.render();
            const auto expected = stage.renderFresh();
            REQUIRE(actual.size() == expected.size());
            CHECK(std::memcmp(actual.data(), expected.data(), actual.size()) == 0);
            return std::vector<std::byte>(actual.data(), actual.data() + actual.size());
        };
        // Establish the driver route before sparse publications. The child's nonzero local offset detects
        // accidentally composing a route from an already-updated physics snapshot.
        stage.setTransformJournal("/Mover", -0.5, 0, 0, 1, 2, true);
        compareWithFresh();

        const auto publishPhysics = [&](double x)
        {
            const auto floor = stage.getWriteFloor();
            // OVStage derives the child's world from the published pose, so no stale descendant world is written.
            stage.setTransformJournal("/Mover", x, 0, 0, floor, floor + 20000000, true);
        };
        for (int index = 0; index < 12; ++index)
        {
            CAPTURE(index);
            // Two simulation updates per displayed frame; the latest journal's base is newer than the
            // renderer's snapshot. Empty ordinal space is much larger than the old bounded scan window.
            publishPhysics(index % 2 ? -1.0 : 1.0);
            if (index == 0)
            {
                stage.setWorldPose("/Camera", 0.5 * (index + 1), 0, 10);
            }
            if (index < 2)
            {
                stage.setWorldPose("/Marker", index % 2 ? -1.5 : 1.5, 2, 0);
            }
            // Public pose setters also publish Fabric aliases. Coherent independent aliases may join the
            // physics batch; mismatched values or authority ordinals must retain normal scene discovery.
            // Unsupported edits between publications must remain visible even when the latest journal
            // starts after them.
            if (index == 4)
            {
                stage.edit(
                    [](Stage& each)
                    {
                        CHECK(usd::setPrimAttributeValues(each.getStageId(), { "/Mover/Cube" }, "size",
                                                          Array(std::vector<double>{ 1.5 })) == std::vector<bool>{ true });
                    });
            }
            if (index == 5)
            {
                stage.edit(
                    [](Stage& each)
                    {
                        CHECK(usd::setPrimAttributeValues(each.getStageId(), { "/Mover/Cube" }, "primvars:displayColor",
                                                          Array(std::vector<std::vector<float>>{ { 1, 0, 0 } })) ==
                              std::vector<bool>{ true });
                    });
            }
            if (index == 6)
            {
                stage.edit([](Stage& each) { usd::definePrim(each.getStageId(), "/Added", "Cube"); });
                stage.setWorldPose("/Added", 0, -2, 0);
            }
            if (index == 7)
            {
                const auto floor = stage.getWriteFloor();
                stage.setTranslation("/Mover/Cube", "xformOp:transform", -0.75, 0, 0, floor + 1);
            }
            if (index == 9)
            {
                const auto floor = stage.getWriteFloor();
                // A world alias older than its local input cannot prove that it was composed from that input.
                stage.setTranslation("/Marker", "worldMatrix", 1.2, 2, 0, floor + 1, false);
                stage.setTranslation("/Marker", "omni:xform", 1.2, 2, 0, floor + 2, false);
                stage.setTranslation("/Marker", "omni:fabric:localMatrix", 1.2, 2, 0, floor + 2);
            }
            if (index == 10)
            {
                stage.setWorldPose("/Marker", 1.2, 2, 0);
                const auto floor = stage.getWriteFloor();
                // Local aliases must represent the same write, even when their matrix values are identical.
                stage.setTranslation("/Marker", "localMatrix", 1.2, 2, 0, floor + 1);
            }
            if (index == 11)
            {
                const auto floor = stage.getWriteFloor();
                // Equal ordinals do not excuse a world alias that disagrees with the authored local pose.
                stage.setTranslation("/Marker", "omni:xform", 1.2, 2, 0, floor + 1, false);
                stage.setTranslation("/Marker", "omni:fabric:localMatrix", 1.2, 2, 0, floor + 1, false);
                stage.setTranslation("/Marker", "worldMatrix", -1.2, 2, 0, floor + 1);
            }
            publishPhysics(index % 2 ? 0.5 : -0.5);
            if (index == 8)
            {
                // A newer authored body pose wins over the journal's physics pose.
                stage.setWorldPose("/Mover", 2, 0, 0);
            }
            const auto physicsPixels = compareWithFresh();
            if (index == 2)
            {
                // Keep an owned copy of the frame already verified against a fresh renderer. Advancing the
                // floor or publishing output cannot change it. Reusing those verified pixels also asserts
                // that neither kind of publication advances the displayed physics state.
                const auto compareUnchanged = [&]
                {
                    const auto actual = renderer.render();
                    REQUIRE(actual.size() == physicsPixels.size());
                    CHECK(std::memcmp(actual.data(), physicsPixels.data(), actual.size()) == 0);
                };
                // A scheduler advances without a new physics step. It must retain the resident journal
                // result, and the next physics frame must still use the established routes.
                const auto floor = stage.getWriteFloor();
                stage.advanceWriteFloor(floor + 20000000);
                compareUnchanged();

                // Publishing the rendered product's retained pixels and metadata also leaves scene inputs
                // unchanged. Both output columns must be recognized without refreshing the scene.
                const auto outputOrdinal = floor + 40000000;
                const auto pixels = Array(std::vector<uint8_t>(128 * 128 * 4)).reshape({ 1, 128, 128, 4 });
                stage.edit(
                    [&](Stage& each)
                    {
                        const auto publication = isaacsim::common::frames::frameValues(
                            pixels, static_cast<uint64_t>(each.getStageId()), floor, outputOrdinal, 0);
                        REQUIRE(isaacsim::common::frames::publishFrame(
                            each.getWorld(), "/Color", "/Product", publication, outputOrdinal));
                        REQUIRE(each.getWorld().advanceWriteFloor(outputOrdinal));
                    });
                compareUnchanged();
            }
        }
    }

    TEST_CASE("Authored poses remain incremental between physics journal activations")
    {
        bool shiftedRenderOrdinal = false;
        SUBCASE("Journal and renderer share an ordinal")
        {
        }
        SUBCASE("Renderer follows the journal by four scheduler ordinals")
        {
            shiftedRenderOrdinal = true;
        }
        TwinStage stage("#usda 1.0\n" + std::string(R"usda(
def Xform "Mover" {
    def Cube "Cube" {
        double size = 1
    }
}
def Cube "Marker" {
    double size = 0.5
    double3 xformOp:translate = (0, 2, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
def Cube "RawMarker" {
    double size = 0.5
    double3 xformOp:translate = (0, -2, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
)usda") + g_kSceneSuffix);
        ProductRenderer renderer(stage.main());
        renderer.render();
        const auto compareWithFresh = [&]
        {
            const auto actual = renderer.render();
            const auto expected = stage.renderFresh();
            REQUIRE(actual.size() == expected.size());
            CHECK(std::memcmp(actual.data(), expected.data(), actual.size()) == 0);
        };
        const auto publishPhysics = [&](double x)
        {
            const auto floor = stage.getWriteFloor();
            const auto physicsOrdinal = floor + 20000000;
            stage.setTransformJournal("/Mover", x, 0, 0, floor, physicsOrdinal, true);
            // A shifted fixed-rate activation can render after physics has sealed its journal.
            // Every publication is new to this renderer, even though it predates the render ordinal.
            if (shiftedRenderOrdinal)
            {
                stage.advanceWriteFloor(physicsOrdinal + 4);
            }
        };
        publishPhysics(-0.5);
        compareWithFresh();

        // These renders occur before the next physics activation. A retained journal must not hide
        // independent authoring, and a change in the authored route set must not rebuild the scene.
        stage.setWorldPose("/Marker", 1.5, 2, 0);
        stage.setWorldPose("/Camera", 0.5, 0, 10);
        compareWithFresh();
        stage.setWorldPose("/Marker", -1.5, 2, 0);
        compareWithFresh();
        stage.setWorldPose("/Camera", -0.5, 0, 10);
        compareWithFresh();
        publishPhysics(0.5);
        compareWithFresh();

        // The follow-target controller publishes canonical local transforms directly through its
        // activation view. Exercise that spelling as well as the public pose setter's aliases.
        auto floor = stage.getWriteFloor();
        stage.setTranslation("/RawMarker", "omni:xform", 0.5, -2, 0, floor + 20000000);
        compareWithFresh();
        floor = stage.getWriteFloor();
        stage.setTranslation("/RawMarker", "omni:xform", -0.5, -2, 0, floor + 20000000);
        publishPhysics(-0.5);
        compareWithFresh();
        publishPhysics(0.5);
        compareWithFresh();
        stage.setWorldPose("/Marker", 1.5, 2, 0);
        compareWithFresh();

        // This journal has not been rendered yet. Its newer authored tail must join the physics
        // update, so validation must inspect changes through the render ordinal, beyond the journal.
        publishPhysics(-0.5);
        stage.setWorldPose("/Marker", -1, 2, 0);
        stage.setWorldPose("/Camera", 0.25, 0, 10);
        compareWithFresh();
    }

    TEST_CASE("Unsupported authored edits between physics activations retain full discovery")
    {
        namespace usd = isaacsim::usd::ovstage;
        using isaacsim::common::array::Array;
        using isaacsim::common::interfaces::Values;
        enum class Edit
        {
            eMaterial,
            eTopology,
            ePhysicsDescendant,
            eResetStack,
            eAliasValues,
            eAliasOrdinals
        };
        Edit edit = Edit::eMaterial;
        SUBCASE("Material")
        {
            edit = Edit::eMaterial;
        }
        SUBCASE("Topology")
        {
            edit = Edit::eTopology;
        }
        SUBCASE("Local transform below a physics driver")
        {
            edit = Edit::ePhysicsDescendant;
        }
        SUBCASE("Reset stack below a physics driver")
        {
            edit = Edit::eResetStack;
        }
        SUBCASE("Incoherent alias values")
        {
            edit = Edit::eAliasValues;
        }
        SUBCASE("Incoherent alias ordinals")
        {
            edit = Edit::eAliasOrdinals;
        }
        TwinStage stage("#usda 1.0\n" + std::string(R"usda(
def Xform "Mover" {
    def Cube "Cube" {
        double size = 1
        color3f[] primvars:displayColor = [(1, 1, 1)]
    }
}
def Cube "Marker" {
    double size = 0.5
    double3 xformOp:translate = (0, 2, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
)usda") + g_kSceneSuffix);
        ProductRenderer renderer(stage.main());
        renderer.render();
        stage.setTransformJournal("/Mover", -0.5, 0, 0, 1, 2, true);
        renderer.render();

        // The successful journal left the mirror stale. An unsupported edit must discover the scene
        // before rendering, even though physics has not published another journal.
        const auto ordinal = stage.getWriteFloor() + 20000000;
        stage.advanceWriteFloor(ordinal);
        switch (edit)
        {
        case Edit::eMaterial:
            stage.edit(
                [](Stage& each)
                {
                    REQUIRE(usd::setPrimAttributeValues(each.getStageId(), { "/Mover/Cube" }, "primvars:displayColor",
                                                        Array(std::vector<std::vector<float>>{ { 1, 0, 0 } })) ==
                            std::vector<bool>{ true });
                });
            break;
        case Edit::eTopology:
            stage.edit([](Stage& each) { usd::definePrim(each.getStageId(), "/Added", "Cube"); });
            stage.setWorldPose("/Added", 0, -2, 0);
            break;
        case Edit::ePhysicsDescendant:
            stage.setTranslation("/Mover/Cube", "omni:xform", 1, 0, 0, ordinal + 1);
            break;
        case Edit::eResetStack:
            stage.setResetXformStack("/Mover/Cube", true, ordinal + 1, false);
            stage.advanceWriteFloor(ordinal + 1);
            break;
        case Edit::eAliasValues:
            stage.setTranslation("/Marker", "omni:xform", 1, 2, 0, ordinal + 1, false);
            stage.setTranslation("/Marker", "omni:fabric:localMatrix", 1, 2, 0, ordinal + 1, false);
            stage.setTranslation("/Marker", "worldMatrix", -1, 2, 0, ordinal + 1);
            break;
        case Edit::eAliasOrdinals:
            stage.setTranslation("/Marker", "omni:xform", 1, 2, 0, ordinal + 1, false);
            // Fabric's local alias can restamp the canonical column too. Use the independent alias
            // so these two equal values really retain different authority ordinals.
            stage.setTranslation("/Marker", "localMatrix", 1, 2, 0, ordinal + 2);
            break;
        }
        const auto actual = renderer.render();
        const auto expected = stage.renderFresh();
        REQUIRE(actual.size() == expected.size());
        CHECK(std::memcmp(actual.data(), expected.data(), actual.size()) == 0);
    }

    TEST_CASE("Sparse journals combine coherent canonical transform aliases")
    {
        namespace usd = isaacsim::usd::ovstage;
        TwinStage stage("#usda 1.0\n" + std::string(R"usda(
def Xform "Mover" {
    def Cube "Cube" {
        double size = 1
    }
}
def Xform "MarkerRig" {
    def Cube "Marker" {
        double size = 0.5
        double3 xformOp:translate = (0, 2, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
}
)usda") + g_kSceneSuffix);
        ProductRenderer renderer(stage.main());
        renderer.render();
        for (int index = 0; index < 7; ++index)
        {
            CAPTURE(index);
            auto floor = stage.getWriteFloor();
            stage.setTransformJournal("/Mover", 0, 0, 0, floor, floor + 20000000, true);
            floor = stage.getWriteFloor();
            if (index == 4)
            {
                // A later ancestor edit must see retained alias ordinals and compose the same pose as a cold pull.
                stage.setTranslation("/MarkerRig", "omni:xform", 1, 0, 0, floor + 1);
                floor = stage.getWriteFloor();
            }
            const double offset = index % 2 ? 1.0 : -1.0;
            const double parentOffset = index >= 4 ? 1.0 : 0.0;
            stage.setTranslation("/MarkerRig/Marker", "omni:xform", offset, 2, 0, floor + 1, false);
            stage.setTranslation("/MarkerRig/Marker", "omni:fabric:localMatrix", offset, 2, 0, floor + 1, false);
            // The native hierarchy may stamp its derived world after the canonical local write.
            stage.setTranslation("/MarkerRig/Marker", "worldMatrix", offset + parentOffset, 2, 0, floor + 2, false);
            stage.setTranslation("/MarkerRig/Marker", "omni:fabric:worldMatrix", offset + parentOffset, 2, 0, floor + 2);
            stage.setTransformJournal("/Mover", -offset, 0, 0, floor + 2, floor + 20000000, true);
            if (index == 5)
            {
                stage.edit([](Stage& each)
                           { REQUIRE(usd::removePrimAttribute(each.getStageId(), "/MarkerRig/Marker", "worldMatrix")); });
            }
            const auto actual = renderer.render();
            const auto expected = stage.renderFresh();
            REQUIRE(actual.size() == expected.size());
            CHECK(std::memcmp(actual.data(), expected.data(), actual.size()) == 0);
        }
    }

    TEST_CASE("Journal descendants respect reset boundaries and authored changes")
    {
        TwinStage stage("#usda 1.0\n" + std::string(R"usda(
def Xform "Mover" {
    def Cube "Cube" {
        double size = 1
        double3 xformOp:translate = (0.75, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
    def Xform "Reset" {
        custom bool omni:resetXformStack = true
        double3 xformOp:translate = (0, 2, 0)
        uniform token[] xformOpOrder = ["!resetXformStack!", "xformOp:translate"]
        def Cube "Cube" {
            double size = 0.5
        }
    }
}
def Cube "Marker" {
    double size = 0.5
    double3 xformOp:translate = (0, -2, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
)usda") + g_kSceneSuffix);
        ProductRenderer renderer(stage.main());
        renderer.render();
        const auto compareWithFresh = [&]
        {
            const auto actual = renderer.render();
            const auto expected = stage.renderFresh();
            REQUIRE(actual.size() == expected.size());
            CHECK(std::memcmp(actual.data(), expected.data(), actual.size()) == 0);
        };
        stage.setTransformJournal("/Mover", -0.5, 0, 0, 1, 2, true);
        compareWithFresh();
        for (int index = 0; index < 7; ++index)
        {
            CAPTURE(index);
            auto floor = stage.getWriteFloor();
            stage.setTransformJournal("/Mover", 0, 0, 0, floor, floor + 20000000, true);
            floor = stage.getWriteFloor();
            if (index == 2)
            {
                stage.setTranslation("/Mover/Cube", "omni:xform", -0.75, 0, 0, floor + 1);
            }
            if (index == 3)
            {
                // World matrices are derived output: an edit authors the local transform.
                stage.setTranslation("/Marker", "omni:xform", 1, -2, 0, floor + 1);
            }
            if (index == 5)
            {
                stage.setResetXformStack("/Mover/Reset", false, floor + 1, false);
                stage.advanceWriteFloor(floor + 1);
            }
            floor = stage.getWriteFloor();
            const auto ordinal = floor + 20000000;
            if (index == 4)
            {
                // A local transform below a reset boundary is its world pose, even at the journal ordinal.
                stage.setTranslation("/Mover/Reset", "omni:xform", -1, 2, 0, ordinal, false);
            }
            stage.setTransformJournal("/Mover", index % 2 ? 0.5 : -0.5, 0, 0, floor, ordinal, true);
            compareWithFresh();
        }
    }

    TEST_CASE("Mixed camera hierarchies stay incremental and match a full rebuild")
    {
        std::string dependency;
        SUBCASE("Camera shares an ancestor with geometry")
        {
            dependency = "def Cube \"Dependency\" {\n double size = 0.5\n}\n";
        }
        SUBCASE("Camera shares an ancestor with a light")
        {
            // A local light, so that a light left behind by the rig would change the image.
            dependency =
                "def SphereLight \"Dependency\" {\n float inputs:intensity = 30000\n double3 xformOp:translate = "
                "(0, 0, 3)\n uniform token[] xformOpOrder = [\"xformOp:translate\"]\n}\n";
        }
        SUBCASE("Camera shares an ancestor with another prim type")
        {
            dependency = "def Skeleton \"Dependency\" {}";
        }
        std::string suffix = g_kSceneSuffix;
        const std::string cameraDefinition = "def Camera \"Camera\"";
        suffix.replace(
            suffix.find(cameraDefinition), cameraDefinition.size(), "def Xform \"CameraRig\" { " + cameraDefinition);
        suffix.insert(suffix.find("def RenderVar"), dependency + "\n}\n");
        suffix.replace(suffix.find("</Camera>"), std::strlen("</Camera>"), "</CameraRig/Camera>");
        TwinStage stage("#usda 1.0\n" + std::string(R"usda(
def Xform "Mover" {
    def Cube "Cube" {
        double size = 1
    }
}
)usda") + suffix);
        ProductRenderer renderer(stage.main());
        renderer.render();
        auto floor = stage.getWriteFloor();
        stage.setTransformJournal("/Mover", 0, 0, 0, floor, floor + 1, true);
        renderer.render();
        for (const double offset : { 0.5, -0.5, 0.0 })
        {
            stage.setWorldPose("/CameraRig", offset, 0, 0);
            floor = stage.getWriteFloor();
            stage.setTransformJournal("/Mover", -offset, 0, 0, floor, floor + 1, true);
            const auto actual = renderer.render();
            const auto expected = stage.renderFresh();
            CAPTURE(dependency);
            CAPTURE(offset);
            REQUIRE(actual.size() == expected.size());
            CHECK(std::memcmp(actual.data(), expected.data(), actual.size()) == 0);
        }
    }

    TEST_CASE("Transform range frames match a full rebuild across nested edits, a reset and an added prim")
    {
        namespace usd = isaacsim::usd::ovstage;
        TwinStage stage("#usda 1.0\n" + std::string(R"usda(
def Xform "Parent" {
    def Cube "Child" {
        color3f[] primvars:displayColor = [(1, 1, 1)]
        double size = 1
    }
    def Xform "Reset" {
        double3 xformOp:translate = (0, -1.5, 0)
        uniform token[] xformOpOrder = ["!resetXformStack!", "xformOp:translate"]
        def Cube "Grandchild" {
            color3f[] primvars:displayColor = [(1, 1, 1)]
            double size = 0.5
        }
    }
}
)usda") + g_kSceneSuffix);
        const auto next = [&] { return stage.getWriteFloor() + 1; };
        const auto matchesFullRebuild = [&](const Frame& actual)
        {
            const auto expected = stage.renderFresh();
            REQUIRE(actual.size() == expected.size());
            CHECK(std::memcmp(actual.data(), expected.data(), actual.size()) == 0);
        };
        ProductRenderer renderer(stage.main());
        renderer.render();

        // Without a transform journal, a frame applies its window from the stage's history or, when the window is
        // ambiguous, reads the scene again; either must match a full rebuild. A parent and its child change in one
        // window; the reset subtree below the parent keeps its place.
        auto ordinal = next();
        stage.setTranslation("/Parent", "omni:xform", 1, 0, 0, ordinal, false);
        stage.setTranslation("/Parent/Child", "omni:xform", 0, 1, 0, ordinal);
        matchesFullRebuild(renderer.render());
        stage.setTranslation("/Parent/Reset", "omni:xform", -1, -1, 0, next());
        matchesFullRebuild(renderer.render());

        // A prim added between windows is read whole once; the next window moves it alone, from the change window.
        stage.edit([](Stage& each) { usd::definePrim(each.getStageId(), "/Added", "Cube"); });
        stage.setWorldPose("/Added", 0, 2, 0);
        matchesFullRebuild(renderer.render());
        stage.setTranslation("/Added", "omni:xform", -2, 2, 0, next());
        matchesFullRebuild(renderer.render());
        ordinal = next();
        stage.setTranslation("/Parent", "omni:xform", -1, 0, 0, ordinal, false);
        stage.setTranslation("/Added", "omni:xform", 2, -2, 0, ordinal);
        matchesFullRebuild(renderer.render());
    }

    TEST_CASE("A window that moves a parent and then its children matches a full rebuild")
    {
        TwinStage stage("#usda 1.0\n" + std::string(R"usda(
def Xform "Mover" {
    def Cube "A" {
        color3f[] primvars:displayColor = [(1, 1, 1)]
        double size = 1
    }
    def Cube "B" {
        color3f[] primvars:displayColor = [(1, 1, 1)]
        double size = 0.5
    }
}
)usda") + g_kSceneSuffix);
        const auto next = [&] { return stage.getWriteFloor() + 1; };
        ProductRenderer renderer(stage.main());
        renderer.render();
        // Every prim has its pose columns before the window, so the window can change them. The body publishes a
        // physics pose; its children keep local transforms that compose below it.
        const auto warm = next();
        for (const char* path : { "/Mover/A", "/Mover/B" })
        {
            stage.setTranslation(path, "omni:xform", 0, 0, 0, warm, false);
            stage.setResetXformStack(path, false, warm, false);
        }
        stage.setPhysicsPose("/Mover", 0, 0, 0, warm);
        const Frame& warmFrame = renderer.render();
        const std::vector<std::byte> warmPixels(warmFrame.data(), warmFrame.data() + warmFrame.size());

        // A range read stamps an attribute's changed cells with its newest ordinal in the window, and a column that
        // first appears in a window cannot be read from it; the warm-up above gives every prim its pose columns.
        SUBCASE("The parent's pose, then each child's local")
        {
            stage.setTranslation("/Mover", "omni:xform", 1, 0.5, 0, next());
            stage.setTranslation("/Mover/A", "omni:xform", -0.5, 0, 0, next());
            stage.setTranslation("/Mover/B", "omni:xform", 0.5, -0.5, 0, next());
        }
        SUBCASE("The parent's pose alone")
        {
            // Only the parent's rows are in the window; OVStage derives its children's worlds, which the frame applies.
            stage.setPhysicsPose("/Mover", 1, 0.5, 0, next());
        }
        SUBCASE("The parent's pose, then each child's")
        {
            // The children's newer physics poses and their moved parent are all in the window, which the frame applies.
            stage.setPhysicsPose("/Mover", 1, 0.5, 0, next());
            const auto children = next();
            stage.setPhysicsPose("/Mover/A", -0.5, 0, 0, children, false);
            stage.setPhysicsPose("/Mover/B", 0.5, -0.5, 0, children);
        }
        const Frame actual = renderer.render();
        // Every subcase moves the children, so the window must change the frame.
        REQUIRE(actual.size() == warmPixels.size());
        CHECK(std::memcmp(actual.data(), warmPixels.data(), actual.size()) != 0);
        const Frame expected = stage.renderFresh();
        REQUIRE(actual.size() == expected.size());
        CHECK(std::memcmp(actual.data(), expected.data(), actual.size()) == 0);
    }

    TEST_CASE("A full rebuild preserves a teleport newer than the physics journal")
    {
        namespace usd = isaacsim::usd::ovstage;
        bool shiftedRenderOrdinal = false;
        SUBCASE("Journal and renderer share an ordinal")
        {
        }
        SUBCASE("Renderer follows the journal by four scheduler ordinals")
        {
            shiftedRenderOrdinal = true;
        }
        TwinStage stage("#usda 1.0\n" + std::string(R"usda(
def Xform "Mover" {
    def Cube "Cube" {
        double size = 1
    }
}
)usda") + g_kSceneSuffix);
        ProductRenderer renderer(stage.main());
        renderer.render();
        stage.setTransformJournal("/Mover", -2, 0, 0, 1, 2, true);
        if (shiftedRenderOrdinal)
        {
            stage.advanceWriteFloor(6);
        }
        const auto before = getForegroundCentroidX(renderer.render());
        stage.setWorldPose("/Mover", 2, 0, 0);
        stage.edit([](Stage& each) { usd::definePrim(each.getStageId(), "/Added", "Xform"); });
        const auto actual = renderer.render();
        const auto after = getForegroundCentroidX(actual);
        CHECK(after > before + 20);
        const auto expected = stage.renderFresh();
        REQUIRE(actual.size() == expected.size());
        CHECK(std::memcmp(actual.data(), expected.data(), actual.size()) == 0);
    }

    TEST_CASE("Descendant poses after physics journals preserve newer authority")
    {
        bool sameValue = false;
        SUBCASE("New pose")
        {
        }
        SUBCASE("Same world through a new pose")
        {
            sameValue = true;
        }
        TwinStage stage("#usda 1.0\n" + std::string(R"usda(
def Xform "Mover" {
    def Cube "Cube" {
        double size = 1
        double3 xformOp:translate = (0.75, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
}
)usda") + g_kSceneSuffix);
        ProductRenderer renderer(stage.main());
        renderer.render();
        stage.setTransformJournal("/Mover", sameValue ? -0.5 : -1.0, 0, 0, 1, 2, true);
        const auto physicsFrame = renderer.render();
        const double before = getForegroundCentroidX(physicsFrame);
        const std::vector<std::byte> physicsPixels(physicsFrame.data(), physicsFrame.data() + physicsFrame.size());

        // No new journal follows this pose. A different world is newer authority; the current world (-0.5 + 0.75)
        // must retain the resident physics result.
        stage.setPhysicsPose("/Mover/Cube", sameValue ? 0.25 : 2.0, 0, 0, 3);
        const auto actual = renderer.render();
        if (sameValue)
        {
            REQUIRE(actual.size() == physicsPixels.size());
            CHECK(std::memcmp(actual.data(), physicsPixels.data(), actual.size()) == 0);
        }
        else
        {
            // An independent movement assertion catches the cold and warm paths agreeing on a stale pose.
            CHECK(getForegroundCentroidX(actual) > before + 20);
        }
        const auto expected = stage.renderFresh();
        REQUIRE(actual.size() == expected.size());
        CHECK(std::memcmp(actual.data(), expected.data(), actual.size()) == 0);
    }

    TEST_CASE("Moves descendants when a producer's first transform journal is not continuous")
    {
        Stage stage("#usda 1.0\n" + std::string(R"usda(
def Xform "Mover"
{
    double3 xformOp:translate = (-2, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]

    def Cube "Cube"
    {
        color3f[] primvars:displayColor = [(1, 1, 1)]
        double size = 1
    }
}
)usda") + g_kSceneSuffix);
        ProductRenderer renderer(stage);

        const double initialCentroid = getForegroundCentroidX(renderer.render());
        // An older producer writes only the moving body's world matrix. A journal based after the last rendered ordinal
        // cannot be replayed, so the new journal prim must not force a resync that keeps the Cube's populated world.
        stage.setTranslation("/Mover", "worldMatrix", 2.0, 0.0, 0.0, 2);
        stage.setTransformJournal("/Mover", 2.0, 0.0, 0.0, 2, 3);
        const double movedCentroid = getForegroundCentroidX(renderer.render());
        // A later window without a journal still composes the Cube below the moved body.
        stage.setTranslation("/Mover", "worldMatrix", -2.0, 0.0, 0.0, 4);
        const double returnedCentroid = getForegroundCentroidX(renderer.render());

        CAPTURE(initialCentroid);
        CAPTURE(movedCentroid);
        CAPTURE(returnedCentroid);
        CHECK_UNARY(movedCentroid > initialCentroid + 20.0);
        CHECK_UNARY(std::fabs(returnedCentroid - initialCentroid) < 1.0);
    }
}

// Values written before the timeline starts keep negative native ordinals: newer than populated values
// (OVSTAGE_ORDINAL_MIN) and older than every timeline write.
TEST_SUITE("isaacsim.rendering.lite.gl baseline ordinals")
{
    TEST_CASE("A baseline instance proxy pose newer than its populated prototype local places the proxy")
    {
        constexpr ovstage_ordinal_t baselineOrdinal = -10;
        const std::string scene = "#usda 1.0\n" + std::string(g_kTwoInstanceScene) + g_kSceneSuffix;
        Stage populated(scene, baselineOrdinal);
        populated.seal(1);
        const double populatedCentroid = getForegroundCentroidX(ProductRenderer(populated).render());
        // A baseline producer moves one proxy after population, still before the timeline starts.
        Stage placed(scene, baselineOrdinal);
        placed.setPhysicsPose("/Left/Nested", 0.0, 0.0, 0.0, baselineOrdinal + 5);
        placed.seal(1);
        const double placedCentroid = getForegroundCentroidX(ProductRenderer(placed).render());

        CAPTURE(populatedCentroid);
        CAPTURE(placedCentroid);
        CHECK_UNARY(placedCentroid > populatedCentroid + 5.0);
    }

    TEST_CASE("A baseline pose newer than its populated local places the prim")
    {
        constexpr ovstage_ordinal_t baselineOrdinal = -10;
        const std::string scene = "#usda 1.0\n" + std::string(g_kTwoInstanceScene) + g_kSceneSuffix;
        Stage populated(scene, baselineOrdinal);
        populated.seal(1);
        const double populatedCentroid = getForegroundCentroidX(ProductRenderer(populated).render());
        // A baseline producer moves one instance after population, still before the timeline starts.
        Stage placed(scene, baselineOrdinal);
        placed.setPhysicsPose("/Left", 0.0, 0.0, 0.0, baselineOrdinal + 5);
        placed.seal(1);
        const double placedCentroid = getForegroundCentroidX(ProductRenderer(placed).render());

        CAPTURE(populatedCentroid);
        CAPTURE(placedCentroid);
        CHECK_UNARY(placedCentroid > populatedCentroid + 5.0);
    }
}

TEST_SUITE("isaacsim.rendering.lite.gl camera visibility")
{
    TEST_CASE("Non-affine world matrices retain projected geometry outside their Cartesian bounds")
    {
        const Frame frame = renderScene(R"usda(
def Cube "Ground"
{
    double size = 1
    color3f[] primvars:displayColor = [(0.1, 0.1, 0.1)]
    double3 xformOp:translate = (0, 0, -1)
    double3 xformOp:scale = (60, 60, 0.2)
    uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]
}
def Cube "Cube"
{
    double size = 1
    color3f[] primvars:displayColor = [(0.9, 0.05, 0.05)]
    matrix4d xformOp:transform = ((10, 0, 0, 0), (0, 10, 0, 0), (0, 0, 10, 0), (40, 0, 10, 10))
    uniform token[] xformOpOrder = ["xformOp:transform"]
}
)usda");
        // GPU projection places this cube near (4, 0, 1), inside the view. Its affine-only cached box is off-camera.
        size_t redPixels = 0;
        for (size_t offset = 0; offset < frame.size(); offset += 4)
        {
            const int red = std::to_integer<int>(frame.rgba[offset]);
            const int green = std::to_integer<int>(frame.rgba[offset + 1]);
            const int blue = std::to_integer<int>(frame.rgba[offset + 2]);
            redPixels += red > green + 20 && red > blue + 20;
        }
        CHECK(redPixels > 20);
    }

    TEST_CASE("Off-camera meshes enter the image after object and camera movements")
    {
        TwinStage stage("#usda 1.0\n" + std::string(R"usda(
def Cube "Cube"
{
    color3f[] primvars:displayColor = [(1, 1, 1)]
    double size = 1
    double3 xformOp:translate = (8, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
)usda") + g_kSceneSuffix);
        ProductRenderer renderer(stage.main());
        const auto countForeground = [](const Frame& frame)
        {
            size_t count = 0;
            for (size_t offset = 0; offset < frame.size(); offset += 4)
            {
                count += std::to_integer<unsigned>(frame.rgba[offset]) > 30 ||
                         std::to_integer<unsigned>(frame.rgba[offset + 1]) > 30 ||
                         std::to_integer<unsigned>(frame.rgba[offset + 2]) > 30;
            }
            return count;
        };
        CHECK(countForeground(renderer.render()) == 0);
        stage.setTranslation("/Cube", "omni:xform", 0.0, 0.0, 0.0, 2);
        CHECK(countForeground(renderer.render()) > 100);
        stage.setTranslation("/Camera", "omni:xform", 8.0, 0.0, 10.0, 3);
        CHECK(countForeground(renderer.render()) == 0);
        stage.setTranslation("/Cube", "omni:xform", 8.0, 0.0, 0.0, 4);
        const Frame actual = renderer.render();
        CHECK(countForeground(actual) > 100);
        const Frame expected = stage.renderFresh();
        REQUIRE(actual.size() == expected.size());
        CHECK(std::memcmp(actual.data(), expected.data(), actual.size()) == 0);
    }

    TEST_CASE("A caster moved after an unchanged transform update shadows like a new renderer")
    {
        TwinStage stage("#usda 1.0\n" + std::string(R"usda(
def DistantLight "Sun"
{
    float inputs:intensity = 12000
    float3 xformOp:rotateXYZ = (35, 25, 0)
    uniform token[] xformOpOrder = ["xformOp:rotateXYZ"]
}
def Cube "Ground"
{
    color3f[] primvars:displayColor = [(0.25, 0.25, 0.25)]
    double size = 1
    double3 xformOp:translate = (0, 0, -0.1)
    double3 xformOp:scale = (30, 30, 0.2)
    uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]
}
def Cube "Caster"
{
    double size = 1
    double3 xformOp:translate = (4, -4, -5)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
)usda") + g_kSceneSuffix);
        ProductRenderer renderer(stage.main());
        renderer.render();
        // Rewriting the same pose leaves the shadow cache valid; the later move must still invalidate it.
        stage.setTranslation("/Caster", "omni:xform", 4.0, -4.0, -5.0, 2);
        const Frame unshadowed = renderer.render();
        stage.setTranslation("/Caster", "omni:xform", 4.0, -4.0, 5.0, 3);
        const Frame actual = renderer.render();
        const Frame expected = stage.renderFresh();
        REQUIRE(actual.size() == expected.size());
        REQUIRE(actual.size() == unshadowed.size());
        CHECK(std::memcmp(actual.data(), unshadowed.data(), actual.size()) != 0);
        CHECK(std::memcmp(actual.data(), expected.data(), actual.size()) == 0);
    }

    TEST_CASE("An off-camera caster shadows visible geometry")
    {
        const std::string scene = R"usda(
def DistantLight "Sun"
{
    float inputs:intensity = 12000
    float3 xformOp:rotateXYZ = (35, 25, 0)
    uniform token[] xformOpOrder = ["xformOp:rotateXYZ"]
}
def Cube "Ground"
{
    color3f[] primvars:displayColor = [(0.25, 0.25, 0.25)]
    double size = 1
    double3 xformOp:translate = (0, 0, -0.1)
    double3 xformOp:scale = (30, 30, 0.2)
    uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]
}
)usda";
        const auto renderCaster = [&](double height)
        {
            // A separate static stage keeps this test independent of transform-update and shadow-cache invalidation.
            return renderScene(scene + R"usda(
def Cube "Caster"
{
    double size = 1
    double3 xformOp:translate = (4, -4, )usda" +
                               std::to_string(height) + R"usda()
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
)usda");
        };
        const Frame unshadowed = renderCaster(-5);
        // At z=5 the caster is beyond the right and bottom planes. The sun projects its shadow near (1.7, -0.1, 0).
        const Frame shadowed = renderCaster(5);
        REQUIRE(shadowed.size() == unshadowed.size());
        size_t darkerPixels = 0;
        int maximumDimming = 0;
        for (size_t offset = 0; offset < shadowed.size(); offset += 4)
        {
            const int before = std::to_integer<int>(unshadowed.rgba[offset]) +
                               std::to_integer<int>(unshadowed.rgba[offset + 1]) +
                               std::to_integer<int>(unshadowed.rgba[offset + 2]);
            const int after = std::to_integer<int>(shadowed.rgba[offset]) +
                              std::to_integer<int>(shadowed.rgba[offset + 1]) +
                              std::to_integer<int>(shadowed.rgba[offset + 2]);
            maximumDimming = std::max(maximumDimming, before - after);
            darkerPixels += before - after > 60;
        }
        CAPTURE(maximumDimming);
        CHECK(darkerPixels > 20);
    }
}

TEST_SUITE("isaacsim.rendering.lite.gl stage input watermarks")
{
    TEST_CASE("Frames follow a clone with its edits and removal like a new renderer")
    {
        std::optional<ScopedEnvironment> largeScene;
        std::optional<uint32_t> contract;
        SUBCASE("complete stage notifications")
        {
            contract = OVR_STAGE_NOTIFICATIONS_COMPLETE;
        }
        SUBCASE("a large scene whose automatic contract trusts notifications")
        {
            largeScene.emplace("OVR_LARGE_SCENE", "1");
        }
        SUBCASE("incomplete stage notifications")
        {
            contract = OVR_STAGE_NOTIFICATIONS_INCOMPLETE;
        }
        bool updates = true;
        SUBCASE("after the standard update of each frame")
        {
        }
        // The steps read the stage input record themselves.
        SUBCASE("without standard updates")
        {
            updates = false;
        }
        TwinStage stage("#usda 1.0\n" + std::string(g_kJournalPlainScene) + g_kSceneSuffix);
        ProductRenderer renderer(stage.main());
        if (contract)
        {
            renderer.declareNotifications(*contract);
        }
        stage.recordStageInputs();
        renderer.renderUpdated();
        uint64_t ordinal = stage.getWriteFloor();
        // One frame: the edits at the next ordinal, sealed as a simulation seals them, then a render that must match a
        // new renderer's.
        const auto frame = [&](const auto& edits)
        {
            ++ordinal;
            stage.edit([&](Stage& each) { edits(each.getWorld()); });
            stage.seal(ordinal);
            const Frame rendered = updates ? renderer.renderUpdated() : renderer.render();
            const Frame expected = stage.renderFresh();
            REQUIRE(rendered.size() == expected.size());
            CHECK(std::memcmp(rendered.data(), expected.data(), rendered.size()) == 0);
        };
        const auto resize = [&](const std::string& path, double size)
        {
            return [&, path, size](isaacsim::usd::ovstage::WorldState& world)
            {
                REQUIRE(world.write(
                    path, "size",
                    isaacsim::common::interfaces::Values(isaacsim::common::array::Array(std::vector<double>{ size })),
                    ordinal));
            };
        };
        // The record's first appearance changes structure, and so does the world state's first value after it of an
        // attribute it did not write since; later frames that change only values are certified.
        frame(resize("/Body", 1.5));
        frame(resize("/Body", 1.25));
        frame(resize("/Body", 1.1));
        frame([&](isaacsim::usd::ovstage::WorldState& world) { REQUIRE(world.clone("/Body", { "/Clone" }, ordinal)); });
        // The clone's first value of an attribute changes structure; its next one is certified, and the renderer's
        // reads must cover the clone.
        frame(resize("/Clone", 2.0));
        frame(resize("/Clone", 2.5));
        frame([&](isaacsim::usd::ovstage::WorldState& world) { REQUIRE(world.removePrims({ "/Clone" }, ordinal)); });
        frame(resize("/Body", 1.0));
    }

    TEST_CASE("Journal windows that publish only world matrices render like a new renderer, verified or not")
    {
        // Frames that only the journal producer wrote take the journal step without its residual proof, which leaves
        // the retained locals of the bodies at their journal worlds while the stage keeps their older locals. A
        // verified journal step proves its window instead, so its complete reread matches what it retained.
        std::optional<ScopedEnvironment> verify;
        SUBCASE("unverified")
        {
        }
        SUBCASE("verified")
        {
            verify.emplace("OVR_VERIFY_JOURNAL", "1");
        }
        TwinStage stage("#usda 1.0\n" + std::string(g_kJournalCubesScene) + g_kSceneSuffix);
        ProductRenderer renderer(stage.main());
        JournalWindows windows(stage, renderer);
        const auto bodies = [](double x) -> std::vector<std::pair<std::string, std::array<double, 3>>> {
            return { { "/Left", { x - 1.0, 0.0, 0.0 } }, { "/Right", { 1.0 - x, x, 0.0 } } };
        };
        const auto check = [&](const Frame& rendered)
        {
            const Frame expected = stage.renderFresh();
            REQUIRE(rendered.size() == expected.size());
            CHECK(std::memcmp(rendered.data(), expected.data(), rendered.size()) == 0);
        };
        check(windows.render([&](uint64_t first) { windows.publish(bodies(-1.0), first); }));
        for (const double x : { -0.6, -0.2, 0.2 })
        {
            check(windows.render(
                [&](uint64_t first)
                {
                    windows.publishWorlds(bodies(x), first);
                    windows.publishWorlds(bodies(x + 0.1), first + 1);
                }));
        }
        // A value edit with the publication, then frames without one, read the window's changes.
        check(windows.render(
            [&](uint64_t first)
            {
                windows.publishWorlds(bodies(0.5), first);
                windows.recolor("/Other/Cube", first + 1, 0.0f, 1.0f);
            }));
        check(windows.render([&](uint64_t first) { windows.resizeOther(first); }));
        check(windows.render([&](uint64_t first) { windows.publishWorlds(bodies(0.8), first); }));
    }

    TEST_CASE("Frames follow a native instance's clone and its edits like a new renderer")
    {
        // A clone of an instance holder changes the native instance census; a frame whose record shows the structure
        // change reads the complete stage, and later frames read only what changed. Without direct publication the
        // clone's complete read diffs as a delta that changes the census, which then stays unproven until a full build.
        std::optional<ScopedEnvironment> directScene;
        SUBCASE("with direct publication")
        {
        }
        SUBCASE("without direct publication")
        {
            directScene.emplace("OVR_DIRECT_SCENE", "0");
        }
        std::optional<ScopedEnvironment> largeScene;
        std::optional<uint32_t> contract;
        SUBCASE("complete stage notifications")
        {
            contract = OVR_STAGE_NOTIFICATIONS_COMPLETE;
        }
        SUBCASE("a large scene whose automatic contract trusts notifications")
        {
            largeScene.emplace("OVR_LARGE_SCENE", "1");
        }
        SUBCASE("incomplete stage notifications")
        {
            contract = OVR_STAGE_NOTIFICATIONS_INCOMPLETE;
        }
        bool updates = true;
        SUBCASE("after the standard update of each frame")
        {
        }
        // The steps read the stage input record themselves.
        SUBCASE("without standard updates")
        {
            updates = false;
        }
        TwinStage stage("#usda 1.0\n" + std::string(g_kJournalBodyScene) + g_kSceneSuffix);
        ProductRenderer renderer(stage.main());
        if (contract)
        {
            renderer.declareNotifications(*contract);
        }
        stage.recordStageInputs();
        renderer.renderUpdated();
        uint64_t ordinal = stage.getWriteFloor();
        const auto frame = [&](const auto& edits)
        {
            ++ordinal;
            stage.edit([&](Stage& each) { edits(each.getWorld()); });
            stage.seal(ordinal);
            const Frame rendered = updates ? renderer.renderUpdated() : renderer.render();
            const Frame expected = stage.renderFresh();
            REQUIRE(rendered.size() == expected.size());
            CHECK(std::memcmp(rendered.data(), expected.data(), rendered.size()) == 0);
        };
        const auto move = [&](const std::string& path, double x, double y)
        {
            return [&, path, x, y](isaacsim::usd::ovstage::WorldState& world)
            {
                isaacsim::common::interfaces::Values local(
                    isaacsim::common::array::Array(std::vector<double>{ 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, x, y, 0, 1 })
                        .reshape(isaacsim::common::array::Shape{ 1, 16 }));
                local.setTypeName("matrix4d");
                REQUIRE(world.write(isaacsim::common::interfaces::Paths{ path }, "omni:xform", local, ordinal));
            };
        };
        frame(move("/Body", -2.0, -1.0));
        frame(move("/Body", -2.0, -0.5));
        frame([&](isaacsim::usd::ovstage::WorldState& world) { REQUIRE(world.clone("/Body", { "/Clone" }, ordinal)); });
        frame(move("/Clone", 2.0, -1.0));
        frame(move("/Clone", 2.0, 0.0));
        frame(move("/Body", -1.5, 0.0));
    }
}

namespace
{

// A kinematic body that keeps its stack, as physics publishes a body without a reset (a soft journal driver), with a
// cube and the product's camera riding on it, a parent whose descendants follow it, and a static cube.
constexpr const char* g_kRidingScene = R"usda(#usda 1.0
def Xform "Projectile"
{
    double3 xformOp:translate = (-2, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]

    def Cube "Cube"
    {
        color3f[] primvars:displayColor = [(1, 1, 1)]
        double size = 1
    }

    def Camera "Rider"
    {
        float2 clippingRange = (0.1, 1000)
        float focalLength = 18.147562
        float horizontalAperture = 20.955
        matrix4d xformOp:transform = ((1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0), (2, 0, 10, 1))
        uniform token[] xformOpOrder = ["xformOp:transform"]
    }
}

def Xform "Parent"
{
    double3 xformOp:translate = (0, 2, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]

    def Cube "Child"
    {
        color3f[] primvars:displayColor = [(0, 1, 0)]
        double size = 0.5
        double3 xformOp:translate = (1, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
}

def Cube "Static"
{
    color3f[] primvars:displayColor = [(1, 0, 0)]
    double size = 0.5
    double3 xformOp:translate = (0, -2, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}

def DistantLight "SceneLight"
{
    float inputs:intensity = 3000
}

def RenderVar "Color"
{
    uniform token dataType = "color4f"
    string sourceName = "LdrColor"
}

def RenderProduct "Product"
{
    rel camera = </Projectile/Rider>
    rel orderedVars = [</Color>]
    int2 resolution = (64, 64)
}
)usda";

using Poses = std::vector<std::pair<std::string, std::array<double, 3>>>;

/**
 * @brief One window after the write floor, sealed: @p kinematic bodies' omni:xform without a reset at its first
 * ordinal, then each of @p locals' omni:xform at an ordinal of its own, then @p bodies' resetting poses and a journal
 * listing the kinematic bodies and the bodies at their world translations, at the window's last ordinal.
 */
void publishWindow(TwinStage& stage, const Poses& kinematic, const Poses& bodies = {}, const Poses& locals = {})
{
    const auto floor = stage.getWriteFloor();
    auto ordinal = floor + 1;
    for (const auto& [path, t] : kinematic)
    {
        stage.setTranslation(path, "omni:xform", t[0], t[1], t[2], ordinal, false);
    }
    for (const auto& [path, t] : locals)
    {
        stage.setTranslation(path, "omni:xform", t[0], t[1], t[2], ++ordinal, false);
    }
    ++ordinal;
    for (const auto& [path, t] : bodies)
    {
        stage.setPhysicsPose(path, t[0], t[1], t[2], ordinal, false);
    }
    auto all = kinematic;
    all.insert(all.end(), bodies.begin(), bodies.end());
    stage.setTransformJournal(all, floor, ordinal);
}

// A body with a cube, an arm and a child that resets its stack, a marker, a pad whose only child resets its stack, and
// a kinematic body without a reset, under the shared camera.
constexpr const char* g_kArmScene = R"usda(
def Xform "Body"
{
    double3 xformOp:translate = (-2, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]

    def Cube "Cube"
    {
        color3f[] primvars:displayColor = [(1, 1, 1)]
        double size = 0.5
    }

    def Xform "Arm"
    {
        double3 xformOp:translate = (0, 1, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]

        def Cube "Hand"
        {
            color3f[] primvars:displayColor = [(0, 0, 1)]
            double size = 0.3
        }
    }

    def Cube "Resetting"
    {
        color3f[] primvars:displayColor = [(1, 1, 0)]
        double size = 0.3
        double3 xformOp:translate = (2, -2, 0)
        uniform token[] xformOpOrder = ["!resetXformStack!", "xformOp:translate"]
    }
}

def Cube "Marker"
{
    color3f[] primvars:displayColor = [(1, 0, 0)]
    double size = 0.5
    double3 xformOp:translate = (0, 2, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}

def Xform "Pad"
{
    double3 xformOp:translate = (0, -2, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]

    def Cube "Fixed"
    {
        color3f[] primvars:displayColor = [(1, 0, 1)]
        double size = 0.3
        double3 xformOp:translate = (3, -2, 0)
        uniform token[] xformOpOrder = ["!resetXformStack!", "xformOp:translate"]
    }
}

def Xform "Kinematic"
{
    double3 xformOp:translate = (2, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]

    def Cube "Cube"
    {
        color3f[] primvars:displayColor = [(0, 1, 0)]
        double size = 0.5
    }
}
)usda";

const std::vector<std::string> g_kArmPrims{ "/Body",           "/Body/Cube",      "/Body/Arm", "/Body/Arm/Hand",
                                            "/Body/Resetting", "/Marker",         "/Pad",      "/Pad/Fixed",
                                            "/Kinematic",      "/Kinematic/Cube", "/Camera" };

/** @brief Write @p path's @p attribute at @p ordinal on both stages through OVStage, from @p tensor, unsealed. */
void writeNatively(TwinStage& stage, const std::string& path, const char* attribute, const DLTensor& tensor, uint64_t ordinal)
{
    stage.edit([&](Stage& each) { each.writeNatively(path, attribute, tensor, ordinal); });
}

/** @brief A one-row DLTensor over @p values with @p lanes lanes of @p bits-bit floats. */
template <typename T>
DLTensor rowTensor(std::vector<T>& values, uint16_t lanes, int64_t& shape)
{
    shape = 1;
    DLTensor tensor{};
    tensor.data = values.data();
    tensor.device = DLDevice{ kDLCPU, 0 };
    tensor.ndim = 1;
    tensor.dtype = DLDataType{ kDLFloat, static_cast<uint8_t>(sizeof(T) * 8), lanes };
    tensor.shape = &shape;
    return tensor;
}

} // namespace

TEST_SUITE("isaacsim.rendering.lite.gl journal steps with explained transforms")
{
    TEST_CASE("A kinematic body without a reset and its riding camera retain what the ordinary path retains")
    {
        TwinStage stage(g_kRidingScene);
        IncrementalTwin backends(stage);
        // The journal's attribute exists before the first complete read, as a running simulation's does.
        publishWindow(stage, { { "/Projectile", { -2.0, 0.0, 0.0 } } });
        backends.step();
        REQUIRE(!backends.worldOnly());
        const std::vector<std::string> consumers{ "/Projectile/Cube", "/Projectile/Rider", "/Parent/Child", "/Static" };
        size_t journalSteps = 0;
        for (int i = 1; i <= 12; ++i)
        {
            CAPTURE(i);
            // Another prim's later local write in the same window restamps the world column after the camera's own row.
            publishWindow(stage, { { "/Projectile", { -2.0 + 0.25 * i, 0.0, 0.0 } } }, {},
                          { { "/Static", { 0.0, -2.0 + 0.1 * i, 0.0 } } });
            journalSteps += backends.step();
            CHECK(backends.snapshotDifference() == "");
            CHECK(backends.graphDifference(consumers) == "");
        }
        // The journal step must actually run: the projectile moves on it.
        CHECK(journalSteps == 12);
    }

    TEST_CASE("Local writes of several prims in one journal window keep the ordinals the ordinary path folds")
    {
        // Each prim's local row has its own ordinal. A latest read reports the column's newest ordinal instead.
        TwinStage stage(g_kRidingScene);
        IncrementalTwin backends(stage);
        publishWindow(stage, { { "/Projectile", { -2.0, 0.0, 0.0 } } });
        backends.step();
        REQUIRE(!backends.worldOnly());
        const std::vector<std::string> prims{ "/Projectile", "/Projectile/Cube", "/Projectile/Rider",
                                              "/Parent",     "/Parent/Child",    "/Static" };
        for (int i = 1; i <= 3; ++i)
        {
            CAPTURE(i);
            publishWindow(stage, { { "/Projectile", { -2.0 + 0.25 * i, 0.0, 0.0 } } }, {},
                          { { "/Parent", { 0.1 * i, 2.0, 0.0 } }, { "/Static", { 0.0, -2.0 + 0.1 * i, 0.0 } } });
            CHECK(backends.step());
            CHECK(backends.snapshotDifference() == "");
            CHECK(backends.graphDifference(prims) == "");
        }
    }

    TEST_CASE("An unrelated journal step leaves a prim placed by its own localMatrix where the ordinary path does")
    {
        // /Marker's independent localMatrix places it away from its canonical world, so the graph is a hierarchy.
        TwinStage stage("#usda 1.0\n" + std::string(g_kArmScene) + g_kSceneSuffix);
        IncrementalTwin backends(stage);
        // Written after every other transform, the independent spelling is the newest authority.
        publishWindow(stage, {}, { { "/Body", { -2.0, 0.0, 0.0 } } });
        stage.setTranslation("/Marker", "localMatrix", 1.5, 2, 0, stage.getWriteFloor() + 1);
        backends.step();
        REQUIRE(backends.translation("/Marker")[0] == 1.5);
        for (int i = 1; i <= 3; ++i)
        {
            CAPTURE(i);
            publishWindow(stage, {}, { { "/Body", { -2.0 + 0.25 * i, 0.0, 0.0 } } });
            CHECK(backends.step());
            CHECK(backends.snapshotDifference() == "");
            CHECK(backends.graphDifference(g_kArmPrims) == "");
            CHECK(backends.translation("/Marker")[0] == 1.5);
        }
    }

    TEST_CASE("A journal window that writes an independent localMatrix takes the ordinary path")
    {
        TwinStage stage("#usda 1.0\n" + std::string(g_kArmScene) + g_kSceneSuffix);
        IncrementalTwin backends(stage);
        publishWindow(stage, {}, { { "/Body", { -2.0, 0.0, 0.0 } } });
        stage.setTranslation("/Marker", "localMatrix", 1.5, 2, 0, stage.getWriteFloor() + 1);
        backends.step();
        REQUIRE(backends.translation("/Marker")[0] == 1.5);
        const auto ordinal = stage.getWriteFloor() + 1;
        stage.setTranslation("/Marker", "localMatrix", -1.5, 2, 0, ordinal, false);
        stage.setPhysicsPose("/Body", -1.5, 0, 0, ordinal, false);
        stage.setTransformJournal({ { "/Body", { -1.5, 0.0, 0.0 } } }, ordinal - 1, ordinal);
        CHECK_FALSE(backends.step());
        CHECK(backends.refusal().find("/Marker:localMatrix") != std::string::npos);
        CHECK(backends.snapshotDifference() == "");
        CHECK(backends.graphDifference(g_kArmPrims) == "");
        CHECK(backends.translation("/Marker")[0] == -1.5);
    }

    TEST_CASE("A journal window that moves a body and counter-moves its arm composes the arm as the ordinary path does")
    {
        ScopedEnvironment hierarchy("OVR_NATIVE_WORLD_TRANSFORMS", "0");
        TwinStage stage("#usda 1.0\n" + std::string(g_kArmScene) + g_kSceneSuffix);
        IncrementalTwin backends(stage);
        publishWindow(stage, {}, { { "/Body", { -2.0, 0.0, 0.0 } } });
        backends.step();
        REQUIRE(!backends.journalBackend().direct_transforms.worldOnly());
        const auto hand = backends.translation("/Body/Arm/Hand");
        // The body moves +1 and its arm's local -1: the hand stays.
        publishWindow(stage, {}, { { "/Body", { -1.0, 0.0, 0.0 } } }, { { "/Body/Arm", { -1.0, 1.0, 0.0 } } });
        CHECK(backends.step());
        CHECK(backends.translation("/Body/Arm/Hand") == hand);
        CHECK(backends.snapshotDifference() == "");
        CHECK(backends.graphDifference(g_kArmPrims) == "");
        // Then the body alone: the hand follows it from the arm's new local.
        publishWindow(stage, {}, { { "/Body", { 0.0, 0.0, 0.0 } } });
        CHECK(backends.step());
        CHECK(backends.translation("/Body/Arm/Hand")[0] == hand[0] + 1.0);
        CHECK(backends.snapshotDifference() == "");
        CHECK(backends.graphDifference(g_kArmPrims) == "");
    }

    TEST_CASE("A first local value on a prim that retains no local transform takes the ordinary path")
    {
        // /Added has a canonical world and no local spelling. A write of omni:xform reports both of its alias names,
        // and neither has a retained cell to fold into. The value equals /Added's world, so no world row changes and
        // only the first-value rule keeps the ordinary path's new column.
        TwinStage stage("#usda 1.0\n" + std::string(g_kArmScene) + g_kSceneSuffix);
        stage.edit([](Stage& each) { isaacsim::usd::ovstage::definePrim(each.getStageId(), "/Added", "Cube"); });
        IncrementalTwin backends(stage);
        stage.setTranslation("/Added", "omni:fabric:worldMatrix", 0, -2, 0, stage.getWriteFloor() + 1, false);
        publishWindow(stage, {}, { { "/Body", { -2.0, 0.0, 0.0 } } });
        backends.step();
        INFO("retained: " << backends.retainedNames("/Added"));
        const auto ordinal = stage.getWriteFloor() + 1;
        stage.setTranslation("/Added", "omni:xform", 0, -2, 0, ordinal, false);
        stage.setPhysicsPose("/Body", -1.5, 0, 0, ordinal, false);
        stage.setTransformJournal({ { "/Body", { -1.5, 0.0, 0.0 } } }, ordinal - 1, ordinal);
        CHECK_FALSE(backends.step());
        CHECK(backends.refusal().find("first value") != std::string::npos);
        CHECK(backends.snapshotDifference() == "");
    }

    TEST_CASE("An authored transform operation on a prim with canonical transforms refuses the journal step")
    {
        // A prim with canonical local and world transforms retains none of its authored xformOp values, so the
        // ordinary path's fold has no cell for one (NumericSnapshotRead::foldExistingValues) and reads the scene again.
        // OVStage itself refuses a value in another layout than the column's.
        TwinStage stage("#usda 1.0\n" + std::string(g_kArmScene) + g_kSceneSuffix);
        stage.edit([](Stage& each) { isaacsim::usd::ovstage::definePrim(each.getStageId(), "/Added", "Cube"); });
        IncrementalTwin backends(stage);
        int64_t shape = 0;
        std::vector<double> translate{ 0.0, -2.0, 0.0 };
        writeNatively(stage, "/Added", "xformOp:translate", rowTensor(translate, 3, shape), stage.getWriteFloor() + 1);
        publishWindow(stage, {}, { { "/Body", { -2.0, 0.0, 0.0 } } });
        backends.step();
        REQUIRE(backends.retainedNames("/Added").find("xformOp:translate") != std::string::npos);
        const auto ordinal = stage.getWriteFloor() + 1;
        std::vector<double> marker{ 1.0, 2.0, 0.0 };
        writeNatively(stage, "/Marker", "xformOp:translate", rowTensor(marker, 3, shape), ordinal);
        stage.setPhysicsPose("/Body", -1.5, 0, 0, ordinal, false);
        stage.setTransformJournal({ { "/Body", { -1.5, 0.0, 0.0 } } }, ordinal - 1, ordinal);
        CHECK_FALSE(backends.step());
        CHECK(backends.refusal().find("/Marker:xformOp:translate") != std::string::npos);
        CHECK(backends.snapshotDifference() == "");
    }

    TEST_CASE("A polled world that changes without an explanation refuses the journal step")
    {
        TwinStage stage("#usda 1.0\n" + std::string(g_kArmScene) + g_kSceneSuffix);
        IncrementalTwin backends(stage);
        publishWindow(stage, {}, { { "/Body", { -2.0, 0.0, 0.0 } } });
        backends.step();
        const auto ordinal = stage.getWriteFloor() + 1;
        stage.setTranslation("/Marker", "omni:fabric:worldMatrix", 1, 2, 0, ordinal, false);
        stage.setPhysicsPose("/Body", -1.5, 0, 0, ordinal, false);
        stage.setTransformJournal({ { "/Body", { -1.5, 0.0, 0.0 } } }, ordinal - 1, ordinal);
        CHECK_FALSE(backends.step());
        CHECK(backends.refusal().find("/Marker") != std::string::npos);
        CHECK(backends.snapshotDifference() == "");
        CHECK(backends.graphDifference(g_kArmPrims) == "");
    }

    TEST_CASE("Journal steps that move a body with a polled child that resets keep what the ordinary path keeps")
    {
        // The pad's only child resets its stack, so its world stays and the proof adds nothing to the graph. A later
        // step whose kinematic body moves needs the proof's poses.
        // The ordinary path keeps this scene's graph world-only (snapshot_layouts.cpp); the journal keeps the mode
        // it finds, so one ordinary step sets it.
        std::optional<ScopedEnvironment> hierarchy;
        bool worldOnly = true;
        SUBCASE("world-only graph")
        {
        }
        SUBCASE("hierarchy graph")
        {
            hierarchy.emplace("OVR_NATIVE_WORLD_TRANSFORMS", "0");
            worldOnly = false;
        }
        TwinStage stage("#usda 1.0\n" + std::string(g_kArmScene) + g_kSceneSuffix);
        IncrementalTwin backends(stage);
        publishWindow(stage, { { "/Kinematic", { 2.0, 0.0, 0.0 } } }, { { "/Pad", { 0.0, -2.0, 0.0 } } });
        backends.step();
        publishWindow(stage, { { "/Kinematic", { 2.0, 0.0, 0.0 } } }, { { "/Pad", { 0.0, -2.0, 0.0 } } });
        backends.step(false);
        REQUIRE(backends.worldOnly() == worldOnly);
        size_t journalSteps = 0;
        for (int i = 1; i <= 12; ++i)
        {
            CAPTURE(i);
            publishWindow(stage, { { "/Kinematic", { 2.0, 0.0, 0.0 } } }, { { "/Pad", { 0.1 * i, -2.0, 0.0 } } });
            journalSteps += backends.step();
            CHECK(backends.snapshotDifference() == "");
            CHECK(backends.graphDifference(g_kArmPrims) == "");
        }
        CHECK(journalSteps == 12);
        publishWindow(stage, { { "/Kinematic", { 2.0, 1.0, 0.0 } } }, { { "/Pad", { 1.3, -2.0, 0.0 } } });
        CHECK_MESSAGE(backends.step(), backends.refusal());
        CHECK(backends.translation("/Kinematic/Cube")[1] == 1.0);
        CHECK(backends.snapshotDifference() == "");
        CHECK(backends.graphDifference(g_kArmPrims) == "");
    }

    TEST_CASE("Journal steps that alternate a kinematic body's move with a still frame keep what the ordinary path keeps")
    {
        // Every other frame moves the kinematic body and needs the proof's poses; each one is a journal step.
        TwinStage stage("#usda 1.0\n" + std::string(g_kArmScene) + g_kSceneSuffix);
        IncrementalTwin backends(stage);
        publishWindow(stage, { { "/Kinematic", { 2.0, 0.0, 0.0 } } }, { { "/Pad", { 0.0, -2.0, 0.0 } } });
        backends.step();
        size_t journalSteps = 0;
        for (int i = 1; i <= 24; ++i)
        {
            CAPTURE(i);
            publishWindow(
                stage, { { "/Kinematic", { 2.0, 0.1 * (i / 2), 0.0 } } }, { { "/Pad", { 1.0 + 0.1 * i, -2.0, 0.0 } } });
            journalSteps += backends.step();
            CHECK(backends.snapshotDifference() == "");
            CHECK(backends.graphDifference(g_kArmPrims) == "");
        }
        CHECK(journalSteps == 24);
    }

    TEST_CASE(
        "A kinematic body that keeps its stack and counter-moves its child composes the child as the ordinary path does")
    {
        ScopedEnvironment hierarchy("OVR_NATIVE_WORLD_TRANSFORMS", "0");
        TwinStage stage("#usda 1.0\n" + std::string(g_kArmScene) + g_kSceneSuffix);
        IncrementalTwin backends(stage);
        publishWindow(stage, { { "/Kinematic", { 2.0, 0.0, 0.0 } } }, { { "/Body", { -2.0, 0.0, 0.0 } } });
        backends.step();
        REQUIRE(!backends.worldOnly());
        const auto cube = backends.translation("/Kinematic/Cube");
        // The soft parent moves +1 and its cube's local -1: the cube stays.
        publishWindow(stage, { { "/Kinematic", { 3.0, 0.0, 0.0 } } }, { { "/Body", { -2.0, 0.0, 0.0 } } },
                      { { "/Kinematic/Cube", { -1.0, 0.0, 0.0 } } });
        CHECK(backends.step());
        CHECK(backends.translation("/Kinematic/Cube") == cube);
        CHECK(backends.graphDifference(g_kArmPrims) == "");
        // Then the parent alone: the cube follows it from its new local.
        publishWindow(stage, { { "/Kinematic", { 4.0, 0.0, 0.0 } } }, { { "/Body", { -2.0, 0.0, 0.0 } } });
        CHECK(backends.step());
        CHECK(backends.translation("/Kinematic/Cube")[0] == cube[0] + 1.0);
        CHECK(backends.snapshotDifference() == "");
        CHECK(backends.graphDifference(g_kArmPrims) == "");
    }

    TEST_CASE("A kinematic body that moves and then rests keeps the ordinary path's authority in a hierarchy graph")
    {
        ScopedEnvironment hierarchy("OVR_NATIVE_WORLD_TRANSFORMS", "0");
        TwinStage stage("#usda 1.0\n" + std::string(g_kArmScene) + g_kSceneSuffix);
        IncrementalTwin backends(stage);
        publishWindow(stage, { { "/Kinematic", { 2.0, 0.0, 0.0 } } }, { { "/Body", { -2.0, 0.0, 0.0 } } });
        backends.step();
        REQUIRE(!backends.worldOnly());
        for (int i = 1; i <= 6; ++i)
        {
            CAPTURE(i);
            // Three moves, then three windows that rewrite the same pose: restamps of its local and world.
            const double x = 2.0 + 0.25 * std::min(i, 3);
            publishWindow(stage, { { "/Kinematic", { x, 0.0, 0.0 } } }, { { "/Body", { -2.0 + 0.1 * i, 0.0, 0.0 } } });
            CHECK(backends.step());
            CHECK(backends.graphDifference(g_kArmPrims) == "");
        }
        CHECK(backends.snapshotDifference() == "");
    }

    TEST_CASE("A rewrite of a prim's older omni:xform over its independent localMatrix moves it as the ordinary path does")
    {
        // /Marker's independent localMatrix, written last, places it at x = 1.5. Rewriting its omni:xform with the
        // value it already holds makes omni:xform the newest local spelling: the ordinary path selects it again.
        TwinStage stage("#usda 1.0\n" + std::string(g_kArmScene) + g_kSceneSuffix);
        IncrementalTwin backends(stage);
        publishWindow(stage, {}, { { "/Body", { -2.0, 0.0, 0.0 } } });
        stage.setTranslation("/Marker", "localMatrix", 1.5, 2, 0, stage.getWriteFloor() + 1);
        backends.step();
        REQUIRE(!backends.worldOnly());
        REQUIRE(backends.translation("/Marker")[0] == 1.5);
        const auto ordinal = stage.getWriteFloor() + 1;
        stage.setTranslation("/Marker", "omni:xform", 0, 2, 0, ordinal, false);
        stage.setPhysicsPose("/Body", -1.5, 0, 0, ordinal + 1, false);
        stage.setTransformJournal({ { "/Body", { -1.5, 0.0, 0.0 } } }, ordinal - 1, ordinal + 1);
        REQUIRE_MESSAGE(backends.step(), backends.refusal());
        CHECK(backends.graphDifference(g_kArmPrims) == "");
        CHECK(backends.snapshotDifference() == "");
    }

    TEST_CASE("A world write after a rewrite of a prim's older omni:xform folds as the ordinary path does")
    {
        // The rewrite changes only which spelling places /Marker. Its world write, sealed at its own later ordinal,
        // also rewrites its canonical local, and that changed local, not the rewrite, explains the world.
        TwinStage stage("#usda 1.0\n" + std::string(g_kArmScene) + g_kSceneSuffix);
        IncrementalTwin backends(stage);
        publishWindow(stage, {}, { { "/Body", { -2.0, 0.0, 0.0 } } });
        stage.setTranslation("/Marker", "localMatrix", 1.5, 2, 0, stage.getWriteFloor() + 1);
        backends.step();
        REQUIRE(!backends.worldOnly());
        const auto ordinal = stage.getWriteFloor() + 1;
        stage.setTranslation("/Marker", "omni:xform", 0, 2, 0, ordinal);
        stage.setTranslation("/Marker", "omni:fabric:worldMatrix", 1, 2, 0, ordinal + 1);
        stage.setPhysicsPose("/Body", -1.5, 0, 0, ordinal + 2, false);
        stage.setTransformJournal({ { "/Body", { -1.5, 0.0, 0.0 } } }, ordinal - 1, ordinal + 2);
        REQUIRE_MESSAGE(backends.step(), backends.refusal());
        CHECK(backends.journalBackend().journal->stats().residual_prims == 1);
        CHECK(backends.graphDifference(g_kArmPrims) == "");
        CHECK(backends.snapshotDifference() == "");
    }

    TEST_CASE("A journal entry whose producer writes only its world refuses the journal step")
    {
        // As Isaac Sim's legacy publication writes a kinematic body: its world matrix alone, without a reset. The
        // journal certifies only producer locals under a reset; the ordinary path renders these windows.
        TwinStage stage("#usda 1.0\n" + std::string(g_kArmScene) + g_kSceneSuffix);
        stage.edit([](Stage& each) { isaacsim::usd::ovstage::definePrim(each.getStageId(), "/Added", "Cube"); });
        IncrementalTwin backends(stage);
        const auto publish = [&](double x)
        {
            const auto ordinal = stage.getWriteFloor() + 1;
            stage.setTranslation("/Added", "omni:fabric:worldMatrix", x, -2, 0, ordinal, false);
            stage.setPhysicsPose("/Body", -2.0, 0, 0, ordinal, false);
            stage.setTransformJournal(
                { { "/Added", { x, -2.0, 0.0 } }, { "/Body", { -2.0, 0.0, 0.0 } } }, ordinal - 1, ordinal);
        };
        publish(0.0);
        backends.step();
        for (int i = 1; i <= 3; ++i)
        {
            CAPTURE(i);
            publish(0.25 * i);
            CHECK_FALSE(backends.step());
            CHECK(backends.refusal().find("world change /Added") != std::string::npos);
            CHECK(backends.snapshotDifference() == "");
            CHECK(backends.graphDifference({ "/Added", "/Body" }) == "");
        }
    }

    TEST_CASE("A changed authored transform operation without canonical local and world refuses the journal step")
    {
        // /Added retains its xformOp:translate and only a world matrix: the operation is not metadata of canonical
        // transforms (resolved_native_xform_metadata), so no edit could express its change.
        TwinStage stage("#usda 1.0\n" + std::string(g_kArmScene) + g_kSceneSuffix);
        stage.edit([](Stage& each) { isaacsim::usd::ovstage::definePrim(each.getStageId(), "/Added", "Cube"); });
        IncrementalTwin backends(stage);
        int64_t shape = 0;
        std::vector<double> translate{ 0.0, -2.0, 0.0 };
        stage.setTranslation("/Added", "omni:fabric:worldMatrix", 0, -2, 0, stage.getWriteFloor() + 1, false);
        writeNatively(stage, "/Added", "xformOp:translate", rowTensor(translate, 3, shape), stage.getWriteFloor() + 1);
        publishWindow(stage, {}, { { "/Body", { -2.0, 0.0, 0.0 } } });
        backends.step();
        REQUIRE(backends.retainedNames("/Added").find("xformOp:translate") != std::string::npos);
        const auto ordinal = stage.getWriteFloor() + 1;
        std::vector<double> moved{ 1.0, -2.0, 0.0 };
        writeNatively(stage, "/Added", "xformOp:translate", rowTensor(moved, 3, shape), ordinal);
        stage.setPhysicsPose("/Body", -1.5, 0, 0, ordinal, false);
        stage.setTransformJournal({ { "/Body", { -1.5, 0.0, 0.0 } } }, ordinal - 1, ordinal);
        CHECK_FALSE(backends.step());
        CHECK(backends.refusal().find("operation /Added:xformOp:translate") != std::string::npos);
        CHECK(backends.snapshotDifference() == "");
    }

    TEST_CASE("Journal steps that stay pending across several windows fold what the ordinary path folds")
    {
        // The snapshot folds lazily: three windows' rows stay pending, and each proof compares with them.
        TwinStage stage(g_kRidingScene);
        IncrementalTwin backends(stage);
        publishWindow(stage, { { "/Projectile", { -2.0, 0.0, 0.0 } } });
        backends.step();
        REQUIRE(!backends.worldOnly());
        const std::vector<std::string> prims{ "/Projectile", "/Projectile/Cube", "/Projectile/Rider",
                                              "/Parent",     "/Parent/Child",    "/Static" };
        for (int i = 1; i <= 4; ++i)
        {
            CAPTURE(i);
            // /Static leaves its retained pose on odd windows and returns to it on even ones: only the pending value,
            // not the snapshot, shows that the return is a change.
            publishWindow(stage, { { "/Projectile", { -2.0 + 0.25 * i, 0.0, 0.0 } } }, {},
                          { { "/Parent", { 0.1 * i, 2.0, 0.0 } }, { "/Static", { 0.0, i % 2 ? -1.5 : -2.0, 0.0 } } });
            CHECK(backends.step());
            CHECK(backends.graphDifference(prims) == "");
        }
        CHECK(backends.snapshotDifference() == "");
    }

    TEST_CASE("A local write to a prim that first wrote one alias of omni:xform folds as the ordinary path folds")
    {
        // A prim cannot retain one alias alone: OVStage records a write of either name under both, so the first value
        // already creates both cells, and a later write of omni:xform folds into both as the ordinary path folds it.
        for (const std::string retained : { "omni:fabric:localMatrix", "omni:xform" })
        {
            CAPTURE(retained);
            TwinStage stage("#usda 1.0\n" + std::string(g_kArmScene) + g_kSceneSuffix);
            stage.edit([](Stage& each) { isaacsim::usd::ovstage::definePrim(each.getStageId(), "/Added", "Cube"); });
            IncrementalTwin backends(stage);
            stage.setTranslation("/Added", retained.c_str(), 0, -2, 0, stage.getWriteFloor() + 1, false);
            stage.setTranslation("/Added", "omni:fabric:worldMatrix", 0, -2, 0, stage.getWriteFloor() + 1, false);
            publishWindow(stage, {}, { { "/Body", { -2.0, 0.0, 0.0 } } });
            backends.step();
            const auto names = backends.retainedNames("/Added");
            REQUIRE(names.find("omni:xform@") != std::string::npos);
            REQUIRE(names.find("omni:fabric:localMatrix@") != std::string::npos);
            const auto ordinal = stage.getWriteFloor() + 1;
            stage.setTranslation("/Added", "omni:xform", 0.5, -2, 0, ordinal, false);
            stage.setPhysicsPose("/Body", -1.5, 0, 0, ordinal, false);
            stage.setTransformJournal({ { "/Body", { -1.5, 0.0, 0.0 } } }, ordinal - 1, ordinal);
            CHECK_MESSAGE(backends.step(), backends.refusal());
            CHECK(backends.snapshotDifference() == "");
            CHECK(backends.graphDifference({ "/Added", "/Body" }) == "");
        }
    }

    TEST_CASE("Journal steps that stay pending in a world-only graph compare a local with its pending value")
    {
        // /Marker leaves its retained pose on odd windows and returns to it on even ones. Only the pending value shows
        // that the return is a change, which explains /Marker's world row.
        TwinStage stage("#usda 1.0\n" + std::string(g_kArmScene) + g_kSceneSuffix);
        IncrementalTwin backends(stage);
        publishWindow(stage, {}, { { "/Body", { -2.0, 0.0, 0.0 } } });
        backends.step();
        publishWindow(stage, {}, { { "/Body", { -2.0, 0.0, 0.0 } } });
        backends.step(false);
        REQUIRE(backends.worldOnly());
        for (int i = 1; i <= 4; ++i)
        {
            CAPTURE(i);
            publishWindow(
                stage, {}, { { "/Body", { -2.0, 0.0, 0.0 } } }, { { "/Marker", { i % 2 ? 1.0 : 0.0, 2.0, 0.0 } } });
            CHECK_MESSAGE(backends.step(), backends.refusal());
            CHECK(backends.graphDifference(g_kArmPrims) == "");
        }
        CHECK(backends.snapshotDifference() == "");
    }

    TEST_CASE("A world-only journal step whose driver moves its polled descendants gives them their stage worlds")
    {
        // /Body moves, and its arm and hand follow it: the step gives them the worlds the proof polled, as the
        // ordinary path's stage read would.
        TwinStage stage("#usda 1.0\n" + std::string(g_kArmScene) + g_kSceneSuffix);
        IncrementalTwin backends(stage);
        publishWindow(stage, {}, { { "/Body", { -2.0, 0.0, 0.0 } }, { "/Pad", { 0.0, -2.0, 0.0 } } });
        backends.step();
        publishWindow(stage, {}, { { "/Body", { -2.0, 0.0, 0.0 } }, { "/Pad", { 0.0, -2.0, 0.0 } } });
        backends.step(false);
        REQUIRE(backends.worldOnly());
        publishWindow(stage, {}, { { "/Body", { -1.0, 0.0, 0.0 } }, { "/Pad", { 1.1, -2.0, 0.0 } } });
        CHECK_MESSAGE(backends.step(), backends.refusal());
        CHECK(backends.graphDifference(g_kArmPrims) == "");
        CHECK(backends.snapshotDifference() == "");
        CHECK(backends.translation("/Body/Arm/Hand")[0] == -1.0);
    }
}


namespace
{

// Every nesting of journal entries that reset their stack (hard: /Body, /Body/Link, /Carrier/Passenger) and that keep
// it (soft: /Carrier, /Body/Arm, /Carrier/Boom): hard under hard (/Body/Link), soft under hard (/Body/Arm), hard under
// soft (/Carrier/Passenger) and soft under soft (/Carrier/Boom). Each carries a cube; /Body also carries the product's
// camera, a cube that resets its stack, and a plain Xform (/Body/Group) whose two cubes are below /Body through it. As
// on sim_viewer's pyramid.usda (a camera riding the projectile, a kinematic sphere), a pose-only window must read the
// camera, the cubes and the soft entries.
constexpr const char* g_kNestedPoseOnlyScene = R"usda(#usda 1.0
def Xform "Body"
{
    double3 xformOp:translate = (-2, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]

    def Cube "Cube"
    {
        color3f[] primvars:displayColor = [(1, 1, 1)]
        double size = 0.5
    }

    def Camera "Rider"
    {
        float2 clippingRange = (0.1, 1000)
        float focalLength = 18.147562
        float horizontalAperture = 20.955
        matrix4d xformOp:transform = ((1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0), (2, 0, 10, 1))
        uniform token[] xformOpOrder = ["xformOp:transform"]
    }

    def Cube "Resetting"
    {
        color3f[] primvars:displayColor = [(1, 1, 0)]
        double size = 0.3
        double3 xformOp:translate = (2, -2, 0)
        uniform token[] xformOpOrder = ["!resetXformStack!", "xformOp:translate"]
    }

    def Xform "Arm"
    {
        double3 xformOp:translate = (0, 1, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]

        def Cube "Hand"
        {
            color3f[] primvars:displayColor = [(0, 0, 1)]
            double size = 0.3
        }
    }

    def Xform "Link"
    {
        double3 xformOp:translate = (0, -1, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]

        def Cube "Cube"
        {
            color3f[] primvars:displayColor = [(1, 0, 1)]
            double size = 0.3
        }
    }

    def Xform "Group"
    {
        double3 xformOp:translate = (0, 0, 1)
        uniform token[] xformOpOrder = ["xformOp:translate"]

        def Cube "Near"
        {
            color3f[] primvars:displayColor = [(0, 1, 1)]
            double size = 0.2
            double3 xformOp:translate = (0.3, 0, 0)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }

        def Cube "Far"
        {
            color3f[] primvars:displayColor = [(1, 1, 0)]
            double size = 0.2
            double3 xformOp:translate = (-0.3, 0, 0)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }
    }
}

def Xform "Carrier"
{
    double3 xformOp:translate = (2, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]

    def Cube "Cube"
    {
        color3f[] primvars:displayColor = [(0, 1, 0)]
        double size = 0.5
    }

    def Xform "Passenger"
    {
        double3 xformOp:translate = (0, 2, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]

        def Cube "Cube"
        {
            color3f[] primvars:displayColor = [(0, 1, 1)]
            double size = 0.3
        }
    }

    def Xform "Boom"
    {
        double3 xformOp:translate = (0, -2, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]

        def Cube "Cube"
        {
            color3f[] primvars:displayColor = [(0.5, 0.5, 1)]
            double size = 0.3
        }
    }
}

def Cube "Marker"
{
    color3f[] primvars:displayColor = [(1, 0, 0)]
    double size = 0.5
    double3 xformOp:translate = (0, -3, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}

def DistantLight "SceneLight"
{
    float inputs:intensity = 3000
}

def RenderVar "Color"
{
    uniform token dataType = "color4f"
    string sourceName = "LdrColor"
}

def RenderProduct "Product"
{
    rel camera = </Body/Rider>
    rel orderedVars = [</Color>]
    int2 resolution = (64, 64)
}
)usda";

// The nested scene's world consumers, which every comparison checks.
const std::vector<std::string> g_kNestedConsumers{ "/Body/Cube",
                                                   "/Body/Rider",
                                                   "/Body/Resetting",
                                                   "/Body/Arm/Hand",
                                                   "/Body/Link/Cube",
                                                   "/Carrier/Cube",
                                                   "/Carrier/Passenger/Cube",
                                                   "/Carrier/Boom/Cube",
                                                   "/Body/Group/Near",
                                                   "/Body/Group/Far",
                                                   "/Marker" };

/**
 * @brief Physics windows over a TwinStage whose main stage records its stage inputs, as a simulation stage does: each
 * publication is one window after the write floor, sealed through the world states, so a publication that continues
 * the previous one's journal (the same prims) is certified pose-only.
 */
class PoseOnlyWindows final
{
public:
    using ForeignWriteKind = isaacsim::common::ovstage::ForeignWriteKind;

    explicit PoseOnlyWindows(TwinStage& stage) : m_stage(stage)
    {
        m_stage.recordStageInputs();
    }

    /**
     * @brief One publication at the ordinal after the write floor: each of @p kinematic's omni:xform without a reset,
     * each of @p bodies' resetting pose, or, for those in @p worldsOnly, its world matrix alone, then @p extra's writes
     * at the same ordinal, which the record reports as part of the journal publication (a false certification when they
     * write anything else), and the journal listing @p kinematic and @p bodies.
     * @return The publication's ordinal.
     */
    uint64_t publish(const Poses& kinematic,
                     const Poses& bodies,
                     const std::function<void(uint64_t)>& extra = {},
                     const std::set<std::string>& worldsOnly = {})
    {
        const uint64_t floor = m_stage.getWriteFloor();
        const uint64_t ordinal = floor + 1;
        std::set<std::string> published;
        for (const auto& [path, t] : kinematic)
        {
            m_stage.setTranslation(path, "omni:xform", t[0], t[1], t[2], ordinal, false);
            published.insert(path);
        }
        for (const auto& [path, t] : bodies)
        {
            if (worldsOnly.count(path))
            {
                m_stage.setTranslation(path, "omni:fabric:worldMatrix", t[0], t[1], t[2], ordinal, false);
            }
            else
            {
                m_stage.setPhysicsPose(path, t[0], t[1], t[2], ordinal, false);
            }
            published.insert(path);
        }
        if (extra)
        {
            extra(ordinal);
        }
        auto all = kinematic;
        all.insert(all.end(), bodies.begin(), bodies.end());
        m_stage.setTransformJournal(all, floor, ordinal, false);
        m_stage.recordForeignWrites(
            ordinal, false,
            published == m_published ? ForeignWriteKind::eContinuedTransformJournal : ForeignWriteKind::eStructure);
        m_published = std::move(published);
        m_stage.seal(ordinal + std::exchange(m_floorJump, 0));
        return ordinal;
    }

    /** @brief Seal the next publication @p ordinals past its own ordinal, as a write floor that jumps ahead. */
    void jumpFloor(uint64_t ordinals)
    {
        m_floorJump = ordinals;
    }

private:
    TwinStage& m_stage;
    std::set<std::string> m_published;
    uint64_t m_floorJump = 0;
};

/** @brief The nested scene with a second product whose camera lies outside every body. */
std::string nestedSceneWithOverview()
{
    return std::string(g_kNestedPoseOnlyScene) + R"usda(
def Camera "Overview"
{
    float2 clippingRange = (0.1, 1000)
    float focalLength = 18.147562
    float horizontalAperture = 20.955
    matrix4d xformOp:transform = ((1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0), (0, 0, 12, 1))
    uniform token[] xformOpOrder = ["xformOp:transform"]
}

def RenderProduct "OverviewProduct"
{
    rel camera = </Overview>
    rel orderedVars = [</Color>]
    int2 resolution = (64, 64)
}
)usda";
}

/**
 * @brief The nested scene's publication @p t: every parent moves with @p t, and the children move too when
 * @p childrenMove. Soft entries publish locals; their journal worlds are deliberately not their worlds.
 */
uint64_t publishNested(PoseOnlyWindows& windows,
                       int t,
                       bool childrenMove = true,
                       const std::function<void(uint64_t)>& extra = {})
{
    const double at = 0.25 * t;
    const double child = childrenMove ? at : 0.0;
    return windows.publish({ { "/Carrier", { 2.0, at, 0.0 } },
                             { "/Body/Arm", { 0.0, 1.0 + child, 0.0 } },
                             { "/Carrier/Boom", { child, -2.0, 0.0 } } },
                           { { "/Body", { -2.0 + at, 0.0, 0.0 } },
                             { "/Body/Link", { -2.0 + child, -1.0, 0.5 } },
                             { "/Carrier/Passenger", { 2.0 + child, 2.0, 0.0 } } },
                           extra);
}

/** @brief Start the nested scene: one structure publication read completely, and one ordinary step. */
void startNested(PoseOnlyWindows& windows, IncrementalTwin& backends)
{
    publishNested(windows, 0);
    backends.step();
    publishNested(windows, 0);
    backends.step(false);
}

} // namespace

TEST_SUITE("isaacsim.rendering.lite.gl pose-only journal steps below drivers")
{
    TEST_CASE("Certified windows place every nesting of bodies, kinematic bodies and riders as the ordinary path does")
    {
        bool childrenMove = true;
        SUBCASE("moving children")
        {
        }
        SUBCASE("stationary children below moving parents")
        {
            childrenMove = false;
        }
        // Each prefix runs on its own twin and is compared once at its end, so pending folds stay unflushed.
        for (int windows = 1; windows <= 4; ++windows)
        {
            CAPTURE(windows);
            TwinStage stage(g_kNestedPoseOnlyScene);
            PoseOnlyWindows publications(stage);
            IncrementalTwin backends(stage);
            startNested(publications, backends);
            REQUIRE(backends.worldOnly());
            for (int t = 1; t <= windows; ++t)
            {
                CAPTURE(t);
                publishNested(publications, t, childrenMove);
                const auto baseline = backends.polledBaseline();
                CHECK_MESSAGE(backends.step(), backends.refusal());
                CHECK_MESSAGE(backends.poseOnly(), backends.poseOnlyRefusal());
                // A pose-only step reads only P: the polled worlds outside it stay as they were.
                // The journal backend exists from the first journal step on.
                if (t > 1)
                {
                    REQUIRE_FALSE(baseline.empty());
                    CHECK(backends.baselineOutsidePoseOnly(baseline) == "");
                }
            }
            CHECK(backends.consumerDifference(g_kNestedConsumers) == "");
            CHECK(backends.snapshotDifference() == "");
        }
    }

    TEST_CASE("A renderer that skips every second publication takes each two-publication window pose-only")
    {
        TwinStage stage(g_kNestedPoseOnlyScene);
        PoseOnlyWindows publications(stage);
        IncrementalTwin backends(stage);
        startNested(publications, backends);
        for (int t = 1; t <= 6; t += 2)
        {
            CAPTURE(t);
            publishNested(publications, t);
            publishNested(publications, t + 1);
            CHECK_MESSAGE(backends.step(), backends.refusal());
            CHECK_MESSAGE(backends.poseOnly(), backends.poseOnlyRefusal());
        }
        CHECK(backends.consumerDifference(g_kNestedConsumers) == "");
        CHECK(backends.snapshotDifference() == "");
    }

    TEST_CASE("Resting and returning bodies fold the ordinals the ordinary path folds, pose-only")
    {
        TwinStage stage(g_kNestedPoseOnlyScene);
        PoseOnlyWindows publications(stage);
        IncrementalTwin backends(stage);
        startNested(publications, backends);
        // Rest, move away, return: every window restamps and the riders return to their old worlds.
        for (const int t : { 0, 0, 2, 0, 0 })
        {
            CAPTURE(t);
            publishNested(publications, t);
            CHECK_MESSAGE(backends.step(), backends.refusal());
            CHECK_MESSAGE(backends.poseOnly(), backends.poseOnlyRefusal());
        }
        CHECK(backends.consumerDifference(g_kNestedConsumers) == "");
        CHECK(backends.snapshotDifference() == "");
    }

    TEST_CASE("A hierarchy graph leaves certified windows with prims below bodies to the named proof")
    {
        ScopedEnvironment hierarchy("OVR_NATIVE_WORLD_TRANSFORMS", "0");
        TwinStage stage(g_kNestedPoseOnlyScene);
        PoseOnlyWindows publications(stage);
        IncrementalTwin backends(stage);
        startNested(publications, backends);
        REQUIRE_FALSE(backends.worldOnly());
        for (int t = 1; t <= 3; ++t)
        {
            CAPTURE(t);
            publishNested(publications, t);
            // The named proof takes the window, finished once: no pose-only reason reaches its refusal.
            CHECK_MESSAGE(backends.step(), backends.refusal());
            CHECK_FALSE(backends.poseOnly());
            CHECK(backends.poseOnlyRefusal() == "pose-only window ineligible");
            CHECK(backends.refusal() == "");
        }
        CHECK(backends.graphDifference(g_kNestedConsumers) == "");
        CHECK(backends.snapshotDifference() == "");
    }

    TEST_CASE("A falsely certified world write below a resetting prim takes the ordinary path, then pose-only resumes")
    {
        TwinStage stage(g_kNestedPoseOnlyScene);
        PoseOnlyWindows publications(stage);
        IncrementalTwin backends(stage);
        startNested(publications, backends);
        // Pending pose-only windows, then the refused one, then pose-only again; compared once, at the end.
        publishNested(publications, 1);
        CHECK_MESSAGE(backends.step(), backends.refusal());
        publishNested(publications, 2);
        CHECK_MESSAGE(backends.step(), backends.refusal());
        CHECK(backends.poseOnly());
        publishNested(publications, 3, true,
                      [&](uint64_t ordinal)
                      { stage.setTranslation("/Body/Resetting", "omni:fabric:worldMatrix", 3, -2, 0, ordinal, false); });
        CHECK_FALSE(backends.step());
        CHECK(backends.poseOnlyRefusal().find("/Body/Resetting") != std::string::npos);
        for (int t = 4; t <= 6; ++t)
        {
            CAPTURE(t);
            publishNested(publications, t);
            CHECK_MESSAGE(backends.step(), backends.refusal());
        }
        CHECK(backends.poseOnly());
        CHECK(backends.consumerDifference(g_kNestedConsumers) == "");
        CHECK(backends.snapshotDifference() == "");
    }

    TEST_CASE("A window whose derived worlds land after its step refuses the pose-only window")
    {
        // The write floor jumps one ordinal past the publication, where OVStage derives the riders' worlds; a step at
        // the publication's ordinal sees the bodies move without their riders' world rows.
        TwinStage stage(g_kNestedPoseOnlyScene);
        PoseOnlyWindows publications(stage);
        IncrementalTwin backends(stage);
        startNested(publications, backends);
        publishNested(publications, 1);
        CHECK_MESSAGE(backends.step(), backends.refusal());
        REQUIRE(backends.poseOnly());
        publications.jumpFloor(1);
        const auto ordinal = publishNested(publications, 2);
        (void)backends.journalStepAt(static_cast<int64_t>(ordinal));
        CHECK_FALSE(backends.poseOnly());
        CHECK(backends.poseOnlyRefusal().rfind("pose-only world without a row ", 0) == 0);
    }

    TEST_CASE("A product camera outside the pose-only set that the step newly selects is read as the ordinary path does")
    {
        // /Overview moves on an ordinary step while no product renders it, so a world-only graph leaves it where it
        // was. Selecting it on a pose-only window must not render that world.
        TwinStage stage(nestedSceneWithOverview());
        PoseOnlyWindows publications(stage);
        IncrementalTwin backends(stage);
        startNested(publications, backends);
        stage.setTranslation("/Overview", "omni:xform", 1.0, 0.0, 12.0, stage.getWriteFloor() + 1);
        backends.step(false);
        for (int t = 1; t <= 2; ++t)
        {
            CAPTURE(t);
            publishNested(publications, t);
            CHECK_MESSAGE(backends.step(), backends.refusal());
            CHECK_MESSAGE(backends.poseOnly(), backends.poseOnlyRefusal());
        }
        backends.setProduct("/OverviewProduct");
        publishNested(publications, 3);
        // The step refuses its pose-only window after the fact and takes the ordinary path, which rebinds the cameras.
        CHECK_FALSE(backends.step());
        CHECK_FALSE(backends.poseOnly());
        CHECK(backends.poseOnlyRefusal() == "pose-only product cameras changed");
        CHECK(backends.refusal().find("pose-only product cameras changed") != std::string::npos);
        CHECK(backends.graphDifference({ "/Overview" }) == "");
        // Once the ordinary path has bound the new camera, windows are pose-only again.
        publishNested(publications, 4);
        CHECK_MESSAGE(backends.step(), backends.refusal());
        CHECK_MESSAGE(backends.poseOnly(), backends.poseOnlyRefusal());
        CHECK(backends.graphDifference({ "/Overview", "/Body/Rider", "/Carrier/Boom/Cube" }) == "");
    }

    TEST_CASE("Bindings that pose-only windows cannot read leave certified windows to the named proof")
    {
        std::optional<ScopedEnvironment> pattern;
        std::function<void(TwinStage&)> prepare = [](TwinStage&) {};
        // P's reads refuse an independent localMatrix and a plain worldMatrix; either makes the graph a hierarchy.
        bool worldOnly = false;
        SUBCASE("a kinematic body that retains an independent localMatrix")
        {
            prepare = [](TwinStage& stage)
            { stage.setTranslation("/Carrier", "localMatrix", 2.0, 0.0, 0.0, stage.getWriteFloor() + 1); };
        }
        SUBCASE("a prim below a body that retains worldMatrix")
        {
            prepare = [](TwinStage& stage)
            { stage.setTranslation("/Body/Cube", "worldMatrix", -2.0, 0.0, 0.0, stage.getWriteFloor() + 1); };
        }
        SUBCASE("the pattern proof")
        {
            pattern.emplace("OVR_JOURNAL_PATTERN_PROOF", "1");
            worldOnly = true;
        }
        TwinStage stage(g_kNestedPoseOnlyScene);
        PoseOnlyWindows publications(stage);
        IncrementalTwin backends(stage);
        prepare(stage);
        startNested(publications, backends);
        for (int t = 1; t <= 3; ++t)
        {
            CAPTURE(t);
            publishNested(publications, t);
            (void)backends.step();
            CHECK_FALSE(backends.poseOnly());
            CHECK(backends.poseOnlyRefusal() == "pose-only window ineligible");
            CHECK(backends.worldOnly() == worldOnly);
        }
        CHECK(backends.consumerDifference(g_kNestedConsumers) == "");
        CHECK(backends.snapshotDifference() == "");
    }

    TEST_CASE("Reset flips below a body rebind the pose-only window as the ordinary decoder reads them")
    {
        TwinStage stage(g_kNestedPoseOnlyScene);
        PoseOnlyWindows publications(stage);
        IncrementalTwin backends(stage);
        startNested(publications, backends);
        int t = 0;
        const auto certified = [&](bool poseOnly)
        {
            for (int i = 0; i < 2; ++i)
            {
                CAPTURE(t);
                publishNested(publications, ++t);
                CHECK_MESSAGE(backends.step(), backends.refusal());
                CHECK(backends.poseOnly() == poseOnly);
            }
        };
        certified(true);
        // Set, then clear, /Carrier/Cube's reset through ordinary steps; both are ordinary decoder values.
        stage.setResetXformStack("/Carrier/Cube", true, stage.getWriteFloor() + 1);
        backends.step();
        certified(true);
        stage.setResetXformStack("/Carrier/Cube", false, stage.getWriteFloor() + 1);
        backends.step();
        certified(true);
        CHECK(backends.consumerDifference(g_kNestedConsumers) == "");
        CHECK(backends.snapshotDifference() == "");
    }
}

namespace
{

// A body with a cube and a Material, which holds no transform, below it, and the shared camera.
constexpr const char* g_kMaterialBodyScene = R"usda(
def Xform "Body"
{
    double3 xformOp:translate = (-2, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]

    def Cube "Cube"
    {
        color3f[] primvars:displayColor = [(1, 1, 1)]
        double size = 0.5
    }

    def Material "Look"
    {
    }
}
)usda";

} // namespace

TEST_SUITE("isaacsim.rendering.lite.gl pose-only journal steps below drivers")
{
    TEST_CASE("A body that moves on an ordinary step and returns as its world alone needs its rider's world row")
    {
        // An ordinary step moves /Body; the next window returns it to the pose of the binding's last publication by
        // writing its world alone, which leaves /Body/Cube without a world row. The body moved since the step before,
        // so the pose-only window refuses; a binding that compared with its stale last publication would not.
        TwinStage stage("#usda 1.0\n" + std::string(g_kMaterialBodyScene) + g_kSceneSuffix);
        PoseOnlyWindows publications(stage);
        IncrementalTwin backends(stage);
        const auto publish = [&](double x, const std::set<std::string>& worldsOnly = {}) {
            return publications.publish({}, { { "/Body", { x, 0.0, 0.0 } } }, {}, worldsOnly);
        };
        publish(-2.0);
        backends.step();
        publish(-2.0);
        backends.step(false);
        REQUIRE(backends.worldOnly());
        for (const double x : { -1.5, -2.0 })
        {
            publish(x);
            CHECK_MESSAGE(backends.step(), backends.refusal());
            CHECK_MESSAGE(backends.poseOnly(), backends.poseOnlyRefusal());
        }
        // A body at rest since the previous step needs no world row below it, whatever moved the step before.
        publish(-2.0, { "/Body" });
        CHECK_MESSAGE(backends.step(), backends.refusal());
        CHECK_MESSAGE(backends.poseOnly(), backends.poseOnlyRefusal());
        publish(-1.0);
        backends.step(false);
        publish(-2.0, { "/Body" });
        CHECK_MESSAGE(backends.step(), backends.refusal());
        CHECK_FALSE(backends.poseOnly());
        CHECK(backends.poseOnlyRefusal() == "pose-only world without a row /Body/Cube");
        CHECK(backends.graphDifference({ "/Body/Cube" }) == "");
        CHECK(backends.snapshotDifference() == "");
    }

    TEST_CASE("The pattern proof leaves a resetting body with a retained world below it to the named proof")
    {
        // Every driver resets, so only the pattern proof's own rule (no retained world below a body) applies.
        ScopedEnvironment pattern("OVR_JOURNAL_PATTERN_PROOF", "1");
        TwinStage stage("#usda 1.0\n" + std::string(g_kMaterialBodyScene) + g_kSceneSuffix);
        PoseOnlyWindows publications(stage);
        IncrementalTwin backends(stage);
        const auto publish = [&](double x) { return publications.publish({}, { { "/Body", { x, 0.0, 0.0 } } }, {}); };
        publish(-2.0);
        backends.step();
        publish(-2.0);
        backends.step(false);
        REQUIRE(backends.worldOnly());
        for (const double x : { -1.5, -1.0 })
        {
            CAPTURE(x);
            publish(x);
            (void)backends.step();
            CHECK_FALSE(backends.poseOnly());
            CHECK(backends.poseOnlyRefusal() == "pose-only window ineligible");
            CHECK(backends.graphDifference({ "/Body/Cube" }) == "");
        }
        CHECK(backends.snapshotDifference() == "");
    }
}
