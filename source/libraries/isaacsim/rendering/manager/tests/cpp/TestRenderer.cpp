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

// Renderer participant tests: the OVRTX renderer attached to an OVStage stage and driven through a client
// orchestration Simulation. They need a GPU.

#include "AsyncPresentation.hpp"
#include "DmaBufOutputLibrary.hpp"
#include "GpuPresentation.hpp"
#include "InputWindowLibrary.hpp"
#include "NativeTextureReadback.hpp"
#include "RendererBackend.hpp"
#include "RendererCounts.hpp"
#include "RendererInputs.hpp"
#include "RtxConfig.hpp"

#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/ManagedAccess.hpp>
#include <isaacsim/common/cuda/CudaRuntime.hpp>
#include <isaacsim/common/frames/Frame.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/common/ovstage/StageInputWatermarks.hpp>
#include <isaacsim/common/system/SharedLibrary.hpp>
#include <isaacsim/context/local/LocalContext.hpp>
#include <isaacsim/context/usd/Backend.hpp>
#include <isaacsim/rendering/manager/Frame.hpp>
#include <isaacsim/rendering/manager/Renderer.hpp>
#include <isaacsim/rendering/manager/StageRenderer.hpp>
#include <isaacsim/rendering/registration/DmaBufOutput.h>
#include <isaacsim/rendering/registration/ProviderConfig.hpp>
#include <isaacsim/simulation/Simulation.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>

#include <IsaacSimTest.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <future>
#include <iterator>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#if defined(__linux__)
#    include <sys/mman.h>
#    include <sys/stat.h>

#    include <cuda.h>
#    include <dlfcn.h>
#endif

namespace
{

namespace array = isaacsim::common::array;
namespace interfaces = isaacsim::common::interfaces;
namespace local = isaacsim::context::local;
namespace orchestration = isaacsim::simulation;
namespace ovstage = isaacsim::usd::ovstage;
namespace manager = isaacsim::rendering::manager;
namespace registration = isaacsim::rendering::registration;
namespace details = isaacsim::rendering::manager::details;

constexpr char g_kProduct[] = "/Render/Product";
constexpr char g_kColor[] = "/Render/Product/LdrColor";
constexpr char g_kCamera[] = "/World/Camera";
constexpr interfaces::Duration g_kFrame{ 16'666'667 };

// A white cube in front of a camera that looks down -Z from above it.
constexpr char g_kScene[] = ISAACSIM_TEST_STAGE_HEADER R"usda(def Xform "World"
{
    def Cube "Cube"
    {
        double size = 2
        color3f[] primvars:displayColor = [(1, 1, 1)]
    }
    def DistantLight "Light"
    {
        float inputs:intensity = 3000
        float inputs:angle = 1
    }
    def DomeLight "Dome"
    {
        float inputs:intensity = 1000
    }
    def Camera "Camera"
    {
        float focalLength = 24
        float2 clippingRange = (0.1, 1000)
        double3 xformOp:translate = (0, 0, 10)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
}
def Scope "Render"
{
    def RenderProduct "Product"
    {
        rel camera = </World/Camera>
        rel orderedVars = [</Render/Product/LdrColor>]
        uniform int2 resolution = (64, 48)

        def RenderVar "LdrColor"
        {
            uniform string sourceName = "LdrColor"
            uniform token dataType = "color4f"
        }
    }
}
)usda";

using isaacsim::rendering::manager::tests::RtxConfig;

/** @brief RTX settings of an anonymous-namespace type whose name matches one in OtherSettings.cpp. */
class Settings final : public RtxConfig
{
public:
    std::shared_ptr<const registration::ProviderConfig> clone() const override
    {
        return std::make_shared<Settings>(*this);
    }
};

/** @brief A stage with a camera and a render product, simulated with a Renderer participant. */
class World
{
public:
    explicit World(manager::FrameDevice device = manager::FrameDevice::eCpu,
                   bool gpuPresentation = false,
                   bool secondProduct = false,
                   std::string scene = g_kScene,
                   std::shared_ptr<const registration::ProviderConfig> providerConfig = std::make_shared<RtxConfig>(),
                   bool cpuReadback = true)
    {
        REQUIRE(manager::registerRendererSchemas(RtxConfig()));
        if (secondProduct)
        {
            scene += R"usda(def RenderProduct "OtherProduct" {
                    rel camera = </World/Camera>
                    rel orderedVars = [</Render/Product/LdrColor>]
                    int2 resolution = (32, 24)
            })usda";
        }
        stageId = ovstage::importStageFromString(scene);
        REQUIRE(stageId >= 0);
        // Cold shader compilation on CI can exceed the ordinary 60-second startup budget.
        simulation = std::make_shared<orchestration::Simulation>(stageId, std::chrono::seconds(420));
        REQUIRE(simulation->create());
        auto borrowed = local::makeLocalContext(stageId, isaacsim::context::usd::Backend::eOvStage);
        REQUIRE_MESSAGE(borrowed, (borrowed ? std::string() : borrowed.getError().message));
        context = borrowed.getValue();
        manager::RendererConfig config;
        config.renderProducts = { g_kProduct };
        if (secondProduct)
        {
            config.renderProducts.push_back("/OtherProduct");
        }
        config.device = device;
        config.gpuPresentation = gpuPresentation;
        config.cpuReadback = cpuReadback;
        config.providerConfig = std::move(providerConfig);
        participant = manager::makeRenderer(config).getValue();
        REQUIRE(simulation->attachParticipant("viewport", participant, 1));
    }

    ~World()
    {
        if (simulation)
        {
            static_cast<void>(simulation->close());
        }
        participant.reset();
        simulation.reset();
        context.reset();
        if (stageId >= 0)
        {
            ovstage::closeStage(stageId);
        }
    }

    interfaces::Values::ArrayList frame(const std::string& product = g_kProduct) const
    {
        auto read = context->read(g_kColor, isaacsim::common::frames::frameAttribute(product));
        REQUIRE_MESSAGE(read, (read ? std::string() : read.getError().message));
        return std::get<interfaces::Values::ArrayList>(read.getValue().getStorage());
    }

    /** @brief Sum of the color channels of a frame. */
    static uint64_t brightness(const interfaces::Values::ArrayList& frame)
    {
        const auto pixels = frame[1]
                                .toDtype(array::Dtype::Int64())
                                .reshape({ static_cast<int64_t>(frame[1].size()) })
                                .get<std::vector<int64_t>>();
        uint64_t sum = 0;
        for (size_t index = 0; index < pixels.size(); ++index)
        {
            if (index % 4 != 3)
            {
                sum += static_cast<uint64_t>(pixels[index]);
            }
        }
        return sum;
    }

    int64_t stageId = -1;
    std::shared_ptr<orchestration::Simulation> simulation;
    /** @brief A context over the stage, through which the test reads frames and writes input. */
    std::shared_ptr<local::LocalContext> context;
    std::shared_ptr<manager::Renderer> participant;
};

/** @brief RTX library settings that record what each application saw, and can be made to fail. */
class RecordingConfig final : public RtxConfig
{
public:
    explicit RecordingConfig(bool fail = false) : m_fail(fail)
    {
    }

    interfaces::Result<void> apply(const registration::ProviderExtensions& extensions) const override
    {
        rendererGiven = extensions.getRenderer() != nullptr;
        unknownExtensionMissing = extensions.queryExtension("isaacsim.test.unknown") == nullptr;
        ++applied;
        if (throwNext.exchange(false))
        {
            throw std::runtime_error("settings threw");
        }
        if (m_fail || failNext.exchange(false))
        {
            return interfaces::Unexpected(
                interfaces::Status{ interfaces::StatusCode::eInternalError, "settings rejected", {} });
        }
        return {};
    }

    mutable std::atomic<int> applied{ 0 };
    // Makes the next application fail once.
    mutable std::atomic<bool> failNext{ false };
    // Makes the next application throw once.
    mutable std::atomic<bool> throwNext{ false };
    mutable std::atomic<bool> rendererGiven{ false };
    mutable std::atomic<bool> unknownExtensionMissing{ false };

private:
    bool m_fail;
};

#if defined(__linux__)
/** @brief Probe optional native export through the renderer's image-fallback contract. */
bool hasNativeTextureExport()
{
    World world(manager::FrameDevice::eCuda, true);
    REQUIRE(world.simulation->step(g_kFrame));
    const auto frame = world.frame();
    REQUIRE(World::brightness(frame) > 0);
    const auto image = isaacsim::common::frames::decodeFrameImage(interfaces::Values(frame));
    const bool available = image && !image->describe().is_null();
    if (std::getenv("ISAACSIM_REQUIRE_NATIVE_TEXTURE"))
    {
        REQUIRE_MESSAGE(available, "Native texture export is required on this test host");
    }
    if (!available)
    {
        MESSAGE("Native texture export is unavailable on this driver; skipping direct-copy assertions");
    }
    return available;
}
#endif

/** @brief Releases the renderer system after the last test, before the process exits. */
struct ReleaseRendererSystem final : doctest::IReporter
{
    explicit ReleaseRendererSystem(const doctest::ContextOptions&)
    {
    }

    void report_query(const doctest::QueryData&) override
    {
    }
    void test_run_start() override
    {
    }
    void test_run_end(const doctest::TestRunStats&) override
    {
        manager::releaseRendererSystem();
    }
    void test_case_start(const doctest::TestCaseData&) override
    {
    }
    void test_case_reenter(const doctest::TestCaseData&) override
    {
    }
    void test_case_end(const doctest::CurrentTestCaseStats&) override
    {
    }
    void test_case_exception(const doctest::TestCaseException&) override
    {
    }
    void subcase_start(const doctest::SubcaseSignature&) override
    {
    }
    void subcase_end() override
    {
    }
    void log_assert(const doctest::AssertData&) override
    {
    }
    void log_message(const doctest::MessageData&) override
    {
    }
    void test_case_skipped(const doctest::TestCaseData&) override
    {
    }
};

DOCTEST_REGISTER_LISTENER("release-renderer-system", 1, ReleaseRendererSystem);

#if defined(__linux__)
/** @brief The test library that adds the DMA-BUF output extension; see DmaBufOutputLibrary.hpp. */
class DmaBufOutput
{
public:
    /** @brief Whether this run uses the test library. */
    static bool available()
    {
        return std::getenv("ISAACSIM_TEST_DMA_BUF_OUTPUT_LIBRARY") != nullptr;
    }

    /**
     * @brief Whether this run uses the test library with this configuration; see DmaBufOutputLibrary.hpp.
     * @param[in] table The tables it offers: "isaacsim", "raster", "both" or "none".
     * @param[in] late Which tables it offers only once a renderer exists: "" for none, "1" for all, or "isaacsim".
     * @param[in] rasterProvider Whether it answers ovrtx.raster.provider.
     */
    static bool configured(std::string_view table, std::string_view late, bool rasterProvider)
    {
        const char* offered = std::getenv("ISAACSIM_TEST_DMA_BUF_OUTPUT_TABLE");
        const char* lateTables = std::getenv("ISAACSIM_TEST_DMA_BUF_OUTPUT_LATE");
        return available() && (offered ? offered : "isaacsim") == table && (lateTables ? lateTables : "") == late &&
               (std::getenv("ISAACSIM_TEST_DMA_BUF_OUTPUT_RASTER_PROVIDER") != nullptr) == rasterProvider;
    }

    /** @brief Whether the library offers the renderer's table only, which the manager adapts. */
    static bool raster()
    {
        const char* offered = std::getenv("ISAACSIM_TEST_DMA_BUF_OUTPUT_TABLE");
        return offered && std::string_view(offered) == "raster";
    }

    /** @brief The value the library's set_enabled() receives for a mode: the mode, or through the renderer's table,
     * whether it exports. */
    static int32_t mode(int32_t selected)
    {
        return raster() ? static_cast<int32_t>(selected != ISAACSIM_DMA_BUF_OUTPUT_DISABLED) : selected;
    }

    /** @brief Settings that name the test library. */
    static std::shared_ptr<const registration::ProviderConfig> config()
    {
        const char* library = std::getenv("ISAACSIM_TEST_DMA_BUF_OUTPUT_LIBRARY");
        REQUIRE(library);
        // The library links the RTX one, which World loads with the global symbols it requires first.
        return std::make_shared<registration::ProviderConfig>(library);
    }

    /**
     * @brief Load the test library, which renderers then share, find its entry points, and restore its default
     *        behavior, which an earlier test case may have changed; after config().
     */
    DmaBufOutput()
    {
        // Never closed: renderers keep the library loaded anyway.
        void* library = dlopen(std::getenv("ISAACSIM_TEST_DMA_BUF_OUTPUT_LIBRARY"), RTLD_NOW);
        REQUIRE(library);
        m_counts = reinterpret_cast<GetDmaBufOutputCounts>(dlsym(library, g_kGetDmaBufOutputCounts));
        m_setMode = reinterpret_cast<SetDmaBufOutputMode>(dlsym(library, g_kSetDmaBufOutputMode));
        m_skipAll = reinterpret_cast<SkipAllHostPixels>(dlsym(library, g_kSkipAllHostPixels));
        m_setMapFault = reinterpret_cast<SetDmaBufOutputMapFault>(dlsym(library, g_kSetDmaBufOutputMapFault));
        m_setFetchFault = reinterpret_cast<SetDmaBufOutputFetchFault>(dlsym(library, g_kSetDmaBufOutputFetchFault));
        REQUIRE(m_counts);
        REQUIRE(m_setFetchFault);
        REQUIRE(m_setMode);
        REQUIRE(m_skipAll);
        REQUIRE(m_setMapFault);
        m_setMode(DmaBufOutputMode::eExport);
        m_skipAll(false);
        m_setMapFault(DmaBufOutputMapFault::eNone);
        m_setFetchFault(DmaBufOutputFetchFault::eNone);
    }

    DmaBufOutputCounts counts() const
    {
        return m_counts();
    }

    void setMode(DmaBufOutputMode mode) const
    {
        m_setMode(mode);
    }

    void skipAllHostPixels(bool skip) const
    {
        m_skipAll(skip);
    }

    void setMapFault(DmaBufOutputMapFault fault) const
    {
        m_setMapFault(fault);
    }

    void setFetchFault(DmaBufOutputFetchFault fault) const
    {
        m_setFetchFault(fault);
    }

private:
    GetDmaBufOutputCounts m_counts = nullptr;
    SetDmaBufOutputMode m_setMode = nullptr;
    SkipAllHostPixels m_skipAll = nullptr;
    SetDmaBufOutputMapFault m_setMapFault = nullptr;
    SetDmaBufOutputFetchFault m_setFetchFault = nullptr;
};

/** @brief The test scene, whose product orders a half-float RenderVar after its RGBA8 one. */
std::string sceneWithHalfFloatVar()
{
    std::string scene(g_kScene);
    const std::string ordered = "rel orderedVars = [</Render/Product/LdrColor>]";
    scene.replace(scene.find(ordered), ordered.size(),
                  "rel orderedVars = [</Render/Product/LdrColor>, </Render/Product/HdrColor>]");
    const std::string var = "def RenderVar \"LdrColor\"";
    scene.insert(scene.find(var), R"usda(def RenderVar "HdrColor"
        {
            uniform string sourceName = "HdrColor"
            uniform token dataType = "color4h"
        }
        )usda");
    return scene;
}

/** @brief The frame of the half-float RenderVar of sceneWithHalfFloatVar(). */
interfaces::Values::ArrayList halfFloatFrame(const interfaces::IData& data)
{
    auto read = data.read("/Render/Product/HdrColor", isaacsim::common::frames::frameAttribute(g_kProduct));
    REQUIRE_MESSAGE(read, (read ? std::string() : read.getError().message));
    return std::get<interfaces::Values::ArrayList>(read.getValue().getStorage());
}

/** @brief Packed RGBA8 pixels of a linear DMA-BUF image, read through its descriptor. */
std::vector<uint8_t> readLinearImage(const isaacsim::common::frames::NativeImage& image)
{
    const auto description = image.describe();
    REQUIRE_FALSE(description.is_null());
    const auto& pixmap = description["handle"]["nativePixmap"];
    REQUIRE(pixmap["modifier"] == "0");
    const auto& plane = pixmap["planes"][0];
    const int descriptor = plane["fd"].get<int>();
    const size_t stride = plane["stride"].get<size_t>();
    const size_t size = plane["size"].get<size_t>();
    const size_t width = description["codedSize"]["width"].get<size_t>();
    const size_t height = description["codedSize"]["height"].get<size_t>();
    REQUIRE(stride >= width * 4);
    REQUIRE(size >= stride * height);
    void* memory = mmap(nullptr, size, PROT_READ, MAP_SHARED, descriptor, 0);
    REQUIRE(memory != MAP_FAILED);
    std::vector<uint8_t> pixels;
    pixels.reserve(width * height * 4);
    for (size_t row = 0; row < height; ++row)
    {
        const auto* begin = static_cast<const uint8_t*>(memory) + row * stride;
        pixels.insert(pixels.end(), begin, begin + width * 4);
    }
    munmap(memory, size);
    return pixels;
}

/** @brief Host pixels of a frame, as packed bytes. */
std::vector<uint8_t> hostPixels(const interfaces::Values::ArrayList& frame)
{
    const auto host = frame[1].toDevice(array::Device::Cpu());
    return host.reshape({ static_cast<int64_t>(host.size()) }).get<std::vector<uint8_t>>();
}

/** @brief Sum of the color channels of packed RGBA8 pixels. */
uint64_t brightness(const std::vector<uint8_t>& pixels)
{
    uint64_t sum = 0;
    for (size_t index = 0; index < pixels.size(); ++index)
    {
        sum += index % 4 != 3 ? pixels[index] : 0;
    }
    return sum;
}
#endif

} // namespace

TEST_SUITE("Renderer participant")
{
    TEST_CASE("a library without selection outlines rejects a selection")
    {
        class NoSelection final : public registration::ProviderConfig
        {
        public:
            NoSelection() : registration::ProviderConfig("/providers/libprovider.so")
            {
            }

            bool supportsSelectionOutline() const override
            {
                return false;
            }
        };
        manager::RendererConfig config;
        config.providerConfig = std::make_shared<NoSelection>();
        const auto noSelection = manager::makeRenderer(config).getValue();
        CHECK_FALSE(noSelection->supportsSelectionOutline());
        CHECK(noSelection->setSelectionOutline({ "/World/Cube" }).getError().code ==
              interfaces::StatusCode::eNotSupported);
        config.providerConfig = std::make_shared<registration::ProviderConfig>("/providers/libprovider.so");
        const auto selecting = manager::makeRenderer(config).getValue();
        CHECK(selecting->supportsSelectionOutline());
        CHECK(selecting->setSelectionOutline({ "/World/Cube" }));
    }

    TEST_CASE("a renderer reports that its outputs write only through its WorldState")
    {
        manager::RendererConfig config;
        config.providerConfig = std::make_shared<registration::ProviderConfig>("/providers/libprovider.so");
        const auto renderer = manager::makeRenderer(config).getValue();
        // Frames, output errors and pick answers go through WorldState; the renderer makes no native stage write.
        CHECK(renderer->lastOutputWrites() == isaacsim::common::ovstage::NativeOutputWrites::eWorldStateOnly);
    }

    TEST_CASE("a renderer declares the transforms of the physics bodies, and the inputs its config adds")
    {
        const std::vector<std::string> bodies{ "/World/Cube", "/World/Robot/Link" };
        const std::vector<isaacsim::common::ovstage::NativeInput> configured{ { { "/World/Light" }, "inputs:intensity" } };
        const auto inputs = manager::makeRendererInputs(bodies, configured);
        REQUIRE_EQ(inputs.size(), 3u);
        CHECK_EQ(inputs[0].attribute, "omni:xform");
        CHECK_EQ(inputs[1].attribute, "omni:resetXformStack");
        CHECK_EQ(inputs[0].paths, bodies);
        CHECK_EQ(inputs[1].paths, bodies);
        CHECK_EQ(inputs[2].attribute, "inputs:intensity");
        CHECK_EQ(inputs[2].paths, std::vector<std::string>{ "/World/Light" });
        // A stage without physics bodies declares only what the configuration adds.
        CHECK_EQ(manager::makeRendererInputs({}, configured).size(), 1u);
    }

    TEST_CASE("a renderer rejects configured inputs that a joined context would reject")
    {
        manager::RendererConfig config;
        config.providerConfig = std::make_shared<registration::ProviderConfig>("/providers/libprovider.so");
        CHECK(manager::makeRenderer(config));
        // Before initialization, a renderer declares what its config adds.
        config.inputs = { { { "/World/Light" }, "inputs:intensity" } };
        const auto renderer = manager::makeRenderer(config);
        REQUIRE(renderer);
        CHECK_EQ(renderer.getValue()->getNativeInputs().size(), 1u);
        for (const char* attribute : { "", "inputs:*", "_hidden", "usd-bookkeeping" })
        {
            config.inputs = { { { "/World/Light" }, attribute } };
            const auto rejected = manager::makeRenderer(config);
            REQUIRE_FALSE(rejected);
            CHECK(rejected.getError().code == interfaces::StatusCode::eInvalidArgument);
        }
        config.inputs = { { { "/World/Light", "Light" }, "inputs:intensity" } };
        CHECK_FALSE(manager::makeRenderer(config));
        config.inputs = { { { "" }, "inputs:intensity" } };
        CHECK_FALSE(manager::makeRenderer(config));
        // An input with no prims reads nothing.
        config.inputs = { { {}, "inputs:intensity" } };
        const auto empty = manager::makeRenderer(config);
        REQUIRE_FALSE(empty);
        CHECK(empty.getError().code == interfaces::StatusCode::eInvalidArgument);
    }

    TEST_CASE("a renderer lists the enabled physics bodies of its stage at initialization")
    {
        const auto stageId = ovstage::importStageFromString(ISAACSIM_TEST_STAGE_HEADER R"usd(def Xform "World"
{
    def Cube "Body" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def Cube "Kinematic" (prepend apiSchemas = ["PhysicsRigidBodyAPI"])
    {
        bool physics:kinematicEnabled = 1
    }
    def Cube "Disabled" (prepend apiSchemas = ["PhysicsRigidBodyAPI"])
    {
        bool physics:rigidBodyEnabled = 0
    }
    def Cube "Ground" (prepend apiSchemas = ["PhysicsCollisionAPI"]) {}
    def Xform "Robot" (prepend apiSchemas = ["PhysicsArticulationRootAPI"])
    {
        def Cube "LinkB" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
        def Cube "LinkA" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    }
}
)usd");
        REQUIRE(stageId >= 0);
        auto state = ovstage::WorldState::create(stageId).getValue();
        manager::RendererConfig config;
        config.providerConfig = std::make_shared<registration::ProviderConfig>("/providers/libprovider.so");
        config.inputs = { { { "/World/Light" }, "inputs:intensity" } };
        auto participant = manager::makeRenderer(config).getValue();
        const uint64_t input = state->getWriteFloor().getValue();
        const isaacsim::common::ovstage::NativeStage native{ ovstage::getStagePtr(stageId), stageId };
        // The library does not exist, so initialization fails after the bodies were listed.
        CHECK_FALSE(participant->initializeNative({ native, input, input + 1 }));
        const auto inputs = participant->getNativeInputs();
        REQUIRE_EQ(inputs.size(), 3u);
        const std::vector<std::string> bodies{ "/World/Body", "/World/Kinematic", "/World/Robot/LinkA",
                                               "/World/Robot/LinkB" };
        CHECK_EQ(inputs[0].attribute, "omni:xform");
        CHECK_EQ(inputs[0].paths, bodies);
        CHECK_EQ(inputs[1].attribute, "omni:resetXformStack");
        CHECK_EQ(inputs[1].paths, bodies);
        CHECK_EQ(inputs[2].attribute, "inputs:intensity");
        CHECK_EQ(inputs[2].paths, std::vector<std::string>{ "/World/Light" });
        participant.reset();
        state.reset();
        ovstage::closeStage(stageId);
    }

    TEST_CASE("a renderer counts every body as enabled when the enabled flags are not one boolean per body")
    {
        // Population stores an imported flag as the schema's bool, but a write through the API keeps its own type.
        const auto stageId = ovstage::createStage();
        for (const char* path : { "/World/Body", "/World/Odd" })
        {
            ovstage::definePrim(stageId, path, "Cube");
            ovstage::applyApi(stageId, path, "PhysicsRigidBodyAPI");
        }
        const auto flag = [&](const char* path, const char* type, const ovstage::AttributeValues& value)
        {
            REQUIRE(ovstage::createPrimAttribute(stageId, path, "physics:rigidBodyEnabled", type));
            REQUIRE(ovstage::setPrimAttributeValues(stageId, { path }, "physics:rigidBodyEnabled", value) ==
                    std::vector<bool>{ true });
        };
        SUBCASE("An integer flag")
        {
            flag("/World/Odd", "int", array::Array(std::vector<int32_t>{ 0 }));
        }
        SUBCASE("A text flag beside a boolean one, which cannot be read together")
        {
            flag("/World/Body", "bool", array::Array(std::vector<uint8_t>{ 0 }, array::Dtype::Bool()));
            flag("/World/Odd", "token", std::vector<std::string>{ "false" });
        }
        SUBCASE("A flag of two booleans")
        {
            flag("/World/Odd", "bool[]",
                 array::Array(std::vector<uint8_t>{ 0, 0 }, array::Dtype::Bool()).reshape(array::Shape{ 1, 2 }));
        }
        auto state = ovstage::WorldState::create(stageId).getValue();
        manager::RendererConfig config;
        config.providerConfig = std::make_shared<registration::ProviderConfig>("/providers/libprovider.so");
        auto participant = manager::makeRenderer(config).getValue();
        const uint64_t input = state->getWriteFloor().getValue();
        const isaacsim::common::ovstage::NativeStage native{ ovstage::getStagePtr(stageId), stageId };
        // Only the library, which does not exist, fails initialization; the flag does not.
        const auto initialized = participant->initializeNative({ native, input, input + 1 });
        REQUIRE_FALSE(initialized);
        CHECK_MESSAGE(
            initialized.getError().message.find("enabled flag") == std::string::npos, initialized.getError().message);
        const auto inputs = participant->getNativeInputs();
        REQUIRE_EQ(inputs.size(), 2u);
        const std::vector<std::string> bodies{ "/World/Body", "/World/Odd" };
        CHECK_EQ(inputs[0].attribute, "omni:xform");
        CHECK_EQ(inputs[0].paths, bodies);
        CHECK_EQ(inputs[1].attribute, "omni:resetXformStack");
        CHECK_EQ(inputs[1].paths, bodies);
        participant.reset();
        state.reset();
        ovstage::closeStage(stageId);
    }

    TEST_CASE("a renderer lists bodies of a stage authored through the API, where no prim holds the enabled flag")
    {
        const auto stageId = ovstage::createStage();
        ovstage::definePrim(stageId, "/World/Body", "Cube");
        ovstage::applyApi(stageId, "/World/Body", "PhysicsRigidBodyAPI");
        auto state = ovstage::WorldState::create(stageId).getValue();
        manager::RendererConfig config;
        config.providerConfig = std::make_shared<registration::ProviderConfig>("/providers/libprovider.so");
        auto participant = manager::makeRenderer(config).getValue();
        const uint64_t input = state->getWriteFloor().getValue();
        const isaacsim::common::ovstage::NativeStage native{ ovstage::getStagePtr(stageId), stageId };
        CHECK_FALSE(participant->initializeNative({ native, input, input + 1 }));
        const auto inputs = participant->getNativeInputs();
        REQUIRE_EQ(inputs.size(), 2u);
        CHECK_EQ(inputs[0].attribute, "omni:xform");
        CHECK_EQ(inputs[0].paths, std::vector<std::string>{ "/World/Body" });
        CHECK_EQ(inputs[1].attribute, "omni:resetXformStack");
        CHECK_EQ(inputs[1].paths, std::vector<std::string>{ "/World/Body" });
        participant.reset();
        state.reset();
        ovstage::closeStage(stageId);
    }

    TEST_CASE("a renderer of an API-authored stage pairs the enabled flags with bodies by path, not by position")
    {
        const auto stageId = ovstage::createStage();
        for (const char* path : { "/World/A", "/World/B" })
        {
            ovstage::definePrim(stageId, path, "Cube");
            ovstage::applyApi(stageId, path, "PhysicsRigidBodyAPI");
        }
        // Only the first body stores the flag, so the flag's only row is not the position of the second body.
        REQUIRE(ovstage::createPrimAttribute(stageId, "/World/A", "physics:rigidBodyEnabled", "bool"));
        REQUIRE(ovstage::setPrimAttributeValues(stageId, { "/World/A" }, "physics:rigidBodyEnabled",
                                                array::Array(std::vector<uint8_t>{ 0 }, array::Dtype::Bool())) ==
                std::vector<bool>{ true });
        auto state = ovstage::WorldState::create(stageId).getValue();
        manager::RendererConfig config;
        config.providerConfig = std::make_shared<registration::ProviderConfig>("/providers/libprovider.so");
        auto participant = manager::makeRenderer(config).getValue();
        const uint64_t input = state->getWriteFloor().getValue();
        const isaacsim::common::ovstage::NativeStage native{ ovstage::getStagePtr(stageId), stageId };
        CHECK_FALSE(participant->initializeNative({ native, input, input + 1 }));
        const auto inputs = participant->getNativeInputs();
        REQUIRE_EQ(inputs.size(), 2u);
        CHECK_EQ(inputs[0].attribute, "omni:xform");
        CHECK_EQ(inputs[0].paths, std::vector<std::string>{ "/World/B" });
        CHECK_EQ(inputs[1].attribute, "omni:resetXformStack");
        CHECK_EQ(inputs[1].paths, std::vector<std::string>{ "/World/B" });
        participant.reset();
        state.reset();
        ovstage::closeStage(stageId);
    }

    TEST_CASE("publishing native images without CPU readback needs GPU presentation")
    {
        manager::RendererConfig config;
        config.renderProducts = { g_kProduct };
        config.providerConfig = std::make_shared<registration::ProviderConfig>("/providers/libprovider.so");
        config.cpuReadback = false;
        CHECK(manager::makeRenderer(config).getError().code == interfaces::StatusCode::eInvalidArgument);
        config.gpuPresentation = true;
        const auto renderer = manager::makeRenderer(config).getValue();
        // Creation loads no library, so CUDA storage for presentation is not chosen yet.
        CHECK(renderer->getConfig().device == manager::FrameDevice::eCpu);
        // GPU presentation exports from either frame memory, so enabling a product needs no library.
        CHECK_NOTHROW(renderer->setProductGpuPresentation(g_kProduct, true));
    }

    TEST_CASE("CPU frames present natively only from a library that exports DMA-BUF images")
    {
        manager::RendererConfig config;
        config.renderProducts = { g_kProduct };
        config.providerConfig = std::make_shared<registration::ProviderConfig>("/providers/libprovider.so");
        const auto missing = manager::makeRenderer(config).getValue();
        CHECK_THROWS_AS(missing->setProductGpuPresentation(g_kProduct, true), std::invalid_argument);
        CHECK_THROWS_AS(missing->setProductGpuPresentation("/Missing", true), std::invalid_argument);
        CHECK_NOTHROW(missing->setProductGpuPresentation(g_kProduct, false));
        // The RTX library loads but copies only CUDA frames.
        config.providerConfig = std::make_shared<RtxConfig>();
        const auto rtx = manager::makeRenderer(config).getValue();
        CHECK_THROWS_WITH_AS(rtx->setProductGpuPresentation(g_kProduct, true),
                             doctest::Contains("exports DMA-BUF images"), std::invalid_argument);
        config.device = manager::FrameDevice::eCuda;
        CHECK_NOTHROW(manager::makeRenderer(config).getValue()->setProductGpuPresentation(g_kProduct, true));
    }

#if defined(__linux__)
    TEST_CASE("a renderer library that forwards to the RTX one keeps its own entry points")
    {
        // Runs with the RTX renderer library loaded and the counting library named; see RendererCounts.hpp.
        const char* counting = std::getenv("ISAACSIM_TEST_NAMED_RENDERER_COUNTS");
        if (!counting)
        {
            return;
        }
        // A configuration that names the counting library but opens the RTX one must not make later configurations
        // that name the counting library render with the RTX library.
        class OpensRtx final : public registration::ProviderConfig
        {
        public:
            explicit OpensRtx(std::string library) : registration::ProviderConfig(std::move(library))
            {
            }

            isaacsim::common::system::SharedLibrary openLibrary() const override
            {
                return RtxConfig().openLibrary();
            }
        };
        REQUIRE(manager::registerRendererSchemas(OpensRtx(counting)));
        CHECK_FALSE(dlopen(counting, RTLD_NOW | RTLD_NOLOAD));
        {
            // Settings with the same name are the renderer's library, even though that name is not a loaded file.
            World opensRtx(
                manager::FrameDevice::eCpu, false, false, std::string(g_kScene), std::make_shared<OpensRtx>(counting));
            REQUIRE(opensRtx.simulation->step(g_kFrame));
            CHECK(opensRtx.participant->setProviderConfig(std::make_shared<OpensRtx>(counting)));
        }
        CHECK_FALSE(dlopen(counting, RTLD_NOW | RTLD_NOLOAD));
        std::optional<World> rtxWorld;
        rtxWorld.emplace();
        REQUIRE(rtxWorld->simulation->step(g_kFrame));
        // Settings for another library are rejected without loading it.
        CHECK(rtxWorld->participant->setProviderConfig(std::make_shared<registration::ProviderConfig>(counting))
                  .getError()
                  .code == interfaces::StatusCode::eInvalidArgument);
        CHECK_FALSE(dlopen(counting, RTLD_NOW | RTLD_NOLOAD));
        // The counting library forwards every other entry point to the RTX library, which is already loaded.
        std::optional<World> named;
        named.emplace(manager::FrameDevice::eCpu, false, false, std::string(g_kScene),
                      std::make_shared<registration::ProviderConfig>(counting));
        REQUIRE(named->simulation->step(g_kFrame));
        void* library = dlopen(counting, RTLD_NOW | RTLD_NOLOAD);
        REQUIRE(library);
        const auto counts = reinterpret_cast<GetRendererCounts>(dlsym(library, g_kGetRendererCounts));
        dlclose(library);
        REQUIRE(counts);
        CHECK(counts().created == 1);
        // Each library keeps its own idle renderer: closing both worlds destroys neither renderer of the counting
        // library, and releasing the renderer systems destroys it.
        named.reset();
        rtxWorld.reset();
        CHECK(counts().destroyed == 0);
        manager::releaseRendererSystem();
        CHECK(counts().destroyed == 1);
    }

    TEST_CASE("closed renderers are taken over by the next world")
    {
        // Runs against the counting renderer library; see RendererCounts.hpp.
        if (!std::getenv("ISAACSIM_TEST_RENDERER_COUNTS"))
        {
            return;
        }
        // The first world loads the renderer library, which provides the counts.
        std::optional<World> first;
        first.emplace();
        REQUIRE(first->simulation->step(g_kFrame));
        const auto counts = reinterpret_cast<GetRendererCounts>(dlsym(RTLD_DEFAULT, g_kGetRendererCounts));
        REQUIRE(counts);
        CHECK(counts().created == 1);
        // A closed world's renderer stays idle, so the next world creates none.
        first.reset();
        CHECK(counts().destroyed == 0);
        std::optional<World> second;
        second.emplace();
        REQUIRE(second->simulation->step(g_kFrame));
        CHECK(counts().created == 1);
        // A world opened while another holds the renderer creates its own.
        std::optional<World> third;
        third.emplace();
        REQUIRE(third->simulation->step(g_kFrame));
        CHECK(counts().created == 2);
        // Only one closed renderer stays idle; the other is destroyed.
        second.reset();
        third.reset();
        CHECK(counts().destroyed == 1);
        // A path to the same library, however it is spelled, shares the library's renderer system: its world takes
        // over the idle renderer instead of creating one.
        const std::filesystem::path library = std::getenv("ISAACSIM_FULL_RTX_LIBRARY");
        std::optional<World> named;
        named.emplace(manager::FrameDevice::eCpu, false, false, std::string(g_kScene),
                      std::make_shared<RtxConfig>((library.parent_path() / "." / library.filename()).string()));
        REQUIRE(named->simulation->step(g_kFrame));
        CHECK(counts().created == 2);
        named.reset();
        CHECK(counts().destroyed == 1);
        // Settings of another type would leave the idle renderer's settings in place, so their world destroys it and
        // creates a renderer.
        std::optional<World> configured;
        configured.emplace(
            manager::FrameDevice::eCpu, false, false, std::string(g_kScene), std::make_shared<RecordingConfig>());
        REQUIRE(configured->simulation->step(g_kFrame));
        CHECK(counts().created == 3);
        CHECK(counts().destroyed == 2);
        configured.reset();
        CHECK(counts().destroyed == 2);
        // Settings of the idle renderer's type take it over and apply before it renders.
        const auto settings = std::make_shared<RecordingConfig>();
        configured.emplace(manager::FrameDevice::eCpu, false, false, std::string(g_kScene), settings);
        REQUIRE(configured->simulation->step(g_kFrame));
        CHECK(counts().created == 3);
        CHECK(settings->applied == 1);
        configured.reset();
        CHECK(counts().destroyed == 2);
        // Distinct settings types are told apart even when their names match, as anonymous-namespace types in two
        // translation units do: the second world does not take over the first one's idle renderer.
        configured.emplace(manager::FrameDevice::eCpu, false, false, std::string(g_kScene), std::make_shared<Settings>());
        REQUIRE(configured->simulation->step(g_kFrame));
        CHECK(counts().created == 4);
        configured.reset();
        configured.emplace(manager::FrameDevice::eCpu, false, false, std::string(g_kScene),
                           isaacsim::rendering::manager::tests::makeOtherSettings());
        REQUIRE(configured->simulation->step(g_kFrame));
        CHECK(counts().created == 5);
        configured.reset();
        CHECK(counts().destroyed == 4);
        // Releasing the renderer system destroys the idle renderer too.
        manager::releaseRendererSystem();
        CHECK(counts().destroyed == 5);
    }

    TEST_CASE("a selection outline does not carry over to the renderer the next world takes over")
    {
        const auto pixels = [](const interfaces::Values::ArrayList& frame)
        {
            return frame[1]
                .toDtype(array::Dtype::Int64())
                .reshape({ static_cast<int64_t>(frame[1].size()) })
                .get<std::vector<int64_t>>();
        };
        const auto difference = [](const std::vector<int64_t>& first, const std::vector<int64_t>& second)
        {
            REQUIRE(first.size() == second.size());
            int64_t total = 0;
            for (size_t index = 0; index < first.size(); ++index)
            {
                total += std::abs(first[index] - second[index]);
            }
            return static_cast<double>(total) / static_cast<double>(first.size());
        };
        const auto converge = [](World& world)
        {
            for (int frame = 0; frame < 16; ++frame)
            {
                REQUIRE(world.simulation->step(g_kFrame));
            }
        };
        std::vector<int64_t> selected;
        {
            World first;
            REQUIRE(first.participant->setSelectionOutline({ "/World/Cube" }));
            converge(first);
            selected = pixels(first.frame());
        }
        World takenOver;
        converge(takenOver);
        World created;
        converge(created);
        const auto fresh = pixels(created.frame());
        CHECK(difference(pixels(takenOver.frame()), fresh) * 5 < difference(selected, fresh));
    }

    TEST_CASE("a renderer taken over from a closed world renders only the new stage")
    {
        // Converged images of the same stage differ only by sampling noise; the cube changes them far more.
        const auto pixels = [](const interfaces::Values::ArrayList& frame)
        {
            return frame[1]
                .toDtype(array::Dtype::Int64())
                .reshape({ static_cast<int64_t>(frame[1].size()) })
                .get<std::vector<int64_t>>();
        };
        const auto difference = [](const std::vector<int64_t>& first, const std::vector<int64_t>& second)
        {
            REQUIRE(first.size() == second.size());
            int64_t total = 0;
            for (size_t index = 0; index < first.size(); ++index)
            {
                total += std::abs(first[index] - second[index]);
            }
            return static_cast<double>(total) / static_cast<double>(first.size());
        };
        const auto converge = [](World& world)
        {
            for (int frame = 0; frame < 16; ++frame)
            {
                REQUIRE(world.simulation->step(g_kFrame));
            }
        };
        std::string empty = g_kScene;
        const auto cube = empty.find("    def Cube \"Cube\"");
        REQUIRE(cube != std::string::npos);
        empty.erase(cube, empty.find("    def DistantLight") - cube);
        std::vector<int64_t> withCube;
        {
            World first(manager::FrameDevice::eCpu, false, false, g_kScene);
            converge(first);
            withCube = pixels(first.frame());
        }
        // The closed world's renderer is idle once its last image is released, so this world takes it over.
        World takenOver(manager::FrameDevice::eCpu, false, false, empty);
        converge(takenOver);
        // The renderer stays with the world that holds it, so this world creates a new one.
        World created(manager::FrameDevice::eCpu, false, false, empty);
        converge(created);
        const auto reused = pixels(takenOver.frame());
        const auto fresh = pixels(created.frame());
        MESSAGE("reused vs new: " << difference(reused, fresh) << ", reused vs cube: " << difference(reused, withCube));
        CHECK(difference(reused, fresh) * 10 < difference(reused, withCube));
    }

    TEST_CASE("asynchronous CUDA presentation completes paused frames and preserves pixels across resize and close")
    {
        namespace frames = isaacsim::common::frames;
        World world(manager::FrameDevice::eCuda, true);
        REQUIRE(world.simulation->step(g_kFrame));
        const auto first = world.frame();
        auto image = frames::decodeFrameImage(interfaces::Values(first));
        REQUIRE(image);
        // No further step is required for this publication to become readable.
        auto description = image->describe();
        if (!std::getenv("ISAACSIM_REQUIRE_NATIVE_TEXTURE") && description.is_null())
        {
            CHECK(World::brightness(first) > 0);
            return;
        }
        REQUIRE_FALSE(description.is_null());
        const auto bytes = first[1].reshape({ static_cast<int64_t>(first[1].size()) }).get<std::vector<uint8_t>>();
        native_texture_test::TextureReader reader(0);
        native_texture_test::TextureReader::Image imported(reader, description);
        CHECK(imported.read() == bytes);
        REQUIRE(world.context->write(
            g_kProduct, "resolution", array::Array(std::vector<int32_t>{ 79, 53 }).reshape({ 1, 2 })));
        REQUIRE(world.simulation->step(g_kFrame));
        const auto resized = world.frame();
        auto resizedImage = frames::decodeFrameImage(interfaces::Values(resized));
        REQUIRE(resizedImage);
        auto resizedDescription = resizedImage->describe();
        CHECK(resizedDescription["codedSize"]["width"] == 79);
        CHECK(resizedDescription["codedSize"]["height"] == 53);
        native_texture_test::TextureReader::Image importedResize(reader, resizedDescription);
        CHECK(importedResize.read() ==
              resized[1].reshape({ static_cast<int64_t>(resized[1].size()) }).get<std::vector<uint8_t>>());
        CHECK(imported.read() == bytes);
        // Shutdown drains outstanding worker jobs before detaching the SDK renderer.
        REQUIRE(world.simulation->step(g_kFrame));
        const auto final = world.frame();
        REQUIRE(world.simulation->close());
        auto finalImage = frames::decodeFrameImage(interfaces::Values(final));
        REQUIRE(finalImage);
        CHECK_FALSE(finalImage->describe().is_null());
        CHECK(World::brightness(final) > 0);
        CHECK(imported.read() == bytes);
        CHECK(first[1].reshape({ static_cast<int64_t>(first[1].size()) }).get<std::vector<uint8_t>>() == bytes);
    }

    TEST_CASE("native CUDA presentation bounds storage and retains exported images after shutdown")
    {
        namespace frames = isaacsim::common::frames;
        std::shared_ptr<const frames::NativeImage> retained;
        int descriptor = -1;
        {
            // The native flag selects CUDA even when the caller leaves the device default at CPU.
            World world(manager::FrameDevice::eCpu, true, true);
            REQUIRE(world.simulation->step(g_kFrame));
            const auto first = world.frame();
            CHECK(first[1].device().isCuda());
            retained = frames::decodeFrameImage(interfaces::Values(first));
            REQUIRE(retained);
            const auto information = retained->describe();
            if (std::getenv("ISAACSIM_REQUIRE_NATIVE_TEXTURE"))
            {
                REQUIRE_FALSE(information.is_null());
            }
            if (information.is_null())
            {
                // Native export is optional on other drivers; retained CUDA pixels are still readable.
                CHECK(World::brightness(first) > 0);
                MESSAGE("Native texture export is unavailable on this driver");
                return;
            }
            CHECK(information["codedSize"]["width"] == 64);
            CHECK(information["codedSize"]["height"] == 48);
            CHECK(information["pixelFormat"] == "rgba");
            descriptor = information["handle"]["nativePixmap"]["planes"][0]["fd"].get<int>();
            std::vector<std::shared_ptr<const frames::NativeImage>> held;
            std::shared_ptr<const frames::NativeImage> other;
            for (size_t index = 0; index < 20; ++index)
            {
                REQUIRE(world.simulation->step(g_kFrame));
                held.push_back(frames::decodeFrameImage(interfaces::Values(world.frame())));
                // Exhausting one product must not starve another, even when both order the same RenderVar.
                other = frames::decodeFrameImage(interfaces::Values(world.frame("/OtherProduct")));
                REQUIRE(other);
            }
            // Resolve after submitting the batch so the test also exercises queued copies.
            REQUIRE_FALSE(other->describe().is_null());
            REQUIRE(held.back());
            CHECK(held.back()->describe().is_null());
            CHECK(World::brightness(world.frame()) > 0);
            held.clear();
            REQUIRE(world.simulation->step(g_kFrame));
            auto current = frames::decodeFrameImage(interfaces::Values(world.frame()));
            REQUIRE(current);
            current->retire();
            REQUIRE(world.simulation->step(g_kFrame));
            auto next = frames::decodeFrameImage(interfaces::Values(world.frame()));
            REQUIRE(next);
            CHECK(next != current);
            REQUIRE(world.context->write(
                g_kProduct, "resolution", array::Array(std::vector<int32_t>{ 80, 56 }).reshape({ 1, 2 })));
            REQUIRE(world.simulation->step(g_kFrame));
            auto resized = frames::decodeFrameImage(interfaces::Values(world.frame()));
            REQUIRE(resized);
            CHECK(resized->describe()["codedSize"]["width"] == 80);
            CHECK(resized->describe()["codedSize"]["height"] == 56);
            world.participant->setProductGpuPresentation(g_kProduct, false);
            REQUIRE(world.simulation->step(g_kFrame));
            CHECK_FALSE(frames::decodeFrameImage(interfaces::Values(world.frame())));
            CHECK(world.frame()[1].device().isCuda());
            REQUIRE(frames::decodeFrameImage(interfaces::Values(world.frame("/OtherProduct"))));
            world.participant->setProductGpuPresentation(g_kProduct, true);
            REQUIRE(world.simulation->step(g_kFrame));
            REQUIRE(frames::decodeFrameImage(interfaces::Values(world.frame())));
        }
        struct stat allocation
        {
        };
        CHECK(::fstat(descriptor, &allocation) == 0);
        CHECK(retained->describe()["codedSize"]["width"] == 64);
    }
#endif

    TEST_CASE("renders frames that follow the simulation and the camera")
    {
        World world;
        REQUIRE(world.simulation->step(g_kFrame));
        const auto first = world.frame();
        CHECK(first[1].shape() == array::Shape{ 1, 48, 64, 4 });
        CHECK(first[1].device().isCpu());
        const auto litFromAbove = World::brightness(first);
        CHECK(litFromAbove > 0);

        // The renderer follows the camera's local matrix, which OVStage keeps in omni:xform. Moving the camera far to
        // the side takes the cube out of the middle of the next frame.
        REQUIRE(manager::requestPick(*world.context, g_kProduct, { 1, 0.45, 0.45, 0.55, 0.55 }));
        REQUIRE(world.simulation->step(g_kFrame));
        CHECK(manager::readPick(*world.context, g_kProduct).getValue().paths == std::vector<std::string>{ "/World/Cube" });
        const std::vector<double> moved{ 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 20, 0, 10, 1 };
        REQUIRE(world.context->write(g_kCamera, "omni:xform", array::Array(moved).reshape({ 1, 16 })));
        REQUIRE(manager::requestPick(*world.context, g_kProduct, { 2, 0.45, 0.45, 0.55, 0.55 }));
        REQUIRE(world.simulation->step(g_kFrame));
        const auto second = world.frame();
        CHECK(isaacsim::common::frames::decodeFrameMetadata(second[0]).outputOrdinal >
              isaacsim::common::frames::decodeFrameMetadata(first[0]).outputOrdinal);
        CHECK(isaacsim::common::frames::decodeFrameMetadata(second[0]).time >
              isaacsim::common::frames::decodeFrameMetadata(first[0]).time);
        const auto pick = manager::readPick(*world.context, g_kProduct).getValue();
        CHECK(pick.id == 2);
        CHECK(pick.paths.empty());
        CHECK(World::brightness(second) != litFromAbove);
        // The earlier frame stays readable while it is held.
        CHECK(World::brightness(first) == litFromAbove);
    }

    TEST_CASE("rendered frames leave the stage's pose and structure breaks where they were")
    {
        World world;
        const auto record = [&]
        {
            auto read = world.context->read(std::string(isaacsim::common::ovstage::g_kStageInputWatermarksPrimPath),
                                            isaacsim::common::ovstage::g_kStageInputWatermarksAttribute);
            REQUIRE_MESSAGE(read, (read ? std::string() : read.getError().message));
            return std::get<array::Array>(read.getValue().getStorage()).flatten().get<std::vector<int64_t>>();
        };
        REQUIRE(world.simulation->step(g_kFrame));
        const auto before = record();
        const auto firstFrame = isaacsim::common::frames::decodeFrameMetadata(world.frame()[0]).outputOrdinal;
        REQUIRE(world.simulation->step(g_kFrame));
        REQUIRE(world.simulation->step(g_kFrame));
        const auto after = record();
        const auto lastFrame = isaacsim::common::frames::decodeFrameMetadata(world.frame()[0]).outputOrdinal;
        REQUIRE(before.size() == 5);
        REQUIRE(after.size() == 5);
        // Frames were published and sealed in between, but they are no scene input of the stage.
        REQUIRE(lastFrame > firstFrame);
        CHECK(after[1] >= static_cast<int64_t>(lastFrame));
        CHECK(after[3] == before[3]);
        CHECK(after[4] == before[4]);
        CHECK(after[3] < static_cast<int64_t>(lastFrame));
    }

    TEST_CASE("answers pick requests with the prims under the region")
    {
        World world;
        REQUIRE(world.simulation->step(g_kFrame));
        REQUIRE(manager::requestPick(*world.context, g_kProduct, { 7, 0.45, 0.45, 0.55, 0.55 }));
        REQUIRE(world.simulation->step(g_kFrame));
        auto hit = manager::readPick(*world.context, g_kProduct);
        REQUIRE_MESSAGE(hit, (hit ? std::string() : hit.getError().message));
        CHECK(hit.getValue().id == 7);
        CHECK(hit.getValue().paths == std::vector<std::string>{ "/World/Cube" });

        // A corner of the image shows only the background.
        REQUIRE(manager::requestPick(*world.context, g_kProduct, { 8, 0.0, 0.0, 0.02, 0.02 }));
        REQUIRE(world.simulation->step(g_kFrame));
        hit = manager::readPick(*world.context, g_kProduct);
        REQUIRE(hit);
        CHECK(hit.getValue().id == 8);
        CHECK(hit.getValue().paths.empty());
    }

    TEST_CASE("a malformed pick request is answered with no hits")
    {
        World world;
        REQUIRE(world.simulation->step(g_kFrame));
        // Written directly, bypassing requestPick(): the region lies outside the product.
        REQUIRE(world.context->write(g_kProduct, manager::g_kPickRequestAttribute,
                                     array::Array(std::vector<double>{ 5, 0.5, 0.5, 2.0, 2.0 }).reshape({ 1, 5 })));
        const auto stepped = world.simulation->step(g_kFrame);
        REQUIRE_MESSAGE(stepped, (stepped ? std::string() : stepped.getError().message));
        const auto answer = manager::readPick(*world.context, g_kProduct);
        REQUIRE(answer);
        CHECK(answer.getValue().id == 5);
        CHECK(answer.getValue().paths.empty());
        // The viewport keeps rendering.
        REQUIRE(world.simulation->step(g_kFrame));
        CHECK(World::brightness(world.frame()) > 0);
    }

    TEST_CASE("frames can be published in CUDA memory")
    {
        World world(manager::FrameDevice::eCuda);
        REQUIRE(world.simulation->step(g_kFrame));
        const auto frame = world.frame();
        CHECK(frame[1].device().isCuda());
        auto host = frame;
        host[1] = frame[1].toDevice(array::Device::Cpu());
        CHECK(host[1].shape() == array::Shape{ 1, 48, 64, 4 });
        CHECK(World::brightness(host) > 0);
    }

    TEST_CASE("native activations must start at zero and follow the elapsed time")
    {
        REQUIRE(manager::registerRendererSchemas(RtxConfig()));
        const auto stageId = ovstage::importStageFromString(g_kScene);
        REQUIRE(stageId >= 0);
        auto state = ovstage::WorldState::create(stageId).getValue();
        manager::RendererConfig config;
        config.renderProducts = { g_kProduct };
        config.providerConfig = std::make_shared<RtxConfig>();
        auto participant = manager::makeRenderer(config).getValue();
        const uint64_t input = state->getWriteFloor().getValue();
        const isaacsim::common::ovstage::NativeStage native{ ovstage::getStagePtr(stageId), stageId };
        REQUIRE(participant->initializeNative({ native, input, input + 1 }));
        CHECK(participant->initializeNative({ native, input, input + 1 }).getError().code ==
              interfaces::StatusCode::ePreconditionFailed);
        REQUIRE(state->advanceWriteFloor(input + 1));
        // The first activation must be at time zero with no elapsed time.
        CHECK(participant->executeNative({ input + 2, input + 1, input + 2, 5, interfaces::Duration{ 0 } }).getError().code ==
              interfaces::StatusCode::eInvalidArgument);
        REQUIRE(participant->executeNative({ input + 2, input + 1, input + 2, 0, interfaces::Duration{ 0 } }));
        REQUIRE(state->advanceWriteFloor(input + 2));
        // A later activation must follow the previous one by exactly its elapsed time.
        CHECK(participant->executeNative({ input + 3, input + 2, input + 3, 10, interfaces::Duration{ 5 } }).getError().code ==
              interfaces::StatusCode::eInvalidArgument);
        CHECK(participant->executeNative({ input + 3, input + 2, input + 2, 10, interfaces::Duration{ 10 } }).getError().code ==
              interfaces::StatusCode::eInvalidArgument);
        REQUIRE(participant->executeNative({ input + 3, input + 2, input + 3, 10, interfaces::Duration{ 10 } }));
        REQUIRE(participant->close());
        participant.reset();
        state.reset();
        ovstage::closeStage(stageId);
    }

    TEST_CASE("frames outlive the participant that rendered them")
    {
        const auto device = GENERATE(manager::FrameDevice::eCpu, manager::FrameDevice::eCuda);
        INFO("CUDA frame storage: " << (device == manager::FrameDevice::eCuda));
        World world(device);
        REQUIRE(world.simulation->step(g_kFrame));
        auto held = world.frame();
        const auto before = World::brightness(held);
        const std::weak_ptr<void> stage = ovstage::retainStage(world.stageId);
        REQUIRE(world.simulation->close());
        CHECK(World::brightness(held) == before);
        // A held buffer keeps its storage alive after the participant has closed.
        world.participant.reset();
        CHECK(World::brightness(held) == before);
        // Retained mappings must not keep the SDK attachment occupied after participant close.
        manager::RendererConfig config;
        config.renderProducts = { g_kProduct };
        config.providerConfig = std::make_shared<RtxConfig>();
        config.device = device;
        auto replacement = manager::makeRenderer(config).getValue();
        auto state = ovstage::WorldState::create(world.stageId).getValue();
        const uint64_t input = state->getWriteFloor().getValue();
        REQUIRE(
            replacement->initializeNative({ { ovstage::getStagePtr(world.stageId), world.stageId }, input, input + 1 }));
        REQUIRE(replacement->close());
        replacement.reset();
        state.reset();
        world.simulation.reset();
        world.context.reset();
        REQUIRE(ovstage::closeStage(world.stageId));
        CHECK_FALSE(ovstage::isStageValid(world.stageId));
        world.stageId = -1;
        CHECK_FALSE(stage.expired());
        CHECK(World::brightness(held) == before);
        held.clear();
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (!stage.expired() && std::chrono::steady_clock::now() < deadline)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        INFO("remaining stage owners: " << stage.use_count());
        CHECK(stage.expired());
    }

    TEST_CASE("library settings apply when the renderer is created and when they are replaced")
    {
        const auto created = std::make_shared<RecordingConfig>();
        World world(manager::FrameDevice::eCpu, false, false, std::string(g_kScene), created);
        CHECK(created->applied == 0);
        REQUIRE(world.simulation->step(g_kFrame));
        CHECK(created->applied == 1);
        CHECK(created->rendererGiven);
        CHECK(created->unknownExtensionMissing);

        // An attached renderer applies replacements at once, and reports the settings last set.
        const auto replaced = std::make_shared<RecordingConfig>();
        REQUIRE(world.participant->setProviderConfig(replaced));
        CHECK(replaced->applied == 1);
        CHECK(world.participant->getProviderConfig() == replaced);
        CHECK(world.participant->getConfig().providerConfig == created);

        // Rejected settings keep the current ones, and the renderer keeps rendering.
        const auto rejected = std::make_shared<RecordingConfig>(true);
        const auto failed = world.participant->setProviderConfig(rejected);
        REQUIRE_FALSE(failed);
        CHECK(failed.getError().message == "settings rejected");
        // The current settings apply again, setting back anything the rejected ones changed.
        CHECK(rejected->applied == 1);
        CHECK(replaced->applied == 2);
        // A failure to apply the current settings again is reported with the rejection.
        replaced->failNext = true;
        const auto unrestored = world.participant->setProviderConfig(rejected);
        REQUIRE_FALSE(unrestored);
        CHECK(unrestored.getError().message ==
              "settings rejected; restoring the current settings also failed: settings rejected");
        CHECK(world.participant->getProviderConfig() == replaced);
        CHECK(replaced->applied == 3);
        // Settings that throw fail like settings that return a failure, and the current settings apply again.
        const auto throwing = std::make_shared<RecordingConfig>();
        throwing->throwNext = true;
        const auto thrown = world.participant->setProviderConfig(throwing);
        REQUIRE_FALSE(thrown);
        CHECK(thrown.getError().message == "Renderer settings threw: settings threw");
        CHECK(world.participant->getProviderConfig() == replaced);
        CHECK(replaced->applied == 4);
        CHECK(world.participant->setProviderConfig(nullptr).getError().code == interfaces::StatusCode::eInvalidArgument);
        // Settings of another type for the same library would leave these settings in place.
        CHECK(world.participant->setProviderConfig(std::make_shared<RtxConfig>()).getError().code ==
              interfaces::StatusCode::eInvalidArgument);
        CHECK(world.participant
                  ->setProviderConfig(std::make_shared<registration::ProviderConfig>("/other/libovrtx-dynamic.so"))
                  .getError()
                  .code == interfaces::StatusCode::eInvalidArgument);
        CHECK(world.participant->getProviderConfig() == replaced);
        REQUIRE(world.simulation->step(g_kFrame));
        CHECK(World::brightness(world.frame()) > 0);

        // Replacements from another thread wait for renders in progress.
        std::atomic<bool> rendering{ true };
        const auto concurrent = std::make_shared<RecordingConfig>();
        auto replacing = std::async(std::launch::async,
                                    [&]
                                    {
                                        std::pair<int, int> replacements{ 0, 0 };
                                        while (rendering)
                                        {
                                            const bool replaced =
                                                world.participant->setProviderConfig(concurrent).hasValue();
                                            ++(replaced ? replacements.first : replacements.second);
                                        }
                                        return replacements;
                                    });
        for (int frame = 0; frame < 10; ++frame)
        {
            REQUIRE(world.simulation->step(g_kFrame));
        }
        rendering = false;
        const auto [replacements, failures] = replacing.get();
        CHECK(replacements > 0);
        CHECK(failures == 0);
        CHECK(concurrent->applied == replacements);
        CHECK(World::brightness(world.frame()) > 0);
    }

    TEST_CASE("library settings replaced before the renderer exists apply when it is created")
    {
        const auto created = std::make_shared<RecordingConfig>();
        World world(manager::FrameDevice::eCpu, false, false, std::string(g_kScene), created);
        // The participant is attached but not initialized, so it has no renderer yet.
        const auto replaced = std::make_shared<RecordingConfig>();
        REQUIRE(world.participant->setProviderConfig(replaced));
        CHECK(replaced->applied == 0);
        CHECK(world.participant->getProviderConfig() == replaced);
        REQUIRE(world.simulation->step(g_kFrame));
        CHECK(created->applied == 0);
        CHECK(replaced->applied == 1);
        CHECK(World::brightness(world.frame()) > 0);
    }

    TEST_CASE("library settings that fail when the renderer is created fail its initialization")
    {
        const auto rejected = std::make_shared<RecordingConfig>(true);
        World world(manager::FrameDevice::eCpu, false, false, std::string(g_kScene), rejected);
        const auto stepped = world.simulation->step(g_kFrame);
        REQUIRE_FALSE(stepped);
        CHECK(stepped.getError().message.find("settings rejected") != std::string::npos);
        CHECK(rejected->applied == 1);
        // The next world creates a renderer of its own rather than taking over the one whose settings failed.
        World next;
        REQUIRE(next.simulation->step(g_kFrame));
    }

    TEST_CASE("a stage renderer renders when asked, without a simulation")
    {
        REQUIRE(manager::registerRendererSchemas(RtxConfig()));
        const auto stageId = ovstage::importStageFromString(g_kScene);
        REQUIRE(stageId >= 0);
        manager::RendererConfig config;
        config.renderProducts = { g_kProduct };
        config.providerConfig = std::make_shared<RtxConfig>();
        auto made = manager::makeStageRenderer(stageId, config);
        REQUIRE_MESSAGE(made, (made ? std::string() : made.getError().message));
        auto renderer = made.getValue();
        CHECK(renderer->getCaptureId() == 0);
        CHECK(renderer->getRenderer()->getRenderProducts() == std::vector<std::string>{ g_kProduct });
        // The stage stays open while the renderer uses it.
        CHECK_FALSE(ovstage::closeStage(stageId));

        REQUIRE(renderer->render());
        const auto first = renderer->getCaptureId();
        CHECK(first > 0);
        REQUIRE(renderer->render(interfaces::Timestamp{ 1'000'000'000 }));
        CHECK(renderer->getCaptureId() > first);
        CHECK(renderer->render(interfaces::Timestamp{ 1'000'000'000 }).getError().code ==
              interfaces::StatusCode::eInvalidArgument);
        auto state = ovstage::WorldState::create(stageId).getValue();
        CHECK(state->getWriteFloor().getValue() == renderer->getCaptureId());

        REQUIRE(renderer->close());
        REQUIRE(renderer->close());
        CHECK(renderer->render().getError().code == interfaces::StatusCode::ePreconditionFailed);
        state.reset();
        renderer.reset();
        CHECK(ovstage::closeStage(stageId));
    }

    TEST_CASE("a renderer failure fails the simulation and is kept")
    {
        World world;
        // A stage takes one attached renderer, so a second viewport fails to initialize.
        manager::RendererConfig config;
        config.renderProducts = { g_kProduct };
        config.providerConfig = std::make_shared<RtxConfig>();
        auto second = manager::makeRenderer(config).getValue();
        REQUIRE(world.simulation->attachParticipant("second", second, 2));
        const auto stepped = world.simulation->step(g_kFrame);
        CHECK_FALSE(stepped);
        CHECK(second->initializeNative({ { ovstage::getStagePtr(world.stageId), world.stageId }, 1, 2 }).getError().code ==
              stepped.getError().code);
    }
}

#if defined(__linux__)
// Runs against the test library that adds the DMA-BUF output extension, only in the ctest entry that names it; see
// DmaBufOutputLibrary.hpp.
// Runs against Isaac Sim's table and against the renderer's, which the manager adapts.
TEST_SUITE("Renderer DMA-BUF output extension" * doctest::skip(!DmaBufOutput::configured("isaacsim", "", false) &&
                                                               !DmaBufOutput::configured("raster", "", false)))
{
    TEST_CASE("CPU frames carry the library's DMA-BUF image beside their pixels, and every lease is released")
    {
        namespace frames = isaacsim::common::frames;
        const auto config = DmaBufOutput::config();
        std::vector<interfaces::Values::ArrayList> held;
        std::optional<DmaBufOutput> library;
        DmaBufOutputCounts start;
        {
            // The library exports images itself, so presentation keeps the configured CPU frames.
            World world(manager::FrameDevice::eCpu, true, true, std::string(g_kScene), config);
            library.emplace();
            start = library->counts();
            REQUIRE(world.simulation->step(g_kFrame));
            CHECK(library->counts().setEnabled == start.setEnabled + 1);
            CHECK(library->counts().mode == DmaBufOutput::mode(ISAACSIM_DMA_BUF_OUTPUT_EXPORT));
            const auto first = world.frame();
            CHECK(first[1].device().isCpu());
            const auto image = frames::decodeFrameImage(interfaces::Values(first));
            REQUIRE(image);
            const auto description = image->describe();
            CHECK(description["codedSize"]["width"] == 64);
            CHECK(description["codedSize"]["height"] == 48);
            CHECK(description["handle"]["nativePixmap"]["planes"][0]["stride"] == dmaBufOutputPitch(64));
            const auto pixels = hostPixels(first);
            CHECK(brightness(pixels) > 0);
            CHECK(readLinearImage(*image) == pixels);
            // Each product that orders the RenderVar has its own image.
            const auto other = world.frame("/OtherProduct");
            REQUIRE(frames::decodeFrameImage(interfaces::Values(other)));
            CHECK(readLinearImage(*frames::decodeFrameImage(interfaces::Values(other))) == hostPixels(other));
            held.push_back(first);

            // The output selection changes only when presentation demand does.
            REQUIRE(world.simulation->step(g_kFrame));
            REQUIRE(world.simulation->step(g_kFrame));
            CHECK(library->counts().setEnabled == start.setEnabled + 1);
            world.participant->setProductGpuPresentation(g_kProduct, false);
            REQUIRE(world.simulation->step(g_kFrame));
            CHECK_FALSE(frames::decodeFrameImage(interfaces::Values(world.frame())));
            CHECK(frames::decodeFrameImage(interfaces::Values(world.frame("/OtherProduct"))));
            CHECK(library->counts().setEnabled == start.setEnabled + 1);
            world.participant->setProductGpuPresentation("/OtherProduct", false);
            REQUIRE(world.simulation->step(g_kFrame));
            CHECK(library->counts().setEnabled == start.setEnabled + 2);
            CHECK(library->counts().mode == DmaBufOutput::mode(ISAACSIM_DMA_BUF_OUTPUT_DISABLED));
            CHECK_FALSE(frames::decodeFrameImage(interfaces::Values(world.frame("/OtherProduct"))));
            world.participant->setProductGpuPresentation(g_kProduct, true);
            REQUIRE(world.simulation->step(g_kFrame));
            CHECK(library->counts().setEnabled == start.setEnabled + 3);
            const auto again = world.frame();
            REQUIRE(frames::decodeFrameImage(interfaces::Values(again)));
            held.push_back(again);
            // A consumer that went away without confirming its reads leaves an allocation the library must not
            // reuse.
            frames::decodeFrameImage(interfaces::Values(again))->retire();
            CHECK(library->counts().released < library->counts().acquired);
        }
        // Images outlive the renderer, and still hold their leases.
        auto image = frames::decodeFrameImage(interfaces::Values(held.front()));
        REQUIRE(image);
        CHECK(readLinearImage(*image) == hostPixels(held.front()));
        CHECK(library->counts().released + 2 == library->counts().acquired);
        CHECK(library->counts().abandoned == start.abandoned);
        held.clear();
        CHECK(library->counts().released + 1 == library->counts().acquired);
        CHECK(library->counts().abandoned == start.abandoned + 1);
        // The last lease goes away with the last reference to its image.
        image.reset();
        CHECK(library->counts().released == library->counts().acquired);
        CHECK(library->counts().abandoned == start.abandoned + 1);
    }

    TEST_CASE("without CPU readback, frames carry only the DMA-BUF image, and a failed export falls back per output")
    {
        namespace frames = isaacsim::common::frames;
        const auto config = DmaBufOutput::config();
        std::optional<DmaBufOutput> library;
        {
            // Another product does not present natively.
            const auto scene = sceneWithHalfFloatVar();
            World world(manager::FrameDevice::eCpu, true, true, scene, config, false);
            world.participant->setProductGpuPresentation("/OtherProduct", false);
            library.emplace();
            // The library may skip host pixels of every RGBA8 output whenever the participant lets it.
            library->skipAllHostPixels(true);
            const auto start = library->counts();
            const auto checkFallback = [&]
            {
                const auto fallback = world.frame();
                CHECK_FALSE(frames::decodeFrameImage(interfaces::Values(fallback)));
                CHECK(fallback[1].shape() == array::Shape{ 1, 48, 64, 4 });
                CHECK(brightness(hostPixels(fallback)) > 0);
                // The product that does not present natively keeps its pixels.
                const auto other = world.frame("/OtherProduct");
                CHECK_FALSE(frames::decodeFrameImage(interfaces::Values(other)));
                CHECK(other[1].shape() == array::Shape{ 1, 24, 32, 4 });
                CHECK(brightness(hostPixels(other)) > 0);
            };
            // A lease that cannot be imported is released at once, and the frame falls back to host pixels.
            for (const auto mode :
                 { DmaBufOutputMode::eWrongFormat, DmaBufOutputMode::eNoDescriptor, DmaBufOutputMode::eZeroWidth,
                   DmaBufOutputMode::eShortPitch, DmaBufOutputMode::eShortAllocation })
            {
                CAPTURE(static_cast<int>(mode));
                library->setMode(mode);
                const auto before = library->counts();
                REQUIRE(world.simulation->step(g_kFrame));
                checkFallback();
                CHECK(library->counts().acquired > before.acquired);
                CHECK(library->counts().released == library->counts().acquired);
            }
            // So does a failed export.
            library->setMode(DmaBufOutputMode::eFail);
            const auto refused = library->counts();
            REQUIRE(world.simulation->step(g_kFrame));
            checkFallback();
            CHECK(library->counts().acquired == refused.acquired);
            // Another product of the render needs host pixels, so the library must keep them.
            CHECK(library->counts().mode == DmaBufOutput::mode(ISAACSIM_DMA_BUF_OUTPUT_EXPORT));
            CHECK(library->counts().setEnabled == start.setEnabled + 1);
            CHECK(library->counts().refusedMaps == start.refusedMaps);

            // Once every product of a render presents natively, the library may skip host pixels, and an exported
            // output is not mapped.
            world.participant->setProductEnabled("/OtherProduct", false);
            library->setMode(DmaBufOutputMode::eExport);
            REQUIRE(world.simulation->step(g_kFrame));
            CHECK(library->counts().mode == DmaBufOutput::mode(ISAACSIM_DMA_BUF_OUTPUT_EXPORT_ONLY));
            CHECK(library->counts().setEnabled == start.setEnabled + 2);
            auto frame = world.frame();
            CHECK(frame[1].size() == 0);
            auto image = frames::decodeFrameImage(interfaces::Values(frame));
            REQUIRE(image);
            const auto exported = readLinearImage(*image);
            CHECK(exported.size() == 64 * 48 * 4);
            CHECK(brightness(exported) > 0);
            CHECK(library->counts().refusedMaps == start.refusedMaps);
            // The library refuses to export the half-float RenderVar, which keeps its host pixels.
            const auto half = halfFloatFrame(*world.context);
            CHECK_FALSE(frames::decodeFrameImage(interfaces::Values(half)));
            CHECK(half[1].shape() == array::Shape{ 1, 48, 64, 4 });
            CHECK(half[1].dtype() == array::Dtype::Float16());

            // An output the library neither exported nor kept host pixels of publishes an error row, and rendering
            // continues. Only Isaac Sim's table tells the library that it may skip them.
            if (!DmaBufOutput::raster())
            {
                library->setMode(DmaBufOutputMode::eFailWithoutPixels);
                REQUIRE(world.simulation->step(g_kFrame));
                const auto failed = world.frame();
                // Both RenderVars of the product lost their host pixels.
                CHECK(library->counts().refusedMaps == start.refusedMaps + 2);
                CHECK_FALSE(frames::decodeFrameImage(interfaces::Values(failed)));
                CHECK_THROWS_AS(frames::decodeFramePixels(interfaces::Values(failed)), interfaces::StatusError);
                CHECK(frames::decodeFrameMetadata(failed[0]).outputOrdinal >
                      frames::decodeFrameMetadata(frame[0]).outputOrdinal);
            }
            library->setMode(DmaBufOutputMode::eExport);
            REQUIRE(world.simulation->step(g_kFrame));
            frame = world.frame();
            image = frames::decodeFrameImage(interfaces::Values(frame));
            REQUIRE(image);
            CHECK(brightness(readLinearImage(*image)) > 0);
            CHECK(library->counts().setEnabled == start.setEnabled + 2);
        }
        CHECK(library->counts().released == library->counts().acquired);
    }

    // Only Isaac Sim's table tells the library that it may skip host pixels. This replaces the suite's skip.
    TEST_CASE("a rejected output selection exports nothing and fails only outputs without host pixels" *
              doctest::skip(!DmaBufOutput::configured("isaacsim", "", false)))
    {
        namespace frames = isaacsim::common::frames;
        const auto config = DmaBufOutput::config();
        std::optional<DmaBufOutput> library;
        {
            // The library skips host pixels of RGBA8 outputs only, so the half-float RenderVar shows whether a
            // skipped output fails alone.
            World world(manager::FrameDevice::eCpu, true, false, sceneWithHalfFloatVar(), config, false);
            library.emplace();
            library->skipAllHostPixels(true);
            const auto start = library->counts();
            REQUIRE(world.simulation->step(g_kFrame));
            CHECK(library->counts().mode == DmaBufOutput::mode(ISAACSIM_DMA_BUF_OUTPUT_EXPORT_ONLY));
            REQUIRE(frames::decodeFrameImage(interfaces::Values(world.frame())));

            // The library keeps skipping host pixels after rejecting the selection that would stop it.
            library->setMode(DmaBufOutputMode::eRejectSelection);
            world.participant->setProductGpuPresentation(g_kProduct, false);
            REQUIRE(world.simulation->step(g_kFrame));
            auto frame = world.frame();
            CHECK_FALSE(frames::decodeFrameImage(interfaces::Values(frame)));
            CHECK_THROWS_AS(frames::decodeFramePixels(interfaces::Values(frame)), interfaces::StatusError);
            CHECK(halfFloatFrame(*world.context)[1].shape() == array::Shape{ 1, 48, 64, 4 });
            // Each render asks again.
            REQUIRE(world.simulation->step(g_kFrame));
            CHECK(library->counts().rejectedSelections == start.rejectedSelections + 2);
            CHECK(library->counts().setEnabled == start.setEnabled + 1);

            library->setMode(DmaBufOutputMode::eExport);
            REQUIRE(world.simulation->step(g_kFrame));
            CHECK(library->counts().mode == DmaBufOutput::mode(ISAACSIM_DMA_BUF_OUTPUT_DISABLED));
            frame = world.frame();
            CHECK_FALSE(frames::decodeFrameImage(interfaces::Values(frame)));
            CHECK(brightness(hostPixels(frame)) > 0);

            // A rejection from a selection that keeps host pixels publishes them.
            library->setMode(DmaBufOutputMode::eRejectSelection);
            library->skipAllHostPixels(false);
            world.participant->setProductGpuPresentation(g_kProduct, true);
            REQUIRE(world.simulation->step(g_kFrame));
            frame = world.frame();
            CHECK_FALSE(frames::decodeFrameImage(interfaces::Values(frame)));
            CHECK(brightness(hostPixels(frame)) > 0);
            library->setMode(DmaBufOutputMode::eExport);
            REQUIRE(world.simulation->step(g_kFrame));
            CHECK(library->counts().mode == DmaBufOutput::mode(ISAACSIM_DMA_BUF_OUTPUT_EXPORT_ONLY));
            REQUIRE(frames::decodeFrameImage(interfaces::Values(world.frame())));
        }
        CHECK(library->counts().released == library->counts().acquired);
    }

    TEST_CASE("while host pixels may be skipped, only an output the library does not map fails alone")
    {
        namespace frames = isaacsim::common::frames;
        const auto config = DmaBufOutput::config();
        std::optional<DmaBufOutput> library;
        {
            World world(manager::FrameDevice::eCpu, true, false, sceneWithHalfFloatVar(), config, false);
            library.emplace();
            REQUIRE(world.simulation->step(g_kFrame));
            CHECK(library->counts().mode == DmaBufOutput::mode(ISAACSIM_DMA_BUF_OUTPUT_EXPORT_ONLY));
            // The exported RGBA8 output is not mapped; only the half-float RenderVar is.
            library->setMapFault(DmaBufOutputMapFault::eEventFailure);
            const auto before = library->counts();
            REQUIRE(world.simulation->step(g_kFrame));
            CHECK(library->counts().refusedMaps == before.refusedMaps + 1);
            CHECK_THROWS_AS(
                frames::decodeFramePixels(interfaces::Values(halfFloatFrame(*world.context))), interfaces::StatusError);
            REQUIRE(frames::decodeFrameImage(interfaces::Values(world.frame())));
            // A mapped output that fails the participant's own checks fails the render, so every output of the
            // product carries the error.
            library->setMapFault(DmaBufOutputMapFault::eInvalidTensor);
            REQUIRE(world.simulation->step(g_kFrame));
            const auto failed = world.frame();
            CHECK_FALSE(frames::decodeFrameImage(interfaces::Values(failed)));
            CHECK_THROWS_AS(frames::decodeFramePixels(interfaces::Values(failed)), interfaces::StatusError);
            library->setMapFault(DmaBufOutputMapFault::eNone);
            REQUIRE(world.simulation->step(g_kFrame));
            REQUIRE(frames::decodeFrameImage(interfaces::Values(world.frame())));
            CHECK(halfFloatFrame(*world.context)[1].shape() == array::Shape{ 1, 48, 64, 4 });
        }
        CHECK(library->counts().released == library->counts().acquired);
    }

    TEST_CASE("a product without a frame keeps its last frames, and a RenderVar left out of one publishes an error")
    {
        namespace frames = isaacsim::common::frames;
        const auto config = DmaBufOutput::config();
        // Loaded before the world starts, so faults an earlier failed test case left set are cleared.
        DmaBufOutput library;
        World world(manager::FrameDevice::eCpu, false, true, sceneWithHalfFloatVar(), config);
        const auto ordinal = [](const interfaces::Values::ArrayList& frame)
        { return frames::decodeFrameMetadata(frame[0]).outputOrdinal; };
        REQUIRE(world.simulation->step(g_kFrame));
        const auto rendered = ordinal(world.frame());
        const auto otherRendered = ordinal(world.frame("/OtherProduct"));
        REQUIRE(halfFloatFrame(*world.context)[1].shape() == array::Shape{ 1, 48, 64, 4 });
        // A step without a frame for one product publishes nothing over its RenderVars; the other product renders.
        library.setFetchFault(DmaBufOutputFetchFault::eNoProductFrames);
        REQUIRE(world.simulation->step(g_kFrame));
        CHECK(ordinal(world.frame()) == rendered);
        CHECK(ordinal(halfFloatFrame(*world.context)) == rendered);
        CHECK_NOTHROW(frames::decodeFramePixels(interfaces::Values(world.frame())));
        CHECK_NOTHROW(frames::decodeFramePixels(interfaces::Values(halfFloatFrame(*world.context))));
        CHECK(ordinal(world.frame("/OtherProduct")) > otherRendered);
        CHECK_NOTHROW(frames::decodeFramePixels(interfaces::Values(world.frame("/OtherProduct"))));
        // A frame without one of the product's RenderVars publishes an error row for it, and the others render.
        library.setFetchFault(DmaBufOutputFetchFault::eDropHdrColor);
        REQUIRE(world.simulation->step(g_kFrame));
        CHECK(ordinal(world.frame()) > rendered);
        CHECK_NOTHROW(frames::decodeFramePixels(interfaces::Values(world.frame())));
        CHECK_THROWS_AS(
            frames::decodeFramePixels(interfaces::Values(halfFloatFrame(*world.context))), interfaces::StatusError);
        CHECK_NOTHROW(frames::decodeFramePixels(interfaces::Values(world.frame("/OtherProduct"))));
        library.setFetchFault(DmaBufOutputFetchFault::eNone);
    }

    TEST_CASE("a renderer taken over from a closed world gets its own output selection")
    {
        const auto config = DmaBufOutput::config();
        std::optional<DmaBufOutput> library;
        {
            World presenting(manager::FrameDevice::eCpu, true, false, std::string(g_kScene), config);
            library.emplace();
            REQUIRE(presenting.simulation->step(g_kFrame));
            CHECK(library->counts().mode == DmaBufOutput::mode(ISAACSIM_DMA_BUF_OUTPUT_EXPORT));
        }
        const auto closed = library->counts();
        // Settings of the same type take over the closed world's idle renderer, which still exports.
        World world(manager::FrameDevice::eCpu, false, false, std::string(g_kScene), config);
        REQUIRE(world.simulation->step(g_kFrame));
        CHECK(library->counts().created == closed.created);
        CHECK(library->counts().setEnabled == closed.setEnabled + 1);
        CHECK(library->counts().mode == DmaBufOutput::mode(ISAACSIM_DMA_BUF_OUTPUT_DISABLED));
        CHECK(library->counts().acquired == closed.acquired);
        CHECK_FALSE(isaacsim::common::frames::decodeFrameImage(interfaces::Values(world.frame())));
    }

    TEST_CASE("CUDA frames take the library's DMA-BUF image instead of a CUDA copy")
    {
        namespace frames = isaacsim::common::frames;
        const auto config = DmaBufOutput::config();
        std::optional<DmaBufOutput> library;
        {
            World world(manager::FrameDevice::eCuda, true, false, std::string(g_kScene), config);
            REQUIRE(world.simulation->step(g_kFrame));
            library.emplace();
            const auto frame = world.frame();
            CHECK(frame[1].device().isCuda());
            const auto image = frames::decodeFrameImage(interfaces::Values(frame));
            REQUIRE(image);
            // The test library's pitch tells its image apart from a CUDA copy.
            CHECK(image->describe()["handle"]["nativePixmap"]["planes"][0]["stride"] == dmaBufOutputPitch(64));
            CHECK(readLinearImage(*image) == hostPixels(frame));
        }
        CHECK(library->counts().released == library->counts().acquired);
    }

    TEST_CASE("CPU frames present per product from a library that exports DMA-BUF images")
    {
        namespace frames = isaacsim::common::frames;
        const auto config = DmaBufOutput::config();
        std::optional<DmaBufOutput> library;
        {
            // Enabling a product loads the library to check that it exports images.
            World world(manager::FrameDevice::eCpu, false, false, std::string(g_kScene), config);
            world.participant->setProductGpuPresentation(g_kProduct, true);
            library.emplace();
            REQUIRE(world.simulation->step(g_kFrame));
            const auto frame = world.frame();
            CHECK(frame[1].device().isCpu());
            const auto image = frames::decodeFrameImage(interfaces::Values(frame));
            REQUIRE(image);
            CHECK(readLinearImage(*image) == hostPixels(frame));
        }
        CHECK(library->counts().released == library->counts().acquired);
    }
}

// Runs in its own process against the test library that offers its table only once a renderer exists.
// Runs against Isaac Sim's table and against the renderer's, each offered only once a renderer exists.
TEST_SUITE("Renderer DMA-BUF output offered after initialization" *
           doctest::skip(!DmaBufOutput::configured("isaacsim", "1", false) &&
                         !DmaBufOutput::configured("raster", "1", false)))
{
    TEST_CASE("a library that offers its DMA-BUF output once initialized exports CPU frames")
    {
        namespace frames = isaacsim::common::frames;
        // The test library links the RTX one, which needs its global symbols before the test library loads.
        REQUIRE(manager::registerRendererSchemas(RtxConfig()));
        const auto config = DmaBufOutput::config();
        manager::RendererConfig cpu;
        cpu.renderProducts = { g_kProduct };
        cpu.providerConfig = config;
        const auto unattached = manager::makeRenderer(cpu).getValue();
        // Before any renderer of the library exists, it does not answer.
        CHECK_THROWS_AS(unattached->setProductGpuPresentation(g_kProduct, true), std::invalid_argument);
        {
            World world(manager::FrameDevice::eCpu, true, false, std::string(g_kScene), config);
            REQUIRE(world.simulation->step(g_kFrame));
            DmaBufOutput library;
            // The library answered once its renderer was created, so CPU frames stay.
            const auto frame = world.frame();
            CHECK(frame[1].device().isCpu());
            const auto image = frames::decodeFrameImage(interfaces::Values(frame));
            REQUIRE(image);
            CHECK(readLinearImage(*image) == hostPixels(frame));
            CHECK(library.counts().acquired > 0);
        }
        CHECK_NOTHROW(unattached->setProductGpuPresentation(g_kProduct, true));
    }
}

// Runs in its own process against the test library that offers both tables, Isaac Sim's only once a renderer exists.
TEST_SUITE("Renderer preferred DMA-BUF output offered after initialization" *
           doctest::skip(!DmaBufOutput::configured("both", "isaacsim", false)))
{
    TEST_CASE("a library's first renderer uses the preferred table that the library offers once initialized")
    {
        namespace frames = isaacsim::common::frames;
        REQUIRE(manager::registerRendererSchemas(RtxConfig()));
        const auto config = DmaBufOutput::config();
        {
            World world(manager::FrameDevice::eCpu, true, false, std::string(g_kScene), config, false);
            REQUIRE(world.simulation->step(g_kFrame));
            DmaBufOutput library;
            // Only Isaac Sim's table receives EXPORT_ONLY itself.
            CHECK(library.counts().mode == ISAACSIM_DMA_BUF_OUTPUT_EXPORT_ONLY);
            const auto frame = world.frame();
            CHECK(frame[1].size() == 0);
            REQUIRE(frames::decodeFrameImage(interfaces::Values(frame)));
            CHECK(library.counts().acquired > 0);
        }
    }
}

// Runs in its own process against the test library that offers the renderer's table only once a second renderer exists.
TEST_SUITE("Renderer DMA-BUF output offered to a later renderer" *
           doctest::skip(!DmaBufOutput::configured("raster", "second", false)))
{
    TEST_CASE("an attached renderer presents CPU frames per product only with the output it attached with")
    {
        namespace frames = isaacsim::common::frames;
        const auto config = DmaBufOutput::config();
        // The library offers no table when the first renderer attaches, so that renderer can never export.
        World first(manager::FrameDevice::eCpu, false, false, std::string(g_kScene), config);
        REQUIRE(first.simulation->step(g_kFrame));
        CHECK_THROWS_AS(first.participant->setProductGpuPresentation(g_kProduct, true), std::invalid_argument);
        World second(manager::FrameDevice::eCpu, false, false, std::string(g_kScene), config);
        REQUIRE(second.simulation->step(g_kFrame));
        DmaBufOutput library;
        REQUIRE(library.counts().created == 2);
        // The second one found the table once it was created.
        second.participant->setProductGpuPresentation(g_kProduct, true);
        REQUIRE(second.simulation->step(g_kFrame));
        CHECK(frames::decodeFrameImage(interfaces::Values(second.frame())));
        CHECK_THROWS_AS(first.participant->setProductGpuPresentation(g_kProduct, true), std::invalid_argument);
    }
}

// Runs in its own process against the test library as a provider built from the renderer source without a DMA-BUF
// table, as Vulkan and OpenGL are outside Linux.
TEST_SUITE("Renderer raster provider without DMA-BUF output" * doctest::skip(!DmaBufOutput::configured("none", "", true)))
{
    TEST_CASE("CPU frames present their host pixels, also per product")
    {
        namespace frames = isaacsim::common::frames;
        REQUIRE(manager::registerRendererSchemas(RtxConfig()));
        const auto config = DmaBufOutput::config();
        manager::RendererConfig cpu;
        cpu.renderProducts = { g_kProduct };
        cpu.providerConfig = config;
        const auto unattached = manager::makeRenderer(cpu).getValue();
        CHECK_NOTHROW(unattached->setProductGpuPresentation(g_kProduct, true));
        {
            World world(manager::FrameDevice::eCpu, true, true, std::string(g_kScene), config);
            // Clears faults an earlier failed test case left set.
            DmaBufOutput library;
            REQUIRE(world.simulation->step(g_kFrame));
            for (const char* product : { g_kProduct, "/OtherProduct" })
            {
                CAPTURE(product);
                const auto frame = world.frame(product);
                CHECK(frame[1].device().isCpu());
                CHECK_FALSE(frames::decodeFrameImage(interfaces::Values(frame)));
                CHECK(brightness(hostPixels(frame)) > 0);
            }
        }
        {
            World world(manager::FrameDevice::eCpu, false, false, std::string(g_kScene), config);
            world.participant->setProductGpuPresentation(g_kProduct, true);
            REQUIRE(world.simulation->step(g_kFrame));
            const auto frame = world.frame();
            CHECK(frame[1].device().isCpu());
            CHECK_FALSE(frames::decodeFrameImage(interfaces::Values(frame)));
            CHECK(brightness(hostPixels(frame)) > 0);
            CHECK_NOTHROW(world.participant->setProductGpuPresentation(g_kProduct, true));
        }
    }

    TEST_CASE("without CPU readback, frames still carry their host pixels")
    {
        namespace frames = isaacsim::common::frames;
        const auto config = DmaBufOutput::config();
        World world(manager::FrameDevice::eCpu, true, false, std::string(g_kScene), config, false);
        REQUIRE(world.simulation->step(g_kFrame));
        const auto frame = world.frame();
        CHECK(frame[1].device().isCpu());
        CHECK(frame[1].shape() == array::Shape{ 1, 48, 64, 4 });
        CHECK(brightness(hostPixels(frame)) > 0);
        CHECK_FALSE(frames::decodeFrameImage(interfaces::Values(frame)));
    }

    TEST_CASE("without CPU readback, an output the library does not map fails alone")
    {
        // As on a host without DMA-BUF export whose provider refuses to map CUDA frames: the selection still lets the
        // library skip host pixels, so only the refused RenderVar publishes an error.
        namespace frames = isaacsim::common::frames;
        const auto config = DmaBufOutput::config();
        World world(manager::FrameDevice::eCpu, true, false, sceneWithHalfFloatVar(), config, false);
        DmaBufOutput library;
        REQUIRE(world.simulation->step(g_kFrame));
        const auto ordinal = [](const interfaces::Values::ArrayList& frame)
        { return frames::decodeFrameMetadata(frame[0]).outputOrdinal; };
        for (const auto fault : { DmaBufOutputMapFault::eRefuseHdrColor, DmaBufOutputMapFault::eFailHdrColor })
        {
            CAPTURE(static_cast<int>(fault));
            library.setMapFault(fault);
            const auto before = library.counts();
            const auto rendered = ordinal(world.frame());
            REQUIRE(world.simulation->step(g_kFrame));
            CHECK(library.counts().steps == before.steps + 1);
            CHECK(library.counts().refusedMaps == before.refusedMaps + 1);
            CHECK_THROWS_AS(
                frames::decodeFramePixels(interfaces::Values(halfFloatFrame(*world.context))), interfaces::StatusError);
            const auto frame = world.frame();
            CHECK(ordinal(frame) > rendered);
            CHECK(brightness(hostPixels(frame)) > 0);
        }
        library.setMapFault(DmaBufOutputMapFault::eNone);
        REQUIRE(world.simulation->step(g_kFrame));
        CHECK(halfFloatFrame(*world.context)[1].shape() == array::Shape{ 1, 48, 64, 4 });
    }
}

// Runs in its own process against the test library as a provider built from the renderer source that offers the
// renderer's table only once a renderer exists.
TEST_SUITE("Renderer raster provider with a late DMA-BUF output" *
           doctest::skip(!DmaBufOutput::configured("raster", "1", true)))
{
    TEST_CASE("CPU frames present before the library offers its table, and are exported once it does")
    {
        namespace frames = isaacsim::common::frames;
        REQUIRE(manager::registerRendererSchemas(RtxConfig()));
        const auto config = DmaBufOutput::config();
        manager::RendererConfig cpu;
        cpu.renderProducts = { g_kProduct };
        cpu.providerConfig = config;
        const auto unattached = manager::makeRenderer(cpu).getValue();
        // The provider presents its host pixels until it offers a table.
        CHECK_NOTHROW(unattached->setProductGpuPresentation(g_kProduct, true));
        World world(manager::FrameDevice::eCpu, true, false, std::string(g_kScene), config);
        REQUIRE(world.simulation->step(g_kFrame));
        DmaBufOutput library;
        // Attaching asked the library again and found its table.
        const auto frame = world.frame();
        CHECK(frame[1].device().isCpu());
        const auto image = frames::decodeFrameImage(interfaces::Values(frame));
        REQUIRE(image);
        CHECK(readLinearImage(*image) == hostPixels(frame));
        CHECK(library.counts().acquired > 0);
    }
}

// Runs in its own process against the test library with neither a DMA-BUF table nor a provider identity, as the RTX
// library.
TEST_SUITE("Renderer library without DMA-BUF output" * doctest::skip(!DmaBufOutput::configured("none", "", false)))
{
    TEST_CASE("presentation stores frames in CUDA memory, and CPU frames do not present per product")
    {
        REQUIRE(manager::registerRendererSchemas(RtxConfig()));
        const auto config = DmaBufOutput::config();
        manager::RendererConfig cpu;
        cpu.renderProducts = { g_kProduct };
        cpu.providerConfig = config;
        const auto unattached = manager::makeRenderer(cpu).getValue();
        CHECK_THROWS_AS(unattached->setProductGpuPresentation(g_kProduct, true), std::invalid_argument);
        World world(manager::FrameDevice::eCpu, true, false, std::string(g_kScene), config);
        REQUIRE(world.simulation->step(g_kFrame));
        CHECK(world.frame()[1].device().isCuda());
    }
}

/** @brief The test library that adds a counting input-window table; see InputWindowLibrary.hpp. */
class InputWindowLibrary
{
public:
    /** @brief Whether this run uses the test library. */
    static bool available()
    {
        return std::getenv("ISAACSIM_TEST_INPUT_WINDOW_LIBRARY") != nullptr;
    }

    /** @brief Settings that name the test library; the RTX one must be loaded first, as World does. */
    static std::shared_ptr<const registration::ProviderConfig> config()
    {
        const char* library = std::getenv("ISAACSIM_TEST_INPUT_WINDOW_LIBRARY");
        REQUIRE(library);
        return std::make_shared<registration::ProviderConfig>(library);
    }

    /** @brief Load the test library, which renderers then share, and find its entry points; after config(). */
    InputWindowLibrary()
    {
        // Never closed: renderers keep the library loaded anyway.
        void* library = dlopen(std::getenv("ISAACSIM_TEST_INPUT_WINDOW_LIBRARY"), RTLD_NOW);
        REQUIRE(library);
        m_declarations = reinterpret_cast<GetInputWindowDeclarations>(dlsym(library, g_kGetInputWindowDeclarations));
        m_reset = reinterpret_cast<ResetInputWindowDeclarations>(dlsym(library, g_kResetInputWindowDeclarations));
        REQUIRE(m_declarations);
        REQUIRE(m_reset);
    }

    InputWindowDeclarations declarations() const
    {
        return m_declarations();
    }

    void reset() const
    {
        m_reset();
    }

private:
    GetInputWindowDeclarations m_declarations = nullptr;
    ResetInputWindowDeclarations m_reset = nullptr;
};

// Runs in its own process against the test library that adds a counting ovrtx.raster.input_window.v1 table.
TEST_SUITE("Renderer input-window declarations" * doctest::skip(!InputWindowLibrary::available()))
{
    TEST_CASE("a renderer participant declares that its step's inputs start after its previous output")
    {
        namespace frames = isaacsim::common::frames;
        World world(manager::FrameDevice::eCpu, false, false, std::string(g_kScene), InputWindowLibrary::config());
        InputWindowLibrary library;
        REQUIRE(world.simulation->step(g_kFrame));
        const auto previous = frames::decodeFrameMetadata(world.frame()[0]).outputOrdinal;
        library.reset();
        REQUIRE(world.simulation->step(g_kFrame));
        const auto declarations = library.declarations();
        CHECK(declarations.count == 1);
        CHECK(declarations.start == previous + 1);
        CHECK(declarations.start <= declarations.ordinal);
        CHECK(frames::decodeFrameMetadata(world.frame()[0]).outputOrdinal == declarations.ordinal + 1);
    }

    TEST_CASE("a renderer driven outside a run declares no input start")
    {
        // Without run access on the stage, nothing guarantees that the host sealed no other writer's rows at the
        // renderer's output ordinals.
        REQUIRE(manager::registerRendererSchemas(RtxConfig()));
        const auto stageId = ovstage::importStageFromString(g_kScene);
        REQUIRE(stageId >= 0);
        auto state = ovstage::WorldState::create(stageId).getValue();
        manager::RendererConfig config;
        config.renderProducts = { g_kProduct };
        config.providerConfig = InputWindowLibrary::config();
        auto participant = manager::makeRenderer(config).getValue();
        InputWindowLibrary library;
        library.reset();
        const uint64_t input = state->getWriteFloor().getValue();
        const isaacsim::common::ovstage::NativeStage native{ ovstage::getStagePtr(stageId), stageId };
        REQUIRE(participant->initializeNative({ native, input, input + 1 }));
        REQUIRE(state->advanceWriteFloor(input + 1));
        REQUIRE(participant->executeNative({ input + 1, input + 1, input + 2, 0, interfaces::Duration{ 0 } }));
        REQUIRE(state->advanceWriteFloor(input + 2));
        REQUIRE(participant->executeNative({ input + 2, input + 2, input + 3, 10, interfaces::Duration{ 10 } }));
        REQUIRE(state->advanceWriteFloor(input + 3));
        CHECK(library.declarations().count == 0);
        REQUIRE(participant->close());
        participant.reset();
        state.reset();
        ovstage::closeStage(stageId);
    }

    TEST_CASE("a stage renderer declares no input start, since other writers may share its ordinals")
    {
        REQUIRE(manager::registerRendererSchemas(RtxConfig()));
        const auto config = InputWindowLibrary::config();
        const auto stageId = ovstage::importStageFromString(g_kScene);
        REQUIRE(stageId >= 0);
        manager::RendererConfig rendererConfig;
        rendererConfig.renderProducts = { g_kProduct };
        rendererConfig.providerConfig = config;
        auto made = manager::makeStageRenderer(stageId, rendererConfig);
        REQUIRE_MESSAGE(made, (made ? std::string() : made.getError().message));
        auto renderer = made.getValue();
        InputWindowLibrary library;
        library.reset();
        REQUIRE(renderer->render());
        auto state = ovstage::WorldState::create(stageId).getValue();
        const std::vector<double> moved{ 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 20, 0, 10, 1 };
        REQUIRE(state->publishExclusive(
            [&](uint64_t ordinal)
            {
                return state->write(interfaces::Paths{ g_kCamera }, "omni:xform",
                                    interfaces::Values(array::Array(moved).reshape({ 1, 16 })), ordinal);
            }));
        REQUIRE(renderer->render(interfaces::Timestamp{ 1'000'000'000 }));
        CHECK(library.declarations().count == 0);
        REQUIRE(renderer->close());
        state.reset();
        renderer.reset();
        CHECK(ovstage::closeStage(stageId));
    }
}

TEST_CASE("native frame description and retirement can overlap public stage close")
{
    auto world = std::make_unique<World>(manager::FrameDevice::eCuda, true);
    std::vector<interfaces::Values::ArrayList> frames;
    for (int index = 0; index < 8; ++index)
    {
        REQUIRE(world->simulation->step(g_kFrame));
        frames.push_back(world->frame());
    }
    const std::weak_ptr<void> stage = ovstage::retainStage(world->stageId);
    std::promise<void> start;
    auto retirement = std::async(std::launch::async,
                                 [frames = std::move(frames), ready = start.get_future()]() mutable
                                 {
                                     ready.wait();
                                     bool exported = true;
                                     for (auto& frame : frames)
                                     {
                                         auto image =
                                             isaacsim::common::frames::decodeFrameImage(interfaces::Values(frame));
                                         exported = image && !image->describe().is_null() && exported;
                                         frame.clear();
                                     }
                                     return exported;
                                 });
    start.set_value();
    world.reset();
    const bool exported = retirement.get();
    if (std::getenv("ISAACSIM_REQUIRE_NATIVE_TEXTURE"))
    {
        CHECK(exported);
    }
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!stage.expired() && std::chrono::steady_clock::now() < deadline)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    CHECK(stage.expired());
}

TEST_CASE("SDK CUDA readiness accepts no event and waits without a current context")
{
    // The SDK defines wait_event == 0 as no dependency, including a CPU-only/no-driver caller.
    CHECK_NOTHROW(details::waitForCudaImage(0));
    const auto& driver = isaacsim::common::cuda::CudaRuntime::getInstance(/*throwIfInvalid=*/false);
    REQUIRE_MESSAGE(driver.isLoaded(), "CUDA driver is unavailable");
    const auto retain = driver.getFunction<decltype(&cuDevicePrimaryCtxRetain)>("cuDevicePrimaryCtxRetain");
    const auto release = driver.getFunction<decltype(&cuDevicePrimaryCtxRelease)>("cuDevicePrimaryCtxRelease_v2");
    const auto push = driver.getFunction<decltype(&cuCtxPushCurrent)>("cuCtxPushCurrent_v2");
    const auto pop = driver.getFunction<decltype(&cuCtxPopCurrent)>("cuCtxPopCurrent_v2");
    const auto current = driver.getFunction<decltype(&cuCtxGetCurrent)>("cuCtxGetCurrent");
    const auto create = driver.getFunction<decltype(&cuEventCreate)>("cuEventCreate");
    const auto record = driver.getFunction<decltype(&cuEventRecord)>("cuEventRecord");
    const auto destroy = driver.getFunction<decltype(&cuEventDestroy)>("cuEventDestroy_v2");
    REQUIRE(retain);
    REQUIRE(release);
    REQUIRE(push);
    REQUIRE(pop);
    REQUIRE(current);
    REQUIRE(create);
    REQUIRE(record);
    REQUIRE(destroy);
    CUcontext context = nullptr;
    REQUIRE(retain(&context, 0) == CUDA_SUCCESS);
    std::shared_ptr<void> retained(context, [release](void*) { release(0); });
    REQUIRE(push(context) == CUDA_SUCCESS);
    std::shared_ptr<void> binding(context,
                                  [pop](void*)
                                  {
                                      CUcontext ignored = nullptr;
                                      pop(&ignored);
                                  });
    CUevent event = nullptr;
    REQUIRE(create(&event, CU_EVENT_DISABLE_TIMING | CU_EVENT_BLOCKING_SYNC) == CUDA_SUCCESS);
    std::shared_ptr<void> completion(event, [destroy](void* value) { destroy(static_cast<CUevent>(value)); });
    REQUIRE(record(event, nullptr) == CUDA_SUCCESS);
    auto waited = std::async(std::launch::async,
                             [current, event]
                             {
                                 CUcontext before = nullptr, after = nullptr;
                                 if (current(&before) != CUDA_SUCCESS || before)
                                 {
                                     return false;
                                 }
                                 details::waitForCudaImage(reinterpret_cast<uintptr_t>(event));
                                 return current(&after) == CUDA_SUCCESS && !after;
                             });
    CHECK(waited.get());
}

TEST_CASE("native presentation polls all completed mappings without describing dropped frames")
{
    if (!hasNativeTextureExport())
    {
        return;
    }
    auto storage = std::make_shared<array::Array>(
        array::Array(std::vector<uint8_t>(64 * 48 * 4, 127)).reshape({ 48, 64, 4 }).toDevice(array::Device::Cuda()));
    REQUIRE(storage->reshape({ static_cast<int64_t>(storage->size()) }).get<std::vector<uint8_t>>() ==
            std::vector<uint8_t>(64 * 48 * 4, 127));
    const auto makeSource = [&]
    {
        auto source = std::make_shared<details::RenderedImage>();
        source->data = storage->data();
        source->deviceType = 2;
        source->deviceId = 0;
        source->dtypeCode = 1;
        source->dtypeBits = 8;
        source->shape = { 48, 64, 4 };
        source->release = [storage] {};
        return source;
    };
    details::GpuPresentation bridge;
    std::vector<std::shared_ptr<const isaacsim::common::frames::NativeImage>> images;
    std::vector<std::weak_ptr<details::RenderedImage>> mappings;
    for (int index = 0; index < 16; ++index)
    {
        auto source = makeSource();
        mappings.push_back(source);
        auto image = bridge.copy("/Product", "/Color", source);
        REQUIRE(image);
        images.push_back(std::move(image));
    }
    // Waiting the final copy confirms earlier work in this stream completed, without describing those frames.
    REQUIRE_FALSE(images.back()->describe().is_null());
    images.clear();
    const auto later = bridge.copy("/OtherProduct", "/Color", makeSource());
    REQUIRE(later);
    for (const auto& mapping : mappings)
    {
        CHECK(mapping.expired());
    }

    // Exercise consumer waits and reference release on another thread while the worker keeps reusing slots.
    std::future<nlohmann::json> described;
    for (int index = 0; index < 128; ++index)
    {
        auto image = bridge.copy("/Product", "/Color", makeSource());
        REQUIRE(image);
        if (described.valid())
        {
            CHECK_FALSE(described.get().is_null());
        }
        described = std::async(std::launch::async, [image = std::move(image)] { return image->describe(); });
    }
    CHECK_FALSE(described.get().is_null());

    // Removing generation entries must not let queued work match a recreated product's generation.
    details::AsyncPresentation worker;
    std::promise<void> release;
    const auto ready = release.get_future().share();
    auto blocked = makeSource();
    blocked->waitUntilReady = [ready] { ready.wait(); };
    auto old = worker.enqueue("/Recreated", "/Color", std::move(blocked), true);
    worker.removeProduct("/Recreated");
    auto intermediate = worker.enqueue("/Recreated", "/Color", makeSource(), true);
    worker.removeProduct("/Recreated");
    auto fresh = worker.enqueue("/Recreated", "/Color", makeSource(), true);
    release.set_value();
    REQUIRE(old);
    REQUIRE(intermediate);
    REQUIRE(fresh);
    REQUIRE(old->native);
    REQUIRE(intermediate->native);
    REQUIRE(fresh->native);
    CHECK(old->native->describe().is_null());
    CHECK(intermediate->native->describe().is_null());
    CHECK_FALSE(fresh->native->describe().is_null());
}

TEST_CASE("native presentation retains dropped source mappings until completion")
{
    // Match production initialization: OVRTX starts before its presentation bridge creates an EGL context.
    // This also keeps the test independent of doctest's case ordering.
    if (!hasNativeTextureExport())
    {
        return;
    }
    for (const bool closeBeforeDescribe : { false, true })
    {
        auto storage = std::make_shared<array::Array>(
            array::Array(std::vector<uint8_t>(64 * 48 * 4, 127)).reshape({ 48, 64, 4 }).toDevice(array::Device::Cuda()));
        // Direct bridge fixtures confirm upload completion as the presentation worker does for SDK images.
        REQUIRE(storage->reshape({ static_cast<int64_t>(storage->size()) }).get<std::vector<uint8_t>>() ==
                std::vector<uint8_t>(64 * 48 * 4, 127));
        auto source = std::make_shared<details::RenderedImage>();
        source->data = storage->data();
        source->deviceType = 2;
        source->deviceId = 0;
        source->dtypeCode = 1;
        source->dtypeBits = 8;
        source->shape = { 48, 64, 4 };
        source->release = [storage] {};
        std::weak_ptr<details::RenderedImage> mapping = source;
        auto bridge = std::make_unique<details::GpuPresentation>();
        auto image = bridge->copy("/Product", "/Color", source);
        REQUIRE(image);
        // Drop every producer/publication reference without observing completion. The queued copy owns its input.
        storage.reset();
        source.reset();
        CHECK_FALSE(mapping.expired());
        if (closeBeforeDescribe)
        {
            bridge.reset();
            CHECK(mapping.expired());
        }
        // describe() must wait for the copy's event before releasing the source and exposing its descriptor.
        const auto information = image->describe();
        REQUIRE_FALSE(information.is_null());
        CHECK(mapping.expired());
        CHECK(information["codedSize"]["width"] == 64);
        CHECK(information["codedSize"]["height"] == 48);
    }
}
#endif

#if defined(__linux__)
TEST_CASE("native presentation updates cached DMA-BUF imports and preserves retained pixels")
{
    // OVRTX initializes before CUDA/EGL presentation, matching application startup.
    if (!hasNativeTextureExport())
    {
        return;
    }
    const auto pattern = [](int width, int height, int seed)
    {
        std::vector<uint8_t> bytes(static_cast<size_t>(width) * height * 4);
        for (int y = 0; y < height; ++y)
        {
            for (int x = 0; x < width; ++x)
            {
                const size_t index = (static_cast<size_t>(y) * width + x) * 4;
                bytes[index] = static_cast<uint8_t>(x * 7 + y * 3 + seed * 17);
                bytes[index + 1] = static_cast<uint8_t>(x * 2 + y * 11 + seed * 23);
                bytes[index + 2] = static_cast<uint8_t>(x * 13 + y * 5 + seed * 31);
                bytes[index + 3] = 255;
            }
        }
        return bytes;
    };
    auto bridge = std::make_unique<details::GpuPresentation>();
    const auto submit = [&](int width, int height, int seed)
    {
        auto storage = std::make_shared<array::Array>(
            array::Array(pattern(width, height, seed)).reshape({ height, width, 4 }).toDevice(array::Device::Cuda()));
        // The bridge's nonblocking stream requires host-confirmed upload completion.
        REQUIRE(storage->reshape({ static_cast<int64_t>(storage->size()) }).get<std::vector<uint8_t>>() ==
                pattern(width, height, seed));
        auto source = std::make_shared<details::RenderedImage>();
        source->data = storage->data();
        source->deviceType = 2;
        source->deviceId = 0;
        source->dtypeCode = 1;
        source->dtypeBits = 8;
        source->shape = { height, width, 4 };
        source->release = [storage] {};
        auto image = bridge->copy("/PatternProduct", "/Color", source);
        return image;
    };
    const auto checkPixels = [&](native_texture_test::TextureReader::Image& imported, int width, int height, int seed)
    {
        const auto expected = pattern(width, height, seed);
        const auto actual = imported.read();
        REQUIRE(actual.size() == expected.size());
        const auto difference = std::mismatch(actual.begin(), actual.end(), expected.begin());
        if (difference.first != actual.end())
        {
            const auto byte = std::distance(actual.begin(), difference.first);
            MESSAGE("RGBA mismatch: width=", width, " height=", height, " seed=", seed, " byte=", byte);
            CHECK(static_cast<int>(*difference.first) == static_cast<int>(*difference.second));
        }
        CHECK(difference.first == actual.end());
    };
    constexpr int width = 37, height = 23;
    auto held = submit(width, height, 1);
    REQUIRE(held);
    native_texture_test::TextureReader reader(0);
    native_texture_test::TextureReader::Image heldImport(reader, held->describe());
    checkPixels(heldImport, width, height, 1);
    auto current = submit(width, height, 2);
    REQUIRE(current);
    REQUIRE(current != held);
    const auto initialDescription = current->describe();
    const int reusableDescriptor = initialDescription["handle"]["nativePixmap"]["planes"][0]["fd"].get<int>();
    native_texture_test::TextureReader::Image cachedImport(reader, initialDescription);
    checkPixels(cachedImport, width, height, 2);
    for (int seed = 3; seed <= 10; ++seed)
    {
        // Emulate a consumer that caches its imported texture but releases each frame lease after reading.
        current.reset();
        current = submit(width, height, seed);
        REQUIRE(current);
        const auto description = current->describe();
        CHECK(description["handle"]["nativePixmap"]["planes"][0]["fd"].get<int>() == reusableDescriptor);
        checkPixels(cachedImport, width, height, seed);
        // A different consumer still owns this earlier frame; it must never be overwritten.
        checkPixels(heldImport, width, height, 1);
    }
    current.reset();
    auto resized = submit(41, 17, 11);
    REQUIRE(resized);
    auto resizedDescription = resized->describe();
    CHECK(resizedDescription["codedSize"]["width"] == 41);
    CHECK(resizedDescription["codedSize"]["height"] == 17);
    native_texture_test::TextureReader::Image resizedImport(reader, resizedDescription);
    checkPixels(resizedImport, 41, 17, 11);
    checkPixels(heldImport, width, height, 1);
    auto secondResize = submit(19, 31, 12);
    REQUIRE(secondResize);
    native_texture_test::TextureReader::Image secondResizeImport(reader, secondResize->describe());
    checkPixels(secondResizeImport, 19, 31, 12);
    checkPixels(resizedImport, 41, 17, 11);
    // Imported allocations and their retained frame leases remain readable after producer shutdown.
    bridge.reset();
    checkPixels(heldImport, width, height, 1);
    checkPixels(resizedImport, 41, 17, 11);
    checkPixels(secondResizeImport, 19, 31, 12);
}
#endif
