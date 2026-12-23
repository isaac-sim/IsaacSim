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

#include "AsyncPresentation.hpp"
#include "FramePublication.hpp"
#include "Pick.hpp"
#include "RendererBackend.hpp"
#include "RendererInputs.hpp"

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/frames/Frame.hpp>
#include <isaacsim/common/interfaces/Cadence.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/logging/Logging.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/rendering/manager/Frame.hpp>
#include <isaacsim/rendering/manager/Renderer.hpp>
#include <isaacsim/rendering/registration/ProviderConfig.hpp>
#include <isaacsim/usd/ovstage/RunAccess.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <exception>
#include <iterator>
#include <map>
#include <memory>
#include <mutex>
#include <numeric>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace rendering
{
namespace manager
{

namespace array = common::array;
namespace interfaces = common::interfaces;

namespace
{

interfaces::Unexpected error(interfaces::StatusCode code, std::string message)
{
    return interfaces::Unexpected(interfaces::Status{ code, std::move(message), {} });
}

/** @brief A read that found no value yet, or only a value newer than the snapshot: there is nothing to act on. */
bool isAbsent(const interfaces::Status& status)
{
    return status.code == interfaces::StatusCode::eInvalidArgument ||
           status.code == interfaces::StatusCode::eNotFound || status.code == interfaces::StatusCode::eOutOfRange;
}

/** @brief The logger of this library. */
const common::logging::Logger& logger()
{
    static const common::logging::Logger s_kLogger("isaacsim.rendering.manager");
    return s_kLogger;
}

} // namespace

/** @brief Cadence, lifecycle, frame publication, and the retained failure around one renderer. */
class Renderer::Impl
{
public:
    RendererConfig config;
    // What getNativeInputs() reports: RendererConfig::inputs until initialization; then the transforms of the physics
    // bodies, followed by RendererConfig::inputs.
    std::vector<common::ovstage::NativeInput> inputs;
    std::mutex demandMutex;
    std::set<std::string> products;
    std::set<std::string> removedProducts;
    std::set<std::string> disabledProducts;
    std::set<std::string> gpuProducts;
    std::set<std::string> retiredGpuProducts;
    std::vector<std::string> selectionPaths;
    // Serializes replacements of the library settings, so the last one applied is the one reported.
    mutable std::mutex providerMutex;
    std::shared_ptr<const registration::ProviderConfig> providerConfig;
    std::optional<common::interfaces::Cadence> cadence;
    std::unique_ptr<details::RendererBackend> renderer;
    std::unique_ptr<details::AsyncPresentation> asynchronous;
    std::unique_ptr<usd::ovstage::WorldState> state;
    // Identifier of the last answered pick request of each product.
    std::map<std::string, uint64_t> answeredPicks;
    // Identifier of the pick request of each product that the renderer was asked for and has not answered yet.
    std::map<std::string, uint64_t> requestedPicks;
    bool attached = false;
    bool reactive = false;
    bool published = false;
    bool initializeAttempted = false;
    // Set once initializeNative() was attempted: the renderer may hold the stage even if it failed.
    bool closeRequired = false;
    std::optional<interfaces::Status> failure;
    interfaces::Timestamp time = 0;
    bool activated = false;

    ~Impl()
    {
        if (state)
        {
            state->releaseArrays({}, {});
        }
        asynchronous.reset();
        // close() detaches; this only covers a participant destroyed without it, while its stage is still open.
        if (renderer)
        {
            static_cast<void>(renderer->detach());
        }
    }

    /** @brief Keep the first failure, attributed to the renderer, and return it. */
    interfaces::Unexpected fail(interfaces::Status status)
    {
        if (!failure)
        {
            status.details.insert_or_assign("library", config.providerConfig->getLibrary());
            failure = std::move(status);
        }
        return interfaces::Unexpected(*failure);
    }

    /**
     * @brief Call renderer code, converting exceptions into failures attributed to the renderer.
     * @param[in] operation Name of the operation, for diagnostics.
     * @param[in] retain True to keep the failure for every later call; close() failures can be retried instead.
     */
    template <class Call>
    auto guarded(const char* operation, bool retain, Call&& call) -> decltype(call())
    {
        const auto failed = [&](interfaces::Status status) -> decltype(call())
        {
            if (retain)
            {
                return fail(std::move(status));
            }
            status.details.insert_or_assign("library", config.providerConfig->getLibrary());
            return interfaces::Unexpected(std::move(status));
        };
        try
        {
            auto result = call();
            if (!result)
            {
                return failed(result.getError());
            }
            return result;
        }
        catch (const std::exception& exception)
        {
            return failed(interfaces::Status{ interfaces::StatusCode::eInternalError,
                                              std::string("Renderer ") + operation + " threw: " + exception.what(),
                                              {} });
        }
        catch (...)
        {
            return failed(interfaces::Status{
                interfaces::StatusCode::eInternalError, std::string("Renderer ") + operation + " threw", {} });
        }
    }

    /**
     * @brief Pick requests written since they were last answered, as of a sealed ordinal.
     * @details A request stays pending, and is asked for again, until the renderer returns its hits. A request whose
     * region is invalid is answered with no hits instead of being sent to the renderer.
     */
    interfaces::Result<std::vector<details::PickRegion>> pendingPicks(const std::vector<std::string>& registered,
                                                                      uint64_t ordinal,
                                                                      std::vector<std::pair<std::string, PickResult>>& rejected)
    {
        std::vector<details::PickRegion> picks;
        for (const auto& product : registered)
        {
            auto request = state->read(product, g_kPickRequestAttribute, ordinal);
            if (!request)
            {
                if (isAbsent(request.getError()))
                {
                    continue;
                }
                return interfaces::Unexpected(request.getError());
            }
            const auto* stored = std::get_if<array::Array>(&request.getValue().getStorage());
            if (!stored || stored->size() != 5)
            {
                continue;
            }
            const auto values = stored->reshape({ 5 }).get<std::vector<double>>();
            const auto decoded = details::decodePickRequest(values);
            if (!decoded)
            {
                // Answer a well-formed identifier with no hits, so its writer is not left waiting.
                const double id = values[0];
                if (std::isfinite(id) && id >= 1.0 && id < static_cast<double>(details::g_kMaxPickId) &&
                    id == std::floor(id) && answeredPicks[product] != static_cast<uint64_t>(id))
                {
                    requestedPicks.erase(product);
                    rejected.push_back({ product, PickResult{ static_cast<uint64_t>(id), {} } });
                }
                continue;
            }
            const auto answered = answeredPicks.find(product);
            if (answered != answeredPicks.end() && answered->second == decoded->id)
            {
                continue;
            }
            requestedPicks[product] = decoded->id;
            picks.push_back({ product, decoded->left, decoded->top, decoded->right, decoded->bottom });
        }
        return picks;
    }

    /** @brief Store the answer to a pick request of a product at an ordinal. */
    interfaces::Result<void> answerPick(const std::string& product, const PickResult& answer, uint64_t outputOrdinal)
    {
        auto written = state->write(
            product, g_kPickResultAttribute,
            interfaces::Values(interfaces::Values::StringList{ details::encodePickResult(answer) }), outputOrdinal);
        published |= written.hasValue();
        return written;
    }

    /** @brief Publish an error row for each RenderVar a rejected product orders, so consumers see the failure. */
    void publishError(const std::string& product,
                      const std::string& message,
                      uint64_t inputOrdinal,
                      uint64_t outputOrdinal,
                      interfaces::Timestamp frameTime)
    {
        for (const auto& variable : common::frames::orderedRenderVars(*state, product, inputOrdinal))
        {
            published |=
                logPublication(product, variable,
                               common::frames::publishFrameError(*state, variable, product, message, state->getStageId(),
                                                                 inputOrdinal, outputOrdinal, frameTime));
        }
    }

    /** @brief Log a publication failure; one output's failure must not stop the others. */
    static bool logPublication(const std::string& product,
                               const std::string& variable,
                               const interfaces::Result<void>& written)
    {
        if (written)
        {
            return true;
        }
        logger().log(common::logging::LogLevel::eError,
                     "Could not publish " + product + ":" + variable + ": " + written.getError().message);
        return false;
    }

    /**
     * @brief Hand the backend where the inputs of this activation's step start, rendered or not.
     * @details Only during a run, while run access is registered on the stage: the simulation then seals no other
     * writer's rows at the renderer's output ordinals. A host that drives executeNative() directly may, so its steps
     * declare no input start.
     */
    void setInputWindow(const common::ovstage::NativeActivation& activation)
    {
        renderer->setInputWindow(usd::ovstage::runInputId(state->getStageId()) != 0 ? activation.inputStartOrdinal : 0);
    }

    /** @brief Render the stage as of a sealed ordinal and publish frames and pick answers at the output ordinal. */
    interfaces::Result<void> render(const common::ovstage::NativeActivation& activation)
    {
        const uint64_t inputOrdinal = activation.inputOrdinal;
        const uint64_t outputOrdinal = activation.outputOrdinal;
        const interfaces::Duration elapsed = activation.elapsed;
        const interfaces::Timestamp frameTime = activation.time;
        setInputWindow(activation);
        std::vector<std::string> registered;
        std::vector<std::string> activeProducts;
        std::set<std::string> nativeProducts;
        {
            // Destroyed after the lock, since their deleters release rendered images to the renderer library or wait
            // for their producers.
            std::vector<interfaces::Values::ArrayList> released;
            std::lock_guard<std::mutex> lock(demandMutex);
            registered.assign(products.begin(), products.end());
            nativeProducts = gpuProducts;
            renderer->setSelectionOutline(selectionPaths);
            for (const auto& product : products)
            {
                if (!disabledProducts.count(product))
                {
                    activeProducts.push_back(product);
                }
            }
            for (const auto& product : removedProducts)
            {
                for (const auto& attribute :
                     { common::frames::frameAttribute(product), common::frames::frameMetadataAttribute(product) })
                {
                    auto arrays = state->releaseArrays({}, attribute);
                    released.insert(
                        released.end(), std::make_move_iterator(arrays.begin()), std::make_move_iterator(arrays.end()));
                }
                requestedPicks.erase(product);
                answeredPicks.erase(product);
                retiredGpuProducts.insert(product);
            }
            if (asynchronous)
            {
                for (const auto& product : retiredGpuProducts)
                {
                    asynchronous->removeProduct(product);
                }
            }
            retiredGpuProducts.clear();
            removedProducts.clear();
        }
        std::vector<std::pair<std::string, PickResult>> rejected;
        auto picks = pendingPicks(registered, inputOrdinal, rejected);
        if (!picks)
        {
            return interfaces::Unexpected(picks.getError());
        }
        const double seconds = static_cast<double>(elapsed.count()) * 1e-9;
        auto products = std::move(activeProducts);
        std::vector<std::pair<std::string, std::string>> rejectedProducts;
        // Read the input stage before authoring any output attributes. The OVRTX bindings and Vulkan refuse a step
        // without a product, so a renderer whose last product was removed skips its step; its released frames are
        // already unpublished. The library reads this step's inputs at its next step, and Vulkan and OpenGL keep that
        // product's resources until a later step omits it.
        if (!products.empty())
        {
            auto rendered =
                renderer->render(products, seconds, inputOrdinal, picks.getValue(), nativeProducts, config.cpuReadback);
            if (!rendered && products.size() > 1)
            {
                // Isolate rejected products only after a batch fails; the renderer owns validation.
                std::vector<std::string> failed;
                for (const auto& product : products)
                {
                    auto single =
                        renderer->render({ product }, seconds, inputOrdinal, {}, nativeProducts, config.cpuReadback);
                    if (!single)
                    {
                        failed.push_back(product);
                        rejectedProducts.emplace_back(product, single.getError().message);
                    }
                }
                if (failed.size() < products.size())
                {
                    // Reject only for this attempt; later ordinals may repair a product or recover from a transient
                    // error.
                    products.erase(
                        std::remove_if(products.begin(), products.end(),
                                       [&](const std::string& product)
                                       { return std::find(failed.begin(), failed.end(), product) != failed.end(); }),
                        products.end());
                    rendered = renderer->render(
                        products, seconds, inputOrdinal, picks.getValue(), nativeProducts, config.cpuReadback);
                }
            }
            for (const auto& [product, message] : rejectedProducts)
            {
                publishError(product, message, inputOrdinal, outputOrdinal, frameTime);
            }
            if (!rendered && products.empty())
            {
                return interfaces::Unexpected(rendered.getError());
            }
            if (!rendered)
            {
                // A failed render is an output failure: every attempted product carries an error row, as in OpenGL, and
                // the simulation keeps stepping so later ordinals can recover.
                for (const auto& product : products)
                {
                    if (std::none_of(rejectedProducts.begin(), rejectedProducts.end(),
                                     [&](const auto& rejection) { return rejection.first == product; }))
                    {
                        publishError(product, rendered.getError().message, inputOrdinal, outputOrdinal, frameTime);
                    }
                }
            }
            else
            {
                for (auto& var : rendered.getValue().vars)
                {
                    published |= logPublication(
                        var.product, var.path,
                        details::publishRenderedVar(*state, var, asynchronous, nativeProducts.count(var.product) != 0,
                                                    inputOrdinal, outputOrdinal, frameTime));
                }
                // A library may skip RenderVars it cannot render; each gets an error row instead of keeping its last
                // frame. A product without a frame this step, which the OVRTX C ABI allows, keeps its last frames.
                auto& returned = rendered.getValue().returned;
                std::sort(returned.begin(), returned.end());
                const auto& framed = rendered.getValue().framed;
                for (const auto& product : products)
                {
                    if (std::find(framed.begin(), framed.end(), product) == framed.end())
                    {
                        continue;
                    }
                    for (const auto& variable : common::frames::orderedRenderVars(*state, product, inputOrdinal))
                    {
                        if (!std::binary_search(returned.begin(), returned.end(), std::make_pair(product, variable)))
                        {
                            published |= logPublication(
                                product, variable,
                                common::frames::publishFrameError(
                                    *state, variable, product, "The renderer library did not produce this RenderVar",
                                    state->getStageId(), inputOrdinal, outputOrdinal, frameTime));
                        }
                    }
                }
                for (auto& hits : rendered.getValue().picks)
                {
                    // Hits answer the request the renderer was asked for; a request stays pending until they arrive.
                    const auto requested = requestedPicks.find(hits.product);
                    if (requested == requestedPicks.end())
                    {
                        continue;
                    }
                    const PickResult answer{ requested->second, std::move(hits.paths) };
                    auto written = answerPick(hits.product, answer, outputOrdinal);
                    if (!written)
                    {
                        return written;
                    }
                    answeredPicks[hits.product] = answer.id;
                    requestedPicks.erase(requested);
                }
            }
        }
        for (const auto& [product, answer] : rejected)
        {
            auto written = answerPick(product, answer, outputOrdinal);
            if (!written)
            {
                return written;
            }
            answeredPicks[product] = answer.id;
        }
        return {};
    }
};

Renderer::Renderer(std::unique_ptr<Impl> implementation) : m_impl(std::move(implementation))
{
}

Renderer::~Renderer() = default;

bool Renderer::supportsReactiveActivation() const noexcept
{
    return true;
}

std::vector<common::ovstage::NativeInput> Renderer::getNativeInputs() const
{
    // Initialization resolves the bodies; the host queries the inputs after it, on the same worker.
    return m_impl->inputs;
}

bool Renderer::supportsSelectionOutline() const
{
    // Replacement settings have the type of the current ones, so the answer does not change.
    return getProviderConfig()->supportsSelectionOutline();
}

interfaces::Result<void> Renderer::setSelectionOutline(const std::vector<std::string>& paths)
{
    // The library would fail every render that applied a selection.
    if (!supportsSelectionOutline())
    {
        return error(interfaces::StatusCode::eNotSupported, "The renderer library draws no selection outlines");
    }
    std::set<std::string> unique;
    for (const auto& path : paths)
    {
        if (path.empty() || path.front() != '/' || path.find('\0') != std::string::npos)
        {
            return error(interfaces::StatusCode::eInvalidArgument, "Selection requires absolute prim paths");
        }
        unique.insert(path);
    }
    std::lock_guard<std::mutex> lock(m_impl->demandMutex);
    m_impl->selectionPaths.assign(unique.begin(), unique.end());
    return {};
}

interfaces::Result<void> Renderer::setProviderConfig(std::shared_ptr<const registration::ProviderConfig> config)
{
    // Declared before the lock, so the replaced settings are released after it.
    std::shared_ptr<const registration::ProviderConfig> replaced;
    std::lock_guard<std::mutex> lock(m_impl->providerMutex);
    auto configured = m_impl->renderer->configure(config);
    if (!configured)
    {
        return configured;
    }
    replaced = std::exchange(m_impl->providerConfig, std::move(config));
    return {};
}

std::shared_ptr<const registration::ProviderConfig> Renderer::getProviderConfig() const
{
    std::lock_guard<std::mutex> lock(m_impl->providerMutex);
    return m_impl->providerConfig;
}

void Renderer::addProduct(const std::string& product)
{
    if (product.empty() || product.front() != '/' || product.find('\0') != std::string::npos)
    {
        throw std::invalid_argument("Render product requires an absolute prim path");
    }
    auto& state = *m_impl;
    std::lock_guard<std::mutex> lock(state.demandMutex);
    if (state.products.insert(product).second)
    {
        state.disabledProducts.insert(product);
        if (state.config.gpuPresentation)
        {
            state.gpuProducts.insert(product);
        }
    }
}

void Renderer::removeProduct(const std::string& product)
{
    auto& state = *m_impl;
    std::lock_guard<std::mutex> lock(state.demandMutex);
    state.products.erase(product);
    state.disabledProducts.erase(product);
    state.gpuProducts.erase(product);
    state.removedProducts.insert(product);
}

void Renderer::setProductEnabled(const std::string& product, bool enabled)
{
    auto& state = *m_impl;
    std::lock_guard<std::mutex> lock(state.demandMutex);
    if (!state.products.count(product))
    {
        throw std::invalid_argument("Unknown render product: " + product);
    }
    if (enabled)
    {
        state.disabledProducts.erase(product);
    }
    else
    {
        state.disabledProducts.insert(product);
    }
}

void Renderer::setProductGpuPresentation(const std::string& product, bool enabled)
{
    auto& state = *m_impl;
    const auto requireRegistered = [&]
    {
        if (!state.products.count(product))
        {
            throw std::invalid_argument("Unknown render product: " + product);
        }
    };
    if (enabled && state.config.device != FrameDevice::eCuda && !state.config.gpuPresentation)
    {
        {
            std::lock_guard<std::mutex> lock(state.demandMutex);
            requireRegistered();
        }
        // CPU frames can be exported only by the library itself. Loading it takes no demand lock, since its
        // initializers may run arbitrary code.
        const auto exports = state.renderer->exportsDmaBuf();
        if (!exports || !exports.getValue())
        {
            throw std::invalid_argument(
                "Native texture export requires CUDA frame storage, gpuPresentation, or a renderer library that "
                "exports DMA-BUF images" +
                (exports ? std::string() : ": " + exports.getError().message));
        }
    }
    std::lock_guard<std::mutex> lock(state.demandMutex);
    requireRegistered();
    if (enabled)
    {
        state.gpuProducts.insert(product);
        state.retiredGpuProducts.erase(product);
    }
    else
    {
        if (state.gpuProducts.erase(product))
        {
            state.retiredGpuProducts.insert(product);
        }
    }
}


interfaces::RationalRate Renderer::getRate() const
{
    return m_impl->config.rate;
}

std::vector<std::string> Renderer::getRenderProducts() const
{
    std::lock_guard<std::mutex> lock(m_impl->demandMutex);
    return { m_impl->products.begin(), m_impl->products.end() };
}

const RendererConfig& Renderer::getConfig() const
{
    return m_impl->config;
}

interfaces::Result<interfaces::Timestamp> Renderer::getNextActivationTime() const
{
    return m_impl->cadence->getNextTime();
}

interfaces::Result<void> Renderer::close()
{
    if (!m_impl->closeRequired)
    {
        return {};
    }
    // IParticipant requires the host to join the execution worker before close(), so render cannot enqueue here.
    m_impl->asynchronous.reset();
    auto closed = m_impl->guarded("close", false, [&] { return m_impl->renderer->detach(); });
    if (!closed)
    {
        return closed;
    }
    m_impl->closeRequired = false;
    m_impl->attached = false;
    // Destroying the writer releases its retained values; arrays already read remain valid.
    m_impl->state.reset();
    return {};
}

interfaces::Result<void> Renderer::initializeNative(const common::ovstage::NativeInitialization& initialization)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.rendering.manager");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Renderer.initializeNative");

    if (!initialization.stage.stage || initialization.outputOrdinal <= initialization.inputOrdinal)
    {
        return error(interfaces::StatusCode::eInvalidArgument, "Invalid viewport initialization coordinates");
    }
    if (m_impl->failure)
    {
        return interfaces::Unexpected(*m_impl->failure);
    }
    // A participant runs one simulation; its cadence and time continue from that run.
    if (m_impl->initializeAttempted)
    {
        return error(interfaces::StatusCode::ePreconditionFailed, "Renderer participant can be initialized only once");
    }
    m_impl->initializeAttempted = true;
    m_impl->reactive = initialization.reactive;
    auto stage = usd::ovstage::retainStage(initialization.stage.stageId);
    if (!stage || stage.get() != initialization.stage.stage)
    {
        return m_impl->fail({ interfaces::StatusCode::eInvalidArgument, "The native stage is no longer open", {} });
    }
    auto state = usd::ovstage::WorldState::create(initialization.stage.stageId);
    if (!state)
    {
        return m_impl->fail(state.getError());
    }
    m_impl->state = std::move(state.getValue());
    m_impl->closeRequired = true;
    // A renderer in another process reads where the physics bodies are from the host; listed once, here.
    auto bodies = usd::ovstage::readEnabledPhysicsBodyPaths(*m_impl->state, initialization.inputOrdinal);
    if (!bodies)
    {
        return m_impl->fail(bodies.getError());
    }
    m_impl->inputs = makeRendererInputs(bodies.getValue(), m_impl->config.inputs);
    // Initialization reads the stage it was given, so it has no input start.
    common::ovstage::NativeActivation activation;
    activation.inputOrdinal = initialization.inputOrdinal;
    activation.outputOrdinal = initialization.outputOrdinal;
    auto initialized = m_impl->guarded("initialization", true,
                                       [&]() -> interfaces::Result<void>
                                       {
                                           auto attached = m_impl->renderer->attach(std::move(stage));
                                           if (!attached)
                                           {
                                               return attached;
                                           }
                                           m_impl->attached = true;
                                           if (m_impl->reactive)
                                           {
                                               return {};
                                           }
                                           return m_impl->render(activation);
                                       });
    if (!initialized)
    {
        return initialized;
    }
    return {};
}

interfaces::Result<bool> Renderer::executeNative(const common::ovstage::NativeActivation& activation)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.rendering.manager");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "Renderer.executeNative");

    if (m_impl->failure)
    {
        return interfaces::Unexpected(*m_impl->failure);
    }
    if (!m_impl->attached)
    {
        return error(interfaces::StatusCode::ePreconditionFailed, "Renderer participant is not initialized");
    }
    const auto elapsed = activation.elapsed.count();
    // The first frame is at time zero; each later one follows the previous by exactly the elapsed time.
    const bool consistent =
        activation.outputOrdinal > activation.inputOrdinal && elapsed >= 0 &&
        (m_impl->activated ? activation.time > m_impl->time && activation.time - m_impl->time == elapsed :
                             activation.time == 0 && elapsed == 0);
    if (!consistent)
    {
        return error(interfaces::StatusCode::eInvalidArgument, "Invalid viewport activation coordinates");
    }
    m_impl->published = false;
    if (!m_impl->reactive || activation.triggered)
    {
        auto rendered = m_impl->guarded("render", true, [&] { return m_impl->render(activation); });
        if (!rendered)
        {
            return interfaces::Unexpected(rendered.getError());
        }
    }
    else
    {
        // The library reads this untriggered activation's inputs at its next rendered step.
        m_impl->setInputWindow(activation);
    }
    m_impl->time = activation.time;
    m_impl->activated = true;
    if (auto accepted = m_impl->cadence->accept(activation.time); !accepted)
    {
        return interfaces::Unexpected(accepted.getError());
    }
    return m_impl->published;
}

common::ovstage::NativeOutputWrites Renderer::lastOutputWrites() const noexcept
{
    return common::ovstage::NativeOutputWrites::eWorldStateOnly;
}

interfaces::Result<std::shared_ptr<Renderer>> makeRenderer(const RendererConfig& config)
{
    if (!config.rate.numerator || !config.rate.denominator)
    {
        return error(interfaces::StatusCode::eInvalidArgument, "Renderer needs a positive rate");
    }
    const std::set<std::string> unique(config.renderProducts.begin(), config.renderProducts.end());
    if (unique.size() != config.renderProducts.size() || unique.count(std::string()))
    {
        return error(interfaces::StatusCode::eInvalidArgument, "Renderer render products must be non-empty and unique");
    }
    if (!config.providerConfig || config.providerConfig->getLibrary().empty())
    {
        return error(interfaces::StatusCode::eInvalidArgument, "Renderer needs a provider config that names its library");
    }
    if (!config.gpuPresentation && !config.cpuReadback)
    {
        return error(interfaces::StatusCode::eInvalidArgument, "Renderer without CPU readback needs gpuPresentation");
    }
    for (const auto& input : config.inputs)
    {
        if (auto checked = common::ovstage::checkNativeInput(input, true); !checked)
        {
            auto status = std::move(checked.getError());
            status.message = "Renderer input is invalid: " + status.message;
            return interfaces::Unexpected(std::move(status));
        }
    }
    auto cadence = common::interfaces::Cadence::create(config.rate);
    if (!cadence)
    {
        return interfaces::Unexpected(cadence.getError());
    }

    auto implementation = std::make_unique<Renderer::Impl>();
    implementation->config = config;
    implementation->inputs = config.inputs;
    implementation->products = unique;
    if (config.gpuPresentation)
    {
        implementation->gpuProducts = unique;
    }
    const auto divisor = std::gcd(config.rate.numerator, config.rate.denominator);
    implementation->config.rate.numerator /= divisor;
    implementation->config.rate.denominator /= divisor;
    implementation->cadence.emplace(std::move(cadence.getValue()));
    implementation->providerConfig = config.providerConfig;
    // CUDA frame storage for native presentation is chosen when the library is loaded, at initialization.
    implementation->renderer =
        details::createRendererBackend(config.device, config.gpuPresentation, config.providerConfig);
    return std::shared_ptr<Renderer>(new Renderer(std::move(implementation)));
}

} // namespace manager
} // namespace rendering
} // namespace isaacsim
