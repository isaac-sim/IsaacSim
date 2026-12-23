// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "AsyncPresentation.hpp"
#include "FramePublication.hpp"
#include "RendererBackend.hpp"

#include <doctest/doctest.h>
#include <isaacsim/common/frames/Frame.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/logging/Logging.hpp>
#include <nlohmann/json_fwd.hpp>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <iterator>
#include <map>
#include <memory>
#include <new>
#include <optional>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

namespace
{
namespace details = isaacsim::rendering::manager::details;
using Publication = details::AsyncPresentation::Publication;
constexpr auto g_kTimeout = std::chrono::seconds(2);
constexpr auto g_kNoWait = std::chrono::seconds(0);

/** @brief Capture native worker warnings without depending on standard-stream formatting. */
class WarningLog
{
public:
    WarningLog()
        : m_path(std::filesystem::temp_directory_path() /
                 ("isaacsim-async-presentation-" +
                  std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + ".log"))
    {
        namespace logging = isaacsim::common::logging;
        logging::GlobalLoggingConfiguration configuration;
        configuration.filePath = m_path.string();
        configuration.fileAppend = false;
        configuration.fileLevel = logging::LogLevel::eWarning;
        REQUIRE(logging::configureGlobalLogging(configuration) == logging::ConfigureResult::eSuccess);
    }

    ~WarningLog()
    {
        namespace logging = isaacsim::common::logging;
        logging::flush();
        logging::GlobalLoggingConfiguration configuration;
        configuration.filePath = "";
        logging::configureGlobalLogging(configuration);
        std::error_code ignored;
        std::filesystem::remove(m_path, ignored);
    }

    size_t count(const std::string& message) const
    {
        isaacsim::common::logging::flush();
        std::ifstream file(m_path);
        const std::string contents((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
        size_t matches = 0, position = 0;
        while ((position = contents.find(message, position)) != std::string::npos)
        {
            ++matches;
            position += message.size();
        }
        return matches;
    }

private:
    std::filesystem::path m_path;
};

/** @brief A producer gate with observable entry and idempotent release. */
class ProducerGate
{
public:
    ProducerGate() : m_enteredFuture(m_entered.get_future().share()), m_release(m_released.get_future().share())
    {
    }

    void wait()
    {
        if (!m_hasEntered.exchange(true))
        {
            m_entered.set_value();
        }
        m_release.wait();
    }

    void open()
    {
        if (!m_isOpen.exchange(true))
        {
            m_released.set_value();
        }
    }

    const std::shared_future<void>& entered() const
    {
        return m_enteredFuture;
    }

private:
    std::promise<void> m_entered;
    std::promise<void> m_released;
    std::shared_future<void> m_enteredFuture;
    std::shared_future<void> m_release;
    std::atomic<bool> m_hasEntered{ false };
    std::atomic<bool> m_isOpen{ false };
};

/** @brief Declare after asynchronous caller futures so assertion unwinding releases their producer first. */
class OpenGateOnExit
{
public:
    explicit OpenGateOnExit(std::shared_ptr<ProducerGate> gate) : m_gate(std::move(gate))
    {
    }
    ~OpenGateOnExit()
    {
        m_gate->open();
    }

private:
    std::shared_ptr<ProducerGate> m_gate;
};

/** @brief A source requiring no GPU allocation and ineligible for native export. */
std::shared_ptr<details::RenderedImage> makeSource(std::function<void()> wait = {}, std::function<void()> release = {})
{
    auto source = std::make_shared<details::RenderedImage>();
    source->waitUntilReady = std::move(wait);
    source->release = std::move(release);
    return source;
}

/** @brief Native metadata without an allocation; tests must fail readiness or retire before copying. */
std::shared_ptr<details::RenderedImage> makeNativeSource(std::function<void()> wait)
{
    auto source = makeSource(std::move(wait));
    source->deviceType = 2;
    source->dtypeCode = 1;
    source->dtypeBits = 8;
    source->shape = { 1, 1, 4 };
    return source;
}

/** @brief Check readiness before getting a future so a failed completion is reported without an unbounded get. */
void checkCompleted(const Publication& publication)
{
    const auto status = publication.ready.wait_for(g_kTimeout);
    CHECK(status == std::future_status::ready);
    if (status == std::future_status::ready)
    {
        CHECK_NOTHROW(publication.ready.get());
    }
}

/** @brief Read a pending descriptor without making a missing completion hang the test process. */
class DescriptorRead
{
public:
    explicit DescriptorRead(std::shared_ptr<const isaacsim::common::frames::NativeImage> image)
    {
        auto result = std::make_shared<std::promise<nlohmann::json>>();
        m_result = result->get_future();
        m_thread = std::thread(
            [result, image = std::move(image)]
            {
                try
                {
                    result->set_value(image->describe());
                }
                catch (...)
                {
                    result->set_exception(std::current_exception());
                }
            });
    }

    ~DescriptorRead()
    {
        if (!m_result.valid() || m_result.wait_for(g_kNoWait) == std::future_status::ready)
        {
            m_thread.join();
        }
        else
        {
            // Only a failed completion leaves this thread blocked. It owns all captured state, so test failure
            // remains bounded without destroying objects still used by the blocked descriptor call.
            m_thread.detach();
        }
    }

    std::future_status waitFor(std::chrono::milliseconds timeout)
    {
        return m_result.wait_for(timeout);
    }

    void checkNull()
    {
        const auto status = m_result.wait_for(g_kTimeout);
        CHECK(status == std::future_status::ready);
        if (status == std::future_status::ready)
        {
            CHECK(m_result.get().is_null());
        }
    }

private:
    std::future<nlohmann::json> m_result;
    std::thread m_thread;
};
}

TEST_SUITE("AsyncPresentation CPU lifecycle")
{
    TEST_CASE("enqueue returns while the producer is blocked and retains its source until readiness")
    {
        details::AsyncPresentation worker;
        auto gate = std::make_shared<ProducerGate>();
        auto released = std::make_shared<std::promise<void>>();
        auto releasedFuture = released->get_future();
        auto source = makeSource([gate] { gate->wait(); }, [released] { released->set_value(); });
        std::weak_ptr<details::RenderedImage> weakSource = source;
        auto submitted = std::async(std::launch::async, [&worker, source = std::move(source)]() mutable
                                    { return worker.enqueue("/Product", "/Color", std::move(source), false); });
        OpenGateOnExit cleanup(gate);

        const auto submittedStatus = submitted.wait_for(g_kTimeout);
        CHECK(submittedStatus == std::future_status::ready);
        CHECK(gate->entered().wait_for(g_kTimeout) == std::future_status::ready);
        CHECK_FALSE(weakSource.expired());
        CHECK(releasedFuture.wait_for(g_kNoWait) == std::future_status::timeout);
        std::optional<Publication> publication;
        if (submittedStatus == std::future_status::ready)
        {
            publication = submitted.get();
            CHECK(publication.has_value());
            if (publication)
            {
                CHECK_FALSE(publication->native);
                CHECK(publication->ready.wait_for(g_kNoWait) == std::future_status::timeout);
            }
        }

        gate->open();
        if (submitted.valid())
        {
            publication = submitted.get();
        }
        if (publication)
        {
            checkCompleted(*publication);
        }
        CHECK(releasedFuture.wait_for(g_kTimeout) == std::future_status::ready);
        CHECK(weakSource.expired());
    }

    TEST_CASE("publication readiness gates the imported pixel array")
    {
        std::vector<uint8_t> pixels{ 1, 2, 3, 4 };
        details::AsyncPresentation worker;
        auto gate = std::make_shared<ProducerGate>();
        auto source = makeSource([gate] { gate->wait(); });
        source->data = pixels.data();
        source->deviceType = 1;
        source->dtypeCode = 1;
        source->dtypeBits = 8;
        source->shape = { 4 };
        OpenGateOnExit producerCleanup(gate);
        auto publication = worker.enqueue("/Product", "/Color", source, false);
        REQUIRE(publication.has_value());
        auto imported = details::importImage(std::move(source), publication->ready);
        REQUIRE(imported);
        auto read =
            std::async(std::launch::async, [image = imported.getValue()] { return image.get<std::vector<uint8_t>>(); });
        OpenGateOnExit readerCleanup(gate);
        CHECK(read.wait_for(std::chrono::milliseconds(20)) == std::future_status::timeout);
        gate->open();
        REQUIRE(read.wait_for(g_kTimeout) == std::future_status::ready);
        CHECK(read.get() == pixels);
    }

    TEST_CASE("backpressure bounds retained mappings without blocking the submitting thread")
    {
        WarningLog warnings;
        details::AsyncPresentation worker;
        auto gate = std::make_shared<ProducerGate>();
        auto rejectedReleased = std::make_shared<std::atomic<int>>(0);
        auto batch = std::async(
            std::launch::async,
            [&]
            {
                std::vector<std::optional<Publication>> publications;
                publications.push_back(worker.enqueue("/Product", "/Color", makeSource([gate] { gate->wait(); }), false));
                // The first mapping is in flight, so the remaining capacity is entirely queued.
                if (gate->entered().wait_for(g_kTimeout) != std::future_status::ready)
                {
                    return publications;
                }
                for (size_t index = 0; index < 32; ++index)
                {
                    publications.push_back(worker.enqueue("/Product", "/Color", makeSource(), false));
                }
                for (size_t index = 0; index < 3; ++index)
                {
                    publications.push_back(worker.enqueue(
                        "/Product", "/Color", makeSource({}, [rejectedReleased] { ++*rejectedReleased; }), false));
                }
                return publications;
            });
        OpenGateOnExit cleanup(gate);

        const auto status = batch.wait_for(g_kTimeout);
        CHECK(status == std::future_status::ready);
        if (status != std::future_status::ready)
        {
            gate->open();
        }
        const auto publications = batch.get();
        REQUIRE(publications.size() == 36);
        for (size_t index = 0; index < 33; ++index)
        {
            CHECK(publications[index].has_value());
            if (publications[index] && status == std::future_status::ready)
            {
                CHECK(publications[index]->ready.wait_for(g_kNoWait) == std::future_status::timeout);
            }
        }
        for (size_t index = 33; index < publications.size(); ++index)
        {
            CHECK_FALSE(publications[index].has_value());
        }
        CHECK(rejectedReleased->load() == 3);
        CHECK(warnings.count("Presentation queue is full;") == 1);

        gate->open();
        for (const auto& publication : publications)
        {
            if (publication)
            {
                checkCompleted(*publication);
            }
        }
        auto recovered = worker.enqueue("/Product", "/Color", makeSource(), false);
        REQUIRE(recovered.has_value());
        checkCompleted(*recovered);
    }

    TEST_CASE("a saturated queue preserves every pixel publication with or without native demand")
    {
        namespace frames = isaacsim::common::frames;
        namespace interfaces = isaacsim::common::interfaces;
        const bool native = GENERATE(false, true);
        struct World
        {
            std::map<std::tuple<std::string, std::string, uint64_t>, interfaces::Values> rows;
            int64_t getStageId() const
            {
                return 71;
            }
            interfaces::Result<void> write(const std::string& path,
                                           const std::string& attribute,
                                           const interfaces::Values& value,
                                           uint64_t ordinal)
            {
                rows.insert_or_assign({ path, attribute, ordinal }, value);
                return {};
            }
            void cancelArrays(const std::string& path, const std::string& attribute, uint64_t ordinal)
            {
                rows.erase({ path, attribute, ordinal });
            }
        };
        std::vector<uint8_t> pixels{ 7, 11, 13, 17 };
        World world;
        auto worker = std::make_unique<details::AsyncPresentation>();
        const auto source = [&](std::function<void()> wait = {})
        {
            auto image = makeSource(std::move(wait));
            image->data = pixels.data();
            image->deviceType = 1;
            image->dtypeCode = 1;
            image->dtypeBits = 8;
            image->shape = { 4 };
            return image;
        };
        const auto row = [&](const std::string& path, const std::string& product, uint64_t ordinal) -> const auto& {
            return world.rows.at({ path, frames::frameAttribute(product), ordinal });
        };
        const auto checkMetadata = [&](const interfaces::Values& values, uint64_t input, uint64_t output, int64_t time)
        {
            const auto& arrays = std::get<interfaces::Values::ArrayList>(values.getStorage());
            const auto metadata = frames::decodeFrameMetadata(arrays.front());
            CHECK(metadata.generation == 71);
            CHECK(metadata.inputOrdinal == input);
            CHECK(metadata.outputOrdinal == output);
            CHECK(metadata.time == time);
        };
        auto gate = std::make_shared<ProducerGate>();
        OpenGateOnExit cleanup(gate);
        std::vector<Publication> queued;
        auto first = worker->enqueue("/Product", "/Color", makeSource([gate] { gate->wait(); }), false);
        REQUIRE(first);
        queued.push_back(std::move(*first));
        REQUIRE(gate->entered().wait_for(g_kTimeout) == std::future_status::ready);
        for (size_t index = 0; index < 32; ++index)
        {
            auto publication = worker->enqueue("/Product", "/Color", makeSource(), false);
            REQUIRE(publication);
            queued.push_back(std::move(*publication));
        }

        // Ready outputs bypass the full readiness queue. Both namespace dimensions must remain independent.
        details::RenderedVar sibling{ "/Product", "/Sibling", source() };
        details::RenderedVar otherProduct{ "/OtherProduct", "/Color", source() };
        REQUIRE(details::publishRenderedVar(world, sibling, worker, false, 100, 101, 1000));
        REQUIRE(details::publishRenderedVar(world, otherProduct, worker, false, 100, 101, 1000));

        auto pendingGate = std::make_shared<ProducerGate>();
        auto pending = std::async(
            std::launch::async,
            [&]
            {
                details::RenderedVar output{ "/Product", "/Pending", source([pendingGate] { pendingGate->wait(); }) };
                return details::publishRenderedVar(world, output, worker, native, 100, 101, 1000);
            });
        OpenGateOnExit pendingCleanup(pendingGate);
        OpenGateOnExit pendingWorkerCleanup(gate);
        REQUIRE(pendingGate->entered().wait_for(g_kTimeout) == std::future_status::ready);
        CHECK(pending.wait_for(g_kNoWait) == std::future_status::timeout);
        pendingGate->open();
        REQUIRE(pending.wait_for(g_kTimeout) == std::future_status::ready);
        REQUIRE(pending.get());
        CHECK(frames::decodeFramePixels(row("/Pending", "/Product", 101)).get<std::vector<uint8_t>>() == pixels);

        // More RenderVars than the worker's entire capacity must still publish pixels at this ordinal.
        // The producer gate stays closed: synchronous fallback cannot depend on draining the queue.
        size_t waited = 0;
        constexpr size_t outputCount = 40;
        for (size_t index = 0; index < outputCount; ++index)
        {
            const auto path = "/Color" + std::to_string(index);
            details::RenderedVar output{ "/Product", path, source([&waited] { ++waited; }) };
            REQUIRE(details::publishRenderedVar(world, output, worker, native, 100, 101, 1000));
            const auto& published = row(path, "/Product", 101);
            checkMetadata(published, 100, 101, 1000);
            checkMetadata(world.rows.at({ path, frames::frameMetadataAttribute("/Product"), 101 }), 100, 101, 1000);
            CHECK(frames::decodeFramePixels(published).get<std::vector<uint8_t>>() == pixels);
            CHECK_FALSE(frames::decodeFrameImage(published));
        }
        CHECK(waited == outputCount);

        // A real producer failure still becomes an error row, rather than escaping from render().
        details::RenderedVar failed{ "/Product", "/Failed",
                                     source([] { throw std::runtime_error("source producer failed"); }) };
        const std::weak_ptr<details::RenderedImage> failedSource = failed.image;
        REQUIRE(details::publishRenderedVar(world, failed, worker, native, 100, 101, 1000));
        CHECK_FALSE(failed.image);
        CHECK_FALSE(failedSource.expired());
        const auto& failure = row("/Failed", "/Product", 101);
        checkMetadata(failure, 100, 101, 1000);
        CHECK_THROWS_AS(frames::decodeFramePixels(failure), interfaces::StatusError);
        const auto& failedArrays = std::get<interfaces::Values::ArrayList>(failure.getStorage());
        const auto errorBytes =
            failedArrays[2].reshape({ static_cast<int64_t>(failedArrays[2].size()) }).get<std::vector<uint8_t>>();
        CHECK(std::string(errorBytes.begin(), errorBytes.end()) == "Frame readiness failed: source producer failed");
        CHECK(failedArrays[1].size() == 0);
        CHECK_FALSE(frames::decodeFrameImage(failure));
        CHECK(frames::decodeFramePixels(row("/Sibling", "/Product", 101)).get<std::vector<uint8_t>>() == pixels);
        CHECK(frames::decodeFramePixels(row("/Color", "/OtherProduct", 101)).get<std::vector<uint8_t>>() == pixels);
        CHECK(world.rows.size() == 2 * (outputCount + 4));

        gate->open();
        for (const auto& publication : queued)
        {
            checkCompleted(publication);
        }
        details::RenderedVar recovered{ "/Product", "/Color", source([] {}) };
        REQUIRE(details::publishRenderedVar(world, recovered, worker, false, 101, 102, 2000));
        // A sentinel after the recovered frame bounds the wait before decoding its deferred pixels.
        auto drained = worker->enqueue("/Product", "/Color", makeSource(), false);
        REQUIRE(drained);
        REQUIRE(drained->ready.wait_for(g_kTimeout) == std::future_status::ready);
        const auto& restored = row("/Color", "/Product", 102);
        checkMetadata(restored, 101, 102, 2000);
        checkMetadata(world.rows.at({ "/Color", frames::frameMetadataAttribute("/Product"), 102 }), 101, 102, 2000);
        CHECK(frames::decodeFramePixels(restored).get<std::vector<uint8_t>>() == pixels);
        CHECK(frames::decodeFramePixels(row("/Color0", "/Product", 101)).get<std::vector<uint8_t>>() == pixels);
        CHECK(world.rows.size() == 2 * (outputCount + 5));
    }

    TEST_CASE("copy and allocation failures preserve pixel readiness and disable export once")
    {
        const bool allocationFailure = GENERATE(false, true);
        WarningLog warnings;
        std::atomic<int> copies{ 0 }, removals{ 0 };
        details::AsyncPresentation::ExportOperations operations;
        operations.copy = [&](const auto&, const auto&,
                              const auto&) -> std::shared_ptr<const isaacsim::common::frames::NativeImage>
        {
            ++copies;
            if (allocationFailure)
            {
                throw std::bad_alloc();
            }
            throw std::runtime_error("copy failed");
        };
        operations.removeProduct = [&](const auto&)
        {
            ++removals;
            throw std::runtime_error("removal after copy failure");
        };
        details::AsyncPresentation worker(std::move(operations));
        for (int index = 0; index < 3; ++index)
        {
            if (index != 0)
            {
                worker.removeProduct("/Product");
            }
            auto publication = worker.enqueue("/Product", "/Color", makeNativeSource({}), true);
            REQUIRE(publication.has_value());
            REQUIRE(publication->native);
            checkCompleted(*publication);
            DescriptorRead descriptor(publication->native);
            descriptor.checkNull();
        }
        CHECK(copies.load() == 1);
        CHECK(removals.load() == 0);
        CHECK(warnings.count("Native texture export disabled after image copy") == 1);
        CHECK(warnings.count("Native texture export disabled") == 1);

        // Image fallback still receives usable pixel publications after native export fails.
        std::vector<uint8_t> pixels{ 5, 9, 13, 17 };
        auto source = makeSource();
        source->data = pixels.data();
        source->deviceType = 1;
        source->dtypeCode = 1;
        source->dtypeBits = 8;
        source->shape = { 4 };
        auto fallback = worker.enqueue("/Product", "/Color", source, false);
        REQUIRE(fallback.has_value());
        checkCompleted(*fallback);
        auto imported = details::importImage(std::move(source), fallback->ready);
        REQUIRE(imported);
        CHECK(imported.getValue().get<std::vector<uint8_t>>() == pixels);
    }

    TEST_CASE("removal failure preserves later publications and disables export once")
    {
        WarningLog warnings;
        std::atomic<int> copies{ 0 }, removals{ 0 };
        details::AsyncPresentation::ExportOperations operations;
        operations.copy = [&](const auto&, const auto&,
                              const auto&) -> std::shared_ptr<const isaacsim::common::frames::NativeImage>
        {
            ++copies;
            return {};
        };
        operations.removeProduct = [&](const auto&)
        {
            ++removals;
            throw std::runtime_error("removal failed");
        };
        details::AsyncPresentation worker(std::move(operations));
        auto first = worker.enqueue("/Product", "/Color", makeNativeSource({}), true);
        REQUIRE(first.has_value());
        REQUIRE(first->native);
        checkCompleted(*first);
        DescriptorRead firstDescriptor(first->native);
        firstDescriptor.checkNull();
        REQUIRE(copies.load() == 1);

        for (int index = 0; index < 3; ++index)
        {
            worker.removeProduct("/Product");
            auto publication = worker.enqueue("/Product", "/Color", makeNativeSource({}), true);
            REQUIRE(publication.has_value());
            REQUIRE(publication->native);
            checkCompleted(*publication);
            DescriptorRead descriptor(publication->native);
            descriptor.checkNull();
        }
        CHECK(copies.load() == 1);
        CHECK(removals.load() == 1);
        CHECK(warnings.count("Native texture export disabled after product removal") == 1);
    }

    TEST_CASE("producer failures reach the publication future and do not stop later work")
    {
        details::AsyncPresentation worker;
        auto failed = worker.enqueue(
            "/Product", "/Color", makeSource([] { throw std::runtime_error("source producer failed"); }), false);
        REQUIRE(failed.has_value());
        REQUIRE(failed->ready.wait_for(g_kTimeout) == std::future_status::ready);
        CHECK_THROWS_WITH_AS(failed->ready.get(), "source producer failed", std::runtime_error);
        auto next = worker.enqueue("/Product", "/Color", makeSource(), false);
        REQUIRE(next.has_value());
        checkCompleted(*next);
    }

    TEST_CASE("native demand skips unsupported RenderVars without skipping source readiness")
    {
        details::AsyncPresentation worker;
        auto completed = std::make_shared<std::atomic<int>>(0);
        auto depth = makeNativeSource([completed] { ++*completed; });
        depth->dtypeCode = 2;
        depth->dtypeBits = 32;
        depth->shape = { 2, 2 };
        auto publication = worker.enqueue("/Product", "/Depth", std::move(depth), true);
        REQUIRE(publication.has_value());
        CHECK_FALSE(publication->native);
        checkCompleted(*publication);
        CHECK(completed->load() == 1);
    }

    TEST_CASE("native placeholder readers complete with a null descriptor when producer readiness fails")
    {
        details::AsyncPresentation worker;
        auto gate = std::make_shared<ProducerGate>();
        auto submitted = std::async(std::launch::async,
                                    [&]
                                    {
                                        return worker.enqueue("/Product", "/Color",
                                                              makeNativeSource(
                                                                  [gate]
                                                                  {
                                                                      gate->wait();
                                                                      throw std::runtime_error("native producer failed");
                                                                  }),
                                                              true);
                                    });
        OpenGateOnExit cleanup(gate);
        REQUIRE(submitted.wait_for(g_kTimeout) == std::future_status::ready);
        auto publication = submitted.get();
        REQUIRE(publication.has_value());
        REQUIRE(publication->native);
        REQUIRE(gate->entered().wait_for(g_kTimeout) == std::future_status::ready);
        DescriptorRead descriptor(publication->native);
        CHECK(descriptor.waitFor(std::chrono::milliseconds(20)) == std::future_status::timeout);

        gate->open();
        REQUIRE(publication->ready.wait_for(g_kTimeout) == std::future_status::ready);
        CHECK_THROWS_WITH_AS(publication->ready.get(), "native producer failed", std::runtime_error);
        descriptor.checkNull();
    }

    TEST_CASE("retiring a pending native placeholder does not wait for its producer")
    {
        details::AsyncPresentation worker;
        auto gate = std::make_shared<ProducerGate>();
        auto submitted = std::async(std::launch::async,
                                    [&]
                                    {
                                        return worker.enqueue("/Product", "/Color",
                                                              makeNativeSource(
                                                                  [gate]
                                                                  {
                                                                      gate->wait();
                                                                      throw std::runtime_error("retired source failed");
                                                                  }),
                                                              true);
                                    });
        OpenGateOnExit cleanup(gate);
        REQUIRE(submitted.wait_for(g_kTimeout) == std::future_status::ready);
        auto publication = submitted.get();
        REQUIRE(publication.has_value());
        REQUIRE(publication->native);
        REQUIRE(gate->entered().wait_for(g_kTimeout) == std::future_status::ready);
        auto retired = std::async(std::launch::async, [image = publication->native] { image->retire(); });
        OpenGateOnExit retireCleanup(gate);
        REQUIRE(retired.wait_for(g_kTimeout) == std::future_status::ready);
        CHECK_NOTHROW(retired.get());
        DescriptorRead descriptor(publication->native);
        CHECK(descriptor.waitFor(std::chrono::milliseconds(20)) == std::future_status::timeout);

        gate->open();
        REQUIRE(publication->ready.wait_for(g_kTimeout) == std::future_status::ready);
        CHECK_THROWS_WITH_AS(publication->ready.get(), "retired source failed", std::runtime_error);
        descriptor.checkNull();
        CHECK_NOTHROW(publication->native->retire());
    }

    TEST_CASE("removed native requests complete independently of a recreated product")
    {
        auto worker = std::make_unique<details::AsyncPresentation>();
        auto gate = std::make_shared<ProducerGate>();
        auto submitted = std::async(
            std::launch::async,
            [&] { return worker->enqueue("/Product", "/Color", makeNativeSource([gate] { gate->wait(); }), true); });
        OpenGateOnExit cleanup(gate);
        REQUIRE(submitted.wait_for(g_kTimeout) == std::future_status::ready);
        auto old = submitted.get();
        REQUIRE(old.has_value());
        REQUIRE(old->native);
        REQUIRE(gate->entered().wait_for(g_kTimeout) == std::future_status::ready);
        worker->removeProduct("/Product");
        auto fresh = worker->enqueue(
            "/Product", "/Color", makeNativeSource([] { throw std::runtime_error("replacement source failed"); }), true);
        REQUIRE(fresh.has_value());
        REQUIRE(fresh->native);
        CHECK(old->native != fresh->native);
        DescriptorRead oldDescriptor(old->native);
        DescriptorRead freshDescriptor(fresh->native);

        // Removal changes the old request's generation before readiness, so the normal path skips its GPU copy.
        // The source has native metadata but no allocation: its stale generation must prevent a GPU copy.
        gate->open();
        checkCompleted(*old);
        REQUIRE(fresh->ready.wait_for(g_kTimeout) == std::future_status::ready);
        CHECK_THROWS_WITH_AS(fresh->ready.get(), "replacement source failed", std::runtime_error);
        oldDescriptor.checkNull();
        freshDescriptor.checkNull();
        worker.reset();
        DescriptorRead retainedAfterShutdown(old->native);
        retainedAfterShutdown.checkNull();
    }

    TEST_CASE("removing a product does not block and preserves readiness of retained sources")
    {
        details::AsyncPresentation worker;
        auto gate = std::make_shared<ProducerGate>();
        auto completed = std::make_shared<std::atomic<int>>(0);
        auto submitted = std::async(std::launch::async,
                                    [&]
                                    {
                                        auto old = worker.enqueue("/Product", "/Color",
                                                                  makeSource(
                                                                      [gate, completed]
                                                                      {
                                                                          gate->wait();
                                                                          ++*completed;
                                                                      }),
                                                                  false);
                                        gate->entered().wait_for(g_kTimeout);
                                        worker.removeProduct("/Product");
                                        auto fresh = worker.enqueue(
                                            "/Product", "/Color", makeSource([completed] { ++*completed; }), false);
                                        return std::make_pair(std::move(old), std::move(fresh));
                                    });
        OpenGateOnExit cleanup(gate);

        const auto status = submitted.wait_for(g_kTimeout);
        CHECK(status == std::future_status::ready);
        if (status != std::future_status::ready)
        {
            gate->open();
        }
        auto publications = submitted.get();
        CHECK(completed->load() == 0);
        REQUIRE(publications.first.has_value());
        REQUIRE(publications.second.has_value());
        gate->open();
        checkCompleted(*publications.first);
        checkCompleted(*publications.second);
        CHECK(completed->load() == 2);
    }

    TEST_CASE("shutdown waits for active and queued work and releases every retained mapping")
    {
        auto gate = std::make_shared<ProducerGate>();
        auto released = std::make_shared<std::atomic<int>>(0);
        std::promise<void> accepted;
        auto acceptedFuture = accepted.get_future();
        auto shutdown = std::async(
            std::launch::async,
            [&]
            {
                auto worker = std::make_unique<details::AsyncPresentation>();
                auto first = worker->enqueue(
                    "/Product", "/Color", makeSource([gate] { gate->wait(); }, [released] { ++*released; }), false);
                auto second = worker->enqueue("/Other", "/Color", makeSource({}, [released] { ++*released; }), false);
                accepted.set_value();
                worker.reset();
                return std::make_pair(std::move(first), std::move(second));
            });
        OpenGateOnExit cleanup(gate);

        CHECK(acceptedFuture.wait_for(g_kTimeout) == std::future_status::ready);
        CHECK(gate->entered().wait_for(g_kTimeout) == std::future_status::ready);
        CHECK(shutdown.wait_for(g_kNoWait) == std::future_status::timeout);
        CHECK(released->load() == 0);
        gate->open();
        REQUIRE(shutdown.wait_for(g_kTimeout) == std::future_status::ready);
        const auto publications = shutdown.get();
        REQUIRE(publications.first.has_value());
        REQUIRE(publications.second.has_value());
        checkCompleted(*publications.first);
        checkCompleted(*publications.second);
        CHECK(released->load() == 2);
    }
}
