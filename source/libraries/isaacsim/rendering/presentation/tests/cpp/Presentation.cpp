// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include <doctest/doctest.h>
#include <isaacsim/rendering/presentation/Completion.hpp>
#include <isaacsim/rendering/presentation/DeferredImage.hpp>
#include <isaacsim/rendering/presentation/DmaBufImage.hpp>

#include <atomic>
#include <chrono>
#include <functional>
#include <future>
#include <memory>
#include <stdexcept>
#include <thread>
#include <utility>
#include <vector>
#if defined(__linux__)
#    include <cerrno>
#    include <fcntl.h>
#    include <unistd.h>
#endif

namespace
{
using isaacsim::rendering::presentation::Completion;
using isaacsim::rendering::presentation::DeferredImage;
using isaacsim::rendering::presentation::DmaBufImage;

/** @brief Release blocked test callbacks before asynchronous caller futures are destroyed. */
class OpenGateOnExit
{
public:
    explicit OpenGateOnExit(std::promise<void>& gate) : m_gate(gate)
    {
    }
    ~OpenGateOnExit()
    {
        open();
    }
    void open()
    {
        if (!m_open)
        {
            m_gate.set_value();
            m_open = true;
        }
    }

private:
    std::promise<void>& m_gate;
    bool m_open = false;
};
}

TEST_SUITE("Presentation completion")
{
    TEST_CASE("Polling retains source and event resources until successful completion")
    {
        auto source = std::make_shared<int>(1);
        auto event = std::make_shared<int>(42);
        std::weak_ptr<int> sourceOwner = source;
        std::weak_ptr<int> eventOwner = event;
        bool ready = false;
        int waits = 0;
        int polls = 0;
        Completion completion(
            [event, &waits]
            {
                ++waits;
                return *event == 42;
            },
            [event, &ready, &polls]
            {
                ++polls;
                return ready && *event == 42;
            },
            std::move(source));
        event.reset();
        CHECK_FALSE(completion.isReadyInProducerContext());
        CHECK_FALSE(sourceOwner.expired());
        CHECK_FALSE(eventOwner.expired());
        ready = true;
        CHECK(completion.isReadyInProducerContext());
        CHECK(sourceOwner.expired());
        CHECK(eventOwner.expired());
        CHECK(completion.wait());
        CHECK(completion.isReadyInProducerContext());
        CHECK(waits == 0);
        CHECK(polls == 2);
    }

    TEST_CASE("Concurrent consumers resolve the wait callback once")
    {
        std::atomic<int> calls{ 0 };
        Completion completion(
            [&]
            {
                ++calls;
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
                return true;
            });
        std::vector<std::future<bool>> readers;
        for (int index = 0; index < 12; ++index)
        {
            readers.push_back(std::async(std::launch::async, [&] { return completion.wait(); }));
        }
        for (auto& reader : readers)
        {
            CHECK(reader.get());
        }
        CHECK(calls.load() == 1);
        CHECK(completion.isReadyInProducerContext());
    }

    TEST_CASE("Polling returns pending while another consumer waits for the producer")
    {
        std::promise<void> entered;
        auto enteredFuture = entered.get_future();
        std::promise<void> release;
        const auto gate = release.get_future().share();
        auto source = std::make_shared<int>(1);
        std::weak_ptr<int> retained = source;
        std::atomic<int> polls{ 0 };
        Completion completion(
            [&]
            {
                entered.set_value();
                gate.wait();
                return true;
            },
            [&]
            {
                ++polls;
                return true;
            },
            std::move(source));
        std::future<bool> waited;
        std::future<bool> polled;
        OpenGateOnExit cleanup(release);
        waited = std::async(std::launch::async, [&] { return completion.wait(); });
        CHECK(enteredFuture.wait_for(std::chrono::seconds(2)) == std::future_status::ready);
        polled = std::async(std::launch::async, [&] { return completion.isReadyInProducerContext(); });
        const auto pollStatus = polled.wait_for(std::chrono::seconds(2));
        CHECK(pollStatus == std::future_status::ready);
        if (pollStatus == std::future_status::ready)
        {
            CHECK_FALSE(polled.get());
        }
        CHECK_FALSE(retained.expired());
        CHECK(polls.load() == 0);

        cleanup.open();
        CHECK(waited.get());
        if (polled.valid())
        {
            static_cast<void>(polled.get());
        }
        CHECK(retained.expired());
        CHECK(completion.isReadyInProducerContext());
    }

    TEST_CASE("A query failure preserves resources until the completion wait")
    {
        auto source = std::make_shared<int>(1);
        std::weak_ptr<int> retained = source;
        int waits = 0;
        Completion completion(
            [&]
            {
                ++waits;
                return true;
            },
            []() -> bool { throw std::runtime_error("query failed"); }, std::move(source));
        CHECK_THROWS_WITH_AS(completion.isReadyInProducerContext(), "query failed", std::runtime_error);
        CHECK_FALSE(retained.expired());
        CHECK(completion.wait());
        CHECK(retained.expired());
        CHECK(completion.isReadyInProducerContext());
        CHECK(waits == 1);
    }

    TEST_CASE("Failed waits preserve source and callback resources after destruction")
    {
        auto source = std::make_shared<int>(1);
        auto waitEvent = std::make_shared<int>(42);
        auto pollEvent = std::make_shared<int>(43);
        std::weak_ptr<int> retained = source;
        std::weak_ptr<int> retainedWaitEvent = waitEvent;
        std::weak_ptr<int> retainedPollEvent = pollEvent;
        int calls = 0;
        bool throws = false;
        SUBCASE("False wait result")
        {
        }
        SUBCASE("Wait exception")
        {
            throws = true;
        }
        {
            Completion completion(
                [waitEvent, throws, &calls]() -> bool
                {
                    ++calls;
                    if (throws)
                    {
                        throw std::runtime_error("wait failed");
                    }
                    return *waitEvent != 42;
                },
                [pollEvent] { return *pollEvent != 43; }, std::move(source));
            waitEvent.reset();
            pollEvent.reset();
            CHECK_FALSE(completion.isReadyInProducerContext());
            CHECK_FALSE(completion.wait());
            CHECK_FALSE(retained.expired());
            CHECK_FALSE(retainedWaitEvent.expired());
            CHECK_FALSE(retainedPollEvent.expired());
            CHECK_FALSE(completion.wait());
            CHECK_FALSE(completion.isReadyInProducerContext());
            CHECK(calls == 1);
        }
        CHECK_FALSE(retained.expired());
        CHECK_FALSE(retainedWaitEvent.expired());
        CHECK_FALSE(retainedPollEvent.expired());
        CHECK(calls == 1);
    }

    TEST_CASE("Successful waits release source and callback resources before destruction")
    {
        auto source = std::make_shared<int>(1);
        auto event = std::make_shared<int>(42);
        std::weak_ptr<int> retained = source;
        std::weak_ptr<int> retainedEvent = event;
        int calls = 0;
        Completion completion(
            [event, &calls]
            {
                ++calls;
                return *event == 42;
            },
            {}, std::move(source));
        event.reset();
        CHECK(completion.wait());
        CHECK(retained.expired());
        CHECK(retainedEvent.expired());
        CHECK(completion.wait());
        CHECK(completion.isReadyInProducerContext());
        CHECK(calls == 1);
    }

    TEST_CASE("Destroying an unread completion waits before releasing its source")
    {
        auto source = std::make_shared<int>(1);
        std::weak_ptr<int> retained = source;
        bool waited = false;
        {
            Completion completion(
                [&]
                {
                    CHECK_FALSE(retained.expired());
                    waited = true;
                    return true;
                },
                {}, std::move(source));
        }
        CHECK(waited);
        CHECK(retained.expired());
    }

    TEST_CASE("Destroying an unread failed completion preserves its source and event")
    {
        auto source = std::make_shared<int>(1);
        auto event = std::make_shared<int>(42);
        std::weak_ptr<int> retained = source;
        std::weak_ptr<int> retainedEvent = event;
        int calls = 0;
        {
            Completion completion(
                [event, &calls]
                {
                    ++calls;
                    return *event != 42;
                },
                {}, std::move(source));
            event.reset();
        }
        CHECK(calls == 1);
        CHECK_FALSE(retained.expired());
        CHECK_FALSE(retainedEvent.expired());
    }

    TEST_CASE("A missing wait callback is rejected")
    {
        CHECK_THROWS_AS(Completion(std::function<bool()>{}), std::invalid_argument);
    }
}

TEST_SUITE("Native image lifecycle")
{
    TEST_CASE("Rendering waits once for producer completion")
    {
        DmaBufImage texture;
        int calls = 0;
        texture.setCompletion(std::make_shared<Completion>(
            [&]
            {
                ++calls;
                return true;
            }));
        CHECK_NOTHROW(texture.waitForRendering());
        CHECK_NOTHROW(texture.waitForRendering());
        CHECK_FALSE(texture.describe().is_null());
        CHECK(calls == 1);
        CHECK(texture.reusable.load());
    }

    TEST_CASE("Failed GPU completion cannot publish or recycle a texture")
    {
        DmaBufImage texture;
        int calls = 0;
        texture.setCompletion(std::make_shared<Completion>(
            [&]
            {
                ++calls;
                return false;
            }));
        CHECK_THROWS_WITH_AS(texture.waitForRendering(), "GPU rendering did not complete", std::runtime_error);
        CHECK_THROWS_WITH_AS(texture.waitForRendering(), "GPU rendering did not complete", std::runtime_error);
        CHECK(texture.describe().is_null());
        CHECK_FALSE(texture.reusable.load());
        CHECK(calls == 1);
    }

    TEST_CASE("New completion replaces the completed producer when a sole-owned image is reused")
    {
        DmaBufImage texture;
        int calls = 0;
        for (int index = 1; index <= 3; ++index)
        {
            texture.setCompletion(std::make_shared<Completion>(
                [&]
                {
                    ++calls;
                    return true;
                }));
            CHECK_FALSE(texture.isReadyInProducerContext());
            CHECK(texture.waitUntilReady());
            CHECK(texture.isReadyInProducerContext());
            CHECK(calls == index);
        }
        texture.retire();
        CHECK_FALSE(texture.reusable.load());
        CHECK_FALSE(texture.describe().is_null());
    }

#if defined(__linux__)
    TEST_CASE("The image owns its descriptor until producer completion and image destruction")
    {
        int descriptors[2]{};
        REQUIRE(::pipe(descriptors) == 0);
        ::close(descriptors[1]);
        bool waited = false;
        {
            DmaBufImage texture;
            texture.descriptor = descriptors[0];
            texture.width = 13;
            texture.height = 7;
            texture.stride = 64;
            texture.offset = 16;
            texture.size = 512;
            texture.modifier = 0x123456789abcdef0;
            texture.setCompletion(std::make_shared<Completion>(
                [&]
                {
                    CHECK(::fcntl(descriptors[0], F_GETFD) >= 0);
                    waited = true;
                    return true;
                }));
            const auto description = texture.describe();
            CHECK(description["codedSize"]["width"] == 13);
            CHECK(description["codedSize"]["height"] == 7);
            CHECK(description["pixelFormat"] == "rgba");
            const auto& pixmap = description["handle"]["nativePixmap"];
            CHECK(pixmap["modifier"] == "1311768467463790320");
            CHECK(pixmap["planes"][0]["fd"] == descriptors[0]);
            CHECK(pixmap["planes"][0]["stride"] == 64);
            CHECK(pixmap["planes"][0]["offset"] == 16);
            CHECK(pixmap["planes"][0]["size"] == 512);
            CHECK(::fcntl(descriptors[0], F_GETFD) >= 0);
        }
        CHECK(waited);
        CHECK(::fcntl(descriptors[0], F_GETFD) == -1);
        CHECK(errno == EBADF);
    }
#endif

    TEST_CASE("Deferred readers wait for resolution and receive the resolved image")
    {
        auto deferred = std::make_shared<DeferredImage>();
        auto image = std::make_shared<DmaBufImage>();
        image->width = 19;
        auto read = std::async(std::launch::async, [deferred] { return deferred->describe(); });
        CHECK(read.wait_for(std::chrono::milliseconds(20)) == std::future_status::timeout);
        deferred->complete(image);
        CHECK(read.get()["codedSize"]["width"] == 19);
        deferred->retire();
        CHECK_FALSE(image->reusable.load());
    }

    TEST_CASE("Deferred failure wakes readers with a null image")
    {
        auto deferred = std::make_shared<DeferredImage>();
        auto read = std::async(std::launch::async, [deferred] { return deferred->describe(); });
        CHECK(read.wait_for(std::chrono::milliseconds(20)) == std::future_status::timeout);
        deferred->complete({});
        CHECK(read.get().is_null());
        CHECK_NOTHROW(deferred->retire());
    }

    TEST_CASE("Retirement is preserved when completion and consumer departure race")
    {
        for (int index = 0; index < 32; ++index)
        {
            auto deferred = std::make_shared<DeferredImage>();
            auto image = std::make_shared<DmaBufImage>();
            auto retired = std::async(std::launch::async, [deferred] { deferred->retire(); });
            deferred->complete(image);
            retired.get();
            CHECK_FALSE(image->reusable.load());
            CHECK_FALSE(deferred->describe().is_null());
        }
    }
}
