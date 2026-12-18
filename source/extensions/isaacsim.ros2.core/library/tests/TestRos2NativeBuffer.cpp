// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "TestBase.hpp"

#include <cstring>
#include <cuda_runtime.h>

using namespace isaacsim::ros2::core;

namespace
{
bool usesRosidlBufferSequenceAbi()
{
    // Lyrical extends uint8 sequences with rosidl buffer ownership fields.
    const char* rosDistro = std::getenv("ROS_DISTRO");
    return rosDistro && std::string(rosDistro) == "lyrical";
}

bool supportsNativeBufferTests()
{
#if defined(_WIN32)
    return false;
#else
    const char* rosDistro = std::getenv("ROS_DISTRO");
    const char* rmw = std::getenv("RMW_IMPLEMENTATION");
    return rosDistro && std::string(rosDistro) == "lyrical" && (!rmw || std::string(rmw) == "rmw_fastrtps_cpp");
#endif
}
}

TEST_SUITE("isaacsim.ros2.core.native_buffer_tests")
{
    TEST_CASE("CPU image allocation supports empty and resized payloads")
    {
        ROS2_TEST_SETUP();
        auto message = testBase.getFactory()->createImageMessage();
        REQUIRE(message);
        for (uint32_t width : { 0u, 8u, 2u, 16u })
        {
            message->generateBuffer(1, width, "rgb8");
            CHECK(message->getTotalBytes() == width * 3);
            CHECK(message->getNativeBuffer() == nullptr);
            if (width)
            {
                REQUIRE(message->getBufferPtr());
                std::memset(message->getBufferPtr(), 42, message->getTotalBytes());
            }
        }
    }

    TEST_CASE("CPU Image and PointCloud2 reach CPU subscribers" * doctest::skip(!usesRosidlBufferSequenceAbi()))
    {
        Ros2TestBase testBase;
        REQUIRE(testBase.getFactory());
        REQUIRE(testBase.setupContextAndNode("cpu_buffer_roundtrip"));
        auto factory = testBase.getFactory();
        auto qos = Ros2TestBase::createDefaultQoS();
        std::shared_ptr<Ros2Message> outgoing;
        void* writableData = nullptr;
        size_t payloadSize = 0;
        std::string type;
        SUBCASE("Image")
        {
            auto message = factory->createImageMessage();
            message->setBufferAllocationDevice(-1);
            message->writeHeader(1.25, "buffer_frame");
            message->generateBuffer(2, 4, "rgb8");
            REQUIRE(message->getNativeBuffer() == nullptr);
            outgoing = message;
            writableData = message->getBufferPtr();
            payloadSize = message->getTotalBytes();
            type = "Image";
        }
        SUBCASE("PointCloud2")
        {
            auto message = factory->createPointCloudMessage();
            message->setBufferAllocationDevice(-1);
            message->generateBuffer(1.25, "buffer_frame", 24, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr,
                                    nullptr, nullptr, nullptr, nullptr, nullptr, nullptr);
            REQUIRE(message->getNativeBuffer() == nullptr);
            outgoing = message;
            writableData = message->getBufferPtr();
            payloadSize = message->getTotalBytes();
            type = "PointCloud2";
        }
        REQUIRE(outgoing);
        REQUIRE(writableData);
        REQUIRE(payloadSize == 24);

        std::vector<uint8_t> expected(payloadSize);
        for (size_t index = 0; index < expected.size(); ++index)
        {
            expected[index] = static_cast<uint8_t>(index * 7);
        }
        std::memcpy(writableData, expected.data(), expected.size());

        const std::string topic = "/cpu_buffer_" + type;
        auto publisher =
            factory->createPublisher(testBase.getNode().get(), topic.c_str(), outgoing->getTypeSupportHandle(), qos);
        REQUIRE(publisher);
        REQUIRE(publisher->isValid());
        auto cpuMessage =
            std::static_pointer_cast<Ros2DynamicMessage>(factory->createDynamicMessage("sensor_msgs", "msg", type));
        REQUIRE(cpuMessage);
        REQUIRE(cpuMessage->isValid());
        auto cpuSubscriber =
            factory->createSubscriber(testBase.getNode().get(), topic.c_str(), cpuMessage->getTypeSupportHandle(), qos);
        REQUIRE(cpuSubscriber);
        REQUIRE(cpuSubscriber->isValid());

        bool receivedCpu = false;
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
        while (!receivedCpu && std::chrono::steady_clock::now() < deadline)
        {
            publisher->publish(outgoing->getPtr());
            receivedCpu = cpuSubscriber->spin(cpuMessage->getPtr());
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        REQUIRE(receivedCpu);
        CHECK(cpuMessage->readData()["data"].get<std::vector<uint8_t>>() == expected);
        CHECK(cpuMessage->readData()["header"]["frame_id"] == "buffer_frame");
    }

    TEST_CASE("native Image and PointCloud2 reach CPU subscribers" * doctest::skip(!supportsNativeBufferTests()))
    {
        Ros2TestBase testBase;
        REQUIRE(testBase.getFactory());
        REQUIRE(testBase.setupContextAndNode("native_buffer_roundtrip"));
        auto factory = testBase.getFactory();
        auto qos = Ros2TestBase::createDefaultQoS();
        std::shared_ptr<Ros2Message> outgoing;
        std::string type;
        SUBCASE("Image")
        {
            auto message = factory->createImageMessage();
            message->setBufferAllocationDevice(0);
            message->writeHeader(1.25, "buffer_frame");
            message->generateBuffer(2, 4, "rgb8");
            outgoing = message;
            type = "Image";
        }
        SUBCASE("PointCloud2")
        {
            auto message = factory->createPointCloudMessage();
            message->setBufferAllocationDevice(0);
            message->generateBuffer(1.25, "buffer_frame", 24, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr,
                                    nullptr, nullptr, nullptr, nullptr, nullptr, nullptr);
            outgoing = message;
            type = "PointCloud2";
        }
        REQUIRE(outgoing);
        auto payload = outgoing->getNativeBuffer();
        REQUIRE(payload);
        REQUIRE(payload->getDeviceIndex() == 0);
        REQUIRE(payload->getSize() == 24);
        std::vector<uint8_t> expected(payload->getSize());
        for (size_t index = 0; index < expected.size(); ++index)
        {
            expected[index] = static_cast<uint8_t>(index * 7);
        }
        REQUIRE(cudaSetDevice(0) == cudaSuccess);
        {
            auto access = payload->acquireWrite();
            REQUIRE(access);
            REQUIRE(cudaMemcpy(access->getWritableData(), expected.data(), expected.size(), cudaMemcpyHostToDevice) ==
                    cudaSuccess);
        }
        const std::string topic = "/native_buffer_" + type;
        auto publisher =
            factory->createPublisher(testBase.getNode().get(), topic.c_str(), outgoing->getTypeSupportHandle(), qos);
        auto cpuMessage =
            std::static_pointer_cast<Ros2DynamicMessage>(factory->createDynamicMessage("sensor_msgs", "msg", type));
        REQUIRE(cpuMessage);
        REQUIRE(cpuMessage->isValid());
        auto cpuSubscriber =
            factory->createSubscriber(testBase.getNode().get(), topic.c_str(), cpuMessage->getTypeSupportHandle(), qos);
        REQUIRE(publisher);
        REQUIRE(cpuSubscriber);
        REQUIRE(cpuSubscriber->isValid());
        bool receivedCpu = false;
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
        while (!receivedCpu && std::chrono::steady_clock::now() < deadline)
        {
            publisher->publish(outgoing->getPtr());
            receivedCpu = cpuSubscriber->spin(cpuMessage->getPtr());
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        REQUIRE(receivedCpu);
        CHECK(cpuMessage->readData()["data"].get<std::vector<uint8_t>>() == expected);
        CHECK(cpuMessage->readData()["header"]["frame_id"] == "buffer_frame");
    }
}
