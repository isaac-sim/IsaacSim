// SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

/*
Test is implemented using the doctest C++ testing framework:
  https://github.com/doctest/doctest/blob/master/doc/markdown/readme.md
*/

#include "../backend/Ros2UnicodeUtils.hpp"
#include "TestBase.hpp"

#include <carb/BindingsUtils.h>

#include <doctest/doctest.h>

#include <memory>
#include <string>
#include <vector>

// CARB_BINDINGS moved to first test file

TEST_SUITE("isaacsim.ros2.core.dynamic_message_tests")
{
    TEST_CASE("Ros2DynamicMessage: creation of standard messages")
    {
        ROS2_TEST_SETUP();

        SUBCASE("std_msgs/String")
        {
            auto msg = testBase.getFactory()->createDynamicMessage("std_msgs", "msg", "String");
            if (msg)
            {
                bool status = std::static_pointer_cast<isaacsim::ros2::core::Ros2DynamicMessage>(msg)->isValid();
                CHECK(status);
                CHECK(msg->getPtr() != nullptr);
                CHECK(msg->getTypeSupportHandle() != nullptr);
                MESSAGE("Successfully created std_msgs/String");
            }
            else
            {
                MESSAGE("Could not create std_msgs/String (this is expected if message definitions are not available)");
            }
        }

        SUBCASE("std_msgs/Bool")
        {
            auto msg = testBase.getFactory()->createDynamicMessage("std_msgs", "msg", "Bool");
            if (msg)
            {
                bool status = std::static_pointer_cast<isaacsim::ros2::core::Ros2DynamicMessage>(msg)->isValid();
                CHECK(status);
                CHECK(msg->getPtr() != nullptr);
                CHECK(msg->getTypeSupportHandle() != nullptr);
                MESSAGE("Successfully created std_msgs/Bool");
            }
            else
            {
                MESSAGE("Could not create std_msgs/Bool");
            }
        }

        SUBCASE("std_msgs/Float32")
        {
            auto msg = testBase.getFactory()->createDynamicMessage("std_msgs", "msg", "Float32");
            if (msg)
            {
                bool status = std::static_pointer_cast<isaacsim::ros2::core::Ros2DynamicMessage>(msg)->isValid();
                CHECK(status);
                CHECK(msg->getPtr() != nullptr);
                CHECK(msg->getTypeSupportHandle() != nullptr);
                MESSAGE("Successfully created std_msgs/Float32");
            }
            else
            {
                MESSAGE("Could not create std_msgs/Float32");
            }
        }

        SUBCASE("geometry_msgs/Point")
        {
            auto msg = testBase.getFactory()->createDynamicMessage("geometry_msgs", "msg", "Point");
            if (msg)
            {
                bool status = std::static_pointer_cast<isaacsim::ros2::core::Ros2DynamicMessage>(msg)->isValid();
                CHECK(status);
                CHECK(msg->getPtr() != nullptr);
                CHECK(msg->getTypeSupportHandle() != nullptr);
                MESSAGE("Successfully created geometry_msgs/Point");
            }
            else
            {
                MESSAGE("Could not create geometry_msgs/Point");
            }
        }
    }

    TEST_CASE("Ros2DynamicMessage: invalid message creation")
    {
        ROS2_TEST_SETUP();

        SUBCASE("Non-existent package")
        {
            auto msg = testBase.getFactory()->createDynamicMessage("non_existent_pkg", "msg", "FakeMessage");
            if (msg)
            {
                bool status = std::static_pointer_cast<isaacsim::ros2::core::Ros2DynamicMessage>(msg)->isValid();
                CHECK(!status); // Should be invalid
                MESSAGE("Created message but it's correctly invalid for non-existent package");
            }
            else
            {
                MESSAGE("Correctly failed to create message from non-existent package");
                CHECK(true);
            }
        }

        SUBCASE("Non-existent message type")
        {
            auto msg = testBase.getFactory()->createDynamicMessage("std_msgs", "msg", "NonExistentType");
            if (msg)
            {
                bool status = std::static_pointer_cast<isaacsim::ros2::core::Ros2DynamicMessage>(msg)->isValid();
                CHECK(!status); // Should be invalid
                MESSAGE("Created message but it's correctly invalid for non-existent message type");
            }
            else
            {
                MESSAGE("Correctly failed to create non-existent message type");
                CHECK(true);
            }
        }

        SUBCASE("Wrong subfolder")
        {
            auto msg = testBase.getFactory()->createDynamicMessage("std_msgs", "srv", "String");
            if (msg)
            {
                bool status = std::static_pointer_cast<isaacsim::ros2::core::Ros2DynamicMessage>(msg)->isValid();
                CHECK(!status); // Should be invalid
                MESSAGE("Created message but it's correctly invalid for wrong subfolder");
            }
            else
            {
                MESSAGE("Correctly failed to create message with wrong subfolder");
                CHECK(true);
            }
        }
    }

    TEST_CASE("Ros2DynamicMessage: message fields")
    {
        ROS2_TEST_SETUP();

        auto msg = testBase.getFactory()->createDynamicMessage("std_msgs", "msg", "Header");
        if (msg)
        {
            auto dynamicMsg = std::static_pointer_cast<isaacsim::ros2::core::Ros2DynamicMessage>(msg);
            bool status = dynamicMsg->isValid();
            CHECK(status);

            if (dynamicMsg && status)
            {
                // Get message fields
                auto fields = dynamicMsg->getMessageFields();
                CHECK(!fields.empty());

                MESSAGE("std_msgs/Header has " << fields.size() << " fields");
                for (const auto& field : fields)
                {
                    MESSAGE("Field: " << field.name << " (type: " << field.ognType << ", array: " << field.isArray
                                      << ")");
                }

                // Generate summary
                std::string summary = dynamicMsg->generateSummary(false);
                CHECK(!summary.empty());
                MESSAGE("Message summary length: " << summary.length());
            }
        }
        else
        {
            MESSAGE("Could not create std_msgs/Header");
        }
    }

    TEST_CASE("Ros2DynamicMessage: service messages")
    {
        ROS2_TEST_SETUP();

        SUBCASE("std_srvs/Empty service")
        {
            auto msg = testBase.getFactory()->createDynamicMessage(
                "std_srvs", "srv", "Empty", isaacsim::ros2::core::BackendMessageType::eRequest);
            if (msg)
            {
                bool status = std::static_pointer_cast<isaacsim::ros2::core::Ros2DynamicMessage>(msg)->isValid();
                CHECK(status);
                CHECK(msg->getPtr() != nullptr);
                CHECK(msg->getTypeSupportHandle() != nullptr);
                MESSAGE("Successfully created std_srvs/Empty service");
            }
            else
            {
                MESSAGE("Could not create std_srvs/Empty service");
            }
        }

        SUBCASE("std_srvs/SetBool service")
        {
            auto msg = testBase.getFactory()->createDynamicMessage(
                "std_srvs", "srv", "SetBool", isaacsim::ros2::core::BackendMessageType::eRequest);
            if (msg)
            {
                bool status = std::static_pointer_cast<isaacsim::ros2::core::Ros2DynamicMessage>(msg)->isValid();
                CHECK(status);
                CHECK(msg->getPtr() != nullptr);
                CHECK(msg->getTypeSupportHandle() != nullptr);
                MESSAGE("Successfully created std_srvs/SetBool service");
            }
            else
            {
                MESSAGE("Could not create std_srvs/SetBool service");
            }
        }
    }

    TEST_CASE("Ros2DynamicMessage: message specs")
    {
        ROS2_TEST_SETUP();

        auto msg = testBase.getFactory()->createDynamicMessage("std_msgs", "msg", "String");
        if (msg)
        {
            bool status = std::static_pointer_cast<isaacsim::ros2::core::Ros2DynamicMessage>(msg)->isValid();
            CHECK(status);
            // Get message spec
            // Dynamic messages don't have getMessageSpec method
            // Check type support instead
            CHECK(msg->getTypeSupportHandle() != nullptr);

            // Dynamic messages may have different methods for introspection
        }
        else
        {
            MESSAGE("Could not create std_msgs/String");
        }
    }

    TEST_CASE("Ros2DynamicMessage: complex nested messages")
    {
        ROS2_TEST_SETUP();

        // Try to create a complex message with nested types
        auto msg = testBase.getFactory()->createDynamicMessage("sensor_msgs", "msg", "PointCloud2");
        if (msg)
        {
            auto dynamicMsg = std::static_pointer_cast<isaacsim::ros2::core::Ros2DynamicMessage>(msg);
            bool status = dynamicMsg->isValid();
            CHECK(status);

            if (dynamicMsg && status)
            {
                auto fields = dynamicMsg->getMessageFields();
                CHECK(!fields.empty());

                MESSAGE("sensor_msgs/PointCloud2 has " << fields.size() << " fields");

                // Check for nested fields (header, etc.)
                bool hasHeader = false;
                for (const auto& field : fields)
                {
                    if (field.name.find("header") != std::string::npos)
                    {
                        hasHeader = true;
                        break;
                    }
                }
                CHECK(hasHeader);
            }
        }
        else
        {
            MESSAGE("Could not create sensor_msgs/PointCloud2");
        }
    }

    TEST_CASE("Ros2DynamicMessage: use with publisher")
    {
        ROS2_TEST_SETUP();

        // Create context and node
        auto ctx = testBase.getFactory()->createContextHandle();
        CHECK(ctx != nullptr);

        int argc = 0;
        char** argv = nullptr;
        ctx->init(argc, argv);
        CHECK(ctx->isValid());

        auto node = testBase.getFactory()->createNodeHandle("dynamic_pub_node", "test", ctx.get());
        CHECK(node != nullptr);

        // Create dynamic message
        auto msg = testBase.getFactory()->createDynamicMessage("std_msgs", "msg", "String");
        if (msg)
        {
            bool status = std::static_pointer_cast<isaacsim::ros2::core::Ros2DynamicMessage>(msg)->isValid();
            CHECK(status);

            // Create publisher
            isaacsim::ros2::core::Ros2QoSProfile qos;
            auto pub =
                testBase.getFactory()->createPublisher(node.get(), "/dynamic_string", msg->getTypeSupportHandle(), qos);
            if (pub && pub->isValid())
            {
                // Note: Actually writing data to dynamic messages would require
                // the JSON or vector interface which needs more setup
                MESSAGE("Successfully created publisher for dynamic message");

                // Publish the message (even if empty)
                pub->publish(msg->getPtr());
            }
        }
        else
        {
            MESSAGE("Could not create dynamic message for publishing");
        }

        CHECK(ctx->shutdown("test-dynamic-publisher"));
    }

    TEST_CASE("Ros2UnicodeUtils: UTF-8 to UTF-16 conversion")
    {
        using isaacsim::ros2::core::details::convertUtf8ToUtf16;

        CHECK(convertUtf8ToUtf16("") == u"");
        CHECK(convertUtf8ToUtf16("Hell\xC3\xB6 \xE3\x83\x8F \xF0\x9F\x98\x80") == u"Hell\u00F6 \u30CF \U0001F600");

        // Each maximal ill-formed subsequence becomes one U+FFFD, matching Python's decode("utf-8", "replace").
        CHECK(convertUtf8ToUtf16("ab\xE2\x82") == u"ab\uFFFD");
        CHECK(convertUtf8ToUtf16("x\xF0\x9F\x98") == u"x\uFFFD");
        CHECK(convertUtf8ToUtf16("\xE2\x28\xA1") == u"\uFFFD(\uFFFD");
        CHECK(convertUtf8ToUtf16("\x80") == u"\uFFFD");
        CHECK(convertUtf8ToUtf16("\xFF") == u"\uFFFD");
        CHECK(convertUtf8ToUtf16("\xC0\xAF") == u"\uFFFD\uFFFD");
        CHECK(convertUtf8ToUtf16("\xE0\x80\x80") == u"\uFFFD\uFFFD\uFFFD");
        CHECK(convertUtf8ToUtf16("\xED\xA0\x80") == u"\uFFFD\uFFFD\uFFFD");
        CHECK(convertUtf8ToUtf16("\xF4\x90\x80\x80") == u"\uFFFD\uFFFD\uFFFD\uFFFD");
    }

    TEST_CASE("Ros2UnicodeUtils: UTF-16 to UTF-8 conversion")
    {
        using isaacsim::ros2::core::details::convertUtf16ToUtf8;

        const std::string replacement = "\xEF\xBF\xBD";
        auto convert = [](std::u16string utf16)
        { return convertUtf16ToUtf8(reinterpret_cast<const uint_least16_t*>(utf16.data()), utf16.size()); };

        CHECK(convertUtf16ToUtf8(nullptr, 0).empty());
        CHECK(convert(u"Hell\u00F6 \u30CF \U0001F600") == "Hell\xC3\xB6 \xE3\x83\x8F \xF0\x9F\x98\x80");

        // Each unpaired surrogate becomes one U+FFFD, matching Python's decode("utf-16-le", "replace").
        CHECK(convert(std::u16string{ u'A', char16_t(0xD800) }) == "A" + replacement);
        CHECK(convert(std::u16string{ char16_t(0xDC00), u'B' }) == replacement + "B");
        CHECK(convert(std::u16string{ char16_t(0xD83D), u'A' }) == replacement + "A");
        CHECK(convert(std::u16string{ char16_t(0xDC00), char16_t(0xD800) }) == replacement + replacement);
    }

    TEST_CASE("Ros2DynamicMessage: wstring fields")
    {
        ROS2_TEST_SETUP();

        const std::string unicodeText = "Hellö ハロー \xF0\x9F\x98\x80";

        SUBCASE("example_interfaces/WString vector write and publish")
        {
            auto msg = std::static_pointer_cast<isaacsim::ros2::core::Ros2DynamicMessage>(
                testBase.getFactory()->createDynamicMessage("example_interfaces", "msg", "WString"));
            REQUIRE(msg);
            REQUIRE(msg->isValid());

            const auto& fields = msg->getMessageFields();
            REQUIRE(fields.size() == 1);
            CHECK(fields[0].name == "data");
            CHECK(fields[0].ognType == "token");

            std::vector<std::shared_ptr<void>> data = { std::make_shared<std::string>(unicodeText) };
            msg->writeData(data, true);
            msg->writeData(data, true);
            const auto& result = msg->readData(true);
            REQUIRE(result.size() == 1);
            CHECK(*std::static_pointer_cast<std::string>(result[0]) == unicodeText);

            *std::static_pointer_cast<std::string>(data[0]) = "ab\xE2\x82";
            msg->writeData(data, true);
            CHECK(*std::static_pointer_cast<std::string>(msg->readData(true)[0]) == "ab\xEF\xBF\xBD");

            REQUIRE(testBase.setupContextAndNode("wstring_pub_node"));
            auto pub = testBase.getFactory()->createPublisher(
                testBase.getNode().get(), "/wstring_test", msg->getTypeSupportHandle(), Ros2TestBase::createDefaultQoS());
            REQUIRE(pub);
            REQUIRE(pub->isValid());
            pub->publish(msg->getPtr());
        }

        SUBCASE("test_msgs/WStrings JSON round trip")
        {
            auto msg = std::static_pointer_cast<isaacsim::ros2::core::Ros2DynamicMessage>(
                testBase.getFactory()->createDynamicMessage("test_msgs", "msg", "WStrings"));
            if (!msg || !msg->isValid())
            {
                MESSAGE("test_msgs is not available in this ROS 2 distribution, skipping");
                return;
            }

            const auto& defaults = msg->readData();
            CHECK(defaults["wstring_value_default1"].get<std::string>() == "Hello world!");
            CHECK(defaults["wstring_value_default2"].get<std::string>() == "Hellö wörld!");
            CHECK(defaults["wstring_value_default3"].get<std::string>() == "ハローワールド");

            const std::vector<std::string> unboundedValues = { unicodeText, "", "ハ" };
            nlohmann::json input = nlohmann::json::object();
            input["wstring_value"] = unicodeText;
            input["array_of_wstrings"] = std::vector<std::string>{ "a", "ö" };
            input["bounded_sequence_of_wstrings"] = std::vector<std::string>{ "1", "2", "3", "4" };
            input["unbounded_sequence_of_wstrings"] = unboundedValues;
            msg->writeData(input);
            msg->writeData(input);

            const std::vector<std::string> expectedFixedArray = { "a", "ö", "" };
            const std::vector<std::string> expectedBoundedSequence = { "1", "2", "3" };
            const auto& output = msg->readData();
            CHECK(output["wstring_value"].get<std::string>() == unicodeText);
            CHECK(output["array_of_wstrings"].get<std::vector<std::string>>() == expectedFixedArray);
            CHECK(output["bounded_sequence_of_wstrings"].get<std::vector<std::string>>() == expectedBoundedSequence);
            CHECK(output["unbounded_sequence_of_wstrings"].get<std::vector<std::string>>() == unboundedValues);
        }

        SUBCASE("test_msgs/WStrings vector round trip")
        {
            auto msg = std::static_pointer_cast<isaacsim::ros2::core::Ros2DynamicMessage>(
                testBase.getFactory()->createDynamicMessage("test_msgs", "msg", "WStrings"));
            if (!msg || !msg->isValid())
            {
                MESSAGE("test_msgs is not available in this ROS 2 distribution, skipping");
                return;
            }

            std::vector<std::shared_ptr<void>> data;
            for (const auto& field : msg->getMessageFields())
            {
                REQUIRE(field.ognType == (field.isArray ? "token[]" : "token"));
                if (field.isArray)
                {
                    data.push_back(
                        std::make_shared<std::vector<std::string>>(std::vector<std::string>{ field.name, unicodeText }));
                }
                else
                {
                    data.push_back(std::make_shared<std::string>(field.name + unicodeText));
                }
            }
            msg->writeData(data, true);

            const auto& result = msg->readData(true);
            const auto& fields = msg->getMessageFields();
            REQUIRE(result.size() == fields.size());
            for (size_t i = 0; i < fields.size(); ++i)
            {
                if (!fields[i].isArray)
                {
                    CHECK(*std::static_pointer_cast<std::string>(result[i]) == fields[i].name + unicodeText);
                    continue;
                }
                // The fixed-size array has three elements; unset trailing elements are written as empty strings.
                std::vector<std::string> expected = { fields[i].name, unicodeText };
                if (fields[i].name == "array_of_wstrings")
                {
                    expected.emplace_back();
                }
                CHECK(*std::static_pointer_cast<std::vector<std::string>>(result[i]) == expected);
            }
        }
    }
}
