// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include <doctest/doctest.h>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/frames/Frame.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <nlohmann/json_fwd.hpp>

#include <cstdint>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

TEST_CASE("frame values preserve publication identity, pixels and output errors")
{
    namespace array = isaacsim::common::array;
    namespace frames = isaacsim::common::frames;
    namespace interfaces = isaacsim::common::interfaces;
    const auto pixels = array::Array(std::vector<uint8_t>{ 1, 2, 3, 4 }).reshape({ 1, 1, 4 });
    const auto values = frames::frameValues(pixels, 7, 11, 12, -3, "bad");
    const auto& columns = std::get<interfaces::Values::ArrayList>(values.getStorage());
    REQUIRE(columns.size() == 4);
    CHECK(columns[0].shape().shape() == std::vector<int64_t>{ 1, 4 });
    CHECK(columns[0].reshape({ 4 }).get<std::vector<uint64_t>>() == std::vector<uint64_t>{ 7, 11, 12, uint64_t(-3) });
    CHECK(columns[1].shape().shape() == std::vector<int64_t>{ 1, 1, 1, 4 });
    CHECK(columns[1].reshape({ 4 }).get<std::vector<uint8_t>>() == std::vector<uint8_t>{ 1, 2, 3, 4 });
    CHECK(columns[2].reshape({ 3 }).get<std::vector<uint8_t>>() == std::vector<uint8_t>{ 'b', 'a', 'd' });
}

TEST_CASE("metadata decoder rejects malformed shape and dtype")
{
    namespace array = isaacsim::common::array;
    using isaacsim::common::frames::decodeFrameMetadata;
    CHECK_THROWS_AS(decodeFrameMetadata(array::Array(std::vector<uint64_t>{ 1, 2, 3 })), std::invalid_argument);
    CHECK_THROWS_AS(
        decodeFrameMetadata(array::Array(std::vector<int64_t>{ 1, 2, 3, 4 }).reshape({ 1, 4 })), std::invalid_argument);
    const auto decoded =
        decodeFrameMetadata(array::Array(std::vector<uint64_t>{ 7, 11, 12, uint64_t(-3) }).reshape({ 1, 4 }));
    CHECK(decoded.generation == 7);
    CHECK(decoded.inputOrdinal == 11);
    CHECK(decoded.outputOrdinal == 12);
    CHECK(decoded.time == -3);
}

TEST_CASE("pixel decoder returns retained pixels and raises producer errors")
{
    namespace array = isaacsim::common::array;
    namespace frames = isaacsim::common::frames;
    namespace interfaces = isaacsim::common::interfaces;
    const auto pixels = array::Array(std::vector<uint8_t>{ 1, 2, 3, 4 }).reshape({ 1, 1, 4 });
    const auto decoded = frames::decodeFramePixels(frames::frameValues(pixels, 7, 11, 12, 0));
    CHECK(decoded.shape().shape() == std::vector<int64_t>{ 1, 1, 4 });
    CHECK(decoded.reshape({ 4 }).get<std::vector<uint8_t>>() == std::vector<uint8_t>{ 1, 2, 3, 4 });

    const auto empty = array::empty(array::Shape{ 0 }, array::Dtype::UInt8());
    try
    {
        frames::decodeFramePixels(frames::frameValues(empty, 7, 11, 12, 0, "render failed"));
        FAIL("A producer error must throw");
    }
    catch (const interfaces::StatusError& error)
    {
        CHECK(error.getStatus().code == interfaces::StatusCode::eInternalError);
        CHECK(error.getStatus().message == "render failed");
    }

    CHECK_THROWS_AS(frames::decodeFramePixels(interfaces::Values(pixels)), std::invalid_argument);
    CHECK_THROWS_AS(frames::decodeFramePixels(interfaces::Values::ArrayList{ pixels, pixels }), std::invalid_argument);
    auto malformed = std::get<interfaces::Values::ArrayList>(frames::frameValues(pixels, 7, 11, 12, 0).getStorage());
    malformed[2] = array::Array(std::vector<int32_t>{ 1 }).reshape({ 1, 1 });
    CHECK_THROWS_AS(frames::decodeFramePixels(malformed), std::invalid_argument);
}

TEST_CASE("partial frame publication cancels only values written by that attempt")
{
    namespace frames = isaacsim::common::frames;
    namespace interfaces = isaacsim::common::interfaces;
    namespace array = isaacsim::common::array;
    struct Writer
    {
        int failAt = 0;
        int writes = 0;
        bool mutationStarted = false;
        std::vector<std::string> canceled;
        interfaces::Result<void> write(const std::string&, const std::string&, const interfaces::Values&, uint64_t)
        {
            if (++writes == failAt)
            {
                interfaces::Status status{ interfaces::StatusCode::eWriteConflict, "injected", {} };
                if (mutationStarted)
                {
                    status.details.emplace("mutation_started", true);
                }
                return interfaces::Unexpected(std::move(status));
            }
            return {};
        }
        void cancelArrays(const std::string&, const std::string& attribute, uint64_t)
        {
            canceled.push_back(attribute);
        }
    };
    const auto values = frames::frameValues(array::Array(std::vector<uint8_t>{ 1 }), 1, 2, 3, 4);
    for (const auto& invalid : { interfaces::Values(array::Array(std::vector<uint8_t>{ 1 })),
                                 interfaces::Values(interfaces::Values::ArrayList{}) })
    {
        Writer untouched;
        const auto result = frames::publishFrame(untouched, "/Var", "/Product", invalid, 3);
        REQUIRE_FALSE(result.hasValue());
        CHECK(result.getError().code == interfaces::StatusCode::eInvalidArgument);
        CHECK(untouched.writes == 0);
        CHECK(untouched.canceled.empty());
    }
    Writer payloadFailure;
    payloadFailure.failAt = 1;
    CHECK_FALSE(frames::publishFrame(payloadFailure, "/Var", "/Product", values, 3).hasValue());
    CHECK(payloadFailure.canceled.empty());
    Writer metadataFailure;
    metadataFailure.failAt = 2;
    CHECK_FALSE(frames::publishFrame(metadataFailure, "/Var", "/Product", values, 3).hasValue());
    CHECK(metadataFailure.canceled == std::vector<std::string>{ frames::frameAttribute("/Product") });
    Writer success;
    CHECK(frames::publishFrame(success, "/Var", "/Product", values, 3).hasValue());
    CHECK(success.canceled.empty());

    // A write that stored some rows before failing is canceled too.
    Writer partialPayload;
    partialPayload.failAt = 1;
    partialPayload.mutationStarted = true;
    CHECK_FALSE(frames::publishFrame(partialPayload, "/Var", "/Product", values, 3).hasValue());
    CHECK(partialPayload.canceled == std::vector<std::string>{ frames::frameAttribute("/Product") });
    Writer partialMetadata;
    partialMetadata.failAt = 2;
    partialMetadata.mutationStarted = true;
    CHECK_FALSE(frames::publishFrame(partialMetadata, "/Var", "/Product", values, 3).hasValue());
    CHECK(partialMetadata.canceled ==
          std::vector<std::string>{ frames::frameAttribute("/Product"), frames::frameMetadataAttribute("/Product") });
}

TEST_CASE("error rows publish empty pixels and a message for each ordered RenderVar")
{
    namespace array = isaacsim::common::array;
    namespace frames = isaacsim::common::frames;
    namespace interfaces = isaacsim::common::interfaces;
    struct World
    {
        std::vector<std::string> ordered;
        std::vector<std::pair<std::string, interfaces::Values>> written;
        interfaces::Result<interfaces::Values> read(const std::string& product, const std::string& attribute, uint64_t) const
        {
            if (product != "/Product" || attribute != "orderedVars")
            {
                return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eNotFound, "missing", {} });
            }
            return interfaces::Values(interfaces::Values::NestedStringList{ ordered });
        }
        interfaces::Result<void> write(const std::string& path,
                                       const std::string& attribute,
                                       const interfaces::Values& values,
                                       uint64_t)
        {
            if (attribute == frames::frameAttribute("/Product"))
            {
                written.emplace_back(path, values);
            }
            return {};
        }
        void cancelArrays(const std::string&, const std::string&, uint64_t)
        {
        }
    };
    World world;
    world.ordered = { "/Color", "/Depth" };
    CHECK(frames::orderedRenderVars(world, "/Missing", 1).empty());
    const auto variables = frames::orderedRenderVars(world, "/Product", 1);
    REQUIRE(variables == world.ordered);
    for (const auto& variable : variables)
    {
        CHECK(frames::publishFrameError(world, variable, "/Product", "bad camera", 7, 1, 2, 5).hasValue());
    }
    REQUIRE(world.written.size() == 2);
    CHECK(world.written[1].first == "/Depth");
    const auto& published = world.written[0].second;
    CHECK(frames::decodeFrameMetadata(std::get<interfaces::Values::ArrayList>(published.getStorage()).front()).outputOrdinal ==
          2);
    CHECK(std::get<interfaces::Values::ArrayList>(published.getStorage())[1].size() == 0);
    try
    {
        (void)frames::decodeFramePixels(published);
        FAIL("an error row must not decode as pixels");
    }
    catch (const interfaces::StatusError& error)
    {
        CHECK(error.getStatus().message == "bad camera");
    }

    // An empty message must not turn a failure into an empty successful frame.
    world.written.clear();
    CHECK(frames::publishFrameError(world, "/Color", "/Product", "", 7, 1, 2, 5).hasValue());
    REQUIRE(world.written.size() == 1);
    try
    {
        (void)frames::decodeFramePixels(world.written[0].second);
        FAIL("an error row with an empty message must still raise");
    }
    catch (const interfaces::StatusError& error)
    {
        CHECK(error.getStatus().message == "Render output failed");
    }
}

TEST_CASE("native image references retain resources with publications and reject foreign endpoints")
{
    namespace frames = isaacsim::common::frames;
    namespace interfaces = isaacsim::common::interfaces;
    namespace array = isaacsim::common::array;
    struct Image final : frames::NativeImage
    {
        nlohmann::json describe() const override
        {
            return { { "test", true } };
        }
        void retire() const override
        {
        }
    };
    auto image = std::make_shared<Image>();
    std::weak_ptr<const frames::NativeImage> weak = image;
    const auto pixels = array::Array(std::vector<uint8_t>{});
    auto values = frames::frameValues(pixels, 1, 2, 3, 0, {}, image);
    image.reset();
    auto held = frames::decodeFrameImage(values);
    REQUIRE(held);
    CHECK(held->describe()["test"] == true);
    auto copied = std::get<interfaces::Values::ArrayList>(values.getStorage());
    const auto identity = copied.back().reshape({ 2 }).get<std::vector<uint64_t>>();
    copied.back() = array::Array(std::vector<uint64_t>{ identity[0] ^ 1, identity[1] }).reshape({ 1, 2 });
    CHECK_FALSE(frames::decodeFrameImage(copied));
    values = frames::frameValues(pixels, 1, 3, 4, 0);
    CHECK_FALSE(weak.expired());
    held.reset();
    CHECK(weak.expired());
    CHECK_FALSE(frames::decodeFrameImage(values));
}


TEST_CASE("native image decoder rejects malformed publications and references")
{
    namespace array = isaacsim::common::array;
    namespace frames = isaacsim::common::frames;
    namespace interfaces = isaacsim::common::interfaces;
    const array::Array pixels(std::vector<uint8_t>{ 1 });
    CHECK_THROWS_AS(frames::decodeFrameImage(interfaces::Values(pixels)), std::invalid_argument);
    CHECK_THROWS_AS(frames::decodeFrameImage(interfaces::Values::ArrayList{}), std::invalid_argument);
    auto columns = std::get<interfaces::Values::ArrayList>(frames::frameValues(pixels, 1, 2, 3, 4).getStorage());
    columns.back() = array::Array(std::vector<int64_t>{ 1, 2 }).reshape({ 1, 2 });
    CHECK_THROWS_AS(frames::decodeFrameImage(columns), std::invalid_argument);
    columns.back() = array::Array(std::vector<uint64_t>{ 1, 2 });
    CHECK_THROWS_AS(frames::decodeFrameImage(columns), std::invalid_argument);
}
