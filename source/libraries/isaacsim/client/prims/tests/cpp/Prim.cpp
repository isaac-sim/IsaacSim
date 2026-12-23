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

#include "TestContext.hpp"

#include <doctest/doctest.h>
#include <isaacsim/client/prims/Prim.hpp>
#include <isaacsim/client/prims/Xform.hpp>
#include <isaacsim/client/prims/composites/GroundPlane.hpp>
#include <isaacsim/client/prims/lights/DistantLight.hpp>
#include <isaacsim/client/prims/meshes/Points.hpp>
#include <isaacsim/client/prims/physics_scenes/PhysxScene.hpp>
#include <isaacsim/client/prims/shapes/Cube.hpp>
#include <isaacsim/client/stage/Stage.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>

#include <IsaacSimTest.hpp>
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

using namespace isaacsim::client::prims;
using isaacsim::client::stage::Stage;

namespace
{

template <typename Geometry>
class ExtentUpdateRecorder final : public Geometry
{
public:
    using Geometry::Geometry;

    mutable int updates = 0;

    void updateExtents(const std::optional<array::Array>& indices) const override
    {
        ++updates;
        Geometry::updateExtents(indices);
    }
};

// Reads every attribute as multi-array values, which prim attributes do not support.
class MultiArrayContext final : public interfaces::IContext, public interfaces::IData
{
public:
    interfaces::Result<interfaces::Values> read(const interfaces::Query& /*paths*/,
                                                std::string_view /*attribute*/,
                                                std::optional<interfaces::Timestamp> /*time*/ = std::nullopt) const override
    {
        return interfaces::Values(interfaces::Values::ArrayList{ array::Array(std::vector<float>{ 1.f }) });
    }

    interfaces::Result<void> write(const interfaces::Query& /*paths*/,
                                   std::string_view /*attribute*/,
                                   interfaces::Values /*values*/,
                                   std::optional<interfaces::Timestamp> /*time*/ = std::nullopt) override
    {
        return {};
    }
};

// Reads every attribute as one string, which a context may return for a single-prim string attribute.
class SingleStringContext final : public interfaces::IContext, public interfaces::IData
{
public:
    interfaces::Result<interfaces::Values> read(const interfaces::Query& /*paths*/,
                                                std::string_view /*attribute*/,
                                                std::optional<interfaces::Timestamp> /*time*/ = std::nullopt) const override
    {
        return interfaces::Values(std::string("token"));
    }

    interfaces::Result<void> write(const interfaces::Query& /*paths*/,
                                   std::string_view /*attribute*/,
                                   interfaces::Values /*values*/,
                                   std::optional<interfaces::Timestamp> /*time*/ = std::nullopt) override
    {
        return {};
    }
};

// A context without data access, which prims need for every attribute read and write.
class DatalessContext final : public interfaces::IContext
{
};

class CacheRecordingContext final : public interfaces::IContext, public interfaces::IData
{
public:
    mutable size_t hits = 0;
    mutable size_t misses = 0;
    std::shared_ptr<const void> owner = std::make_shared<int>(0);

    void observe(const interfaces::Query& query) const
    {
        using interfaces::details::QueryAccess;
        if (QueryAccess::cache(query, owner))
        {
            ++hits;
        }
        else
        {
            ++misses;
            QueryAccess::cache(query, owner, std::make_shared<int>(1));
        }
    }

    interfaces::Result<interfaces::Values> read(const interfaces::Query& query,
                                                std::string_view,
                                                std::optional<interfaces::Timestamp> = std::nullopt) const override
    {
        observe(query);
        return interfaces::Values(*interfaces::details::QueryAccess::pathList(query));
    }

    interfaces::Result<void> write(const interfaces::Query& query,
                                   std::string_view,
                                   interfaces::Values,
                                   std::optional<interfaces::Timestamp> = std::nullopt) override
    {
        observe(query);
        return {};
    }
};

// Reads a value per prim as a flat array, and names the stored type of each attribute on reads like a simulation's
// world state; it refuses untyped writes of attributes whose type the values do not identify.
class TypedFlatContext final : public interfaces::IContext, public interfaces::IData
{
public:
    // Stored type of each attribute; an attribute without one has no value.
    std::unordered_map<std::string, std::string> types{ { "size", "double" },    { "visibility", "token" },
                                                        { "color", "color3f" },  { "count", "int64" },
                                                        { "partial", "double" }, { "mislabeled", "double" },
                                                        { "byte", "uchar" } };
    std::vector<std::optional<std::string>> writtenTypes;
    // Dtype of each numeric write, in write order.
    std::vector<array::Dtype> writtenDtypes;
    // Attribute whose untyped writes are refused after they began storing changes.
    std::string partial = "partial";

    interfaces::Result<interfaces::Values> read(const interfaces::Query& query,
                                                std::string_view attribute,
                                                std::optional<interfaces::Timestamp> = std::nullopt) const override
    {
        const auto found = types.find(std::string(attribute));
        if (found == types.end())
        {
            return _failure(interfaces::StatusCode::eNotFound, "No value");
        }
        const auto rows = interfaces::details::QueryAccess::pathList(query)->size();
        interfaces::Values values = found->second == "token" ?
                                        interfaces::Values(interfaces::Values::StringList(rows, "inherited")) :
                                        interfaces::Values(array::Array(std::vector<double>(rows, 1.0)));
        values.setTypeName(found->second);
        return values;
    }

    interfaces::Result<void> write(const interfaces::Query&,
                                   std::string_view attribute,
                                   interfaces::Values values,
                                   std::optional<interfaces::Timestamp> = std::nullopt) override
    {
        writtenTypes.push_back(values.getTypeName());
        if (const auto* numeric = std::get_if<array::Array>(&values.getStorage()))
        {
            writtenDtypes.push_back(numeric->dtype());
        }
        if (attribute == "refused")
        {
            return _failure(interfaces::StatusCode::ePreconditionFailed, "Refused");
        }
        if (attribute == partial)
        {
            interfaces::Status status{ interfaces::StatusCode::eInvalidArgument, "Refused after storing changes", {} };
            status.details.emplace("mutation_started", true);
            return interfaces::Unexpected(std::move(status));
        }
        // Its reads name a type that its writes refuse, as a host may for a type it converts on reads.
        if (attribute == "mislabeled")
        {
            return _failure(
                interfaces::StatusCode::eInvalidArgument, values.getTypeName() ? "Typed refusal" : "Untyped refusal");
        }
        const auto found = types.find(std::string(attribute));
        if (found != types.end() && values.getTypeName() != found->second)
        {
            return _failure(interfaces::StatusCode::eInvalidArgument, "Write declares another type");
        }
        return {};
    }

private:
    static interfaces::Unexpected _failure(interfaces::StatusCode code, std::string message)
    {
        return interfaces::Unexpected(interfaces::Status{ code, std::move(message), {} });
    }
};

} // namespace

TEST_SUITE("Prim")
{

    TEST_CASE("Stage geometry setters write the extents they derive without calling the extent override")
    {
        const auto context = test::makeTestContext();
        Stage stage(context);
        stage.definePrim("/Cube", "Cube");
        stage.definePrim("/Points", "Points");

        ExtentUpdateRecorder<shapes::Cube> cube(context, "/Cube");
        cube.setSizes(array::Array(std::vector<double>{ 3.0 }));
        CHECK_EQ(cube.updates, 0);
        CHECK_EQ(std::get<array::Array>(cube.getAttributeValues("extent")).flatten().get<std::vector<float>>(),
                 std::vector<float>{ -1.5f, -1.5f, -1.5f, 1.5f, 1.5f, 1.5f });

        ExtentUpdateRecorder<meshes::Points> points(context, "/Points");
        points.setAttributeValues("widths", array::Array(std::vector<std::vector<float>>{ { 2.0f } }));
        points.setPoints({ array::Array(std::vector<std::vector<float>>{ { 1.0f, 2.0f, 3.0f } }) });
        points.setWidths({ array::Array(std::vector<float>{ 1.0f }) });
        CHECK_EQ(points.updates, 0);

        stage.closeStage();
    }

    TEST_CASE("Shape bounds follow a selection whose indices have more than one dimension")
    {
        const auto context = test::makeTestContext();
        Stage stage(context);
        stage.definePrim("/Small", "Cube");
        stage.definePrim("/Large", "Cube");
        shapes::Cube cubes(context, std::vector<std::string>{ "/Small", "/Large" });
        const array::Array indices(std::vector<std::vector<int64_t>>{ { 1, 0 } });
        cubes.setSizes(array::Array(std::vector<double>{ 8.0, 4.0 }), indices);
        const auto bounds = std::get<array::Array>(cubes.getAttributeValues("extent"));
        CHECK_EQ(
            bounds.flatten().get<std::vector<float>>(), std::vector<float>{ -2, -2, -2, 2, 2, 2, -4, -4, -4, 4, 4, 4 });
        stage.closeStage();
    }

    TEST_CASE("Prim::getAttributeValues reads a flat value per prim as one row per prim")
    {
        const auto context = std::make_shared<TypedFlatContext>();
        const auto values = Prim(context, std::vector<std::string>{ "/A", "/B" }, false).getAttributeValues("size");
        const auto& rows = std::get<array::Array>(values);
        REQUIRE(rows.ndim() == 2);
        CHECK(rows.shape()[0] == 2);
        CHECK(rows.shape()[1] == 1);
    }

    TEST_CASE("Prim::setAttributeValues names the stored type when the context refuses untyped values")
    {
        const auto context = std::make_shared<TypedFlatContext>();
        Prim prim(context, std::vector<std::string>{ "/A", "/B" }, false);

        // The untyped write is refused, and is retried with the type its reads name.
        prim.setAttributeValues("visibility", std::vector<std::string>{ "invisible" });
        REQUIRE(context->writtenTypes.size() == 2);
        CHECK_FALSE(context->writtenTypes[0].has_value());
        CHECK(context->writtenTypes[1] == std::optional<std::string>("token"));

        context->writtenTypes.clear();
        prim.setAttributeValues("color", array::Array(std::vector<float>{ 1.f, 0.5f, 0.f }));
        CHECK(context->writtenTypes.back() == std::optional<std::string>("color3f"));
        context->writtenTypes.clear();
        prim.setAttributeValues("count", array::Array(std::vector<int64_t>{ 3 }));
        CHECK(context->writtenTypes.back() == std::optional<std::string>("int64"));

        // The retry converts no numbers to the stored element dtype: numbers of another dtype than the stored element
        // are not retried, and the refusal is reported, whatever the family.
        context->writtenTypes.clear();
        context->writtenDtypes.clear();
        CHECK(test::getThrownCode(
                  [&] {
                      prim.setAttributeValues("color", array::Array(std::vector<double>{ 1.0, 0.5, 0.0 }));
                  }) == interfaces::StatusCode::eInvalidArgument);
        CHECK(test::getThrownCode([&] { prim.setAttributeValues("count", array::Array(std::vector<int32_t>{ 3 })); }) ==
              interfaces::StatusCode::eInvalidArgument);
        CHECK(test::getThrownCode([&] { prim.setAttributeValues("count", array::Array(std::vector<uint64_t>{ 5 })); }) ==
              interfaces::StatusCode::eInvalidArgument);
        CHECK(test::getThrownCode([&] { prim.setAttributeValues("byte", array::Array(std::vector<int32_t>{ 7 })); }) ==
              interfaces::StatusCode::eInvalidArgument);
        CHECK(test::getThrownCode([&] { prim.setAttributeValues("size", array::Array(std::vector<float>{ 1.f })); }) ==
              interfaces::StatusCode::eInvalidArgument);
        CHECK(test::getThrownCode([&] { prim.setAttributeValues("color", array::Array(std::vector<int64_t>{ 1 })); }) ==
              interfaces::StatusCode::eInvalidArgument);
        CHECK(test::getThrownCode([&] { prim.setAttributeValues("count", array::Array(std::vector<double>{ 1.0 })); }) ==
              interfaces::StatusCode::eInvalidArgument);
        CHECK(test::getThrownCode([&] { prim.setAttributeValues("size", std::vector<std::string>{ "large" }); }) ==
              interfaces::StatusCode::eInvalidArgument);
        // Each refused write was sent once, untyped, in the caller's dtype.
        CHECK(context->writtenTypes == std::vector<std::optional<std::string>>(8, std::nullopt));
        CHECK(context->writtenDtypes == std::vector<array::Dtype>{ array::Dtype::Float64(), array::Dtype::Int32(),
                                                                   array::Dtype::UInt64(), array::Dtype::Int32(),
                                                                   array::Dtype::Float32(), array::Dtype::Int64(),
                                                                   array::Dtype::Float64() });

        // Numbers in the stored element dtype are retried typed, unchanged.
        context->writtenTypes.clear();
        context->writtenDtypes.clear();
        prim.setAttributeValues("byte", array::Array(std::vector<uint8_t>{ 7 }));
        prim.setAttributeValues("size", array::Array(std::vector<double>{ 2.0 }));
        CHECK(context->writtenTypes.back() == std::optional<std::string>("double"));
        CHECK(context->writtenDtypes == std::vector<array::Dtype>{ array::Dtype::UInt8(), array::Dtype::UInt8(),
                                                                   array::Dtype::Float64(), array::Dtype::Float64() });

        // A write refused after it began storing changes is not retried.
        context->writtenTypes.clear();
        CHECK(test::getThrownCode([&] { prim.setAttributeValues("partial", array::Array(std::vector<double>{ 1.0 })); }) ==
              interfaces::StatusCode::eInvalidArgument);
        CHECK(context->writtenTypes.size() == 1);

        // A typed retry refused as invalid reports the original refusal.
        context->writtenTypes.clear();
        std::string message;
        try
        {
            prim.setAttributeValues("mislabeled", array::Array(std::vector<double>{ 1.0 }));
        }
        catch (const interfaces::StatusError& error)
        {
            message = error.getStatus().message;
        }
        CHECK(message == "Untyped refusal");
        CHECK(context->writtenTypes.size() == 2);

        // An accepted write, and a write refused for another reason, are not retried.
        context->writtenTypes.clear();
        prim.setAttributeValues("new", array::Array(std::vector<double>{ 1.0 }));
        CHECK(test::getThrownCode([&] { prim.setAttributeValues("refused", array::Array(std::vector<double>{ 1.0 })); }) ==
              interfaces::StatusCode::ePreconditionFailed);
        CHECK(context->writtenTypes.size() == 2);
    }

    TEST_CASE("Prim retains selection caches for repeated reads, writes, and indexed access")
    {
        auto context = std::make_shared<CacheRecordingContext>();
        Prim prim(context, std::vector<std::string>{ "/A", "/B" }, false);
        CHECK(std::get<std::vector<std::string>>(prim.getAttributeValues("paths")) ==
              std::vector<std::string>{ "/A", "/B" });
        (void)prim.getAttributeValues("paths");
        prim.setAttributeValues("paths", std::vector<std::string>{ "a", "b" });
        CHECK(context->misses == 1);
        CHECK(context->hits == 2);
        const array::Array indices(std::vector<int64_t>{ 1, 0, 1 });
        CHECK(std::get<std::vector<std::string>>(prim.getAttributeValues("paths", indices)) ==
              std::vector<std::string>{ "/B", "/A", "/B" });
        (void)prim.getAttributeValues("paths", indices);
        CHECK(context->misses == 2);
        CHECK(context->hits == 3);
        (void)prim.getAttributeValues("paths");
        CHECK(context->hits == 4);
    }

    TEST_CASE("Prim::getAttributeValues returns a single string as a list")
    {
        const auto context = std::make_shared<SingleStringContext>();
        const auto values = Prim(context, "/World", false).getAttributeValues("data");
        const auto* strings = std::get_if<std::vector<std::string>>(&values);
        REQUIRE(strings != nullptr);
        CHECK(*strings == std::vector<std::string>{ "token" });
    }

    TEST_CASE("Prim::getAttributeValues reads an empty selection as empty values")
    {
        const auto context = test::makeTestContext();
        Stage stage(context);
        stage.definePrim("/World/A", "Cube");
        stage.definePrim("/World/B", "Cube");
        const Prim prim(context, std::vector<std::string>{ "/World/A", "/World/B" });
        const array::Array none(std::vector<int64_t>{});
        // Numbers keep the dtype and the trailing dimensions of the attribute's values.
        const auto sizes = std::get<array::Array>(prim.getAttributeValues("size", none));
        CHECK(sizes.shape() == array::Shape({ 0, 1 }));
        CHECK(sizes.dtype() == std::get<array::Array>(prim.getAttributeValues("size")).dtype());
        CHECK(std::get<std::vector<std::string>>(prim.getAttributeValues("visibility", none)).empty());
        // Setters write nothing, whatever the values.
        prim.setRelationshipTargets("proxyPrim", { { "/World/A" }, { "/World/B" }, { "/World/A" } }, none);
        CHECK(prim.getRelationshipTargets("proxyPrim") == std::vector<std::vector<std::string>>{ {}, {} });
        stage.closeStage();
    }

    TEST_CASE("Prim::resolvePaths rejects an empty list of paths")
    {
        const auto context = test::makeTestContext();
        CHECK_THROWS_AS(Prim::resolvePaths(context, std::vector<std::string>{}), std::runtime_error);
        CHECK(std::get<0>(Prim::resolvePaths(context, std::vector<std::string>{}, false)).empty());
    }

    TEST_CASE("Prim::getAttributeValues returns multi-array values")
    {
        const auto context = std::make_shared<MultiArrayContext>();
        const auto values = Prim(context, "/World", false).getAttributeValues("data");
        const auto* arrays = std::get_if<interfaces::Values::ArrayList>(&values);
        REQUIRE(arrays != nullptr);
        REQUIRE(arrays->size() == 1);
        CHECK(arrays->front().get<std::vector<float>>() == std::vector<float>{ 1.f });
    }

    TEST_CASE("Prim::context")
    {
        const auto context = test::makeTestContext();
        Stage stage(context);
        stage.definePrim("/World/Xform", "Xform");

        CHECK_EQ(Prim(context, "/World/Xform").getContext(), context);
        // Derived wrappers forward the context to the base, and static factories to the wrappers they create.
        CHECK_EQ(Xform(context, "/World/Xform").getContext(), context);
        CHECK_EQ(shapes::Cube::define(context, "/World/Cube").getContext(), context);
        CHECK_EQ(lights::DistantLight::define(context, "/World/Light").getContext(), context);
        CHECK_EQ(physics_scenes::PhysxScene::define(context, "/World/Scene").getContext(), context);
        CHECK_EQ(composites::GroundPlane::define(context, "/World/Ground").getContext(), context);
        // A null context throws
        const std::shared_ptr<interfaces::IContext> missing;
        CHECK_THROWS_AS(Prim(missing, "/World"), std::invalid_argument);
        CHECK_THROWS_AS(Prim(missing, "/World", false), std::invalid_argument);
        CHECK_THROWS_AS(Xform(missing, "/World"), std::invalid_argument);
        CHECK_THROWS_AS(Xform::define(missing, "/World"), std::invalid_argument);
        CHECK_THROWS_AS(shapes::Cube::define(missing, "/World/Cube"), std::invalid_argument);
        CHECK_THROWS_AS(Prim::resolvePaths(missing, "/World"), std::invalid_argument);
        // A context without data access throws at construction, before any read
        const std::shared_ptr<interfaces::IContext> dataless = std::make_shared<DatalessContext>();
        CHECK(test::getThrownCode([&] { Prim(dataless, "/World", false); }) == interfaces::StatusCode::eNotSupported);
        CHECK(test::getThrownCode([&] { Prim(dataless, "/World"); }) == interfaces::StatusCode::eNotSupported);
        CHECK(test::getThrownCode([&] { Xform(dataless, "/World"); }) == interfaces::StatusCode::eNotSupported);

        stage.closeStage();
    }

    TEST_CASE("Prim::getStage")
    {
        const auto context = test::makeTestContext();
        Stage stage(context);

        CHECK_EQ(Prim(context, {}, false).getStage().getContext(), context);

        stage.closeStage();
    }

    TEST_CASE("Prim::resolvePaths")
    {
        const auto context = test::makeTestContext();
        Stage stage(context);

        Prim prim(context, {}, false);
        for (int i = 0; i < 3; ++i)
        {
            stage.definePrim("/World/A_" + std::to_string(i), "Xform");
            stage.definePrim("/World/A_" + std::to_string(i) + "/B", "Cube");
        }

        SUBCASE("resolvePaths")
        {
            std::tuple<std::vector<std::string>, std::vector<std::string>> result;
            // Single path
            result = prim.resolvePaths(context, "/World/A_0");
            CHECK_EQ(std::get<0>(result).size(), 1u);
            CHECK_EQ(std::get<1>(result).size(), 0u);
            // Single path (non-existing)
            result = prim.resolvePaths(context, "/World/C");
            CHECK_EQ(std::get<0>(result).size(), 0u);
            CHECK_EQ(std::get<1>(result).size(), 1u);
            // Regex
            result = prim.resolvePaths(context, "/World/A_.*/B");
            CHECK_EQ(std::get<0>(result).size(), 3u);
            CHECK_EQ(std::get<1>(result).size(), 0u);
        }

        SUBCASE("Exceptions")
        {
            // Mixed paths
            CHECK_THROWS_AS(
                prim.resolvePaths(context, std::vector<std::string>{ "/World/A_.*", "/World/C" }), std::runtime_error);
            // Non-existing or non-existing paths exist
            CHECK_THROWS_AS(prim.resolvePaths(context, "/World/A_.*/C"), std::runtime_error);
            // Incomplete existing paths
            CHECK_THROWS_AS(prim.resolvePaths(context, std::vector<std::string>{ "/World/A_.*/B", "/World/A_.*/C" }),
                            std::runtime_error);
            // Incomplete non-existing paths
            CHECK_THROWS_AS(prim.resolvePaths(context, std::vector<std::string>{ "/World/C", "/World/A_.*/C" }),
                            std::runtime_error);
        }

        stage.closeStage();
    }

    TEST_CASE("Prim::Prim (regex resolution through the context)")
    {
        for (const auto backend : { test::Backend::eOpenUsd, test::Backend::eOvStage })
        {
            CAPTURE(test::getBackendName(backend));
            const auto context = test::makeTestContext(backend);
            const Stage stage(context);
            for (int i = 0; i < 3; ++i)
            {
                stage.definePrim("/World/Env_" + std::to_string(i) + "/Robot", "Xform");
                stage.definePrim("/World/Env_" + std::to_string(i) + "/Robot/Base", "Cube");
            }
            stage.definePrim("/World/Other/Robot", "Xform");
            // Decoys that a prefix or unanchored match would select
            stage.definePrim("/World/Env_10", "Xform");
            stage.definePrim("/World/OtherX", "Xform");

            // Regex in one segment, resolved in stage order
            CHECK_EQ(Prim(context, "/World/Env_[0-9]").paths(),
                     (std::vector<std::string>{ "/World/Env_0", "/World/Env_1", "/World/Env_2" }));
            // Regex in several segments, at different depths
            CHECK_EQ(Prim(context, "/World/Env_.*/Robot/.*").paths(),
                     (std::vector<std::string>{ "/World/Env_0/Robot/Base", "/World/Env_1/Robot/Base",
                                                "/World/Env_2/Robot/Base" }));
            CHECK_EQ(Prim(context, "/World/.*/Robot").size(), 4u);
            // A segment regex matches whole names only (the decoys are excluded)
            CHECK_EQ(Prim(context, "/World/Env_1|Other").paths(),
                     (std::vector<std::string>{ "/World/Env_1", "/World/Other" }));
            // Several regexes concatenate their matches
            CHECK_EQ(Prim(context, std::vector<std::string>{ "/World/Env_2", "/World/Env_[01]/Robot" }).paths(),
                     (std::vector<std::string>{ "/World/Env_2", "/World/Env_0/Robot", "/World/Env_1/Robot" }));
            // A regex without matches throws
            CHECK_THROWS_AS(Prim(context, "/World/Env_[3-9]"), std::runtime_error);
        }
    }

    TEST_CASE("Prim::Prim (without path resolution)")
    {
        const auto context = test::makeTestContext();
        Stage(context).definePrim("/World/A", "Xform");

        // The paths are kept verbatim: neither checked for existence nor expanded
        const std::vector<std::string> paths{ "/World/Missing", "/World/.*", "/World/A" };
        CHECK_EQ(Prim(context, paths, false).paths(), paths);
        CHECK_EQ(Prim(context, paths, false).getName(), (std::vector<std::string>{ "Missing", ".*", "A" }));
        CHECK_THROWS_AS(Prim(context, paths), std::runtime_error);
    }

    TEST_CASE("Prim::getName")
    {
        const auto context = test::makeTestContext();
        Stage stage(context);

        stage.definePrim("/World/A/B");

        CHECK_EQ(Prim(context, "/World/A/B").getName(), (std::vector<std::string>{ "B" }));
        CHECK_EQ(Prim(context, std::vector<std::string>{ "/World/A/B", "/World/A" }).getName(),
                 (std::vector<std::string>{ "B", "A" }));

        stage.closeStage();
    }

    TEST_CASE("Prim::getTypeName")
    {
        const auto context = test::makeTestContext();
        Stage stage(context);

        stage.definePrim("/World/Cube", "Cube");
        stage.definePrim("/World/Xform", "Xform");

        CHECK_EQ(Prim(context, "/World/Cube").getTypeName(), (std::vector<std::string>{ "Cube" }));
        CHECK_EQ(Prim(context, std::vector<std::string>{ "/World/Cube", "/World/Xform" }).getTypeName(),
                 (std::vector<std::string>{ "Cube", "Xform" }));

        stage.closeStage();
    }

    TEST_CASE("Prim::isA")
    {
        auto backend = GENERATE(test::Backend::eOpenUsd, test::Backend::eOvStage);
        CAPTURE(test::getBackendName(backend));

        const auto context = test::makeTestContext(backend);
        Stage stage(context);

        stage.definePrim("/World/Xform", "Xform");
        stage.definePrim("/World/Cube", "Cube");

        // Exact type
        CHECK_EQ(
            Prim(context, "/World/Xform").isA("Xform").flatten().get<std::vector<bool>>(), (std::vector<bool>{ true }));
        CHECK_EQ(
            Prim(context, "/World/Cube").isA("Cube").flatten().get<std::vector<bool>>(), (std::vector<bool>{ true }));
        // A Cube is not an Xform (both derive from Xformable, but Cube does not derive from Xform)
        CHECK_EQ(
            Prim(context, "/World/Cube").isA("Xform").flatten().get<std::vector<bool>>(), (std::vector<bool>{ false }));
        // Base schema: both are Xformable (demonstrates IsA inheritance vs exact type name)
        CHECK_EQ(Prim(context, std::vector<std::string>{ "/World/Xform", "/World/Cube" })
                     .isA("Xformable")
                     .flatten()
                     .get<std::vector<bool>>(),
                 (std::vector<bool>{ true, true }));
        // Multiple prims
        CHECK_EQ(Prim(context, std::vector<std::string>{ "/World/Xform", "/World/Cube" })
                     .isA("Xform")
                     .flatten()
                     .get<std::vector<bool>>(),
                 (std::vector<bool>{ true, false }));
        if (backend == test::Backend::eOpenUsd)
        {
            // Unknown schema type (schema type names are validated by OpenUSD only)
            CHECK(test::getThrownCode([&] { Prim(context, "/World/Xform").isA("NonExistentType"); }) ==
                  interfaces::StatusCode::eInvalidArgument);
        }
        else
        {
            // OVStage does not validate schema type names: no prim is of an unknown type
            CHECK_EQ(Prim(context, "/World/Xform").isA("NonExistentType").flatten().get<std::vector<bool>>(),
                     (std::vector<bool>{ false }));
        }
        // Flags are reported one row per prim
        CHECK_EQ(Prim(context, std::vector<std::string>{ "/World/Xform", "/World/Cube" }).isA("Xform").shape(),
                 array::Shape({ 2, 1 }));

        stage.closeStage();
    }

    TEST_CASE("Prim::createAttribute/Prim::removeAttribute")
    {
        const auto context = test::makeTestContext();
        Stage stage(context);

        stage.definePrim("/World/Xform", "Xform");
        stage.definePrim("/World/Cube", "Cube");
        Prim prims(context, std::vector<std::string>{ "/World/Xform", "/World/Cube" });

        // Create
        const array::Array created = prims.createAttribute("custom:value", "float");
        CHECK_EQ(created.shape(), array::Shape({ 2, 1 }));
        CHECK_EQ(created.flatten().get<std::vector<bool>>(), (std::vector<bool>{ true, true }));
        // Remove
        const array::Array removed = prims.removeAttribute("custom:value");
        CHECK_EQ(removed.shape(), array::Shape({ 2, 1 }));
        CHECK_EQ(removed.flatten().get<std::vector<bool>>(), (std::vector<bool>{ true, true }));
        // Removing an attribute that is no longer authored is an error
        CHECK(test::getThrownCode([&] { prims.removeAttribute("custom:value"); }) == interfaces::StatusCode::eNotFound);

        stage.closeStage();
    }

    TEST_CASE("Prim::getParent")
    {
        const auto context = test::makeTestContext();
        Stage stage(context);

        stage.definePrim("/World/A/B/C");

        CHECK_EQ(Prim(context, "/World/A/B/C").getParent(), (std::vector<std::string>{ "/World/A/B" }));
        CHECK_EQ(Prim(context, std::vector<std::string>{ "/World/A/B/C", "/World/A", "/" }).getParent(),
                 (std::vector<std::string>{ "/World/A/B", "/World", "" }));

        stage.closeStage();
    }

    TEST_CASE("Prim::getChildren")
    {
        const auto context = test::makeTestContext();
        Stage stage(context);

        stage.definePrim("/World/A/X");
        stage.definePrim("/World/A/Y");
        stage.definePrim("/World/B");

        CHECK_EQ(Prim(context, "/World/A").getChildren(),
                 (std::vector<std::vector<std::string>>{ { "/World/A/X", "/World/A/Y" } }));
        CHECK_EQ(Prim(context, std::vector<std::string>{ "/World", "/World/B" }).getChildren(),
                 (std::vector<std::vector<std::string>>{ { "/World/A", "/World/B" }, {} }));

        stage.closeStage();
    }

    TEST_CASE("Prim::getVariantSets|getVariantSelection|setVariantSelection")
    {
        std::string usdPath = isaacsim::common::test::resolveResourcePath("isaacsim.client.prims", "variant.usda");
        const auto context = test::openTestContext(usdPath);
        Stage stage(context);

        SUBCASE("getVariantSets")
        {
            std::vector<std::unordered_map<std::string, std::vector<std::string>>> result;

            result = Prim(context, "/World/Sphere").getVariantSets();
            REQUIRE_EQ(result.size(), 1u);
            REQUIRE_UNARY(result.at(0).count("color"));
            REQUIRE_UNARY(result.at(0).count("radius"));
            CHECK_EQ(result.at(0).at("color"), (std::vector<std::string>{ "blue", "red" }));
            CHECK_EQ(result.at(0).at("radius"), (std::vector<std::string>{ "large", "small" }));

            result = Prim(context, std::vector<std::string>{ "/World/Sphere", "/World/Sphere" }).getVariantSets();
            REQUIRE_EQ(result.size(), 2u);
            for (const auto& entry : result)
            {
                REQUIRE_UNARY(entry.count("color"));
                REQUIRE_UNARY(entry.count("radius"));
                CHECK_EQ(entry.at("color"), (std::vector<std::string>{ "blue", "red" }));
                CHECK_EQ(entry.at("radius"), (std::vector<std::string>{ "large", "small" }));
            }
        }

        SUBCASE("getVariantSelection")
        {
            std::vector<std::unordered_map<std::string, std::string>> result;

            result = Prim(context, "/World/Sphere").getVariantSelection();
            REQUIRE_EQ(result.size(), 1u);
            REQUIRE_UNARY(result[0].count("color"));
            REQUIRE_UNARY(result[0].count("radius"));
            CHECK_EQ(result[0].at("color"), "red");
            CHECK_EQ(result[0].at("radius"), "small");

            result = Prim(context, std::vector<std::string>{ "/World/Sphere", "/World/Sphere" }).getVariantSelection();
            REQUIRE_EQ(result.size(), 2u);
            for (const auto& entry : result)
            {
                CHECK_EQ(entry.at("color"), "red");
                CHECK_EQ(entry.at("radius"), "small");
            }
        }

        SUBCASE("setVariantSelection")
        {
            std::vector<std::unordered_map<std::string, std::string>> result;

            Prim prim(context, "/World/Sphere");
            REQUIRE_NOTHROW(prim.setVariantSelection({ { "color", "blue" }, { "radius", "large" } }));
            result = prim.getVariantSelection();
            CHECK_EQ(result[0].at("color"), "blue");
            CHECK_EQ(result[0].at("radius"), "large");
        }

        SUBCASE("setVariantSelection: invalid variant set/selection")
        {
            Prim prim(context, "/World/Sphere");
            CHECK(test::getThrownCode(
                      [&] {
                          prim.setVariantSelection({ { "NonExistent", "red" } });
                      }) == interfaces::StatusCode::eInvalidArgument);
            CHECK(test::getThrownCode(
                      [&] {
                          prim.setVariantSelection({ { "radius", "Invalid" } });
                      }) == interfaces::StatusCode::eInvalidArgument);
        }

        stage.closeStage();
    }

    TEST_CASE("Prim::getAppliedSchemas")
    {
        const auto context = test::makeTestContext();
        Stage stage(context);

        stage.definePrim("/World/Cube", "Cube");
        stage.definePrim("/World/Sphere", "Sphere");

        // No applied schemas
        CHECK_EQ(Prim(context, "/World/Cube").getAppliedSchemas(), (std::vector<std::vector<std::string>>{ {} }));

        // Apply schemas and get them
        Prim prim(context, "/World/Cube");
        prim.applyApi("PhysicsRigidBodyAPI");
        prim.applyApi("PhysicsDriveAPI", "linear");
        prim.applyApi("PhysicsDriveAPI", "angular");

        std::vector<std::vector<std::string>> result;
        result = prim.getAppliedSchemas();
        REQUIRE_EQ(result.size(), 1u);
        CHECK_EQ(result[0].size(), 3u);
        CHECK_UNARY(std::find(result[0].begin(), result[0].end(), "PhysicsRigidBodyAPI") != result[0].end());
        CHECK_UNARY(std::find(result[0].begin(), result[0].end(), "PhysicsDriveAPI:linear") != result[0].end());
        CHECK_UNARY(std::find(result[0].begin(), result[0].end(), "PhysicsDriveAPI:angular") != result[0].end());

        // Multiple prims
        result = Prim(context, std::vector<std::string>{ "/World/Cube", "/World/Sphere" }).getAppliedSchemas();
        REQUIRE_EQ(result.size(), 2u);
        CHECK_EQ(result[0].size(), 3u);
        CHECK_EQ(result[1].size(), 0u);

        stage.closeStage();
    }

    TEST_CASE("Prim::getAttributeValues|setAttributeValues")
    {
        namespace array = isaacsim::common::array;

        const auto context = test::makeTestContext();
        Stage stage(context);

        stage.definePrim("/World/A", "Xform");
        stage.definePrim("/World/B", "Xform");
        stage.definePrim("/World/C", "Xform");

        // Author distinct token values so index-to-path mapping is observable
        array::Array indices(0);
        Prim prims(context, std::vector<std::string>{ "/World/A", "/World/B", "/World/C" });
        prims.setAttributeValues("purpose", std::vector<std::string>{ "render", "proxy", "guide" });

        auto asStrings = [](const OutputValueType& value) { return std::get<std::vector<std::string>>(value); };

        SUBCASE("getAttributeValues")
        {
            // No indices
            CHECK_EQ(asStrings(prims.getAttributeValues("purpose")),
                     (std::vector<std::string>{ "render", "proxy", "guide" }));
            // Indices: subset in requested order
            indices = array::Array(std::vector<int64_t>{ 2, 0, 1 });
            CHECK_EQ(asStrings(prims.getAttributeValues("purpose", indices)),
                     (std::vector<std::string>{ "guide", "render", "proxy" }));
            // Negative indices: Python-style from the end
            indices = array::Array(std::vector<int64_t>{ -1, -2, -3 });
            CHECK_EQ(asStrings(prims.getAttributeValues("purpose", indices)),
                     (std::vector<std::string>{ "guide", "proxy", "render" }));
        }

        SUBCASE("out-of-range index throws")
        {
            CHECK_THROWS_AS(
                prims.getAttributeValues("purpose", array::Array(std::vector<int64_t>{ 3 })), std::out_of_range);
            CHECK_THROWS_AS(
                prims.getAttributeValues("purpose", array::Array(std::vector<int64_t>{ -4 })), std::out_of_range);
        }

        SUBCASE("setAttributeValues honors indices")
        {
            array::Array indices(std::vector<int64_t>{ -1 });
            prims.setAttributeValues("purpose", std::vector<std::string>{ "default" }, indices);
            CHECK_EQ(asStrings(prims.getAttributeValues("purpose")),
                     (std::vector<std::string>{ "render", "proxy", "default" }));

            CHECK_THROWS_AS(prims.setAttributeValues("purpose", std::vector<std::string>{ "default" },
                                                     array::Array(std::vector<int64_t>{ 3 })),
                            std::out_of_range);
        }

        SUBCASE("a single string is one value")
        {
            prims.setAttributeValues("purpose", std::string("proxy"), array::Array(std::vector<int64_t>{ 0 }));
            CHECK_EQ(asStrings(prims.getAttributeValues("purpose")),
                     (std::vector<std::string>{ "proxy", "proxy", "guide" }));
        }

        SUBCASE("string values are broadcast by the context")
        {
            prims.setAttributeValues("purpose", std::string("guide"));
            CHECK_EQ(asStrings(prims.getAttributeValues("purpose")),
                     (std::vector<std::string>{ "guide", "guide", "guide" }));
            prims.setAttributeValues(
                "purpose", std::vector<std::string>{ "proxy" }, array::Array(std::vector<int64_t>{ 0, 2 }));
            CHECK_EQ(asStrings(prims.getAttributeValues("purpose")),
                     (std::vector<std::string>{ "proxy", "guide", "proxy" }));
            CHECK_THROWS(prims.setAttributeValues("purpose", std::vector<std::string>{ "render", "proxy" }));
            // An empty selection writes nothing
            prims.setAttributeValues("purpose", std::string("render"), array::Array(std::vector<int64_t>{}));
            CHECK_EQ(asStrings(prims.getAttributeValues("purpose")),
                     (std::vector<std::string>{ "proxy", "guide", "proxy" }));
        }

        SUBCASE("numeric values are broadcast by the context")
        {
            prims.createAttribute("custom:value", "float");
            prims.setAttributeValues("custom:value", array::Array(std::vector<float>{ 2.5f }));
            const auto values = std::get<array::Array>(prims.getAttributeValues("custom:value"));
            CHECK_EQ(values.shape(), array::Shape({ 3, 1 }));
            CHECK_EQ(values.flatten().get<std::vector<double>>(), (std::vector<double>{ 2.5, 2.5, 2.5 }));
        }

        SUBCASE("missing attribute")
        {
            CHECK(test::getThrownCode([&] { prims.getAttributeValues("custom:missing"); }) ==
                  interfaces::StatusCode::eInvalidArgument);
        }

        stage.closeStage();
    }

    TEST_CASE("Prim::hasApi|applyApi|removeApi")
    {
        auto backend = GENERATE(test::Backend::eOpenUsd, test::Backend::eOvStage);
        CAPTURE(test::getBackendName(backend));

        const auto context = test::makeTestContext(backend);
        Stage stage(context);

        stage.definePrim("/World/Cube", "Cube");
        stage.definePrim("/World/Sphere", "Sphere");

        SUBCASE("Single-apply API: PhysicsRigidBodyAPI")
        {
            Prim prim(context, "/World/Cube");
            CHECK_EQ(prim.hasApi("PhysicsRigidBodyAPI").flatten().get<std::vector<bool>>(), (std::vector<bool>{ false }));
            CHECK_EQ(
                prim.applyApi("PhysicsRigidBodyAPI").flatten().get<std::vector<bool>>(), (std::vector<bool>{ true }));
            CHECK_EQ(prim.hasApi("PhysicsRigidBodyAPI").flatten().get<std::vector<bool>>(), (std::vector<bool>{ true }));
            CHECK_EQ(
                prim.removeApi("PhysicsRigidBodyAPI").flatten().get<std::vector<bool>>(), (std::vector<bool>{ true }));
            CHECK_EQ(prim.hasApi("PhysicsRigidBodyAPI").flatten().get<std::vector<bool>>(), (std::vector<bool>{ false }));

            Prim prims(context, std::vector<std::string>{ "/World/Cube", "/World/Sphere" });
            CHECK_EQ(prims.hasApi("PhysicsRigidBodyAPI").flatten().get<std::vector<bool>>(),
                     (std::vector<bool>{ false, false }));
            CHECK_EQ(prims.applyApi("PhysicsRigidBodyAPI").flatten().get<std::vector<bool>>(),
                     (std::vector<bool>{ true, true }));
            CHECK_EQ(prims.hasApi("PhysicsRigidBodyAPI").flatten().get<std::vector<bool>>(),
                     (std::vector<bool>{ true, true }));
            CHECK_EQ(prims.removeApi("PhysicsRigidBodyAPI").flatten().get<std::vector<bool>>(),
                     (std::vector<bool>{ true, true }));
            CHECK_EQ(prims.hasApi("PhysicsRigidBodyAPI").flatten().get<std::vector<bool>>(),
                     (std::vector<bool>{ false, false }));
        }

        SUBCASE("Multi-apply API: PhysicsDriveAPI")
        {
            Prim prim(context, "/World/Cube");
            CHECK_EQ(prim.hasApi("PhysicsDriveAPI", "linear").flatten().get<std::vector<bool>>(),
                     (std::vector<bool>{ false }));
            CHECK_EQ(prim.applyApi("PhysicsDriveAPI", "linear").flatten().get<std::vector<bool>>(),
                     (std::vector<bool>{ true }));
            CHECK_EQ(prim.hasApi("PhysicsDriveAPI", "linear").flatten().get<std::vector<bool>>(),
                     (std::vector<bool>{ true }));
            CHECK_EQ(prim.hasApi("PhysicsDriveAPI", "angular").flatten().get<std::vector<bool>>(),
                     (std::vector<bool>{ false }));
            CHECK_EQ(prim.removeApi("PhysicsDriveAPI", "linear").flatten().get<std::vector<bool>>(),
                     (std::vector<bool>{ true }));
            CHECK_EQ(prim.hasApi("PhysicsDriveAPI", "linear").flatten().get<std::vector<bool>>(),
                     (std::vector<bool>{ false }));

            Prim prims(context, std::vector<std::string>{ "/World/Cube", "/World/Sphere" });
            CHECK_EQ(prims.hasApi("PhysicsDriveAPI", "linear").flatten().get<std::vector<bool>>(),
                     (std::vector<bool>{ false, false }));
            CHECK_EQ(prims.applyApi("PhysicsDriveAPI", "linear").flatten().get<std::vector<bool>>(),
                     (std::vector<bool>{ true, true }));
            CHECK_EQ(prims.hasApi("PhysicsDriveAPI", "linear").flatten().get<std::vector<bool>>(),
                     (std::vector<bool>{ true, true }));
            CHECK_EQ(prims.hasApi("PhysicsDriveAPI", "angular").flatten().get<std::vector<bool>>(),
                     (std::vector<bool>{ false, false }));
            CHECK_EQ(prims.removeApi("PhysicsDriveAPI", "linear").flatten().get<std::vector<bool>>(),
                     (std::vector<bool>{ true, true }));
            CHECK_EQ(prims.hasApi("PhysicsDriveAPI", "linear").flatten().get<std::vector<bool>>(),
                     (std::vector<bool>{ false, false }));
        }

        SUBCASE("Unknown schema type")
        {
            if (backend == test::Backend::eOpenUsd) // Schema type names are validated by OpenUSD only
            {
                Prim prim(context, "/World/Cube");
                CHECK(test::getThrownCode([&] { prim.hasApi("NonExistentAPI"); }) ==
                      interfaces::StatusCode::eInvalidArgument);
                CHECK(test::getThrownCode([&] { prim.applyApi("NonExistentAPI"); }) ==
                      interfaces::StatusCode::eInvalidArgument);
                CHECK(test::getThrownCode([&] { prim.removeApi("NonExistentAPI"); }) ==
                      interfaces::StatusCode::eInvalidArgument);
            }
        }

        stage.closeStage();
    }

    TEST_CASE("Prim (ovstage context)")
    {
        const auto context = test::makeTestContext(test::Backend::eOvStage);
        const Stage stage(context);
        stage.definePrim("/World/A", "Xform");
        stage.definePrim("/World/A/Cube", "Cube");
        stage.definePrim("/World/B", "Xform");

        const Prim prims(context, "/World/[AB]");
        CHECK_EQ(prims.paths(), (std::vector<std::string>{ "/World/A", "/World/B" }));
        CHECK_EQ(prims.getName(), (std::vector<std::string>{ "A", "B" }));
        CHECK_EQ(prims.getTypeName(), (std::vector<std::string>{ "Xform", "Xform" }));
        CHECK_EQ(prims.getParent(), (std::vector<std::string>{ "/World", "/World" }));
        CHECK_EQ(prims.getChildren(), (std::vector<std::vector<std::string>>{ { "/World/A/Cube" }, {} }));
        CHECK_EQ(prims.getStage().getContext(), context);

        prims.applyApi("PhysicsRigidBodyAPI", std::nullopt, array::Array(std::vector<int64_t>{ 1 }));
        CHECK_EQ(prims.getAppliedSchemas(), (std::vector<std::vector<std::string>>{ {}, { "PhysicsRigidBodyAPI" } }));

        prims.setAttributeValues("purpose", std::vector<std::string>{ "render", "guide" });
        CHECK_EQ(std::get<std::vector<std::string>>(prims.getAttributeValues("purpose")),
                 (std::vector<std::string>{ "render", "guide" }));

        // A non-existing path is not wrapped
        CHECK_THROWS_AS(Prim(context, "/World/Missing"), std::runtime_error);
    }
}
