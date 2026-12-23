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

#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/AttributeTable.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/IPrim.hpp>
#include <isaacsim/common/interfaces/IStage.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>
#include <isaacsim/context/local/LocalContext.hpp>
#include <isaacsim/context/local/details/SchemaFallbacks.hpp>
#include <isaacsim/context/usd/Backend.hpp>
#include <isaacsim/context/usd/UsdContext.hpp>
#include <isaacsim/usd/ovstage/BlockingWait.hpp>
#include <isaacsim/usd/ovstage/RunAccess.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>

#include <IsaacSimTest.hpp>
#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

using namespace isaacsim::context::local;

namespace
{

namespace array = isaacsim::common::array;
namespace usd = isaacsim::context::usd;

using interfaces::Result;
using interfaces::Status;
using interfaces::StatusCode;
using interfaces::Unexpected;
using interfaces::Values;

/** @brief Run access that hands each write to a function, as a running simulation takes it. */
struct FunctionRunAccess final : isaacsim::usd::ovstage::IRunAccess
{
    using Write = std::function<Result<void>(const interfaces::Query&, std::string_view, const Values&)>;

    explicit FunctionRunAccess(Write write) : write(std::move(write))
    {
    }

    Result<void> writeInput(const interfaces::Query& paths,
                            std::string_view attribute,
                            const Values& values,
                            std::optional<interfaces::Timestamp> /*time*/) override
    {
        return write(paths, attribute, values);
    }

    /** @brief Takes each column as write() takes a single write, in order, stopping at the first refusal. */
    Result<void> writeInputBatch(const std::vector<interfaces::AttributeWrite>& writes,
                                 std::optional<interfaces::Timestamp> /*time*/) override
    {
        for (const auto& column : writes)
        {
            if (auto taken = write(column.paths, column.attribute, column.values); !taken)
            {
                return taken;
            }
        }
        return {};
    }

    Result<isaacsim::usd::ovstage::RunLease> acquire() override
    {
        return isaacsim::usd::ovstage::RunLease(nullptr, running);
    }

    Write write;
    /** @brief Whether leases report a run in progress. */
    bool running = false;
};

/** @brief Stands for the Python interpreter lock, which waitWithoutModelLock() releases around a wait. */
std::mutex g_modelLock;

/** @brief Blocking-wait hook that releases g_modelLock around the wait, as the Python bindings' hook does the GIL. */
void waitWithoutModelLock(void* state, void (*wait)(void* state))
{
    g_modelLock.unlock();
    wait(state);
    g_modelLock.lock();
}

/** @brief Installs waitWithoutModelLock() for one test and removes it, also on a failed check. */
struct ModelLockHook
{
    ModelLockHook()
    {
        REQUIRE(isaacsim::usd::ovstage::exchangeBlockingWaitHook(nullptr, &waitWithoutModelLock));
    }
    ~ModelLockHook()
    {
        isaacsim::usd::ovstage::exchangeBlockingWaitHook(&waitWithoutModelLock, nullptr);
    }
    ModelLockHook(const ModelLockHook&) = delete;
    ModelLockHook& operator=(const ModelLockHook&) = delete;
};

/** @brief Gets the only path of a one-prim query, as the helper reads each prim. */
std::string getPath(const interfaces::Query& query)
{
    return std::get<std::vector<std::string>>(interfaces::details::QueryAccess::predicates(query).front().operand).front();
}

/** @brief Values one prim reads, by path; a path without values is absent, and "/Broken" fails. */
std::function<Result<Values>(const interfaces::Query&)> makeReader(std::map<std::string, Values> rows)
{
    return [rows = std::move(rows)](const interfaces::Query& query) -> Result<Values>
    {
        const auto path = getPath(query);
        if (path == "/Broken")
        {
            return Unexpected(Status{ StatusCode::eInternalError, "broken", {} });
        }
        const auto found = rows.find(path);
        if (found == rows.end())
        {
            return Unexpected(interfaces::details::makeAbsent(
                path, interfaces::details::Absence::eAttribute, "No value at '" + path + "'"));
        }
        return found->second;
    };
}

Result<Values> notFound()
{
    return Unexpected(interfaces::details::makeAbsent("/Dome", interfaces::details::Absence::eAttribute, "No value"));
}

/** @brief An OpenUSD stage with two dome lights, a cube and a prim without a type, to resolve prims and schemas. */
std::shared_ptr<usd::UsdContext> makeStructure()
{
    auto stage = usd::makeUsdContext(usd::Backend::eOpenUsd);
    REQUIRE_UNARY(stage->create().hasValue());
    REQUIRE_UNARY(stage->definePrim(std::vector<std::string>{ "/Dome", "/Authored", "/Broken" }, "DomeLight").hasValue());
    REQUIRE_UNARY(stage->definePrim(std::vector<std::string>{ "/Cube" }, "Cube").hasValue());
    REQUIRE_UNARY(stage->definePrim(std::vector<std::string>{ "/Untyped" }, "").hasValue());
    return stage;
}

/** @brief An OVStage stage with the prims of makeStructure(), which stores only the attributes authored on them. */
std::shared_ptr<usd::UsdContext> makeOvStageStructure()
{
    auto stage = usd::makeUsdContext(usd::Backend::eOvStage);
    REQUIRE_UNARY(stage
                      ->create(interfaces::SerializedUsd{ ISAACSIM_TEST_STAGE_HEADER R"(def DomeLight "Dome"
{
}
def DomeLight "Authored"
{
}
def DomeLight "Broken"
{
}
def Cube "Cube"
{
}
)",
                                                          std::nullopt })
                      .hasValue());
    return stage;
}

/** @brief The prims of an OVStage structure that hold @p attribute. */
std::vector<std::string> holding(const usd::UsdContext& stage, std::string_view attribute)
{
    std::vector<std::string> prims;
    for (const auto* prim : { "/Dome", "/Authored", "/Broken", "/Cube" })
    {
        if (stage.read(std::vector<std::string>{ prim }, attribute))
        {
            prims.emplace_back(prim);
        }
    }
    return prims;
}

template <class Value>
StatusCode getStatusCode(const Result<Value>& result)
{
    REQUIRE_FALSE(result.hasValue());
    return result.getError().code;
}

Result<Values> complete(const usd::UsdContext& stage,
                        Result<Values> failed,
                        const std::vector<std::string>& paths,
                        std::string_view attribute,
                        std::map<std::string, Values> rows,
                        details::RowLayout layout)
{
    return details::readSchemaFallbacks(
        std::move(failed), interfaces::Query(paths), attribute, stage, stage, makeReader(std::move(rows)), layout);
}

Values makeFloats(const std::vector<float>& values, const std::vector<int64_t>& shape)
{
    return Values(array::Array(values).reshape(array::Shape(shape)));
}

std::vector<float> getFloats(const Result<Values>& values)
{
    REQUIRE_UNARY(values.hasValue());
    return std::get<array::Array>(values.getValue().getStorage()).flatten().get<std::vector<float>>();
}

/** @brief Structure of prims of given types, without applied schemas, that counts its reads. */
class CountingStructure : public interfaces::IData
{
public:
    explicit CountingStructure(std::map<std::string, std::string> types) : m_types(std::move(types))
    {
    }

    Result<Values> read(const interfaces::Query& paths,
                        std::string_view attribute,
                        std::optional<interfaces::Timestamp> time = std::nullopt) const override
    {
        static_cast<void>(time);
        ++reads;
        if (onRead)
        {
            onRead();
        }
        const auto selected = interfaces::details::QueryAccess::requirePathList(paths);
        REQUIRE_UNARY(selected.hasValue());
        if (attribute == "usd-schemas")
        {
            return Values(Values::NestedStringList(selected.getValue().size()));
        }
        Values::StringList rows;
        for (const auto& path : selected.getValue())
        {
            rows.push_back(attribute == "usd-path" ? path : m_types.at(path));
        }
        return Values(std::move(rows));
    }

    Result<void> write(const interfaces::Query& paths,
                       std::string_view attribute,
                       Values values,
                       std::optional<interfaces::Timestamp> time = std::nullopt) override
    {
        static_cast<void>(paths);
        static_cast<void>(attribute);
        static_cast<void>(values);
        static_cast<void>(time);
        return Unexpected(Status{ StatusCode::eNotSupported, "read only", {} });
    }

    mutable std::atomic<int> reads{ 0 };
    /** @brief Called on each read before it answers, to act while a lookup is in progress. */
    std::function<void()> onRead;

private:
    std::map<std::string, std::string> m_types;
};

std::vector<int64_t> getShape(const Result<Values>& values)
{
    REQUIRE_UNARY(values.hasValue());
    return std::get<array::Array>(values.getValue().getStorage()).shape().shape();
}

/** @brief Schemas that declare the same attributes, with their fallbacks as OpenUSD reads them, for every prim type. */
class DeclaredSchemas final : public interfaces::IPrim
{
public:
    explicit DeclaredSchemas(std::vector<interfaces::SchemaAttribute> declared) : m_declared(std::move(declared))
    {
    }

    Result<std::vector<interfaces::SchemaAttribute>> getSchemaAttributes(
        const std::string& /*typeName*/, const std::vector<std::string>& /*appliedSchemas*/) const override
    {
        return m_declared;
    }

    Result<std::vector<interfaces::VariantSets>> getVariantSets(const interfaces::Query& /*paths*/) const override
    {
        return _unsupported();
    }
    Result<std::vector<interfaces::VariantSelection>> getVariantSelection(const interfaces::Query& /*paths*/) const override
    {
        return _unsupported();
    }
    Result<void> setVariantSelection(const interfaces::Query& /*paths*/,
                                     const interfaces::VariantSelection& /*variants*/) override
    {
        return _unsupported();
    }
    Result<std::vector<bool>> applyApi(const interfaces::Query& /*paths*/,
                                       std::string_view /*schemaType*/,
                                       std::optional<std::string_view> /*instanceName*/) override
    {
        return _unsupported();
    }
    Result<std::vector<bool>> removeApi(const interfaces::Query& /*paths*/,
                                        std::string_view /*schemaType*/,
                                        std::optional<std::string_view> /*instanceName*/) override
    {
        return _unsupported();
    }
    Result<std::vector<bool>> isA(const interfaces::Query& /*paths*/, std::string_view /*schemaType*/) const override
    {
        return _unsupported();
    }
    Result<std::vector<bool>> hasApi(const interfaces::Query& /*paths*/,
                                     std::string_view /*schemaType*/,
                                     std::optional<std::string_view> /*instanceName*/) const override
    {
        return _unsupported();
    }
    Result<void> definePrim(const interfaces::Query& /*paths*/, std::string_view /*typeName*/) override
    {
        return _unsupported();
    }
    Result<void> removePrim(const interfaces::Query& /*paths*/) override
    {
        return _unsupported();
    }
    Result<void> movePrim(std::string_view /*from*/, std::string_view /*to*/) override
    {
        return _unsupported();
    }
    Result<void> createPrimAttribute(const interfaces::Query& /*paths*/,
                                     std::string_view /*attribute*/,
                                     std::string_view /*typeName*/) override
    {
        return _unsupported();
    }
    Result<void> removePrimAttribute(const interfaces::Query& /*paths*/, std::string_view /*attribute*/) override
    {
        return _unsupported();
    }
    Result<std::vector<interfaces::AttributeConnections>> getPrimAttributeConnections(
        const interfaces::Query& /*paths*/, std::string_view /*attribute*/) const override
    {
        return _unsupported();
    }
    Result<void> setPrimAttributeConnections(const interfaces::Query& /*paths*/,
                                             std::string_view /*attribute*/,
                                             const std::vector<interfaces::AttributeConnections>& /*sources*/) override
    {
        return _unsupported();
    }

private:
    static Unexpected _unsupported()
    {
        return Unexpected(Status{ StatusCode::eNotSupported, "Only schema attributes are declared", {} });
    }

    std::vector<interfaces::SchemaAttribute> m_declared;
};

} // namespace

TEST_SUITE("SchemaFallbacks")
{
    TEST_CASE("Prims without a value take their schema fallback, in the path order")
    {
        const auto stage = makeStructure();
        const std::vector<std::string> paths{ "/Dome", "/Authored", "/Dome" };

        SUBCASE("as a column")
        {
            const auto values = complete(*stage, notFound(), paths, "guideRadius",
                                         { { "/Authored", makeFloats({ 3 }, { 1, 1 }) } }, details::RowLayout::eStage);
            CHECK_EQ(getShape(values), std::vector<int64_t>{ 3, 1 });
            CHECK_EQ(getFloats(values), std::vector<float>{ 100000, 3, 100000 });
            CHECK_EQ(values.getValue().getTypeName(), std::optional<std::string>("float"));
        }
        SUBCASE("as one value per row")
        {
            const auto values = complete(*stage, notFound(), paths, "guideRadius",
                                         { { "/Authored", makeFloats({ 3 }, { 1 }) } }, details::RowLayout::eWorldState);
            CHECK_EQ(getShape(values), std::vector<int64_t>{ 3 });
            CHECK_EQ(getFloats(values), std::vector<float>{ 100000, 3, 100000 });
        }
        SUBCASE("refused, not converted, beside values read in another element type")
        {
            // A double that no float holds exactly, beside float fallbacks: converting either would change a value.
            auto doubles =
                Values(array::Array(std::vector<double>{ 0.1 }).reshape(array::Shape(std::vector<int64_t>{ 1, 1 })));
            details::rowTypeCounts().reset();
            const auto values = complete(
                *stage, notFound(), paths, "guideRadius", { { "/Authored", doubles } }, details::RowLayout::eStage);
            REQUIRE_FALSE(values.hasValue());
            CHECK_UNARY(interfaces::details::isIncompatibleRows(values.getError()));
            CHECK_EQ(values.getError().details.at("attribute"), interfaces::DetailValue(std::string("guideRadius")));
            CHECK_EQ(details::rowTypeCounts().stackRefusals.load(), size_t{ 1 });
        }
    }

    TEST_CASE("Array and text fallbacks keep their shape and kind")
    {
        const auto stage = makeStructure();
        const auto extent = complete(*stage, notFound(), { "/Cube" }, "extent", {}, details::RowLayout::eStage);
        CHECK_EQ(getShape(extent), std::vector<int64_t>{ 1, 2, 3 });
        CHECK_EQ(getFloats(extent), std::vector<float>{ -1, -1, -1, 1, 1, 1 });
        CHECK_EQ(extent.getValue().getTypeName(), std::optional<std::string>("float3_array"));

        const auto shaders =
            complete(*stage, notFound(), { "/Dome", "/Authored" }, "light:shaderId",
                     { { "/Authored", Values(Values::StringList{ "Custom" }) } }, details::RowLayout::eStage);
        REQUIRE_UNARY(shaders.hasValue());
        CHECK_EQ(
            std::get<Values::StringList>(shaders.getValue().getStorage()), Values::StringList{ "DomeLight", "Custom" });
        CHECK_EQ(shaders.getValue().getTypeName(), std::optional<std::string>("token"));
    }

    TEST_CASE("A numeric fallback takes the layout of a stored value of its type, in reads and in table rows")
    {
        const auto structure = makeStructure();
        // Fallbacks as OpenUSD reads them: components flattened, and half-precision values as 32-bit floats.
        const DeclaredSchemas schemas({
            { "weights", "float[]", array::Array(std::vector<float>{ 1, 2, 3 }) },
            { "brightness", "half", array::Array(1.5F) },
            { "frames", "matrix4d[]", array::Array(std::vector<double>{}).reshape(array::Shape({ 0, 0 })) },
            { "count", "uint64", array::Array(uint64_t{ 7 }) },
            { "counts", "uint64[]", array::Array(std::vector<uint64_t>{ 7, 8 }) },
        });
        struct Expected
        {
            std::string attribute;
            details::RowLayout layout;
            std::vector<int64_t> row;
            array::Dtype dtype;
        };
        const std::vector<Expected> cases{
            // A stage read keeps the components on a trailing axis, in the element type it stores.
            { "weights", details::RowLayout::eStage, { 3, 1 }, array::Dtype::Float32() },
            { "brightness", details::RowLayout::eStage, { 1 }, array::Dtype::Float16() },
            { "frames", details::RowLayout::eStage, { 0, 16 }, array::Dtype::Float64() },
            { "count", details::RowLayout::eStage, { 1 }, array::Dtype::UInt64() },
            { "counts", details::RowLayout::eStage, { 2, 1 }, array::Dtype::UInt64() },
            // A published read does too, but World State names no uint64 type, so those keep its layout.
            { "weights", details::RowLayout::ePublished, { 3, 1 }, array::Dtype::Float32() },
            { "brightness", details::RowLayout::ePublished, { 1 }, array::Dtype::Float16() },
            { "frames", details::RowLayout::ePublished, { 0, 16 }, array::Dtype::Float64() },
            { "count", details::RowLayout::ePublished, {}, array::Dtype::UInt64() },
            { "counts", details::RowLayout::ePublished, { 2 }, array::Dtype::UInt64() },
            // The World State service's layout keeps the fallback as OpenUSD reads it.
            { "weights", details::RowLayout::eWorldState, { 3 }, array::Dtype::Float32() },
            { "brightness", details::RowLayout::eWorldState, {}, array::Dtype::Float32() },
            { "frames", details::RowLayout::eWorldState, { 0, 0 }, array::Dtype::Float64() },
            { "count", details::RowLayout::eWorldState, {}, array::Dtype::UInt64() },
            { "counts", details::RowLayout::eWorldState, { 2 }, array::Dtype::UInt64() },
        };
        // Every layout keeps the values.
        const std::map<std::string, std::vector<double>> values{
            { "weights", { 1, 2, 3 } }, { "brightness", { 1.5 } }, { "frames", {} },
            { "count", { 7 } },         { "counts", { 7, 8 } },
        };
        const auto valuesOf = [](const array::Array& numbers)
        { return numbers.toDtype(array::Dtype::Float64()).flatten().get<std::vector<double>>(); };
        for (const auto& expected : cases)
        {
            const int layout = static_cast<int>(expected.layout);
            CAPTURE(expected.attribute);
            CAPTURE(layout);
            const auto read =
                details::readSchemaFallbacks(notFound(), interfaces::Query(std::vector<std::string>{ "/Cube" }),
                                             expected.attribute, *structure, schemas, makeReader({}), expected.layout);
            auto shape = expected.row;
            shape.insert(shape.begin(), 1);
            CHECK_EQ(getShape(read), shape);
            CHECK_EQ(std::get<array::Array>(read.getValue().getStorage()).dtype(), expected.dtype);
            CHECK_EQ(valuesOf(std::get<array::Array>(read.getValue().getStorage())), values.at(expected.attribute));

            interfaces::AttributeTable table;
            table.paths = { "/Cube" };
            table.columns.push_back(interfaces::AttributeColumn{ expected.attribute, { std::nullopt }, std::nullopt });
            const auto filled = details::fillSchemaFallbacks(table, interfaces::Query(table.paths), *structure, schemas,
                                                             expected.layout, details::TableChecks::eNone,
                                                             details::FilledTypes::eDeclared);
            REQUIRE_UNARY(filled.hasValue());
            const auto& row = filled.getValue().columns.front().rows.front();
            REQUIRE_UNARY(row.has_value());
            // A table row holds a single value as one element where the stage's layout gives it an axis.
            const bool single = expected.row.empty() && expected.layout != details::RowLayout::eWorldState;
            CHECK_EQ(row->shape().shape(), single ? std::vector<int64_t>{ 1 } : expected.row);
            CHECK_EQ(row->dtype(), expected.dtype);
            CHECK_EQ(valuesOf(*row), values.at(expected.attribute));
        }

        // The stored rows of a published column without a type name, as of prims that store different types, keep
        // World State's layout, and so does a fallback among them, in their element type.
        interfaces::AttributeTable mixed;
        mixed.paths = { "/Cube", "/Dome" };
        mixed.columns.push_back(interfaces::AttributeColumn{
            "weights", { std::nullopt, array::Array(std::vector<double>{ 4, 5, 6 }) }, std::nullopt });
        const auto filled = details::fillSchemaFallbacks(mixed, interfaces::Query(mixed.paths), *structure, schemas,
                                                         details::RowLayout::ePublished, details::TableChecks::eNone,
                                                         details::FilledTypes::eAuthored);
        REQUIRE_UNARY(filled.hasValue());
        const auto& row = filled.getValue().columns.front().rows.front();
        REQUIRE_UNARY(row.has_value());
        CHECK_EQ(row->shape().shape(), std::vector<int64_t>{ 3 });
        CHECK_EQ(row->dtype(), array::Dtype::Float64());
        CHECK_EQ(valuesOf(*row), values.at("weights"));
    }

    TEST_CASE("Reads that the fallbacks cannot complete keep their failure")
    {
        const auto stage = makeStructure();
        const auto keepsFailure = [&](Result<Values> failed, const std::vector<std::string>& paths,
                                      std::string_view attribute, std::map<std::string, Values> rows)
        {
            const std::string message = failed ? std::string() : failed.getError().message;
            const auto values =
                complete(*stage, std::move(failed), paths, attribute, std::move(rows), details::RowLayout::eStage);
            REQUIRE_FALSE(values.hasValue());
            CHECK_EQ(values.getError().message, message);
            return values.getError().code;
        };
        // Only an absent value takes a fallback, and never a structural attribute.
        CHECK_EQ(keepsFailure(
                     Unexpected(Status{ StatusCode::eInvalidArgument, "invalid", {} }), { "/Dome" }, "guideRadius", {}),
                 StatusCode::eInvalidArgument);
        CHECK_EQ(keepsFailure(notFound(), { "/Dome" }, "usd-children", {}), StatusCode::eInvalidArgument);
        // A missing prim, an attribute that no schema declares, and a prim whose schema has no such fallback.
        CHECK_EQ(keepsFailure(notFound(), { "/Dome", "/Missing" }, "guideRadius", {}), StatusCode::eInvalidArgument);
        CHECK_EQ(keepsFailure(notFound(), { "/Cube" }, "missing", {}), StatusCode::eInvalidArgument);
        CHECK_EQ(keepsFailure(notFound(), { "/Dome", "/Cube" }, "guideRadius", {}), StatusCode::eInvalidArgument);
        CHECK_EQ(keepsFailure(notFound(), { "/Untyped" }, "guideRadius", {}), StatusCode::eInvalidArgument);
        // A prim read that fails otherwise, and rows of another shape than the fallback's.
        CHECK_EQ(keepsFailure(notFound(), { "/Dome", "/Broken" }, "guideRadius", {}), StatusCode::eInvalidArgument);
        CHECK_EQ(keepsFailure(notFound(), { "/Dome", "/Authored" }, "guideRadius",
                              { { "/Authored", makeFloats({ 3, 4 }, { 1, 2 }) } }),
                 StatusCode::eInvalidArgument);
        // Text beside a numeric fallback is refused as rows of different types, naming the attribute.
        const auto kinds = complete(*stage, notFound(), { "/Dome", "/Authored" }, "guideRadius",
                                    { { "/Authored", Values(Values::StringList{ "3" }) } }, details::RowLayout::eStage);
        REQUIRE_FALSE(kinds.hasValue());
        CHECK_UNARY(interfaces::details::isIncompatibleRows(kinds.getError()));
        CHECK_EQ(kinds.getError().details.at("attribute"), interfaces::DetailValue(std::string("guideRadius")));
    }

    TEST_CASE("A lone prim that the failed read reports without the value takes its fallback without another read")
    {
        const auto stage = makeStructure();
        // The reader holds a value that the failed reads below deny, so a result tells whether the prim was read.
        size_t reads = 0;
        const auto reader = makeReader({ { "/Dome", makeFloats({ 7 }, { 1, 1 }) } });
        const auto readsCounted = [&](const interfaces::Query& prim)
        {
            ++reads;
            return reader(prim);
        };
        const auto completeLone = [&](interfaces::details::Absence absence, const std::vector<std::string>& paths)
        {
            reads = 0;
            return details::readSchemaFallbacks(
                Unexpected(interfaces::details::makeAbsent("/Dome", absence, "No value")), interfaces::Query(paths),
                "guideRadius", *stage, *stage, readsCounted, details::RowLayout::eStage);
        };
        const auto lone = completeLone(interfaces::details::Absence::eAttribute, { "/Dome" });
        CHECK_EQ(reads, size_t{ 0 });
        CHECK_EQ(getShape(lone), std::vector<int64_t>{ 1, 1 });
        CHECK_EQ(getFloats(lone), std::vector<float>{ 100000 });
        CHECK_EQ(lone.getValue().getTypeName(), std::optional<std::string>("float"));
        // A failure that does not tell that the prim lacks only the value, and several prims, are read prim by prim.
        const auto missingPrim = completeLone(interfaces::details::Absence::ePrim, { "/Dome" });
        CHECK_EQ(reads, size_t{ 1 });
        CHECK_EQ(getFloats(missingPrim), std::vector<float>{ 7 });
        const auto several = completeLone(interfaces::details::Absence::eAttribute, { "/Dome", "/Authored" });
        CHECK_EQ(reads, size_t{ 2 });
        CHECK_EQ(getFloats(several), std::vector<float>{ 7, 100000 });
        // A filter that selects one prim may have read other providers than its path reaches, so that prim is read.
        interfaces::Query cubes;
        cubes.in("usd-prim-type", { "Cube" });
        reads = 0;
        const auto filtered = details::readSchemaFallbacks(
            Unexpected(interfaces::details::makeAbsent("/Cube", interfaces::details::Absence::eAttribute, "No value")),
            cubes, "size", *stage, *stage, readsCounted, details::RowLayout::eStage);
        CHECK_EQ(reads, size_t{ 1 });
        CHECK_UNARY(filtered.hasValue());
    }

    TEST_CASE("Table fallbacks keep a table they cannot fill, or fail as a published table must")
    {
        const auto schemas = makeStructure();
        const auto structure = makeOvStageStructure();
        // A structure provider whose reads fail otherwise than as absent.
        struct UnavailableStructure final : interfaces::IData
        {
            Result<Values> read(const interfaces::Query& /*paths*/,
                                std::string_view /*attribute*/,
                                std::optional<interfaces::Timestamp> /*time*/) const override
            {
                return Unexpected(Status{ StatusCode::eUnavailable, "host unavailable", {} });
            }
            Result<void> write(const interfaces::Query& /*paths*/,
                               std::string_view /*attribute*/,
                               Values /*values*/,
                               std::optional<interfaces::Timestamp> /*time*/) override
            {
                return {};
            }
        } unavailable;
        const auto table = [](const std::vector<std::string>& paths, std::vector<std::string> attributes)
        {
            interfaces::AttributeTable read;
            read.paths = paths;
            for (auto& attribute : attributes)
            {
                read.columns.push_back(interfaces::AttributeColumn{
                    std::move(attribute), std::vector<std::optional<array::Array>>(paths.size()), {} });
            }
            return read;
        };
        const auto fill =
            [&](const interfaces::AttributeTable& read, const interfaces::IData& prims, details::TableChecks checks)
        {
            return details::fillSchemaFallbacks(read, interfaces::Query(read.paths), prims, *schemas,
                                                details::RowLayout::eStage, checks, details::FilledTypes::eAuthored);
        };
        const auto missing = table({ "/Dome", "/Missing" }, { "guideRadius" });
        const auto none = table({ "/Missing" }, {});
        const auto text = table({ "/Dome" }, { "light:shaderId" });
        // Kept as read, for a reader whose packing reports the rows that stay empty, as RemoteContext's batch does.
        for (const auto* read : { &missing, &none, &text })
        {
            const auto kept = fill(*read, *structure, details::TableChecks::eNone);
            REQUIRE_MESSAGE(kept.hasValue(), (kept ? std::string() : kept.getError().message));
            for (const auto& column : kept.getValue().columns)
            {
                CHECK(std::none_of(
                    column.rows.begin(), column.rows.end(), [](const auto& row) { return row.has_value(); }));
            }
        }
        const auto unfilled = fill(missing, unavailable, details::TableChecks::eNone);
        REQUIRE_UNARY(unfilled.hasValue());
        // Refused as a published table must be.
        const auto absentPrim = [](const Result<interfaces::AttributeTable>& result)
        {
            return !result.hasValue() &&
                   interfaces::details::getAbsence(result.getError()) == interfaces::details::Absence::ePrim;
        };
        CHECK_UNARY(absentPrim(fill(missing, *structure, details::TableChecks::eSelection)));
        CHECK_UNARY(absentPrim(fill(none, *structure, details::TableChecks::eSelection)));
        const auto refusedText = fill(text, *structure, details::TableChecks::eSelection);
        REQUIRE_FALSE(refusedText.hasValue());
        CHECK_EQ(refusedText.getError().code, StatusCode::eNotSupported);
        const auto failedRead = fill(missing, unavailable, details::TableChecks::eSelection);
        REQUIRE_FALSE(failedRead.hasValue());
        CHECK_EQ(failedRead.getError().code, StatusCode::eUnavailable);
    }

    TEST_CASE("A filled table row takes an authored row's type, or in an unnamed column its own if the caller asks")
    {
        const auto schemas = makeStructure();
        const auto structure = makeOvStageStructure();
        // "/Authored" holds an int where its schema declares a float, "/Dome" holds no value.
        const auto fill = [&](std::optional<std::string> typeName, details::FilledTypes filledTypes)
        {
            interfaces::AttributeTable read;
            read.paths = { "/Authored", "/Dome" };
            read.columns.push_back(interfaces::AttributeColumn{
                "guideRadius", { array::Array(std::vector<int32_t>{ 3 }), std::nullopt }, std::move(typeName) });
            auto filled =
                details::fillSchemaFallbacks(read, interfaces::Query(read.paths), *structure, *schemas,
                                             details::RowLayout::eStage, details::TableChecks::eSelection, filledTypes);
            REQUIRE_MESSAGE(filled.hasValue(), (filled ? std::string() : filled.getError().message));
            const auto& rows = filled.getValue().columns.front().rows;
            REQUIRE_UNARY(rows[1].has_value());
            CHECK_EQ(rows[1]->shape().shape(), std::vector<int64_t>{ 1 });
            CHECK_EQ(rows[1]->toDtype(array::Dtype::Float64()).get<std::vector<double>>(), std::vector<double>{ 100000 });
            return rows[1]->dtype();
        };
        // A column that packs into one array, or that names its type, converts the fallback to its rows' type.
        CHECK_EQ(fill(std::nullopt, details::FilledTypes::eAuthored), array::Dtype::Int32());
        CHECK_EQ(fill(std::string("int"), details::FilledTypes::eAuthored), array::Dtype::Int32());
        CHECK_EQ(fill(std::string("int"), details::FilledTypes::eDeclared), array::Dtype::Int32());
        // An unnamed column whose rows keep their own types gives the fallback the type the schema declares.
        CHECK_EQ(fill(std::nullopt, details::FilledTypes::eDeclared), array::Dtype::Float32());
    }

    TEST_CASE("Fallback declarations of several attributes are those a fallback read finds, from one read of the prims")
    {
        const auto stage = makeStructure();
        const std::vector<std::string> prims{ "/Dome", "/Cube", "/Untyped", "/Missing" };
        // The cube's schemas declare `primvars:displayColor` without a fallback; no schema declares `missing`.
        const std::vector<std::string> attributes{ "guideRadius", "extent",       "size",
                                                   "missing",     "inputs:color", "primvars:displayColor" };
        // Every selection of the prims, in their order: an attribute declares a fallback exactly when
        // readSchemaFallbacks() goes on to read the prims, or gives a lone prim its fallback without reading it again,
        // rather than returning the failed read at once.
        for (unsigned mask = 1; mask < (1U << prims.size()); ++mask)
        {
            std::vector<std::string> paths;
            for (size_t i = 0; i < prims.size(); ++i)
            {
                if ((mask & (1U << i)) != 0)
                {
                    paths.push_back(prims[i]);
                }
            }
            CAPTURE(mask);
            const auto declared =
                details::findFallbackDeclarations(interfaces::Query(paths), paths, attributes, *stage, *stage);
            // A missing prim fails the read of the prims.
            if (std::find(paths.begin(), paths.end(), "/Missing") != paths.end())
            {
                CHECK_FALSE(declared.has_value());
                continue;
            }
            REQUIRE(declared.has_value());
            REQUIRE_EQ(declared->size(), attributes.size());
            // Given the prims' types and applied schemas, as the stage reads them, each prim's declarations are found
            // alike.
            std::vector<std::string> types;
            std::vector<std::vector<std::string>> applied;
            for (const auto& path : paths)
            {
                const auto type = stage->read(interfaces::Query(path), "usd-prim-type");
                const auto schemas = stage->read(interfaces::Query(path), "usd-schemas");
                REQUIRE_UNARY(type.hasValue());
                REQUIRE_UNARY(schemas.hasValue());
                types.push_back(std::get<Values::StringList>(type.getValue().getStorage()).at(0));
                applied.push_back(std::get<Values::NestedStringList>(schemas.getValue().getStorage()).at(0));
            }
            CHECK_EQ(details::findFallbackDeclarations(types, applied, attributes, *stage), declared);
            for (size_t i = 0; i < attributes.size(); ++i)
            {
                bool readsPrims = false;
                const auto reader = makeReader({});
                const auto completed = details::readSchemaFallbacks(
                    notFound(), interfaces::Query(paths), attributes[i], *stage, *stage,
                    [&](const interfaces::Query& prim)
                    {
                        readsPrims = true;
                        return reader(prim);
                    },
                    details::RowLayout::eStage);
                CAPTURE(attributes[i]);
                CHECK_EQ((*declared)[i], readsPrims || completed.hasValue());
            }
        }
        // The query must select the expected prims, in their order.
        const std::vector<std::string> pair{ "/Dome", "/Cube" };
        CHECK_FALSE(details::findFallbackDeclarations(
            interfaces::Query(pair), { "/Cube", "/Dome" }, attributes, *stage, *stage));
        interfaces::Query cubes;
        cubes.in("usd-prim-type", { "Cube" });
        const auto filtered =
            details::findFallbackDeclarations(cubes, { "/Cube" }, { "size", "guideRadius" }, *stage, *stage);
        REQUIRE(filtered.has_value());
        CHECK_EQ(*filtered, std::vector<bool>{ true, false });
        CHECK_FALSE(details::findFallbackDeclarations(cubes, { "/Dome" }, { "size" }, *stage, *stage));

        // A fallback that an applied API schema declares, found from given schemas as from read ones.
        REQUIRE_UNARY(stage->applyApi(interfaces::Query("/Dome"), "ShapingAPI").hasValue());
        const std::vector<std::string> shaping{ "inputs:shaping:cone:angle", "size" };
        const auto readShaping =
            details::findFallbackDeclarations(interfaces::Query(pair), pair, shaping, *stage, *stage);
        REQUIRE(readShaping.has_value());
        CHECK_EQ(*readShaping, std::vector<bool>{ true, true });
        CHECK_EQ(details::findFallbackDeclarations({ "DomeLight", "Cube" }, { { "ShapingAPI" }, {} }, shaping, *stage),
                 readShaping);
        CHECK_EQ(details::findFallbackDeclarations({ "DomeLight", "Cube" }, { {}, {} }, shaping, *stage),
                 std::optional<std::vector<bool>>({ false, true }));
        // Types and applied schemas of different numbers of prims find nothing.
        CHECK_FALSE(details::findFallbackDeclarations({}, { { "ShapingAPI" } }, shaping, *stage).has_value());
        CHECK_FALSE(details::findFallbackDeclarations({ "DomeLight", "Cube" }, { {} }, shaping, *stage).has_value());

        CountingStructure structure({ { "/Dome", "DomeLight" }, { "/Cube", "Cube" } });
        const auto counted =
            details::findFallbackDeclarations(interfaces::Query(pair), pair, attributes, structure, *stage);
        REQUIRE(counted.has_value());
        CHECK_EQ(*counted, std::vector<bool>{ true, true, true, false, true, false });
        // The prims' types and their applied schemas, once for all attributes.
        CHECK_EQ(structure.reads.load(), 2);
    }

    TEST_CASE("A read that succeeded is returned as it is")
    {
        const auto stage = makeStructure();
        const auto values = complete(*stage, Result<Values>(makeFloats({ 5 }, { 1, 1 })), { "/Dome" }, "guideRadius",
                                     {}, details::RowLayout::eStage);
        CHECK_EQ(getFloats(values), std::vector<float>{ 5 });
    }

    TEST_CASE("A local context inspects the OpenUSD schema registry in both phases")
    {
        auto context = makeLocalContext();
        const auto inspect = [&]()
        {
            const auto attributes = context->getSchemaAttributes("DomeLight", { "ShapingAPI" });
            REQUIRE_UNARY(attributes.hasValue());
            const auto& definitions = attributes.getValue();
            const auto radius = std::find_if(definitions.begin(), definitions.end(),
                                             [](const auto& definition) { return definition.name == "guideRadius"; });
            REQUIRE_NE(radius, definitions.end());
            CHECK_EQ(radius->typeName, "float");
            CHECK_UNARY(std::any_of(definitions.begin(), definitions.end(),
                                    [](const auto& definition)
                                    { return definition.name == "inputs:shaping:cone:angle"; }));
            const auto applicable = context->canApplyApiSchema("Xform", "PhysicsRigidBodyAPI");
            REQUIRE_UNARY(applicable.hasValue());
            CHECK_UNARY(applicable.getValue());
        };
        inspect();
        REQUIRE_UNARY(context->create().hasValue());
        REQUIRE_UNARY(context->finalize().hasValue());
        inspect();
    }

    TEST_CASE("A local context agrees with OpenUSD on schema attributes, and hands out its own fallback arrays")
    {
        auto context = makeLocalContext();
        auto reference = usd::makeUsdContext(usd::Backend::eOpenUsd);
        const std::vector<std::string> shaping{ "ShapingAPI" };
        const auto radius = [](const std::vector<interfaces::SchemaAttribute>& attributes) -> const array::Array&
        {
            const auto found = std::find_if(attributes.begin(), attributes.end(),
                                            [](const auto& attribute) { return attribute.name == "guideRadius"; });
            REQUIRE_NE(found, attributes.end());
            REQUIRE_UNARY(found->fallback.has_value());
            return std::get<array::Array>(*found->fallback);
        };
        auto first = context->getSchemaAttributes("DomeLight", shaping);
        REQUIRE_UNARY(first.hasValue());
        const auto expected = reference->getSchemaAttributes("DomeLight", shaping);
        REQUIRE_UNARY(expected.hasValue());
        REQUIRE_EQ(first.getValue().size(), expected.getValue().size());
        for (size_t i = 0; i < first.getValue().size(); ++i)
        {
            CHECK_EQ(first.getValue()[i].name, expected.getValue()[i].name);
            CHECK_EQ(first.getValue()[i].typeName, expected.getValue()[i].typeName);
        }
        // Changing a returned fallback does not change what later lookups return.
        auto changed = radius(first.getValue());
        changed.set(array::Array(std::vector<float>{ 1 }).reshape(changed.shape()));
        const auto second = context->getSchemaAttributes("DomeLight", shaping);
        REQUIRE_UNARY(second.hasValue());
        CHECK_EQ(radius(second.getValue()).flatten().get<std::vector<float>>(), std::vector<float>{ 100000 });
        // A failed lookup fails the same way again.
        const auto unknown = context->getSchemaAttributes("NotAType", {});
        REQUIRE_FALSE(unknown.hasValue());
        const auto again = context->getSchemaAttributes("NotAType", {});
        REQUIRE_FALSE(again.hasValue());
        CHECK_EQ(again.getError().code, unknown.getError().code);
        CHECK_EQ(again.getError().message, unknown.getError().message);
    }

    TEST_CASE("Schema attributes are created on every prim that lacks them, or on none")
    {
        auto stage = makeStructure();
        const auto reader = makeReader({ { "/Authored", makeFloats({ 3 }, { 1, 1 }) } });
        // Creates on a fresh OVStage copy of the structure, which stores only the attributes created, and returns the
        // prims created on and the prims of the copy that then hold the attribute.
        const auto create = [&](const std::vector<std::string>& paths, std::string_view attribute)
        {
            auto target = makeOvStageStructure();
            auto created =
                details::createSchemaAttributes(interfaces::Query(paths), attribute, *stage, *stage, reader, *target);
            REQUIRE_UNARY(created.hasValue());
            return std::make_pair(created.getValue(), holding(*target, attribute));
        };
        const auto none = std::make_pair(std::vector<std::string>{}, std::vector<std::string>{});
        // Each prim that lacks the radius gets it once, declared without a value until the write that follows; the
        // authored prim keeps its value.
        CHECK_EQ(create({ "/Dome", "/Authored", "/Dome" }, "guideRadius"),
                 std::make_pair(std::vector<std::string>{ "/Dome" }, std::vector<std::string>{}));
        CHECK_EQ(create({ "/Authored" }, "guideRadius"), none);
        // Nothing is created when a lacking prim does not declare the attribute, whatever the path order, when a prim
        // read fails otherwise, when a prim is missing, or for an undeclared or structural attribute.
        CHECK_EQ(create({ "/Dome", "/Cube" }, "guideRadius"), none);
        CHECK_EQ(create({ "/Cube", "/Dome" }, "guideRadius"), none);
        CHECK_EQ(create({ "/Dome", "/Broken" }, "guideRadius"), none);
        CHECK_EQ(create({ "/Dome", "/Missing" }, "guideRadius"), none);
        CHECK_EQ(create({ "/Cube" }, "missing"), none);
        // A structural attribute is generated, so it reads on every prim; none is created.
        CHECK_UNARY(create({ "/Dome" }, "usd-children").first.empty());

        // A creation that fails removes the attributes created before it, and returns its error.
        auto target = usd::makeUsdContext(usd::Backend::eOvStage);
        REQUIRE_UNARY(target
                          ->create(interfaces::SerializedUsd{
                              ISAACSIM_TEST_STAGE_HEADER "def DomeLight \"Dome\"\n{\n}\n", std::nullopt })
                          .hasValue());
        const auto failed =
            details::createSchemaAttributes(interfaces::Query(std::vector<std::string>{ "/Dome", "/Authored" }),
                                            "guideRadius", *stage, *stage, makeReader({}), *target);
        CHECK_FALSE(failed.hasValue());
        CHECK_EQ(getStatusCode(target->read(std::vector<std::string>{ "/Dome" }, "guideRadius")),
                 StatusCode::eInvalidArgument);
    }

    TEST_CASE("The declared type is the one every prim's schemas give an attribute")
    {
        auto stage = makeStructure();
        const auto declared = [&](const std::vector<std::string>& paths, std::string_view attribute)
        { return details::declaredTypeName(interfaces::Query(paths), attribute, *stage, *stage); };
        CHECK_EQ(declared({ "/Dome", "/Authored" }, "guideRadius"), std::optional<std::string>("float"));
        CHECK_EQ(declared({ "/Dome" }, "inputs:color"), std::optional<std::string>("color3f"));
        // No type when a prim does not declare it, a prim is missing, or the attribute is structural.
        CHECK_FALSE(declared({ "/Dome", "/Cube" }, "guideRadius").has_value());
        CHECK_FALSE(declared({ "/Dome", "/Missing" }, "guideRadius").has_value());
        CHECK_FALSE(declared({ "/Cube" }, "missing").has_value());
        CHECK_FALSE(declared({ "/Dome" }, "usd-children").has_value());
    }

    TEST_CASE("Untyped values that hold the declared type are named with it, cached per generation")
    {
        auto stage = makeStructure();
        details::CreationTypes types;
        const auto name = [&](const std::vector<std::string>& paths, std::string_view attribute, const Values& values,
                              uint64_t generation)
        { return types.name(interfaces::Query(paths), attribute, values, *stage, *stage, generation); };
        const std::vector<std::string> domes{ "/Dome", "/Authored" };
        // One number per prim, as a scalar or one row each, is named and converted to the declared element.
        const auto named =
            name(domes, "guideRadius", Values(isaacsim::common::array::Array(std::vector<double>{ 5, 6 })), 1);
        REQUIRE_UNARY(named.has_value());
        CHECK_EQ(named->getTypeName(), std::optional<std::string>("float"));
        CHECK_EQ(getFloats(*named), std::vector<float>{ 5, 6 });
        CHECK_UNARY(name(domes, "guideRadius", makeFloats({ 5, 6 }, { 2, 1 }), 1).has_value());
        // Text is named; typed values, undeclared attributes, and numbers other than one value of the declared type
        // per prim, or a whole number of them for an array type, are not.
        const auto token = name({ "/Dome" }, "light:materialSyncMode", Values(Values::StringList{ "independent" }), 1);
        REQUIRE_UNARY(token.has_value());
        CHECK_EQ(token->getTypeName(), std::optional<std::string>("token"));
        CHECK_FALSE(name(domes, "guideRadius", makeFloats({ 1, 2, 3, 4, 5, 6 }, { 2, 3 }), 1).has_value());
        // Three numbers per prim are named with a vector type, which a run would otherwise store as an array of
        // numbers, and converted to the declared element like one number per prim.
        const auto doubles = array::Array(std::vector<double>{ 1, 0, 0, 0, 1, 0 }).reshape(array::Shape({ 2, 3 }));
        const auto color = name(domes, "inputs:color", Values(doubles), 1);
        REQUIRE_UNARY(color.has_value());
        CHECK_EQ(color->getTypeName(), std::optional<std::string>("color3f"));
        CHECK_EQ(getFloats(*color), std::vector<float>{ 1, 0, 0, 0, 1, 0 });
        CHECK_FALSE(name(domes, "inputs:color", makeFloats({ 1, 2, 3, 4 }, { 2, 2 }), 1).has_value());
        // A row of values of an array type is named whatever its rank, which a run otherwise refuses to create from.
        const auto colors = name({ "/Cube" }, "primvars:displayColor", makeFloats({ 1, 0, 0 }, { 1, 1, 3 }), 1);
        REQUIRE_UNARY(colors.has_value());
        CHECK_EQ(colors->getTypeName(), std::optional<std::string>("color3f_array"));
        CHECK_UNARY(name({ "/Cube" }, "primvars:displayColor", makeFloats({ 1, 0, 0, 0, 1, 0 }, { 1, 6 }), 1).has_value());
        CHECK_FALSE(name({ "/Cube" }, "primvars:displayColor", makeFloats({ 1, 0, 0, 0 }, { 1, 4 }), 1).has_value());
        // Several numbers per row are not named in a shape the type does not keep, such as a trailing unit axis or an
        // extra axis, nor with fewer rows than prims, which a run would otherwise broadcast to the others; one number
        // per row is, as one value for every prim.
        CHECK_FALSE(name(domes, "inputs:color", makeFloats({ 1, 0, 0, 0, 1, 0 }, { 2, 3, 1 }), 1).has_value());
        CHECK_FALSE(name({ "/Cube" }, "primvars:displayColor", makeFloats({ 1, 0, 0 }, { 1, 1, 1, 3 }), 1).has_value());
        CHECK_FALSE(name(domes, "inputs:color", makeFloats({ 1, 0, 0 }, { 1, 3 }), 1).has_value());
        CHECK_UNARY(name(domes, "guideRadius", makeFloats({ 5 }, { 1, 1 }), 1).has_value());
        auto typed = makeFloats({ 5 }, { 1, 1 });
        typed.setTypeName(std::string("float"));
        CHECK_FALSE(name({ "/Dome" }, "guideRadius", typed, 1).has_value());
        CHECK_FALSE(name({ "/Dome", "/Cube" }, "guideRadius", makeFloats({ 5, 6 }, { 2, 1 }), 1).has_value());
        // Values that cannot hold the declared type are not named.
        CHECK_FALSE(name({ "/Dome" }, "guideRadius", Values(Values::StringList{ "5" }), 1).has_value());
        // A new generation finds the declarations again; the same one keeps them.
        CHECK_UNARY(name(domes, "guideRadius", makeFloats({ 5, 6 }, { 2, 1 }), 2).has_value());
    }

    TEST_CASE("Creation types are cached per generation, absent ones too, and prims of different types name none")
    {
        auto schemas = makeStructure();
        // PointInstancer declares its scales float3[], SkelAnimation half3[].
        CountingStructure structure(
            { { "/Dome", "DomeLight" }, { "/Instancer", "PointInstancer" }, { "/Animation", "SkelAnimation" } });
        const auto query = [](std::vector<std::string> paths) { return interfaces::Query(std::move(paths)); };
        CHECK_EQ(details::declaredTypeName(query({ "/Instancer" }), "scales", structure, *schemas),
                 std::optional<std::string>("float3_array"));
        CHECK_EQ(details::declaredTypeName(query({ "/Animation" }), "scales", structure, *schemas),
                 std::optional<std::string>("half3_array"));
        CHECK_FALSE(
            details::declaredTypeName(query({ "/Instancer", "/Animation" }), "scales", structure, *schemas).has_value());

        details::CreationTypes types;
        const auto one = makeFloats({ 5 }, { 1, 1 });
        const auto two = makeFloats({ 1, 2 }, { 2, 1 });
        // A miss reads the structure, and a hit of the same prims and attribute does not.
        const auto beforeMiss = structure.reads.load();
        REQUIRE_UNARY(types.name(query({ "/Dome" }), "guideRadius", one, structure, *schemas, 1).has_value());
        const auto afterMiss = structure.reads.load();
        CHECK_GT(afterMiss, beforeMiss);
        REQUIRE_UNARY(types.name(query({ "/Dome" }), "guideRadius", one, structure, *schemas, 1).has_value());
        CHECK_EQ(structure.reads.load(), afterMiss);
        // An absent declaration is cached too.
        CHECK_FALSE(types.name(query({ "/Instancer", "/Animation" }), "scales", two, structure, *schemas, 1).has_value());
        const auto afterAbsent = structure.reads.load();
        CHECK_FALSE(types.name(query({ "/Instancer", "/Animation" }), "scales", two, structure, *schemas, 1).has_value());
        CHECK_EQ(structure.reads.load(), afterAbsent);
        // A new generation finds the declarations again.
        REQUIRE_UNARY(types.name(query({ "/Dome" }), "guideRadius", one, structure, *schemas, 2).has_value());
        CHECK_GT(structure.reads.load(), afterAbsent);

        // A declaration found for a generation that a newer one replaced meanwhile is not kept for the newer one.
        details::CreationTypes replaced;
        CountingStructure racing({ { "/Dome", "DomeLight" }, { "/Other", "DomeLight" } });
        bool reentered = false;
        racing.onRead = [&]()
        {
            if (!reentered)
            {
                reentered = true;
                static_cast<void>(replaced.name(query({ "/Other" }), "guideRadius", one, racing, *schemas, 2));
            }
        };
        REQUIRE_UNARY(replaced.name(query({ "/Dome" }), "guideRadius", one, racing, *schemas, 1).has_value());
        racing.onRead = nullptr;
        const auto beforeNewer = racing.reads.load();
        REQUIRE_UNARY(replaced.name(query({ "/Dome" }), "guideRadius", one, racing, *schemas, 2).has_value());
        CHECK_GT(racing.reads.load(), beforeNewer);
    }

    TEST_CASE("A write during a run names the declared type, and is written as given when the typed write is refused")
    {
        auto context = makeLocalContext();
        REQUIRE_UNARY(context
                          ->create(interfaces::SerializedUsd{
                              ISAACSIM_TEST_STAGE_HEADER "def DomeLight \"Dome\"\n{\n}\n", std::nullopt })
                          .hasValue());
        REQUIRE_UNARY(context->finalize().hasValue());
        auto state = isaacsim::usd::ovstage::WorldState::create(context->getStageId());
        REQUIRE_UNARY(state.hasValue());
        // A run that refuses typed values with a chosen code, and records the type each write names.
        std::vector<std::optional<std::string>> seen;
        StatusCode typedRefusal = StatusCode::eInvalidArgument;
        bool mutationStarted = false;
        auto registered = isaacsim::usd::ovstage::registerRunAccess(
            *state.getValue(),
            std::make_shared<FunctionRunAccess>(
                [&](const interfaces::Query&, std::string_view, const Values& values) -> Result<void>
                {
                    seen.push_back(values.getTypeName());
                    if (values.getTypeName())
                    {
                        Status refused{ typedRefusal, "refused typed", {} };
                        if (mutationStarted)
                        {
                            refused.details.emplace("mutation_started", true);
                        }
                        return Unexpected(std::move(refused));
                    }
                    return {};
                }),
            nullptr);
        REQUIRE_UNARY(registered.hasValue());
        REQUIRE_UNARY(state.getValue()->beginExclusiveUse().hasValue());
        const std::vector<std::string> dome{ "/Dome" };
        const std::vector<std::optional<std::string>> typedThenGiven{ std::string("float"), std::nullopt };
        // Refused as invalid, as a prim stores another type, the values are written as given.
        seen.clear();
        CHECK_UNARY(context->write(dome, "guideRadius", makeFloats({ 5 }, { 1, 1 })).hasValue());
        CHECK_EQ(seen, typedThenGiven);
        // Another refusal is the write's failure.
        for (const auto refusal : { StatusCode::eWriteConflict, StatusCode::eNotFound })
        {
            seen.clear();
            typedRefusal = refusal;
            CHECK_EQ(getStatusCode(context->write(dome, "guideRadius", makeFloats({ 5 }, { 1, 1 }))), refusal);
            CHECK_EQ(seen.size(), 1);
        }
        // Refused as invalid after it began storing changes, the write is not retried.
        seen.clear();
        typedRefusal = StatusCode::eInvalidArgument;
        mutationStarted = true;
        CHECK_EQ(getStatusCode(context->write(dome, "guideRadius", makeFloats({ 5 }, { 1, 1 }))),
                 StatusCode::eInvalidArgument);
        CHECK_EQ(seen, std::vector<std::optional<std::string>>{ std::string("float") });
        mutationStarted = false;
        // Values that cannot hold the declared type are written as given at once.
        seen.clear();
        CHECK_UNARY(context->write(dome, "guideRadius", makeFloats({ 5, 6 }, { 1, 2 })).hasValue());
        CHECK_EQ(seen, std::vector<std::optional<std::string>>{ std::nullopt });
        state.getValue()->endExclusiveUse();
    }

    TEST_CASE("A write during a run does not hold the context while the run waits for a publication")
    {
        enum class Call
        {
            eWrite,
            eRunningWrite,
            eRunningBatch,
        };
        Call call = Call::eWrite;
        SUBCASE("a write")
        {
            call = Call::eWrite;
        }
        SUBCASE("a write during a run")
        {
            call = Call::eRunningWrite;
        }
        SUBCASE("a batch during a run")
        {
            call = Call::eRunningBatch;
        }
        // A writer from Python waits for the publication without the interpreter lock, which a thread that takes the
        // context exclusively may hold while the publication needs it. The thread here lets the publication end only
        // once it has taken the context exclusively, so a writer that kept the context while it waits never returns.
        using namespace std::chrono_literals;
        auto context = makeLocalContext();
        REQUIRE_UNARY(context
                          ->create(interfaces::SerializedUsd{
                              ISAACSIM_TEST_STAGE_HEADER "def DomeLight \"Dome\"\n{\n}\n", std::nullopt })
                          .hasValue());
        REQUIRE_UNARY(context->finalize().hasValue());
        auto state = isaacsim::usd::ovstage::WorldState::create(context->getStageId());
        REQUIRE_UNARY(state.hasValue());
        std::mutex mutex;
        std::condition_variable changed;
        bool waiting = false;
        bool published = false;
        auto access = std::make_shared<FunctionRunAccess>(
            [&](const interfaces::Query&, std::string_view, const Values&) -> Result<void>
            {
                {
                    std::lock_guard<std::mutex> lock(mutex);
                    waiting = true;
                }
                changed.notify_all();
                // As a simulation waits for a publication in progress.
                isaacsim::usd::ovstage::blockingWait(
                    [&]
                    {
                        std::unique_lock<std::mutex> lock(mutex);
                        changed.wait(lock, [&] { return published; });
                    });
                return {};
            });
        access->running = call == Call::eRunningBatch || call == Call::eRunningWrite;
        auto registered = isaacsim::usd::ovstage::registerRunAccess(*state.getValue(), access, nullptr);
        REQUIRE_UNARY(registered.hasValue());
        REQUIRE_UNARY(state.getValue()->beginExclusiveUse().hasValue());
        const ModelLockHook hook;
        auto writing = std::async(std::launch::async,
                                  [&]
                                  {
                                      const std::lock_guard<std::mutex> holds(g_modelLock);
                                      const interfaces::Query dome(std::vector<std::string>{ "/Dome" });
                                      const auto radius = makeFloats({ 5 }, { 1, 1 });
                                      switch (call)
                                      {
                                      // Batches of two columns, as a batch of one is its single write.
                                      case Call::eRunningBatch:
                                          return context->writeBatch({ { dome, "guideRadius", radius },
                                                                       { dome, "inputs:intensity", radius } });
                                      case Call::eWrite:
                                      case Call::eRunningWrite:
                                          break;
                                      }
                                      return context->write(dome, "guideRadius", radius);
                                  });
        auto closing = std::async(std::launch::async,
                                  [&]() -> bool
                                  {
                                      {
                                          std::unique_lock<std::mutex> lock(mutex);
                                          if (!changed.wait_for(lock, 10s, [&] { return waiting; }))
                                          {
                                              return false;
                                          }
                                      }
                                      // The writer waits without the interpreter lock.
                                      {
                                          const std::lock_guard<std::mutex> taken(g_modelLock);
                                      }
                                      // Closing during the run may be refused; it only has to take the context.
                                      static_cast<void>(context->close());
                                      {
                                          std::lock_guard<std::mutex> lock(mutex);
                                          published = true;
                                      }
                                      changed.notify_all();
                                      return true;
                                  });
        const bool closedInTime = closing.wait_for(20s) == std::future_status::ready;
        if (!closedInTime)
        {
            // End the publication, so the writer returns, releases the context and lets the close finish.
            {
                std::lock_guard<std::mutex> lock(mutex);
                published = true;
            }
            changed.notify_all();
        }
        CHECK_UNARY(closedInTime);
        CHECK_UNARY(closing.get());
        const auto written = writing.get();
        CHECK_MESSAGE(written.hasValue(), (written ? "" : written.getError().message));
        state.getValue()->endExclusiveUse();
    }

    TEST_CASE("Each prim of a query reports its applied schemas and whether its schemas declare an attribute")
    {
        auto schemas = makeStructure();
        auto structure = makeOvStageStructure();
        const auto found =
            details::findSchemaDeclarations(interfaces::Query(std::vector<std::string>{ "/Cube", "/Dome", "/Dome" }),
                                            "guideRadius", *structure, *schemas);
        REQUIRE_UNARY(found.hasValue());
        CHECK_EQ(found.getValue().prims, std::vector<std::string>{ "/Cube", "/Dome", "/Dome" });
        CHECK_EQ(found.getValue().declared, std::vector<bool>{ false, true, true });
        REQUIRE_EQ(found.getValue().appliedSchemas.size(), 3);
        // A missing prim fails as the read of it does.
        const auto missing = details::findSchemaDeclarations(
            interfaces::Query(std::vector<std::string>{ "/Dome", "/Missing" }), "guideRadius", *structure, *schemas);
        REQUIRE_FALSE(missing.hasValue());
        CHECK_EQ(interfaces::details::getAbsence(missing.getError()), interfaces::details::Absence::ePrim);
        // A provider that, as World State, stores no type or schemas for a typeless prim reports that absence first in
        // a read of several prims; the typeless prim reads as untyped, and a missing one still fails.
        struct TypelessStructure final : interfaces::IData
        {
            Result<Values> read(const interfaces::Query& paths,
                                std::string_view /*attribute*/,
                                std::optional<interfaces::Timestamp> /*time*/) const override
            {
                for (const auto& path : *interfaces::details::QueryAccess::pathList(paths))
                {
                    if (path != "/Typed")
                    {
                        return Unexpected(interfaces::details::makeAbsent(path,
                                                                          path == "/Typeless" ?
                                                                              interfaces::details::Absence::eAttribute :
                                                                              interfaces::details::Absence::ePrim,
                                                                          "absent"));
                    }
                }
                return Values(Values::StringList(interfaces::details::QueryAccess::pathList(paths)->size(), "Cube"));
            }
            Result<void> write(const interfaces::Query& /*paths*/,
                               std::string_view /*attribute*/,
                               Values /*values*/,
                               std::optional<interfaces::Timestamp> /*time*/) override
            {
                return {};
            }
        } typeless;
        const auto untyped = details::findSchemaDeclarations(
            interfaces::Query(std::vector<std::string>{ "/Typeless" }), "guideRadius", typeless, *schemas);
        REQUIRE_UNARY(untyped.hasValue());
        CHECK_EQ(untyped.getValue().declared, std::vector<bool>{ false });
        const auto lost = details::findSchemaDeclarations(
            interfaces::Query(std::vector<std::string>{ "/Typeless", "/Missing" }), "guideRadius", typeless, *schemas);
        REQUIRE_FALSE(lost.hasValue());
        CHECK_EQ(interfaces::details::getAbsence(lost.getError()), interfaces::details::Absence::ePrim);
        // Each prim reports the API schemas that OVStage lists for it, its type's built-in ones included, in name
        // order; the applied ones declare their attributes.
        auto applied = usd::makeUsdContext(usd::Backend::eOvStage);
        REQUIRE_UNARY(applied
                          ->create(interfaces::SerializedUsd{
                              ISAACSIM_TEST_STAGE_HEADER
                              R"(def DomeLight "Shaped" (prepend apiSchemas = ["ShapingAPI", "ShadowAPI"])
{
}
def DomeLight "Plain"
{
}
def "Bare" (prepend apiSchemas = ["ShapingAPI"])
{
}
)",
                              std::nullopt })
                          .hasValue());
        // A typeless prim's applied API schemas declare their attributes, but not those of the stand-in type.
        for (const auto& [attribute, declared] : std::vector<std::pair<std::string, bool>>{
                 { "inputs:shaping:cone:softness", true }, { "guideRadius", false }, { "visibility", false } })
        {
            CAPTURE(attribute);
            const auto bare = details::findSchemaDeclarations(
                interfaces::Query(std::vector<std::string>{ "/Bare" }), attribute, *applied, *schemas);
            REQUIRE_UNARY(bare.hasValue());
            CHECK_EQ(bare.getValue().declared, std::vector<bool>{ declared });
        }
        const auto shaped =
            details::findSchemaDeclarations(interfaces::Query(std::vector<std::string>{ "/Plain", "/Shaped" }),
                                            "inputs:shaping:cone:softness", *applied, *schemas);
        REQUIRE_UNARY(shaped.hasValue());
        CHECK_EQ(shaped.getValue().prims, std::vector<std::string>{ "/Plain", "/Shaped" });
        CHECK_EQ(shaped.getValue().declared, std::vector<bool>{ false, true });
        REQUIRE_EQ(shaped.getValue().appliedSchemas.size(), 2);
        const auto& plain = shaped.getValue().appliedSchemas[0];
        CHECK(std::find(plain.begin(), plain.end(), "ShapingAPI") == plain.end());
        auto expected = plain;
        expected.insert(expected.end(), { "ShadowAPI", "ShapingAPI" });
        std::sort(expected.begin(), expected.end());
        CHECK_EQ(shaped.getValue().appliedSchemas[1], expected);
    }

    TEST_CASE("Removing created schema attributes reaches every prim, whether or not one removal fails")
    {
        auto target = makeOvStageStructure();
        REQUIRE_UNARY(
            target->createPrimAttribute(std::vector<std::string>{ "/Authored" }, "guideRadius", "float").hasValue());
        // The dome holds no radius, so its removal fails; the authored prim's is still removed.
        details::removeSchemaAttributes({ "/Dome", "/Authored" }, "guideRadius", *target);
        CHECK_UNARY(holding(*target, "guideRadius").empty());
    }

    TEST_CASE("A created schema attribute reads its fallback until it is written")
    {
        auto context = makeLocalContext();
        REQUIRE_UNARY(context
                          ->create(interfaces::SerializedUsd{
                              ISAACSIM_TEST_STAGE_HEADER "def DomeLight \"Dome\"\n{\n}\n", std::nullopt })
                          .hasValue());
        REQUIRE_UNARY(context->finalize().hasValue());
        const std::vector<std::string> dome{ "/Dome" };
        REQUIRE_UNARY(context->createPrimAttribute(dome, "guideRadius", "float").hasValue());
        CHECK_EQ(getFloats(context->read(dome, "guideRadius")), std::vector<float>{ 100000 });
        // A write of the wrong shape fails and leaves the fallback; one of the declared type is read back.
        CHECK_FALSE(context->write(dome, "guideRadius", makeFloats({ 1, 2 }, { 1, 2 })).hasValue());
        CHECK_EQ(getFloats(context->read(dome, "guideRadius")), std::vector<float>{ 100000 });
        REQUIRE_UNARY(context->write(dome, "guideRadius", makeFloats({ 5 }, { 1, 1 })).hasValue());
        CHECK_EQ(getFloats(context->read(dome, "guideRadius")), std::vector<float>{ 5 });
        // Removing it reads the fallback again.
        REQUIRE_UNARY(context->removePrimAttribute(dome, "guideRadius").hasValue());
        CHECK_EQ(getFloats(context->read(dome, "guideRadius")), std::vector<float>{ 100000 });
    }

    // A smoke test: it runs the interleavings that the context's OVStage lock orders, but too briefly to fail reliably
    // without the lock.
    TEST_CASE("Concurrent operations around writes that create schema attributes and fail leave the fallbacks")
    {
        auto context = makeLocalContext();
        REQUIRE_UNARY(context
                          ->create(interfaces::SerializedUsd{ ISAACSIM_TEST_STAGE_HEADER R"(def DomeLight "Dome"
{
}
def DomeLight "Second"
{
}
def DomeLight "Third"
{
}
def Cube "Cube"
{
}
)",
                                                              std::nullopt })
                          .hasValue());
        REQUIRE_UNARY(context->finalize().hasValue());
        constexpr int kIterations = 500;
        std::atomic<int> wrongValues{ 0 };
        // One thread keeps writing values of the wrong shape, which creates the radius and removes it again.
        std::thread failing(
            [&]()
            {
                for (int i = 0; i < kIterations; ++i)
                {
                    static_cast<void>(context->write(std::vector<std::string>{ "/Dome", "/Second" }, "guideRadius",
                                                     makeFloats({ 1, 2, 3 }, { 1, 3 })));
                }
            });
        // Meanwhile this thread writes and reads back another dome's radius, and changes another prim's attributes.
        for (int i = 0; i < kIterations; ++i)
        {
            const auto value = static_cast<float>(i);
            if (context->write(std::vector<std::string>{ "/Third" }, "guideRadius", makeFloats({ value }, { 1, 1 })))
            {
                const auto read = context->read(std::vector<std::string>{ "/Third" }, "guideRadius");
                if (!read || getFloats(read) != std::vector<float>{ value })
                {
                    ++wrongValues;
                }
            }
            // The domes that the other thread writes still read their fallbacks.
            const auto fallbacks = context->read(std::vector<std::string>{ "/Dome", "/Second" }, "guideRadius");
            if (!fallbacks || getFloats(fallbacks) != std::vector<float>{ 100000, 100000 })
            {
                ++wrongValues;
            }
            static_cast<void>(context->createPrimAttribute(std::vector<std::string>{ "/Cube" }, "custom:x", "float"));
            static_cast<void>(context->removePrimAttribute(std::vector<std::string>{ "/Cube" }, "custom:x"));
        }
        failing.join();
        CHECK_EQ(wrongValues.load(), 0);
        CHECK_EQ(getFloats(context->read(std::vector<std::string>{ "/Dome", "/Second" }, "guideRadius")),
                 std::vector<float>{ 100000, 100000 });
    }

    TEST_CASE("A simulating context reads and writes the unauthored attributes of applied API schemas")
    {
        auto context = makeLocalContext();
        // OVStage lists the bare multiple-apply CollectionAPI and schemas that OpenUSD does not know for these lights.
        REQUIRE_UNARY(context
                          ->create(interfaces::SerializedUsd{
                              ISAACSIM_TEST_STAGE_HEADER
                              R"(def DomeLight "Dome" (prepend apiSchemas = ["ShapingAPI", "CollectionAPI:custom"])
{
}
def DomeLight "Second"
{
}
def DomeLight "Third"
{
}
def DomeLight "Authored"
{
    float guideRadius = 3
}
def SphereLight "Sphere"
{
}
def Cube "Cube"
{
}
)",
                              std::nullopt })
                          .hasValue());
        REQUIRE_UNARY(context->finalize().hasValue());
        const std::vector<std::string> dome{ "/Dome" };
        CHECK_EQ(getFloats(context->read(dome, "inputs:shaping:cone:softness")), std::vector<float>{ 0 });
        auto rule = context->read(dome, "collection:custom:expansionRule");
        REQUIRE_UNARY(rule.hasValue());
        CHECK_EQ(std::get<Values::StringList>(rule.getValue().getStorage()), Values::StringList{ "expandPrims" });
        // Prims of different types take their own fallbacks.
        auto shaders = context->read(std::vector<std::string>{ "/Dome", "/Sphere", "/Dome" }, "light:shaderId");
        REQUIRE_UNARY(shaders.hasValue());
        CHECK_EQ(std::get<Values::StringList>(shaders.getValue().getStorage()),
                 Values::StringList{ "DomeLight", "SphereLight", "DomeLight" });

        // A write that fails leaves no attribute behind, so the fallbacks and the authored value are still read:
        // values of the wrong shape, created on several prims then removed, and a prim whose schemas do not declare
        // the attribute, in either order.
        const std::vector<std::string> radii{ "/Dome", "/Authored", "/Second" };
        const auto keepsFallback = [&](const std::vector<std::string>& paths, const std::string& attribute,
                                       const Values& values, const std::vector<std::string>& readPaths,
                                       const std::vector<float>& expected)
        {
            CHECK_FALSE(context->write(paths, attribute, values).hasValue());
            CHECK_EQ(getFloats(context->read(readPaths, attribute)), expected);
        };
        keepsFallback(radii, "guideRadius", makeFloats({ 1, 2, 3, 4, 5, 6 }, { 3, 2 }), radii,
                      std::vector<float>{ 100000, 3, 100000 });
        keepsFallback({ "/Dome", "/Cube" }, "guideRadius", makeFloats({ 5 }, { 1, 1 }), radii,
                      std::vector<float>{ 100000, 3, 100000 });
        keepsFallback({ "/Cube", "/Dome" }, "guideRadius", makeFloats({ 5 }, { 1, 1 }), radii,
                      std::vector<float>{ 100000, 3, 100000 });
        keepsFallback({ "/Dome", "/Sphere" }, "inputs:shaping:cone:softness", makeFloats({ 0.5F }, { 1, 1 }), dome,
                      std::vector<float>{ 0 });
        keepsFallback({ "/Sphere", "/Dome" }, "inputs:shaping:cone:softness", makeFloats({ 0.5F }, { 1, 1 }), dome,
                      std::vector<float>{ 0 });

        // A write to prims that have the attribute and prims that lack it, in either order, stores every value.
        REQUIRE_UNARY(context
                          ->write(std::vector<std::string>{ "/Authored", "/Second" }, "guideRadius",
                                  makeFloats({ 7, 8 }, { 2, 1 }))
                          .hasValue());
        REQUIRE_UNARY(context
                          ->write(std::vector<std::string>{ "/Third", "/Authored" }, "guideRadius",
                                  makeFloats({ 9, 10 }, { 2, 1 }))
                          .hasValue());
        CHECK_EQ(getFloats(context->read(std::vector<std::string>{ "/Authored", "/Second", "/Third" }, "guideRadius")),
                 std::vector<float>{ 10, 8, 9 });

        // A write creates the unauthored attribute with its declared type, and reads it back.
        REQUIRE_UNARY(context->write(dome, "inputs:shaping:cone:softness", makeFloats({ 0.5F }, { 1, 1 })).hasValue());
        CHECK_EQ(getFloats(context->read(dome, "inputs:shaping:cone:softness")), std::vector<float>{ 0.5F });
        REQUIRE_UNARY(context->write(dome, "guideRadius", makeFloats({ 5 }, { 1, 1 })).hasValue());
        CHECK_EQ(getFloats(context->read(dome, "guideRadius")), std::vector<float>{ 5 });
        // An attribute that no schema declares still cannot be written.
        CHECK_FALSE(context->write(dome, "missing", makeFloats({ 1 }, { 1, 1 })).hasValue());
    }
}

TEST_SUITE("SchemaFallbacks.TypeNames")
{
    TEST_CASE("A USD value type name is spelled as Values names it, arrays with an _array suffix")
    {
        CHECK_EQ(details::toValuesTypeName("float3"), "float3");
        CHECK_EQ(details::toValuesTypeName("float3[]"), "float3_array");
        CHECK_EQ(details::toValuesTypeName("token[]"), "token_array");
        CHECK_EQ(details::toValuesTypeName("[]"), "[]");
        CHECK_EQ(details::toValuesTypeName(""), "");
    }

    TEST_CASE("A row type check fails closed: structure, listing and read failures propagate, and filters keep their prims")
    {
        const auto schemas = makeStructure();
        // Prims by name, read through a structure whose reads a case can fail or change.
        struct ScriptedStructure final : interfaces::IData
        {
            Result<Values> read(const interfaces::Query& paths,
                                std::string_view attribute,
                                std::optional<interfaces::Timestamp> /*time*/ = std::nullopt) const override
            {
                const auto* listed = interfaces::details::QueryAccess::pathList(paths);
                const auto prims = listed ? *listed : selection;
                if (attribute == "usd-path")
                {
                    return listing ? *listing : Result<Values>(Values(prims));
                }
                if (attribute == "usd-schemas")
                {
                    if (schemasFailure)
                    {
                        return Unexpected(*schemasFailure);
                    }
                    return Values(Values::NestedStringList(prims.size()));
                }
                Values::StringList types;
                for (const auto& prim : prims)
                {
                    types.push_back(prim.substr(0, 2) == "/L" ? "DistantLight" :
                                    prim.substr(0, 2) == "/S" ? "Sphere" :
                                    prim.substr(0, 2) == "/U" ? "NoSuchType" :
                                                                "Xform");
                }
                return Values(std::move(types));
            }
            Result<void> write(const interfaces::Query& /*paths*/,
                               std::string_view /*attribute*/,
                               Values /*values*/,
                               std::optional<interfaces::Timestamp> /*time*/ = std::nullopt) override
            {
                return Unexpected(Status{ StatusCode::eNotSupported, "read only", {} });
            }
            std::vector<std::string> selection;
            std::optional<Result<Values>> listing;
            std::optional<Status> schemasFailure;
        };
        const auto ints = [](std::vector<int32_t> numbers)
        {
            const auto rows = static_cast<int64_t>(numbers.size());
            return Values(array::Array(std::move(numbers)).reshape(array::Shape({ rows, 1 })));
        };
        // The light's float fallback read as int bits beside /X's int, as one dense read gives it.
        const auto wrong = ints({ 3, 1057467924 });
        const auto doubles = Values(array::Array(std::vector<double>{ 1, 2 }).reshape(array::Shape({ 2, 1 })));
        // A filter read again by its listed prims gives these rows, or this failure.
        std::map<std::vector<std::string>, Result<Values>> again{ { { "/X", "/L" }, wrong },
                                                                  { { "/X", "/U" }, ints({ 3, 7 }) },
                                                                  { { "/S1", "/S2" }, doubles } };
        const details::RawRead readRaw = [&](const interfaces::Query& query)
        { return again.at(*interfaces::details::QueryAccess::pathList(query)); };
        const Status outOfRange{ StatusCode::eOutOfRange, "no schemas at that time", {} };
        ScriptedStructure structure;
        const auto check = [&](const Values& read, const interfaces::Query& paths, const std::string& attribute) {
            return details::checkRowTypes(
                read, paths, attribute, structure, *schemas, readRaw, details::RowLayout::eStage);
        };
        const std::string angle = "inputs:angle";
        const interfaces::Query listed(std::vector<std::string>{ "/X", "/L" });
        interfaces::Query filter;
        filter.has(angle);
        structure.selection = { "/X", "/L" };

        // The light's declared float does not hold the int rows.
        auto checked = check(wrong, listed, angle);
        REQUIRE_FALSE(checked.hasValue());
        CHECK_UNARY(interfaces::details::isIncompatibleRows(checked.getError()));
        // (i) The prims' schemas cannot be read at the read's time: the read fails with that failure.
        structure.schemasFailure = outOfRange;
        CHECK_EQ(check(wrong, listed, angle).getError().code, StatusCode::eOutOfRange);
        CHECK_EQ(check(wrong, filter, angle).getError().code, StatusCode::eOutOfRange);
        structure.schemasFailure.reset();
        // (ii) A prim whose declaration cannot be resolved refuses: its row's type cannot be established.
        checked = check(ints({ 3, 7 }), interfaces::Query(std::vector<std::string>{ "/X", "/U" }), angle);
        REQUIRE_FALSE(checked.hasValue());
        CHECK_UNARY(interfaces::details::isIncompatibleRows(checked.getError()));
        // (iii) A filter's listing that fails fails the read with its failure.
        structure.listing = Result<Values>(Unexpected(outOfRange));
        CHECK_EQ(check(wrong, filter, angle).getError().code, StatusCode::eOutOfRange);
        // (iv) Another prim in place of one, as many as before: the rows read by the list differ, so the read is
        // refused as a selection that changed, not checked against the wrong prims.
        structure.listing = Result<Values>(Values(Values::StringList{ "/X", "/U" }));
        checked = check(wrong, filter, angle);
        REQUIRE_FALSE(checked.hasValue());
        CHECK_EQ(checked.getError().code, StatusCode::ePreconditionFailed);
        // (vi) A read again by the listed prims that fails fails the read with its own failure.
        structure.listing = Result<Values>(Values(Values::StringList{ "/X", "/L" }));
        again.at({ "/X", "/L" }) = Result<Values>(Unexpected(outOfRange));
        CHECK_EQ(check(wrong, filter, angle).getError().code, StatusCode::eOutOfRange);
        // (v) A stable filter over Spheres' doubles passes: one listing, the same rows again, both prims declare
        // double.
        interfaces::Query sized;
        sized.has("radius");
        structure.listing = Result<Values>(Values(Values::StringList{ "/S1", "/S2" }));
        details::rowTypeCounts().reset();
        checked = check(doubles, sized, "radius");
        REQUIRE_MESSAGE(checked.hasValue(), (checked ? std::string() : checked.getError().message));
        CHECK_EQ(details::rowTypeCounts().listings.load(), size_t{ 1 });
        CHECK_EQ(details::rowTypeCounts().trips.load(), size_t{ 1 });
    }
}
