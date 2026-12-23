// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <doctest/doctest.h>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>

#include <cstdint>
#include <initializer_list>
#include <memory>
// doctest prints std::shared_ptr values with operator<<.
#include <ostream> // IWYU pragma: keep
#include <string>
#include <vector>

using Paths = std::vector<std::string>;
using isaacsim::common::interfaces::Query;
using isaacsim::common::interfaces::details::QueryAccess;
using isaacsim::common::interfaces::details::QueryOperation;

TEST_SUITE("Core.Query")
{
    TEST_CASE("path-list constructors and IN retain the same ordered duplicate rows")
    {
        const Paths paths{ "/World/B", "/World/A", "/World/B" };
        const Query fromPaths(paths);
        const Query fromFactory = isaacsim::common::interfaces::PrimPaths(paths);
        const Query fromList{ "/World/B", "/World/A", "/World/B" };
        Query fromPredicate;
        fromPredicate.in("usd-path", paths);
        for (const auto* query :
             std::initializer_list<const Query*>{ &fromPaths, &fromList, &fromPredicate, &fromFactory })
        {
            const auto* selected = QueryAccess::pathList(*query);
            REQUIRE(selected);
            CHECK(*selected == paths);
            CHECK(QueryAccess::validateStructure(*query).hasValue());
        }
        const Query fromString(std::string("/World/A"));
        const Query fromLiteral("/World/A");
        CHECK(*QueryAccess::pathList(fromString) == Paths{ "/World/A" });
        CHECK(*QueryAccess::pathList(fromLiteral) == Paths{ "/World/A" });
    }

    TEST_CASE("uniquePathRows maps repeated paths to the row of their first occurrence")
    {
        std::vector<std::string> distinct{ "/Stale" };
        CHECK(QueryAccess::uniquePathRows(Paths{ "/A", "/B" }, distinct).empty());
        CHECK(distinct.empty());
        const auto rows = QueryAccess::uniquePathRows(Paths{ "/B", "/A", "/B", "/C", "/A" }, distinct);
        CHECK_EQ(rows, std::vector<int64_t>{ 0, 1, 0, 2, 1 });
        CHECK_EQ(distinct, Paths{ "/B", "/A", "/C" });
    }

    TEST_CASE("an empty query differs from an empty path list")
    {
        const Query all;
        const Query none = isaacsim::common::interfaces::PrimPaths({});
        CHECK(QueryAccess::predicates(all).empty());
        CHECK(QueryAccess::pathList(all) == nullptr);
        REQUIRE(QueryAccess::pathList(none));
        CHECK(QueryAccess::pathList(none)->empty());
    }

    TEST_CASE("additional predicates or negation remove path-list eligibility")
    {
        Query selected("/World/A");
        auto withPresence = selected;
        withPresence.has("mass");
        auto negated = selected;
        negated.negate();
        CHECK(QueryAccess::pathList(withPresence) == nullptr);
        CHECK(QueryAccess::pathList(negated) == nullptr);
        REQUIRE(QueryAccess::pathList(selected));
        CHECK(*QueryAccess::pathList(selected) == Paths{ "/World/A" });
        const auto& predicates = QueryAccess::predicates(withPresence);
        REQUIRE(predicates.size() == 2);
        CHECK(predicates.back().operation == QueryOperation::eHas);
        CHECK(predicates.back().attribute == "mass");
    }

    TEST_CASE("prefix is literal and unsupported operations survive for explicit runtime rejection")
    {
        Query query;
        query.prefix("usd-path", "/World/A.*").contains("label", "part").lt("mass", 2).negate();
        const auto& predicates = QueryAccess::predicates(query);
        REQUIRE(predicates.size() == 3);
        CHECK(predicates[0].operation == QueryOperation::ePrefix);
        CHECK(std::get<Paths>(predicates[0].operand) == Paths{ "/World/A.*" });
        CHECK(predicates[1].operation == QueryOperation::eContains);
        CHECK(predicates[2].operation == QueryOperation::eLess);
        CHECK(predicates[2].negated);
        CHECK(QueryAccess::pathList(query) == nullptr);
    }

    TEST_CASE("malformed selection is never silently converted into all prims")
    {
        Query nullPath(static_cast<const char*>(nullptr));
        Query missingPredicate;
        missingPredicate.negate().has("mass");
        Query emptyAttribute;
        emptyAttribute.has("");
        for (const auto* query : { &nullPath, &missingPredicate, &emptyAttribute })
        {
            auto result = QueryAccess::validateStructure(*query);
            CHECK_FALSE(result.hasValue());
            const auto pathList = QueryAccess::requirePathList(*query);
            REQUIRE_FALSE(pathList);
            CHECK_EQ(pathList.getError().code, isaacsim::common::interfaces::StatusCode::eInvalidArgument);
            CHECK(QueryAccess::pathList(*query) == nullptr);
        }
    }

    TEST_CASE("a batch selection is a nonempty list of distinct paths, with nonempty, distinct names")
    {
        using isaacsim::common::interfaces::StatusCode;
        const auto codeOf = [](const Query& query, const Paths& attributes)
        {
            const auto selection = QueryAccess::requireBatchSelection(query, attributes);
            REQUIRE_FALSE(selection);
            return selection.getError().code;
        };
        const auto selection = QueryAccess::requireBatchSelection(Query(Paths{ "/B", "/A" }), { "mass", "label" });
        REQUIRE(selection);
        CHECK(selection.getValue() == Paths{ "/B", "/A" });
        CHECK(codeOf(Query(Paths{}), { "mass" }) == StatusCode::eInvalidArgument);
        CHECK(codeOf(Query(Paths{ "/A" }), {}) == StatusCode::eInvalidArgument);
        CHECK(codeOf(Query(Paths{ "/A", "/A" }), { "mass" }) == StatusCode::eInvalidArgument);
        CHECK(codeOf(Query(Paths{ "/A" }), { "mass", "mass" }) == StatusCode::eInvalidArgument);
        // Filters are refused as requirePathList() refuses them.
        Query filtered;
        filtered.has("mass");
        CHECK(codeOf(filtered, { "mass" }) == QueryAccess::requirePathList(filtered).getError().code);
    }

    TEST_CASE("structural attributes are the names with the usd- prefix")
    {
        using isaacsim::common::interfaces::details::isStructuralAttribute;
        CHECK(isStructuralAttribute("usd-path"));
        CHECK(isStructuralAttribute("usd-prim-type"));
        CHECK(isStructuralAttribute("usd-children"));
        CHECK_FALSE(isStructuralAttribute("usd"));
        CHECK_FALSE(isStructuralAttribute("usd:path"));
        CHECK_FALSE(isStructuralAttribute("mass"));
        CHECK_FALSE(isStructuralAttribute(""));
    }

    TEST_CASE("a literal path is absolute and names one prim, without a character a provider reads as a pattern")
    {
        using isaacsim::common::interfaces::details::isLiteralPath;
        CHECK(isLiteralPath("/A"));
        CHECK(isLiteralPath("/World/Robot_1/link-2"));
        for (const std::string path : { "", "/", "A", "World/A", "/A/", "/A//B" })
        {
            CAPTURE(path);
            CHECK_FALSE(isLiteralPath(path));
        }
        for (const char c : std::string(R"(.^$|()[]{}*+?\: )"))
        {
            const auto path = std::string("/A") + c + "B";
            CAPTURE(path);
            CHECK_FALSE(isLiteralPath(path));
        }
    }

    TEST_CASE("query caches are context-bound and detached on mutation")
    {
        const auto firstContext = std::make_shared<int>(1);
        const auto secondContext = std::make_shared<int>(2);
        const auto firstPayload = std::make_shared<int>(10);
        const auto secondPayload = std::make_shared<int>(20);
        Query query("/World/A");
        QueryAccess::cache(query, firstContext, firstPayload);
        auto copied = query;
        CHECK(QueryAccess::cache(copied, firstContext) == firstPayload);
        CHECK_FALSE(QueryAccess::cache(copied, secondContext));
        query.has("mass");
        CHECK_FALSE(QueryAccess::cache(query, firstContext));
        CHECK(QueryAccess::cache(copied, firstContext) == firstPayload);
        QueryAccess::cache(query, secondContext, secondPayload);
        CHECK(QueryAccess::cache(query, secondContext) == secondPayload);
        CHECK_FALSE(QueryAccess::cache(query, firstContext));
        // Reusing the same unmodified description on another context evicts only
        // an optimization, never another caller's live payload or its query rows.
        auto retained = QueryAccess::cache(copied, firstContext);
        QueryAccess::cache(copied, secondContext, secondPayload);
        CHECK_FALSE(QueryAccess::cache(copied, firstContext));
        CHECK(retained == firstPayload);
        CHECK(QueryAccess::cache(copied, secondContext) == secondPayload);
        copied.has("size");
        CHECK_FALSE(QueryAccess::cache(copied, secondContext));
    }

    TEST_CASE("cached payloads are released and expired contexts cannot be reused")
    {
        Query query("/World/A");
        auto owner = std::make_shared<int>(1);
        auto payload = std::make_shared<int>(2);
        const std::weak_ptr<int> retained = payload;
        QueryAccess::cache(query, owner, payload);
        payload.reset();
        CHECK_FALSE(retained.expired());
        owner.reset();
        CHECK_FALSE(QueryAccess::cache(query, owner));
        CHECK_FALSE(QueryAccess::cache(query, std::make_shared<int>(1)));
        query.has("mass");
        CHECK(retained.expired());
    }
}
