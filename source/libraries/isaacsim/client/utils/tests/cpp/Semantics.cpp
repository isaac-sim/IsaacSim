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
#include <isaacsim/client/utils/Semantics.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>

#include <algorithm>
#include <cstddef>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

using namespace isaacsim::client::utils;

namespace
{

using LabelMap = std::unordered_map<std::string, std::vector<std::string>>;

/**
 * @brief Data-only context over an in-memory hierarchy that records its label reads and writes.
 * @details Every prim has an entry in @c children and @c schemas. Label attributes are keyed by attribute name, then
 * by prim path.
 */
class LabelsContext final : public interfaces::IContext, public interfaces::IData
{
public:
    LabelMap children;
    LabelMap schemas;
    std::unordered_map<std::string, LabelMap> labels;
    /** @brief Whether label attributes hold one string per prim instead of a string list. */
    bool mistypedLabels = false;
    /** @brief Prims of each label read, one entry per call. */
    mutable std::vector<std::vector<std::string>> labelReads;
    /** @brief Prims of each label write, one entry per call. */
    std::vector<std::vector<std::string>> labelWrites;

    interfaces::Result<interfaces::Values> read(const interfaces::Query& query,
                                                std::string_view attribute,
                                                std::optional<interfaces::Timestamp> time = std::nullopt) const override
    {
        CHECK_FALSE(time.has_value());
        const auto* paths = interfaces::details::QueryAccess::pathList(query);
        REQUIRE(paths);
        const bool isLabels = attribute.rfind("semantics:labels:", 0) == 0;
        if (isLabels)
        {
            labelReads.push_back(*paths);
            if (mistypedLabels)
            {
                return interfaces::Values(interfaces::Values::StringList(paths->size()));
            }
        }
        const LabelMap& source = attribute == "usd-children" ? children :
                                 attribute == "usd-schemas"  ? schemas :
                                                               labels.at(std::string(attribute));
        interfaces::Values::NestedStringList values;
        for (const auto& path : *paths)
        {
            const auto entry = source.find(path);
            values.push_back(entry == source.end() ? std::vector<std::string>{} : entry->second);
        }
        return interfaces::Values(std::move(values));
    }

    interfaces::Result<void> write(const interfaces::Query& query,
                                   std::string_view attribute,
                                   interfaces::Values values,
                                   std::optional<interfaces::Timestamp> /*time*/ = std::nullopt) override
    {
        const auto* paths = interfaces::details::QueryAccess::pathList(query);
        REQUIRE(paths);
        const auto& lists = std::get<interfaces::Values::NestedStringList>(values.getStorage());
        REQUIRE_EQ(lists.size(), paths->size());
        labelWrites.push_back(*paths);
        for (std::size_t index = 0; index < paths->size(); ++index)
        {
            labels[std::string(attribute)][(*paths)[index]] = lists[index];
        }
        return {};
    }
};

/**
 * @brief Creates a context with /World, whose children /World/A and /World/B carry labels.
 * @details /World/A has the labels "a" and "shared" in the "class" taxonomy and "t" in the "test" taxonomy;
 * /World/B has the label "b" in the "class" taxonomy.
 */
std::shared_ptr<LabelsContext> makeLabelsContext()
{
    auto context = std::make_shared<LabelsContext>();
    context->children = { { "/World", { "/World/A", "/World/B" } } };
    context->schemas = {
        { "/World/A", { "SemanticsLabelsAPI:class", "SemanticsLabelsAPI:test" } },
        { "/World/B", { "SemanticsLabelsAPI:class" } },
    };
    context->labels = {
        { "semantics:labels:class", { { "/World/A", { "a", "shared" } }, { "/World/B", { "b" } } } },
        { "semantics:labels:test", { { "/World/A", { "t" } } } },
    };
    return context;
}

} // namespace

TEST_SUITE("Semantics")
{

    TEST_CASE("null context")
    {
        const std::shared_ptr<interfaces::IContext> missing;
        CHECK_THROWS_AS(addLabels(missing, "/World", std::string{ "label" }), std::invalid_argument);
        CHECK_THROWS_AS(getLabels(missing, "/World"), std::invalid_argument);
        CHECK_THROWS_AS(removeLabels(missing, "/World", std::string{ "label" }), std::invalid_argument);
        CHECK_THROWS_AS(removeAllLabels(missing, "/World"), std::invalid_argument);
    }

    TEST_CASE("labels are read and written once per taxonomy")
    {
        const auto context = makeLabelsContext();

        CHECK_EQ(getLabels(context, "/World", /*includeDescendants=*/true),
                 LabelMap{ { "class", { "a", "shared", "b" } }, { "test", { "t" } } });
        CHECK_EQ(context->labelReads.size(), 2u);

        // Only the prims that lose a label are written
        removeLabels(context, "/World", std::string{ "shared" }, std::nullopt, /*includeDescendants=*/true);
        CHECK_EQ(context->labelWrites, std::vector<std::vector<std::string>>{ { "/World/A" } });
        CHECK_EQ(context->labels["semantics:labels:class"]["/World/A"], std::vector<std::string>{ "a" });
        removeLabels(context, "/World", std::string{ "missing" }, std::nullopt, /*includeDescendants=*/true);
        CHECK_EQ(context->labelWrites.size(), 1u);

        // Clearing writes every labeled prim of a taxonomy at once
        context->labelWrites.clear();
        removeAllLabels(context, "/World", /*removeTaxonomies=*/false, /*includeDescendants=*/true);
        CHECK_EQ(context->labelWrites.size(), 2u);
        CHECK_EQ(getLabels(context, "/World", /*includeDescendants=*/true), LabelMap{ { "class", {} }, { "test", {} } });
    }

    TEST_CASE("labels that are not string lists are reported")
    {
        const auto context = makeLabelsContext();
        context->mistypedLabels = true;
        CHECK_THROWS_WITH_AS(getLabels(context, "/World/B"),
                             "Attribute 'semantics:labels:class' does not hold string lists", interfaces::StatusError);
    }

    TEST_CASE("addLabels")
    {
        auto context = test::makeTestContext();

        test::definePrim(context, "/World/A", "Cube");
        CHECK_EQ(getLabels(context, "/World/A"), (std::unordered_map<std::string, std::vector<std::string>>{}));

        // Add labels to default and custom taxonomy
        addLabels(context, "/World/A", std::vector<std::string>{ "label_0", "label_1" });
        addLabels(context, "/World/A", std::vector<std::string>{ "label_1", "label_2", "label_3" }, "test");
        CHECK_EQ(getLabels(context, "/World/A"), (std::unordered_map<std::string, std::vector<std::string>>{
                                                     { "class", { "label_0", "label_1" } },
                                                     { "test", { "label_1", "label_2", "label_3" } },
                                                 }));

        // Add a new label to existing ones
        addLabels(context, "/World/A", std::string{ "label_4" });
        addLabels(context, "/World/A", std::string{ "label_4" }); // Add same label again (no-op)
        CHECK_EQ(getLabels(context, "/World/A"), (std::unordered_map<std::string, std::vector<std::string>>{
                                                     { "class", { "label_0", "label_1", "label_4" } },
                                                     { "test", { "label_1", "label_2", "label_3" } },
                                                 }));

        REQUIRE_UNARY(test::closeStage(context));
    }

    TEST_CASE("getLabels")
    {
        auto context = test::makeTestContext();

        test::definePrim(context, "/World/A", "Cube");
        test::definePrim(context, "/World/B", "Xform");
        CHECK_EQ(getLabels(context, "/World/A"), (std::unordered_map<std::string, std::vector<std::string>>{}));
        CHECK_EQ(getLabels(context, "/World/B"), (std::unordered_map<std::string, std::vector<std::string>>{}));

        // Add labels
        addLabels(context, "/World/A", std::vector<std::string>{ "label_0", "label_1" });
        addLabels(context, "/World/B", std::vector<std::string>{ "label_1", "label_2", "label_3" }, "test");

        // Get labels from specific prims
        CHECK_EQ(getLabels(context, "/World/A"),
                 (std::unordered_map<std::string, std::vector<std::string>>{ { "class", { "label_0", "label_1" } } }));
        CHECK_EQ(getLabels(context, "/World/B"), (std::unordered_map<std::string, std::vector<std::string>>{
                                                     { "test", { "label_1", "label_2", "label_3" } } }));

        // Get labels from prim without semantics applied
        CHECK_EQ(getLabels(context, "/World"), (std::unordered_map<std::string, std::vector<std::string>>{}));

        // Get labels from prim without direct semantics but with labeled descendants
        CHECK_EQ(getLabels(context, "/World", /*includeDescendants=*/true),
                 (std::unordered_map<std::string, std::vector<std::string>>{
                     { "class", { "label_0", "label_1" } },
                     { "test", { "label_1", "label_2", "label_3" } },
                 }));

        REQUIRE_UNARY(test::closeStage(context));
    }

    TEST_CASE("removeLabels")
    {
        auto context = test::makeTestContext();

        test::definePrim(context, "/World/A", "Cube");
        CHECK_EQ(getLabels(context, "/World/A"), (std::unordered_map<std::string, std::vector<std::string>>{}));

        // Add labels
        addLabels(context, "/World/A", std::vector<std::string>{ "label_0", "label_1", "label_4" });
        addLabels(context, "/World/A", std::vector<std::string>{ "label_1", "label_2", "label_3" }, "test");
        CHECK_EQ(getLabels(context, "/World/A"), (std::unordered_map<std::string, std::vector<std::string>>{
                                                     { "class", { "label_0", "label_1", "label_4" } },
                                                     { "test", { "label_1", "label_2", "label_3" } },
                                                 }));

        // Remove from a specific taxonomy
        removeLabels(context, "/World/A", std::string{ "label_2" }, std::string{ "test" });
        CHECK_EQ(getLabels(context, "/World/A"), (std::unordered_map<std::string, std::vector<std::string>>{
                                                     { "class", { "label_0", "label_1", "label_4" } },
                                                     { "test", { "label_1", "label_3" } },
                                                 }));

        // Remove from all taxonomies
        removeLabels(context, "/World/A", std::string{ "label_1" });
        CHECK_EQ(getLabels(context, "/World/A"), (std::unordered_map<std::string, std::vector<std::string>>{
                                                     { "class", { "label_0", "label_4" } },
                                                     { "test", { "label_3" } },
                                                 }));

        // Remove from descendants
        removeLabels(context, "/World", std::string{ "label_4" }, std::nullopt, /*includeDescendants=*/true);
        CHECK_EQ(getLabels(context, "/World/A"), (std::unordered_map<std::string, std::vector<std::string>>{
                                                     { "class", { "label_0" } },
                                                     { "test", { "label_3" } },
                                                 }));

        // Removing a non-existent label is a no-op
        removeLabels(context, "/World/A", std::string{ "label_5" });
        CHECK_EQ(getLabels(context, "/World/A"), (std::unordered_map<std::string, std::vector<std::string>>{
                                                     { "class", { "label_0" } },
                                                     { "test", { "label_3" } },
                                                 }));

        REQUIRE_UNARY(test::closeStage(context));
    }

    TEST_CASE("labels of several prims in one taxonomy")
    {
        using Labels = std::unordered_map<std::string, std::vector<std::string>>;
        auto context = test::makeTestContext();

        // Prims of one taxonomy are read and written as one batch, with different label counts per prim
        test::definePrim(context, "/World/A", "Cube");
        test::definePrim(context, "/World/B", "Cube");
        addLabels(context, "/World/A", std::vector<std::string>{ "a_0", "shared", "a_1" });
        addLabels(context, "/World/B", std::vector<std::string>{ "shared" });
        auto merged = getLabels(context, "/World", /*includeDescendants=*/true);
        REQUIRE_EQ(merged.size(), 1);
        std::sort(merged["class"].begin(), merged["class"].end());
        CHECK_EQ(merged["class"], std::vector<std::string>{ "a_0", "a_1", "shared", "shared" });

        // Removing a label shared by both prims shortens each list by one
        removeLabels(context, "/World", std::string{ "shared" }, std::nullopt, /*includeDescendants=*/true);
        CHECK_EQ(getLabels(context, "/World/A"), (Labels{ { "class", { "a_0", "a_1" } } }));
        CHECK_EQ(getLabels(context, "/World/B"), (Labels{ { "class", {} } }));

        // Clearing keeps the taxonomy on both prims, and removing it drops it from both
        addLabels(context, "/World/B", std::string{ "b_0" });
        removeAllLabels(context, "/World", /*removeTaxonomies=*/false, /*includeDescendants=*/true);
        CHECK_EQ(getLabels(context, "/World/A"), (Labels{ { "class", {} } }));
        CHECK_EQ(getLabels(context, "/World/B"), (Labels{ { "class", {} } }));
        removeAllLabels(context, "/World", /*removeTaxonomies=*/true, /*includeDescendants=*/true);
        CHECK_EQ(getLabels(context, "/World", /*includeDescendants=*/true), Labels{});

        REQUIRE_UNARY(test::closeStage(context));
    }

    TEST_CASE("removeAllLabels")
    {
        auto context = test::makeTestContext();

        test::definePrim(context, "/World/A", "Cube");
        CHECK_EQ(getLabels(context, "/World/A"), (std::unordered_map<std::string, std::vector<std::string>>{}));

        // Add labels
        addLabels(context, "/World/A", std::vector<std::string>{ "label_0", "label_1", "label_4" });
        addLabels(context, "/World/A", std::vector<std::string>{ "label_1", "label_2", "label_3" }, "test");
        CHECK_EQ(getLabels(context, "/World/A"), (std::unordered_map<std::string, std::vector<std::string>>{
                                                     { "class", { "label_0", "label_1", "label_4" } },
                                                     { "test", { "label_1", "label_2", "label_3" } },
                                                 }));

        // Remove all labels but keep taxonomies
        removeAllLabels(context, "/World/A");
        CHECK_EQ(getLabels(context, "/World/A"), (std::unordered_map<std::string, std::vector<std::string>>{
                                                     { "class", {} },
                                                     { "test", {} },
                                                 }));

        // Remove taxonomies on the parent only (child /World/A is unaffected)
        removeAllLabels(context, "/World", /*removeTaxonomies=*/true);
        CHECK_EQ(getLabels(context, "/World/A"), (std::unordered_map<std::string, std::vector<std::string>>{
                                                     { "class", {} },
                                                     { "test", {} },
                                                 }));

        // Remove taxonomies on parent and all descendants
        removeAllLabels(context, "/World", /*removeTaxonomies=*/true, /*includeDescendants=*/true);
        CHECK_EQ(getLabels(context, "/World/A"), (std::unordered_map<std::string, std::vector<std::string>>{}));

        REQUIRE_UNARY(test::closeStage(context));
    }
}
