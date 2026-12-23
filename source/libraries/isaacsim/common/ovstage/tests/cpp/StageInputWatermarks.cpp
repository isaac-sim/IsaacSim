// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <doctest/doctest.h>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/PhysicsFields.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/common/ovstage/StageInputWatermarks.hpp>

#include <ostream> // IWYU pragma: keep
#include <string_view>

namespace ovstage = isaacsim::common::ovstage;

TEST_SUITE("isaacsim.common.ovstage")
{
    TEST_CASE("Stored names of rendering, sensing and physics outputs are not scene input")
    {
        static_assert(ovstage::isNonSceneStoredName("isaacsim:render:frame"));
        for (const std::string_view name :
             { "isaacsim:render:frame", "isaacsim:render:frame:color", "isaacsim:render:frame:", "sensor:frame:frameId",
               "sensor:frame:valid", "sensor:output:points", "sensor:output:", "isaacsim:viewport:pickRequest",
               "isaacsim:viewport:pickResult" })
        {
            CAPTURE(name);
            CHECK(ovstage::isNonSceneStoredName(name));
        }
        // The values physics publishes into the stage during a run, every physics output name.
        for (const std::string_view name : { "physics:velocity", "physics:angularVelocity",
                                             "articulation:dof-positions", "articulation:dof-velocities",
                                             "articulation:dof-projected-joint-forces", "articulation:root-velocities" })
        {
            CAPTURE(name);
            CHECK(isaacsim::common::interfaces::details::isPhysicsOutputName(name));
            CHECK(ovstage::isNonSceneStoredName(name));
        }
        // Scene attributes, names that only resemble the reserved ones, and joint forces, an input physics keeps, are
        // scene input.
        for (const std::string_view name : { "",
                                             "articulation:dof-actuation-forces",
                                             "omni:xform",
                                             "points",
                                             "usd-path",
                                             "isaacsim:render:frameColor",
                                             "isaacsim:render:fram",
                                             "isaacsim:render",
                                             "sensor:frame",
                                             "sensor:frameId",
                                             "sensor:outputs",
                                             "sensor:output",
                                             "Sensor:output:points",
                                             "isaacsim:viewport:pickRequests",
                                             "isaacsim:viewport:pick",
                                             "x:isaacsim:render:frame",
                                             ovstage::g_kStageInputWatermarksAttribute,
                                             "physics:mass",
                                             "physics:velocities",
                                             "articulation:dof-position",
                                             "articulation:root-transforms" })
        {
            CAPTURE(name);
            CHECK_FALSE(ovstage::isNonSceneStoredName(name));
        }
    }

    TEST_CASE("The stage input watermark record has a hidden prim and attribute")
    {
        CHECK(std::string_view(ovstage::g_kStageInputWatermarksPrimPath) == "/_IsaacSimStageInputs");
        CHECK(std::string_view(ovstage::g_kStageInputWatermarksAttribute) == "_isaacsim:stageInputWatermarks");
        // A native participant cannot declare the record's attribute as an input or an output.
        CHECK_FALSE(ovstage::checkNativeAttributeName(ovstage::g_kStageInputWatermarksAttribute, "an input"));
    }

    TEST_CASE("Each kind of native output write has its Python name")
    {
        using ovstage::NativeOutputWrites;
        static_assert(ovstage::getNativeOutputWritesName(NativeOutputWrites::eExistingValues) == "existing_values");
        CHECK(ovstage::getNativeOutputWritesName(NativeOutputWrites::eStructure) == "structure");
        CHECK(ovstage::getNativeOutputWritesName(NativeOutputWrites::eNone) == "none");
        CHECK(ovstage::getNativeOutputWritesName(NativeOutputWrites::eWorldStateOnly) == "world_state_only");
        CHECK(ovstage::getNativeOutputWritesName(NativeOutputWrites::eContinuedTransformJournal) ==
              "continued_transform_journal");
        CHECK(ovstage::getNativeOutputWritesName(static_cast<NativeOutputWrites>(5)).empty());
    }

    TEST_CASE("A native participant that does not report its writes reports existing values")
    {
        struct Participant final : ovstage::IOrdinalParticipant
        {
            isaacsim::common::interfaces::Result<void> initializeNative(const ovstage::NativeInitialization&) override
            {
                return {};
            }
            isaacsim::common::interfaces::Result<bool> executeNative(const ovstage::NativeActivation&) override
            {
                return true;
            }
        };
        const Participant participant;
        CHECK(participant.lastOutputWrites() == ovstage::NativeOutputWrites::eExistingValues);
    }
}
