// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/common/ovstage/StageInputWatermarks.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>
#include <ovstage/ovstage.h>
#include <ovx/path_dictionary/path_dictionary.h>
#include <provider/backend_interface.h>
#include <provider/source/scene_attributes.h>
#include <provider/source/stage_api.h>
#include <provider/stage/context.h> // IWYU pragma: keep, the complete be_ctx.
#include <provider/stage/stage_inputs.h>

#include <algorithm>
#include <bit>
#include <cstdint>
#include <cstring>
#include <memory>
#include <optional>
#include <ostream> // IWYU pragma: keep
#include <string>
#include <string_view>
#include <vector>

namespace
{
namespace provider = ovr::provider::stage;
namespace usd = isaacsim::usd::ovstage;
using isaacsim::common::ovstage::ForeignWriteKind;
using provider::StageInputRecord;

// Creating a stage registers Isaac Sim's bundled schemas, which OVStage takes only before the process's first
// population. Other cases of this executable populate stages directly, so register them before any case runs.
[[maybe_unused]] const bool g_kSchemasRegistered = usd::closeStage(usd::createStage());

/** @brief Complete and free an enqueued OVStage operation, and report whether it succeeded. */
bool complete(ovstage_instance_t* stage, ovstage_enqueue_result_t operation)
{
    if (operation.status != OVSTAGE_OK || operation.op_index == OVSTAGE_INVALID_OP_ID)
    {
        return false;
    }
    ovstage_op_wait_result_t wait{};
    const bool waited = ovstage_wait_op(stage, operation.op_index, OVSTAGE_TIMEOUT_INFINITE, &wait) == OVSTAGE_OK &&
                        wait.error_op_id_count == 0;
    return ovstage_release_op(stage, operation.op_index) == OVSTAGE_OK && waited;
}

/**
 * @brief A stage with /World and a world state that seals it, writing the stage input record when it records stage
 * inputs, and a backend attached to it whose last complete read is at an ordinal the test chooses.
 */
struct RecordedStage
{
    explicit RecordedStage(bool recordStageInputs = true) : stageId(usd::createStage())
    {
        usd::definePrim(stageId, "/World", "Xform");
        state = usd::WorldState::create(stageId).getValue();
        if (recordStageInputs)
        {
            state->recordStageInputs();
        }
        stage = static_cast<ovstage_instance_t*>(usd::getStagePtr(stageId));
        backend.ext = stage;
        floor = state->getWriteFloor().getValue();
    }

    ~RecordedStage()
    {
        // The reader's handles belong to the stage, so they go first.
        (void)backend.stage_inputs.reset();
        backend.ext = nullptr;
        state.reset();
        usd::closeStage(stageId);
    }

    RecordedStage(const RecordedStage&) = delete;
    RecordedStage& operator=(const RecordedStage&) = delete;

    /** @brief Seal the next ordinal, which only WorldState objects and recorded foreign writers wrote. */
    uint64_t seal()
    {
        REQUIRE(state->advanceWriteFloor(++floor, usd::SealedWrites::eWorldStateOnly));
        return floor;
    }

    /** @brief Write /World's @p attribute at the next, unsealed ordinal through the world state. */
    void write(const std::string& attribute, double value = 1.0)
    {
        REQUIRE(state->write(
            isaacsim::common::interfaces::Paths{ "/World" }, attribute,
            isaacsim::common::interfaces::Values(isaacsim::common::array::Array(std::vector<double>{ value })),
            floor + 1));
    }

    /** @brief Seal @p ordinal natively, as a writer outside WorldState does, without a record. */
    void sealNatively(uint64_t ordinal)
    {
        ovstage_write_floor_desc_t description{};
        description.ordinal = static_cast<ovstage_ordinal_t>(ordinal);
        description.scope = OVSTAGE_SCOPE_ALL;
        REQUIRE(complete(stage, ovstage_advance_write_floor(stage, &description)));
        floor = ordinal;
    }

    /** @brief Write the record's attribute natively at @p ordinal, as a raw writer could, with @p tensor's layout. */
    void writeRecordNatively(const DLTensor& tensor, uint64_t ordinal)
    {
        auto* dictionary = ovstage_get_path_dictionary(stage);
        REQUIRE(dictionary);
        const ovx_string_t path{ provider::kStageInputRecordPrimPath.data(), provider::kStageInputRecordPrimPath.size() };
        ovx_primpath_list_t list = OVX_INVALID_PRIMPATH_LIST;
        REQUIRE(path_dictionary_create_path_list_from_strings(dictionary, &path, 1, &list).status == OVX_API_SUCCESS);
        ovstage_query_handle_t query = OVSTAGE_INVALID_QUERY_HANDLE;
        REQUIRE(ovstage_query_from_path_list(stage, list, &query) == OVSTAGE_OK);
        ovstage_write_data_t data{};
        data.tensors = &tensor;
        data.tensor_count = 1;
        data.semantic = OVSTAGE_SEMANTIC_NONE;
        data.is_array = true;
        const ovx_token_or_string_t attribute{ OVX_INVALID_TOKEN,
                                               { provider::kStageInputRecordAttribute.data(),
                                                 provider::kStageInputRecordAttribute.size() } };
        const bool wrote =
            complete(stage, ovstage_write_attribute(stage, query, attribute, static_cast<ovstage_ordinal_t>(ordinal),
                                                    data, OVSTAGE_PRIM_MODE_UPSERT));
        const bool released = complete(stage, ovstage_release_query(stage, query));
        REQUIRE(path_dictionary_release_path_list_reference(dictionary, list).status == OVX_API_SUCCESS);
        REQUIRE(wrote);
        REQUIRE(released);
    }

    /** @brief Write @p record natively as an int64[5] record row at @p ordinal. */
    void writeRecordNatively(StageInputRecord record, uint64_t ordinal)
    {
        int64_t shape[2] = { 1, static_cast<int64_t>(record.size()) };
        DLTensor tensor{};
        tensor.data = record.data();
        tensor.device = DLDevice{ kDLCPU, 0 };
        tensor.ndim = 2;
        tensor.dtype = DLDataType{ kDLInt, 64, 1 };
        tensor.shape = shape;
        writeRecordNatively(tensor, ordinal);
    }

    /** @brief Mark the backend's last complete read at @p ordinal. */
    void anchor(uint64_t ordinal)
    {
        backend.attached_pull_valid = true;
        backend.attached_pull_ordinal = static_cast<ovstage_ordinal_t>(ordinal);
        backend.attached_snapshot_ordinal = 0;
        backend.attached_snapshot_pending = false;
    }

    /** @brief The host's standard update at @p ordinal, which must succeed. */
    void update(uint64_t ordinal)
    {
        char error[256] = {};
        REQUIRE(be_update_external_stage(&backend, ordinal, error, sizeof(error)) == 0);
    }

    /** @brief Whether the standard update at @p ordinal re-anchors: it leaves the retained snapshot due there. */
    bool updateReanchors(uint64_t ordinal)
    {
        update(ordinal);
        return backend.attached_snapshot_pending &&
               backend.attached_snapshot_ordinal == static_cast<ovstage_ordinal_t>(ordinal);
    }

    /** @brief The certificate of the window after the last complete read through @p ordinal. */
    provider::StageInputCertificate certificate(uint64_t ordinal)
    {
        return provider::read_stage_inputs(
            &backend, backend.attached_pull_ordinal, static_cast<ovstage_ordinal_t>(ordinal));
    }

    int64_t stageId;
    std::unique_ptr<usd::WorldState> state;
    ovstage_instance_t* stage = nullptr;
    be_ctx backend;
    uint64_t floor = 0;
};

/**
 * @brief A recorded stage whose /World already holds `size`, read completely at the returned ordinal: the stage
 * changes no structure after it.
 */
uint64_t anchorAfterStructure(RecordedStage& stage)
{
    stage.write("size");
    const uint64_t anchored = stage.seal();
    stage.anchor(anchored);
    return anchored;
}

constexpr ovstage_ordinal_t at(int64_t ordinal)
{
    return static_cast<ovstage_ordinal_t>(ordinal);
}

/**
 * @brief Attaches a recorded stage's backend to a copy of its stage whose global write floor query fails at one call,
 * counted from 1, and forwards every other call to the stage.
 */
struct FailingFloorQuery
{
    FailingFloorQuery(RecordedStage& recorded, int failingCall)
        : recorded(recorded), api(*recorded.stage->data_plane.vtable), stage(*recorded.stage)
    {
        s_stageApi = recorded.stage->data_plane.vtable;
        s_failingCall = failingCall;
        s_calls = 0;
        api.get_attribute_write_floor = [](ovstage_data_plane_context_t* context, ovx_token_or_string_t attribute,
                                           ovstage_ordinal_query_handle_t* query) -> ovstage_enqueue_result_t
        {
            if (++s_calls == s_failingCall)
            {
                return { OVSTAGE_ERROR_NOT_SUPPORTED, OVSTAGE_INVALID_OP_ID };
            }
            return s_stageApi->get_attribute_write_floor(context, attribute, query);
        };
        stage.data_plane.vtable = &api;
        (void)recorded.backend.stage_inputs.reset();
        recorded.backend.ext = &stage;
    }

    ~FailingFloorQuery()
    {
        // The reader's handles name the copy, so they go before it.
        (void)recorded.backend.stage_inputs.reset();
        recorded.backend.ext = recorded.stage;
    }

    FailingFloorQuery(const FailingFloorQuery&) = delete;
    FailingFloorQuery& operator=(const FailingFloorQuery&) = delete;

    static inline const ovstage_data_plane_vtable_t* s_stageApi = nullptr;
    static inline int s_failingCall = 0;
    static inline int s_calls = 0;

    RecordedStage& recorded;
    ovstage_data_plane_vtable_t api;
    ovstage_instance_t stage;
};
} // namespace

TEST_SUITE("isaacsim.rendering.lite.vk stage input watermarks")
{
    TEST_CASE("The record's names match Isaac Sim's, and its outputs are no raster scene inputs")
    {
        namespace watermarks = isaacsim::common::ovstage;
        CHECK(provider::kStageInputRecordPrimPath == std::string_view(watermarks::g_kStageInputWatermarksPrimPath));
        CHECK(provider::kStageInputRecordAttribute == std::string_view(watermarks::g_kStageInputWatermarksAttribute));
        for (const std::string_view name : { "isaacsim:render:frame",
                                             "isaacsim:render:frame:LdrColor",
                                             "isaacsim:render:frames",
                                             "isaacsim:render:fram",
                                             "sensor:frame:",
                                             "sensor:frame:rgb",
                                             "sensor:frames",
                                             "sensor:output:depth",
                                             "sensor:output",
                                             "isaacsim:viewport:pickRequest",
                                             "isaacsim:viewport:pickResult",
                                             "isaacsim:viewport:pick",
                                             "Sensor:frame:rgb",
                                             "primvars:displayColor",
                                             "omni:xform",
                                             "",
                                             "physics:velocity",
                                             "physics:angularVelocity",
                                             "articulation:dof-positions",
                                             "articulation:root-velocities",
                                             "articulation:dof-actuation-forces" })
        {
            CAPTURE(name);
            CHECK(ovr::source::isaacOutputAttribute(name) == watermarks::isNonSceneStoredName(name));
            CHECK(ovr::source::rasterSceneAttribute(name) == !watermarks::isNonSceneStoredName(name));
        }
        CHECK_FALSE(ovr::source::rasterSceneAttribute(watermarks::g_kStageInputWatermarksAttribute));
    }

    TEST_CASE("The reader rule certifies only well-formed records of a seal that covers the step")
    {
        // {version, sealed, range, pose, structure}, the floors read before and after it, the last read and the step.
        struct Row
        {
            std::string_view name;
            std::optional<StageInputRecord> record;
            int64_t floorBefore, floorAfter, after, ordinal;
            bool valid, range, pose;
        };
        const Row rows[] = {
            { "certifies range and pose", StageInputRecord{ 1, 10, 3, 4, 5 }, 10, 10, 5, 10, true, true, true },
            { "breaks of 0", StageInputRecord{ 1, 10, 0, 0, 0 }, 10, 10, 5, 10, true, true, true },
            { "values only, pose above structure", StageInputRecord{ 1, 10, 2, 8, 3 }, 10, 10, 5, 10, true, true, false },
            { "pose break on the last read", StageInputRecord{ 1, 10, 2, 5, 3 }, 10, 10, 5, 10, true, true, true },
            { "structure in the window", StageInputRecord{ 1, 10, 2, 4, 7 }, 10, 10, 5, 10, true, false, false },
            { "range in the window", StageInputRecord{ 1, 10, 6, 7, 6 }, 10, 10, 5, 10, true, false, false },
            { "a later seal's record", StageInputRecord{ 1, 12, 3, 4, 5 }, 12, 12, 5, 10, true, true, true },
            { "a later seal's record, written since", StageInputRecord{ 1, 12, 3, 11, 11 }, 12, 12, 5, 10, true, false,
              false },
            { "no record", std::nullopt, 10, 10, 5, 10, false, false, false },
            { "the step at the last read", StageInputRecord{ 1, 10, 0, 0, 0 }, 10, 10, 10, 10, false, false, false },
            { "a step before the last read", StageInputRecord{ 1, 10, 0, 0, 0 }, 10, 10, 10, 9, false, false, false },
            { "sealed before the step", StageInputRecord{ 1, 9, 0, 0, 0 }, 10, 10, 5, 10, false, false, false },
            { "older than the floor (stale)", StageInputRecord{ 1, 10, 0, 0, 0 }, 11, 11, 5, 10, false, false, false },
            { "above the floor after it (no seal's)", StageInputRecord{ 1, 11, 0, 0, 0 }, 10, 10, 5, 10, false, false,
              false },
            { "a step above the floor", StageInputRecord{ 1, 11, 0, 0, 0 }, 9, 11, 5, 10, false, false, false },
            { "abandoned with its seal (version 0)", StageInputRecord{ 0, 10, 0, 0, 0 }, 10, 10, 5, 10, false, false,
              false },
            { "a later version", StageInputRecord{ 2, 10, 0, 0, 0 }, 10, 10, 5, 10, false, false, false },
            { "range above pose", StageInputRecord{ 1, 10, 4, 3, 5 }, 10, 10, 5, 10, false, false, false },
            { "range above structure", StageInputRecord{ 1, 10, 4, 5, 3 }, 10, 10, 5, 10, false, false, false },
            { "a negative break", StageInputRecord{ 1, 10, -1, 0, 0 }, 10, 10, 5, 10, false, false, false },
            { "pose above sealed", StageInputRecord{ 1, 10, 0, 11, 0 }, 10, 11, 5, 10, false, false, false },
            { "structure above sealed", StageInputRecord{ 1, 10, 0, 0, 11 }, 10, 11, 5, 10, false, false, false },
        };
        for (const auto& row : rows)
        {
            CAPTURE(row.name);
            const auto certificate =
                provider::certify(row.record, at(row.floorBefore), at(row.floorAfter), at(row.after), at(row.ordinal));
            CHECK(certificate.valid == row.valid);
            CHECK(certificate.range == row.range);
            CHECK(certificate.pose == row.pose);
            // Every certificate names its window, so a step can tell whose it is.
            CHECK(certificate.after == at(row.after));
            CHECK(certificate.ordinal == at(row.ordinal));
        }
    }

    TEST_CASE("A standard update keeps the retained snapshot only for a window its record certifies")
    {
        RecordedStage stage;
        const uint64_t anchored = anchorAfterStructure(stage);

        SUBCASE("a value write to an existing attribute certifies the range")
        {
            stage.write("size", 2.0);
            const uint64_t ordinal = stage.seal();
            CHECK_FALSE(stage.updateReanchors(ordinal));
            const auto& certificate = stage.backend.stage_inputs_cert;
            CHECK(certificate.valid);
            CHECK(certificate.range);
            CHECK_FALSE(certificate.pose);
            CHECK(certificate.after == at(static_cast<int64_t>(anchored)));
            CHECK(certificate.ordinal == at(static_cast<int64_t>(ordinal)));
        }
        SUBCASE("a continued transform journal certifies a pose-only window")
        {
            stage.state->recordForeignWrites(stage.floor + 1, false, ForeignWriteKind::eContinuedTransformJournal);
            CHECK_FALSE(stage.updateReanchors(stage.seal()));
            CHECK(stage.backend.stage_inputs_cert.pose);
        }
        SUBCASE("a record of a later seal still certifies the update")
        {
            const uint64_t ordinal = stage.seal();
            stage.seal();
            CHECK_FALSE(stage.updateReanchors(ordinal));
            CHECK(stage.backend.stage_inputs_cert.pose);
        }
        SUBCASE("a new attribute re-anchors")
        {
            stage.write("radius");
            CHECK(stage.updateReanchors(stage.seal()));
            // The step at the ordinal takes what the update read.
            CHECK(stage.backend.stage_inputs_cert.valid);
            CHECK_FALSE(stage.backend.stage_inputs_cert.range);
        }
        SUBCASE("a write without range history re-anchors")
        {
            stage.state->recordForeignWrites(stage.floor + 1, true, ForeignWriteKind::eExistingValues);
            CHECK(stage.updateReanchors(stage.seal()));
        }
        SUBCASE("an update at the last read re-anchors")
        {
            CHECK(stage.updateReanchors(anchored));
        }
        SUBCASE("a stale record re-anchors")
        {
            // A native seal writes no record, so the visible one is older than the floor.
            const uint64_t ordinal = stage.seal();
            stage.sealNatively(ordinal + 1);
            CHECK(stage.updateReanchors(ordinal));
        }
        SUBCASE("a forged record above the floor re-anchors")
        {
            stage.writeRecordNatively(StageInputRecord{ 1, 1000, 0, 0, 0 }, stage.floor + 1);
            stage.sealNatively(stage.floor + 1);
            CHECK(stage.updateReanchors(stage.floor));
        }
        SUBCASE("an unsealed record re-anchors")
        {
            const uint64_t ordinal = stage.seal();
            stage.writeRecordNatively(StageInputRecord{ 1, at(static_cast<int64_t>(ordinal)), 0, 0, 0 }, ordinal + 1);
            CHECK(stage.updateReanchors(ordinal));
        }
        SUBCASE("an abandoned record re-anchors")
        {
            stage.writeRecordNatively(
                StageInputRecord{ 0, at(static_cast<int64_t>(stage.floor + 1)), 0, 0, 0 }, stage.floor + 1);
            stage.sealNatively(stage.floor + 1);
            CHECK(stage.updateReanchors(stage.floor));
        }
    }

    TEST_CASE("Only a well-formed int64[5] record certifies")
    {
        // A stage whose world state writes no record, so the test's raw write is the record's first.
        RecordedStage stage(false);
        anchorAfterStructure(stage);
        const auto written = static_cast<int64_t>(stage.floor + 1);
        std::vector<int64_t> integers{ 1, written, 0, 0, 0 };
        // The same bytes as the well-formed record, so only the type tells them apart.
        std::vector<double> reals(integers.size());
        std::transform(integers.begin(), integers.end(), reals.begin(),
                       [](int64_t value) { return std::bit_cast<double>(value); });
        std::vector<int32_t> narrow{ 1, static_cast<int32_t>(written), 0, 0, 0 };
        int64_t shape[2] = { 1, 5 };
        DLTensor tensor{};
        tensor.data = integers.data();
        tensor.device = DLDevice{ kDLCPU, 0 };
        tensor.ndim = 2;
        tensor.dtype = DLDataType{ kDLInt, 64, 1 };
        tensor.shape = shape;
        bool certifies = false;
        SUBCASE("well formed")
        {
            certifies = true;
        }
        SUBCASE("of another type")
        {
            tensor.data = reals.data();
            tensor.dtype = DLDataType{ kDLFloat, 64, 1 };
        }
        SUBCASE("of another size")
        {
            integers.pop_back();
            shape[1] = 4;
        }
        SUBCASE("of another width")
        {
            tensor.data = narrow.data();
            tensor.dtype = DLDataType{ kDLInt, 32, 1 };
        }
        stage.writeRecordNatively(tensor, stage.floor + 1);
        stage.sealNatively(stage.floor + 1);
        CHECK(stage.updateReanchors(stage.floor) != certifies);
    }

    TEST_CASE("A stage without a record keeps the standard update's re-anchor")
    {
        RecordedStage stage(false);
        const uint64_t anchored = anchorAfterStructure(stage);
        CHECK_FALSE(stage.certificate(anchored + 1).valid);
        stage.seal();
        CHECK_FALSE(stage.certificate(stage.floor).valid);
        CHECK(stage.updateReanchors(stage.floor));
        // The step at the update's ordinal reuses what the update found instead of reading the stage again.
        REQUIRE(stage.backend.stage_inputs.reset());
        provider::StageInputStep step;
        REQUIRE(provider::begin_stage_input_step(&stage.backend, at(static_cast<int64_t>(stage.floor)), &step));
        CHECK_FALSE(step.certificate.valid);
        CHECK_FALSE(step.reanchor);
        CHECK(stage.backend.stage_inputs.owner() == nullptr);
    }

    TEST_CASE("The newest record wins over an older one that a read also returns")
    {
        // A stage whose world state writes no record, so the test's raw writes are the only records.
        RecordedStage stage(false);
        anchorAfterStructure(stage);
        const uint64_t older = stage.floor + 1;
        // An older record of two rows, which alone would not certify.
        std::vector<int64_t> rows{ 1, static_cast<int64_t>(older), 0, 0, 0, 1, static_cast<int64_t>(older), 0, 0, 0 };
        int64_t shape[2] = { 2, 5 };
        DLTensor tensor{};
        tensor.data = rows.data();
        tensor.device = DLDevice{ kDLCPU, 0 };
        tensor.ndim = 2;
        tensor.dtype = DLDataType{ kDLInt, 64, 1 };
        tensor.shape = shape;
        stage.writeRecordNatively(tensor, older);
        stage.writeRecordNatively(StageInputRecord{ 1, static_cast<int64_t>(older + 1), 0, 0, 0 }, older + 1);
        stage.sealNatively(older + 1);
        CHECK_FALSE(stage.updateReanchors(stage.floor));
    }

    TEST_CASE("A failed record read leaves the error state as it found it")
    {
        RecordedStage stage;
        anchorAfterStructure(stage);
        const uint64_t ordinal = stage.seal();
        // A record written above the floor fails the read until it is sealed.
        stage.writeRecordNatively(StageInputRecord{ 1, static_cast<int64_t>(ordinal), 0, 0, 0 }, ordinal + 1);
        for (const std::string before : { "", "an earlier failure" })
        {
            CAPTURE(before);
            ovr::source::g_be_err = before;
            CHECK_FALSE(stage.certificate(ordinal).valid);
            CHECK(ovr::source::g_be_err == before);
        }
        ovr::source::g_be_err.clear();
    }

    TEST_CASE("A failed write floor query leaves the error state as it found it")
    {
        RecordedStage stage;
        anchorAfterStructure(stage);
        const uint64_t ordinal = stage.seal();
        // Each read queries the floor before and after the record; the copy fails one of them, or neither.
        int failingCall = 0;
        SUBCASE("before the record")
        {
            failingCall = 1;
        }
        SUBCASE("after the record")
        {
            failingCall = 2;
        }
        SUBCASE("neither")
        {
        }
        CAPTURE(failingCall);
        for (const std::string before : { "", "an earlier failure" })
        {
            CAPTURE(before);
            const FailingFloorQuery failing(stage, failingCall);
            ovr::source::g_be_err = before;
            const auto certificate = stage.certificate(ordinal);
            CHECK(certificate.valid == (failingCall == 0));
            CHECK(certificate.range == (failingCall == 0));
            // A failed query ends the read.
            CHECK(FailingFloorQuery::s_calls == (failingCall == 1 ? 1 : 2));
            CHECK(ovr::source::g_be_err == before);
        }
        ovr::source::g_be_err.clear();
    }

    TEST_CASE("A stage's first record changes its structure")
    {
        RecordedStage stage;
        stage.write("size");
        const uint64_t anchored = stage.floor;
        stage.anchor(anchored);
        const auto certificate = stage.certificate(stage.seal());
        CHECK(certificate.valid);
        CHECK_FALSE(certificate.range);
    }

    TEST_CASE("The transform-window handshake still comes first")
    {
        RecordedStage stage;
        const uint64_t anchored = anchorAfterStructure(stage);
        const uint64_t ordinal = stage.seal();
        // The window certifies, but the producer's declaration for it keeps its notified path.
        REQUIRE(stage.certificate(ordinal).range);
        stage.backend.owned_transforms.ordinal = at(static_cast<int64_t>(ordinal));
        stage.backend.owned_after = at(static_cast<int64_t>(anchored));
        CHECK(stage.updateReanchors(ordinal));
        CHECK(stage.backend.owned_notified);
        CHECK_FALSE(stage.backend.stage_inputs_cert.valid);
    }

    TEST_CASE("A step takes the update's certificate, or reads the record itself")
    {
        RecordedStage stage;
        const uint64_t anchored = anchorAfterStructure(stage);
        provider::StageInputStep step;

        SUBCASE("the certificate of the update at the step's ordinal")
        {
            const uint64_t ordinal = stage.seal();
            stage.update(ordinal);
            // The record changes after the update; the step relies on what the update read.
            stage.write("radius");
            stage.seal();
            REQUIRE(provider::begin_stage_input_step(&stage.backend, at(static_cast<int64_t>(ordinal)), &step));
            CHECK(step.certificate.range);
            CHECK_FALSE(step.reanchor);
            // A certificate is used once.
            CHECK_FALSE(stage.backend.stage_inputs_cert.valid);
        }
        SUBCASE("a record read at a step without an update")
        {
            const uint64_t ordinal = stage.seal();
            REQUIRE(provider::begin_stage_input_step(&stage.backend, at(static_cast<int64_t>(ordinal)), &step));
            CHECK(step.certificate.pose);
            CHECK_FALSE(step.reanchor);
            CHECK_FALSE(stage.backend.attached_snapshot_pending);
        }
        SUBCASE("an update's certificate for another ordinal is read again")
        {
            const uint64_t ordinal = stage.seal();
            stage.update(ordinal);
            stage.write("radius");
            const uint64_t later = stage.seal();
            REQUIRE(provider::begin_stage_input_step(&stage.backend, at(static_cast<int64_t>(later)), &step));
            CHECK(step.reanchor);
        }
        SUBCASE("an update's certificate for another last read is read again")
        {
            const uint64_t between = stage.seal();
            const uint64_t ordinal = stage.seal();
            stage.update(ordinal);
            REQUIRE(stage.backend.stage_inputs_cert.after == at(static_cast<int64_t>(anchored)));
            // The retained step moved after the update, so the update's window is no longer the step's.
            stage.anchor(between);
            REQUIRE(stage.backend.stage_inputs.reset());
            REQUIRE(provider::begin_stage_input_step(&stage.backend, at(static_cast<int64_t>(ordinal)), &step));
            CHECK(step.certificate.valid);
            CHECK(step.certificate.after == at(static_cast<int64_t>(between)));
            CHECK(stage.backend.stage_inputs.owner() == stage.stage);
        }
        SUBCASE("an update's certificate that certifies nothing is reused")
        {
            stage.write("radius");
            const uint64_t ordinal = stage.seal();
            REQUIRE(stage.updateReanchors(ordinal));
            REQUIRE(stage.backend.stage_inputs.reset());
            REQUIRE(provider::begin_stage_input_step(&stage.backend, at(static_cast<int64_t>(ordinal)), &step));
            CHECK(step.certificate.valid);
            CHECK(step.reanchor);
            CHECK(stage.backend.stage_inputs.owner() == nullptr);
        }
        SUBCASE("a valid record that certifies nothing re-anchors without an update")
        {
            stage.backend.owned_notified = true;
            stage.backend.owned_after = at(static_cast<int64_t>(anchored));
            stage.write("radius");
            const uint64_t ordinal = stage.seal();
            REQUIRE(provider::begin_stage_input_step(&stage.backend, at(static_cast<int64_t>(ordinal)), &step));
            CHECK(step.certificate.valid);
            CHECK_FALSE(step.certificate.range);
            CHECK(step.reanchor);
            // It invalidates as the standard update does.
            CHECK(stage.backend.attached_snapshot_pending);
            CHECK(stage.backend.attached_snapshot_ordinal == at(static_cast<int64_t>(ordinal)));
            CHECK_FALSE(stage.backend.owned_notified);
            CHECK(stage.backend.owned_after == 0);
        }
        SUBCASE("a re-anchor keeps a later pending notification")
        {
            stage.write("radius");
            const uint64_t ordinal = stage.seal();
            stage.backend.attached_snapshot_pending = true;
            stage.backend.attached_snapshot_ordinal = at(static_cast<int64_t>(ordinal)) + 1;
            REQUIRE(provider::begin_stage_input_step(&stage.backend, at(static_cast<int64_t>(ordinal)), &step));
            CHECK(step.reanchor);
            CHECK(stage.backend.attached_snapshot_pending);
            CHECK(stage.backend.attached_snapshot_ordinal == at(static_cast<int64_t>(ordinal)) + 1);
        }
        SUBCASE("a step at the last read, or without one, keeps today's behaviour")
        {
            REQUIRE(provider::begin_stage_input_step(&stage.backend, at(static_cast<int64_t>(anchored)), &step));
            CHECK_FALSE(step.certificate.valid);
            CHECK_FALSE(step.reanchor);
            stage.write("radius");
            const uint64_t ordinal = stage.seal();
            stage.backend.attached_pull_valid = false;
            REQUIRE(provider::begin_stage_input_step(&stage.backend, at(static_cast<int64_t>(ordinal)), &step));
            CHECK_FALSE(step.certificate.valid);
            CHECK_FALSE(step.reanchor);
            CHECK_FALSE(stage.backend.attached_snapshot_pending);
        }
    }

    TEST_CASE("Detaching releases the record reader and forgets the certificate")
    {
        RecordedStage stage;
        anchorAfterStructure(stage);
        const uint64_t ordinal = stage.seal();
        stage.update(ordinal);
        REQUIRE(stage.backend.stage_inputs_cert.valid);
        REQUIRE(stage.backend.stage_inputs.owner() == stage.stage);
        // This backend has no private stage, so the reset after the release fails and the stage stays attached.
        CHECK(be_detach_external_stage(&stage.backend) != 0);
        CHECK_FALSE(stage.backend.stage_inputs_cert.valid);
        CHECK(stage.backend.stage_inputs.owner() == nullptr);
    }
}
