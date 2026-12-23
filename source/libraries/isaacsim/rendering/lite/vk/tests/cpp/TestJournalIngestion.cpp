// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "provider/scene/transform_builder.h"
#include "provider/scene/transform_state.h"
#include "provider/scene/transform_transaction.h"
#include "provider/source/attribute_reader.h"
#include "provider/source/attribute_snapshot.h"
#include "provider/source/column_value_view.h"
#include "provider/source/numeric_snapshot_read.h"
#include "provider/stage/journal_ingestion.h"

#include <doctest/doctest.h>
#include <isaacsim/common/ovstage/TransformJournal.hpp>
#include <ovstage/ovstage.h>
#include <ovstage/ovstage_population.h>
#include <ovx/path_dictionary/path_dictionary.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <limits>
#include <optional>
#include <ostream>
#include <set>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace
{
using ovr::provider::stage::JournalIngestion;
using ovr::source::NumericSnapshotRead;
using ovr::source::PulledScene;
using Matrix = std::array<double, 16>;

Matrix translation(double x, double y, double z)
{
    return { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, x, y, z, 1 };
}

/**
 * @brief A populated OVStage instance, its retained snapshot and transform graph, and the journal steps a renderer
 * takes over it, driven through JournalIngestion as the stage backend drives it.
 */
class JournalFixture
{
public:
    explicit JournalFixture(const std::string& scene)
    {
        ovstage_instance_desc_t description{};
        REQUIRE(ovstage_create_instance(&description, &m_stage) == OVSTAGE_OK);
        const std::string text = "#usda 1.0\n" + scene;
        ovstage_population_desc_t population{};
        population.domains = OVSTAGE_POPULATION_DOMAIN_RENDERING;
        const auto opened = ovstage_population_open_usd_from_string_with_desc(
            m_stage, { text.data(), text.size() }, 1, 0, &population, 1);
        REQUIRE(opened.status == OVSTAGE_OK);
        REQUIRE(ovstage_population_wait_op(m_stage, opened.op_index, OVSTAGE_TIMEOUT_INFINITE, nullptr) == OVSTAGE_OK);
        seal(1);
    }

    ~JournalFixture()
    {
        (void)m_journal.reset();
        m_snapshot.reset();
        if (m_stage)
        {
            ovstage_destroy_instance(m_stage);
        }
    }

    JournalFixture(const JournalFixture&) = delete;
    JournalFixture& operator=(const JournalFixture&) = delete;

    void seal(ovstage_ordinal_t ordinal)
    {
        ovstage_write_floor_desc_t floor{};
        floor.ordinal = ordinal;
        floor.scope = OVSTAGE_SCOPE_ALL;
        REQUIRE(_complete(ovstage_advance_write_floor(m_stage, &floor)));
    }

    void writeMatrix(const std::string& path, const char* attribute, const Matrix& value, ovstage_ordinal_t ordinal)
    {
        Matrix matrix = value;
        int64_t shape = 1;
        DLTensor tensor{};
        tensor.data = matrix.data();
        tensor.device = DLDevice{ kDLCPU, 0 };
        tensor.ndim = 1;
        tensor.dtype = DLDataType{ kDLFloat, 64, 16 };
        tensor.shape = &shape;
        ovstage_write_data_t data{};
        data.tensors = &tensor;
        data.tensor_count = 1;
        data.semantic = OVSTAGE_SEMANTIC_MATRIX;
        _write(path, attribute, ordinal, data);
    }

    void writeReset(const std::string& path, bool reset, ovstage_ordinal_t ordinal)
    {
        uint8_t value = reset ? 1 : 0;
        int64_t shape = 1;
        DLTensor tensor{};
        tensor.data = &value;
        tensor.device = DLDevice{ kDLCPU, 0 };
        tensor.ndim = 1;
        tensor.dtype = DLDataType{ kDLBool, 8, 1 };
        tensor.shape = &shape;
        ovstage_write_data_t data{};
        data.tensors = &tensor;
        data.tensor_count = 1;
        _write(path, "omni:resetXformStack", ordinal, data);
    }

    /** @brief A physics publication: each body's world as its omni:xform, and the journal listing them. */
    void publish(const std::vector<std::pair<std::string, Matrix>>& bodies, ovstage_ordinal_t ordinal)
    {
        for (const auto& [path, world] : bodies)
        {
            writeMatrix(path, "omni:xform", world, ordinal);
        }
        writeJournal(bodies, ordinal);
    }

    void writeJournal(const std::vector<std::pair<std::string, Matrix>>& bodies, ovstage_ordinal_t ordinal)
    {
        using namespace isaacsim::common::ovstage;
        TransformJournalHeader header{};
        header.generation = 1;
        header.baseOrdinal = ordinal - 1;
        header.ordinal = ordinal;
        header.entryCount = bodies.size();
        std::vector<uint8_t> payload(sizeof(header) + bodies.size() * sizeof(TransformJournalEntry));
        std::memcpy(payload.data(), &header, sizeof(header));
        for (size_t index = 0; index < bodies.size(); ++index)
        {
            TransformJournalEntry entry{};
            entry.primPath = path(bodies[index].first).raw_id;
            std::copy(bodies[index].second.begin(), bodies[index].second.end(), entry.worldMatrix);
            std::memcpy(payload.data() + sizeof(header) + index * sizeof(entry), &entry, sizeof(entry));
        }
        int64_t shape[2] = { 1, static_cast<int64_t>(payload.size()) };
        DLTensor tensor{};
        tensor.data = payload.data();
        tensor.device = DLDevice{ kDLCPU, 0 };
        tensor.ndim = 2;
        tensor.dtype = DLDataType{ kDLUInt, 8, 1 };
        tensor.shape = shape;
        ovstage_write_data_t data{};
        data.tensors = &tensor;
        data.tensor_count = 1;
        data.is_array = true;
        _write(g_kTransformJournalPrimPath, g_kTransformJournalAttribute, ordinal, data);
    }

    /**
     * @brief Read the stage completely at @p ordinal, as a renderer's complete step does, and build the retained
     * transform graph from @p nodes (path, parent, world, reset), in parent-first order.
     */
    void acquire(ovstage_ordinal_t ordinal, const std::vector<std::tuple<std::string, std::string, Matrix, bool>>& nodes)
    {
        m_universe.clear();
        m_snapshot = NumericSnapshotRead::acquireRasterScene(m_stage, ordinal, true, &m_universe);
        REQUIRE(m_snapshot.has_value());
        REQUIRE(ovr::provider::stage::stage_attribute_count(m_stage, m_registry));
        std::vector<std::string> paths;
        for (const auto& node : nodes)
        {
            paths.push_back(std::get<0>(node));
        }
        ovr::scene::TransformBuilder builder(m_state, paths);
        for (size_t row = 0; row < nodes.size(); ++row)
        {
            const auto& [path, parent, world, reset] = nodes[row];
            ovr::scene::TransformValue value;
            value.authority = ovr::scene::Authority::World;
            std::copy(world.begin(), world.end(), value.value.begin());
            value.reset = reset;
            builder.set(row, parent, value);
        }
        m_state = std::move(builder).finish();
        m_retained = ordinal;
    }

    /** @brief Make the retained graph world-only, as a renderer that publishes stage worlds keeps it. */
    void worldsOnly()
    {
        auto pending = ovr::scene::TransformTransaction::prepareWorlds(m_state, m_workspace, m_state.generation(), {});
        pending.commit();
        REQUIRE(m_state.worldOnly());
    }

    /**
     * @brief An ordinary step through @p ordinal: fold the named @p attributes changed after the retained step into
     * the retained snapshot, as the ordinary path does for a window of existing values, keeping the snapshot and the
     * transform graph's generation.
     */
    void foldOrdinary(ovstage_ordinal_t ordinal, std::set<std::string> attributes)
    {
        REQUIRE(m_journal.flush(m_stage, *m_snapshot, m_retained));
        PulledScene delta;
        const ovstage_ordinal_t start = m_retained + 1;
        REQUIRE(ovr::source::pull_scene(m_stage, ordinal, &delta, &start, &attributes, true));
        REQUIRE_FALSE(delta.empty());
        NumericSnapshotRead::ValueUpdateScratch scratch;
        REQUIRE(m_snapshot->foldExistingValues(m_stage, m_retained, ordinal, delta, scratch));
        m_retained = ordinal;
    }

    /**
     * @brief An ordinary step through @p ordinal that reads the stage completely and diffs as a delta: the complete
     * read replaces the retained snapshot's contents in place, as the stage backend does for a window that deletes
     * values, keeping the snapshot object and the transform graph's generation.
     */
    void reacquire(ovstage_ordinal_t ordinal)
    {
        REQUIRE(m_journal.flush(m_stage, *m_snapshot, m_retained));
        std::set<std::string> universe;
        auto snapshot = NumericSnapshotRead::acquireRasterScene(m_stage, ordinal, true, &universe);
        REQUIRE(snapshot.has_value());
        const NumericSnapshotRead* address = &*m_snapshot;
        m_snapshot = std::move(snapshot);
        REQUIRE(&*m_snapshot == address);
        m_universe = std::move(universe);
        REQUIRE(ovr::provider::stage::stage_attribute_count(m_stage, m_registry));
        m_retained = ordinal;
    }

    /** @brief Delete @p prim's @p attribute at @p ordinal, or the whole prim when @p attribute is null. */
    void erase(const std::string& prim, const char* attribute, ovstage_ordinal_t ordinal)
    {
        auto* dictionary = ovstage_get_path_dictionary(m_stage);
        const ovx_primpath_t id = path(prim);
        ovx_primpath_list_t list = OVX_INVALID_PRIMPATH_LIST;
        REQUIRE(path_dictionary_create_path_list_from_paths(dictionary, &id, 1, &list).status == OVX_API_SUCCESS);
        ovstage_query_handle_t query = OVSTAGE_INVALID_QUERY_HANDLE;
        REQUIRE(ovstage_query_from_path_list(m_stage, list, &query) == OVSTAGE_OK);
        ovx_token_or_string_t name{};
        name.token = OVX_INVALID_TOKEN;
        name.string = ovx_string_t{ attribute, attribute ? std::strlen(attribute) : 0 };
        const bool erased =
            _complete(ovstage_delete_attributes(m_stage, query, attribute ? &name : nullptr, attribute ? 1 : 0, ordinal));
        CHECK(_complete(ovstage_release_query(m_stage, query)));
        CHECK(path_dictionary_release_path_list_reference(dictionary, list).status == OVX_API_SUCCESS);
        REQUIRE(erased);
    }

    /**
     * @brief Each transform cell of @p prims ("prim:attribute") whose presence or bytes in the retained snapshot differ
     * from a complete read of the stage at the retained step; empty when they all match.
     */
    std::vector<std::string> differencesFromReread(const std::vector<std::string>& prims)
    {
        constexpr const char* attributes[] = { "omni:xform", "omni:fabric:localMatrix", "localMatrix",
                                               "omni:fabric:worldMatrix", "omni:resetXformStack" };
        const auto reread = NumericSnapshotRead::acquireRasterScene(m_stage, m_retained, true);
        REQUIRE(reread.has_value());
        std::vector<std::string> differences;
        for (const auto& prim : prims)
        {
            for (const char* attribute : attributes)
            {
                const auto* retained = m_snapshot->find(path(prim), token(attribute));
                const auto* current = reread->find(path(prim), token(attribute));
                const bool present = retained && !retained->deleted;
                if (present != (current && !current->deleted) ||
                    (present &&
                     !std::ranges::equal(ovr::source::columnBytes(*retained), ovr::source::columnBytes(*current))))
                {
                    differences.push_back(prim + ":" + attribute);
                }
            }
        }
        return differences;
    }

    const std::set<std::string>& universe() const
    {
        return m_universe;
    }

    JournalIngestion::Inputs inputs(ovstage_ordinal_t end)
    {
        JournalIngestion::Inputs in;
        in.stage = m_stage;
        in.previous = m_retained;
        in.end = end;
        in.window_start = m_retained + 1;
        in.snapshot = &*m_snapshot;
        in.universe = &m_universe;
        in.state = &m_state;
        in.workspace = &m_workspace;
        in.registry_attributes = m_registry;
        return in;
    }

    /**
     * @brief One journal step at @p end, as the stage backend takes it: prepare, then the certified pose-only path
     * when @p poseOnly (certified by the stage input record when @p record, else by input_window.v2 alone), and the
     * residual proof when that refuses or @p poseOnly is false; apply, commit and record the step.
     * @return Whether the step was published; a refused step changes nothing.
     */
    bool step(ovstage_ordinal_t end, bool poseOnly = false, bool record = true)
    {
        m_inputs = inputs(end);
        m_inputs.pose_only_window = poseOnly;
        if (!m_journal.prepare(m_inputs))
        {
            return false;
        }
        bool certified = poseOnly && m_journal.certifyPoseOnly(m_inputs, record);
        if (!certified)
        {
            certified = m_journal.prove(m_inputs);
        }
        std::optional<ovr::scene::TransformTransaction> transaction;
        if (!certified || !m_journal.apply(m_inputs, transaction))
        {
            return false;
        }
        transaction->commit();
        m_journal.commitPending(m_inputs);
        m_journal.published(end);
        m_retained = end;
        return true;
    }

    /** @brief Commit and record a journal step that @p in prepared and applied as @p transaction. */
    void commit(const JournalIngestion::Inputs& in, std::optional<ovr::scene::TransformTransaction>& transaction)
    {
        REQUIRE(transaction.has_value());
        transaction->commit();
        m_journal.commitPending(in);
        m_journal.published(in.end);
        m_retained = in.end;
    }

    /** @brief Fold every pending journal step into the retained snapshot. */
    void flush()
    {
        REQUIRE(m_journal.flush(m_stage, *m_snapshot, m_retained));
    }

    /** @brief The retained snapshot's cell of @p prim's @p attribute: its matrix and ordinal. */
    std::pair<Matrix, ovstage_ordinal_t> cell(const std::string& prim, const char* attribute)
    {
        const auto* column = m_snapshot->find(m_snapshot->primId(prim), token(attribute));
        REQUIRE(column);
        REQUIRE(ovr::source::canonicalTransformColumn(*column));
        Matrix value{};
        std::memcpy(value.data(), column->bytes.data(), sizeof(value));
        return { value, column->ordinal };
    }

    /** @brief Whether @p prim is a prim of the retained snapshot. */
    bool holds(const std::string& prim)
    {
        return m_snapshot->contains_prim(path(prim));
    }

    bool retains(const std::string& prim, const char* attribute)
    {
        const auto* column = m_snapshot->find(m_snapshot->primId(prim), token(attribute));
        return column && !column->deleted;
    }

    ovx_primpath_t path(const std::string& text)
    {
        const ovx_string_t value{ text.c_str(), text.size() };
        ovx_primpath_t result = OVX_INVALID_PRIMPATH;
        REQUIRE(path_dictionary_create_paths_from_strings(ovstage_get_path_dictionary(m_stage), &value, 1, &result).status ==
                OVX_API_SUCCESS);
        return result;
    }

    ovx_token_t token(const char* text)
    {
        const ovx_string_t value{ text, std::strlen(text) };
        ovx_token_t result = OVX_INVALID_TOKEN;
        REQUIRE(path_dictionary_create_tokens_from_strings(ovstage_get_path_dictionary(m_stage), &value, 1, &result).status ==
                OVX_API_SUCCESS);
        return result;
    }

    JournalIngestion& journal()
    {
        return m_journal;
    }

    const ovr::scene::TransformState& state() const
    {
        return m_state;
    }

    ovstage_ordinal_t retained() const
    {
        return m_retained;
    }

private:
    void _write(const std::string& prim, const char* attribute, ovstage_ordinal_t ordinal, const ovstage_write_data_t& data)
    {
        auto* dictionary = ovstage_get_path_dictionary(m_stage);
        const ovx_primpath_t id = path(prim);
        ovx_primpath_list_t list = OVX_INVALID_PRIMPATH_LIST;
        REQUIRE(path_dictionary_create_path_list_from_paths(dictionary, &id, 1, &list).status == OVX_API_SUCCESS);
        ovstage_query_handle_t query = OVSTAGE_INVALID_QUERY_HANDLE;
        REQUIRE(ovstage_query_from_path_list(m_stage, list, &query) == OVSTAGE_OK);
        ovx_token_or_string_t name{};
        name.token = OVX_INVALID_TOKEN;
        name.string = ovx_string_t{ attribute, std::strlen(attribute) };
        const bool wrote =
            _complete(ovstage_write_attribute(m_stage, query, name, ordinal, data, OVSTAGE_PRIM_MODE_UPSERT));
        CHECK(_complete(ovstage_release_query(m_stage, query)));
        CHECK(path_dictionary_release_path_list_reference(dictionary, list).status == OVX_API_SUCCESS);
        REQUIRE(wrote);
    }

    bool _complete(ovstage_enqueue_result_t operation)
    {
        if (operation.status != OVSTAGE_OK || operation.op_index == OVSTAGE_INVALID_OP_ID)
        {
            return false;
        }
        ovstage_op_wait_result_t wait{};
        const bool waited = ovstage_wait_op(m_stage, operation.op_index, OVSTAGE_TIMEOUT_INFINITE, &wait) == OVSTAGE_OK &&
                            wait.error_op_id_count == 0;
        return ovstage_release_op(m_stage, operation.op_index) == OVSTAGE_OK && waited;
    }

    ovstage_instance_t* m_stage = nullptr;
    std::optional<NumericSnapshotRead> m_snapshot;
    std::set<std::string> m_universe;
    size_t m_registry = 0;
    ovr::scene::TransformState m_state;
    ovr::scene::TransformWorkspace m_workspace;
    JournalIngestion m_journal;
    JournalIngestion::Inputs m_inputs;
    ovstage_ordinal_t m_retained = 0;
};

constexpr const char* g_kBodyScene = R"usda(
def Xform "Body"
{
}
)usda";

/**
 * @brief /Body as a physics body that a producer has published once, at ordinal 2, with an independent localMatrix
 * when @p localMatrix is set, then read completely at 2.
 */
void startBody(JournalFixture& fixture, bool reset, bool localMatrix)
{
    fixture.writeReset("/Body", reset, 2);
    if (localMatrix)
    {
        fixture.writeMatrix("/Body", "localMatrix", translation(5, 5, 5), 2);
    }
    fixture.publish({ { "/Body", translation(1, 0, 0) } }, 2);
    fixture.seal(2);
    fixture.acquire(2, { { "/Body", "", translation(1, 0, 0), reset } });
}

/** @brief What a journal step decided, through apply(), without committing it. */
struct Outcome
{
    bool prepared{};
    bool eligible{};
    bool certified{};
    bool applied{};
    std::string refusal;

    bool operator==(const Outcome&) const = default;
};

std::ostream& operator<<(std::ostream& stream, const Outcome& outcome)
{
    return stream << "prepared=" << outcome.prepared << " eligible=" << outcome.eligible
                  << " certified=" << outcome.certified << " applied=" << outcome.applied << " refusal=\""
                  << outcome.refusal << "\"";
}

/**
 * @brief prepare(), then certifyPoseOnly() (stage input record) when @p in allows it, and prove() when that refuses or
 * is not allowed; apply().
 */
Outcome attempt(JournalIngestion& journal,
                const JournalIngestion::Inputs& in,
                std::optional<ovr::scene::TransformTransaction>& transaction)
{
    Outcome outcome;
    transaction.reset();
    outcome.prepared = journal.prepare(in);
    if (outcome.prepared)
    {
        outcome.eligible = journal.poseOnlyEligible();
        outcome.certified = in.pose_only_window && journal.certifyPoseOnly(in, true);
        if (!outcome.certified)
        {
            outcome.certified = journal.prove(in);
        }
        outcome.applied = outcome.certified && journal.apply(in, transaction);
    }
    outcome.refusal = journal.refusal();
    return outcome;
}

/** @brief A journal driver (/Body), two other transforms and a prim without a world (/Look). */
constexpr const char* g_kDriverScene = R"usda(
def Xform "Body"
{
}
def Xform "Other"
{
}
def Xform "Keep"
{
}
def Material "Look"
{
}
)usda";

const std::vector<std::string> g_kDriverScenePrims = { "/Body", "/Other", "/Keep", "/Look", "/New", "/Gone" };

/**
 * @brief g_kDriverScene at ordinal 2, read completely: /Body is a journal driver that resets its stack when @p reset
 * is set (otherwise a soft driver), with an independent localMatrix when @p localMatrix is set; /Other has a world and
 * a localMatrix, and /Keep an omni:xform, so that deleting one prim's spelling leaves the stage's attribute names
 * unchanged.
 */
void startDriverScene(JournalFixture& fixture, bool localMatrix, bool reset = true)
{
    fixture.writeReset("/Body", reset, 2);
    if (localMatrix)
    {
        fixture.writeMatrix("/Body", "localMatrix", translation(5, 5, 5), 2);
    }
    fixture.writeMatrix("/Other", "localMatrix", translation(0, 5, 0), 2);
    fixture.writeMatrix("/Other", "omni:fabric:worldMatrix", translation(0, 5, 0), 2);
    fixture.writeMatrix("/Keep", "omni:xform", translation(0, 0, 7), 2);
    fixture.publish({ { "/Body", translation(1, 0, 0) } }, 2);
    fixture.seal(2);
    fixture.acquire(2, { { "/Body", "", translation(1, 0, 0), true },
                         { "/Other", "", translation(0, 5, 0), false },
                         { "/Keep", "", translation(0, 0, 7), false } });
}

/** @brief An ordinary step's change to the scene between two journal steps (see the differential test). */
enum class OrdinaryChange
{
    eNone,
    eResetCleared,
    eResetSet,
    eDriverLocalMatrixDeleted,
    eDriverLocalMatrixAdded,
    eDriverXformDeleted,
    eDriverWorldDeleted,
    eOtherWorldDeleted,
    eOtherWorldAdded,
    ePrimAdded,
    eOtherReplaced,
    eDriverReplaced,
    eDriverJoined,
};

} // namespace

TEST_SUITE("isaacsim.rendering.lite.vk journal ingestion")
{
    TEST_CASE("A journal step leaves a retained local spelling that its producer did not write")
    {
        bool poseOnly = false;
        SUBCASE("proven window")
        {
            poseOnly = false;
        }
        SUBCASE("pose-only window")
        {
            poseOnly = true;
        }
        JournalFixture fixture(g_kBodyScene);
        startBody(fixture, true, true);
        REQUIRE(fixture.retains("/Body", "omni:xform"));
        REQUIRE(fixture.retains("/Body", "localMatrix"));
        const auto before = fixture.cell("/Body", "localMatrix");

        // The producer writes omni:xform alone, which OVStage also reports as omni:fabric:localMatrix.
        fixture.publish({ { "/Body", translation(2, 0, 0) } }, 3);
        fixture.seal(3);
        const bool published = fixture.step(3, poseOnly);
        fixture.flush();

        const auto after = fixture.cell("/Body", "localMatrix");
        CHECK(after.first == before.first);
        CHECK(after.second == before.second);
        // The step cannot fold localMatrix with the other spellings, so it refuses and leaves them all to the
        // ordinary path.
        CHECK_FALSE(published);
        CHECK(fixture.journal().refusal() == "partial producer locals");
    }

    TEST_CASE("A journal step without an independent local spelling keeps taking the journal")
    {
        bool poseOnly = false;
        SUBCASE("proven window")
        {
            poseOnly = false;
        }
        SUBCASE("pose-only window")
        {
            poseOnly = true;
        }
        JournalFixture fixture(g_kBodyScene);
        startBody(fixture, true, false);
        fixture.publish({ { "/Body", translation(2, 0, 0) } }, 3);
        fixture.seal(3);
        REQUIRE_MESSAGE(fixture.step(3, poseOnly), fixture.journal().refusal());
        fixture.flush();
        CHECK(fixture.cell("/Body", "omni:xform") == std::make_pair(translation(2, 0, 0), ovstage_ordinal_t{ 3 }));
    }

    TEST_CASE("A journal step after an ordinary step that flips a driver's reset reads the reset again")
    {
        bool initial = true;
        SUBCASE("reset cleared")
        {
            initial = true;
        }
        SUBCASE("reset set")
        {
            initial = false;
        }
        JournalFixture fixture(g_kBodyScene);
        startBody(fixture, initial, false);
        fixture.publish({ { "/Body", translation(2, 0, 0) } }, 3);
        fixture.seal(3);
        // Either body takes the journal: the other is a soft driver, whose local write the named proof accepts.
        CHECK_MESSAGE(fixture.step(3), fixture.journal().refusal());
        // A driver that resets is posed from the journal; one that keeps its stack is read, which a pose-only window
        // does only in a world-only graph.
        REQUIRE(fixture.journal().poseOnlyEligible() == (initial || fixture.state().worldOnly()));
        const uint64_t generation = fixture.state().generation();
        // An ordinary step at 4 writes the flipped reset; the snapshot and the graph's generation stay.
        fixture.writeReset("/Body", !initial, 4);
        fixture.seal(4);
        fixture.foldOrdinary(
            4, { "omni:resetXformStack", "omni:fabric:resetXformStack", "omni:xform", "omni:fabric:localMatrix" });
        REQUIRE(fixture.state().generation() == generation);

        fixture.publish({ { "/Body", translation(3, 0, 0) } }, 5);
        fixture.seal(5);
        REQUIRE(fixture.journal().prepare(fixture.inputs(5)));
        CHECK(fixture.journal().poseOnlyEligible() == (!initial || fixture.state().worldOnly()));
        // After a step that was not a journal publication, every value-derived binding cache is rebuilt.
        CHECK(fixture.journal().stats().rebound);
    }

    TEST_CASE("A body whose children hold no transform stays pose-only eligible")
    {
        // A Material below a body is no prim the pose-only window reads, so it does not make the body ineligible.
        JournalFixture fixture(R"usda(
def Xform "Body"
{
    def Material "Look"
    {
    }
}
)usda");
        fixture.writeReset("/Body", true, 2);
        fixture.publish({ { "/Body", translation(1, 0, 0) } }, 2);
        fixture.seal(2);
        // The Material is a graph node below the body, which moves, so apply() reaches it.
        fixture.acquire(
            2, { { "/Body", "", translation(1, 0, 0), true }, { "/Body/Look", "/Body", translation(1, 0, 0), false } });
        fixture.worldsOnly();
        fixture.publish({ { "/Body", translation(2, 0, 0) } }, 3);
        fixture.seal(3);
        REQUIRE_MESSAGE(fixture.step(3, true), fixture.journal().refusal());
        CHECK(fixture.journal().poseOnlyEligible());
        CHECK(fixture.journal().stats().pose_only);
        CHECK(fixture.journal().stats().pose_only_prims == 0);
    }

    TEST_CASE("A body that keeps its stack and retains an independent localMatrix is not pose-only eligible")
    {
        JournalFixture fixture(g_kBodyScene);
        startBody(fixture, false, true);
        fixture.publish({ { "/Body", translation(2, 0, 0) } }, 3);
        fixture.seal(3);
        (void)fixture.step(3, true);
        CHECK_FALSE(fixture.journal().poseOnlyEligible());
        CHECK_FALSE(fixture.journal().stats().pose_only);
        CHECK(fixture.journal().stats().pose_only_refusal == "pose-only window ineligible");
    }

    TEST_CASE("A window that only input_window.v2 certifies leaves a body that keeps its stack to the named proof")
    {
        // The v2 flag certifies only the bodies' resetting locals; reading the pose-only set needs the stage input
        // record.
        JournalFixture fixture(g_kBodyScene);
        startBody(fixture, false, false);
        fixture.worldsOnly();
        fixture.publish({ { "/Body", translation(2, 0, 0) } }, 3);
        fixture.seal(3);
        // The fixture's graph holds only /Body, so the named proof that follows may refuse; only the pose-only
        // attempt matters here.
        (void)fixture.step(3, true, false);
        CHECK(fixture.journal().stats().pose_only_prims == 1);
        CHECK_FALSE(fixture.journal().stats().pose_only);
        CHECK(fixture.journal().stats().pose_only_refusal == "pose-only set needs the stage input record");
    }

    TEST_CASE("A refused journal step leaves no edit marks for the next step")
    {
        JournalFixture fixture(R"usda(
def Xform "Parent"
{
    def Xform "Child"
    {
    }
}
)usda");
        fixture.writeJournal({ { "/Parent", translation(0, 0, 0) }, { "/Parent/Child", translation(0, 0, 0) } }, 2);
        fixture.seal(2);
        fixture.acquire(2, { { "/Parent", "", translation(0, 0, 0), false },
                             { "/Parent/Child", "/Parent", translation(0, 0, 0), false } });

        // The first entry changes and the second is not finite: apply() refuses after marking the first.
        fixture.writeJournal({ { "/Parent", translation(1, 0, 0) },
                               { "/Parent/Child", translation(std::numeric_limits<double>::infinity(), 0, 0) } },
                             3);
        fixture.seal(3);
        auto in = fixture.inputs(3);
        REQUIRE(fixture.journal().prepare(in));
        std::optional<ovr::scene::TransformTransaction> transaction;
        REQUIRE_FALSE(fixture.journal().apply(in, transaction));
        CHECK(fixture.journal().refusal() == "non-finite journal world");

        // Nothing moved: neither the parent nor its child needs an edit.
        fixture.writeJournal({ { "/Parent", translation(0, 0, 0) }, { "/Parent/Child", translation(0, 0, 0) } }, 4);
        fixture.seal(4);
        in = fixture.inputs(4);
        REQUIRE(fixture.journal().prepare(in));
        REQUIRE(fixture.journal().apply(in, transaction));
        CHECK(fixture.journal().stats().edits == 0);
        CHECK(transaction->affectedNodes().empty());
    }

    TEST_CASE("A journal step after an ordinary step decides as a newly bound journal step would")
    {
        // The ordinary step changes a value that the driver binding derives from, in place: the snapshot object, its
        // revision, the graph's generation, the stage's attribute names and the driver list all stay.
        OrdinaryChange change = OrdinaryChange::eNone;
        SUBCASE("nothing the binding reads")
        {
            change = OrdinaryChange::eNone;
        }
        SUBCASE("a driver's reset cleared")
        {
            change = OrdinaryChange::eResetCleared;
        }
        SUBCASE("a soft driver's reset set")
        {
            change = OrdinaryChange::eResetSet;
        }
        SUBCASE("a driver's localMatrix deleted")
        {
            change = OrdinaryChange::eDriverLocalMatrixDeleted;
        }
        SUBCASE("a driver's localMatrix added")
        {
            change = OrdinaryChange::eDriverLocalMatrixAdded;
        }
        SUBCASE("a driver's omni:xform deleted")
        {
            change = OrdinaryChange::eDriverXformDeleted;
        }
        SUBCASE("a driver's world deleted")
        {
            change = OrdinaryChange::eDriverWorldDeleted;
        }
        SUBCASE("another prim's world deleted")
        {
            change = OrdinaryChange::eOtherWorldDeleted;
        }
        SUBCASE("a world added to another prim")
        {
            change = OrdinaryChange::eOtherWorldAdded;
        }
        SUBCASE("a prim added")
        {
            change = OrdinaryChange::ePrimAdded;
        }
        SUBCASE("a prim without a world replaced by another prim")
        {
            change = OrdinaryChange::eOtherReplaced;
        }
        SUBCASE("the driver prim replaced by another prim")
        {
            change = OrdinaryChange::eDriverReplaced;
        }
        SUBCASE("a listed driver that was not a prim becomes one")
        {
            change = OrdinaryChange::eDriverJoined;
        }
        for (const bool poseOnly : { false, true })
        {
            CAPTURE(poseOnly);
            JournalFixture fixture(g_kDriverScene);
            startDriverScene(
                fixture, change == OrdinaryChange::eDriverLocalMatrixDeleted, change != OrdinaryChange::eResetSet);
            // A journal step binds the drivers. When /Gone joins later, the journal already lists it although it is
            // not a prim yet.
            const bool joined = change == OrdinaryChange::eDriverJoined;
            fixture.writeMatrix("/Body", "omni:xform", translation(2, 0, 0), 3);
            if (joined)
            {
                fixture.writeJournal({ { "/Body", translation(2, 0, 0) }, { "/Gone", translation(7, 0, 0) } }, 3);
            }
            else
            {
                fixture.writeJournal({ { "/Body", translation(2, 0, 0) } }, 3);
            }
            fixture.seal(3);
            (void)fixture.step(3, poseOnly);
            REQUIRE(fixture.journal().stats().rebound);
            REQUIRE_FALSE(fixture.holds("/Gone"));
            const std::set<std::string> universe = fixture.universe();

            switch (change)
            {
            case OrdinaryChange::eNone:
                fixture.writeMatrix("/Keep", "omni:xform", translation(0, 0, 8), 4);
                break;
            case OrdinaryChange::eResetCleared:
                fixture.writeReset("/Body", false, 4);
                break;
            case OrdinaryChange::eResetSet:
                fixture.writeReset("/Body", true, 4);
                break;
            case OrdinaryChange::eDriverLocalMatrixDeleted:
                fixture.erase("/Body", "localMatrix", 4);
                break;
            case OrdinaryChange::eDriverLocalMatrixAdded:
                fixture.writeMatrix("/Body", "localMatrix", translation(5, 5, 5), 4);
                break;
            case OrdinaryChange::eDriverXformDeleted:
                // OVStage deletes the value under its fabric name; deleting omni:xform by name leaves it.
                fixture.erase("/Body", "omni:fabric:localMatrix", 4);
                break;
            case OrdinaryChange::eDriverWorldDeleted:
                fixture.erase("/Body", "omni:fabric:worldMatrix", 4);
                break;
            case OrdinaryChange::eOtherWorldDeleted:
                fixture.erase("/Other", "omni:fabric:worldMatrix", 4);
                break;
            case OrdinaryChange::eOtherWorldAdded:
                REQUIRE_FALSE(fixture.retains("/Look", "omni:fabric:worldMatrix"));
                fixture.writeMatrix("/Look", "omni:fabric:worldMatrix", translation(0, 9, 0), 4);
                break;
            case OrdinaryChange::ePrimAdded:
                fixture.writeMatrix("/New", "omni:fabric:worldMatrix", translation(0, 9, 0), 4);
                break;
            case OrdinaryChange::eOtherReplaced:
                REQUIRE(fixture.holds("/Look"));
                REQUIRE_FALSE(fixture.retains("/Look", "omni:fabric:worldMatrix"));
                fixture.erase("/Look", nullptr, 4);
                fixture.writeMatrix("/New", "omni:fabric:worldMatrix", translation(0, 9, 0), 4);
                break;
            case OrdinaryChange::eDriverReplaced:
                fixture.erase("/Body", nullptr, 4);
                fixture.writeMatrix("/New", "omni:fabric:worldMatrix", translation(0, 9, 0), 4);
                break;
            case OrdinaryChange::eDriverJoined:
                // A resetting body, published through its local as the other bodies are: a pose-only window
                // certifies only resetting locals and their worlds.
                fixture.writeReset("/Gone", true, 4);
                fixture.writeMatrix("/Gone", "omni:xform", translation(7, 0, 0), 4);
                fixture.writeMatrix("/Gone", "omni:fabric:worldMatrix", translation(7, 0, 0), 4);
                break;
            }
            fixture.seal(4);
            fixture.reacquire(4);
            REQUIRE(fixture.universe() == universe);
            // The ordinary step changed what the scenario says.
            switch (change)
            {
            case OrdinaryChange::eDriverLocalMatrixDeleted:
                REQUIRE_FALSE(fixture.retains("/Body", "localMatrix"));
                break;
            case OrdinaryChange::eDriverLocalMatrixAdded:
                REQUIRE(fixture.retains("/Body", "localMatrix"));
                break;
            case OrdinaryChange::eDriverXformDeleted:
                REQUIRE_FALSE(fixture.retains("/Body", "omni:xform"));
                break;
            case OrdinaryChange::eDriverWorldDeleted:
                REQUIRE_FALSE(fixture.retains("/Body", "omni:fabric:worldMatrix"));
                break;
            case OrdinaryChange::eOtherWorldDeleted:
                REQUIRE_FALSE(fixture.retains("/Other", "omni:fabric:worldMatrix"));
                break;
            case OrdinaryChange::eDriverReplaced:
                REQUIRE_FALSE(fixture.holds("/Body"));
                break;
            case OrdinaryChange::eOtherReplaced:
                REQUIRE_FALSE(fixture.holds("/Look"));
                break;
            default:
                break;
            }
            // The prim whose world appeared, if any.
            const char* gained = change == OrdinaryChange::eOtherWorldAdded ? "/Look" :
                                 change == OrdinaryChange::ePrimAdded || change == OrdinaryChange::eOtherReplaced ||
                                         change == OrdinaryChange::eDriverReplaced ?
                                                                              "/New" :
                                                                              nullptr;
            if (gained)
            {
                REQUIRE(fixture.retains(gained, "omni:fabric:worldMatrix"));
            }
            if (joined)
            {
                REQUIRE(fixture.retains("/Gone", "omni:fabric:worldMatrix"));
            }
            // In a proven window that world moves too, which only a binding that knows it refuses. (A host certifies
            // a pose-only window only when nothing but the journal's bodies moved.)
            const bool moveGained = gained && !poseOnly;
            if (moveGained)
            {
                fixture.writeMatrix(gained, "omni:fabric:worldMatrix", translation(0, 9, 1), 5);
            }

            // The producer still lists /Body; it writes no local for a body that is gone, and only the world of a body
            // that has no local.
            if (change == OrdinaryChange::eDriverReplaced)
            {
                fixture.writeJournal({ { "/Body", translation(3, 0, 0) } }, 5);
            }
            else if (change == OrdinaryChange::eDriverXformDeleted)
            {
                fixture.writeMatrix("/Body", "omni:fabric:worldMatrix", translation(3, 0, 0), 5);
                fixture.writeJournal({ { "/Body", translation(3, 0, 0) } }, 5);
            }
            else if (joined)
            {
                fixture.writeMatrix("/Gone", "omni:fabric:worldMatrix", translation(8, 0, 0), 5);
                fixture.publish({ { "/Body", translation(3, 0, 0) }, { "/Gone", translation(8, 0, 0) } }, 5);
            }
            else
            {
                fixture.publish({ { "/Body", translation(3, 0, 0) } }, 5);
            }
            fixture.seal(5);
            auto in = fixture.inputs(5);
            in.pose_only_window = poseOnly;
            std::optional<ovr::scene::TransformTransaction> transaction;
            JournalIngestion reference;
            const Outcome expected = attempt(reference, in, transaction);
            transaction.reset();
            REQUIRE(reference.reset());
            const Outcome actual = attempt(fixture.journal(), in, transaction);
            INFO("expected " << expected);
            CHECK(actual == expected);
            if (moveGained)
            {
                CHECK_FALSE(expected.applied);
            }
            if (change == OrdinaryChange::eNone)
            {
                CHECK(actual.applied);
            }
            // The binding's residual-transform caches (the soft/hard partition, the polled baseline) come from values,
            // so every journal step after one that was not a journal publication rebinds.
            CHECK(fixture.journal().stats().rebound);
            if (actual.applied)
            {
                fixture.commit(in, transaction);
                fixture.flush();
                std::string differences;
                for (const auto& cell : fixture.differencesFromReread(g_kDriverScenePrims))
                {
                    differences += cell + " ";
                }
                CHECK_MESSAGE(differences.empty(), differences);
            }
        }
    }

    TEST_CASE("Journal steps refused between ordinary steps rebind after each ordinary step")
    {
        JournalFixture fixture(g_kDriverScene);
        startDriverScene(fixture, false);
        // The journal also lists /Gone, which is not a prim: a listed driver that the binding does not retain.
        const auto publish = [&](double x, ovstage_ordinal_t ordinal)
        {
            fixture.writeMatrix("/Body", "omni:xform", translation(x, 0, 0), ordinal);
            fixture.writeJournal({ { "/Body", translation(x, 0, 0) }, { "/Gone", translation(7, 0, 0) } }, ordinal);
        };
        publish(2, 3);
        fixture.seal(3);
        REQUIRE_MESSAGE(fixture.step(3), fixture.journal().refusal());
        REQUIRE_FALSE(fixture.holds("/Gone"));
        for (ovstage_ordinal_t ordinal = 4; ordinal < 8; ++ordinal)
        {
            CAPTURE(ordinal);
            // Another prim's world moves on every step, which the journal cannot certify.
            fixture.writeMatrix("/Other", "omni:fabric:worldMatrix", translation(0, 5, double(ordinal)), ordinal);
            publish(double(ordinal), ordinal);
            fixture.seal(ordinal);
            std::optional<ovr::scene::TransformTransaction> transaction;
            const Outcome outcome = attempt(fixture.journal(), fixture.inputs(ordinal), transaction);
            CHECK_FALSE(outcome.applied);
            CHECK(outcome.refusal.find("world change /Other") != std::string::npos);
            // Only the first attempt follows a journal publication.
            CHECK(fixture.journal().stats().rebound == (ordinal > 4));
            // The ordinary step takes the window.
            fixture.reacquire(ordinal);
        }
    }

    TEST_CASE("A journal window that retained history no longer covers is refused before the driver binding")
    {
        JournalFixture fixture(g_kDriverScene);
        startDriverScene(fixture, false);
        fixture.publish({ { "/Body", translation(2, 0, 0) } }, 3);
        fixture.seal(3);
        REQUIRE_MESSAGE(fixture.step(3), fixture.journal().refusal());
        // An ordinary step, then floor advances that the renderer does not take.
        fixture.writeMatrix("/Keep", "omni:xform", translation(0, 0, 8), 4);
        fixture.seal(4);
        fixture.reacquire(4);
        ovstage_ordinal_t ordinal = 4;
        for (int advance = 0; advance < 16; ++advance)
        {
            ++ordinal;
            fixture.writeMatrix("/Keep", "omni:xform", translation(0, 0, double(ordinal)), ordinal);
            fixture.seal(ordinal);
        }
        ++ordinal;
        fixture.publish({ { "/Body", translation(3, 0, 0) } }, ordinal);
        fixture.seal(ordinal);

        auto in = fixture.inputs(ordinal);
        REQUIRE_FALSE(fixture.journal().prepare(in));
        CHECK(fixture.journal().refusal() == "history frontier");
        CHECK_FALSE(fixture.journal().stats().rebound);

        // A window the caller may certify pose-only needs no history.
        in.pose_only_window = true;
        std::optional<ovr::scene::TransformTransaction> transaction;
        const Outcome outcome = attempt(fixture.journal(), in, transaction);
        CHECK_MESSAGE(outcome.applied, outcome);
        CHECK(outcome.eligible);
    }
}
