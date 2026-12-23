// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "journal_ingestion.h"

#include "ovgl_viewport_lights.h"
#include "provider/source/column_value_view.h"
#include "provider/source/path_name_reader.h"
#include "provider/source/preserved_history.h"
#include "provider/source/read_group_rows.h"
#include "provider/source/stage_api.h"
#include <ovx/path_dictionary/path_dictionary.h>
#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <iterator>
#include <type_traits>

namespace ovr::provider::stage {
using namespace ovr::source;
namespace {
using Clock = std::chrono::steady_clock;
double elapsed_ms(Clock::time_point start, Clock::time_point end) {
    return std::chrono::duration<double, std::milli>(end - start).count();
}
static_assert(std::is_same_v<decltype(ovx_primpath_t::raw_id), uint64_t>, "Journal path identities are public path IDs");

// Both world spellings select the absolute authority (see selectTransforms).
constexpr const char* kWorldSpellings[] = {"omni:fabric:worldMatrix", "worldMatrix"};
// Local transform spellings a producer may publish a driver's pose through,
// and the reset spellings that make that local its world.
constexpr const char* kLocalNames[] = {"omni:xform", "omni:fabric:localMatrix", "localMatrix"};
constexpr const char* kResetNames[] = {"omni:resetXformStack", "omni:fabric:resetXformStack"};
// Columns that ordinary range reads always request because they can first
// appear on a known prim without a population re-anchor (see pull_range).
constexpr const char* kDirectAttributes[] = {
    "omni:xform", "omni:resetXformStack",
    "focalLength", "horizontalAperture", "verticalAperture",
    "horizontalApertureOffset", "verticalApertureOffset", "clippingRange",
    "primvars:displayColor", "primvars:displayOpacity",
    "primvars:displayOpacity:indices", "primvars:displayOpacity:interpolation"};

// The ordinary path discards these renderer-owned viewport lights from every
// window (discard_viewport_light_collisions); the proof matches that policy.
void discard_viewport_lights(ovr::source::PulledScene& rows) {
    for (const char* path : ovgl::detail::kViewportLightPaths) rows.erase(path);
}

bool canonical_matrix_group(const ovr::source::ReadColumn& group, size_t bytes) {
    if (group.is_array || group.semantic != OVSTAGE_SEMANTIC_MATRIX || bytes != sizeof(ovr::scene::Transform) ||
        !group.data.tensors || group.data.tensor_count != 1) return false;
    const auto dtype = group.data.tensors[0].dtype;
    return dtype.code == kDLFloat && dtype.bits == 64 && dtype.lanes == 16;
}

// Rows of the all-prims residual read. Only a driver's retained local
// transform spellings may change, and only as the producer writes them: under
// a reset transform stack, at the journal ordinal, with exactly the journal
// world. Any other row stops the read and refuses the window.
class ResidualRows final : public ovr::source::ReadRowSink {
public:
    ResidualRows(const std::unordered_map<ovx_primpath_t, uint32_t>& drivers,
                 const std::vector<std::array<PulledColumn*, 3>>& locals,
                 const std::array<ovx_token_t, 3>& local_tokens, const std::vector<uint8_t>& resets,
                 const std::unordered_set<ovx_primpath_t>& ignored, const TransformJournalView& journal,
                 ovstage_ordinal_t end)
        : drivers_(drivers), locals_(locals), local_tokens_(local_tokens), resets_(resets), ignored_(ignored),
          journal_(journal), end_(end), seen_(locals.size(), 0) {}
    // A pattern read also returns world rows. Drivers' worlds must equal the
    // journal at its ordinal; other retained worlds may only be restamped
    // unchanged inside the window (recorded in `restamps`).
    void acceptWorlds(const std::array<ovx_token_t, 2>& world_tokens, const NumericSnapshotRead& snapshot,
                      const std::vector<std::pair<ovx_primpath_t, size_t>>& others,
                      std::vector<std::optional<ovstage_ordinal_t>>& restamps, ovstage_ordinal_t previous,
                      ovx_primpath_t journal_prim, ovx_token_t journal_attribute) {
        journal_prim_ = journal_prim;
        journal_attribute_ = journal_attribute;
        world_tokens_ = &world_tokens;
        snapshot_ = &snapshot;
        others_ = &others;
        restamps_ = &restamps;
        previous_ = previous;
    }
    bool needs_path_names() const override { return false; }
    bool record(const ReadPathEntry& source, const ovr::source::ReadColumn& group, const uint8_t* bytes,
                size_t count, bool deleted) override {
        if (ignored_.count(source.source_id)) return true;
        // The journal payload itself, which this step has already read.
        if (source.source_id == journal_prim_ && group.attribute == journal_attribute_ && group.ordinal == end_)
            return true;
        refused_prim_ = source.source_id;
        refused_attribute_ = group.attribute;
        const auto driver = drivers_.find(source.source_id);
        if (world_tokens_ && ((*world_tokens_)[0] == group.attribute || (*world_tokens_)[1] == group.attribute))
            return recordWorld(source.source_id, driver == drivers_.end() ? SIZE_MAX : driver->second, group,
                               bytes, count, deleted);
        if (driver == drivers_.end()) return false;
        const auto i = driver->second;
        size_t k = 0;
        while (k < local_tokens_.size() && local_tokens_[k] != group.attribute) ++k;
        if (k == local_tokens_.size() || deleted || !locals_[i][k] || !resets_[i] || group.ordinal != end_ ||
            !canonical_matrix_group(group, count) || (seen_[i] & (1u << k))) return false;
        double world[16];
        if (!journal_.world(i, world) || std::memcmp(bytes, world, sizeof(world)) != 0) return false;
        if (!seen_[i]) ++seen_drivers_;
        seen_[i] = uint8_t(seen_[i] | (1u << k));
        ++rows_;
        refused_prim_ = {};
        refused_attribute_ = OVX_INVALID_TOKEN;
        return true;
    }
    size_t rows() const { return rows_; }
    // Drivers with at least one producer local row. A named read reports a
    // write under every requested alias; a pattern read reports it only under
    // the alias it was written through.
    size_t drivers() const { return seen_drivers_; }
    size_t worldRows() const { return world_rows_; }
    bool refused() const { return refused_prim_.raw_id != 0; }
    std::string describeRefusal(ovstage_instance_t* stage) const {
        auto* dictionary = ovstage_get_path_dictionary(stage);
        std::string path = "<prim>", name = "<attribute>";
        if (dictionary) {
            try {
                path = ovr::source::PathNameReader(dictionary).resolve(refused_prim_);
            } catch (const std::exception&) {}
            if (refused_attribute_ != OVX_INVALID_TOKEN) (void)dict_token_string(dictionary, refused_attribute_, &name);
        }
        return path + ":" + name;
    }

private:
    bool recordWorld(ovx_primpath_t prim, size_t driver, const ovr::source::ReadColumn& group, const uint8_t* bytes,
                     size_t count, bool deleted) {
        if (deleted || !canonical_matrix_group(group, count) || group.ordinal <= previous_ || group.ordinal > end_)
            return false;
        if (driver != SIZE_MAX) {
            double world[16];
            if (group.ordinal != end_ || !journal_.world(driver, world) || std::memcmp(bytes, world, sizeof(world)) != 0)
                return false;
        } else {
            // Only the refreshable spelling of a retained world, unchanged.
            if (group.attribute != (*world_tokens_)[0]) return false;
            const auto slot = std::lower_bound(others_->begin(), others_->end(), prim,
                [](const auto& entry, ovx_primpath_t id) { return entry.first < id; });
            const auto* retained = slot != others_->end() && slot->first == prim
                ? snapshot_->find(prim, group.attribute) : nullptr;
            if (!retained || retained->deleted ||
                ovr::source::columnBytes(*retained).size() != count ||
                std::memcmp(ovr::source::columnBytes(*retained).data(), bytes, count) != 0)
                return false;
            (*restamps_)[size_t(slot - others_->begin())] = group.ordinal;
        }
        ++world_rows_;
        refused_prim_ = {};
        refused_attribute_ = OVX_INVALID_TOKEN;
        return true;
    }
    const std::array<ovx_token_t, 2>* world_tokens_{};
    ovx_primpath_t journal_prim_ = OVX_INVALID_PRIMPATH;
    ovx_token_t journal_attribute_ = OVX_INVALID_TOKEN;
    const NumericSnapshotRead* snapshot_{};
    const std::vector<std::pair<ovx_primpath_t, size_t>>* others_{};
    std::vector<std::optional<ovstage_ordinal_t>>* restamps_{};
    ovstage_ordinal_t previous_{};
    size_t world_rows_{};
    const std::unordered_map<ovx_primpath_t, uint32_t>& drivers_;
    const std::vector<std::array<PulledColumn*, 3>>& locals_;
    const std::array<ovx_token_t, 3>& local_tokens_;
    const std::vector<uint8_t>& resets_;
    const std::unordered_set<ovx_primpath_t>& ignored_;
    const TransformJournalView& journal_;
    ovstage_ordinal_t end_;
    std::vector<uint8_t> seen_;
    size_t rows_{}, seen_drivers_{};
    ovx_primpath_t refused_prim_{};
    ovx_token_t refused_attribute_ = OVX_INVALID_TOKEN;
};

std::string describe_first(const ovr::source::PulledScene& rows) {
    if (rows.empty()) return {};
    const auto& [path, columns] = *rows.begin();
    std::string result = path;
    if (!columns.empty()) result += ":" + columns.begin()->first;
    return result;
}
} // namespace

bool stage_attribute_count(ovstage_instance_t* stage, size_t& count) {
    count = 0;
    if (!stage) return false;
    ovstage_filter_t filter{};
    ovstage_query_handle_t query = OVSTAGE_INVALID_QUERY_HANDLE;
    const auto enqueued = ovstage_query(stage, &filter, nullptr, 0, &query);
    if (enqueued.status != OVSTAGE_OK || query == OVSTAGE_INVALID_QUERY_HANDLE) {
        (void)ovr::source::complete_operation(stage, enqueued);
        return false;
    }
    ovstage_query_result_t result{};
    const bool fetched = ovstage_fetch_query_result(stage, query, OVSTAGE_TIMEOUT_INFINITE, &result) == OVSTAGE_OK;
    bool ok = inst_complete(stage, enqueued, "attribute registry query") && fetched;
    if (fetched) {
        count = result.attribute_count;
        (void)ovstage_release_query_result(stage, &result);
    }
    ok = inst_complete(stage, ovstage_release_query(stage, query), "attribute registry query release") && ok;
    return ok;
}

bool journal_ingestion_enabled() {
    const char* value = std::getenv("OVR_TRANSFORM_JOURNAL");
    return !value || std::strcmp(value, "0") != 0;
}

bool pattern_proof_setting() {
    // OVStage 0.4 selector patterns: one read sees every name changed in the
    // window, including names authored for the first time. Off by default: the
    // pattern cannot exclude the expected driver worlds, which costs more than
    // the reads it replaces (docs/journal-ingestion.md).
    const char* value = std::getenv("OVR_JOURNAL_PATTERN_PROOF");
    return value && std::strcmp(value, "1") == 0;
}

bool host_owns_next_ordinal_setting() {
    const char* value = std::getenv("OVR_HOST_OWNS_NEXT_ORDINAL");
    return value && std::strcmp(value, "1") == 0;
}

JournalIngestion::~JournalIngestion() {
    // Handles belong to a borrowed stage that may already be gone. Owners call
    // reset() while it is live; never call into the SDK from a destructor.
}

bool JournalIngestion::refuse(std::string reason) {
    refusal_ = std::move(reason);
    return false;
}

bool JournalIngestion::refuseProof(std::string reason) {
    proof_refusal_ = std::move(reason);
    return false;
}

bool JournalIngestion::createPathQuery(ovstage_instance_t* stage, std::span<const ovx_primpath_t> ids,
                                       ovx_primpath_list_t& list, PullQuery& query) {
    list = OVX_INVALID_PRIMPATH_LIST;
    query = {};
    if (ids.empty()) return true; // An empty selection is proven by construction.
    auto* dictionary = ovstage_get_path_dictionary(stage);
    if (!dictionary ||
        path_dictionary_create_path_list_from_paths(dictionary, ids.data(), ids.size(), &list).status !=
            OVX_API_SUCCESS || list == OVX_INVALID_PRIMPATH_LIST) {
        list = OVX_INVALID_PRIMPATH_LIST;
        return false;
    }
    if (ovstage_query_from_path_list(stage, list, &query.query) != OVSTAGE_OK ||
        query.query == OVSTAGE_INVALID_QUERY_HANDLE) {
        query.query = OVSTAGE_INVALID_QUERY_HANDLE;
        (void)path_dictionary_release_path_list_reference(dictionary, list);
        list = OVX_INVALID_PRIMPATH_LIST;
        return false;
    }
    query.owner = stage;
    query.prim_count = ids.size();
    return true;
}

bool JournalIngestion::releasePathQuery(ovx_primpath_list_t& list, PullQuery& query, const char* operation) {
    bool ok = clear_pull_query(&query, operation);
    if (list != OVX_INVALID_PRIMPATH_LIST) {
        auto* dictionary = owner_ ? ovstage_get_path_dictionary(owner_) : nullptr;
        ok = dictionary && path_dictionary_release_path_list_reference(dictionary, list).status ==
            OVX_API_SUCCESS && ok;
        list = OVX_INVALID_PRIMPATH_LIST;
    }
    return ok;
}

bool JournalIngestion::reset() {
    bool ok = true;
    if (owner_) {
        ok = releasePathQuery(journal_list_, journal_query_, "journal query release") && ok;
        ok = releasePathQuery(others_list_, others_query_, "journal residual world query release") && ok;
        ok = clear_pull_query(&all_query_, "journal residual query release") && ok;
        ok = clear_pull_query(&pattern_query_, "journal pattern query release") && ok;
    }
    owner_ = nullptr;
    journal_list_ = others_list_ = OVX_INVALID_PRIMPATH_LIST;
    journal_query_ = PullQuery{};
    others_query_ = PullQuery{};
    all_query_ = PullQuery{};
    pattern_query_ = PullQuery{};
    journal_rows_.clear();
    residual_rows_.clear();
    journal_ = {};
    drivers_.clear();
    nodes_.clear();
    retained_.clear();
    world_layout_ = {};
    world_columns_.clear();
    world_slots_.clear();
    other_worlds_.clear();
    restamps_.clear();
    retained_changed_ = false;
    pending_ = false;
    pending_locals_ = false;
    committed_ = committed_locals_ = false;
    streak_ = 0;
    driver_index_.clear();
    resets_.clear();
    ignored_prims_.clear();
    local_rows_.clear();
    local_columns_.clear();
    local_count_ = 0;
    local_drivers_ = 0;
    locals_changed_ = false;
    bound_ = false;
    bound_snapshot_ = nullptr;
    published_ordinal_.reset();
    journal_seen_ = false;
    attempts_ = 0;
    others_.clear();
    world_tokens_ = {OVX_INVALID_TOKEN, OVX_INVALID_TOKEN};
    edited_.clear();
    unchanged_.clear();
    return ok;
}

bool JournalIngestion::readJournal(const Inputs& in) {
    if (journal_query_.owner != in.stage) {
        auto* dictionary = ovstage_get_path_dictionary(in.stage);
        const ovx_string_t name{kTransformJournalPrimPath, sizeof(kTransformJournalPrimPath) - 1};
        if (!dictionary ||
            path_dictionary_create_path_list_from_strings(dictionary, &name, 1, &journal_list_).status !=
                OVX_API_SUCCESS || journal_list_ == OVX_INVALID_PRIMPATH_LIST) {
            journal_list_ = OVX_INVALID_PRIMPATH_LIST;
            return refuse("journal path");
        }
        if (ovstage_query_from_path_list(in.stage, journal_list_, &journal_query_.query) != OVSTAGE_OK ||
            journal_query_.query == OVSTAGE_INVALID_QUERY_HANDLE) {
            journal_query_ = {};
            (void)path_dictionary_release_path_list_reference(dictionary, journal_list_);
            journal_list_ = OVX_INVALID_PRIMPATH_LIST;
            return refuse("journal query");
        }
        journal_query_.owner = in.stage;
        journal_query_.prim_count = 1;
        journal_attributes_ = {kTransformJournalAttribute};
        const ovx_string_t attribute{kTransformJournalAttribute, std::strlen(kTransformJournalAttribute)};
        if (path_dictionary_create_tokens_from_strings(dictionary, &attribute, 1, &journal_read_token_).status !=
            OVX_API_SUCCESS)
            return refuse("journal token");
        owner_ = in.stage; // reset() releases these even if no bind succeeds.
    }
    // Latest value at the step ordinal: one row of one prim. Point reads may
    // surface one group per ordinal; the newest wins.
    ovstage_read_handle_t read = OVSTAGE_INVALID_READ_HANDLE;
    const ovstage_ordinal_range_t range{0, in.end, false};
    const ovstage_enqueue_result_t enqueued =
        ovstage_read_attributes(in.stage, journal_query_.query, &journal_read_token_, 1, range, &read);
    if (enqueued.status != OVSTAGE_OK || read == OVSTAGE_INVALID_READ_HANDLE) {
        (void)ovr::source::complete_operation(in.stage, enqueued);
        return refuse("journal read");
    }
    bool ok = true, found = false, deleted = false;
    ovstage_ordinal_t newest = 0;
    std::string failure;
    for (;;) {
        ovstage_read_group_t native_group{};
        const ovstage_api_status_t status =
            ovr::source::fetch_read_group(in.stage, read, OVSTAGE_TIMEOUT_INFINITE, &native_group);
        if (status == OVSTAGE_ERROR_END_OF_ITERATION) break;
        if (status != OVSTAGE_OK) {
            ok = false;
            failure = "journal fetch";
            break;
        }
        for (size_t column = 0; ok && column < native_group.column_count; ++column) {
            const ovr::source::ReadColumn group = ovr::source::read_column(native_group, column);
            if (group.attribute == journal_read_token_ && group.prims.count > 0 && (!found || group.ordinal >= newest)) {
                ok = ovr::source::visit_read_group_rows(
                    group,
                    [&](uint32_t logical, const uint8_t* row, size_t bytes, bool rowDeleted) {
                        if (logical != 0) return true;
                        deleted = rowDeleted;
                        if (!rowDeleted) journal_bytes_.assign(row, row + bytes);
                        found = true;
                        newest = group.ordinal;
                        return true;
                    },
                    [&](const char* reason) {
                        failure = std::string("journal group: ") + reason;
                        return false;
                    });
            }
        }
        if (ovr::source::release_read_group(in.stage, &native_group) != OVSTAGE_OK) ok = false;
        if (!ok) break;
    }
    if (!ovr::source::inst_complete(in.stage, enqueued, "journal read")) ok = false;
    if (!ovr::source::inst_complete(in.stage, ovstage_release_read(in.stage, read), "journal read release")) ok = false;
    if (!ok) return refuse(failure.empty() ? "journal read: " + g_be_err : failure);
    if (!found || deleted) return refuse("no journal");
    if (!journal_.parse(journal_bytes_)) return refuse("journal format");
    journal_seen_ = true;
    // The journal certifies producer worlds at exactly its own ordinal. An
    // older journal says nothing about this step's window.
    if (journal_.header().ordinal != in.end) return refuse("journal ordinal");
    return true;
}

bool JournalIngestion::bind(const Inputs& in) {
    const auto& state = *in.state;
    const size_t count = journal_.size();
    bool same = bound_ && owner_ == in.stage && bound_generation_ == state.generation() &&
        bound_revision_ == in.snapshot_revision && bound_snapshot_ == in.snapshot &&
        bound_universe_ == *in.universe && drivers_.size() == count;
    for (size_t i = 0; same && i < count; ++i) same = drivers_[i] == ovx_primpath_t{journal_.path(i)};
    if (same) return true;

    // Pending folds live in this binding's columns.
    if (pending_ && !flush(in.stage, *in.snapshot, in.previous)) return false;
    stats_.rebound = true;
    bound_ = false;
    if (!releasePathQuery(others_list_, others_query_, "journal residual world query release") ||
        !clear_pull_query(&all_query_, "journal residual query release") ||
        !clear_pull_query(&pattern_query_, "journal pattern query release"))
        return refuse("residual query release: " + g_be_err);
    auto* dictionary = ovstage_get_path_dictionary(in.stage);
    if (!dictionary) return refuse("dictionary");
    const ovx_string_t world_names[]{{kWorldSpellings[0], std::strlen(kWorldSpellings[0])},
                                     {kWorldSpellings[1], std::strlen(kWorldSpellings[1])}};
    world_tokens_ = {OVX_INVALID_TOKEN, OVX_INVALID_TOKEN};
    if (path_dictionary_create_tokens_from_strings(dictionary, world_names, 2, world_tokens_.data()).status !=
            OVX_API_SUCCESS || world_tokens_[0] == OVX_INVALID_TOKEN || world_tokens_[1] == OVX_INVALID_TOKEN)
        return refuse("world token");
    std::array<ovx_string_t, kLocalSpellings> local_names{};
    for (size_t k = 0; k < kLocalSpellings; ++k) local_names[k] = {kLocalNames[k], std::strlen(kLocalNames[k])};
    local_tokens_.fill(OVX_INVALID_TOKEN);
    std::array<ovx_token_t, 2> reset_tokens{OVX_INVALID_TOKEN, OVX_INVALID_TOKEN};
    const ovx_string_t reset_names[]{{kResetNames[0], std::strlen(kResetNames[0])},
                                     {kResetNames[1], std::strlen(kResetNames[1])}};
    if (path_dictionary_create_tokens_from_strings(dictionary, local_names.data(), local_names.size(),
            local_tokens_.data()).status != OVX_API_SUCCESS ||
        path_dictionary_create_tokens_from_strings(dictionary, reset_names, 2, reset_tokens.data()).status !=
            OVX_API_SUCCESS)
        return refuse("local token");
    {
        const ovx_string_t path{kTransformJournalPrimPath, sizeof(kTransformJournalPrimPath) - 1};
        const ovx_string_t name{kTransformJournalAttribute, std::strlen(kTransformJournalAttribute)};
        journal_prim_ = OVX_INVALID_PRIMPATH;
        journal_token_ = OVX_INVALID_TOKEN;
        if (path_dictionary_create_paths_from_strings(dictionary, &path, 1, &journal_prim_).status != OVX_API_SUCCESS ||
            path_dictionary_create_tokens_from_strings(dictionary, &name, 1, &journal_token_).status != OVX_API_SUCCESS)
            return refuse("journal identity");
    }
    ignored_prims_.clear();
    for (const char* path : ovgl::detail::kViewportLightPaths) {
        const ovx_string_t text{path, std::strlen(path)};
        ovx_primpath_t id = OVX_INVALID_PRIMPATH;
        if (path_dictionary_create_paths_from_strings(dictionary, &text, 1, &id).status != OVX_API_SUCCESS)
            return refuse("viewport light path");
        ignored_prims_.insert(id);
    }

    drivers_.resize(count);
    nodes_.assign(count, ovr::scene::TransformState::noParent);
    retained_.assign(count, 0);
    world_slots_.assign(count, kUnretained);
    resets_.assign(count, 0);
    local_columns_.assign(count, {});
    local_rows_.clear();
    local_count_ = 0;
    local_drivers_ = 0;
    driver_index_.clear();
    driver_index_.reserve(count);
    std::vector<ovx_primpath_t> world_ids;
    world_ids.reserve(count);
    std::vector<ovx_primpath_t> sorted(count);
    for (size_t i = 0; i < count; ++i) sorted[i] = drivers_[i] = ovx_primpath_t{journal_.path(i)};
    std::sort(sorted.begin(), sorted.end());
    if (std::adjacent_find(sorted.begin(), sorted.end()) != sorted.end()) return refuse("duplicate journal path");
    for (size_t i = 0; i < count; ++i) driver_index_.emplace(drivers_[i], uint32_t(i));
    for (size_t i = 0; i < count; ++i) {
        if (!in.snapshot->contains_prim(drivers_[i])) continue; // Not a renderer input.
        retained_[i] = 1;
        // apply() refreshes this column after advancing the snapshot. Check it
        // now, while nothing has changed: a retained canonical world column.
        const auto* world = in.snapshot->find(drivers_[i], world_tokens_[0]);
        if (!world || !canonicalTransformColumn(*world)) return refuse("journal driver world layout");
        world_slots_[i] = world_ids.size();
        world_ids.push_back(drivers_[i]);
        const std::string* name = in.snapshot->primName(drivers_[i]);
        if (!name) return refuse("journal prim name");
        // A reset stack makes the driver's local its world: only then can the
        // journal certify the producer's local writes.
        for (const auto token : reset_tokens) {
            const auto* reset = in.snapshot->find(drivers_[i], token);
            const auto bytes = reset && !reset->deleted ? ovr::source::columnBytes(*reset) : std::span<const uint8_t>{};
            if (bytes.size() == 1 && bytes[0] != 0) resets_[i] = 1;
        }
        bool locals = false;
        for (size_t k = 0; k < kLocalSpellings; ++k) {
            const auto* local = in.snapshot->find(drivers_[i], local_tokens_[k]);
            if (!local || local->deleted || !canonicalTransformColumn(*local)) continue;
            auto& column = local_rows_[*name][kLocalNames[k]];
            column.dtype = {kDLFloat, 64, 16};
            column.semantic = OVSTAGE_SEMANTIC_MATRIX;
            column.recorded = true;
            column.bytes.assign(sizeof(ovr::scene::Transform), uint8_t{0});
            locals = true;
        }
        if (locals) {
            ++local_drivers_;
            // Bind addresses once this prim's table is complete.
            auto& columns = local_rows_.at(*name);
            for (size_t k = 0; k < kLocalSpellings; ++k)
                if (const auto found = columns.find(kLocalNames[k]); found != columns.end()) {
                    local_columns_[i][k] = &found->second;
                    ++local_count_;
                }
        }
        const auto node = state.id(*name);
        if (node == ovr::scene::TransformState::noParent) continue;
        nodes_[i] = node;
    }
    // Retained non-driver prims carry the world spellings that the first
    // residual read deliberately omits.
    std::vector<ovx_primpath_t> retained;
    in.snapshot->collected_prim_ids(retained);
    std::sort(retained.begin(), retained.end());
    std::vector<ovx_primpath_t> others;
    others.reserve(retained.size());
    std::set_difference(retained.begin(), retained.end(), sorted.begin(), sorted.end(), std::back_inserter(others));
    other_worlds_.clear();
    for (const auto prim : others)
        if (const auto* world = in.snapshot->find(prim, world_tokens_[0]);
            world && !world->deleted && canonicalTransformColumn(*world)) {
            other_worlds_.emplace_back(prim, world_ids.size());
            world_ids.push_back(prim);
        }
    restamps_.assign(other_worlds_.size(), std::nullopt);
    PulledColumn world;
    world.dtype = {kDLFloat, 64, 16};
    world.semantic = OVSTAGE_SEMANTIC_MATRIX;
    world.recorded = true;
    world.bytes.assign(sizeof(ovr::scene::Transform), uint8_t{0});
    world_columns_.assign(world_ids.size(), world);
    try {
        world_layout_ = ovr::source::WorldReadLayout(std::move(world_ids));
    } catch (const std::exception& error) {
        return refuse(std::string("journal driver layout: ") + error.what());
    }
    if (!createPathQuery(in.stage, others, others_list_, others_query_))
        return refuse("residual world query");
    others_ = std::move(others);
    // A pose-only window moves drivers and whatever lies below them; the
    // retained snapshot's other worlds must therefore lie elsewhere.
    pose_only_eligible_ = true;
    for (size_t i = 0; pose_only_eligible_ && i < count; ++i)
        if (local_columns_[i] != decltype(local_columns_)::value_type{} && !resets_[i]) pose_only_eligible_ = false;
    if (pose_only_eligible_ && !other_worlds_.empty()) {
        std::vector<uint8_t> driver(state.size(), 0);
        for (const auto node : nodes_)
            if (node != ovr::scene::TransformState::noParent) driver[node] = 1;
        for (const auto& [prim, slot] : other_worlds_) {
            const std::string* name = in.snapshot->primName(prim);
            auto node = name ? state.id(*name) : ovr::scene::TransformState::noParent;
            if (!name) { pose_only_eligible_ = false; break; }
            while (node != ovr::scene::TransformState::noParent && !driver[node]) node = state.parent(node);
            if (node != ovr::scene::TransformState::noParent) { pose_only_eligible_ = false; break; }
        }
    }

    nonworld_attributes_ = *in.universe;
    nonworld_attributes_.insert(std::begin(kDirectAttributes), std::end(kDirectAttributes));
    world_attributes_.clear();
    for (const char* name : kWorldSpellings) {
        nonworld_attributes_.erase(name);
        world_attributes_.insert(name);
    }
    owner_ = in.stage;
    bound_generation_ = state.generation();
    bound_revision_ = in.snapshot_revision;
    bound_snapshot_ = in.snapshot;
    bound_universe_ = *in.universe;
    bound_ = true;
    return true;
}

bool JournalIngestion::proveResidual(const Inputs& in) {
    // The caller derives window_start from the retained step and any host
    // certification; it can never precede previous + 1.
    ovstage_ordinal_t start = in.window_start;
    if (start <= in.previous || start > in.previous + 2) return refuseProof("window start");
    ovstage_ordinal_t frontier = 0;
    if (!ovr::source::preservedHistoryFrontier(in.stage, frontier)) return refuseProof("frontier: " + g_be_err);
    proof_stats_.frontier = frontier;
    // Retained history must cover every ordinal this proof relies on.
    if (frontier > start) return refuseProof("history frontier");
    if (start > in.end) return refuseProof("empty window");
    proof_stats_.window_start = start;
    residual_rows_.clear();
    ResidualRows rows(driver_index_, local_columns_, local_tokens_, resets_, ignored_prims_, journal_, in.end);
    std::fill(restamps_.begin(), restamps_.end(), std::nullopt);
    const bool pattern = pattern_proof_setting();
    if (pattern)
        rows.acceptWorlds(world_tokens_, *in.snapshot, other_worlds_, restamps_, in.previous, journal_prim_,
                          journal_token_);
    if (!pull_scene(in.stage, in.end, &residual_rows_, &start, pattern ? &pattern_attributes_ : &nonworld_attributes_,
                    true, pattern ? &pattern_query_ : &all_query_,
                    &rows, true, nullptr, false, false, nullptr, in.storage))
        return refuseProof(rows.refused() ? "residual change " + rows.describeRefusal(in.stage)
                                     : "residual read: " + g_be_err);
    // Producer locals arrive for every driver with a retained local or for
    // none; the fold then writes all of that driver's retained aliases.
    proof_stats_.local_rows = rows.rows();
    if (rows.rows() && rows.drivers() != local_drivers_) return refuseProof("partial producer locals");
    locals_changed_ = rows.rows() != 0;
    proof_stats_.restamped_worlds = rows.worldRows();
    if (!pattern && others_query_.query != OVSTAGE_INVALID_QUERY_HANDLE) {
        if (!pull_scene(in.stage, in.end, &residual_rows_, &start, &world_attributes_, true, &others_query_,
                        nullptr, false, nullptr, false, false, nullptr, in.storage))
            return refuseProof("residual world read: " + g_be_err);
        discard_viewport_lights(residual_rows_);
        proof_stats_.residual_rows = residual_rows_.size();
        // A hierarchy pass may restamp unchanged derived worlds. Accept only a
        // canonical world row inside the window whose bytes equal the retained
        // world; anything else is a pose change the journal cannot certify.
        for (const auto& [path, columns] : residual_rows_) {
            const auto prim = in.snapshot->primId(path);
            const auto slot = std::lower_bound(other_worlds_.begin(), other_worlds_.end(), prim,
                [](const auto& entry, ovx_primpath_t id) { return entry.first < id; });
            for (const auto& [name, value] : columns) {
                const auto* retained = slot != other_worlds_.end() && slot->first == prim && name == kWorldSpellings[0]
                    ? in.snapshot->find(prim, world_tokens_[0]) : nullptr;
                if (!retained || value.deleted || !canonicalTransformColumn(value) || value.ordinal <= in.previous ||
                    value.ordinal > in.end || !equalColumnValue(*retained, value))
                    return refuseProof("residual world change " + path + ":" + name);
                restamps_[size_t(slot - other_worlds_.begin())] = value.ordinal;
                ++proof_stats_.restamped_worlds;
            }
        }
    }
    // Derived worlds are current values, not a complete change stream: like
    // the ordinary path, compare every retained non-driver world with its
    // latest value. Drivers' worlds come from the journal itself.
    const auto poll_start = Clock::now();
    if (others_query_.query != OVSTAGE_INVALID_QUERY_HANDLE) {
        residual_rows_.clear();
        if (!pull_scene(in.stage, in.end, &residual_rows_, nullptr, &world_attributes_, true, &others_query_,
                        nullptr, false, nullptr, false, false, nullptr, in.storage))
            return refuseProof("current world read: " + g_be_err);
        size_t retained_worlds = 0;
        for (const auto prim : others_)
            for (const auto token : world_tokens_)
                if (const auto* column = in.snapshot->find(prim, token); column && !column->deleted)
                    ++retained_worlds;
        size_t current_worlds = 0;
        for (const auto& [path, columns] : residual_rows_) {
            const auto prim = in.snapshot->primId(path);
            for (const auto& [name, value] : columns) {
                if (value.deleted) continue;
                ++current_worlds;
                const auto token = name == kWorldSpellings[0] ? world_tokens_[0] : world_tokens_[1];
                const auto* retained = prim.raw_id ? in.snapshot->find(prim, token) : nullptr;
                if (!retained || retained->deleted ||
                    !(ovr::source::columnBytes(*retained).size() == ovr::source::columnBytes(value).size() &&
                      std::memcmp(ovr::source::columnBytes(*retained).data(), ovr::source::columnBytes(value).data(),
                                  ovr::source::columnBytes(value).size()) == 0))
                    return refuseProof("current world change " + path + ":" + name);
            }
        }
        if (current_worlds != retained_worlds) return refuseProof("current world membership");
    }
    proof_stats_.poll_ms = elapsed_ms(poll_start, Clock::now());
    // A name authored for the first time is invisible to range proofs, which
    // request only names discovered by the last complete read.
    const auto registry_start = Clock::now();
    if (!pattern) {
        size_t registry = 0;
        if (!stage_attribute_count(in.stage, registry)) return refuseProof("attribute registry: " + g_be_err);
        if (!in.registry_attributes || registry != in.registry_attributes) return refuseProof("attribute registry changed");
    }
    proof_stats_.registry_ms = elapsed_ms(registry_start, Clock::now());
    // Other producers may advance history while groups are copied; the
    // proven interval must still be retained after both reads.
    ovstage_ordinal_t after = 0;
    if (!ovr::source::preservedHistoryFrontier(in.stage, after)) return refuseProof("frontier: " + g_be_err);
    if (after > start) return refuseProof("history changed during proof");
    return true;
}

bool JournalIngestion::shouldAttempt() {
    // Until a journal has been read on this stage, probe only periodically:
    // stages without a producer journal keep the ordinary path's overlap.
    ++attempts_;
    return journal_seen_ || attempts_ % 4 == 1;
}

bool JournalIngestion::prepare(const Inputs& in) {
    stats_ = {};
    refusal_.clear();
    retained_changed_ = false;
    if (!in.stage || !in.snapshot || !in.universe || !in.state || !in.workspace)
        return refuse("inputs");
    if (in.end <= in.previous) return refuse("ordinal");
    if (owner_ && owner_ != in.stage && !reset()) return refuse("stage change release: " + g_be_err);
    const auto start = Clock::now();
    if (!readJournal(in)) return false;
    stats_.entries = journal_.size();
    stats_.journal_ms = elapsed_ms(start, Clock::now());
    return bind(in);
}

bool JournalIngestion::prove(const Inputs& in) {
    proof_stats_ = {};
    proof_refusal_.clear();
    const auto start = Clock::now();
    bool proven = false;
    try {
        proven = proveResidual(in);
    } catch (const std::exception& error) {
        proven = refuseProof(std::string("residual proof: ") + error.what());
    }
    proof_stats_.proof_ms = elapsed_ms(start, Clock::now());
    return proven;
}

bool JournalIngestion::certifyPoseOnly(const Inputs& in) {
    proof_stats_ = {};
    proof_refusal_.clear();
    if (!poseOnlyEligible()) return refuseProof("pose-only window ineligible");
    if (in.window_start <= in.previous || in.window_start > in.end) return refuseProof("window start");
    proof_stats_.window_start = in.window_start;
    // Producers write every body's resetting local with its world pose.
    locals_changed_ = local_drivers_ != 0;
    std::fill(restamps_.begin(), restamps_.end(), std::nullopt);
    return true;
}

void JournalIngestion::finishProof(bool proven) {
    stats_.residual_rows = proof_stats_.residual_rows;
    stats_.local_rows = proof_stats_.local_rows;
    stats_.restamped_worlds = proof_stats_.restamped_worlds;
    stats_.window_start = proof_stats_.window_start;
    stats_.frontier = proof_stats_.frontier;
    stats_.proof_ms = proof_stats_.proof_ms;
    stats_.poll_ms = proof_stats_.poll_ms;
    stats_.registry_ms = proof_stats_.registry_ms;
    // A refusal the caller hit first (apply, products) names the step's cause.
    if (!proven && refusal_.empty()) refusal_ = proof_refusal_;
}

bool JournalIngestion::certify(const Inputs& in) {
    if (!prepare(in)) return false;
    const bool proven = prove(in);
    finishProof(proven);
    return proven;
}

bool JournalIngestion::apply(const Inputs& in, std::optional<ovr::scene::TransformTransaction>& transaction) {
    transaction.reset();
    retained_changed_ = false;
    const auto start = Clock::now();
    auto& state = *in.state;
    const size_t count = journal_.size();
    if (!bound_ || drivers_.size() != count) return refuse("unbound");
    worlds_.resize(count);
    edits_.clear();
    unchanged_.clear();
    edited_.resize(state.size());
    for (size_t i = 0; i < count; ++i) {
        double world[16];
        if (!journal_.world(i, world)) return refuse("non-finite journal world");
        std::copy(std::begin(world), std::end(world), worlds_[i].begin());
        const auto node = nodes_[i];
        if (node == ovr::scene::TransformState::noParent) continue;
        if (std::memcmp(state.world(node).data(), worlds_[i].data(), sizeof(ovr::scene::Transform)) == 0) {
            unchanged_.push_back(i);
            continue;
        }
        edits_.push_back({node, worlds_[i], ovr::scene::Authority::World, state.reset(node), true});
        edited_[node] = 1;
    }
    // A bitwise-unchanged world (a resting body) needs no edit unless an
    // ancestor is edited: the transaction would otherwise recompose it from
    // its cached local under the moved ancestor. A reset severs inheritance.
    for (const auto i : unchanged_) {
        bool inherits_edit = false;
        for (auto child = nodes_[i]; !state.reset(child);) {
            const auto parent = state.parent(child);
            if (parent == ovr::scene::TransformState::noParent) break;
            if (edited_[parent]) { inherits_edit = true; break; }
            child = parent;
        }
        if (inherits_edit)
            edits_.push_back({nodes_[i], worlds_[i], ovr::scene::Authority::World, state.reset(nodes_[i]), true});
    }
    for (const auto& edit : edits_) edited_[edit.id] = 0;
    stats_.edits = edits_.size();
    const auto edited = Clock::now();
    try {
        // A world-only graph cannot propagate through cached parents. Absolute
        // worlds suffice only while no driver has a retained descendant.
        if (state.worldOnly())
            for (const auto& edit : edits_)
                if (!state.children(edit.id).empty()) return refuse("world-only graph with driver descendants");
        auto pending = state.worldOnly()
            ? ovr::scene::TransformTransaction::prepareWorlds(state, *in.workspace, state.generation(), edits_)
            : ovr::scene::TransformTransaction::prepare(state, *in.workspace, state.generation(), edits_);
        const auto prepared = Clock::now();
        stats_.edit_ms = elapsed_ms(start, edited);
        stats_.transaction_ms = elapsed_ms(edited, prepared);
        if (in.accept && !in.accept(pending.view())) return refuse("renderer refused pending graph");
        stats_.changed = pending.affectedNodes().size();
        transaction.emplace(std::move(pending));
    } catch (const std::exception& error) {
        return refuse(std::string("transform transaction: ") + error.what());
    }
    stats_.apply_ms = elapsed_ms(start, Clock::now());
    return true;
}

void JournalIngestion::commitPending(const Inputs& in) {
    if (!pending_) {
        // The snapshot still describes `previous`; non-driver worlds start
        // from its values and ordinals.
        folded_ordinal_ = in.previous;
        pending_ = true;
        pending_locals_ = false;
        for (const auto& [prim, slot] : other_worlds_) {
            const auto* retained = in.snapshot->find(prim, world_tokens_[0]);
            auto& column = world_columns_[slot];
            if (!retained) continue; // flush() then refuses; bind() saw it canonical.
            std::memcpy(column.bytes.writeData(), ovr::source::columnBytes(*retained).data(),
                        sizeof(ovr::scene::Transform));
            column.ordinal = retained->ordinal;
        }
    }
    // Physics wrote every journal world at the journal ordinal, so every
    // retained driver's world column advances, unchanged bytes included; so do
    // its local aliases when the producer published locals. Only the newest
    // values matter, so they are kept contiguously until flush().
    committed_worlds_.assign(worlds_.begin(), worlds_.end());
    committed_end_ = in.end;
    committed_ = true;
    if (locals_changed_) {
        committed_local_worlds_.assign(worlds_.begin(), worlds_.end());
        committed_local_end_ = in.end;
        committed_locals_ = true;
    }
    // A restamp of an unchanged non-driver world records its newest ordinal.
    for (size_t j = 0; j < other_worlds_.size(); ++j)
        if (restamps_[j]) world_columns_[other_worlds_[j].second].ordinal = *restamps_[j];
    pending_locals_ = pending_locals_ || locals_changed_;
    pending_end_ = in.end;
}

void JournalIngestion::scatterCommitted() {
    if (committed_ && committed_worlds_.size() == drivers_.size())
        for (size_t i = 0; i < drivers_.size(); ++i)
            if (const auto slot = world_slots_[i]; slot != kUnretained) {
                auto& column = world_columns_[slot];
                std::memcpy(column.bytes.writeData(), committed_worlds_[i].data(), sizeof(ovr::scene::Transform));
                column.ordinal = committed_end_;
            }
    if (committed_locals_ && committed_local_worlds_.size() == drivers_.size())
        for (size_t i = 0; i < drivers_.size(); ++i)
            for (auto* column : local_columns_[i])
                if (column) {
                    std::memcpy(column->bytes.writeData(), committed_local_worlds_[i].data(),
                                sizeof(ovr::scene::Transform));
                    column->ordinal = committed_local_end_;
                }
    committed_ = committed_locals_ = false;
}

bool JournalIngestion::flush(ovstage_instance_t* stage, NumericSnapshotRead& snapshot, ovstage_ordinal_t through) {
    retained_changed_ = false;
    if (!pending_) return true;
    if (through != pending_end_) return refuse("pending fold does not end at the retained step");
    const auto start = Clock::now();
    scatterCommitted();
    try {
        // As the ordinary path does for a transform-only window: fold the
        // pending windows' named delta (the producer locals the proofs
        // accepted, if any) to advance the snapshot, then refresh its current
        // worlds at the new ordinal.
        if (!snapshot.foldExistingValues(stage, folded_ordinal_, pending_end_,
                pending_locals_ ? local_rows_ : no_changes_, advance_scratch_))
            return refuse("snapshot advance");
        retained_changed_ = true;
        if (!snapshot.refreshWorlds(stage, pending_end_, world_layout_, world_columns_, refresh_scratch_))
            return refuse("snapshot world refresh");
    } catch (const std::exception& error) {
        return refuse(std::string("snapshot fold: ") + error.what());
    }
    retained_changed_ = false;
    pending_ = false;
    pending_locals_ = false;
    stats_.fold_ms = elapsed_ms(start, Clock::now());
    return true;
}

} // namespace ovr::provider::stage
