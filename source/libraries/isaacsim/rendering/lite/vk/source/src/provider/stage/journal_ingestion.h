// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "provider/source/attribute_reader.h"
#include "provider/source/numeric_snapshot_read.h"
#include "provider/source/transform_journal.h"
#include "provider/source/world_read.h"
#include "provider/scene/transform_transaction.h"
#include <ovr/host_byte_storage.h>
#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace ovr::provider::stage {
using ovr::source::PullQuery;
using ovr::source::PulledScene;

// Steady-state pose ingestion from a producer transform journal.
//
// A once-per-step consumer cannot rely on the public OVStage change stream in
// a multi-participant pipeline: OVStage 0.3, where this path started, kept
// exact change membership for only its last four write-floor advances, and an
// orchestrated step advances the floor more often than that between two
// renderer activations. Without a usable range read, every step otherwise
// re-reads and diffs the whole scene.
//
// This path replaces that with bounded reads per step:
//   1. the producer journal (one row) supplies every producer world pose at
//      the step ordinal, already resolved, keyed by public path identity;
//   2. a residual range read of every retained attribute except the two world
//      spellings, over all prims, proves that nothing else changed; and
//   3. a residual range read of the world spellings over every retained prim
//      that is not a journal driver proves that no other pose changed.
// A producer may also publish each driver's world as its local transform under
// a reset transform stack (Isaac Sim develop: omni:xform, which OVStage also
// reports as omni:fabric:localMatrix). The first read accepts exactly those
// rows: retained local spellings of reset drivers, at the journal ordinal,
// bitwise equal to the journal world. The second accepts only unchanged
// restamps of other retained worlds by the producer's hierarchy pass.
// Both residual reads are normally empty (proveResidual). Their window starts
// at Inputs::window_start, which the caller derives from the previous step and
// an optional host input-window declaration. Derived hierarchy changes have no
// change history; the caller keeps the ordinary membership and parent proof.
//
// Success yields a pending world-authority transaction on the retained
// transform graph and publishes the same worlds into the retained snapshot as
// the ordinary path does for a transform-only window: an (empty) named-delta
// fold advances the snapshot, then a world refresh writes the current worlds.
// The snapshot then matches what the ordinary incremental path would retain.
// Any refusal changes nothing (see retainedChanged()); callers fall back to
// the ordinary path.
class JournalIngestion {
public:
    struct Inputs {
        ovstage_instance_t* stage{};
        ovstage_ordinal_t previous{}; // Last ordinal reflected by snapshot/state.
        ovstage_ordinal_t end{};      // Step ordinal; must equal the journal ordinal.
        // First ordinal to prove: previous + 1, or later when the host has
        // certified the skipped ordinals as its own outputs.
        ovstage_ordinal_t window_start{};
        ovr::source::NumericSnapshotRead* snapshot{};
        uint64_t snapshot_revision{};
        const std::set<std::string>* universe{};
        ovr::scene::TransformState* state{};
        ovr::scene::TransformWorkspace* workspace{};
        std::shared_ptr<ovr::ImmutableByteAllocator> storage;
        // Renderer acceptance of the pending graph (e.g. direct light policy),
        // checked after the transaction is prepared and before any fold.
        std::function<bool(const ovr::scene::TransformState&)> accept;
        // Attribute registry size at the retained snapshot's complete read.
        size_t registry_attributes{};
    };
    struct Stats {
        size_t entries{}, edits{}, changed{}, residual_rows{}, local_rows{}, restamped_worlds{};
        ovstage_ordinal_t window_start{}, frontier{};
        double journal_ms{}, proof_ms{}, apply_ms{};
        double edit_ms{}, transaction_ms{}, fold_ms{}, poll_ms{}, registry_ms{};
        bool rebound{};
    };

    JournalIngestion() = default;
    JournalIngestion(const JournalIngestion&) = delete;
    JournalIngestion& operator=(const JournalIngestion&) = delete;
    ~JournalIngestion();

    // Release every public handle against the still-live stage. Required
    // before detach, structural re-anchor or stage destruction.
    bool reset();

    // Phase 1, read-only: read and validate the journal and bind drivers
    // (prepare), then prove the residual window (prove); certify() runs both.
    // prove() touches only proof-owned state and reads the stage, the retained
    // snapshot and the journal, so it may run on another thread while the
    // caller prepares and renders the same step; call finishProof() on the
    // calling thread before using its result.
    bool prepare(const Inputs& inputs);
    bool prove(const Inputs& inputs);
    // Stands in for prove() when the host certifies a pose-only window
    // (ovrtx.raster.input_window.v2): only journal producers wrote it, each
    // its row, its bodies' resetting locals and the derived worlds. Eligible
    // when no retained non-driver world lies below a driver and every driver
    // with a retained local resets its stack.
    bool poseOnlyEligible() const { return bound_ && pose_only_eligible_; }
    bool certifyPoseOnly(const Inputs& inputs);
    void finishProof(bool proven);
    bool certify(const Inputs& inputs);
    // Phase 2, all-or-nothing after prepare(): stage the journal worlds as a
    // pending transaction (possibly empty). Reads no proof result and changes
    // no retained value, so it may run beside prove().
    bool apply(const Inputs& inputs, std::optional<ovr::scene::TransformTransaction>& transaction);
    // After the step published this window (proof finished): record its poses
    // and restamps for the retained snapshot. The snapshot itself is folded
    // lazily (flush()), so journal steps never write it.
    void commitPending(const Inputs& inputs);
    // Fold every pending journal step into the retained snapshot, which then
    // describes `through` (the last published step), exactly as eager folds
    // would. Required before anything reads the snapshot's values other than
    // through a journal step (the ordinary path, the verifier). On failure,
    // retainedChanged() tells whether the snapshot changed.
    bool flush(ovstage_instance_t* stage, ovr::source::NumericSnapshotRead& snapshot, ovstage_ordinal_t through);
    bool pending() const { return pending_; }
    // The ordinal the retained snapshot describes; it lags `previous` while
    // journal steps are pending. The journal proofs since then certify that
    // only journal transforms changed, and those come from the graph.
    ovstage_ordinal_t retainedOrdinal(ovstage_ordinal_t previous) const {
        return pending_ ? folded_ordinal_ : previous;
    }
    // Consecutive published journal steps.
    uint32_t streak() const { return streak_; }

    // Whether to attempt this step. Before any journal has been read on the
    // stage, attempts are periodic so journal-less scenes keep their overlap.
    bool shouldAttempt();

    const std::string& refusal() const { return refusal_; }
    // After a refused apply(): the snapshot had already advanced when its world
    // refresh failed (allocation only; bind() checks every destination). It no
    // longer matches the retained graph, so the caller must re-anchor.
    bool retainedChanged() const { return retained_changed_; }
    const Stats& stats() const { return stats_; }
    // Whether the previous retained step was a journal publication. Only then
    // are the renderer's sparse direct-instance records current (any other step
    // can move instances without updating them), and only then is skipping the
    // ordinary path's speculative reads likely to pay off.
    bool continuesPublication(ovstage_ordinal_t previous) const {
        return published_ordinal_ == previous;
    }
    void published(ovstage_ordinal_t previous, ovstage_ordinal_t ordinal) {
        streak_ = continuesPublication(previous) ? streak_ + 1 : 1;
        published_ordinal_ = ordinal;
    }

private:
    bool refuse(std::string reason);
    bool refuseProof(std::string reason);
    bool readJournal(const Inputs& inputs);
    bool bind(const Inputs& inputs);
    bool proveResidual(const Inputs& inputs);
    bool createPathQuery(ovstage_instance_t* stage, std::span<const ovx_primpath_t> ids,
                         ovx_primpath_list_t& list, PullQuery& query);
    bool releasePathQuery(ovx_primpath_list_t& list, PullQuery& query, const char* operation);

    ovstage_instance_t* owner_{};
    // Journal source.
    ovx_primpath_list_t journal_list_ = OVX_INVALID_PRIMPATH_LIST;
    PullQuery journal_query_;
    std::set<std::string> journal_attributes_;
    PulledScene journal_rows_;
    // The newest journal row, read directly from its read group (no scene
    // maps or per-step allocation), and its attribute token.
    std::vector<uint8_t> journal_bytes_;
    ovx_token_t journal_read_token_ = OVX_INVALID_TOKEN;
    ovr::source::TransformJournalView journal_;
    // Driver binding, valid for one graph generation, snapshot and driver list.
    std::vector<ovx_primpath_t> drivers_;
    std::vector<ovr::scene::TransformState::NodeId> nodes_;
    std::vector<uint8_t> retained_; // Driver is a retained snapshot prim.
    std::vector<ovx_primpath_t> others_; // Retained non-driver prims.
    std::array<ovx_token_t, 2> world_tokens_{OVX_INVALID_TOKEN, OVX_INVALID_TOKEN};
    std::vector<uint8_t> edited_; // Graph nodes edited this step (cleared after use).
    std::vector<size_t> unchanged_; // Journal indices with bitwise-unchanged worlds.
    uint64_t bound_generation_{}, bound_revision_{};
    const ovr::source::NumericSnapshotRead* bound_snapshot_{};
    std::set<std::string> bound_universe_;
    bool bound_{};
    // Residual proofs: (all prims x non-world attributes) and
    // (retained non-driver prims x world attributes).
    PullQuery all_query_;
    PullQuery pattern_query_; // All prims x "*" (OVStage 0.4 selector pattern).
    std::set<std::string> pattern_attributes_{"*"};
    ovx_primpath_list_t others_list_ = OVX_INVALID_PRIMPATH_LIST;
    PullQuery others_query_;
    std::set<std::string> nonworld_attributes_, world_attributes_;
    PulledScene residual_rows_;
    // Producer local writes certified by the journal (see the class comment).
    static constexpr size_t kLocalSpellings = 3;
    std::array<ovx_token_t, kLocalSpellings> local_tokens_{};
    std::unordered_map<ovx_primpath_t, uint32_t> driver_index_; // Path id -> journal index.
    std::vector<uint8_t> resets_; // Retained driver resets its transform stack.
    std::unordered_set<ovx_primpath_t> ignored_prims_; // Renderer-owned viewport lights.
    ovx_primpath_t journal_prim_ = OVX_INVALID_PRIMPATH; // The journal cell a pattern read also reports.
    ovx_token_t journal_token_ = OVX_INVALID_TOKEN;
    // Retained driver locals as a named delta, folded with the snapshot advance
    // when the window carries producer locals.
    PulledScene local_rows_;
    std::vector<std::array<ovr::source::PulledColumn*, kLocalSpellings>> local_columns_; // Per entry.
    size_t local_count_{}, local_drivers_{};
    bool locals_changed_{};
    // The certified worlds in snapshot form: one canonical world column per
    // retained driver, built with the binding and rewritten in place each step.
    static constexpr size_t kUnretained = SIZE_MAX;
    ovr::source::WorldReadLayout world_layout_;
    std::vector<ovr::source::PulledColumn> world_columns_;
    std::vector<size_t> world_slots_; // Per journal entry; kUnretained if not retained.
    // Retained non-driver worlds in the same layout (prim, slot). A producer's
    // hierarchy pass may restamp them unchanged; the refresh then records the
    // new ordinal, as the ordinary path does.
    std::vector<std::pair<ovx_primpath_t, size_t>> other_worlds_;
    std::vector<std::optional<ovstage_ordinal_t>> restamps_; // Per other_worlds_ entry; empty if not restamped.
    PulledScene no_changes_;          // The window's other named changes: none.
    ovr::source::NumericSnapshotRead::ValueUpdateScratch advance_scratch_;
    ovr::source::NumericSnapshotRead::WorldRefreshScratch refresh_scratch_;
    bool retained_changed_{};
    // Per-step scratch, reused without reallocation in steady state.
    std::vector<ovr::scene::Transform> worlds_;
    std::vector<ovr::scene::TransformEdit> edits_;
    std::string refusal_;
    Stats stats_;
    // Proof-owned results, merged by finishProof().
    std::string proof_refusal_;
    struct ProofStats {
        size_t residual_rows{}, local_rows{}, restamped_worlds{};
        ovstage_ordinal_t window_start{}, frontier{};
        double proof_ms{}, poll_ms{}, registry_ms{};
    } proof_stats_;
    // Journal steps published but not yet folded into the retained snapshot.
    bool pending_{}, pending_locals_{};
    ovstage_ordinal_t folded_ordinal_{}, pending_end_{};
    // The newest committed driver worlds, and the newest that carried producer
    // locals. flush() scatters them into the snapshot-form columns; copying
    // per step cost about 0.25 ms of Pyramid's native step.
    std::vector<ovr::scene::Transform> committed_worlds_, committed_local_worlds_;
    ovstage_ordinal_t committed_end_{}, committed_local_end_{};
    bool committed_{}, committed_locals_{};
    bool pose_only_eligible_{};
    void scatterCommitted();
    uint32_t streak_{};
    std::optional<ovstage_ordinal_t> published_ordinal_; // Every ordinal is valid.
    bool journal_seen_{};
    uint64_t attempts_{};
};

// Number of attribute names a match-all query reports. A complete read
// discovers names; range proofs request only those. Growth means a name was
// authored for the first time and range proofs cannot be trusted.
bool stage_attribute_count(ovstage_instance_t* stage, size_t& count);

// Environment controls. Journal ingestion is enabled unless OVR_TRANSFORM_JOURNAL=0.
// OVR_HOST_OWNS_NEXT_ORDINAL=1 is a diagnostic stand-in for an
// ovrtx.raster.input_window.v1 declaration of (previous step + 2) on every step.
bool journal_ingestion_enabled();
bool host_owns_next_ordinal_setting();
// OVR_JOURNAL_PATTERN_PROOF=1 (OVStage 0.4 builds) proves the window with one
// "*" range read instead of the named residual reads and the registry check.
bool pattern_proof_setting();

} // namespace ovr::provider::stage
