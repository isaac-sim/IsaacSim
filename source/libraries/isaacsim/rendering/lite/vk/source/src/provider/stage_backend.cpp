// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "stage/context.h"
#include "stage/attached_window.h"

#include "stage/scene_sync.h"
#include "stage/range_change_classification.h"
#include "stage/products.h"
#include "stage/frame_layout.h"
#include "stage/direct_scene.h"
#include "stage/prototype_worlds.h"
#include "stage/visibility_dependencies.h"
#include "stage/discovery.h"
#include "stage/snapshot_layouts.h"
#include "provider/source/snapshot_records.h"
#include "provider/source/transform_input.h"
#include <algorithm>
#include <ovr/extensions.h>
#include <system_error>
#include "provider/source/range_restamp_filter.h"

namespace {
// OVR_UNNOTIFIED_VALUE_REREAD (default on): advancing windows that no
// notification contract bounds re-anchor from a complete read, because
// population writes time-sampled values without range history.
bool unnotified_value_reread() {
    const char* value = std::getenv("OVR_UNNOTIFIED_VALUE_REREAD");
    return !value || std::strcmp(value, "0") != 0;
}
// OVR_VERIFY_JOURNAL: classify every difference between the folded retained
// snapshot and a complete reread at the same ordinal. Identical payloads with
// another ordinal are derived or restamped provenance; float64 payloads equal
// under == differ only in signed zeros; a driver's local spelling older than
// its current-ordinal world cannot select the resolved pose. Anything else is
// a change the journal proof missed.
struct JournalVerification {
    bool acquired{};
    size_t provenance_only{}, numerically_equal{}, superseded{}, material{};
    std::string first_material;
};
template <class Proxy>
JournalVerification verify_journal_snapshot(be_ctx* be, ovstage_ordinal_t end_ordinal, const Proxy& is_native_proxy) {
    JournalVerification result;
    const char* defer_setting = std::getenv("OVR_DEFER_AUTHORED_XFORMS");
    const bool defer_xforms = !defer_setting || std::strcmp(defer_setting, "0") != 0;
    std::set<std::string> universe;
    auto fresh = ovr::source::NumericSnapshotRead::acquireRasterScene(be->ext, end_ordinal, defer_xforms,
        &universe, ovgl::detail::kViewportLightPaths);
    if (!fresh) {
        result.first_material = "acquisition: " + g_be_err;
        return result;
    }
    result.acquired = true;
    PulledScene delta;
    std::map<std::string, std::vector<std::string>> changes;
    const ovr::source::SceneReadContext retained(be->ext, end_ordinal, *be->attached_pull);
    const ovr::source::SceneReadContext current(be->ext, end_ordinal, *fresh);
    (void)diff_complete_snapshot(retained, current, be->mirror_pulled, end_ordinal, is_native_proxy, &delta, &changes);
    for (const auto& [path, names] : changes)
        for (const auto& name : names) {
            const auto a = retained.snapshotValue(path, name);
            const auto b = current.snapshotValue(path, name);
            if (a && b && a->deleted == b->deleted && a->bytes().size() == b->bytes().size()) {
                if (a->equalBytes(*b)) { ++result.provenance_only; continue; }
                if (a->dtype.code == kDLFloat && a->dtype.bits == 64 && b->dtype.code == kDLFloat &&
                    b->dtype.bits == 64 && a->bytes().size() % sizeof(double) == 0) {
                    bool equal = true;
                    for (size_t offset = 0; equal && offset < a->bytes().size(); offset += sizeof(double)) {
                        double x, y;
                        std::memcpy(&x, a->bytes().data() + offset, sizeof(x));
                        std::memcpy(&y, b->bytes().data() + offset, sizeof(y));
                        equal = x == y;
                    }
                    if (equal) { ++result.numerically_equal; continue; }
                }
            }
            const bool local_spelling = name == "localMatrix" || name == "omni:fabric:localMatrix" ||
                name == "omni:xform";
            if (local_spelling && a && b && a->ordinal < end_ordinal && b->ordinal < end_ordinal) {
                const auto world = current.snapshotValue(path, "omni:fabric:worldMatrix");
                if (world && world->ordinal == end_ordinal) { ++result.superseded; continue; }
            }
            if (!result.material++) result.first_material = path + ":" + name;
        }
    return result;
}
} // namespace

// ── seam implementation ──────────────────────────────────────────────────────

extern "C" {

int be_step_attached(be_ctx* be, int64_t ordinal,
                     const char* const* render_product_paths, size_t num_products,
                     double step_start, double step_end,
                     char* err, size_t errlen) {
    ovr::detail::WallProfile wall("attached", ordinal);
    auto fail = [&](const std::string& m) -> int {
        set_be_err(m);
        if (err && errlen) std::snprintf(err, errlen, "%s", m.c_str());
        return 1;
    };
    if (!be) return 1;
    if (be->sensor_history_pending)
        return fail("previous sensor step was not finalized");
    if (!be->ext) return fail("no ovstage is attached");
    if (!render_product_paths || num_products == 0)
        return fail("render product set is empty");
    for (size_t i = 0; i < num_products; ++i) {
        if (!render_product_paths[i] || !render_product_paths[i][0])
            return fail("render product path is empty");
    }
    path_dictionary_instance_t* ext_dict = ovstage_get_path_dictionary(be->ext);
    if (!ext_dict) return fail("attached stage has no path dictionary");
    PulledScene delta;
    const ovstage_ordinal_t end_ordinal = ordinal;
    const bool notified_snapshot_due = be->attached_snapshot_pending &&
        end_ordinal >= be->attached_snapshot_ordinal;
    bool snapshot_due = notified_snapshot_due;
    const bool cache_was_valid = be->attached_pull_valid;
    std::unique_ptr<ovr_backend_preparation, decltype(&ovr_release_backend_preparation)>
        backend_preparation(nullptr, &ovr_release_backend_preparation);
    if (!be->large_scene_decided) {
        // Very large stages default to the large-scene policy: the documented
        // update_from_stage notification contract for structure and population
        // and the backend's scale defaults. Decide before the backend exists.
        be->large_scene_decided = true;
        const char* forced = std::getenv("OVR_LARGE_SCENE");
        size_t prims = 0;
        if (forced && *forced) {
            be->large_scene = std::strcmp(forced, "0") != 0;
        } else {
            size_t threshold = 500'000;
            if (const char* setting = std::getenv("OVR_LARGE_SCENE_PRIMS"); setting && *setting)
                threshold = size_t(std::strtoull(setting, nullptr, 10));
            ovstage_filter_t filter{};
            ovstage_query_handle_t query = OVSTAGE_INVALID_QUERY_HANDLE;
            const auto enqueued = ovstage_query(be->ext, &filter, nullptr, 0, &query);
            ovstage_query_result_t result{};
            if (enqueued.status == OVSTAGE_OK && query != OVSTAGE_INVALID_QUERY_HANDLE &&
                ovstage_fetch_query_result(be->ext, query, OVSTAGE_TIMEOUT_INFINITE, &result) == OVSTAGE_OK) {
                prims = result.total_prim_count;
                (void)ovstage_release_query_result(be->ext, &result);
            }
            (void)inst_complete(be->ext, enqueued, "large-scene prim count");
            if (query != OVSTAGE_INVALID_QUERY_HANDLE) (void)ovr::source::release_query(be->ext, query);
            be->large_scene = threshold && prims >= threshold;
        }
        ovr_set_large_scene(be->renderer, be->large_scene);
        if (std::getenv("OVR_PROFILE_LOAD"))
            std::fprintf(stderr, "OVR large-scene prims=%zu policy=%d\n", prims, int(be->large_scene));
    }
    if (!cache_was_valid)
        backend_preparation.reset(prepare_product_backend(be, end_ordinal,
            render_product_paths, num_products, step_start, step_end));
    wall.mark("backend-metadata");
    // Capture only the independent storage capability. Never retain the
    // renderer in the source worker or block collection on asynchronous init.
    auto source_storage = ovr_scene_byte_allocator(be->renderer);
    bool native_delta = false;
    bool native_reader_present = false;
#ifdef OVR_BUILD_NATIVE_FABRIC_READER
    bool native_captured = false;
    if (!be->fabric_changes) be->fabric_changes = std::make_unique<FabricChanges>(be->ext);
    native_reader_present = be->fabric_changes->available();
    if (native_reader_present &&
        (!cache_was_valid || notified_snapshot_due || end_ordinal != be->attached_pull_ordinal)) {
        ChangedCells changed;
        bool requires_full = true;
        const bool captured = be->fabric_changes->capture(end_ordinal, changed, requires_full);
        native_captured = captured;
        if (wall.enabled()) {
            std::map<std::string, size_t> counts;
            for (const auto& [path, names] : changed)
                for (const auto& name : names) ++counts[name];
            std::fprintf(stderr, "OVRFABRIC ordinal=%llu captured=%d full=%d paths=%zu attributes=%zu\n",
                static_cast<unsigned long long>(end_ordinal), captured, requires_full, changed.size(), counts.size());
            for (const auto& [name, count] : counts)
                std::fprintf(stderr, "OVRFABRIC attribute=%s rows=%zu\n", name.c_str(), count);
        }
        // Only a complete listener window can override a population notification.
        // Failed captures, membership edits and invalid renderer caches re-anchor.
        snapshot_due = true;
        if (captured && !requires_full && cache_was_valid && end_ordinal >= be->attached_pull_ordinal) {
            // Match the complete snapshot's consumer interest. A native
            // listener also observes settings that this renderer never reads.
            for (auto prim = changed.begin(); prim != changed.end();) {
                for (auto name = prim->second.begin(); name != prim->second.end();)
                    if (!rasterSceneAttribute(*name)) name = prim->second.erase(name);
                    else ++name;
                if (prim->second.empty()) prim = changed.erase(prim);
                else ++prim;
            }
            native_delta = pull_changed_cells(be->ext, end_ordinal, changed, &delta);
            snapshot_due = !native_delta;
        }
        wall.mark(native_delta ? "fabric-delta" : "fabric-reanchor");
    }
#endif
    // The journal proof's window normally starts after the last retained step.
    // An orchestrated host may certify that the next ordinal holds only its own
    // outputs (ovrtx.raster.input_window.v1); skipping it lets bounded OVStage
    // change history still cover the scene changes the proof must observe. The
    // ordinary path keeps its own window: its incremental mirror refresh is not
    // qualified with a host window, and a refused range still re-anchors.
    // The public declaration carries uint64_t ordinals: read them as the
    // signed ordinals they encode.
    const bool input_declared = be->input_window_declared &&
        static_cast<ovstage_ordinal_t>(be->declared_input_ordinal) == end_ordinal;
    const std::optional<ovstage_ordinal_t> declared_input_start = input_declared
        ? std::optional(static_cast<ovstage_ordinal_t>(be->declared_input_start)) : std::nullopt;
    const uint32_t declared_input_flags = input_declared ? be->declared_input_flags : 0;
    be->input_window_declared = false;
    be->declared_input_start = 0;
    be->declared_input_ordinal = 0;
    be->declared_input_flags = 0;
    // Every reader of retained_next requires the step to advance past the cache.
    const auto window = ovr::provider::stage::attached_window(cache_was_valid, be->attached_pull_ordinal,
        end_ordinal, declared_input_start, ovr::provider::stage::host_owns_next_ordinal_setting());
    const ovstage_ordinal_t retained_next = window.retained_next;
    const bool host_window = window.host_window;
    const ovstage_ordinal_t window_first = window.first;
    struct ChangeReadTask {
        be_ctx* backend{};
        ovstage_ordinal_t start{}, end{};
        PulledScene* output{};
        std::shared_ptr<ovr::ImmutableByteAllocator> storage;
        ovr::source::RangeRestampFilter* restamps{};
        bool okay{};
        std::string error;
    } change_read_task{be, retained_next, end_ordinal, &delta, source_storage};
    // Unchanged transform restamps are withheld by source identity and folded
    // as ordinals after the delta (range_restamp_filter.h). The worker reads
    // the retained snapshot, which nothing mutates before the range joins.
    // OVR_RANGE_RESTAMP_FILTER=0 decodes every row into the named delta.
    std::optional<ovr::source::RetainedRestampFilter> restamp_filter;
    {
        const char* setting = std::getenv("OVR_RANGE_RESTAMP_FILTER");
        if ((!setting || std::strcmp(setting, "0") != 0) && be->attached_pull &&
            be->attached_pull->complete() && be->attached_pull->matches(be->ext, be->attached_pull_ordinal))
            change_read_task.restamps = &restamp_filter.emplace(*be->attached_pull, be->ext);
    }
    // The reads are independent public operations on already-sealed input.
    // Retire the range ticket before classification touches its borrowed
    // state. Both tickets also join on early returns.
    ReadWorker::Ticket change_read_ticket;
    bool changes_prefetched = false;
    const char* census_overlap = std::getenv("OVR_CENSUS_READ_OVERLAP");
    const bool owned_window = !native_reader_present && be->owned_notified && cache_was_valid &&
        be->owned_after == be->attached_pull_ordinal &&
        be->owned_transforms.ordinal == end_ordinal;
    const bool owned_available = owned_window;
    // Producer-journal steady state (stage/journal_ingestion.h). Decided before
    // speculative reads start: when it engages, it needs neither of them.
    const bool journal_eligible = ovr::provider::stage::journal_ingestion_enabled() &&
        cache_was_valid && !snapshot_due && !native_reader_present && !owned_window &&
        !be->owned_notified && end_ordinal > be->attached_pull_ordinal && be->attached_pull &&
        direct_scene_enabled() && be->direct_transforms_valid &&
        be->attached_native_instances_valid && !be->attached_native_instances.has_instances() &&
        !ovr_needs_backend_preparation(be->renderer);
    if (journal_eligible && !be->journal)
        be->journal = std::make_unique<ovr::provider::stage::JournalIngestion>();
    const bool journal_attempt = journal_eligible && be->journal->shouldAttempt();
    // Skip the ordinary speculative reads only while journal steps are
    // succeeding; a refused attempt then still pays only its own small reads.
    const bool journal_expected = journal_attempt &&
        be->journal->continuesPublication(be->attached_pull_ordinal);
    if ((!census_overlap || std::strcmp(census_overlap, "1") == 0) &&
        cache_was_valid && !snapshot_due && !owned_window && !native_delta && !journal_expected &&
        end_ordinal > be->attached_pull_ordinal) {
        try {
            if (!be->change_read_worker) be->change_read_worker = std::make_unique<ReadWorker>();
            change_read_ticket = be->change_read_worker->start([](void* context) {
                auto& task = *static_cast<ChangeReadTask*>(context);
                task.okay = pull_range(task.backend->ext, task.start, task.end, task.output,
                    &task.backend->attached_attribute_universe, false,
                    &task.backend->attached_pull_query, task.storage, task.restamps);
                if (!task.okay) task.error = g_be_err;
            }, &change_read_task);
        } catch (const std::exception& error) {
            std::fprintf(stderr, "OVRCHANGEPREFETCH refused reason=%s\n", error.what());
        }
    }
    struct WorldReadTask {
        PullQuery query;
        WorldConsumerBindings* binding{};
        ovstage_ordinal_t ordinal{};
    } world_read_task;
    // A speculative latest-world read is only consumed after the fresh public
    // instance census confirms that the retained query still covers the same
    // topology. It can run beside the range read and the census, using its own
    // reusable worker; a failed or changed census discards its result.
    ReadWorker::Ticket world_read_ticket;
    const char* overlap = std::getenv("OVR_SCENE_READ_OVERLAP");
    const char* selective_setting = std::getenv("OVR_SELECTIVE_WORLD_READS");
    const bool selective_worlds = selective_setting && std::strcmp(selective_setting, "1") == 0;
    // The stage notification contract (see trust_structure below) is decided
    // before any read starts: under it, structure-free windows select their
    // consumer worlds, so a speculative complete prefetch would be wasted and
    // would write the same binding records the selection copies from.
    const char* trust_setting = std::getenv("OVR_TRUST_STRUCTURE_NOTIFICATIONS");
    const bool trust_notifications = trust_setting && *trust_setting
        ? std::strcmp(trust_setting, "0") != 0
        : be->stage_notifications == 1 ? true
        : be->stage_notifications == 2 ? false : be->large_scene;
    const char* contract_selection_setting = std::getenv("OVR_CONTRACT_WORLD_SELECTION");
    const bool contract_selection = trust_notifications &&
        (!contract_selection_setting || std::strcmp(contract_selection_setting, "0") != 0);
    const auto& world_binding = be->world_consumers;
    const auto& world_cache = be->native_world_paths;
    const char* world_setting = std::getenv("OVR_NATIVE_WORLD_TRANSFORMS");
    const auto can_prefetch_world = [&] {
        return !selective_worlds && !contract_selection && (!overlap || std::strcmp(overlap, "1") == 0) &&
            !owned_available && !native_delta && !snapshot_due && cache_was_valid &&
            direct_scene_enabled() && be->direct_transforms_valid && be->direct_world_compatible &&
            end_ordinal > be->attached_pull_ordinal && be->attached_native_instances_valid &&
            !be->attached_native_instances.has_instances() &&
            world_binding.owner == be->ext && world_binding.dictionary == ext_dict &&
            world_binding.generation == be->direct_transforms.generation() &&
            world_binding.renderer_revision == ovr_world_consumer_revision(be->renderer) &&
            !world_binding.paths.empty() &&
            world_cache.matchesQuery(be->ext, ext_dict, world_binding.path_identity) &&
            (!world_setting || std::strcmp(world_setting, "0") != 0);
    };
    const auto start_world_read = [&] {
        try {
            if (!be->world_read_worker) be->world_read_worker = std::make_unique<ReadWorker>();
            world_read_task = {{world_cache.owner, world_cache.query, world_binding.paths.size()},
                               &be->world_consumers, end_ordinal};
            world_read_ticket = be->world_read_worker->start([](void* context) {
                auto& task = *static_cast<WorldReadTask*>(context);
                read_consumer_worlds(task.query, *task.binding, task.ordinal);
            }, &world_read_task);
        } catch (const std::exception& error) {
            std::fprintf(stderr, "OVRWORLDPREFETCH refused reason=%s\n", error.what());
        }
    };
    const char* early_world_setting = std::getenv("OVR_EARLY_WORLD_PREFETCH");
    const bool early_world = !early_world_setting || std::strcmp(early_world_setting, "0") != 0;
    if (early_world && !journal_expected && can_prefetch_world()) start_world_read();
    const bool world_started_early = bool(world_read_ticket);
    // An owned window's contract excludes membership and topology changes,
    // so the census retained by the previous complete step is still exact.
    const char* census_reuse_setting = std::getenv("OVR_OWNED_CENSUS_REUSE");
    bool reuse_census = owned_available && be->attached_native_instances_valid &&
        (!census_reuse_setting || std::strcmp(census_reuse_setting, "0") != 0);
    // Application contract (ovrtx.raster.stage_notifications.v1, default only
    // for large stages): every structural edit (clone, prim
    // creation or deletion) and every population update, including time-only
    // update_from_usd_time, is followed by ovrtx_update_from_stage. An
    // unnotified public window whose complete range holds no deletion or
    // structure column then lists every change: instancing and parents are
    // unchanged and derived worlds move only below its transform roots.
    // Decide after the range read joins. Any other window keeps complete
    // validation and complete world reads.
    const bool trust_structure = trust_notifications &&
        !owned_available && cache_was_valid && !snapshot_due && !native_delta &&
        be->attached_native_instances_valid && end_ordinal > be->attached_pull_ordinal;
    // Under the same contract, an unnotified step at the retained ordinal
    // reads the same committed state: hosts that render a paused simulation,
    // or wait for material publication, repeat the ordinal. Reuse the census
    // and the retained worlds instead of re-proving them (DSX: about 1.4 s
    // per repeated step). OVR_TRUSTED_REPEAT=0 restores the complete checks.
    const char* repeat_setting = std::getenv("OVR_TRUSTED_REPEAT");
    const bool trusted_repeat = trust_notifications &&
        (!repeat_setting || std::strcmp(repeat_setting, "0") != 0) &&
        !owned_available && cache_was_valid && !snapshot_due && !native_delta &&
        be->attached_native_instances_valid && end_ordinal == be->attached_pull_ordinal;
    if (trusted_repeat) reuse_census = true;
    ovr::source::NativeInstances fresh_native_instances;
    if (!reuse_census && !trust_structure && !fresh_native_instances.refresh(be->ext))
        return fail("attached native instance census failed");
    wall.mark("census");
    if (change_read_ticket) {
        try { change_read_ticket.wait(); changes_prefetched = true; }
        catch (const std::exception& error) {
            std::fprintf(stderr, "OVRCHANGEPREFETCH refused reason=%s\n", error.what());
            delta.clear();
        }
        wall.mark("range-join");
    }
    // Structure-free means the complete range read succeeded and holds only
    // values: transform_change_roots refuses deletions and structure columns.
    // transform_change_roots(delta) was computed twice per step (here and for
    // world_roots below; ~18% of factory's attached step). Reuse it while the
    // change set is the same container contents: size and end nodes match.
    struct ChangeRootsMemo {
        bool valid{};
        size_t size{};
        const void* first{};
        const void* last{};
        std::optional<std::vector<std::string>> roots;
    } roots_memo;
    const auto change_roots = [&]() -> const std::optional<std::vector<std::string>>& {
        const void* first = delta.empty() ? nullptr : static_cast<const void*>(&*delta.begin());
        const void* last = delta.empty() ? nullptr : static_cast<const void*>(&*delta.rbegin());
        if (!roots_memo.valid || roots_memo.size != delta.size() || roots_memo.first != first ||
            roots_memo.last != last) {
            roots_memo.roots = transform_change_roots(delta);
            roots_memo.valid = true;
            roots_memo.size = delta.size(); roots_memo.first = first; roots_memo.last = last;
        }
        return roots_memo.roots;
    };
    const bool trusted_structure = trust_structure && changes_prefetched &&
        change_read_task.okay && change_roots().has_value();
    // A journal step under the same contract keeps the retained census too:
    // structural edits arrive as notifications, which never take the journal
    // path (Pyramid: about 0.06 ms per step). If the journal refuses the step,
    // the census is read before the ordinary path continues.
    const char* journal_census_setting = std::getenv("OVR_JOURNAL_TRUSTED_CENSUS");
    const bool deferred_census = !trusted_structure && trust_structure && journal_expected &&
        (!journal_census_setting || std::strcmp(journal_census_setting, "0") != 0);
    if (trusted_structure || deferred_census) reuse_census = true;
    else if (trust_structure && !fresh_native_instances.refresh(be->ext))
        return fail("attached native instance census failed");
    const ovr::source::NativeInstances& native_instances =
        reuse_census ? be->attached_native_instances : fresh_native_instances;

    const auto is_native_proxy = [&](const std::string& path) {
        return native_instances.is_proxy(path);
    };

    const bool journal_ready = journal_attempt &&
        native_instances.same_census(be->attached_native_instances) && !native_instances.has_instances() &&
        ovr_direct_scene_ready(be->renderer, be->direct_transforms.generation()) &&
        be->direct_visibility.generation() == be->direct_transforms.generation() &&
        ovr_direct_lights_ready(be->renderer, &be->direct_transforms);
    if (wall.enabled() && journal_attempt && !journal_ready)
        std::fprintf(stderr, "OVRJOURNAL ordinal=%llu gated attempt=%d cache=%d due=%d direct_valid=%d world_only=%d "
            "census=%d scene_ready=%d visibility=%d lights=%d backend=%d\n",
            static_cast<unsigned long long>(end_ordinal), int(journal_attempt), int(cache_was_valid),
            int(snapshot_due), int(be->direct_transforms_valid), int(be->direct_transforms.worldOnly()),
            int(be->attached_native_instances_valid && native_instances.same_census(be->attached_native_instances)),
            int(ovr_direct_scene_ready(be->renderer, be->direct_transforms.generation())),
            int(be->direct_visibility.generation() == be->direct_transforms.generation()),
            int(ovr_direct_lights_ready(be->renderer, &be->direct_transforms)),
            int(!ovr_needs_backend_preparation(be->renderer)));
    if (journal_ready) {
        using ovr::provider::stage::JournalIngestion;
        auto& journal = *be->journal;
        const ovstage_ordinal_t previous = be->attached_pull_ordinal;
        JournalIngestion::Inputs inputs;
        inputs.stage = be->ext;
        inputs.previous = previous;
        inputs.end = end_ordinal;
        inputs.window_start = window_first;
        inputs.snapshot = &*be->attached_pull;
        inputs.snapshot_revision = be->attached_snapshot_revision;
        inputs.universe = &be->attached_attribute_universe;
        inputs.state = &be->direct_transforms;
        inputs.workspace = &be->direct_workspace;
        inputs.storage = source_storage;
        inputs.registry_attributes = be->attached_registry_attributes;
        // Light transforms follow drivers through direct publication; honor
        // the renderer's policy on the pending graph before any fold.
        inputs.accept = [be](const ovr::scene::TransformState& pending) {
            return ovr_direct_lights_ready(be->renderer, &pending);
        };
        // OVR_VERIFY_JOURNAL=N rereads the complete scene on every Nth journal
        // step (1 when not a number); pending folds span the steps between.
        const char* verify_setting = std::getenv("OVR_VERIFY_JOURNAL");
        const long verify_every = verify_setting ? std::max(1L, std::strtol(verify_setting, nullptr, 10)) : 0;
        const bool verify = verify_every && ++be->journal_verify_steps % static_cast<uint64_t>(verify_every) == 0;
        // After a run of published journal steps, prove the window on a worker
        // while this thread prepares and renders the frame, as OVGL does. The
        // frame is kept only if the proof holds; otherwise the ordinary path
        // renders this step again. Neither side writes what the other reads:
        // journal steps leave the retained snapshot unchanged (commitPending).
        // OVR_JOURNAL_OVERLAP=0 proves every window before rendering.
        const char* overlap_setting = std::getenv("OVR_JOURNAL_OVERLAP");
        constexpr uint32_t kSpeculativeStreak = 8;
        const bool overlap = (!overlap_setting || std::strcmp(overlap_setting, "0") != 0) && !verify &&
            journal.streak() >= kSpeculativeStreak;
        bool certified = journal.prepare(inputs);
        // A host-certified pose-only window (input_window.v2) needs no
        // residual proof. OVR_JOURNAL_POSE_ONLY=1 is a diagnostic stand-in for
        // the declaration on every host window.
        const char* pose_only_setting = std::getenv("OVR_JOURNAL_POSE_ONLY");
        const bool pose_only = certified && host_window && !verify &&
            ((declared_input_flags & OVR_INPUT_WINDOW_POSE_ONLY) ||
             (pose_only_setting && std::strcmp(pose_only_setting, "1") == 0)) &&
            journal.poseOnlyEligible();
        if (pose_only) {
            certified = journal.certifyPoseOnly(inputs);
            journal.finishProof(certified);
        }
        // A persistent worker: starting a thread per step cost about 0.27 ms
        // of Pyramid's 1.29 ms native step.
        struct ProofTask {
            ovr::provider::stage::JournalIngestion* journal;
            const ovr::provider::stage::JournalIngestion::Inputs* inputs;
            bool proven = false;
        } proof_task{&journal, &inputs};
        ReadWorker::Ticket proof;
        if (certified && overlap && !pose_only) {
            try {
                if (!be->journal_proof_worker) be->journal_proof_worker = std::make_unique<ReadWorker>();
                proof = be->journal_proof_worker->start([](void* context) {
                    auto& task = *static_cast<ProofTask*>(context);
                    task.proven = task.journal->prove(*task.inputs);
                }, &proof_task);
            } catch (const std::exception&) {}
        }
        if (certified && !proof && !pose_only) {
            const bool proven = journal.prove(inputs);
            journal.finishProof(proven);
            certified = proven;
        }
        // Products come from the retained snapshot: the residual proofs show
        // that none of their inputs changed after it. Camera worlds, including
        // cameras under journal drivers, come from the transaction.
        std::vector<DerivedProduct> journal_products;
        SensorRenderPlan journal_plan;
        std::map<std::string, be_ctx::SensorHistory> journal_history;
        if (certified) {
            try {
                const ovr::source::SceneReadContext product_source(be->ext, previous, *be->attached_pull,
                    ovr::source::CertifiedSnapshotLag{journal.retainedOrdinal(previous)});
                // Residual range reads cannot observe derived hierarchy changes.
                // Keep the ordinary path's membership and current-parent proof,
                // unless the stage notification contract is trusted: then
                // structure changes arrive as notifications (a full step), and
                // retained membership and parents are current, as on the
                // ordinary path's trusted windows.
                validate_direct_source(be, end_ordinal, product_source, trust_notifications);
                journal_products.reserve(num_products);
                for (size_t i = 0; certified && i < num_products; ++i) {
                    std::string error;
                    DerivedProduct product;
                    // A rejected product is reported by the ordinary path.
                    certified = derive_render_product(product_source, render_product_paths[i],
                                                      "attached stage", &product, &error);
                    if (certified) journal_products.push_back(std::move(product));
                }
                std::string schedule_error;
                certified = certified && plan_sensor_frames(be, journal_products, step_start, step_end,
                                                            &journal_plan, &journal_history, &schedule_error);
            } catch (const std::exception& error) {
                if (wall.enabled())
                    std::fprintf(stderr, "OVRJOURNAL ordinal=%llu refused reason=%s\n",
                        static_cast<unsigned long long>(end_ordinal), error.what());
                certified = false;
            }
        }
        std::optional<ovr::scene::TransformTransaction> journal_transaction;
        // apply() never changes retained values; journal steps only stage them.
        if (certified && !journal.apply(inputs, journal_transaction)) certified = false;
        bool folded = false;
        if (certified && verify) {
            // Qualification mode: fold every pending step, then a complete
            // reread must match the retained snapshot. Any material difference
            // fails the step.
            // The snapshot describes this step only once it succeeds.
            be->attached_pull_valid = false;
            journal.commitPending(inputs);
            if (!journal.flush(be->ext, *be->attached_pull, end_ordinal))
                return fail("Journal snapshot fold failed: " + journal.refusal());
            folded = true;
            const auto check = verify_journal_snapshot(be, end_ordinal, is_native_proxy);
            std::fprintf(stderr, "OVRJOURNALVERIFY ordinal=%llu acquired=%d provenance_only=%zu numerically_equal=%zu "
                "superseded=%zu material=%zu first_material=%s\n",
                static_cast<unsigned long long>(end_ordinal), int(check.acquired), check.provenance_only,
                check.numerically_equal, check.superseded, check.material, check.first_material.c_str());
            if (!check.acquired || check.material)
                return fail("journal verification failed at " + check.first_material);
        }
        if (!certified) {
            if (proof) {
                proof.wait();
                journal.finishProof(proof_task.proven);
            }
            if (wall.enabled())
                std::fprintf(stderr, "OVRJOURNAL ordinal=%llu refused reason=%s\n",
                    static_cast<unsigned long long>(end_ordinal), journal.refusal().c_str());
        } else {
            wall.mark("journal");
            const auto changed = journal_transaction->affectedNodes();
            if (be->cur_ordinal >= std::numeric_limits<ovstage_ordinal_t>::max() - 2)
                return fail("direct scene ordinal space exhausted");
            const ovstage_ordinal_t render_ordinal = be->cur_ordinal + 1;
            be->cur_ordinal = render_ordinal + 1;
            bool speculation_refused = false;
            // Rendering answers pending picks. A refused speculative frame is
            // discarded and rendered again, and that frame must answer them.
            const auto pending_picks = be->pending_pick_rects;
            {
                // The private mirror does not receive journal poses.
                be->direct_mirror_stale |= !changed.empty();
                be->direct_bypass_active = true;
                be->direct_pending = &journal_transaction->view();
                // Sparse records are valid only after a previous journal publication.
                const bool sparse = journal.continuesPublication(previous);
                ovr_set_direct_scene(be->renderer, be->direct_pending, &be->direct_visibility,
                    changed.data(), changed.size(), sparse);
                struct JournalPendingReset { be_ctx* be; ~JournalPendingReset() {
                    be->direct_bypass_active = false; be->direct_pending = nullptr;
                    ovr_set_direct_scene(be->renderer, nullptr, nullptr, nullptr, 0, false);
                } } journal_pending_reset{be};
                if (ovr_publish_direct_scene(be->renderer, render_ordinal, !changed.empty() || !sparse))
                    return fail("Persistent scene publication failed");
                wall.mark("publish");
                // Journal steps leave the retained snapshot at its last fold.
                auto source_context = ovr::source::SceneReadContext(
                    be->ext, end_ordinal, *be->attached_pull,
                    ovr::source::CertifiedSnapshotLag{folded ? end_ordinal : journal.retainedOrdinal(previous)},
                    be->direct_pending, &native_instances)
                    .withResolvedVisibility(be->direct_visibility);
                struct RestoreJournalSource {
                    ovgl_renderer_t* renderer;
                    ovr::provider::SceneInputs previous;
                    ~RestoreJournalSource() { ovr_set_scene_inputs(renderer, previous); }
                } restore_journal_source{be->renderer, ovr_set_scene_inputs(be->renderer, {&source_context, nullptr})};
                const char* noted_setting = std::getenv("OVR_REUSE_NOTED_PRIMS");
                be->reuse_noted_prims = !noted_setting || std::strcmp(noted_setting, "0") != 0;
                std::string render_error;
                if (!render_sensor_plan(be, journal_products, journal_plan, render_ordinal,
                                        step_start, step_end, &journal_history, &render_error, &source_context))
                    return fail(render_error);
                wall.mark("render");
                if (proof) {
                    bool proven = false;
                    try {
                        proof.wait();
                        proven = proof_task.proven;
                    } catch (const std::exception&) {}
                    journal.finishProof(proven);
                    speculation_refused = !proven;
                    wall.mark("proof-join");
                }
            }
            if (speculation_refused) {
                // Discard the speculative frame: the transaction is not
                // committed, the retained snapshot never changed, and the
                // ordinary path renders this step again with a full instance
                // publication, so no unproven pose outlives the step.
                be->direct_force_full_publication = true;
                be->pending_pick_rects = pending_picks;
                if (wall.enabled())
                    std::fprintf(stderr, "OVRJOURNAL ordinal=%llu refused reason=%s speculative=1\n",
                        static_cast<unsigned long long>(end_ordinal), journal.refusal().c_str());
            } else {
                journal_transaction->commit();
                be->direct_transforms_valid = true;
                if (!folded) journal.commitPending(inputs);
                const auto& stats = journal.stats();
                // Declared-window bindings record the snapshot ordinal they last
                // published; journal steps advance the retained step independently.
                be->transform_updates.reset();
                be->pending_sensor_history = std::move(journal_history);
                be->sensor_history_pending = true;
                be->attached_pull_ordinal = end_ordinal;
                be->attached_render_ordinal = render_ordinal;
                // A producer declaration is per window; this window is consumed.
                be->owned_transforms = {};
                be->owned_after = 0;
                be->owned_notified = false;
                be->attached_pull_valid = true;
                journal.published(previous, end_ordinal);
                if (wall.enabled())
                    std::fprintf(stderr, "OVRJOURNAL ordinal=%llu entries=%zu edits=%zu changed=%zu window=%llu "
                        "frontier=%llu journal_ms=%.3f proof_ms=%.3f (poll=%.3f registry=%.3f) apply_ms=%.3f "
                        "(edit=%.3f tx=%.3f fold=%.3f) rebound=%d overlapped=%d\n",
                        static_cast<unsigned long long>(end_ordinal), stats.entries, stats.edits, stats.changed,
                        static_cast<unsigned long long>(stats.window_start),
                        static_cast<unsigned long long>(stats.frontier), stats.journal_ms, stats.proof_ms,
                        stats.poll_ms, stats.registry_ms, stats.apply_ms, stats.edit_ms, stats.transaction_ms,
                        stats.fold_ms, int(stats.rebound), int(bool(proof) || overlap));
                return 0;
            }
        }
    }
    // Journal steps leave the retained snapshot at its last fold; everything
    // below reads it as of the retained step.
    if (be->journal && be->journal->pending()) {
        if (!be->attached_pull || !be->journal->flush(be->ext, *be->attached_pull, be->attached_pull_ordinal)) {
            const bool changed = be->journal->retainedChanged();
            if (wall.enabled())
                std::fprintf(stderr, "OVRJOURNAL ordinal=%llu fold-refused reason=%s changed=%d\n",
                    static_cast<unsigned long long>(end_ordinal), be->journal->refusal().c_str(), int(changed));
            // Re-anchor from a complete read rather than diffing a snapshot
            // that may not describe the retained step.
            (void)be->journal->reset();
            be->attached_pull_valid = false;
            return be_step_attached(be, ordinal, render_product_paths, num_products, step_start, step_end, err, errlen);
        }
        wall.mark("journal-fold");
    }
    if (deferred_census) {
        if (!fresh_native_instances.refresh(be->ext))
            return fail("attached native instance census failed");
        if (!fresh_native_instances.same_census(be->attached_native_instances)) {
            // The contract was broken; re-anchor from a complete read.
            be->attached_pull_valid = false;
            return be_step_attached(be, ordinal, render_product_paths, num_products, step_start, step_end, err, errlen);
        }
        wall.mark("census");
    }

    // 0. Classify against the retained committed snapshot after refreshing the
    //    latest public instance census. The shim rejects ordinals above the
    //    write floor; population notifications/structure changes require a
    //    full read. This cache is not a historical-topology reconstruction:
    //      - the SAME ordinal with no invalidation reuses the retained values;
    //      - a LATER ordinal reads recorded changes in (retained, ordinal] and
    //        supplements current virtual proxy worlds. An empty effective
    //        window is kUnchanged; a window of
    //        only transform columns on already-mirrored prims is kXformOnly
    //        (mirror just those transforms + refresh ovgl's cached scene);
    //        anything else falls back to the original full path (kFull).
    enum StepMode { kFull, kDelta, kXformOnly, kUnchanged };
    StepMode mode = kFull;
    bool complete_public_window = false;
    // Owned scratch for this sealed step only; not a cross-frame world cache.
    std::optional<PulledScene> latest_instance_worlds;
    // Transform-changed prims of a complete ordinary window; bounds which
    // derived worlds this step must re-read. Empty optional means all.
    std::optional<std::vector<std::string>> world_roots;
    // World changes are confined to delta keys: a bounded window that touches
    // no native-instance namespace (proxy worlds were not re-read wholesale).
    bool bounded_worlds = false;
    // kDelta working set: the EFFECTIVE window changes per
    // prim, captured during classification — after the fold below the
    // retained snapshot equals the window, so the diff must be recorded now.
    std::map<std::string, std::vector<std::string>> effective_changes;
    const ovstage_ordinal_t cached_ordinal_before = be->attached_pull_ordinal;
    const bool cached_has_omni_xform =
        be->attached_attribute_universe.count("omni:xform") != 0;
    auto owned = std::move(be->owned_transforms);
    // Native tracking observes both direct writes and population-derived
    // worlds. Never replace that complete set with a narrower producer hint.
    be->owned_transforms = {};
    be->owned_after = 0;
    be->owned_notified = false;
    uint64_t step_snapshot_revision = be->attached_snapshot_revision;
    const bool world_census_valid = !native_instances.has_instances() &&
        native_instances.same_census(be->attached_native_instances);
    if (!world_read_ticket && can_prefetch_world() && world_census_valid)
        start_world_read();
    TransformUpdates* numeric = nullptr;
    bool numeric_consumed = false;
    if (owned_available && direct_scene_enabled() && be->direct_transforms_valid &&
        !be->direct_transforms.worldOnly() &&
        !native_instances.has_instances() && be->attached_native_instances_valid &&
        native_instances.same_census(be->attached_native_instances) &&
        ovr_direct_scene_ready(be->renderer, be->direct_transforms.generation())) {
        try {
            if (be->direct_layout_owner != be->ext ||
                be->direct_layout_dictionary != ovstage_get_path_dictionary(be->ext))
                throw std::runtime_error("Transform layout owner mismatch");
            if (!be->transform_updates || !be->transform_updates->matches(
                    be->ext, be->direct_transforms.generation()))
                be->transform_updates = std::make_shared<TransformUpdates>(
                    be->ext, *be->attached_pull, be->direct_transforms, be->direct_layouts,
                    [be](const std::string& path) { return be->has_attr(path, kLocalMatrixAttribute); });
            numeric = be->transform_updates.get();
            numeric->begin();
        } catch (const std::exception& error) {
            be->transform_updates.reset();
            numeric = nullptr;
            std::fprintf(stderr, "OVRNUMERICBINDREFUSED reason=%s\n", error.what());
        }
    }
    // Namespace/schema and population changes synchronize through the normal
    // update_from_stage notification above. Polling usd-path layout_generation
    // here cannot replace that notification: derived metadata misses populated
    // changes in this runtime and a retained query has fixed membership.
    // Ordinary value writes use range reads; refused history still takes kFull.

    // The publisher's own changed set for this exact window, if it announced one.
    // Taken unconditionally so a stale entry can never survive into a later
    // window, and used only when the incremental preconditions already hold --
    // a pending re-anchor still owes a full pull.
    auto declared = std::move(owned);
    const bool declared_available = owned_available;
    bool declared_delta = false;
    if (declared_available && (!snapshot_due || owned_available) && cache_was_valid &&
        end_ordinal > be->attached_pull_ordinal) {
        declared_delta = pull_declared_set(be->ext, end_ordinal, declared, &delta,
                                          numeric);
        if (owned_available && numeric && declared_delta) {
            numeric->finish();
            if (numeric->complete && numeric->admitted) numeric_consumed = true;
            else declared_delta = false;
        }
        if (owned_available && numeric && !declared_delta) {
            // A newly authored omni:xform may be absent from the retained
            // layout. Decode this declared set normally to establish it; do
            // not repeatedly full-read a discovery universe that omits it.
            numeric = nullptr;
            be->transform_updates.reset();
            declared_delta = pull_declared_set(be->ext, end_ordinal, declared, &delta, nullptr);
        }
        if (!declared_delta) delta.clear();
    }

    const bool native_census_unchanged = be->attached_native_instances_valid &&
        native_instances.same_census(be->attached_native_instances);
    // A topology change observed by an otherwise unchanged/fast step cannot
    // establish new resident-scene provenance. Latch refusal until a full
    // scene build succeeds, even if the public census later reverts.
    if (!native_census_unchanged) be->attached_native_instances_valid = false;
    be->attached_pull_valid = false;   // re-established only on full success
    if (numeric_consumed) {
        mode = numeric->effective.empty() ? kUnchanged : kDelta;
    } else if (declared_delta || (!snapshot_due && cache_was_valid &&
        end_ordinal >= be->attached_pull_ordinal)) {
        if (end_ordinal == be->attached_pull_ordinal && !native_delta) {
            mode = kUnchanged;
        } else {
            const ovstage_ordinal_t window_start = retained_next;
            // Public change tracking is a match-all query followed by an
            // ordinal range read. A refused delta is not a step failure:
            // classification stays kFull and the full pull re-establishes the
            // cache.
            if (changes_prefetched && !change_read_task.okay)
                set_be_err(change_read_task.error);
            const bool range_ok = native_delta || declared_delta ||
                (changes_prefetched ? change_read_task.okay :
                pull_range(be->ext, window_start, end_ordinal, &delta,
                           &be->attached_attribute_universe,
                           /*discover_attributes=*/false,
                           &be->attached_pull_query, source_storage));
            wall.mark("range-read");

            if (!range_ok) {
                if (wall.enabled()) {
                    std::fprintf(stderr, "OVRSTEPDIAG ordinal=%llu range_refused start=%llu prefetched=%d reason=%s\n",
                        static_cast<unsigned long long>(end_ordinal),
                        static_cast<unsigned long long>(window_start), int(changes_prefetched), g_be_err.c_str());
                }
                delta.clear();
                mode = kFull;
            } else {
            // Only an accepted ordinary public range establishes this new
            // retention proof. Narrow producer declarations/numeric delivery
            // keep their existing admission rules; refused history stays full.
            complete_public_window = !native_delta && !declared_delta;
            // OVStage population, including time-only update_from_usd_time,
            // writes values without range history (measured on 0.3 and 0.4:
            // a latest read returns the new value, a range read over its
            // ordinal returns nothing). That holds for every time-sampled
            // attribute, not only transforms: light inputs, material inputs,
            // visibility, points and instancer arrays too. Complete world
            // reads below recover transforms; values would stay at their
            // last complete read. Without the notification contract, under
            // which hosts notify every population update, an advancing public
            // window therefore re-anchors from a complete read, as a notified
            // step does. The complete-snapshot diff still yields incremental
            // modes. OVR_UNNOTIFIED_VALUE_REREAD=0 restores range-only value
            // reads for hosts that never update population.
            if (complete_public_window && !trust_notifications &&
                end_ordinal > cached_ordinal_before && unnotified_value_reread()) {
                complete_public_window = false;
                delta.clear();
                mode = kFull;
                if (wall.enabled())
                    std::fprintf(stderr, "OVRSTEPDIAG ordinal=%llu unnotified_window_reanchor\n",
                        static_cast<unsigned long long>(end_ordinal));
            } else {
            // An owned declaration lists every transform input of its window.
            // A public range read does not: population (including time-only
            // update_from_usd_time) changes transforms without range history,
            // so only the opt-in notification contract can bound it.
            const char* subtree_setting = std::getenv("OVR_SUBTREE_WORLD_READS");
            if (((declared_delta && owned_available) ||
                 (complete_public_window && trust_notifications)) &&
                (!subtree_setting || std::strcmp(subtree_setting, "0") != 0))
                world_roots = change_roots();
            wall.mark("change-roots");
            if (!supplement_native_proxy_worlds(
                    be->ext, end_ordinal, native_instances, &delta, latest_instance_worlds,
                    world_roots ? &*world_roots : nullptr, be))
                return fail("native proxy world refresh failed: " + g_be_err);
            wall.mark("proxy-worlds");
            bounded_worlds = world_roots && !latest_instance_worlds;

            // A window column whose payload is byte-identical to the retained
            // snapshot is a no-op restamp (the engine restamps the reserved
            // usd-prim-type/usd-schemas rows when a prim gains a column, and
            // producers may rewrite unchanged values). Matrix restamps are
            // effective when their ordinals change the selected authority;
            // otherwise the full path would forward the same input again.
            discard_viewport_light_collisions(delta);
            const auto classification = classify_range_changes(ovr::source::SceneReadContext(be->ext, cached_ordinal_before, *be->attached_pull), delta, be->mirror_pulled,
                is_native_proxy, effective_changes, range_change_options());
            mode = !classification.any_effective ? kUnchanged
                   : classification.xform_only   ? kXformOnly
                                                 : kDelta;
            }  /* bounded window */
            }  /* range pull succeeded */
        }
    }

    // Join before a full pull, mirror fallback or binding replacement. If the
    // current product/consumer bindings later change, read them afresh.
    bool worlds_prefetched = false;
    wall.mark("classify");
    if (world_read_ticket) {
        try { world_read_ticket.wait(); worlds_prefetched = !world_started_early || world_census_valid; }
        catch (const std::exception& error) {
            std::fprintf(stderr, "OVRWORLDPREFETCH refused reason=%s\n", error.what());
        }
    }
    wall.mark("world-join");

    // 1. Pull the committed state <= ordinal through the public vtable
    //    (per-STEP work — one pull no matter how many products render).
    //    Fast modes reuse the retained snapshot instead: kXformOnly folds the
    //    changed transform columns in, kUnchanged uses it as-is.
    std::optional<ovr::source::NumericSnapshotRead> scene;
    SourcePathIds source_path_ids;
    bool snapshot_replaced_cache = false;

    if (!numeric_consumed) numeric = nullptr;
    if (mode == kFull) { be->transform_updates.reset(); numeric = nullptr; }

    if (wall.enabled())
        std::fprintf(stderr, "OVRSTEPDIAG ordinal=%llu cache_valid=%d snapshot_due=%d notified=%d native_delta=%d "
            "declared_available=%d declared_delta=%d numeric_consumed=%d prefetched=%d mode=%d delta_prims=%zu cached=%llu\n",
            static_cast<unsigned long long>(end_ordinal), int(cache_was_valid), int(snapshot_due),
            int(notified_snapshot_due), int(native_delta), int(declared_available), int(declared_delta),
            int(numeric_consumed), int(changes_prefetched), int(mode), delta.size(),
            static_cast<unsigned long long>(cached_ordinal_before));
    if (mode != kFull && !numeric_consumed &&
        !(end_ordinal == cached_ordinal_before && delta.empty()) &&
        !be->attached_pull->foldExistingValues(be->ext, cached_ordinal_before, end_ordinal,
                                              delta, be->attached_value_updates)) {
        if (wall.enabled())
            std::fprintf(stderr, "OVRSTEPDIAG ordinal=%llu fold_refused\n", static_cast<unsigned long long>(end_ordinal));
        mode = kFull;
        be->transform_updates.reset();
    } else if (mode != kFull && !numeric_consumed && restamp_filter && changes_prefetched &&
               change_read_task.okay && !restamp_filter->restamps().empty()) {
        // The delta came from the filtered prefetch (declared/owned windows
        // never start it); its withheld rows carry only newer ordinals.
        if (!be->attached_pull->applyRestamps(be->ext, end_ordinal, restamp_filter->restamps())) {
            if (wall.enabled())
                std::fprintf(stderr, "OVRSTEPDIAG ordinal=%llu restamp_refused\n", static_cast<unsigned long long>(end_ordinal));
            mode = kFull;
            be->transform_updates.reset();
        }
    }
    const bool pulled_complete_scene = mode == kFull;
    if (mode == kFull) {
        // Canonical matrix columns resolve ordinary authored xform stacks.
        // Read raw operators only for prims without that complete source; the
        // opt-out exists for comparing this public-API read policy in diagnostics.
        const char* defer_setting = std::getenv("OVR_DEFER_AUTHORED_XFORMS");
        const bool defer_xforms = !defer_setting || std::strcmp(defer_setting, "0") != 0;
        scene = ovr::source::NumericSnapshotRead::acquireRasterScene(be->ext, end_ordinal, defer_xforms,
            &be->attached_attribute_universe, ovgl::detail::kViewportLightPaths);
        if (!scene) return fail("Numeric scene acquisition failed: " + g_be_err);
        if (!ovr::provider::stage::stage_attribute_count(be->ext, be->attached_registry_attributes))
            be->attached_registry_attributes = 0; // Unknown: range proofs that need it refuse.
        delta.clear();
        effective_changes.clear();

        // A population re-anchor requires a complete snapshot: its wholesale
        // writes are not guaranteed to appear in the ordinary ordinal change
        // stream.  The mirror still matches the retained snapshot, however,
        // so diff the two complete views and feed only changed columns through
        // the existing delta machinery.  This is also a safe optimization for
        // any other full-read fallback while the retained cache is valid.
        if (cache_was_valid && end_ordinal >= cached_ordinal_before && be->attached_pull->sameScope(*scene)) {
            const CompleteSnapshotDiff diff = diff_complete_snapshot(
                ovr::source::SceneReadContext(be->ext, cached_ordinal_before, *be->attached_pull),
                ovr::source::SceneReadContext(be->ext, end_ordinal, *scene), be->mirror_pulled, end_ordinal,
                is_native_proxy, &delta, &effective_changes);
            mode = !diff.any_effective ? kUnchanged
                   : diff.xform_only ? kXformOnly
                                     : kDelta;
            be->prototype_worlds.invalidate();
            be->world_snapshot.destinations.invalidate();
            be->attached_pull = std::move(scene);
            snapshot_replaced_cache = true;
        }
    }
    if (numeric_consumed) {
        try { numeric->apply(end_ordinal); }
        catch (const std::exception& error) { return fail(error.what()); }
    }

    wall.mark("retain");
    // Product settings and sensor cadence do not depend on resolved camera
    // poses. Start their backend while the CPU resolves the source hierarchy;
    // render_sensor_plan still consumes the final authoritative world context.
    const auto& product_view = mode == kFull ? *scene : *be->attached_pull;
    // Validate the complete set before rendering. OVRTX callers can isolate a
    // rejected product and retry the valid subset without silently losing output.
    std::vector<DerivedProduct> derived;
    derived.reserve(num_products);
    for (size_t i = 0; i < num_products; ++i) {
        std::string error;
        DerivedProduct product;
        if (!derive_render_product(ovr::source::SceneReadContext(be->ext, end_ordinal, product_view), render_product_paths[i],
                                   "attached stage", &product, &error))
            return fail(error);
        derived.push_back(std::move(product));
    }
    SensorRenderPlan render_plan;
    std::map<std::string, be_ctx::SensorHistory> next_sensor_history;
    std::string schedule_error;
    if (!plan_sensor_frames(be, derived, step_start, step_end, &render_plan,
                            &next_sensor_history, &schedule_error))
        return fail(schedule_error);
    wall.mark("products");
    // Product metadata is authoritative now. Overlap backend construction
    // with world resolution, source admission and collection; its worker owns only
    // copied options. Scope ownership joins unused work on every early exit.
    for (size_t i = 0; i < derived.size(); ++i) {
        if (render_plan[i].empty()) continue;
        if (ovr_backend_preparation_matches(backend_preparation.get(),
                derived[i].width, derived[i].height)) break;
        // Retire a refused speculative target before creating another device.
        // Only the complete scene's product/cadence decision is authoritative.
        backend_preparation.reset();
        size_t frame_bytes = 0;
        if (checked_image_byte_size(derived[i].width, derived[i].height, 4, &frame_bytes))
            backend_preparation.reset(ovr_prepare_backend(
                be->renderer, derived[i].width, derived[i].height));
        break;
    }
    // P3: the id-keyed direct path also serves scenes with native instances
    // (its transform decode already selects proxy world authority). Factory:
    // the attached step's mirror (21 ms) and world resolution (14 ms) drop
    // out, 75.4 -> 41.5 ms a frame pipelined, with identical captures; the Lit
    // suite, dsx-interior, dsx-overview and moore-lane render identically.
    // OVR_DIRECT_NATIVE_INSTANCES=0 restores the refusal.
    static const bool direct_native = [] {
        const char* value = std::getenv("OVR_DIRECT_NATIVE_INSTANCES");
        return !value || std::strcmp(value, "0") != 0;
    }();
    bool direct_bypass = direct_scene_enabled() &&
        mode != kFull && native_census_unchanged && (direct_native || !native_instances.has_instances()) &&
        be->direct_transforms_valid &&
        ovr_direct_scene_ready(be->renderer, be->direct_transforms.generation()) &&
        (numeric_consumed || admit_direct_changes(be, ovr::source::SceneReadContext(be->ext, end_ordinal, *be->attached_pull), effective_changes,
                                                  ext_dict, native_delta,
                                                  render_product_paths, num_products));

    bool current_worlds_refreshed = false;
    bool prototype_inputs_changed = false;
    std::string prototype_world_error;
    auto direct_candidate = [&]() -> std::optional<PreparedDirectTransforms> {
        const char* world_setting = std::getenv("OVR_NATIVE_WORLD_TRANSFORMS");
        // Ordinary retained public updates need current worlds, not a complete
        // CPU parent graph. Prototype locals are the only remaining local
        // consumer. Topology/schema changes and legacy authorities retain the
        // complete collection path; no producer declaration skips public reads.
        if (!direct_bypass && direct_scene_enabled() && mode != kFull &&
            be->direct_transforms_valid && be->direct_world_compatible &&
            ovr_prototype_local_consumer_revision(be->renderer) != 0 &&
            (complete_public_window ||
             (mode == kUnchanged && end_ordinal == cached_ordinal_before && !trusted_repeat)) &&
            cache_was_valid && !snapshot_due &&
            !pulled_complete_scene && !snapshot_replaced_cache &&
            native_census_unchanged && !native_instances.has_instances() &&
            (!world_setting || std::strcmp(world_setting, "0") != 0) &&
            prototype_world_value_changes(ovr::source::SceneReadContext(be->ext, end_ordinal, *be->attached_pull), effective_changes)) {
            try {
                bool worlds_changed = false;
                if (!refresh_numeric_world_values(be, end_ordinal, *be->attached_pull,
                        delta, effective_changes, worlds_changed,
                        latest_instance_worlds ? &*latest_instance_worlds : nullptr,
                        &be->attached_pull_query,
                        mode != kFull && world_roots ? &*world_roots : nullptr))
                    throw std::runtime_error(g_be_err);
                current_worlds_refreshed = true;
                if (worlds_changed && mode == kUnchanged) mode = kXformOnly;
                auto candidate = prepare_prototype_worlds(be, end_ordinal, *be->attached_pull,
                    delta, effective_changes, prototype_inputs_changed, native_instances,
                    render_product_paths, num_products);
                if (prototype_inputs_changed) mode = kDelta;
                return candidate;
            } catch (const PrototypeWorldFallback& error) {
                be->prototype_worlds.invalidate();
                if (prototype_inputs_changed) mode = kDelta;
                std::fprintf(stderr, "OVRPROTOTYPEWORLDS fallback reason=%s\n", error.what());
            } catch (const std::exception& error) {
                // Fresh data errors must never fall back to older retained
                // local bytes when the SDK omitted their change history.
                be->prototype_worlds.invalidate();
                prototype_world_error = error.what();
                return {};
            }
        }
        // A producer declaration narrows changed inputs; it does not make
        // cached local/derived authorities current after world-only updates.
        // Continue consuming public worlds across that transition instead of
        // reconstructing the hierarchy from stale derived columns.
        if (direct_bypass && be->direct_world_compatible &&
            (!owned_available || be->direct_transforms.worldOnly()) &&
            (!world_setting || std::strcmp(world_setting,"0") != 0)) {
            try {
                auto candidate = prepare_consumer_worlds(be, end_ordinal, ovr::source::SceneReadContext(be->ext, end_ordinal, *be->attached_pull),
                    render_product_paths, num_products, worlds_prefetched,
                    (native_delta || selective_worlds || (contract_selection && trusted_structure)) &&
                        !snapshot_due && !pulled_complete_scene &&
                        !snapshot_replaced_cache && cache_was_valid && end_ordinal > cached_ordinal_before,
                    effective_changes);
                if (mode == kUnchanged && candidate.view().resolvedCount()) mode = kXformOnly;
                return candidate;
            } catch (const std::exception& error) {
                std::fprintf(stderr,"OVRWORLDS refused reason=%s\n",error.what());
            }
        }
        if (!numeric_consumed)
            return prepare_direct_transforms(be, end_ordinal,
                ovr::source::SceneReadContext(be->ext, end_ordinal, mode == kFull ? *scene : *be->attached_pull),
                effective_changes, native_instances, mode == kFull,
                &source_path_ids, (owned_available && declared_delta) || trusted_structure);
        try {
            // Value admission and source structure are separate checks.
            validate_direct_source(be, end_ordinal, ovr::source::SceneReadContext(be->ext, end_ordinal, *be->attached_pull), owned_available);
            auto update = ovr::scene::TransformTransaction::prepare(be->direct_transforms,
                be->direct_workspace, numeric->generation, numeric->edits);
            return PreparedDirectTransforms(std::move(update));
        } catch (const std::exception& error) {
            be->direct_transforms_valid = false;
            std::fprintf(stderr, "OVRNUMERICPREPAREREFUSED reason=%s\n", error.what());
            return {};
        }
    }();

    if (!prototype_world_error.empty()) return fail(prototype_world_error);

    std::optional<ovr::scene::VisibilityState> direct_visibility_candidate;
    const auto prepare_visibility = [&](const ovr::source::NumericSnapshotRead& current) {
        direct_visibility_candidate.reset();
        if (!direct_candidate) return;
        // Both direct admission and unchanged/transform-only classification
        // exclude visibility/purpose edits. Structure is still validated above;
        // a rebuild, census change or graph generation change requires fresh
        // visibility. Mirror consumers can retain this state just like bypass
        // consumers, without repeating namespace and token decoding each frame.
        // General value deltas (including point poses) can do the same after
        // the ordinary complete range and fresh parent validation prove that
        // none of visibility's inputs changed. This does not suppress either
        // the parent read above or the derived-world refresh below.
        const bool retained_value_dependencies = mode != kFull &&
            complete_public_window && cache_was_valid && !snapshot_due &&
            !pulled_complete_scene && !snapshot_replaced_cache &&
            (direct_candidate->source_structure_validated ||
             direct_candidate->source_membership_validated) &&
            visibilityInputsUnchanged(effective_changes);
        const bool visibility_unchanged = direct_bypass || mode == kUnchanged ||
            mode == kXformOnly || retained_value_dependencies;
        if (visibility_unchanged && native_census_unchanged &&
            be->direct_visibility.generation() == direct_candidate->view().generation()) return;
        try {
            direct_visibility_candidate = prepare_direct_visibility(be,
                ovr::source::SceneReadContext(be->ext, end_ordinal, current), direct_candidate->view());
        } catch (const std::exception& error) {
            std::fprintf(stderr, "OVRDIRECT refused reason=%s\n", error.what());
            direct_candidate.reset();
            be->direct_transforms_valid = false;
        }
    };
    prepare_visibility(mode == kFull ? *scene : *be->attached_pull);
    direct_bypass &= direct_candidate.has_value();
    // Light definitions and complete world bindings must share the candidate
    // generation. Publication then updates emitters/domes from absolute worlds.
    if (direct_bypass && !ovr_direct_lights_ready(be->renderer, &direct_candidate->view()))
        direct_bypass = false;
    if (direct_bypass && be->direct_visibility.generation() != direct_candidate->view().generation())
        direct_bypass = false;
    // The retained source snapshot already includes this complete accepted update.
    // A stale mirror cannot consume a delta: reconstruct all values from that
    // snapshot. Failed/unknown source coverage above still performs a full pull.
    // Direct-path refusal does not invalidate a synchronized mirror. Keep
    // its incremental update path; only prior bypass publication makes the
    // mirror stale and requires reconstruction from the retained snapshot.
    if (be->direct_mirror_stale && !direct_bypass && mode != kFull) {
        be->transform_updates.reset();
        be->prototype_worlds.invalidate();
        be->world_snapshot.destinations.invalidate();
        scene = std::move(be->attached_pull);
        mode = kFull;
        // Discard a warm candidate before constructing a full graph. Its
        // transaction restores the last committed poses on this fallback.
        direct_candidate.reset();
        direct_candidate = prepare_direct_transforms(be, end_ordinal, ovr::source::SceneReadContext(be->ext, end_ordinal, *scene),
            effective_changes, native_instances, true);
        prepare_visibility(*scene);

    }
    auto& view = (mode == kFull) ? *scene : *be->attached_pull;
    if (!direct_bypass && !pulled_complete_scene && !current_worlds_refreshed &&
        !(trusted_repeat && mode == kUnchanged)) {
        bool worlds_changed = false;
        if (!refresh_numeric_world_values(be, end_ordinal, view, delta, effective_changes, worlds_changed,
                latest_instance_worlds ? &*latest_instance_worlds : nullptr, nullptr,
                mode != kFull && world_roots ? &*world_roots : nullptr))
            return fail(g_be_err);
        if (worlds_changed && mode == kUnchanged) mode = kXformOnly;
        if (worlds_changed && direct_candidate) {
            // Fallback world reads can change descendants absent from a
            // declared local-transform window. Retire the earlier transaction
            // before interpreting the now-current snapshot, or its old worlds
            // would override these refreshed values in the source context.
            direct_candidate.reset();
            direct_candidate = prepare_direct_transforms(be, end_ordinal, ovr::source::SceneReadContext(be->ext, end_ordinal, view),
                effective_changes, native_instances, mode == kFull, nullptr,
                (owned_available && declared_delta) || trusted_structure);
            prepare_visibility(view);
        }
    }
    if (direct_candidate && std::getenv("OVR_VERIFY_NATIVE_WORLDS") &&
        !verify_native_worlds(be, end_ordinal, ovr::source::SceneReadContext(be->ext, end_ordinal, view), direct_candidate->view()))
        return fail(g_be_err);
    latest_instance_worlds.reset();

    if (mode == kFull) {
        // Invalidate parent/discovery caches even when a full refresh was
        // selected by recovery rather than an explicit population notification.
        if (step_snapshot_revision == std::numeric_limits<uint64_t>::max())
            return fail("attached snapshot revision exhausted");
        ++step_snapshot_revision;
    }
    wall.mark("world-resolve");
    if (wall.enabled()) {
        const char* mode_name = mode == kFull ? "full" : mode == kDelta ? "delta" :
            mode == kXformOnly ? "transform" : "unchanged";
        std::fprintf(stderr,
            "OVRSCENECHANGE ordinal=%llu mode=%s effective_paths=%zu "
            "resolved_worlds=%zu census_unchanged=%u direct=%u\n",
            static_cast<unsigned long long>(end_ordinal), mode_name,
            effective_changes.size(),
            direct_candidate ? size_t(direct_candidate->view().resolvedCount()) : 0,
            unsigned(native_census_unchanged), unsigned(direct_bypass));
    }

    std::unique_ptr<ovr::detail::WallProfile> mirror_profile;
    if (wall.enabled())
        mirror_profile = std::make_unique<ovr::detail::WallProfile>("attached-mirror", end_ordinal);
    auto mark_mirror = [&](const char* phase) {
        if (mirror_profile) mirror_profile->mark(phase);
    };


    be->direct_bypass_active = direct_bypass;
    be->direct_pending = direct_candidate ? &direct_candidate->view() : nullptr;
    // Only a live transaction with unchanged visibility supplies a complete
    // sparse instance update. Rebuilds and visibility changes use the full path.
    const bool changed_complete = !be->direct_force_full_publication && direct_bypass && direct_candidate &&
        direct_candidate->update && !direct_visibility_candidate;
    be->direct_force_full_publication = false;
    const auto changed_nodes = changed_complete
        ? direct_candidate->update->affectedNodes()
        : std::span<const ovr::scene::TransformState::NodeId>{};
    const auto* source_visibility = direct_visibility_candidate ? &*direct_visibility_candidate :
        direct_bypass ? &be->direct_visibility : nullptr;
    ovr_set_direct_scene(be->renderer, be->direct_pending, source_visibility,
        changed_nodes.data(), changed_nodes.size(), changed_complete);
    struct DirectPendingReset { be_ctx* be; ~DirectPendingReset() {
        be->direct_bypass_active = false; be->direct_pending = nullptr; ovr_set_direct_scene(be->renderer, nullptr, nullptr, nullptr, 0, false);
    } } direct_pending_reset{be};
    // Bind the current retained source for refreshes as well as rebuilds.
    // This scope ends before the prepared transform transaction is retired.
    auto source_context = ovr::source::SceneReadContext(
        be->ext, end_ordinal, view, be->direct_pending, &native_instances);
    // Share the policy already resolved for this source transaction. Logical
    // instance paths absent from its membership retain collection's reader.
    if (source_visibility && be->direct_pending)
        source_context = source_context.withResolvedVisibility(*source_visibility);
    struct RestoreSourceContext {
        ovgl_renderer_t* renderer;
        ovr::provider::SceneInputs previous;
        ~RestoreSourceContext() { ovr_set_scene_inputs(renderer, previous); }
    } restore_source{be->renderer, ovr_set_scene_inputs(be->renderer, {&source_context, nullptr})};
    const char* noted_setting = std::getenv("OVR_REUSE_NOTED_PRIMS");
    be->reuse_noted_prims = !noted_setting || std::strcmp(noted_setting, "0") != 0;
    ovstage_ordinal_t render_ordinal = be->attached_render_ordinal;
    if (direct_bypass) {
        if (be->cur_ordinal >= std::numeric_limits<ovstage_ordinal_t>::max() - 2)
            return fail("direct scene ordinal space exhausted");
        render_ordinal = be->cur_ordinal + 1;
        be->cur_ordinal = render_ordinal + 1;
        // Invalidate before publishing changed state, including failure. A
        // repeated unchanged frame does not make a synchronized mirror stale.
        be->direct_mirror_stale |= mode != kUnchanged;
        if (ovr_publish_direct_scene(be->renderer, render_ordinal, mode != kUnchanged))
            return fail("Persistent scene publication failed");

    }
    if (!direct_bypass && mode == kXformOnly) {
        // Record transform layouts for changed source prims, preserving the
        // authority rule used by full ingestion and subsequent classification.
        const ovstage_ordinal_t o = be->cur_ordinal;
        if (o >= std::numeric_limits<ovstage_ordinal_t>::max() - 2)
            return fail("mirror ordinal space exhausted");
        ovr::source::SnapshotRecordReader transform_rows(source_context, delta.size());
        for (const auto& prim : delta) {
            SourceAdmissionValidation transform_validation(prim.first);
            const auto merged = transform_rows.find(prim.first);
            if (!merged) continue;
            const auto& cols = *merged;
            // Forward the selected world for official hierarchy to back-solve;
            // otherwise compose the newest local. Proxy ties select world.
            // Select one authority; reset locals may also forward a matching world.
            const auto at = [&](const char* name) { return cols.find(name); };
            const auto selected = ovr::source::selectTransforms(at);
            if (const auto world = ovr::source::worldAuthority(
                    selected.first, selected.second, is_native_proxy(prim.first))) {
                if (ovr::source::columnBytes(*world).size() != 16 * sizeof(double))
                    return fail("world transform for '" + prim.first + "' is not a 4x4 double matrix");
                if (!validate_source_admission_row(
                        &transform_validation, kWorldMatrixAttribute,
                        ovr::source::columnBytes(*world).data(), ovr::source::columnBytes(*world).size(),
                        DLDataType{kDLFloat, 64, 16},
                        OVSTAGE_SEMANTIC_MATRIX, false))
                    return fail(g_be_err);
                continue;  // worldMatrix stays a derived column in the diff bookkeeping
            }
            const auto local = selected.first;
            if (!local) continue;
            if (ovr::source::columnBytes(*local).size() != 16 * sizeof(double))
                return fail("transform for '" + prim.first + "' is not a 4x4 double matrix");
            if (!validate_source_admission_row(
                    &transform_validation, kLocalMatrixAttribute,
                    ovr::source::columnBytes(*local).data(), ovr::source::columnBytes(*local).size(),
                    DLDataType{kDLFloat, 64, 16},
                    OVSTAGE_SEMANTIC_MATRIX, false))
                return fail(g_be_err);
            be->note(prim.first, kLocalMatrixAttribute);
            const auto reset_world = ovr::source::matchingResetWorld(at, local, selected.second);
            if (!be->has_attr(prim.first, kWorldMatrixAttribute) || reset_world) {
                const auto value = reset_world ? reset_world : local;
                if (!validate_source_admission_row(
                        &transform_validation, kWorldMatrixAttribute,
                        ovr::source::columnBytes(*value).data(), ovr::source::columnBytes(*value).size(),
                        DLDataType{kDLFloat, 64, 16},
                        OVSTAGE_SEMANTIC_MATRIX, false))
                    return fail(g_be_err);
                be->note(prim.first, kWorldMatrixAttribute);
            }
            // A transform column can FIRST appear in a window (new column on
            // a known prim still classifies kXformOnly): record the derived
            // localMatrix as live so a later full pass diffs correctly.
            be->note_source_attribute(prim.first, kLocalMatrixAttribute);
        }
        // Physics can update hundreds or thousands of transforms at once.
        // Their validated values remain in the retained source records; only
        // derived-column bookkeeping and the renderer's transform refresh are
        // needed here.
        if (!seal_ordinal(be, o)) return fail("attached seal(local) failed");
        if (!seal_ordinal(be, o + 1)) return fail("attached seal(world) failed");
        be->cur_ordinal = o + 2;
        render_ordinal = o + 1;
        // Cheap-path hint: refresh the cached ovgl scene's worldMatrix column
        // at the new ordinal so render_frame reuses its geometry/material
        // caches. Failure is non-fatal — render_frame rebuilds from the
        // sealed snapshot whenever the ordinal it consumes was not published
        // by a successful refresh, which stays the correctness baseline.
        // W3: only the prims this window actually moved (see
        // refresh_transforms_for_delta) — kXformOnly means every column in
        // `delta` is a transform column, so `delta`'s key set IS the moved set.
        if (partial_refresh_enabled()) {
            refresh_transforms_for_delta(be->renderer, render_ordinal, delta, bounded_worlds);
        } else if (transform_window_affects_lights(
                       source_context, ext_dict, effective_changes)) {
            (void)ovgl_refresh_transforms(be->renderer, render_ordinal);
        } else {
            (void)ovgl_refresh_mesh_transforms(be->renderer, render_ordinal);
        }

    }

    if (!direct_bypass && mode == kDelta) {
        // Delta mirror (D4, DESIGN_CHANGE_TRACKING.md): UPSERT exactly the
        // effective window columns, tombstone exactly the window's deletes,
        // and bring new prims into existence — replacing the full re-pull +
        // full mirror rewrite (the measured ~2.8 s/step term on large
        // stages) with O(changed columns) work for EVERY window the
        // classifier can see, topology included (Isaac's spawn/despawn/RL
        // resets). kFull remains only for cold attach and a refused delta.
        // The renderer side stays honest by construction: geometry/topology
        // windows get no refresh hint, so render_frame's ordinal-moved
        // rebuild re-reads the mirror — and the per-mesh GL content cache
        // makes that rebuild re-upload only what actually changed.
        const ovstage_ordinal_t o = be->cur_ordinal;
        if (o >= std::numeric_limits<ovstage_ordinal_t>::max() - 2)
            return fail("mirror ordinal space exhausted");
        // Targeted-refresh gate, in two parts.
        //   refreshable — every non-transform change is either a shader/light
        //     input value edit ("inputs:*" — USD preview-surface and UsdLux
        //     both spell their value inputs this way), a simulation-only
        //     column ovgl provably never reads, or a typed camera/product
        //     parameter re-derived above, unused Camera UI metadata, or stable
        //     PointInstancer poses (validated by the retained placement path).
        //     With no topology in the window, the renderer can then publish
        //     the new ordinal in place
        //     instead of paying the ordinal-moved full scene rebuild.
        //   needs_materials — an "inputs:*" edit was seen, so the material
        //     network must be re-resolved before the publish. A window of
        //     transforms + physics state does NOT re-upload materials (that
        //     re-creates every GL texture; measured ~440 ms on the franka
        //     factory scene, 78% of a rebuild).
        // Anything else keeps the full-rebuild correctness baseline.
        bool refreshable = true;
        bool needs_materials = false;
        bool metadata_only = true;
        bool used_empty_selection = false;
        bool any_topology = false;
        const char* lookup_setting = std::getenv("OVR_SORTED_DELTA_LOOKUP");
        const bool sorted_lookup = !lookup_setting || std::strcmp(lookup_setting, "0") != 0;
        const bool has_new_rows = [&] {
            // This ledger is read-only during discovery; retire the cursor
            // before the following write loop can create or erase mirror rows.
            ovr::SortedLookup mirrored_prims(be->mirror_pulled, effective_changes.size(), sorted_lookup);
            return std::any_of(effective_changes.begin(), effective_changes.end(),
                [&](const auto& changed) { return mirrored_prims.find(changed.first) == be->mirror_pulled.end() &&
                    source_context.containsSnapshotPrim(changed.first); });
        }();
        const auto new_configuration = has_new_rows
            ? new_render_configuration_rows(source_context, be->mirror_pulled, ext_dict,
                                            native_instances, cache_was_valid && native_census_unchanged)
            : std::set<std::string>{};
        ovr::source::SnapshotRecordReader current_prims(source_context, effective_changes.size(), sorted_lookup);
        for (const auto& changed : effective_changes) {

            const std::string& path = changed.first;
            SourceAdmissionValidation delta_validation(path);
            const auto merged = current_prims.find(path);
            const bool was_mirrored = be->mirror_pulled.count(path) != 0;
            if (!merged) {
                // Whole-prim delete: the canonicalized fold erased the prim
                // (no live columns remain). Tombstone the mirror's copy and
                // drop the existence bookkeeping — exactly what the full
                // pass's disappearance diff would conclude.
                any_topology = true;

                if (was_mirrored) {
                    if (!mirror_delete_prim(be, o, path)) return fail(g_be_err);
                    be->mirror_pulled.erase(path);
                    be->mirror_cols.erase(path);
                }
                continue;
            }
            const auto& cols = *merged;
            const bool configuration_added = new_configuration.count(path) != 0;
            if (!was_mirrored) {
                any_topology |= !configuration_added;

            }
            bool touched_transform = false;
            std::vector<std::string> dead;
            for (const std::string& attr : changed.second) {
                if (is_transform_column(attr)) {
                    touched_transform = true;   // handled once below
                    metadata_only = false;
                    continue;
                }
                const auto cit = cols.find(attr.c_str());
                if (!cit) {
                    // Per-attribute tombstone: the canonicalized fold erased
                    // this column while the prim stays live. Mirror it as a
                    // column delete — only for columns the mirror actually
                    // carries; the reserved rows are engine-rejected and
                    // stay live for as long as the prim does.
                    refreshable = false;

                    if (attr == "usd-prim-type" || attr == "usd-schemas")
                        continue;
                    const auto prev = be->mirror_cols.find(path);
                    if (prev != be->mirror_cols.end() &&
                        has_source_attribute(prev->second, attr)) {
                        dead.push_back(attr);
                        erase_source_attribute(prev->second, attr);
                    }
                    continue;
                }
                const bool reset_refresh =
                    (attr == "omni:resetXformStack" || attr == "omni:fabric:resetXformStack") &&
                    can_refresh_reset_xform_stack(cols, attr, is_native_proxy(path));
                if (reset_refresh) {
                    // Restamp even an equal authoritative matrix, retain the flag batch,
                    // and refresh all transforms/lights after hierarchy runs.
                    touched_transform = true;
                    metadata_only = false;
                } else if (configuration_added) {
                    // Only the complete isolated-row guard may classify a new
                    // configuration column; writes below remain unchanged.
                } else if (attr.rfind("inputs:", 0) == 0) {
                    // A light's or dome's inputs (intensity, colour, shaping,
                    // texture) are re-read by the targeted light refresh in
                    // refresh_transforms_for_changed_paths, which covers the
                    // changed light path. Only shader inputs need the material
                    // network, whose refresh is still a full rebuild.
                    if (!ovgl_is_scene_light(be->renderer, path.c_str()))
                        needs_materials = true;
                    metadata_only = false;
                } else if (is_simulation_only_column(attr)) {
                    // Keep the existing simulation-only refresh contract.
                    metadata_only = false;
                } else if (is_point_instance_pose_column(cols, ext_dict, attr)) {
                    // Stable membership only. The renderer validates complete
                    // pose arrays and composes prototype-relative placements;
                    // indices, IDs, masks and relationships still rebuild.
                    metadata_only = false;
                } else if (!is_parameter_metadata_refreshable_column(cols, ext_dict, attr)) {
                    metadata_only = false;
                    refreshable = false;

                }
                if (cit->deleted) continue;   /* defensive: canonicalized above */
                const auto& c = *cit;
                DLDataType dt = c.dtype;
                if (attr == "usd-prim-type" || attr == "usd-schemas" ||
                    c.semantic == OVSTAGE_SEMANTIC_TOKEN_ID ||
                    c.semantic == OVSTAGE_SEMANTIC_RELATIONSHIP_PATH_ID)
                    dt = {kDLUInt, 64, 1};
                else if (c.semantic == OVSTAGE_SEMANTIC_CONNECTION_PATH_ID)
                    dt = {kDLUInt, 64, 2};
                else if (!dl_elem_bytes(dt) || ovr::source::columnBytes(c).size() % dl_elem_bytes(dt))
                    dt = {kDLUInt, 8, 1};
                if (!validate_source_admission_row(
                        &delta_validation, attr, ovr::source::columnBytes(c).data(), ovr::source::columnBytes(c).size(),
                        dt, c.semantic, c.is_array)) return fail(g_be_err);
                be->note_source_attribute(path, attr);
            }
            if (touched_transform) {
                // Use the same proxy-aware authority as the full/xform paths.
                const auto at = [&](const char* name) { return cols.find(name); };
                const auto selected = ovr::source::selectTransforms(at);
                const auto world = ovr::source::worldAuthority(
                    selected.first, selected.second, is_native_proxy(path));
                if (world) {
                    if (ovr::source::columnBytes(*world).size() != 16 * sizeof(double))
                        return fail("world transform for '" + path +
                                    "' is not a 4x4 double matrix");
                    if (!validate_source_admission_row(
                            &delta_validation, kWorldMatrixAttribute,
                            ovr::source::columnBytes(*world).data(), ovr::source::columnBytes(*world).size(),
                            DLDataType{kDLFloat, 64, 16},
                            OVSTAGE_SEMANTIC_MATRIX, false))
                        return fail(g_be_err);
                }
                // Transform-authority rule, verbatim from the kXformOnly and
                // full passes (pick_local_authority).
                const auto local = world ? std::nullopt : selected.first;
                if (local) {
                    if (ovr::source::columnBytes(*local).size() != 16 * sizeof(double))
                        return fail("transform for '" + path +
                                    "' is not a 4x4 double matrix");
                    if (!validate_source_admission_row(
                            &delta_validation, kLocalMatrixAttribute,
                            ovr::source::columnBytes(*local).data(), ovr::source::columnBytes(*local).size(),
                            DLDataType{kDLFloat, 64, 16},
                            OVSTAGE_SEMANTIC_MATRIX, false))
                        return fail(g_be_err);
                    be->note(path, kLocalMatrixAttribute);
                    const auto reset_world = ovr::source::matchingResetWorld(at, local, selected.second);
                    if (!be->has_attr(path, kWorldMatrixAttribute) || reset_world) {
                        const auto value = reset_world ? reset_world : local;
                        if (!validate_source_admission_row(
                                &delta_validation, kWorldMatrixAttribute,
                                ovr::source::columnBytes(*value).data(), ovr::source::columnBytes(*value).size(),
                                DLDataType{kDLFloat, 64, 16},
                                OVSTAGE_SEMANTIC_MATRIX, false))
                            return fail(g_be_err);
                        be->note(path, kWorldMatrixAttribute);
                    }
                    be->note_source_attribute(path, kLocalMatrixAttribute);
                } else if (!world) {
                    // Every transform authority source was deleted this
                    // window: the mirror's derived localMatrix must go too,
                    // exactly as the full pass's now_live diff would decide.
                    refreshable = false;

                    const auto prev = be->mirror_cols.find(path);
                    if (prev != be->mirror_cols.end() &&
                        has_source_attribute(prev->second, kLocalMatrixAttribute)) {
                        dead.push_back(kLocalMatrixAttribute);
                        erase_source_attribute(prev->second, kLocalMatrixAttribute);
                    }
                }
            }
            if (!dead.empty() && !mirror_delete_columns(be, o, path, dead))
                return fail(g_be_err);
            if (!was_mirrored) {
                // New prim: its columns all arrived in this window (first
                // writes are always effective) and were mirrored above; add
                // the existence bookkeeping the full pass keeps.
                be->mirror_pulled.insert(path);
                be->note(path);
            }
        }

        if (!seal_ordinal(be, o)) return fail("attached seal(local) failed");
        if (!seal_ordinal(be, o + 1)) return fail("attached seal(world) failed");

        be->cur_ordinal = o + 2;
        render_ordinal = o + 1;
        if (refreshable && !any_topology) {
            // Targeted refresh: materials first when (and only when) a shader
            // /light input actually changed (CPU-side re-resolution, no
            // publish), then refresh_transforms as the single publish point
            // (it also re-reads lights, covering UsdLux inputs:* edits). If
            // either fails the ordinal stays unpublished and render_frame
            // takes the full-rebuild correctness baseline for this frame.
            int material_status = 0;
            if (needs_materials) {
                material_status = ovgl_refresh_materials(be->renderer, render_ordinal).status;

            }
            if (!needs_materials || material_status == 0) {
                // Exact approved parameters/metadata do not change mesh,
                // light, or material state. Publish through the existing
                // empty-selection contract; it still enforces instance and
                // scene-readiness guards before advancing the render ordinal.
                used_empty_selection = metadata_only;
                const int transform_status = metadata_only
                    ? ovgl_refresh_transforms_partial(be->renderer, render_ordinal, nullptr, 0).status
                    : refresh_transforms_for_changed_paths(be->renderer, render_ordinal,
                                                           effective_changes, bounded_worlds);

            }
        }
        // Emit before render_sensor_plan: a long rebuild must not hide the
        // invalidation decision until its first frame eventually completes.

    }

    if (mode != kFull) {
        // 5+6 (fast modes). Render every due tick against the retained
        // snapshot; products with no due tick stay absent from the output.
        std::string rerr;
        mirror_profile.reset();
        wall.mark("mirror");
        // Hidden transform inputs cannot change public discovery metadata.
        // A published derived local also permits reuse when its layout matches.
        // Avoid rebuilding every moving mesh's complete attribute list.
        const bool reuse_discovery = mode == kXformOnly &&
            std::all_of(effective_changes.begin(), effective_changes.end(),
                [&](const auto& changed) {
                    const auto metadata = be->published_discovery.find(changed.first);
                    return metadata != be->published_discovery.end() &&
                        std::all_of(changed.second.begin(), changed.second.end(),
                            [&](const std::string& name) {
                                if (name == kLocalMatrixAttribute ||
                                    name == kWorldMatrixAttribute || name == "worldMatrix")
                                    return true;
                                // Unlike hidden authority inputs, this derived alias
                                // is discoverable. Reuse only an existing, identical
                                // layout; its first appearance must still publish it.
                                if (name != "omni:fabric:localMatrix") return false;
                                const auto* column = source_context.snapshotColumn(changed.first, name);
                                if (!column || column->deleted) return false;
                                const auto& value = *column;
                                return std::any_of(metadata->second.attrs.begin(), metadata->second.attrs.end(),
                                    [&](const SnapAttr& attr) {
                                        return attr.name == name && attr.is_array == value.is_array &&
                                            attr.semantic == be_sem_of(value.semantic) &&
                                            attr.dtype.code == value.dtype.code &&
                                            attr.dtype.bits == value.dtype.bits &&
                                            attr.dtype.lanes == value.dtype.lanes;
                                    });
                            });
                });
        std::map<std::string, SnapPrim> discovery;
        if (!reuse_discovery)
            discovery = prepare_discovery(be, source_context, ext_dict, &effective_changes);
        if (!render_sensor_plan(be, derived, render_plan, render_ordinal,
                                step_start, step_end, &next_sensor_history,
                                &rerr, &source_context))
            return fail(rerr);
        wall.mark("render");
        if (!compare_direct_transforms(be, end_ordinal, direct_candidate, direct_visibility_candidate))
            return fail("Direct transform comparison failed");
        // Unchanged frames preserve the admitted resource layouts. Rebuilding
        // their signatures here would scan the entire retained scene per frame.
        if (!be->direct_mirror_stale && mode != kUnchanged)
            remember_snapshot_layouts(be, source_context, &effective_changes);
        wall.mark("layout-publication");
        be->pending_sensor_history = std::move(next_sensor_history);
        be->sensor_history_pending = true;
        if (mode != kUnchanged)
            be->attached_meters_per_unit = pulled_meters_per_unit(source_context);
        be->attached_pull_ordinal = end_ordinal;
        be->attached_render_ordinal = render_ordinal;
        if (be->attached_snapshot_revision != step_snapshot_revision)
            (void)clear_pull_query(&be->attached_pull_query,
                                   "structure change pull query release");
        be->attached_snapshot_revision = step_snapshot_revision;
        // Node transfer publishes prepared metadata without allocating after
        // rendering succeeds. Failed steps leave the previous schema intact.
        if (!reuse_discovery) {
            for (const auto& changed : effective_changes)
                be->published_discovery.erase(changed.first);
            be->published_discovery.merge(discovery);
        }
        be->attached_pull_valid = true;
        if (notified_snapshot_due) {
            be->attached_snapshot_ordinal = 0;
            be->attached_snapshot_pending = false;
        }
#ifdef OVR_BUILD_NATIVE_FABRIC_READER
        if (native_captured) (void)be->fabric_changes->acknowledge(end_ordinal);
#endif

        return 0;
    }

    // 3. Record admitted source layouts and membership. Payloads remain in
    // the source snapshot; no scene data is written to the owned stage.
    const ovstage_ordinal_t o = be->cur_ordinal;
    if (o >= std::numeric_limits<ovstage_ordinal_t>::max() - 2)
        return fail("mirror ordinal space exhausted");

    std::set<std::string> pulled_now;
    std::map<std::string, SourceAttributeNames> mirror_cols_now;
    DiscoveryBuilder discovery_builder(be, ext_dict);
    SnapshotLayoutBuilder layout_builder(be, source_context);
    const bool profile_admission = std::getenv("OVR_PROFILE_SOURCE_ADMISSION") != nullptr;
    using AdmissionClock = std::chrono::steady_clock;
    const auto admission_ms = [](AdmissionClock::duration duration) {
        return std::chrono::duration<double, std::milli>(duration).count();
    };
    double admission_authority_ms = 0.0, admission_columns_ms = 0.0,
           admission_derived_ms = 0.0, admission_bookkeeping_ms = 0.0;
    size_t admission_columns = 0;
    size_t admitted_prims = 0;
    const auto reject_admission = [&](const std::string& error) { set_be_err(error); return false; };
    const auto admit_prim = [&](const std::string& path, const ovr::source::SnapshotRecordColumns& columns) -> bool {
        SourceAdmissionValidation full_validation(path);
        ++admitted_prims;
        const auto admission_started = profile_admission
            ? AdmissionClock::now() : AdmissionClock::time_point{};
        auto* metadata = discovery_builder.begin(path, columns.size());
        layout_builder.begin();
        std::optional<ovr::source::ColumnValueView> canonical_local;
        // Pick one authority exactly as the warm delta paths do. Native proxy
        // ties select their public world; ordinary ties remain local. Both
        // forms share the public hierarchy's two-ordinal cadence.
        const auto lookup = [&](const char* name) { return columns.find(name); };
        const auto selected = ovr::source::selectTransforms(lookup);
        const auto world = ovr::source::worldAuthority(selected.first, selected.second, is_native_proxy(path));
        const auto local = world ? std::nullopt : selected.first;
        if (world) {
            if (ovr::source::columnBytes(*world).size() != 16 * sizeof(double))
                return reject_admission("world transform for '" + path + "' is not a 4x4 double matrix");
        }
        const auto admission_authority_done = profile_admission
            ? AdmissionClock::now() : AdmissionClock::time_point{};
        bool any_live = false;
        // Preserve the admitted attribute surface, including derived locals.
        // Source columns arrive in lexical order; append their shared names
        // and insert the derived name at its sorted position below.
        SourceAttributeNames now_live;
        now_live.reserve(columns.size() + 1);
        for (const auto& col : columns) {
            if (profile_admission) ++admission_columns;
            const std::string& attr = col.first;
            const auto& c = col.second;
            layout_builder.column(attr, c, columns);
            if (c.deleted) continue;   // not live: drops out of now_live -> tombstoned below
            any_live = true;
            if (attr == "omni:fabric:localMatrix") canonical_local = c;
            if (is_transform_column(attr))
                continue;  // transforms handled below; raw ops stay flattened
            now_live.push_back(be->snapshot_name(attr));
            DLDataType dt = c.dtype;
            if (attr == "usd-prim-type" || attr == "usd-schemas" ||
                c.semantic == OVSTAGE_SEMANTIC_TOKEN_ID ||
                c.semantic == OVSTAGE_SEMANTIC_RELATIONSHIP_PATH_ID)
                dt = {kDLUInt, 64, 1};
            else if (c.semantic == OVSTAGE_SEMANTIC_CONNECTION_PATH_ID)
                dt = {kDLUInt, 64, 2};
            else if (!dl_elem_bytes(dt) || ovr::source::columnBytes(c).size() % dl_elem_bytes(dt))
                dt = {kDLUInt, 8, 1};
            if (!validate_source_admission_row(
                    &full_validation, attr, ovr::source::columnBytes(c).data(), ovr::source::columnBytes(c).size(),
                    dt, c.semantic, c.is_array)) return reject_admission(g_be_err);
            discovery_builder.column(metadata, now_live.back(), c, dt);
        }
        const auto admission_columns_done = profile_admission
            ? AdmissionClock::now() : AdmissionClock::time_point{};
        if (world) {
            if (!validate_source_admission_row(
                    &full_validation, kWorldMatrixAttribute,
                    ovr::source::columnBytes(*world).data(), ovr::source::columnBytes(*world).size(),
                    DLDataType{kDLFloat, 64, 16},
                    OVSTAGE_SEMANTIC_MATRIX, false))
                return reject_admission(g_be_err);
            any_live = true;
        } else if (local) {
            if (ovr::source::columnBytes(*local).size() != 16 * sizeof(double))
                return reject_admission("transform for '" + path + "' is not a 4x4 double matrix");
            if (!validate_source_admission_row(
                    &full_validation, kLocalMatrixAttribute,
                    ovr::source::columnBytes(*local).data(), ovr::source::columnBytes(*local).size(),
                    DLDataType{kDLFloat, 64, 16},
                    OVSTAGE_SEMANTIC_MATRIX, false))
                return reject_admission(g_be_err);
            be->note(path, kLocalMatrixAttribute);
            const auto reset_world = ovr::source::matchingResetWorld(lookup, local, selected.second);
            // Full source interpretation has resolved every authority and
            // parent. Publish that world alongside its local, so a retained
            // mirror world cannot hide an ancestor update (including aliases
            // that the source's canonical hierarchy does not interpret).
            const auto* resolved = direct_candidate ? direct_candidate->view().world(path) : nullptr;
            if (!be->has_attr(path, kWorldMatrixAttribute) || reset_world || resolved) {
                const auto value = reset_world ? reset_world : local;
                if (!validate_source_admission_row(
                        &full_validation, kWorldMatrixAttribute,
                        resolved ? static_cast<const void*>(resolved->data()) : ovr::source::columnBytes(*value).data(),
                        resolved ? sizeof(*resolved) : ovr::source::columnBytes(*value).size(),
                        DLDataType{kDLFloat, 64, 16},
                        OVSTAGE_SEMANTIC_MATRIX, false))
                    return reject_admission(g_be_err);
                be->note(path, kWorldMatrixAttribute);
            }
            const auto next = std::lower_bound(now_live.begin(), now_live.end(), kLocalMatrixAttribute);
            if (next == now_live.end() || *next != kLocalMatrixAttribute)
                now_live.insert(next, be->snapshot_name(kLocalMatrixAttribute));
            any_live = true;
        }
        const auto admission_derived_done = profile_admission
            ? AdmissionClock::now() : AdmissionClock::time_point{};
        if (any_live) {
            if (!has_source_attribute(now_live, "omni:fabric:localMatrix"))
                discovery_builder.derived_local(metadata, canonical_local);
            // Tombstone the mirrored columns this pull no longer carries,
            // AFTER the live UPSERTs above so a first-seen prim already
            // exists in the mirror. A prim with no live columns at all is
            // handled by the whole-prim disappearance pass below instead.
            // The reserved rows never enter `dead`: the attached engine
            // rejects their per-attribute delete, so they stay live for as
            // long as the prim does (and the mirror-side per-attribute form
            // would be rejected the same way).
            const auto prev = be->mirror_cols.find(path);
            if (prev != be->mirror_cols.end()) {
                std::vector<std::string> dead;
                for (const auto attr : prev->second) {
                    if (has_source_attribute(now_live, attr)) continue;
                    if (attr == "usd-prim-type" || attr == "usd-schemas") continue;
                    dead.emplace_back(attr);
                }
                if (!mirror_delete_columns(be, o, path, dead)) return reject_admission(g_be_err);
            }
            mirror_cols_now.emplace_hint(mirror_cols_now.end(), path, std::move(now_live));
            pulled_now.insert(pulled_now.end(), path);
            be->note(path);
        } else {
            discovery_builder.discard(path);
        }
        layout_builder.end(path);
        if (profile_admission) {
            const auto admission_done = AdmissionClock::now();
            admission_authority_ms += admission_ms(admission_authority_done - admission_started);
            admission_columns_ms += admission_ms(admission_columns_done - admission_authority_done);
            admission_derived_ms += admission_ms(admission_derived_done - admission_columns_done);
            admission_bookkeeping_ms += admission_ms(admission_done - admission_derived_done);
        }
        return true;
    };
    bool admission_ok = true;
    try {
        ovr::source::visitSnapshotRecords(source_context, [&](const std::string& path, const auto& columns) {
            if (admission_ok) admission_ok = admit_prim(path, columns);
        });
    } catch (const std::exception& error) { return fail(error.what()); }
    if (!admission_ok) return fail(g_be_err);
    if (profile_admission)
        std::fprintf(stderr,
            "OVR source-admission prims=%zu columns=%zu authority=%.3f columns-work=%.3f derived=%.3f bookkeeping=%.3f ms\n",
            admitted_prims, admission_columns, admission_authority_ms,
            admission_columns_ms, admission_derived_ms,
            admission_bookkeeping_ms);

    mark_mirror("source-admission");
    // Prims that vanished from the attached stage get tombstoned in the mirror.
    for (const std::string& gone : be->mirror_pulled) {
        if (pulled_now.count(gone)) continue;
        if (!mirror_delete_prim(be, o, gone)) return fail(g_be_err);
    }
    be->mirror_pulled = std::move(pulled_now);
    be->mirror_cols = std::move(mirror_cols_now);

    mark_mirror("deletions");
    // 4. Seal renderer-owned viewport lights. Authored scene transforms are
    // resolved in the source context; there is no second scene hierarchy.
    if (!seal_ordinal(be, o)) return fail("attached seal(local) failed");
    mark_mirror("seal-local");
    if (!seal_ordinal(be, o + 1)) return fail("attached seal(world) failed");

    const ovstage_ordinal_t render_ord = o + 1;

    // 5+6. Per due PRODUCT TICK: camera from the bound Camera prim's composed
    //      world transform (+ focalLength/apertures), render, publish vars.
    //      A failure on ANY product fails the whole step (fail-closed;
    //      matches the measured official whole-step failure shape).
    be->cur_ordinal = render_ord + 1;
    std::string rerr;
    mark_mirror("seal-world");
    mirror_profile.reset();
    wall.mark("mirror");
    // Full admission prepared query metadata while the source rows were hot.
    // Publication still happens only after every product rendered successfully.
    auto discovery = discovery_builder.finish();
    wall.mark("discovery");
    if (!render_sensor_plan(be, derived, render_plan, render_ord,
                            step_start, step_end, &next_sensor_history, &rerr,
                            &source_context))
        return fail(rerr);
    wall.mark("render");
    be->pending_sensor_history = std::move(next_sensor_history);
    be->sensor_history_pending = true;
    const bool committed_direct_candidate = direct_candidate.has_value();
    if (!compare_direct_transforms(be, end_ordinal, direct_candidate, direct_visibility_candidate))
        return fail("Direct transform comparison failed");
    be->direct_mirror_stale = false;
    std::move(layout_builder).publish(be);
    // Retain this step's committed snapshot for the fast-path classification
    // of the next step (only after complete success — any earlier return
    // leaves the cache invalidated and forces the next step onto this path).
    be->transform_updates.reset();
    be->prototype_worlds.invalidate();
    be->world_snapshot.destinations.invalidate();
    be->attached_meters_per_unit = pulled_meters_per_unit(source_context);
    be->attached_pull = std::move(scene);
    be->attached_pull_ordinal = end_ordinal;
    be->attached_render_ordinal = render_ord;
    // Bind and validate the committed graph's source now, against the
    // snapshot it was built from, rather than on the first changes after load:
    // the binding (~1.3 s on DSX) and the parent query that complete
    // validation builds on first use (~1.5 s) then belong to the load.
    // OVR_EAGER_DIRECT_BINDING=0 leaves both to the first validation.
    if (committed_direct_candidate && be->direct_transforms_valid && be->attached_pull) {
        const char* eager = std::getenv("OVR_EAGER_DIRECT_BINDING");
        if (!eager || std::strcmp(eager, "0") != 0) {
            try { validate_direct_source(be, end_ordinal, ovr::source::SceneReadContext(be->ext, end_ordinal, *be->attached_pull), false); }
            catch (const std::exception&) { be->direct_bindings = {}; }
        }
    }
    if (be->attached_snapshot_revision != step_snapshot_revision)
        (void)clear_pull_query(&be->attached_pull_query,
                               "structure change pull query release");
    be->attached_snapshot_revision = step_snapshot_revision;
    be->published_discovery.swap(discovery);
    be->attached_pull_valid = true;
    if (!reuse_census) be->attached_native_instances = std::move(fresh_native_instances);
    be->attached_native_instances_valid = true;
    if (notified_snapshot_due) {
        be->attached_snapshot_ordinal = 0;
        be->attached_snapshot_pending = false;
    }
#ifdef OVR_BUILD_NATIVE_FABRIC_READER
    if (native_captured) (void)be->fabric_changes->acknowledge(end_ordinal);
#endif


    return 0;
}

int be_attached_product_count(be_ctx* be, size_t* out_count) {
    if (!be || !out_count) return 1;
    *out_count = be->attached_products.size();
    return 0;
}

int be_attached_product_path(be_ctx* be, size_t product_index, const char** out_path) {
    if (!be || product_index >= be->attached_products.size()) return 1;
    if (out_path) *out_path = be->attached_products[product_index].path.c_str();
    return 0;
}

int be_materials_pending(be_ctx* be) {
    return be && ovr_materials_pending(be->renderer);
}

int be_attached_product_converged(be_ctx* be, size_t product_index, int* out_converged) {
    if (!be || !out_converged || product_index >= be->attached_products.size()) return -1;
    *out_converged = be->attached_products[product_index].converged;
    return 0;
}

int be_attached_product_frame_time(be_ctx* be, size_t product_index,
                                   double* out_start_time,
                                   double* out_end_time) {
    if (!be || product_index >= be->attached_products.size() ||
        !out_start_time || !out_end_time)
        return 1;
    *out_start_time = be->attached_products[product_index].frame_start_time;
    *out_end_time = be->attached_products[product_index].frame_end_time;
    return 0;
}

int be_attached_product_var_count(be_ctx* be, size_t product_index, size_t* out_count) {
    if (!be || product_index >= be->attached_products.size() || !out_count) return 1;
    *out_count = be->attached_products[product_index].vars.size();
    return 0;
}

int be_attached_product_var(be_ctx* be, size_t product_index, size_t var_index,
                            const char** out_name, const uint8_t** out_data,
                            size_t* out_nbytes, int* out_width, int* out_height) {
    if (!be || product_index >= be->attached_products.size()) return 1;
    const be_ctx::AttachedProduct& p = be->attached_products[product_index];
    if (var_index >= p.vars.size()) return 1;
    const be_ctx::AttachedVar& v = p.vars[var_index];
    if (out_name) *out_name = v.source_name.c_str();
    if (out_data) *out_data = v.data ? v.data->data() : nullptr;
    if (out_nbytes) *out_nbytes = v.data ? v.data->size() : 0;
    if (out_width) *out_width = v.w;
    if (out_height) *out_height = v.h;
    return 0;
}

int be_attached_product_var_format(be_ctx* be, size_t product_index,
                                   size_t var_index, int* out_format) {
    if (!be || product_index >= be->attached_products.size() || !out_format) return 1;
    const be_ctx::AttachedProduct& p = be->attached_products[product_index];
    if (var_index >= p.vars.size()) return 1;
    *out_format = p.vars[var_index].format;
    return 0;
}

int be_acquire_attached_product_var(
    be_ctx* be, size_t product_index, size_t var_index, void** out_owner,
    const char** out_render_var_path, const char** out_source_name,
    const char** out_source_type, const uint8_t** out_data, size_t* out_nbytes,
    int* out_width, int* out_height, int* out_format) {
    if (out_owner) *out_owner = nullptr;
    if (!be || product_index >= be->attached_products.size() || !out_owner)
        return 1;
    const be_ctx::AttachedProduct& product =
        be->attached_products[product_index];
    if (var_index >= product.vars.size()) return 1;
    const be_ctx::AttachedVar& var = product.vars[var_index];
    if (!var.data || !var.data->data()) return 1;

    using Snapshot = ovrtx_ovgl_detail::FrameStorage::Snapshot;
    auto* owner = new (std::nothrow) Snapshot(var.data);
    if (!owner) return 1;
    *out_owner = owner;
    if (out_render_var_path) *out_render_var_path = var.render_var_path.c_str();
    if (out_source_name) *out_source_name = var.source_name.c_str();
    if (out_source_type) *out_source_type = var.source_type.c_str();
    if (out_data) *out_data = (*owner)->data();
    if (out_nbytes) *out_nbytes = (*owner)->size();
    if (out_width) *out_width = var.w;
    if (out_height) *out_height = var.h;
    if (out_format) *out_format = var.format;
    return 0;
}

/* ═══════════════════════════════════════════════════════════════════════════
 * CONTRACT-BACKLOG round: query snapshot / path dictionary / selection / pick.
 * ═══════════════════════════════════════════════════════════════════════════ */

int be_stage_has_render_product(be_ctx* be, const char* path) {
    if (!be || !path) return 0;
    if (!refresh_bookkeeping_if_dirty(be)) return 0;
    return (be->has_attr(path, "camera") && be->has_attr(path, "resolution")) ? 1 : 0;
}

int be_step_products(be_ctx* be, const char* const* render_product_paths,
                     size_t num_products, double step_start, double step_end,
                     char* err, size_t errlen) {
    auto fail = [&](const std::string& m) -> int {
        set_be_err(m);
        if (err && errlen) std::snprintf(err, errlen, "%s", m.c_str());
        return 1;
    };
    if (!be) return 1;
    if (be->sensor_history_pending)
        return fail("previous sensor step was not finalized");
    if (be->ext) return fail("an ovstage is attached; use the attached step");
    if (!render_product_paths || num_products == 0)
        return fail("render product set is empty");
    for (size_t i = 0; i < num_products; ++i) {
        if (!render_product_paths[i] || !render_product_paths[i][0])
            return fail("render product path is empty");
    }
    path_dictionary_instance_t* dict = ovstage_get_path_dictionary(be->stage);
    if (!dict) return fail("no path dictionary");

    ovstage_ordinal_t o = be->cur_ordinal;
    if (o >= std::numeric_limits<ovstage_ordinal_t>::max() - 2)
        return fail("ordinal space exhausted");

    // Legacy two-ordinal cadence with a per-product render pass: seal the
    // accumulating frame, derive every product from the sealed state (fail
    // closed BEFORE the world-xform pass), compose, seal, render each.
    if (!seal_ordinal(be, o)) return fail("seal(local) failed");

    // Fast-path classification (same shape as the attached lane's D4
    // window classifier): while every committed change since the cached
    // derivation is a pure transform column, the product list + camera
    // scalars cannot have changed — reuse them and hint the renderer to
    // refresh transforms in place instead of paying the ordinal-moved full
    // scene rebuild. Anything else (new prims, deletes, value edits, a
    // refused window) re-derives from a fresh full pull, which stays the
    // correctness baseline.
    bool fast = false;
    // W3 retains the authoritative changed-path set for the partial refresh.
    PulledScene delta;
    uint64_t step_structure_gen = 0;
    const bool structure_probe_ok = current_structure_generation(
        be->stage, o, &be->local_structure_probe,
        &step_structure_gen);
    if (be->local_products_valid && structure_probe_ok &&
        step_structure_gen == be->local_structure_gen &&
        be->local_product_keys.size() == num_products) {
        bool same_products = true;
        for (size_t i = 0; i < num_products; ++i) {
            if (be->local_product_keys[i] != render_product_paths[i]) {
                same_products = false;
                break;
            }
        }
        if (same_products && o > be->local_products_ordinal) {
            if (pull_range(be->stage, be->local_products_ordinal + 1, o,
                           &delta, &be->local_attribute_universe,
                           /*discover_attributes=*/false,
                           &be->local_pull_query)) {
                fast = true;
                for (const auto& prim : delta) {
                    for (const auto& col : prim.second) {
                        if (!is_transform_column(col.first)) {
                            fast = false;
                            break;
                        }
                    }
                    if (!fast) break;
                }
            }
            // A refused or non-transform window falls back to the full pull;
            // the partial refresh must never see a half-classified delta.
            if (!fast) delta.clear();
        } else if (same_products && o == be->local_products_ordinal) {
            fast = true;
        }
    }

    PulledScene scene;
    if (!fast) {
        if (!pull_scene(be->stage, o, &scene, nullptr,
                        &be->local_attribute_universe))
            return fail(g_be_err);

        be->local_products_valid = false;
        be->local_products.clear();
        be->local_products.reserve(num_products);
        // Cache key = the FULL requested list (skipped or not), so the fast
        // path's key comparison against the next step's incoming list still
        // matches; consumers key off DerivedProduct::path, never the index.
        be->local_product_keys.assign(render_product_paths,
                                      render_product_paths + num_products);
        std::string first_derive_err;
        for (size_t i = 0; i < num_products; ++i) {
            std::string derr;
            DerivedProduct d;
            if (derive_render_product(scene, dict, render_product_paths[i],
                                      "renderer stage", &d, &derr)) {
                be->local_products.push_back(std::move(d));
            } else {
                // Same tolerant semantics as the attached lane: skip with a
                // once-per-path note; fail only when nothing resolves.
                if (first_derive_err.empty()) first_derive_err = derr;
                if (be->warned_skipped_products.insert(render_product_paths[i]).second)
                    /* logging: allow printf - Carb-free OpenGL provider diagnostics have no internal logging dependency. */
                    std::fprintf(stderr, "ovrtx_ovgl: skipping render product this step: %s\n",
                                 derr.c_str());
            }
        }
        if (be->local_products.empty()) {
            // The local seal already advanced the floor; keep the
            // accumulating invariant by moving past it.
            be->cur_ordinal = o + 1;
            return fail(first_derive_err);
        }
    }

    SensorRenderPlan render_plan;
    std::map<std::string, be_ctx::SensorHistory> next_sensor_history;
    std::string schedule_error;
    if (!plan_sensor_frames(be, be->local_products, step_start, step_end,
                            &render_plan, &next_sensor_history, &schedule_error))
        return fail(schedule_error);

    if (!compute_hierarchy(be, o, o + 1, "compute hierarchy")) {
        be->cur_ordinal = o + 1;
        return fail(g_be_err);
    }
    if (!seal_ordinal(be, o + 1)) {
        be->cur_ordinal = o + 1;
        return fail("seal(world) failed");
    }

    if (fast) {
        // Cheap-path hint, exactly as the attached kXformOnly lane: publish
        // the render ordinal into ovgl's cached scene via the transform/
        // light refresh. Failure is non-fatal — render_frame then rebuilds
        // from the sealed snapshot (the correctness baseline).
        // W3: over `delta` only — the classifier proved every column in it is a
        // transform column, so its key set IS this window's moved set, and on a
        // camera-only frame that is one prim instead of 3,471.
        refresh_transforms_for_delta(be->renderer, o + 1, delta);
    }

    be->cur_ordinal = o + 2;
    std::string rerr;
    if (!render_sensor_plan(be, be->local_products, render_plan, o + 1,
                            step_start, step_end, &next_sensor_history,
                            &rerr))
        return fail(rerr);
    be->pending_sensor_history = std::move(next_sensor_history);
    be->sensor_history_pending = true;
    // The cache is current through the WORLD seal: the hierarchy's o+1
    // worldMatrix recompose is this step's own transform-only output, so
    // the next step's window starts above it.
    be->local_products_ordinal = o + 1;
    uint64_t cached_structure_gen = 0;
    const bool cached_structure_probe_ok = current_structure_generation(
        be->stage, o + 1, &be->local_structure_probe,
        &cached_structure_gen);
    if (be->local_structure_gen != cached_structure_gen)
        (void)clear_pull_query(&be->local_pull_query,
                               "structure change local pull query release");
    be->local_structure_gen = cached_structure_gen;
    be->local_products_valid = cached_structure_probe_ok;

    return 0;
}

}  // extern "C"
