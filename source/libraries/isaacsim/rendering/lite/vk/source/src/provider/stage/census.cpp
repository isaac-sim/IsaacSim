// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "scene_sync.h"
#include "provider/source/snapshot_records.h"

namespace ovr::provider::stage {

namespace {
std::string_view population_untyped_type() {
    // Public 0.3 population omits the type column for typeless containers.
    return {};
}
}

bool is_simulation_only_column(const std::string& attr) {
    return attr.rfind("physics:", 0) == 0 ||
           attr.rfind("physx", 0) == 0 ||
           attr.rfind("drive:", 0) == 0 ||
           attr.rfind("state:", 0) == 0 ||
           attr.rfind("omni:physics:", 0) == 0 ||
           attr.rfind("omni:simulation:", 0) == 0;
}

bool is_point_instance_pose_column(const PulledColumns& columns,
        path_dictionary_instance_t* dictionary, const std::string& attribute) {
    return is_point_instance_pose_column(ovr::source::SnapshotRecordColumns(columns), dictionary, attribute);
}

bool is_point_instance_pose_column(const ovr::source::SnapshotRecordColumns& columns,
        path_dictionary_instance_t* dictionary, const std::string& attribute) {
    if (attribute != "positions" && attribute != "orientations" &&
        attribute != "orientationsf" && attribute != "scales") return false;
    const auto type = columns.find("usd-prim-type");
    if (!dictionary || !type || type->deleted || type->is_array ||
        type->dtype.code != kDLUInt || type->dtype.bits != 64 ||
        type->dtype.lanes != 1 || ovr::source::columnBytes(*type).size() != sizeof(uint64_t)) return false;
    std::string name;
    return dict_token_string(dictionary, load_u64_at(ovr::source::columnBytes(*type).data()), &name) &&
        name == "PointInstancer";
}

bool is_parameter_metadata_refreshable_column(
        const ovr::source::SnapshotRecordColumns& columns,
        path_dictionary_instance_t* dictionary,
        const std::string& attribute) {
    const bool camera_parameter =
        attribute == "focalLength" || attribute == "horizontalAperture" ||
        attribute == "verticalAperture" ||
        attribute == "horizontalApertureOffset" || attribute == "verticalApertureOffset" ||
        attribute == "clippingRange" ||
        attribute == "exposure" || attribute == "exposure:iso" ||
        attribute == "exposure:fStop" || attribute == "exposure:time" ||
        attribute == "exposure:responsivity" ||
        attribute == "projection";
    const bool camera_ui_metadata = attribute == "omni:kit:centerOfInterest" ||
        attribute == "omni:rtx:autoExposure:enabled";
    const bool product_ui_metadata = attribute == "omni:rtx:rt:ecoMode:enabled";
    const bool stage_info_metadata = attribute == "lastGlobalTime";
    // These authored/populated bounds are not ovgl scene inputs. Mesh bounds
    // come from points plus world matrices; refresh recomputes world AABBs.
    // The six concrete light kinds below use emitter/environment inputs or
    // the unsupported-light visibility census; none consumes authored bounds.
    // Keep their exact types: this does not exempt arbitrary light schemas.
    const bool bounds_metadata = attribute == "extent" || attribute == "_worldExtent";
    const bool product_parameter =
        attribute == "camera" || attribute == "resolution" ||
        attribute == "orderedVars" || attribute == "dataWindowNDC";
    if ((!camera_parameter && !camera_ui_metadata && !product_parameter &&
         !product_ui_metadata && !stage_info_metadata && !bounds_metadata) || !dictionary)
        return false;
    const auto type = columns.find("usd-prim-type");
    if (!type) {
        // Hierarchy-derived bounds can live on existing ancestor rows without
        // a type column, including Warehouse lamp Light_Root containers. This
        // is the complete retained snapshot, not a sparse change group. Only
        // their observed fixed bound format is admitted; neither field is a
        // scene input. Type removal/new prims and other changes keep the
        // delta caller's independent conservative guards.
        const auto bound = columns.find(attribute.c_str());
        return bounds_metadata && bound.has_value() &&
               !bound->deleted && !bound->is_array &&
               bound->dtype.code == kDLFloat && bound->dtype.bits == 64 &&
               bound->dtype.lanes == 6 && bound->semantic == OVSTAGE_SEMANTIC_NONE &&
               ovr::source::columnBytes(*bound).size() == 6 * sizeof(double);
    }
    if (type->deleted ||
        type->is_array ||
        type->dtype.code != kDLUInt || type->dtype.bits != 64 ||
        type->dtype.lanes != 1 ||
        ovr::source::columnBytes(*type).size() != sizeof(uint64_t))
        return false;
    std::string prim_type;
    if (!dict_token_string(dictionary,
            load_u64_at(ovr::source::columnBytes(*type).data()), &prim_type))
        return false;
    // Population's reserved type preserves originally typeless containers;
    // it is not a generic unknown-type or Xform alias. Their two bound columns
    // have no scene consumer. Descendant transforms, visibility, purpose and
    // material inheritance retain their existing independent dirty routes.
    const bool population_untyped = prim_type == population_untyped_type();
    return ((camera_parameter || camera_ui_metadata) && prim_type == "Camera") ||
           ((product_parameter || product_ui_metadata) && prim_type == "RenderProduct") ||
           (stage_info_metadata && prim_type == "FabricStageInfo") ||
           (bounds_metadata && (population_untyped || prim_type == "Mesh" || prim_type == "Xform" ||
                // These procedural meshes derive geometry/bounds from their
                // dimensions and transformed vertices, never population bounds.
                prim_type == "Cube" || prim_type == "Sphere" || prim_type == "Cylinder" ||
                prim_type == "Cone" || prim_type == "Capsule" || prim_type == "Plane" ||
                prim_type == "DistantLight" || prim_type == "RectLight" ||
                prim_type == "SphereLight" || prim_type == "DomeLight" ||
                prim_type == "DiskLight" || prim_type == "CylinderLight"));
}

bool is_parameter_metadata_refreshable_column(const PulledColumns& columns,
        path_dictionary_instance_t* dictionary, const std::string& attribute) {
    return is_parameter_metadata_refreshable_column(ovr::source::SnapshotRecordColumns(columns), dictionary, attribute);
}


bool isolated_render_configuration_schemas(
        const ovr::source::ColumnValueView& column, const std::string& type,
        path_dictionary_instance_t* dictionary) {
    if (ovr::source::columnBytes(column).empty()) return true;
    if (!column.is_array || column.dtype.code != kDLUInt || column.dtype.bits != 64 ||
        column.dtype.lanes != 1 || ovr::source::columnBytes(column).size() % sizeof(uint64_t) != 0 ||
        (column.semantic != OVSTAGE_SEMANTIC_NONE && column.semantic != OVSTAGE_SEMANTIC_TOKEN_ID))
        return false;
    static const std::set<std::string> product = {
        "OmniRtxXrAPI_1",
        "OmniRtxSettingsRtAdvancedAPI_1",
        "OmniRtxSettingsRtAPI_1",
        "OmniRtxSettingsCommonAPI_1",
        "OmniRtxSettingsPtAdvancedAPI_1",
        "OmniRtxSettingsPtAPI_1",
        "OmniRtxSettingsParticleFieldAPI_1",
        "OmniRtxSettingsMinimalAPI_1",
        "OmniRtxSettingsCommonAdvancedAPI_1",
        "OmniRtxPostTvNoiseAPI_1",
        "OmniRtxPostTonemapIrayReinhardAPI_1",
        "OmniRtxPostTonemapAPI_1",
        "OmniRtxPostMotionBlurAPI_1",
        "OmniRtxPostMatteObjectAPI_1",
        "OmniRtxPostDofAPI_1",
        "OmniRtxPostDebugSettingsAPI_1",
        "OmniRtxPostCompositingAPI_1",
        "OmniRtxPostColorGradingAPI_1",
        "OmniRtxPostChromaticAberrationAPI_1",
        "OmniRtxPostBloomPhysicalAPI_1",
        "OmniRtxDebugSettingsAPI_1",
    };
    static const std::set<std::string> settings = {
        "OmniRtxSettingsGlobalRtAdvancedAPI_1",
        "OmniRtxSettingsGlobalPtAdvancedAPI_1",
        "OmniRtxSettingsGlobalCommonAPI_1",
    };
    const auto* allowed = type == "RenderProduct" ? &product :
                          type == "RenderSettings" ? &settings : nullptr;
    if (!allowed || ovr::source::columnBytes(column).size() / sizeof(uint64_t) > allowed->size()) return false;
    for (size_t offset = 0; offset < ovr::source::columnBytes(column).size(); offset += sizeof(uint64_t)) {
        std::string schema;
        if (!dict_token_string(dictionary, load_u64_at(ovr::source::columnBytes(column).data() + offset), &schema) ||
            !allowed->count(schema)) return false;
    }
    return true;
}

std::set<std::string> new_render_configuration_rows(
        const ovr::source::SceneReadContext& source, const std::set<std::string>& mirrored,
        path_dictionary_instance_t* dictionary, const ovr::source::NativeInstances& instances,
        bool census_unchanged) {
    std::string saved_error = g_be_err;
    struct Restore { std::string& error; ~Restore() { g_be_err.swap(error); } } restore{saved_error};
    if (!dictionary || !census_unchanged || !source.hasCompleteSnapshot() ||
        ovstage_get_path_dictionary(source.sourceStage()) != dictionary) return {};
    ovr::source::SnapshotRecordReader records(source);
    auto contains = [](const std::string& root, const std::string& path) {
        return path == root || (path.size() > root.size() &&
            path.compare(0, root.size(), root) == 0 && path[root.size()] == '/');
    };
    auto type_of = [&](const ovr::source::SnapshotRecordColumns& cols) -> std::optional<std::string> {
        std::string type;
        const auto it=cols.find("usd-prim-type");
        if(!it) return type;
        const auto& c=*it;
        if(c.deleted || c.is_array || c.dtype.code!=kDLUInt || c.dtype.bits!=64 ||
           c.dtype.lanes!=1 || ovr::source::columnBytes(c).size()!=8) return std::nullopt;
        if(!dict_token_string(dictionary,load_u64_at(ovr::source::columnBytes(c).data()),&type)) return std::nullopt;
        return type;
    };
    const auto untyped_name=population_untyped_type();
    auto kind_ok = [&](const std::string& type) {
        return type=="RenderSettings" || type=="RenderProduct" || type=="RenderVar" ||
               type=="Camera" || type=="Scope" || type==untyped_name;
    };
    std::set<std::string> added;
    std::map<std::string,std::string> types;
    if (!records.visitAllWhile([&](const std::string& path, const ovr::source::SnapshotRecordColumns& columns) {
        if (mirrored.count(path)) return true;
        const auto decoded=type_of(columns);
        if(!decoded) return false;
        const auto& type=*decoded;
        if(!kind_ok(type) || path=="/" || added.size()>=16 ||
           instances.intersects_namespace(path)) return false;
        added.insert(path); types.emplace(path,type);
        for(const auto& item:columns) {
            const auto& name=item.first;const auto& c=item.second;
            if(c.deleted) return false;
            if(name=="usd-prim-type") continue;
            if(name=="usd-schemas") {
                if(!isolated_render_configuration_schemas(c,type,dictionary)) return false;
                continue;
            }
            if(name=="visibility" || name=="purpose" || name=="_worldVisibility" ||
               name=="extent" || name=="_worldExtent" || name=="omni:rtx:skip" ||
               name=="usd-stage-up-axis") continue;
            if(is_transform_column(name)) {
                // Population supplies matrices on otherwise typeless/Scope
                // containers too. The whole-branch descendant, reference and
                // native-census guards below must still pass; existing resident
                // geometry can never acquire a new transform ancestor here.
                if((type!="Camera" && type!="Scope" && type!=untyped_name) ||
                   c.is_array || c.semantic!=OVSTAGE_SEMANTIC_MATRIX ||
                   c.dtype.code!=kDLFloat || c.dtype.bits!=64 || c.dtype.lanes!=16 || ovr::source::columnBytes(c).size()!=128) return false;
                for(size_t i=0;i<16;++i) { double v;std::memcpy(&v,ovr::source::columnBytes(c).data()+8*i,8);if(!std::isfinite(v))return false; }
                continue;
            }
            if(name=="omni:resetXformStack" || name=="omni:fabric:resetXformStack") {
                if(type!="Camera" || !can_refresh_reset_xform_stack(columns,name,false)) return false;
                continue;
            }
            if(type=="Camera" && is_parameter_metadata_refreshable_column(columns,dictionary,name)) continue;
            if(type=="RenderVar" && (name=="sourceName" || name=="sourceType" || name=="dataType")) continue;
            const bool settings=type=="RenderSettings" || type=="RenderProduct";
            if(settings && (name=="camera" || name=="resolution" || name=="dataWindowNDC" ||
                name=="aspectRatioConformPolicy" || name=="pixelAspectRatio" ||
                name=="disableDepthOfField" || name=="disableMotionBlur" ||
                name=="includedPurposes" || name=="instantaneousShutter" ||
                name=="materialBindingPurposes" || name=="renderingColorSpace")) continue;
            if(type=="RenderSettings" && name=="products") continue;
            if(type=="RenderProduct" && (name=="orderedVars" || name=="productName" || name=="productType")) continue;
            // The selected GL device comes from the backend context, never this
            // authored product field. Admit only the one-element UInt32 array
            // transport observed here; every byte is still mirrored verbatim.
            if(type=="RenderProduct" && name=="deviceIds" && c.is_array &&
               c.semantic==OVSTAGE_SEMANTIC_NONE && c.dtype.code==kDLUInt &&
               c.dtype.bits==32 && c.dtype.lanes==1 && ovr::source::columnBytes(c).size()==4) continue;
            // No schema-setting reader exists in ovgl; isolate this namespace
            // to configuration types, never arbitrary prims or inputs: fields.
            if(settings && name.rfind("omni:rtx:",0)==0) continue;
            return false;
        }
        return true;
    })) return {};
    if(added.empty()) return {};
    if (!records.visitAllWhile([&](const std::string& path, const ovr::source::SnapshotRecordColumns& columns) {
        for(const auto& root:added) {
            if(contains(root,path) && !added.count(path)) return false;
            if(path!=root && contains(path,root) && !added.count(path)) {
                const auto type=type_of(columns);
                if(!type || (path!="/" && *type!="Xform" && !kind_ok(*type))) return false;
            }
        }
        return true;
    })) return {};
    // Material/texture/skel targets can point outside namespace ancestry.
    // Check all public path-bearing columns, including legacy reference names.
    std::map<uint64_t,std::string> resolved;
    if (!records.visitAllWhile([&](const std::string& path, const ovr::source::SnapshotRecordColumns& columns) {
        if (added.count(path)) return true;
        for(const auto& item:columns) {
            const auto& name=item.first;const auto& c=item.second;
            const bool relationship=c.semantic==OVSTAGE_SEMANTIC_RELATIONSHIP_PATH_ID;
            const bool connection=c.semantic==OVSTAGE_SEMANTIC_CONNECTION_PATH_ID;
            const bool reference_name=name=="material:binding" || name.rfind("outputs:",0)==0 ||
                (name.size()>=8 && name.compare(name.size()-8,8,".connect")==0) ||
                name=="skel:skeleton" || name=="skel:animationSource";
            if(c.deleted || (!relationship && !connection && !reference_name) || ovr::source::columnBytes(c).empty()) continue;
            const size_t stride=connection?16:8;
            // Unproven legacy/foreign encoding stays conservative, even if
            // its current bytes happen not to name a newly added target.
            if((!relationship && !connection) || c.dtype.code!=kDLUInt || c.dtype.bits!=64 ||
               c.dtype.lanes!=(connection?2:1) || ovr::source::columnBytes(c).size()%stride) return false;
            for(size_t offset=0;offset<ovr::source::columnBytes(c).size();offset+=stride) {
                const auto id=load_u64_at(ovr::source::columnBytes(c).data()+offset);
                auto target=resolved.find(id);
                if(target==resolved.end()) {
                    std::string path;if(!dict_path_string(dictionary,id,&path))return false;
                    target=resolved.emplace(id,std::move(path)).first;
                }
                for(const auto& root:added) if(contains(root,target->second)) {
                    const auto source_type=type_of(columns);
                    const auto target_type=types.find(target->second);
                    const bool product_route=relationship && target_type!=types.end() &&
                       ((source_type=="RenderProduct" && name=="camera" && target_type->second=="Camera") ||
                        (source_type=="RenderProduct" && name=="orderedVars" && target_type->second=="RenderVar") ||
                        (source_type=="RenderSettings" && name=="products" && target_type->second=="RenderProduct"));
                    if(!product_route) return false;
                }
            }
        }
        return true;
    })) return {};
    return added;
}

bool refresh_bookkeeping_if_dirty(be_ctx* be) {
    if (!be || !be->stage_dirty) return true;
    ovstage_ordinal_t o = be->cur_ordinal;
    if (o == std::numeric_limits<ovstage_ordinal_t>::max()) {
        set_be_err("refresh: ordinal space exhausted");
        return false;
    }
    if (!seal_ordinal(be, o)) return false;
    be->cur_ordinal = o + 1;
    PulledScene scene;
    if (!pull_scene(be->stage, o, &scene, nullptr, nullptr, false, nullptr, nullptr,
                    true, nullptr, true, false, nullptr, {},
                    ovr::source::ReadPayload::Membership)) return false;
    be->prims.clear();
    be->attrs.clear();
    be->local_write_ordinals.clear();
    for (const auto& prim : scene) {
        for (const auto& col : prim.second) {
            if (!col.second.deleted) be->note(prim.first, col.first);
        }
    }
    be->stage_dirty = false;
    return true;
}

std::string pop_error_detail() {
    ovx_string_t e = ovstage_population_get_last_error();
    if (!e.ptr || !e.length) return std::string();
    return ": " + std::string(e.ptr, e.length);
}

bool pop_complete(be_ctx* be, ovstage_population_enqueue_result_t enqueue,
                  const std::string& operation, std::string* err_out) {
    // Even a failed population operation may have changed a prefix. Repair
    // native ownership before the next seal; do not edit its USD source.
    be->viewport_lights_dirty = true;
    be->viewport_lights_clear_existing = true;
    if (enqueue.status != OVSTAGE_OK ||
        enqueue.op_index == OVSTAGE_POPULATION_INVALID_OP_ID) {
        *err_out = operation + " enqueue failed" + pop_error_detail();
        return false;
    }
    ovstage_population_op_wait_result_t wr{};
    const ovstage_api_status_t ws = ovstage_population_wait_op(
        be->stage, enqueue.op_index, OVSTAGE_TIMEOUT_INFINITE, &wr);
    if (ws != OVSTAGE_OK || wr.error_op_id_count != 0) {
        *err_out = operation + " failed" + pop_error_detail();
        return false;
    }
    return true;
}

bool mirror_write_column(be_ctx* be, ovstage_ordinal_t ord, const std::string& path,
                         const std::string& attr, const void* data, size_t nbytes,
                         DLDataType dtype, ovstage_attribute_semantic_t sem, bool is_array) {
    path_dictionary_instance_t* dict = ovstage_get_path_dictionary(be->stage);
    if (!dict) { set_be_err("mirror: no path dictionary"); return false; }

    ovx_string_t ps = to_ovx(path);
    ovx_primpath_list_t plist = OVX_INVALID_PRIMPATH_LIST;
    if (path_dictionary_create_path_list_from_strings(dict, &ps, 1, &plist).status
            != OVX_API_SUCCESS || plist == OVX_INVALID_PRIMPATH_LIST) {
        set_be_err("mirror: create_path_list(" + path + ")");
        return false;
    }
    ovstage_query_handle_t qh = OVSTAGE_INVALID_QUERY_HANDLE;
    ovstage_api_status_t qe = ovstage_query_from_path_list(be->stage, plist, &qh);
    path_dictionary_release_path_list_reference(dict, plist);
    if (qe != OVSTAGE_OK || qh == OVSTAGE_INVALID_QUERY_HANDLE) {
        set_be_err("mirror: query(" + path + ")");
        return false;
    }

    const size_t eb = dl_elem_bytes(dtype);
    if (eb == 0 || nbytes % eb != 0) {
        (void)ovr::source::release_query(be->stage, qh);
        set_be_err("mirror: payload for " + attr + " does not divide by its element size");
        return false;
    }
    const int64_t rows = static_cast<int64_t>(nbytes / eb);

    DLTensor t{};
    t.data = const_cast<void*>(data);
    t.device.device_type = kDLCPU;
    t.device.device_id = 0;
    t.dtype = dtype;
    int64_t shape[2];
    if (is_array) {
        t.ndim = 2;             // one ragged row for this single prim
        shape[0] = 1;
        shape[1] = rows;
    } else {
        t.ndim = 1;             // one fixed row of `rows` elements
        shape[0] = rows;
    }
    t.shape = shape;
    t.strides = nullptr;
    t.byte_offset = 0;

    ovstage_write_data_t wd{};
    wd.tensors = &t;
    wd.managed_tensors = nullptr;
    wd.tensor_count = 1;
    wd.count = 0;
    wd.index_map = nullptr;
    wd.mask = nullptr;
    wd.cuda_sync = ovstage_cuda_sync_t{};
    wd.semantic = sem;
    wd.is_array = is_array;

    const auto sot = ovr::source::stringName(attr);

    // Both calls are asynchronous.  The next operation in every mirror path
    // advances the stage write floor, so merely checking the enqueue status
    // races that floor against the copy and can silently discard a live edit
    // (viewport camera motion made this deterministic on the small fast path).
    // Complete the write before releasing its query and before the caller is
    // allowed to seal the ordinal.
    const bool bool8 = !is_array && sem == OVSTAGE_SEMANTIC_NONE &&
        dtype.bits == 8 && dtype.lanes == 1 && (dtype.code == kDLBool || dtype.code == kDLUInt);
    const bool write_ok = bool8
        ? complete_bool8_reconciling_write(be, qh, sot, ord, wd,
            "mirror write " + path + "." + attr, static_cast<const uint8_t*>(data), nbytes)
        : complete_enqueue(be, ovstage_write_attribute(
            be->stage, qh, sot, ord, wd, OVSTAGE_PRIM_MODE_UPSERT),
            "mirror write " + path + "." + attr);
    const bool release_ok = complete_enqueue(
        be, ovstage_release_query(be->stage, qh),
        "mirror query release " + path + "." + attr);
    return write_ok && release_ok;
}

} // namespace ovr::provider::stage
