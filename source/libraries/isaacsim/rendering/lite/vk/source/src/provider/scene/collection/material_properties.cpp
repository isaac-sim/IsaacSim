// SPDX-License-Identifier: Apache-2.0
#include "context.h"
#include "materials/property_graph.h"
#include "mdl_presets.h"
#include <cmath>

namespace ovr::provider::collection {

bool read_forwarded_attribute(const ovr::source::SceneReadContext& read_context,
                              const std::string& prim, const std::string& attr,
                              std::vector<uint8_t>& b,
                              ovstage_attribute_semantic_t& semantic, DLDataType& type){
    b.clear();
    semantic = OVSTAGE_SEMANTIC_NONE;
    type = {};
    bool found = read_attr_host(read_context, prim, attr, b, &semantic, &type);
    if (!found)
        if (const auto *preset = mdl_preset_argument(prim, attr)) {
            // An MDL preset module's literal argument (mdl_presets.h). Textures resolve in
            // read_asset_resolved.
            if (preset->kind == MdlPresetArgument::Kind::Number ||
                preset->kind == MdlPresetArgument::Kind::Vector) {
                b.resize(preset->values.size() * sizeof(float));
                std::memcpy(b.data(), preset->values.data(), b.size());
                type = {kDLFloat, 32, uint16_t(preset->values.size())};
                semantic =
                    preset->values.size() > 1 ? OVSTAGE_SEMANTIC_COLOR : OVSTAGE_SEMANTIC_NONE;
                return true;
            }
            if (preset->kind == MdlPresetArgument::Kind::Bool) {
                b.assign(1, preset->values[0] != 0 ? 1 : 0);
                type = {kDLBool, 8, 1};
                return true;
            }
            return false;
        }
    // Preserve the one-read, allocation-free traversal path for ordinary
    // constants and directly authored assets. Only connections need a walk.
    if (!found || semantic != OVSTAGE_SEMANTIC_CONNECTION_PATH_ID) return found;
    bool first = true;
    ovr::materials::followMaterialProperty({prim, attr},
        [&](const ovr::materials::MaterialProperty& property) -> std::string {
            if (!first) {
                b.clear();
                semantic = OVSTAGE_SEMANTIC_NONE;
                type = {};
                found = read_attr_host(read_context, property.prim, property.name, b, &semantic, &type);
            }
            first = false;
            if (!found) return {};
            if (semantic != OVSTAGE_SEMANTIC_CONNECTION_PATH_ID) return {};
            if (b.size() != 2 * sizeof(uint64_t))
                throw std::runtime_error("Malformed material input connection");
            const auto target = native_instances_for(read_context).remap_target(property.prim,
                try_decode_id_row(read_context.sourceStage(), b));
            if (target.empty())
                throw std::runtime_error("Unresolvable material input connection");
            return target;
        });
    return found;
}

std::string read_asset_resolved(const ovr::source::SceneReadContext& read_context,
                                const std::string& prim, const std::string& attr){
    std::vector<uint8_t> b;
    ovstage_attribute_semantic_t semantic = OVSTAGE_SEMANTIC_NONE;
    DLDataType type{};
    if (!read_forwarded_attribute(read_context, prim, attr, b, semantic, type)) {
        const auto *preset = mdl_preset_argument(prim, attr);
        return preset && preset->kind == MdlPresetArgument::Kind::Texture ? preset->path : "";
    }
    return decode_asset_resolved(read_context.sourceStage(), b, semantic);
}

float read_scalar(const ovr::source::SceneReadContext& read_context,
                        const std::string& path, const std::string& attr,
                        float fallback){
    std::vector<uint8_t> bytes;
    ovstage_attribute_semantic_t semantic=OVSTAGE_SEMANTIC_NONE;
    DLDataType type{};
    if (!read_forwarded_attribute(read_context, path, attr, bytes, semantic, type) || bytes.empty())
        return fallback;
    if (semantic!=OVSTAGE_SEMANTIC_NONE || type.lanes!=1)
        return fallback;
    // Decode the actual scalar type and complete row; vectors, ID handles and
    // malformed widths are not numeric material inputs. memcpy avoids imposing
    // alignment on the owned byte buffer.
    if (type.code==kDLFloat && type.bits==32 && bytes.size()==sizeof(float)) {
        float value; std::memcpy(&value, bytes.data(), sizeof(value)); return value;
    }
    if (type.code==kDLFloat && type.bits==64 && bytes.size()==sizeof(double)) {
        double value; std::memcpy(&value, bytes.data(), sizeof(value)); return float(value);
    }
    if (type.code==kDLInt && type.bits==32 && bytes.size()==sizeof(int32_t)) {
        int32_t value; std::memcpy(&value, bytes.data(), sizeof(value)); return float(value);
    }
    return fallback;
}

std::string read_material_token(const ovr::source::SceneReadContext& context,
                                const std::string& prim, const std::string& attr) {
    std::vector<uint8_t> bytes;
    ovstage_attribute_semantic_t semantic = OVSTAGE_SEMANTIC_NONE;
    DLDataType type{};
    if (!read_forwarded_attribute(context, prim, attr, bytes, semantic, type)) return {};
    if (semantic == OVSTAGE_SEMANTIC_TOKEN_ID && type.code == kDLUInt &&
        type.bits == 64 && type.lanes == 1 && bytes.size() == sizeof(uint64_t)) {
        uint64_t id;
        std::memcpy(&id, bytes.data(), sizeof(id));
        return resolve_token_id(context.sourceStage(), id);
    }
    if ((semantic == OVSTAGE_SEMANTIC_NONE || semantic == OVSTAGE_SEMANTIC_STRING) &&
        type.code == kDLUInt && type.bits == 8 && type.lanes == 1 && !bytes.empty()) {
        std::string text(reinterpret_cast<const char*>(bytes.data()), bytes.size());
        if (text.back() == '\0') text.pop_back();
        if (text.find('\0') == std::string::npos) return text;
    }
    return {};
}


namespace {
template<size_t Components>
bool read_color(const ovr::source::SceneReadContext& context,
                const std::string& prim, const std::string& attr, float* out) {
    std::vector<uint8_t> bytes;
    ovstage_attribute_semantic_t semantic = OVSTAGE_SEMANTIC_NONE;
    DLDataType type{};
    if (!read_forwarded_attribute(context, prim, attr, bytes, semantic, type)) return false;
    // Numeric vector roles are compatible; dictionary handles are never colors.
    // Accept scalar-lane storage for legacy producers' flat numeric arrays too.
    if ((semantic != OVSTAGE_SEMANTIC_NONE && semantic != OVSTAGE_SEMANTIC_COLOR &&
         semantic != OVSTAGE_SEMANTIC_VECTOR) || type.code != kDLFloat ||
        (type.lanes != Components && type.lanes != 1) ||
        (type.bits != 32 && type.bits != 64) || bytes.size() != Components * (type.bits / 8))
        return false;
    std::array<float, Components> result;
    for (size_t i = 0; i < Components; ++i) {
        if (type.bits == 32) {
            std::memcpy(&result[i], bytes.data() + i * sizeof(float), sizeof(float));
        } else {
            double value;
            std::memcpy(&value, bytes.data() + i * sizeof(double), sizeof(double));
            if (!std::isfinite(value) || std::abs(value) > std::numeric_limits<float>::max())
                return false;
            result[i] = static_cast<float>(value);
        }
        if (!std::isfinite(result[i])) return false;
    }
    std::copy(result.begin(), result.end(), out);
    return true;
}
} // namespace

bool read_float2(const ovr::source::SceneReadContext& context,
                 const std::string& prim, const std::string& attr, float out[2]) {
    return read_color<2>(context, prim, attr, out);
}

bool read_color3(const ovr::source::SceneReadContext& context,
                 const std::string& prim, const std::string& attr, float out[3]) {
    return read_color<3>(context, prim, attr, out);
}

bool read_color4(const ovr::source::SceneReadContext& context,
                 const std::string& prim, const std::string& attr, float out[4]) {
    return read_color<4>(context, prim, attr, out);
}

bool read_bool_attr(const ovr::source::SceneReadContext& context,
                    const std::string& prim, const std::string& attr, bool fallback) {
    std::vector<uint8_t> bytes;
    ovstage_attribute_semantic_t semantic = OVSTAGE_SEMANTIC_NONE;
    DLDataType type{};
    if (!read_forwarded_attribute(context, prim, attr, bytes, semantic, type) ||
        semantic != OVSTAGE_SEMANTIC_NONE || type.lanes != 1) return fallback;
    const bool boolean = type.code == kDLBool && type.bits == 8;
    const bool integer = (type.code == kDLInt || type.code == kDLUInt) &&
        (type.bits == 8 || type.bits == 16 || type.bits == 32 || type.bits == 64);
    if ((!boolean && !integer) || bytes.size() != size_t(type.bits / 8)) return fallback;
    // Zero has all-zero storage for every supported integer width; inspecting
    // just the first byte misclassifies values such as int32(256).
    return std::any_of(bytes.begin(), bytes.end(), [](uint8_t byte) { return byte != 0; });
}

std::string texture_input_connection(const ovr::source::SceneReadContext& read_context,
                                     const std::string& shader, const std::string& input){
    auto* stage = read_context.sourceStage();
    std::vector<uint8_t> bytes;
    ovstage_attribute_semantic_t semantic = OVSTAGE_SEMANTIC_NONE;
    if (read_attr_host(read_context, shader, input, bytes, &semantic) &&
        semantic == OVSTAGE_SEMANTIC_CONNECTION_PATH_ID &&
        bytes.size() == 2 * sizeof(uint64_t)) {
        const std::string target = try_decode_id_row(stage, bytes);
        if (!target.empty() && target[0] == '/')
            return native_instances_for(read_context).remap_target(shader, target);
    }
    return read_str_attr(read_context, shader, input + ".connect");
}

std::string resolve_material_connection(const ovr::source::SceneReadContext& context,
                                        const std::string& target){
    const auto source = ovr::materials::followMaterialProperty(
        ovr::materials::parseMaterialConnection(target),
        [&](const ovr::materials::MaterialProperty& property) {
            return texture_input_connection(context, property.prim, property.name);
        });
    return source.prim + "." + source.name;
}


} // namespace ovr::provider::collection
