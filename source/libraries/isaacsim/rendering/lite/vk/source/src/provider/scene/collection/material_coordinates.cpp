// SPDX-License-Identifier: Apache-2.0
#include "context.h"
#include "material_coordinates.h"
#include "materials/property_graph.h"
#include <cmath>
#include <numbers>

namespace ovr::provider::collection {

void merge_uv_primvar(std::string& selected, const std::string& required,
                      const std::string& owner) {
    if (required.empty()) return;
    if (!selected.empty() && selected != required)
        throw std::runtime_error("Multiple UV sets require separate coordinate streams: " +
                                 owner + " uses " + selected + " and " + required);
    selected = required;
}

namespace {
constexpr TextureAffine identity{{{1,0,0},{0,1,0}}};
void coordinate_float2(const ovr::source::SceneReadContext& context,
                      const std::string& prim, const char* input, float* value) {
    if(read_float2(context,prim,input,value)) return;
    std::vector<uint8_t> bytes;
    ovstage_attribute_semantic_t semantic{};
    DLDataType type{};
    if(read_forwarded_attribute(context,prim,input,bytes,semantic,type))
        throw std::runtime_error("Malformed texture coordinate input: "+prim+"."+input);
}

TextureAffine compose(const TextureAffine& outer, const TextureAffine& inner) {
    TextureAffine result{};
    for(size_t i=0;i<2;++i) for(size_t j=0;j<3;++j) {
        result[i][j]=outer[i][0]*inner[0][j]+outer[i][1]*inner[1][j];
        if(j==2) result[i][j]+=outer[i][2];
        if(!std::isfinite(result[i][j]))
            throw std::runtime_error("Nonfinite texture coordinate transform");
    }
    return result;
}
void resolve_coordinates(const ovr::source::SceneReadContext& context,
                         TextureCoordinates& result) {
    auto target=texture_input_connection(context,result.image,"inputs:st");
    float constant[2];
    if(target.empty()) {
        if(read_float2(context,result.image,"inputs:st",constant))
            result.affine=TextureAffine{{{0,0,constant[0]},{0,0,constant[1]}}};
        return;
    }
    auto transform=identity;
    bool transformed=false;
    std::unordered_set<std::string> visited;
    while(!target.empty()) {
        target=resolve_material_connection(context,target);
        if(visited.size()>=64 || !visited.insert(target).second)
            throw std::runtime_error("Cyclic or excessive texture coordinate graph: "+target);
        const auto source=ovr::materials::parseMaterialConnection(target);
        const auto id=read_str_attr(context,source.prim,"info:id");
        if(id=="UsdPrimvarReader_float2" && source.name=="outputs:result") {
            result.primvar=read_material_token(context,source.prim,"inputs:varname");
            if(result.primvar.empty())
                throw std::runtime_error("Texture primvar reader has no readable varname: "+source.prim);
            if(result.primvar.rfind("primvars:",0)!=0) result.primvar="primvars:"+result.primvar;
            if(transformed) result.affine=transform;
            return;
        }
        if(id!="UsdTransform2d" || source.name!="outputs:result") {
            if(source.name.rfind("inputs:",0)==0 &&
               read_float2(context,source.prim,source.name,constant)) {
                result.affine=compose(transform,{{{0,0,constant[0]},{0,0,constant[1]}}});
                return;
            }
            throw std::runtime_error("Unsupported texture coordinate source: "+target);
        }
        float scale[2]{1,1},translation[2]{0,0};
        coordinate_float2(context,source.prim,"inputs:scale",scale);
        coordinate_float2(context,source.prim,"inputs:translation",translation);
        const float angle=read_scalar(context,source.prim,"inputs:rotation",0)*
                          (std::numbers::pi_v<float>/180.f);
        const float c=std::cos(angle),s=std::sin(angle);
        transform=compose(transform,{{{c*scale[0],-s*scale[1],translation[0]},
                                      {s*scale[0],c*scale[1],translation[1]}}});
        transformed=true;
        target=texture_input_connection(context,source.prim,"inputs:in");
        if(target.empty()) {
            // UsdTransform2d's unconnected input defaults to (0,0).
            constant[0]=constant[1]=0;
            read_float2(context,source.prim,"inputs:in",constant);
            result.affine=compose(transform,{{{0,0,constant[0]},{0,0,constant[1]}}});
            return;
        }
    }
}
} // namespace

std::set<std::string> mesh_uv_attributes(const ovr::source::SceneReadContext& context,
                                       const std::vector<std::string>& shaders, bool minimal) {
    std::string selected;
    for (const auto& shader : shaders)
        merge_uv_primvar(selected, material_coordinates(context, shader, minimal).primvar,
                        "mesh acquisition");
    return mesh_uv_attributes(selected);
}

std::set<std::string> mesh_uv_attributes(const std::string& selected) {
    std::set<std::string> attributes;
    const auto add = [&](const std::string& name) {
        attributes.insert(name);
        attributes.insert(name + ":indices");
    };
    if (selected.rfind(mdlUvSetPrefix, 0) == 0) {
        const auto set = selected.substr(std::char_traits<char>::length(mdlUvSetPrefix));
        add("primvars:st" + set);
        add("primvars:st_" + set);
        for (const char* name : defaultMeshUvNames) add(name);
    } else if (!selected.empty()) add(selected);
    else for (const char* name : defaultMeshUvNames) add(name);
    return attributes;
}

bool MaterialCoordinates::transformed() const {
    return std::any_of(textures.begin(),textures.end(),[](const auto& t){return bool(t.affine);});
}
MaterialCoordinates material_coordinates(const ovr::source::SceneReadContext& context,
                                         const std::string& shader, bool minimal) {
    MaterialCoordinates result;
    if(shader.empty()) return result;
    if(!read_asset_resolved(context,shader,"info:mdl:sourceAsset").empty()) {
        // An MDL texture space N > 0 (OmniPBR uv_space_index) is USD's
        // primvars:stN, as in RTX. The UV bake samples set zero, so the mesh
        // streams set N there and the material compiles with index 0
        // (read_mdl_material). Meshes without that primvar keep their default.
        const float space=read_scalar(context,shader,"inputs:uv_space_index",0.f);
        if(space>=1 && space<=7 && space==std::floor(space))
            result.primvar=mdlUvSetPrefix+std::to_string(int(space));
        return result;
    }
    for(const auto& slot:kTextureSlots) {
        if(minimal && !minimal_texture_slot(slot.slot)) continue;
        auto target=texture_input_connection(context,shader,slot.input);
        if(target.empty()) continue;
        target=resolve_material_connection(context,target);
        auto& texture=result.textures[slot.slot];
        texture.image=texture_image_source_path(context,target,slot.slot);
        if(texture.image.empty()) continue;
        texture.output=ovr::materials::parseMaterialConnection(target).name;
        resolve_coordinates(context,texture);
        merge_uv_primvar(result.primvar,texture.primvar,shader);
    }
    return result;
}
std::string material_uv_primvar(const ovr::source::SceneReadContext& context,
                                const std::string& shader, bool minimal) {
    auto result=material_coordinates(context,shader,minimal);
    if(result.transformed())
        throw std::runtime_error("Texture coordinate transforms require material record publication: "+shader);
    return result.primvar;
}

} // namespace ovr::provider::collection
