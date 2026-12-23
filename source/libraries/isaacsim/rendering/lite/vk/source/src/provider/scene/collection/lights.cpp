#include "context.h"
#include "provider/lighting/photometry.h"
#include "provider/lighting/environment.h"
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <unordered_map>

namespace ovr::provider::collection {

bool read_scene_dome(const ovr::source::SceneReadContext& read_context, Scene* out){
    std::string& failure=g_err; // never touch g_err in a handler (see api/error.h)
    std::vector<std::pair<std::string,std::string>> paths;
    std::unordered_set<std::string> seen;
    if (!collect_schema(read_context, "DomeLight", paths, seen)) return false;
    std::sort(paths.begin(), paths.end());
    std::vector<ovr::lighting::Dome> domes;
    g_dome_paths.clear();
    for (const auto& [path, schema] : paths) {
        g_dome_paths.push_back(path);
        ovr::lighting::Dome dome;
        dome.path=path;
        if (included_visibility(read_context, path)) {
            const auto format=read_str_attr(read_context, path, "inputs:texture:format");
            if (!format.empty() && format!="automatic" && format!="latlong") {
                g_err="Unsupported dome texture format at "+path+": "+format; return false;
            }
            dome.explicitLatlong=format=="latlong";
            dome.diffuse=read_scalar(read_context,path,"inputs:diffuse",1.f);
            dome.specular=read_scalar(read_context,path,"inputs:specular",1.f);
            dome.texture=read_asset_resolved(read_context,path,"inputs:texture:file");
            read_color3(read_context,path,"inputs:color",dome.tint.data());
            if (read_bool_attr(read_context, path, "inputs:enableColorTemperature", false)) {
                const auto temperature=ovr::lighting::blackbody(read_scalar(read_context,path,"inputs:colorTemperature",6500.f));
                for(int c=0;c<3;++c)dome.tint[c]*=temperature[c];
            }
            const float intensity=read_scalar(read_context,path,"inputs:intensity",1.f);
            const float exposure=read_scalar(read_context,path,"inputs:exposure",0.f);
            for(float& c:dome.tint) c*=intensity*std::exp2(exposure);
            double matrix[16];read_inherited_world_matrix(read_context,path,matrix);
            try { ovr::lighting::transformDome(dome, matrix); }
            catch (const std::exception& error) { failure=error.what();return false; }
        } else { dome.tint={0,0,0}; dome.enabled=false; }
        domes.push_back(std::move(dome));
    }
    g_domes=std::move(domes);
    // Environment metadata belongs to the maintained sidecar, not borrowed Scene ABI.
    out->has_dome = 0;
    out->dome_hdr_path[0] = '\0';
    out->dome_intensity = 0.0f;
    out->dome_color[0] = out->dome_color[1] = out->dome_color[2] = 0.0f;
    out->dome_rotation_y = 0.0f;
    return true;
}

bool read_authored_lights(const ovr::source::SceneReadContext& read_context){
    std::string& failure=g_err; // never touch g_err in a handler (see api/error.h)
    std::vector<std::pair<std::string,std::string>> paths;
    std::unordered_set<std::string> seen;
    for(const char* schema:{"RectLight","DistantLight","SphereLight","DiskLight","CylinderLight"})
        if(!collect_schema(read_context,schema,paths,seen)) return false;
    std::sort(paths.begin(),paths.end());
    std::vector<ovr::Light> lights;
    std::vector<ovr::lighting::LightDefinition> definitions;
    ovr::lighting::PhotometryLoader photometry;
    for(const auto& [path,schema]:paths) {
        if(std::find(std::begin(ovgl::detail::kViewportLightPaths),
                     std::end(ovgl::detail::kViewportLightPaths),path)!=std::end(ovgl::detail::kViewportLightPaths)) continue;
        g_light_paths.push_back(path);
        ovr::lighting::LightDefinition definition;
        definition.path=path;
        auto& light=definition.light;
        if(!included_visibility(read_context,path)) {
            light.intensity={};definition.enabled=false;
            lights.push_back(light);definitions.push_back(std::move(definition));continue;
        }
        light.intensity={1,1,1};
        read_color3(read_context,path,"inputs:color",light.intensity.data());
        auto& scale=definition.scale;
        scale=read_scalar(read_context,path,"inputs:intensity",1.f)*std::exp2(read_scalar(read_context,path,"inputs:exposure",0.f));
        if(read_bool_attr(read_context,path,"inputs:enableColorTemperature",false)) {
            auto temperature=ovr::lighting::blackbody(read_scalar(read_context,path,"inputs:colorTemperature",6500.f));
            for(int c=0;c<3;++c) light.intensity[c]*=temperature[c];
        }
        light.diffuse=read_scalar(read_context,path,"inputs:diffuse",1.f);
        light.specular=read_scalar(read_context,path,"inputs:specular",1.f);
        // RTX shadows every authored light (real-time and path tracing alike ignore inputs:shadow:enable and the
        // legacy shadow:enable), and content is authored against it: the warehouse's lamps say false but sit in
        // housings that RTX's shadows cut down to a third on the floor. OVR_LIGHT_SHADOW_ENABLE=usdlux honours the
        // attribute instead (unshadowed lights also take the cheaper far-field path, lighting/light_far_field.h).
        const char* shadowMode=std::getenv("OVR_LIGHT_SHADOW_ENABLE");
        if (shadowMode && *shadowMode && std::strcmp(shadowMode,"usdlux") && std::strcmp(shadowMode,"rtx")) {
            failure="OVR_LIGHT_SHADOW_ENABLE must be rtx or usdlux";return false;
        }
        const bool honourShadowEnable=shadowMode && !std::strcmp(shadowMode,"usdlux");
        light.castShadows=!honourShadowEnable || read_bool_attr(read_context,path,"inputs:shadow:enable",true);
        // USD has physical, unbounded falloff. This default is effectively
        // unbounded for normal scenes; an explicit renderer range is optional.
        light.range=read_scalar(read_context,path,"ovr:lightRange",1e6f);
        double matrix[16];read_inherited_world_matrix(read_context,path,matrix);
        const bool normalize=read_bool_attr(read_context,path,"inputs:normalize",false);
        definition.normalize=normalize;
        const float focus=read_scalar(read_context,path,"inputs:shaping:focus",0.f);
        const float cone=read_scalar(read_context,path,"inputs:shaping:cone:angle",180.f);
        const float softness=read_scalar(read_context,path,"inputs:shaping:cone:softness",0.f);
        if (!std::isfinite(cone) || cone<=0 || cone>180 ||
            !std::isfinite(softness) || softness<0 || softness>1) {
            g_err="Invalid light shaping cone: "+path;return false;
        }
        if(!std::isfinite(focus)) {g_err="Invalid light focus: "+path;return false;}
        definition.focus=std::max(focus,0.f);
        read_color3(read_context,path,"inputs:shaping:focusTint",definition.focusTint.data());
        const auto ies=read_asset_resolved(read_context,path,"inputs:shaping:ies:file");
        if(!ies.empty()) {
            try {
                light.photometry=photometry.load(ies,read_scalar(read_context,path,"inputs:shaping:ies:angleScale",0.f),
                    read_bool_attr(read_context,path,"inputs:shaping:ies:normalize",false));
            } catch(const std::exception& error) {failure=path+": "+error.what();return false;}
        }
        if(schema=="RectLight" || schema=="DiskLight" || schema=="CylinderLight") {
            light.type=ovr::LightType::Rectangle;
            const auto texture=read_asset_resolved(read_context,path,"inputs:texture:file");
            // RTX and Karma flags for an emitter seen by the camera.
            light.cameraVisible=schema=="RectLight" &&
                (read_bool_attr(read_context,path,"visibleInPrimaryRay",false) ||
                 read_bool_attr(read_context,path,"inputs:visibility:camera",false));
            for(int c=0;c<3;++c) definition.cameraRadiance[c]=light.intensity[c]*definition.scale;
            // Camera-visible emitters use a single 2D image and have no
            // mesh coverage. A sparse material reference is not an image index.
            if(light.cameraVisible && !texture.empty() && texture.find("<UDIM>")==std::string::npos) {
                ovgl::detail::UsdzArchiveCache archives;
                light.cameraTextureSource=find_or_add_texture(texture,false,archives);
                if(light.cameraTextureSource<0) {
                    // HDR formats (EXR) the 8-bit decoder rejects.
                    try {
                        const auto image=ovr::lighting::loadEnvironmentImage(texture);
                        light.cameraTextureSource=register_linear_texture(
                            "ovr-emitter:"+texture,image.rgba,int(image.width),int(image.height));
                    } catch(const std::exception&) {}
                }
            }
            if(!texture.empty()) {
                // Texture-mapped emission lights the scene with the texture's
                // mean radiance (exact for distant receivers, an average up
                // close). The emitter is not drawn to the camera.
                static std::mutex cacheMutex;
                static std::unordered_map<std::string,std::array<float,3>> cache;
                std::array<float,3> mean{};
                try {
                    std::lock_guard lock(cacheMutex);
                    auto found=cache.find(texture);
                    if(found==cache.end()) {
                        const auto image=ovr::lighting::loadEnvironmentImage(texture);
                        double sum[3]{};
                        const size_t pixels=size_t(image.width)*image.height;
                        for(size_t i=0;i<pixels;++i)
                            for(int c=0;c<3;++c) sum[c]+=std::max(0.f,image.rgba[i*4+c]);
                        std::array<float,3> value{};
                        for(int c=0;c<3;++c) value[c]=pixels?float(sum[c]/double(pixels)):0.f;
                        found=cache.emplace(texture,value).first;
                    }
                    mean=found->second;
                } catch(const std::exception& error) {failure=path+": "+error.what();return false;}
                for(int c=0;c<3;++c) light.intensity[c]*=mean[c];
                definition.cameraMean=mean;
            }
            // A cone narrower than the emitter's own hemisphere (rectangles)
            // or than a full sphere (cylinders) shapes emission about its axis.
            // A rectangle's cone whose inner angle reaches 90 degrees changes
            // nothing (its falloff ends at the rectangle's own horizon); left
            // unshaped, such lights can join the far field (light_far_field.h).
            const bool shapes = schema == "RectLight" ? cone * (1 - softness) < 90 : cone < 180;
            if (schema != "DiskLight" && shapes) {
                definition.areaOuterConeCos=float(std::cos(cone*3.141592653589793/180));
                definition.areaInnerConeCos=float(std::cos(cone*(1-softness)*3.141592653589793/180));
            }
            float width=read_scalar(read_context,path,"inputs:width",1.f),height=read_scalar(read_context,path,"inputs:height",1.f);
            if (schema=="DiskLight" || schema=="CylinderLight") {
                const float radius=read_scalar(read_context,path,"inputs:radius",.5f);
                if (!std::isfinite(radius) || radius<=0) {g_err="Invalid area-light radius: "+path;return false;}
                definition.radius=radius;
                if (schema=="DiskLight") {
                    // Equal-area square: preserve flux, orientation and area
                    // scaling while reusing the raster rectangle integrator.
                    width=height=radius*float(std::sqrt(3.141592653589793));
                    if (cone<90) {
                        if (!std::isfinite(cone) || cone<=0 || !std::isfinite(softness) || softness<0 || softness>1) {
                            g_err="Invalid disk spot cone: "+path;return false;
                        }
                        definition.diskSpot=true;
                        light.type=ovr::LightType::Spot;
                        light.outerConeCos=float(std::cos(cone*3.141592653589793/180));
                        light.innerConeCos=float(std::cos(cone*(1-softness)*3.141592653589793/180));
                    }
                } else {
                    width=read_scalar(read_context,path,"inputs:length",1.f);
                    definition.cylinderFacet=0;
                }
            }
            if(!std::isfinite(width)||!std::isfinite(height)||width<=0||height<=0) {g_err="Invalid rectangle dimensions: "+path;return false;}
            definition.width=width;definition.height=height;
        } else if(schema=="DistantLight") {
            light.type=ovr::LightType::Directional;
            const float angle=read_scalar(read_context,path,"inputs:angle",.53f);
            if(!std::isfinite(angle)||angle<0||angle>180) {g_err="Unsupported distant-light angle: "+path;return false;}
            definition.angle=angle;
            // Intensity is the normal illuminance whatever the angle and
            // normalize, as in RTX and OVGL.
        } else {
            definition.finiteSphere=!read_bool_attr(read_context,path,"treatAsPoint",false);
            // Far-field sphere approximation: projected area = pi*r^2.
            // Normalized spheres divide radiance by their surface area 4*pi*r^2.
            float radius=read_scalar(read_context,path,"inputs:radius",.5f);
            if(!std::isfinite(radius)||radius<0) {g_err="Invalid sphere radius: "+path;return false;}
            definition.radius=radius;
            if(cone<180) {
                if(!std::isfinite(cone)||cone<=0 || !std::isfinite(softness)||softness<0||softness>1) {g_err="Invalid spot cone: "+path;return false;}
                light.type=ovr::LightType::Spot;
                light.outerConeCos=float(std::cos(cone*3.141592653589793/180));
                light.innerConeCos=float(std::cos(cone*(1-softness)*3.141592653589793/180));
            }
        }
        const int count=definition.cylinderFacet>=0 ? ovr::lighting::LightDefinition::cylinderFacets : 1;
        if (std::getenv("OVR_PROFILE_LOAD") &&
            (schema=="DiskLight" || schema=="CylinderLight" || definition.finiteSphere))
            std::fprintf(stderr,"OVR emitter-approximation path=%s shape=%s model=%s records=%d\n",
                path.c_str(),schema.c_str(),definition.diskSpot ? "shaped-disk-spot" :
                schema=="DiskLight" ? "equal-area-square" :
                schema=="CylinderLight" ? "open-octagonal-prism" : "radius-clamped-point",count);
        for (int i=0;i<count;++i) {
            if (count>1) definition.cylinderFacet=i;
            try { lights.push_back(ovr::lighting::transformLight(definition, matrix)); }
            catch (const std::exception& error) { failure=error.what();return false; }
            definitions.push_back(definition);
        }
    }
    g_direct_lights=std::move(lights);
    g_light_definitions=std::move(definitions);
    return true;
}

bool read_scene_lights(const ovr::source::SceneReadContext& read_context,
                       const ovr::source::SceneReadContext* viewport_context){
    const auto& light_context = viewport_context ? *viewport_context : read_context;
    g_lights.clear();
    g_light_paths.assign(std::begin(ovgl::detail::kViewportLightPaths),
                         std::end(ovgl::detail::kViewportLightPaths));
    std::vector<GpuLight> lights;
    for (int index=0; index<2; ++index) {
        const std::string path = ovgl::detail::kViewportLightPaths[index];
        // Validate the owned role before accepting its actual native data.
        // A missing/malformed pair must never activate shader fallback lights.
        if (read_str_attr_unmapped(light_context, path, "usd-prim-type") != "DistantLight" ||
            !read_bool_attr(light_context, path, "ovrtx:cameraRelative", false) ||
            read_scalar(light_context, path, "inputs:diffuse", -1.0f) != 1.0f ||
            read_scalar(light_context, path, "inputs:specular", -1.0f) != (index == 0 ? 1.0f : 0.0f) ||
            read_bool_attr(light_context, path, "inputs:shadow:enable", index != 0) != (index == 0)) {
            g_err = "missing or invalid native viewport light: " + path;
            return false;
        }
        std::vector<uint8_t> matrix_bytes;
        ovstage_attribute_semantic_t matrix_semantic = OVSTAGE_SEMANTIC_NONE;
        if (!read_attr_host(light_context, path, "omni:xform", matrix_bytes, &matrix_semantic) ||
            matrix_semantic != OVSTAGE_SEMANTIC_MATRIX ||
            matrix_bytes.size() != 16*sizeof(double)) {
            g_err = "missing camera-local native light transform: " + path;
            return false;
        }
        double matrix[16];
        std::memcpy(matrix, matrix_bytes.data(), sizeof(matrix));
        for (double value : matrix) if (!std::isfinite(value)) {
            g_err = "non-finite native viewport light transform: " + path;
            return false;
        }
        const double norm = std::sqrt(matrix[8]*matrix[8] + matrix[9]*matrix[9] + matrix[10]*matrix[10]);
        if (!std::isfinite(norm) || !(norm > 0.0)) {
            g_err = "degenerate native viewport light transform: " + path;
            return false;
        }
        GpuLight light{};
        light.kind = 1;
        light.intensity = read_scalar(light_context, path, "inputs:intensity", -1.0f);
        light.angle_deg = read_scalar(light_context, path, "inputs:angle", -1.0f);
        for (float& color : light.color) color = -1.0f;
        read_color3(light_context, path, "inputs:color", light.color);
        bool valid = std::isfinite(light.intensity) && light.intensity >= 0.0f &&
                     std::isfinite(light.angle_deg) && light.angle_deg >= 0.0f;
        for (int axis=0; axis<3; ++axis) {
            valid = valid && std::isfinite(light.color[axis]) && light.color[axis] >= 0.0f;
            light.normal[axis] = static_cast<float>(-matrix[8+axis]/norm);
        }
        if (!valid) {
            g_err = "invalid native viewport light radiance: " + path;
            return false;
        }
        lights.push_back(light);
    }
    g_lights.swap(lights);
    return read_authored_lights(read_context);
}

} // namespace ovr::provider::collection
