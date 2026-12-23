// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

/*
 * GpuOpenGles.c — OpenGL ES 3.2 implementation of gpu.h
 *
 * Lightweight GPU backend for the OpenGL renderer.
 * No ray tracing, no DLSS, no SSBO for materials (uses UBO per-draw).
 * Targets low GPU memory machines.
 */

#include "Font8x16.h"
#include "GlApi.h"
#include "GlLog.h"
#include "Gpu.h"
#include "ShadersGles.h"

#include <math.h>
#include <stb_image.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ---- Internal types ---- */

#define MAX_OVERLAY_CHARS 4096
#define OVERLAY_VERTS_PER_CHAR 6
#define OVERLAY_FLOATS_PER_VERT 8 /* x, y, u, v, r, g, b, a */

/* OpenGL ES requires glUniformMatrix*'s transpose argument to be GL_FALSE.
 * The renderer's public/internal math convention is row-major, so convert to
 * the column-major byte layout GL expects instead of relying on desktop GL's
 * permitted transpose=GL_TRUE behavior. */
static void mat4RowMajorToGl(float dst[16], const float src[16])
{
    for (int row = 0; row < 4; ++row)
    {
        for (int col = 0; col < 4; ++col)
        {
            dst[col * 4 + row] = src[row * 4 + col];
        }
    }
}

struct GpuBufferObject
{
    GLuint glBuf;
    GLenum target; /* GL_ARRAY_BUFFER or GL_ELEMENT_ARRAY_BUFFER */
    uint64_t size;
};

struct GpuPipelineObject
{
    GLuint program;
    GLuint vao;
    GLint locMvp;
    GLint locModel;
    GLint locColor;
    GLint locScreenSize; /* overlay only */
    GLint locEyePos;
    GLint locUView; /* curve TES (Storm-style separate matrices) */
    GLint locUProj; /* curve TES (Storm-style separate matrices) */
    GLint locUBasisId; /* curve TES per-curve basis selector */
    /* Material-pipeline uniforms cached at create time so per-mesh
     * `gpuCmdBindMaterial` doesn't `glGetUniformLocation` 12+ times
     * per call (was 85% of frame time on the warehouse). -1 = not present. */
    GLint locTexDiffuse;
    GLint locTexNormal;
    GLint locTexRoughness;
    GLint locTexMetallic;
    GLint locTexEmissive;
    GLint locTexOcclusion;
    GLint locTexOpacity;
    GLint locUEnvMap;
    GLint locUIrrMap;
    GLint locUBrdfLut;
    GLint locUEnvMipLevels;
    GLint locUHasIbl;
    GLint locUFallbackLighting;
    GLint locUEnvOwnsLighting;
    GLint locUEnvRotation;
    GLint locUDebugMode;
    GLint locUTone;
    GLint locUEnvIntensity;
    GLint locUSceneRadius;
    GLint locUAuthoredLightCount;
    GLint locUSceneLightCount;
    GLint locUSceneLightPosIntensity;
    GLint locUSceneLightNormalKind;
    GLint locUSceneLightColorNormalize;
    GLint locUSceneLightUAxisAngle;
    GLint locUSceneLightVAxis;
    GLint locUShadowAtlas;
    GLint locUShadowParams;
    GLint locUShadowLightToSlot;
    GLint locUShadowPassVp; /* depth-only shadow pipeline's pass VP */
    GLint locUSsaoTex;
    GLint locUAoStrength;
    GLint locUInvRenderSize;
    int samplersAssigned; /* sampler unit assignments done once */
    uint32_t vertexStride;
    uint32_t nattribs;
    GpuVertexAttrib attribs[8];
    /* Tessellation: 0 patchVertices means non-tess (primitive=GL_TRIANGLES).
     * Set when tcsGlsl + tesGlsl were provided to gpuCreatePipeline. */
    GLenum primitive;
    GLint patchVertices;
};

struct Gpu
{
    void* window; /* GLFWwindow* */
    int width, height;

    /* Currently bound state */
    GpuPipeline currentPipeline;
    GpuBuffer currentVb;
    GpuBuffer currentIb;

    /* Overlay state */
    GLuint overlayFontTex;
    struct GpuPipelineObject overlayPipeline;
    GLuint overlayVbo;
    float overlayVerts[MAX_OVERLAY_CHARS * OVERLAY_VERTS_PER_CHAR * OVERLAY_FLOATS_PER_VERT];
    int overlayNchars;

    /* Material state */
    GpuMaterialParams* matParams;
    int matCount;
    GLuint* matTextures;
    int matTexCount;
    GLuint matUbo;
    GLuint matDummyTex; /* 1x1 white */
    GLuint lastBoundTex[10]; /* 0..5 PBR slots, 6=opacity (cache to skip redundant binds) */
    int lastBoundMaterial; /* -1 = none; cache to skip redundant UBO upload + texture rebind */
    int retainEquivalentMaterials; /* Skip rebinding when the next material's parameters are identical. */
    int matStride; /* per-material UBO slice size, padded to UNIFORM_BUFFER_OFFSET_ALIGNMENT */

    /* Per-mesh data UBO — see gpu.h::GpuMeshData. One slot per mesh,
     * stride padded to UNIFORM_BUFFER_OFFSET_ALIGNMENT so each slot is
     * a valid bind range. We re-fill the whole UBO each frame via
     * glMapBufferRange + INVALIDATE_BUFFER + UNSYNCHRONIZED so per-mesh
     * transform/color edits don't stall on in-flight GPU reads. */
    GLuint meshUbo;
    int meshStride;
    int meshCount;
    /* Slot layout queried once from the context: the stride the shaders' padded
     * mesh struct must match, and how many slots one batched draw may read. */
    int meshSlotStride;
    int meshBatchCapacity;

    /* Per-instance world-matrix VBO (16 floats each) for compact-PI batches. */
    GLuint instanceVbo;
    uint32_t instanceCount;

    /* IBL environment */
    GLuint envMap; /* pre-filtered HDR lat-long, with mip chain */
    GLuint irrMap; /* SH irradiance map (cosine-convolved) */
    GLuint brdfLut; /* 2D BRDF integration LUT (RG16F) */
    int envMipLevels; /* number of mip levels in envMap */
    int hasIbl;
    float envIntensity; /* signed; < -1 is an internal visible-dome fallback marker */
    int fallbackLighting;
    /* The loaded environment is bright enough to be the frame's light
     * source. Distinct from fallbackLighting, which the driver clears the
     * moment ANY light is uploaded -- including its own synthetic
     * headlight -- and so cannot answer "does the environment own this
     * frame". See gpuSetEnvironmentOwnsLighting. */
    int envOwnsLighting;
    float envRotationDeg; /* UsdLuxDomeLight inputs:rotation, degrees */
    GpuLight sceneLights[GPU_MAX_SCENE_LIGHTS];
    int sceneLightCount;
    int authoredLightCount;
    /* Shared depth atlas (gpu.h GPU_SHADOW_*). One DEPTH_COMPONENT24 texture
     * tiled per shadow-casting light, one std140 ShadowBlock UBO holding the
     * per-tile records, and a scene-light -> slot table so the fragment shader
     * resolves a light index to a tile in O(1) instead of comparing against a
     * fixed pair of light indices. */
    GLuint shadowFbo;
    GLint shadowSavedFbo; /* FB bound before the shadow pass, restored after */
    GLuint shadowAtlasTex;
    GLuint shadowDummyTex; /* 1x1 depth+compare, bound when count == 0 */
    GLuint shadowAtlasUbo;
    int shadowAtlasSize; /* current allocation, <= GPU_SHADOW_ATLAS_MAX */
    int shadowTileSize;
    int shadowTilesPerRow;
    int shadowCount;
    int shadowActiveSlot;
    int shadowLightToSlot[GPU_MAX_SCENE_LIGHTS]; /* -1 = casts no shadow */
    GpuShadowLight shadowLights[GPU_MAX_SHADOW_LIGHTS];

    /* Environment background */
    GLuint envBgProgram; /* fullscreen env map shader */
    GLuint envBgVao; /* empty VAO for fullscreen triangle */

    /* Depth-AOV pack pass (k_depth_pack_*): samples a DEPTH_COMPONENT
     * texture and packs window-space depth into an RGBA8 target for a
     * GLES-portable readback (GLES has no glReadPixels(GL_DEPTH_COMPONENT)).
     * Created lazily by gpuDepthPackRead; target re-allocated on resize. */
    GLuint depthPackProgram;
    GLuint depthPackVao;
    GLuint depthPackFbo;
    GLuint depthPackTex;
    int depthPackW, depthPackH;

    /* SSAO (k_ssao_*): two fullscreen passes over the AO prepass, computed at
     * the render resolution and blurred back over its own 4x4 rotation
     * tile. Created lazily by gpuSsaoCompute; targets re-allocated on resize.
     * ssaoTex holds the raw estimate, ssaoBlurTex the one the material pass
     * samples -- two targets rather than one because the blur reads every
     * neighbour of the pixel it writes. */
    GLuint ssaoProgram;
    GLuint ssaoBlurProgram;
    GLuint ssaoVao;
    GLuint ssaoFbo, ssaoTex;
    GLuint ssaoBlurFbo, ssaoBlurTex;
    int ssaoW, ssaoH;
    float ssaoKernel[GPU_SSAO_KERNEL_SIZE * 3];
    int ssaoKernelBuilt;
    /* What the material pass binds on unit 11, and how hard it applies it.
     * strength 0 makes the shader take its `ao` untouched. */
    GLuint ssaoBoundTex;
    float ssaoStrength;

    /* Memory tracking */
    uint64_t allocatedBytes;

    /* Debug */
    int debugMode;

    /* Bounding radius of the scene, in world units.  The no-IBL haze fades geometry
     * toward the backdrop and is expressed relative to this, so it behaves the same way
     * whatever units the asset is authored in.  ISAACSIM_LITE_GL_HAZE_REFERENCE_RADIUS keeps a radius-8
     * scene on exactly the curve the haze constants were originally tuned for. */
    float sceneRadius;

    float toneExposureScale;
    float toneSkyScale;
    float toneWhitePoint;
    uint32_t toneFlags;
};

/* ---- Shader compilation ---- */

static GLuint compileShader(GLenum type, const char* source)
{
    GLuint shader = glCreateShader(type);
    glShaderSource(shader, 1, &source, NULL);
    glCompileShader(shader);

    GLint status;
    glGetShaderiv(shader, GL_COMPILE_STATUS, &status);
    if (!status)
    {
        char log[2048];
        glGetShaderInfoLog(shader, sizeof(log), NULL, log);
        liteGlLog(ISAACSIM_LITE_GL_LOG_ERROR, "gpu_gles", "shader compile error:\n%s", log);
        glDeleteShader(shader);
        return 0;
    }
    return shader;
}

static GLuint linkProgram(GLuint vert, GLuint frag)
{
    GLuint prog = glCreateProgram();
    glAttachShader(prog, vert);
    glAttachShader(prog, frag);
    glLinkProgram(prog);

    GLint status;
    glGetProgramiv(prog, GL_LINK_STATUS, &status);
    if (!status)
    {
        char log[2048];
        glGetProgramInfoLog(prog, sizeof(log), NULL, log);
        liteGlLog(ISAACSIM_LITE_GL_LOG_ERROR, "gpu_gles", "program link error:\n%s", log);
        glDeleteProgram(prog);
        glDeleteShader(vert);
        glDeleteShader(frag);
        return 0;
    }

    glDeleteShader(vert);
    glDeleteShader(frag);
    return prog;
}

/* ---- Lifecycle ---- */

void gpuSetRetainEquivalentMaterials(Gpu* gpu, int enabled)
{
    if (!gpu)
    {
        return;
    }
    gpu->retainEquivalentMaterials = enabled != 0;
    gpu->lastBoundMaterial = -1;
}

int gpuRetainsEquivalentMaterials(const Gpu* gpu)
{
    return gpu && gpu->retainEquivalentMaterials;
}

Gpu* gpuInit(void* glfwWindow, int width, int height)
{
#if defined(_WIN32) || defined(__linux__)
    if (!liteGlGlLoad())
    {
        return NULL;
    }
#endif
    Gpu* gpu = (Gpu*)calloc(1, sizeof(Gpu));
    if (!gpu)
    {
        return NULL;
    }

    gpu->retainEquivalentMaterials = 1;
    gpu->lastBoundMaterial = -1;
    gpu->window = glfwWindow;
    gpu->width = width;
    gpu->height = height;

    /* NU_OPENGL_DEBUG_MODE=N picks a debug visualization. Search
     * ShadersGles.h for `u_debugMode ==` for the authoritative list —
     * 1=baseColor, 2=normal, 3=roughness, 4=metallic, 5=ambient, 6=Lo,
     * 7=specularIBL, 8=diffuseIBL, 9..15 IBL internals, 16=UV, 17=UV checker,
     * and the shadow-atlas set: 24=resolved visibility for scene light 0,
     * 25=its atlas slot (red = none), 26=slot 0's hardware compare at this
     * receiver, 27=the receiver's own window depth in slot 0's frustum. Base
     * color's inputs, unencoded: 28=material base color, 29=vertex/mesh color (black on a checker floor),
     * 30=the source that wins (white = material base color, red = vertex color,
     * green = diffuse texture, yellow = checker floor).
     * 0 = production lighting (default). */
    const char* dbgEnv = getenv("NU_OPENGL_DEBUG_MODE");
    if (dbgEnv && *dbgEnv)
    {
        gpu->debugMode = atoi(dbgEnv);
    }
    /* calloc leaves the slot table at 0, which reads as "scene light 0 casts
     * from tile 0". The shader gates on shadow count, but leaving a live-
     * looking mapping in a struct that outlives many frames is a trap. */
    for (int i = 0; i < GPU_MAX_SCENE_LIGHTS; i++)
    {
        gpu->shadowLightToSlot[i] = -1;
    }

    /* Log GL info. glGetString returning NULL right after a successful
     * eglMakeCurrent means the process mixed two glvnd copies (e.g. a staged
     * conda libGL/libGLX shadowing the system stack) and GL dispatch is not
     * bound to this context; fail loudly instead of passing NULL to %s
     * (glibc FORTIFY aborts inside __fprintf_chk on NULL strings). */
    const GLubyte* glVersion = glGetString(GL_VERSION);
    const GLubyte* glRenderer = glGetString(GL_RENDERER);
    if (!glVersion || !glRenderer)
    {
        liteGlLog(ISAACSIM_LITE_GL_LOG_ERROR, "gpu_gles",
                  "glGetString returned NULL after makeCurrent -- split glvnd "
                  "dispatch? Ensure exactly one libEGL/libGL/libGLES provider "
                  "(the host driver stack) is on the loader path.");
        free(gpu);
        return NULL;
    }
    liteGlLog(ISAACSIM_LITE_GL_LOG_INFO, "gpu_gles", "GL_VERSION  = %s", glVersion);
    liteGlLog(ISAACSIM_LITE_GL_LOG_INFO, "gpu_gles", "GL_RENDERER = %s", glRenderer);
    if (gpu->debugMode != 0)
    {
        liteGlLog(ISAACSIM_LITE_GL_LOG_VERBOSE, "gpu_gles", "NU_OPENGL_DEBUG_MODE=%d", gpu->debugMode);
    }
    gpu->sceneRadius = ISAACSIM_LITE_GL_HAZE_REFERENCE_RADIUS;
    gpu->toneExposureScale = 1.0f;
    gpu->toneSkyScale = 1.0f;
    gpu->toneWhitePoint = 1.0f;
    gpu->toneFlags = 0u;
    gpu->envIntensity = 0.0f;

    /* Default state */
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
    /* No backface culling, matching the vulkan viewer's
     * VK_CULL_MODE_NONE. Authored asset winding is inconsistent across
     * sources (Pixar/Lightwheel quads, glTF-converted USDs, MaterialX
     * test rigs) and culling here was hiding the colored quads on
     * TextureCoordinateTest where winding doesn't agree with our
     * expected CW front-face. CULL_FACE was a perf optimization for
     * the warehouse-scale Apple build; toggle this back when needed
     * via a renderer config rather than as a hardcoded default. */
    glDisable(GL_CULL_FACE);
    glFrontFace(GL_CW);
    glClearColor(0.0f, 0.0f, 0.0f, 1.0f); /* Black no-IBL backdrop, matching official ovrtx 0.4 */
    glViewport(0, 0, width, height);

    return gpu;
}

void gpuShutdown(Gpu* gpu)
{
    if (!gpu)
    {
        return;
    }
    /* Keep shutdown complete for every embedding, not only lite.gl's current
     * resource subset. All of these functions are idempotent after an
     * explicit higher-level teardown. */
    gpuOverlayShutdown(gpu);
    gpuDestroyEnvironment(gpu);
    gpuDestroyMaterials(gpu);
    if (gpu->instanceVbo)
    {
        glDeleteBuffers(1, &gpu->instanceVbo);
    }
    if (gpu->shadowAtlasTex)
    {
        glDeleteTextures(1, &gpu->shadowAtlasTex);
    }
    if (gpu->shadowDummyTex)
    {
        glDeleteTextures(1, &gpu->shadowDummyTex);
    }
    if (gpu->shadowAtlasUbo)
    {
        glDeleteBuffers(1, &gpu->shadowAtlasUbo);
    }
    if (gpu->shadowFbo)
    {
        glDeleteFramebuffers(1, &gpu->shadowFbo);
    }
    if (gpu->depthPackProgram)
    {
        glDeleteProgram(gpu->depthPackProgram);
    }
    if (gpu->depthPackVao)
    {
        glDeleteVertexArrays(1, &gpu->depthPackVao);
    }
    if (gpu->depthPackTex)
    {
        glDeleteTextures(1, &gpu->depthPackTex);
    }
    if (gpu->depthPackFbo)
    {
        glDeleteFramebuffers(1, &gpu->depthPackFbo);
    }
    if (gpu->ssaoProgram)
    {
        glDeleteProgram(gpu->ssaoProgram);
    }
    if (gpu->ssaoBlurProgram)
    {
        glDeleteProgram(gpu->ssaoBlurProgram);
    }
    if (gpu->ssaoVao)
    {
        glDeleteVertexArrays(1, &gpu->ssaoVao);
    }
    if (gpu->ssaoTex)
    {
        glDeleteTextures(1, &gpu->ssaoTex);
    }
    if (gpu->ssaoBlurTex)
    {
        glDeleteTextures(1, &gpu->ssaoBlurTex);
    }
    if (gpu->ssaoFbo)
    {
        glDeleteFramebuffers(1, &gpu->ssaoFbo);
    }
    if (gpu->ssaoBlurFbo)
    {
        glDeleteFramebuffers(1, &gpu->ssaoBlurFbo);
    }
    free(gpu);
}

void gpuResize(Gpu* gpu, int width, int height)
{
    if (!gpu)
    {
        return;
    }
    gpu->width = width;
    gpu->height = height;
    glViewport(0, 0, width, height);
}

/* ---- Resources ---- */

unsigned gpuBufferGlHandle(GpuBuffer buf)
{
    return buf ? (unsigned)buf->glBuf : 0u;
}

GpuBuffer gpuCreateBuffer(Gpu* gpu, const GpuBufferDesc* desc)
{
    if (!gpu || !desc)
    {
        return NULL;
    }

    GpuBuffer buf = (GpuBuffer)calloc(1, sizeof(struct GpuBufferObject));
    if (!buf)
    {
        return NULL;
    }

    buf->target = (desc->usage == ISAACSIM_LITE_GL_GPU_BUFFER_INDEX) ? GL_ELEMENT_ARRAY_BUFFER : GL_ARRAY_BUFFER;
    buf->size = desc->size;

    glGenBuffers(1, &buf->glBuf);
    glBindBuffer(buf->target, buf->glBuf);
    /* Avoid SIGBUS in NVIDIA 595.58.03's aarch64 buffer upload path. */
    glBufferData(buf->target, (GLsizeiptr)desc->size, NULL, GL_STATIC_DRAW);
    if (desc->data && desc->size > 0)
    {
        void* mapped =
            glMapBufferRange(buf->target, 0, (GLsizeiptr)desc->size, GL_MAP_WRITE_BIT | GL_MAP_INVALIDATE_BUFFER_BIT);
        if (!mapped)
        {
            glBindBuffer(buf->target, 0);
            glDeleteBuffers(1, &buf->glBuf);
            free(buf);
            return NULL;
        }
        memcpy(mapped, desc->data, (size_t)desc->size);
        if (!glUnmapBuffer(buf->target))
        {
            glBindBuffer(buf->target, 0);
            glDeleteBuffers(1, &buf->glBuf);
            free(buf);
            return NULL;
        }
    }
    glBindBuffer(buf->target, 0);

    gpu->allocatedBytes += desc->size;

    return buf;
}

void gpuDestroyBuffer(Gpu* gpu, GpuBuffer buf)
{
    if (!gpu || !buf)
    {
        return;
    }
    if (gpu->allocatedBytes >= buf->size)
    {
        gpu->allocatedBytes -= buf->size;
    }
    glDeleteBuffers(1, &buf->glBuf);
    free(buf);
}

/* ---- Pipeline ---- */

GpuPipeline gpuCreatePipeline(Gpu* gpu, const GpuPipelineDesc* desc)
{
    if (!gpu || !desc || !desc->vertGlsl || !desc->fragGlsl)
    {
        return NULL;
    }

    /* TCS and TES are paired — either both or neither. */
    int hasTess = desc->tcsGlsl && desc->tesGlsl;
    if ((desc->tcsGlsl != NULL) ^ (desc->tesGlsl != NULL))
    {
        liteGlLog(ISAACSIM_LITE_GL_LOG_ERROR, "gpu_gles", "tcs_glsl and tes_glsl must both be set or both NULL");
        return NULL;
    }
    if (hasTess && desc->patchVertices == 0)
    {
        liteGlLog(ISAACSIM_LITE_GL_LOG_ERROR, "gpu_gles", "tess pipeline requires patch_vertices > 0");
        return NULL;
    }

    GLuint vert = compileShader(GL_VERTEX_SHADER, desc->vertGlsl);
    if (!vert)
    {
        return NULL;
    }

    GLuint frag = compileShader(GL_FRAGMENT_SHADER, desc->fragGlsl);
    if (!frag)
    {
        glDeleteShader(vert);
        return NULL;
    }

    GLuint tcs = 0, tes = 0;
    if (hasTess)
    {
        tcs = compileShader(GL_TESS_CONTROL_SHADER, desc->tcsGlsl);
        if (!tcs)
        {
            glDeleteShader(vert);
            glDeleteShader(frag);
            return NULL;
        }
        tes = compileShader(GL_TESS_EVALUATION_SHADER, desc->tesGlsl);
        if (!tes)
        {
            glDeleteShader(vert);
            glDeleteShader(frag);
            glDeleteShader(tcs);
            return NULL;
        }
    }

    GLuint prog;
    if (!hasTess)
    {
        prog = linkProgram(vert, frag);
        if (!prog)
        {
            return NULL;
        }
    }
    else
    {
        /* Inline link: linkProgram() only handles vert+frag and frees them.
         * For tess we attach all four, link, then detach + delete. */
        prog = glCreateProgram();
        glAttachShader(prog, vert);
        glAttachShader(prog, tcs);
        glAttachShader(prog, tes);
        glAttachShader(prog, frag);
        glLinkProgram(prog);
        GLint status;
        glGetProgramiv(prog, GL_LINK_STATUS, &status);
        if (!status)
        {
            char log[2048];
            glGetProgramInfoLog(prog, sizeof(log), NULL, log);
            liteGlLog(ISAACSIM_LITE_GL_LOG_ERROR, "gpu_gles", "tess program link error:\n%s", log);
            glDeleteProgram(prog);
            glDeleteShader(vert);
            glDeleteShader(tcs);
            glDeleteShader(tes);
            glDeleteShader(frag);
            return NULL;
        }
        glDeleteShader(vert);
        glDeleteShader(tcs);
        glDeleteShader(tes);
        glDeleteShader(frag);
    }

    GpuPipeline pipe = (GpuPipeline)calloc(1, sizeof(struct GpuPipelineObject));
    if (!pipe)
    {
        glDeleteProgram(prog);
        return NULL;
    }

    pipe->program = prog;
    pipe->primitive = hasTess ? GL_PATCHES : GL_TRIANGLES;
    pipe->patchVertices = hasTess ? (GLint)desc->patchVertices : 0;
    pipe->locMvp = glGetUniformLocation(prog, "u_mvp");
    pipe->locModel = glGetUniformLocation(prog, "u_model");
    pipe->locColor = glGetUniformLocation(prog, "u_color");
    pipe->locScreenSize = glGetUniformLocation(prog, "u_screen_size");
    pipe->locEyePos = glGetUniformLocation(prog, "u_eyePos");
    pipe->locUView = glGetUniformLocation(prog, "u_view");
    pipe->locUProj = glGetUniformLocation(prog, "u_proj");
    pipe->locUBasisId = glGetUniformLocation(prog, "u_basis_id");
    /* Cache material/IBL uniform locations once. -1 if not present. */
    pipe->locTexDiffuse = glGetUniformLocation(prog, "tex_diffuse");
    pipe->locTexNormal = glGetUniformLocation(prog, "tex_normal");
    pipe->locTexRoughness = glGetUniformLocation(prog, "tex_roughness");
    pipe->locTexMetallic = glGetUniformLocation(prog, "tex_metallic");
    pipe->locTexEmissive = glGetUniformLocation(prog, "tex_emissive");
    pipe->locTexOcclusion = glGetUniformLocation(prog, "tex_occlusion");
    pipe->locTexOpacity = glGetUniformLocation(prog, "tex_opacity");
    pipe->locUEnvMap = glGetUniformLocation(prog, "u_envMap");
    pipe->locUIrrMap = glGetUniformLocation(prog, "u_irrMap");
    pipe->locUBrdfLut = glGetUniformLocation(prog, "u_brdfLUT");
    pipe->locUEnvMipLevels = glGetUniformLocation(prog, "u_envMipLevels");
    pipe->locUHasIbl = glGetUniformLocation(prog, "u_hasIBL");
    pipe->locUFallbackLighting = glGetUniformLocation(prog, "u_fallbackLighting");
    pipe->locUEnvOwnsLighting = glGetUniformLocation(prog, "u_envOwnsLighting");
    pipe->locUEnvRotation = glGetUniformLocation(prog, "u_envRotation");
    pipe->locUDebugMode = glGetUniformLocation(prog, "u_debugMode");
    pipe->locUTone = glGetUniformLocation(prog, "u_tone");
    pipe->locUEnvIntensity = glGetUniformLocation(prog, "u_envIntensity");
    pipe->locUSceneRadius = glGetUniformLocation(prog, "u_sceneRadius");
    pipe->locUAuthoredLightCount = glGetUniformLocation(prog, "u_authoredLightCount");
    pipe->locUSceneLightCount = glGetUniformLocation(prog, "u_sceneLightCount");
    pipe->locUSceneLightPosIntensity = glGetUniformLocation(prog, "u_sceneLightPosIntensity[0]");
    pipe->locUSceneLightNormalKind = glGetUniformLocation(prog, "u_sceneLightNormalKind[0]");
    pipe->locUSceneLightColorNormalize = glGetUniformLocation(prog, "u_sceneLightColorNormalize[0]");
    pipe->locUSceneLightUAxisAngle = glGetUniformLocation(prog, "u_sceneLightUAxisAngle[0]");
    pipe->locUSceneLightVAxis = glGetUniformLocation(prog, "u_sceneLightVAxis[0]");
    pipe->locUShadowAtlas = glGetUniformLocation(prog, "u_shadowAtlas");
    pipe->locUShadowParams = glGetUniformLocation(prog, "u_shadowParams");
    pipe->locUShadowLightToSlot = glGetUniformLocation(prog, "u_shadowLightToSlot[0]");
    pipe->locUShadowPassVp = glGetUniformLocation(prog, "u_shadowPassVP");
    pipe->locUSsaoTex = glGetUniformLocation(prog, "u_ssaoTex");
    pipe->locUAoStrength = glGetUniformLocation(prog, "u_aoStrength");
    pipe->locUInvRenderSize = glGetUniformLocation(prog, "u_invRenderSize");
    pipe->samplersAssigned = 0;
    pipe->vertexStride = desc->vertexStride;
    pipe->nattribs = desc->nattribs;
    if (desc->nattribs <= 8)
    {
        memcpy(pipe->attribs, desc->attribs, desc->nattribs * sizeof(GpuVertexAttrib));
    }

    glGenVertexArrays(1, &pipe->vao);

#ifdef NUSD_DESKTOP_GL
    /* Both basic and PBR pipelines have a MeshBlock at binding=1 holding
     * per-mesh mvp/model/color. Desktop GLSL 4.1 needs the binding set
     * from C via glUniformBlockBinding. Pipelines that don't have the
     * block (overlay, env background) just hit GL_INVALID_INDEX and
     * are skipped. */
    if (pipe)
    {
        GLuint meshIdx = glGetUniformBlockIndex(pipe->program, "MeshBlock");
        if (meshIdx != GL_INVALID_INDEX)
        {
            glUniformBlockBinding(pipe->program, meshIdx, 1);
        }
        /* Same reason, binding point 2: the shadow atlas's ShadowBlock. */
        GLuint shadowIdx = glGetUniformBlockIndex(pipe->program, "ShadowBlock");
        if (shadowIdx != GL_INVALID_INDEX)
        {
            glUniformBlockBinding(pipe->program, shadowIdx, 2);
        }
    }
#endif

    return pipe;
}

GpuPipeline gpuCreateMaterialPipeline(Gpu* gpu, const GpuPipelineDesc* desc)
{
    GpuPipeline pipe = gpuCreatePipeline(gpu, desc);
#ifdef NUSD_DESKTOP_GL
    /* Desktop GLSL 4.1 doesn't support layout(binding=N) in shaders,
     * so bind the MaterialBlock UBO to binding point 0 from the C side. */
    if (pipe)
    {
        GLuint idx = glGetUniformBlockIndex(pipe->program, "MaterialBlock");
        if (idx != GL_INVALID_INDEX)
        {
            glUniformBlockBinding(pipe->program, idx, 0);
        }
    }
#endif
    return pipe;
}

void gpuDestroyPipeline(Gpu* gpu, GpuPipeline pipe)
{
    if (!gpu || !pipe)
    {
        return;
    }
    glDeleteVertexArrays(1, &pipe->vao);
    glDeleteProgram(pipe->program);
    free(pipe);
}

/* ---- Frame ---- */

int gpuBeginFrame(Gpu* gpu)
{
    if (!gpu)
    {
        return 0;
    }
    glViewport(0, 0, gpu->width, gpu->height);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
    /* Frame-fresh: forget last-bound textures + material so the
     * env-background pass doesn't poison the cache for the per-mesh
     * material loop. */
    for (int i = 0; i < 10; i++)
    {
        gpu->lastBoundTex[i] = 0;
    }
    gpu->lastBoundMaterial = -1;
    return 1;
}

void gpuEndFrame(Gpu* gpu)
{
    if (!gpu)
    {
        return;
    }
    gpuOverlayFlush(gpu, gpu->width, gpu->height);
    /* Swap is done by GLFW in the viewer */
}

/* ---- Draw commands ---- */

static void gpuApplyLightUniforms(Gpu* gpu, GpuPipeline pipe)
{
    if (!gpu || !pipe)
    {
        return;
    }
    if (pipe->locUAuthoredLightCount >= 0)
    {
        glUniform1i(pipe->locUAuthoredLightCount, gpu->authoredLightCount);
    }
    if (pipe->locUSceneLightCount >= 0)
    {
        glUniform1i(pipe->locUSceneLightCount, gpu->sceneLightCount);
    }
    if (gpu->sceneLightCount <= 0)
    {
        return;
    }
    if (pipe->locUSceneLightPosIntensity < 0 || pipe->locUSceneLightNormalKind < 0 ||
        pipe->locUSceneLightColorNormalize < 0 || pipe->locUSceneLightUAxisAngle < 0 || pipe->locUSceneLightVAxis < 0)
    {
        return;
    }

    float posInt[GPU_MAX_SCENE_LIGHTS][4] = { { 0 } };
    float normKind[GPU_MAX_SCENE_LIGHTS][4] = { { 0 } };
    float colorNorm[GPU_MAX_SCENE_LIGHTS][4] = { { 0 } };
    float uAngle[GPU_MAX_SCENE_LIGHTS][4] = { { 0 } };
    float vAxis[GPU_MAX_SCENE_LIGHTS][4] = { { 0 } };
    int n = gpu->sceneLightCount;
    if (n > GPU_MAX_SCENE_LIGHTS)
    {
        n = GPU_MAX_SCENE_LIGHTS;
    }

    for (int i = 0; i < n; i++)
    {
        const GpuLight* l = &gpu->sceneLights[i];
        posInt[i][0] = l->position[0];
        posInt[i][1] = l->position[1];
        posInt[i][2] = l->position[2];
        posInt[i][3] = l->intensity;
        normKind[i][0] = l->normal[0];
        normKind[i][1] = l->normal[1];
        normKind[i][2] = l->normal[2];
        normKind[i][3] = (float)l->kind;
        colorNorm[i][0] = l->color[0];
        colorNorm[i][1] = l->color[1];
        colorNorm[i][2] = l->color[2];
        colorNorm[i][3] = (float)l->normalize;
        uAngle[i][0] = l->uAxis[0];
        uAngle[i][1] = l->uAxis[1];
        uAngle[i][2] = l->uAxis[2];
        uAngle[i][3] = l->angleDeg;
        vAxis[i][0] = l->vAxis[0];
        vAxis[i][1] = l->vAxis[1];
        vAxis[i][2] = l->vAxis[2];
    }

    glUniform4fv(pipe->locUSceneLightPosIntensity, n, &posInt[0][0]);
    glUniform4fv(pipe->locUSceneLightNormalKind, n, &normKind[0][0]);
    glUniform4fv(pipe->locUSceneLightColorNormalize, n, &colorNorm[0][0]);
    glUniform4fv(pipe->locUSceneLightUAxisAngle, n, &uAngle[0][0]);
    glUniform4fv(pipe->locUSceneLightVAxis, n, &vAxis[0][0]);
}

/* A sampler2DShadow needs a texture with a DEPTH format AND a compare mode.
 * The 1x1 RGBA8 matDummyTex the pre-atlas path bound when count == 0 was
 * legal only while the shadow sampler was a plain sampler2D; binding it to a
 * shadow sampler is undefined behavior, so keep a dedicated one. */
static GLuint gpuShadowDummyTex(Gpu* gpu)
{
    if (gpu->shadowDummyTex)
    {
        return gpu->shadowDummyTex;
    }
    GLuint tex = 0;
    glGenTextures(1, &tex);
    if (!tex)
    {
        return 0;
    }
    const GLuint one = 0xFFFFFFFFu; /* farthest depth: everything reads lit */
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, 1, 1, 0, GL_DEPTH_COMPONENT, GL_UNSIGNED_INT, &one);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_REF_TO_TEXTURE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_FUNC, GL_LEQUAL);
    gpu->shadowDummyTex = tex;
    return tex;
}

static void gpuApplyShadowUniforms(Gpu* gpu, GpuPipeline pipe)
{
    if (!gpu || !pipe)
    {
        return;
    }
    int count = gpu->shadowCount;
    if (count < 0)
    {
        count = 0;
    }
    if (count > GPU_MAX_SHADOW_LIGHTS)
    {
        count = GPU_MAX_SHADOW_LIGHTS;
    }
    if (!gpu->shadowAtlasTex)
    {
        count = 0;
    }
    /* .w is one ATLAS texel now, not one map texel: the shader scales it into
     * tile-UV by the tile's own uvScale, so this stays right at every atlas
     * size. .y is dead -- the bias is per-light in the ShadowBlock record. */
    float texel = (gpu->shadowAtlasSize > 0) ? 1.0f / (float)gpu->shadowAtlasSize : 0.0f;
    /* Shadow strength 1.0, not the pre-atlas 0.85: a fully occluded point
     * receives NO direct light from that source, which is what the vulkan
     * raster reference's binary ray-query visibility does and what official
     * ovrtx shows. The 0.15 floor was compensating for a hard-edged binary
     * compare that the hardware PCF above now softens properly. */
    if (pipe->locUShadowParams >= 0)
    {
        glUniform4f(pipe->locUShadowParams, (float)count, 0.0f, 1.0f, texel);
    }
    /* The table is authoritative on its own -- gpuShadowClear resets every
     * entry to -1 -- so it uploads unconditionally rather than being gated on
     * count, and a light whose caster was dropped stops sampling immediately. */
    if (pipe->locUShadowLightToSlot >= 0)
    {
        glUniform1iv(pipe->locUShadowLightToSlot, GPU_MAX_SCENE_LIGHTS, gpu->shadowLightToSlot);
    }
    if (pipe->locUShadowAtlas >= 0)
    {
        glUniform1i(pipe->locUShadowAtlas, 10);
        glActiveTexture(GL_TEXTURE10);
        glBindTexture(GL_TEXTURE_2D, (count > 0) ? gpu->shadowAtlasTex : gpuShadowDummyTex(gpu));
    }
    if (count > 0 && gpu->shadowAtlasUbo)
    {
        glBindBufferBase(GL_UNIFORM_BUFFER, 2, gpu->shadowAtlasUbo);
    }
    /* The depth-only shadow pipeline's pass VP. Pushed on bind so a tile's
     * draws pick up whichever light gpuShadowBegin made active, which is
     * what lets every tile reuse ONE MeshBlock upload (mesh.model) instead of
     * re-uploading light-space MVPs per light per frame. */
    if (pipe->locUShadowPassVp >= 0)
    {
        int slot = gpu->shadowActiveSlot;
        float vpGl[16];
        if (slot >= 0 && slot < GPU_MAX_SHADOW_LIGHTS)
        {
            mat4RowMajorToGl(vpGl, gpu->shadowLights[slot].lightVP);
        }
        else
        {
            memset(vpGl, 0, sizeof(vpGl));
        }
        glUniformMatrix4fv(pipe->locUShadowPassVp, 1, GL_FALSE, vpGl);
    }
}

/* Bind the AO buffer + its strength for the material pass.
 *
 * Strength is forced to 0 whenever there is no texture to sample, so a frame
 * where the SSAO pass did not run (disabled, or it failed to compile) takes
 * the `ao` branch in the shader untouched rather than multiplying by whatever
 * unit 11 happens to hold. A white 1x1 is bound in that case for the same
 * reason gpuShadowDummyTex exists: some drivers fault on sampling an
 * unbound unit even when the result is dead. */
static void gpuApplySsaoUniforms(Gpu* gpu, GpuPipeline pipe)
{
    if (pipe->locUInvRenderSize >= 0)
    {
        glUniform2f(pipe->locUInvRenderSize, gpu->width > 0 ? 1.0f / (float)gpu->width : 0.0f,
                    gpu->height > 0 ? 1.0f / (float)gpu->height : 0.0f);
    }
    const int have = (gpu->ssaoBoundTex != 0);
    if (pipe->locUAoStrength >= 0)
    {
        glUniform1f(pipe->locUAoStrength, have ? gpu->ssaoStrength : 0.0f);
    }
    if (pipe->locUSsaoTex >= 0)
    {
        glUniform1i(pipe->locUSsaoTex, 11);
        glActiveTexture(GL_TEXTURE11);
        glBindTexture(GL_TEXTURE_2D, have ? gpu->ssaoBoundTex : gpuShadowDummyTex(gpu));
    }
}

void gpuCmdBindPipeline(Gpu* gpu, GpuPipeline pipe)
{
    if (!gpu || !pipe)
    {
        return;
    }
    gpu->currentPipeline = pipe;
    glUseProgram(pipe->program);
    if (pipe->locUTone >= 0)
    {
        glUniform4f(
            pipe->locUTone, gpu->toneExposureScale, gpu->toneSkyScale, gpu->toneWhitePoint, (float)gpu->toneFlags);
    }
    if (pipe->locUFallbackLighting >= 0)
    {
        glUniform1i(pipe->locUFallbackLighting, gpu->fallbackLighting ? 1 : 0);
    }
    if (pipe->locUEnvOwnsLighting >= 0)
    {
        glUniform1i(pipe->locUEnvOwnsLighting, gpu->envOwnsLighting ? 1 : 0);
    }
    if (pipe->locUEnvRotation >= 0)
    {
        glUniform1f(pipe->locUEnvRotation, gpu->envRotationDeg);
    }
    if (pipe->locUEnvIntensity >= 0)
    {
        glUniform1f(pipe->locUEnvIntensity, gpu->envIntensity);
    }
    if (pipe->locUSceneRadius >= 0)
    {
        glUniform1f(pipe->locUSceneRadius, gpu->sceneRadius);
    }
    gpuApplyLightUniforms(gpu, pipe);
    gpuApplyShadowUniforms(gpu, pipe);
    gpuApplySsaoUniforms(gpu, pipe);
    if (pipe->patchVertices > 0)
    {
        glPatchParameteri(GL_PATCH_VERTICES, pipe->patchVertices);
    }
}

void gpuCmdBindVertexBuffer(Gpu* gpu, GpuBuffer buf)
{
    if (!gpu || !buf)
    {
        return;
    }
    gpu->currentVb = buf;

    GpuPipeline pipe = gpu->currentPipeline;
    if (!pipe)
    {
        return;
    }

    glBindVertexArray(pipe->vao);
    glBindBuffer(GL_ARRAY_BUFFER, buf->glBuf);

    /* Set up vertex attributes */
    for (uint32_t i = 0; i < pipe->nattribs; i++)
    {
        glEnableVertexAttribArray(pipe->attribs[i].location);
        switch (pipe->attribs[i].format)
        {
        case ISAACSIM_LITE_GL_GPU_FORMAT_FLOAT3:
            glVertexAttribPointer(pipe->attribs[i].location, 3, GL_FLOAT, GL_FALSE, (GLsizei)pipe->vertexStride,
                                  (void*)(uintptr_t)pipe->attribs[i].offset);
            break;
        case ISAACSIM_LITE_GL_GPU_FORMAT_FLOAT2:
            glVertexAttribPointer(pipe->attribs[i].location, 2, GL_FLOAT, GL_FALSE, (GLsizei)pipe->vertexStride,
                                  (void*)(uintptr_t)pipe->attribs[i].offset);
            break;
        case ISAACSIM_LITE_GL_GPU_FORMAT_UINT:
            glVertexAttribIPointer(pipe->attribs[i].location, 1, GL_UNSIGNED_INT, (GLsizei)pipe->vertexStride,
                                   (void*)(uintptr_t)pipe->attribs[i].offset);
            break;
        case ISAACSIM_LITE_GL_GPU_FORMAT_FLOAT1:
            glVertexAttribPointer(pipe->attribs[i].location, 1, GL_FLOAT, GL_FALSE, (GLsizei)pipe->vertexStride,
                                  (void*)(uintptr_t)pipe->attribs[i].offset);
            break;
        case ISAACSIM_LITE_GL_GPU_FORMAT_SNORM16X4:
            glVertexAttribPointer(pipe->attribs[i].location, 4, GL_SHORT, GL_TRUE, (GLsizei)pipe->vertexStride,
                                  (void*)(uintptr_t)pipe->attribs[i].offset);
            break;
        case ISAACSIM_LITE_GL_GPU_FORMAT_UNORM8X4:
            glVertexAttribPointer(pipe->attribs[i].location, 4, GL_UNSIGNED_BYTE, GL_TRUE, (GLsizei)pipe->vertexStride,
                                  (void*)(uintptr_t)pipe->attribs[i].offset);
            break;
        }
    }
}

void gpuCmdBindIndexBuffer(Gpu* gpu, GpuBuffer buf)
{
    if (!gpu || !buf)
    {
        return;
    }
    gpu->currentIb = buf;
    /* Bind IB to the current VAO */
    if (gpu->currentPipeline)
    {
        glBindVertexArray(gpu->currentPipeline->vao);
    }
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, buf->glBuf);
}

void gpuCmdPushConstants(Gpu* gpu, const void* data, uint32_t size)
{
    /* Legacy API kept for compatibility. The OpenGL renderer no longer
     * routes per-mesh transform/color through `glUniform*` per draw —
     * see gpuAllocMeshBuffer + gpuCmdBindMeshBatch + gpuCmdSetEyePos
     * below. The shaders' loose mvp/model/color uniforms were replaced
     * by a MeshBlock UBO (binding=1) so this function is mostly a
     * no-op now. We still set u_eyePos here for the rare caller that
     * uses push_constants without the new API. */
    if (!gpu || !data || !gpu->currentPipeline)
    {
        return;
    }
    const GpuMeshPushConstants* pc = (const GpuMeshPushConstants*)data;
    GpuPipeline pipe = gpu->currentPipeline;
    if (pipe->locEyePos >= 0)
    {
        glUniform3fv(pipe->locEyePos, 1, pc->eyePos);
    }
    (void)size;
}

/* ---- Per-mesh data UBO ---- */

/* Query the slot stride and batch capacity once; both are fixed for a context. */
static void meshSlotLayout(Gpu* gpu)
{
    if (gpu->meshSlotStride > 0)
    {
        return;
    }
    GLint align = 256;
    glGetIntegerv(GL_UNIFORM_BUFFER_OFFSET_ALIGNMENT, &align);
    if (align < 1)
    {
        align = 256;
    }
    int dataSz = (int)sizeof(GpuMeshData);
    /* stride MUST be a multiple of the queried GL_UNIFORM_BUFFER_OFFSET_ALIGNMENT so every
     * per-mesh glBindBufferRange(offset = i*stride) is legally aligned. round_up(dataSz,
     * align) is already >= dataSz, so do NOT clamp align up to dataSz: that produced a
     * stride == dataSz that need not be a multiple of the hw alignment, and on ANGLE
     * (align 64, GpuMeshData then 160 bytes) gave stride 160 -> offsets 160,480,... are not
     * multiples of 64 -> ANGLE drops those binds and the mesh inherits a neighbour's model
     * matrix (the exploded-robot bug on Windows; Linux/NVIDIA desktop reports align 256). */
    gpu->meshSlotStride = (dataSz + align - 1) / align * align;

    /* A batched draw reads an std140 array of padded mesh structs, whose array stride
     * must equal the slot stride: a multiple of 16 bytes. Otherwise draw one mesh at a time. */
    GLint maxBlock = 16384;
    glGetIntegerv(GL_MAX_UNIFORM_BLOCK_SIZE, &maxBlock);
    int capacity = gpu->meshSlotStride % 16 == 0 ? (int)maxBlock / gpu->meshSlotStride : 1;
    /* Larger batches only shave draw calls that already cost little; keep the bound range modest. */
    capacity = capacity > GPU_MESH_BATCH_MAX ? GPU_MESH_BATCH_MAX : capacity;
    gpu->meshBatchCapacity = capacity < 1 ? 1 : capacity;
}

int gpuMeshSlotStride(Gpu* gpu)
{
    if (!gpu)
    {
        return 0;
    }
    meshSlotLayout(gpu);
    return gpu->meshSlotStride;
}

int gpuMeshBatchCapacity(Gpu* gpu)
{
    if (!gpu)
    {
        return 1;
    }
    meshSlotLayout(gpu);
    return gpu->meshBatchCapacity;
}

int gpuAllocMeshBuffer(Gpu* gpu, int nmeshes)
{
    if (!gpu || nmeshes <= 0)
    {
        return 0;
    }
    meshSlotLayout(gpu);
    const int stride = gpu->meshSlotStride;
    /* A batched draw binds a full batch of slots starting at its first mesh, so the
     * buffer keeps that many spare slots past the last mesh. */
    const int slots = nmeshes + gpu->meshBatchCapacity;

    if (gpu->meshUbo)
    {
        glDeleteBuffers(1, &gpu->meshUbo);
        gpu->meshUbo = 0;
    }
    glGenBuffers(1, &gpu->meshUbo);
    glBindBuffer(GL_UNIFORM_BUFFER, gpu->meshUbo);
    glBufferData(GL_UNIFORM_BUFFER, (GLsizeiptr)stride * (GLsizeiptr)slots, NULL, GL_DYNAMIC_DRAW);
    glBindBuffer(GL_UNIFORM_BUFFER, 0);

    gpu->meshStride = stride;
    gpu->meshCount = nmeshes;
    liteGlLog(ISAACSIM_LITE_GL_LOG_INFO, "gpu_gles", "mesh UBO %d bytes (stride=%d × %d meshes + %d batch slots)",
              stride * slots, stride, nmeshes, gpu->meshBatchCapacity);
    return 1;
}

void* gpuBeginMeshWrites(Gpu* gpu)
{
    if (!gpu || !gpu->meshUbo || gpu->meshCount <= 0)
    {
        return NULL;
    }
    glBindBuffer(GL_UNIFORM_BUFFER, gpu->meshUbo);
    /* INVALIDATE_BUFFER + UNSYNCHRONIZED → orphan + no GPU sync; the
     * driver gets a fresh storage handle so writes can land while last
     * frame's draws are still consuming the prior one. Standard AZDO
     * pattern; the matched Apple GL-on-Metal path we proved on the
     * material UBO. */
    void* p = glMapBufferRange(GL_UNIFORM_BUFFER, 0, (GLsizeiptr)gpu->meshStride * (GLsizeiptr)gpu->meshCount,
                               GL_MAP_WRITE_BIT | GL_MAP_INVALIDATE_BUFFER_BIT | GL_MAP_UNSYNCHRONIZED_BIT);
    return p;
}

int gpuMeshStride(Gpu* gpu)
{
    return gpu ? gpu->meshStride : 0;
}

void gpuEndMeshWrites(Gpu* gpu)
{
    if (!gpu || !gpu->meshUbo)
    {
        return;
    }
    glUnmapBuffer(GL_UNIFORM_BUFFER);
}

void gpuCmdBindMeshBatch(Gpu* gpu, int firstMesh)
{
    if (!gpu || !gpu->meshUbo || firstMesh < 0 || firstMesh >= gpu->meshCount)
    {
        return;
    }
    /* The batched shaders declare a full batch of slots, and GL requires the bound
     * range to cover the whole block; the spare slots allocated past the last mesh
     * keep this range inside the buffer for every first mesh. */
    GLintptr offset = (GLintptr)firstMesh * (GLintptr)gpu->meshStride;
#if defined(_WIN32)
    /* ANGLE (GL-on-Vulkan/D3D) workaround: a repeated glBindBufferRange to the SAME
     * buffer + indexed binding that changes ONLY the offset can be dropped, leaving the
     * previously-bound slice in place. The meshes then draw with the prior batch's (or the
     * ground's identity) model matrices and snap to the world origin -- a stray dark blob
     * on the floor. Resetting the indexed binding to 0 first forces the offset change to
     * take. Native desktop / Apple GL honour the offset change, so this is Windows-only.
     * Set ISAACSIM_LITE_GL_UBO_NOREBIND=1 to disable for comparison. */
    static int rebind = -1;
    if (rebind < 0)
    {
        const char* e = getenv("ISAACSIM_LITE_GL_UBO_NOREBIND");
        rebind = (e && e[0] == '1') ? 0 : 1;
    }
    if (rebind)
    {
        glBindBufferBase(GL_UNIFORM_BUFFER, 1, 0);
    }
#endif
    glBindBufferRange(
        GL_UNIFORM_BUFFER, 1, gpu->meshUbo, offset, (GLsizeiptr)gpu->meshStride * (GLsizeiptr)gpu->meshBatchCapacity);
}

void gpuCmdDrawIndexedBatch(Gpu* gpu, uint32_t indexCount, uint32_t meshCount)
{
    if (!gpu || indexCount == 0 || meshCount == 0)
    {
        return;
    }
    GLenum prim =
        (gpu->currentPipeline && gpu->currentPipeline->primitive) ? gpu->currentPipeline->primitive : GL_TRIANGLES;
    /* GL draws instances in order, so a batch rasterizes exactly like the same meshes drawn one by one. */
    glDrawElementsInstanced(prim, (GLsizei)indexCount, GL_UNSIGNED_INT, NULL, (GLsizei)meshCount);
}

void gpuCmdSetEyePos(Gpu* gpu, const float eye[3])
{
    if (!gpu || !gpu->currentPipeline || !eye)
    {
        return;
    }
    if (gpu->currentPipeline->locEyePos >= 0)
    {
        glUniform3fv(gpu->currentPipeline->locEyePos, 1, eye);
    }
}

void gpuCmdSetViewProj(Gpu* gpu, const float view16[16], const float proj16[16])
{
    if (!gpu || !gpu->currentPipeline || !view16 || !proj16)
    {
        return;
    }
    GpuPipeline pipe = gpu->currentPipeline;
    /* Caller passes row-major bytes for the same column-vector math matrices
     * used by mesh UBOs. Convert explicitly because GLES forbids GL_TRUE. */
    float viewGl[16], projGl[16];
    mat4RowMajorToGl(viewGl, view16);
    mat4RowMajorToGl(projGl, proj16);
    if (pipe->locUView >= 0)
    {
        glUniformMatrix4fv(pipe->locUView, 1, GL_FALSE, viewGl);
    }
    if (pipe->locUProj >= 0)
    {
        glUniformMatrix4fv(pipe->locUProj, 1, GL_FALSE, projGl);
    }
    /* Also push viewport size for curve TCS screen-space LOD. */
    if (pipe->locScreenSize >= 0)
    {
        glUniform2f(pipe->locScreenSize, (float)gpu->width, (float)gpu->height);
    }
}

void gpuCmdSetBasisId(Gpu* gpu, int basisId)
{
    if (!gpu || !gpu->currentPipeline)
    {
        return;
    }
    if (gpu->currentPipeline->locUBasisId >= 0)
    {
        glUniform1i(gpu->currentPipeline->locUBasisId, basisId);
    }
}

void gpuSetToneMapping(Gpu* gpu, float exposureScale, float skyScale, float whitePointScale, uint32_t flags)
{
    if (!gpu)
    {
        return;
    }
    if (!(exposureScale > 0.0f) || !isfinite(exposureScale))
    {
        exposureScale = 1.0f;
    }
    if (!(skyScale > 0.0f) || !isfinite(skyScale))
    {
        skyScale = exposureScale;
    }
    if (!(whitePointScale > 0.0f) || !isfinite(whitePointScale))
    {
        whitePointScale = 1.0f;
    }
    gpu->toneExposureScale = exposureScale;
    gpu->toneSkyScale = skyScale;
    gpu->toneWhitePoint = whitePointScale;
    gpu->toneFlags = flags;
}

/* Pushed at pipeline-bind time only, with no immediate-update path: unlike
 * gpuSetFallbackLighting this is never called mid-frame -- the driver
 * resolves the environment once, before it binds anything. */
void gpuSetEnvironmentRotation(Gpu* gpu, float degrees)
{
    if (!gpu)
    {
        return;
    }
    gpu->envRotationDeg = degrees;
}

void gpuSetEnvironmentOwnsLighting(Gpu* gpu, int owns)
{
    if (!gpu)
    {
        return;
    }
    gpu->envOwnsLighting = owns ? 1 : 0;
}

void gpuSetFallbackLighting(Gpu* gpu, int enabled)
{
    if (!gpu)
    {
        return;
    }
    gpu->fallbackLighting = enabled ? 1 : 0;
    /* currentPipeline is a logical cache.  In the adopted-context path the
     * actual GL program is restored to the embedder after every frame, so only
     * preserve the immediate-update behavior when that program is truly
     * bound.  gpuCmdBindPipeline() always uploads the cached value later. */
    if (gpu->currentPipeline && gpu->currentPipeline->locUFallbackLighting >= 0)
    {
        GLint currentProgram = 0;
        glGetIntegerv(GL_CURRENT_PROGRAM, &currentProgram);
        if ((GLuint)currentProgram == gpu->currentPipeline->program)
        {
            glUniform1i(gpu->currentPipeline->locUFallbackLighting, gpu->fallbackLighting);
        }
    }
}

void gpuSetAuthoredLightCount(Gpu* gpu, int nlights)
{
    if (!gpu)
    {
        return;
    }
    if (nlights < 0)
    {
        nlights = 0;
    }
    gpu->authoredLightCount = nlights;
    if (gpu->currentPipeline && gpu->currentPipeline->locUAuthoredLightCount >= 0)
    {
        GLint currentProgram = 0;
        glGetIntegerv(GL_CURRENT_PROGRAM, &currentProgram);
        if ((GLuint)currentProgram == gpu->currentPipeline->program)
        {
            glUniform1i(gpu->currentPipeline->locUAuthoredLightCount, gpu->authoredLightCount);
        }
    }
}

int gpuUploadLights(Gpu* gpu, const GpuLight* lights, int nlights)
{
    if (!gpu)
    {
        return 0;
    }
    if (nlights < 0)
    {
        nlights = 0;
    }
    int n = nlights;
    if (n > GPU_MAX_SCENE_LIGHTS)
    {
        liteGlLog(ISAACSIM_LITE_GL_LOG_WARN, "gpu_gles", "truncating %d scene lights to %d OpenGL uniforms", nlights,
                  GPU_MAX_SCENE_LIGHTS);
        n = GPU_MAX_SCENE_LIGHTS;
    }
    memset(gpu->sceneLights, 0, sizeof(gpu->sceneLights));
    if (lights && n > 0)
    {
        memcpy(gpu->sceneLights, lights, (size_t)n * sizeof(GpuLight));
    }
    gpu->sceneLightCount = n;
    if (gpu->currentPipeline)
    {
        GLint currentProgram = 0;
        glGetIntegerv(GL_CURRENT_PROGRAM, &currentProgram);
        if ((GLuint)currentProgram == gpu->currentPipeline->program)
        {
            gpuApplyLightUniforms(gpu, gpu->currentPipeline);
        }
    }
    return 1;
}

/* Lazily create (or grow) the shared depth atlas + its FBO and UBO.
 * `slots` is how many tiles this frame needs; the atlas is the smallest
 * square of whole tiles that holds them, capped at GPU_SHADOW_ATLAS_MAX and
 * at GL_MAX_TEXTURE_SIZE. It never shrinks -- a scene that oscillates between
 * one and two casters would otherwise reallocate a 67 MB texture per frame. */
static int gpuShadowEnsureAtlas(Gpu* gpu, int slots)
{
    if (slots < 1)
    {
        slots = 1;
    }
    if (slots > GPU_MAX_SHADOW_LIGHTS)
    {
        slots = GPU_MAX_SHADOW_LIGHTS;
    }
    int tpr = 1;
    while (tpr * tpr < slots)
    {
        tpr++;
    }

    int want = tpr * GPU_SHADOW_TILE_SIZE;
    GLint maxTex = 0;
    glGetIntegerv(GL_MAX_TEXTURE_SIZE, &maxTex);
    if (maxTex > 0 && want > maxTex)
    {
        want = maxTex;
    }
    if (want > GPU_SHADOW_ATLAS_MAX)
    {
        want = GPU_SHADOW_ATLAS_MAX;
    }
    if (want < gpu->shadowAtlasSize)
    {
        want = gpu->shadowAtlasSize;
    }

    if (gpu->shadowAtlasTex && gpu->shadowAtlasSize == want && gpu->shadowFbo && gpu->shadowAtlasUbo)
    {
        return 1;
    }

    if (gpu->shadowAtlasTex && gpu->shadowAtlasSize != want)
    {
        glDeleteTextures(1, &gpu->shadowAtlasTex);
        gpu->shadowAtlasTex = 0;
    }
    if (!gpu->shadowAtlasTex)
    {
        glGenTextures(1, &gpu->shadowAtlasTex);
        glBindTexture(GL_TEXTURE_2D, gpu->shadowAtlasTex);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, want, want, 0, GL_DEPTH_COMPONENT, GL_UNSIGNED_INT, NULL);
        /* GL_LINEAR + COMPARE_REF_TO_TEXTURE is what makes each of the
         * shader's 9 taps a BILINEAR depth comparison done in the TMU -- a
         * 4x4-quality kernel for 9 fetches, free. The pre-atlas map was
         * NEAREST with no compare mode and the shader did 9 binary compares
         * in ALU, which is where the stair-stepped penumbra came from. */
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_REF_TO_TEXTURE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_FUNC, GL_LEQUAL);
    }
    gpu->shadowAtlasSize = want;
    gpu->shadowTileSize = GPU_SHADOW_TILE_SIZE;
    gpu->shadowTilesPerRow = want / GPU_SHADOW_TILE_SIZE;
    if (gpu->shadowTilesPerRow < 1)
    {
        /* A driver whose GL_MAX_TEXTURE_SIZE is below one tile: fall back to
         * a single tile the size of the whole atlas rather than dividing by
         * zero and writing tiles outside the texture. */
        gpu->shadowTileSize = want;
        gpu->shadowTilesPerRow = 1;
    }

    if (!gpu->shadowFbo)
    {
        glGenFramebuffers(1, &gpu->shadowFbo);
    }
    glBindFramebuffer(GL_FRAMEBUFFER, gpu->shadowFbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, gpu->shadowAtlasTex, 0);
#ifdef NUSD_DESKTOP_GL
    /* Depth-only FBO: desktop GL needs NONE draw/read buffers to call it
     * complete with no color attachment; GLES is complete as-is. */
    glDrawBuffer(GL_NONE);
    glReadBuffer(GL_NONE);
#endif
    GLenum status = glCheckFramebufferStatus(GL_FRAMEBUFFER);
    glBindFramebuffer(GL_FRAMEBUFFER, (GLuint)gpu->shadowSavedFbo);
    if (status != GL_FRAMEBUFFER_COMPLETE)
    {
        liteGlLog(ISAACSIM_LITE_GL_LOG_ERROR, "gpu_gles", "shadow atlas framebuffer incomplete: 0x%x", (unsigned)status);
        return 0;
    }
    if (!gpu->shadowAtlasUbo)
    {
        glGenBuffers(1, &gpu->shadowAtlasUbo);
        glBindBuffer(GL_UNIFORM_BUFFER, gpu->shadowAtlasUbo);
        glBufferData(GL_UNIFORM_BUFFER, (GLsizeiptr)sizeof(gpu->shadowLights), NULL, GL_DYNAMIC_DRAW);
        glBindBuffer(GL_UNIFORM_BUFFER, 0);
    }
    /* The atlas is the largest single allocation this backend makes on a
     * shadowed frame, and it is demand-sized -- say so, once per (re)alloc,
     * so a VRAM surprise is attributable instead of mysterious. */
    liteGlLog(ISAACSIM_LITE_GL_LOG_INFO, "gpu_gles", "shadow atlas %dx%d (%d x %d-px tiles, %d slots, %.1f MB)", want,
              want, gpu->shadowTilesPerRow, gpu->shadowTileSize, gpu->shadowTilesPerRow * gpu->shadowTilesPerRow,
              (double)want * want * 4.0 / (1024.0 * 1024.0));
    return 1;
}

int gpuShadowBegin(Gpu* gpu, int slot, int slotCount, const float lightVp[16], int lightIndex, float depthBias)
{
    if (!gpu || !lightVp)
    {
        return 0;
    }
    if (slot < 0 || slot >= GPU_MAX_SHADOW_LIGHTS)
    {
        return 0;
    }
    if (lightIndex < 0 || lightIndex >= GPU_MAX_SCENE_LIGHTS)
    {
        return 0;
    }
    /* Remember the render target bound before diverting to the shadow FBO so
     * gpuShadowEnd can restore it. Hardcoding FB 0 only works when FB 0 is the
     * real target (a window); a headless offscreen FBO would otherwise lose the
     * entire main pass to the windowless zero-size default framebuffer. Guard
     * against clobbering when a prior shadow slot is still bound. */
    {
        GLint cur = 0;
        glGetIntegerv(GL_FRAMEBUFFER_BINDING, &cur);
        if ((GLuint)cur != gpu->shadowFbo)
        {
            gpu->shadowSavedFbo = cur;
        }
    }
    if (slot == 0)
    {
        gpuShadowClear(gpu);
    }
    if (!gpuShadowEnsureAtlas(gpu, (slot == 0) ? slotCount : slot + 1))
    {
        return 0;
    }

    const int tile = gpu->shadowTileSize;
    const int tpr = gpu->shadowTilesPerRow;
    if (slot >= tpr * tpr)
    {
        return 0; /* atlas too small for this slot */
    }
    const int tx = slot % tpr, ty = slot / tpr;
    const int ox = tx * tile, oy = ty * tile;

    glBindFramebuffer(GL_FRAMEBUFFER, gpu->shadowFbo);
    if (slot == 0)
    {
        /* Clear the WHOLE atlas ONCE, scissor DISABLED: glClear ignores
         * glViewport but obeys glScissor, so clearing per tile (or with the
         * scissor still on from a previous tile) would wipe earlier tiles. */
        glDisable(GL_SCISSOR_TEST);
        glViewport(0, 0, gpu->shadowAtlasSize, gpu->shadowAtlasSize);
        glColorMask(GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
        glDepthMask(GL_TRUE);
        glClear(GL_DEPTH_BUFFER_BIT);
    }

    /* This slot's atlas record. uvScaleOffset places the tile: scale 1/tpr,
     * offset (tx, ty)/tpr. bias is already in window-depth units. */
    GpuShadowLight* s = &gpu->shadowLights[slot];
    memcpy(s->lightVP, lightVp, sizeof(s->lightVP));
    s->uvScaleOffset[0] = s->uvScaleOffset[1] = 1.0f / (float)tpr;
    s->uvScaleOffset[2] = (float)tx / (float)tpr;
    s->uvScaleOffset[3] = (float)ty / (float)tpr;
    s->bias[0] = (depthBias > 0.0f) ? depthBias : 0.0f;
    s->bias[1] = s->bias[2] = s->bias[3] = 0.0f;
    gpu->shadowLightToSlot[lightIndex] = slot;

    /* Confine depth writes AND polygon offset to this tile with the scissor. */
    glViewport(ox, oy, tile, tile);
    glEnable(GL_SCISSOR_TEST);
    glScissor(ox, oy, tile, tile);
    glColorMask(GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
    glEnable(GL_DEPTH_TEST);
    glDepthMask(GL_TRUE);
    glDepthFunc(GL_LEQUAL);
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(2.0f, 4.0f);
    gpu->shadowActiveSlot = slot;
    /* The pass VP must reach an ALREADY-bound shadow pipeline too: tiles after
     * the first call begin() without rebinding, and without this they would
     * re-render slot 0's frustum into slot 1's tile. */
    if (gpu->currentPipeline && gpu->currentPipeline->locUShadowPassVp >= 0)
    {
        GLint currentProgram = 0;
        glGetIntegerv(GL_CURRENT_PROGRAM, &currentProgram);
        if ((GLuint)currentProgram == gpu->currentPipeline->program)
        {
            float vpGl[16];
            mat4RowMajorToGl(vpGl, s->lightVP);
            glUniformMatrix4fv(gpu->currentPipeline->locUShadowPassVp, 1, GL_FALSE, vpGl);
        }
    }
    return 1;
}

void gpuShadowEnd(Gpu* gpu)
{
    if (!gpu)
    {
        return;
    }
    glDisable(GL_POLYGON_OFFSET_FILL);
    glDisable(GL_SCISSOR_TEST);
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    int slot = gpu->shadowActiveSlot;
    if (slot >= 0 && slot < GPU_MAX_SHADOW_LIGHTS)
    {
        if (gpu->shadowCount < slot + 1)
        {
            gpu->shadowCount = slot + 1;
        }
        /* Upload just this slot's 96 bytes into the std140 ShadowBlock. */
        if (gpu->shadowAtlasUbo)
        {
            glBindBuffer(GL_UNIFORM_BUFFER, gpu->shadowAtlasUbo);
            glBufferSubData(GL_UNIFORM_BUFFER, (GLintptr)(slot * (int)sizeof(GpuShadowLight)), sizeof(GpuShadowLight),
                            &gpu->shadowLights[slot]);
            glBindBuffer(GL_UNIFORM_BUFFER, 0);
        }
    }
    glBindFramebuffer(GL_FRAMEBUFFER, (GLuint)gpu->shadowSavedFbo);
    glViewport(0, 0, gpu->width, gpu->height);
    gpu->shadowActiveSlot = -1;
}

void gpuShadowClear(Gpu* gpu)
{
    if (!gpu)
    {
        return;
    }
    gpu->shadowCount = 0;
    gpu->shadowActiveSlot = -1;
    for (int i = 0; i < GPU_MAX_SCENE_LIGHTS; i++)
    {
        gpu->shadowLightToSlot[i] = -1;
    }
    memset(gpu->shadowLights, 0, sizeof(gpu->shadowLights));
    /* Clearing is observable state, just like uploading an empty light list.
     * Refresh the active material program immediately when possible; callers
     * must not depend on a later pipeline bind to stop sampling an old map. */
    if (gpu->currentPipeline)
    {
        GLint currentProgram = 0;
        glGetIntegerv(GL_CURRENT_PROGRAM, &currentProgram);
        if ((GLuint)currentProgram == gpu->currentPipeline->program)
        {
            gpuApplyShadowUniforms(gpu, gpu->currentPipeline);
        }
    }
}

void gpuCmdDraw(Gpu* gpu, uint32_t vertexCount, uint32_t firstVertex)
{
    if (!gpu)
    {
        return;
    }
    GLenum prim =
        (gpu->currentPipeline && gpu->currentPipeline->primitive) ? gpu->currentPipeline->primitive : GL_TRIANGLES;
    glDrawArrays(prim, (GLint)firstVertex, (GLsizei)vertexCount);
}

void gpuCmdDrawIndexedTyped(Gpu* gpu, uint32_t indexCount, uint64_t indexByteOffset, int32_t vertexOffset, int indexTypeBits)
{
    if (!gpu)
    {
        return;
    }
    GLenum prim =
        (gpu->currentPipeline && gpu->currentPipeline->primitive) ? gpu->currentPipeline->primitive : GL_TRIANGLES;
    GLenum type = (indexTypeBits == 16) ? GL_UNSIGNED_SHORT : GL_UNSIGNED_INT;
    glDrawElementsBaseVertex(prim, (GLsizei)indexCount, type, (void*)(uintptr_t)indexByteOffset, (GLint)vertexOffset);
}

void gpuUploadInstanceTransforms(Gpu* gpu, const float* matrices16, uint32_t count)
{
    if (!gpu)
    {
        return;
    }
    if (gpu->instanceVbo)
    {
        glDeleteBuffers(1, &gpu->instanceVbo);
        gpu->instanceVbo = 0;
    }
    gpu->instanceCount = 0;
    if (!matrices16 || count == 0)
    {
        return;
    }
    glGenBuffers(1, &gpu->instanceVbo);
    glBindBuffer(GL_ARRAY_BUFFER, gpu->instanceVbo);
    glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)count * 16 * sizeof(float), matrices16, GL_STATIC_DRAW);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    gpu->instanceCount = count;
}

void gpuCmdDrawInstanced(Gpu* gpu, uint32_t indexCount, uint32_t firstIndex, uint32_t instanceCount, uint32_t firstInstance)
{
    if (!gpu || !gpu->instanceVbo || instanceCount == 0 || indexCount == 0)
    {
        return;
    }
    GpuPipeline pipe = gpu->currentPipeline;
    if (pipe)
    {
        glBindVertexArray(pipe->vao);
    }
    /* Per-instance world matrix as 4 vec4 columns at locations 6-9, divisor 1.
     * GLES 3.2 has no baseInstance, so select the batch's slice via the
     * attribute pointer offset (firstInstance * 64 bytes). */
    glBindBuffer(GL_ARRAY_BUFFER, gpu->instanceVbo);
    const GLsizei istride = 16 * (GLsizei)sizeof(float);
    const size_t base = (size_t)firstInstance * (size_t)istride;
    for (int c = 0; c < 4; c++)
    {
        GLuint loc = (GLuint)(6 + c);
        glEnableVertexAttribArray(loc);
        glVertexAttribPointer(loc, 4, GL_FLOAT, GL_FALSE, istride, (void*)(base + (size_t)c * 4 * sizeof(float)));
        glVertexAttribDivisor(loc, 1);
    }
    GLenum prim = (pipe && pipe->primitive) ? pipe->primitive : GL_TRIANGLES;
    glDrawElementsInstanced(prim, (GLsizei)indexCount, GL_UNSIGNED_INT,
                            (void*)(uintptr_t)((size_t)firstIndex * sizeof(uint32_t)), (GLsizei)instanceCount);
}

/* ---- Materials ---- */

int gpuUploadMaterials(
    Gpu* gpu, const GpuMaterialParams* materials, int nmaterials, const GpuTextureData* textures, int ntextures)
{
    if (!gpu)
    {
        return 0;
    }

    /* New storage and texture names invalidate both material binding caches. */
    gpu->lastBoundMaterial = -1;
    memset(gpu->lastBoundTex, 0, sizeof(gpu->lastBoundTex));

    /* Store material params on CPU (uploaded per-draw as UBO) */
    gpu->matParams = (GpuMaterialParams*)malloc((size_t)nmaterials * sizeof(GpuMaterialParams));
    if (!gpu->matParams)
    {
        return 0;
    }
    memcpy(gpu->matParams, materials, (size_t)nmaterials * sizeof(GpuMaterialParams));
    gpu->matCount = nmaterials;

    /* One big UBO containing every material laid out at slice strides
     * aligned to UNIFORM_BUFFER_OFFSET_ALIGNMENT (256 bytes on macOS).
     * Per-draw cost becomes a `glBindBufferRange` (cheap) instead of a
     * `glBufferSubData` (~65 μs each on Apple's GL-on-Metal). */
    GLint align = 256;
    glGetIntegerv(GL_UNIFORM_BUFFER_OFFSET_ALIGNMENT, &align);
    if (align < 1)
    {
        align = 256;
    }
    /* round the struct size up to the offset alignment (always >= the struct size); do NOT
     * clamp align up to the struct size or the stride stops being a multiple of the hw
     * alignment and the per-material bind is dropped on ANGLE -- see gpuAllocMeshBuffer. */
    int paramSz = (int)sizeof(GpuMaterialParams);
    int stride = (paramSz + align - 1) / align * align;
    gpu->matStride = stride;

    GLsizeiptr total = (GLsizeiptr)stride * (GLsizeiptr)nmaterials;
    unsigned char* packed = (unsigned char*)calloc(1, (size_t)total);
    if (!packed)
    {
        free(gpu->matParams);
        gpu->matParams = NULL;
        gpu->matCount = 0;
        return 0;
    }
    for (int i = 0; i < nmaterials; i++)
    {
        memcpy(packed + (size_t)i * (size_t)stride, &materials[i], (size_t)paramSz);
    }
    glGenBuffers(1, &gpu->matUbo);
    glBindBuffer(GL_UNIFORM_BUFFER, gpu->matUbo);
    glBufferData(GL_UNIFORM_BUFFER, total, packed, GL_STATIC_DRAW);
    glBindBuffer(GL_UNIFORM_BUFFER, 0);
    free(packed);
    liteGlLog(ISAACSIM_LITE_GL_LOG_INFO, "gpu_gles", "material UBO %lld bytes (stride=%d × %d materials, align=%d)",
              (long long)total, stride, nmaterials, (int)align);

    /* Create 1x1 white dummy texture */
    unsigned char white[4] = { 255, 255, 255, 255 };
    glGenTextures(1, &gpu->matDummyTex);
    glBindTexture(GL_TEXTURE_2D, gpu->matDummyTex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, white);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);

    /* Upload textures */
    if (ntextures > 0 && textures)
    {
        gpu->matTextures = (GLuint*)malloc((size_t)ntextures * sizeof(GLuint));
        if (!gpu->matTextures)
        {
            /* Roll back partial state so the caller sees a clean failure. */
            free(gpu->matParams);
            gpu->matParams = NULL;
            gpu->matCount = 0;
            glDeleteBuffers(1, &gpu->matUbo);
            gpu->matUbo = 0;
            glDeleteTextures(1, &gpu->matDummyTex);
            gpu->matDummyTex = 0;
            return 0;
        }
        glGenTextures(ntextures, gpu->matTextures);

/* Probe max supported anisotropy for this renderer's current context.
 * EXT_texture_filter_anisotropic
 * has been universally implemented since GLES 3.0 / GL 4.6, but the
 * enum lives in an extension header and is not in the GLES core
 * tokens we've pulled in — define it locally if missing. */
#ifndef GL_TEXTURE_MAX_ANISOTROPY_EXT
#    define GL_TEXTURE_MAX_ANISOTROPY_EXT 0x84FE
#endif
#ifndef GL_MAX_TEXTURE_MAX_ANISOTROPY_EXT
#    define GL_MAX_TEXTURE_MAX_ANISOTROPY_EXT 0x84FF
#endif
        GLfloat maxAniso = 1.0f;
        glGetFloatv(GL_MAX_TEXTURE_MAX_ANISOTROPY_EXT, &maxAniso);
        if (maxAniso < 1.0f)
        {
            maxAniso = 1.0f; /* not supported */
        }
        GLfloat aniso = maxAniso > 16.0f ? 16.0f : maxAniso; /* match vulkan */

        for (int i = 0; i < ntextures; i++)
        {
            glBindTexture(GL_TEXTURE_2D, gpu->matTextures[i]);
            /* sRGB internal format for color textures (diffuse, emissive,
             * opacity); linear RGBA8 for data textures (normal, roughness,
             * metallic, AO). Sampling sRGB data through a linear sampler
             * makes color textures look too dark / wrong gamma; sampling
             * linear data through sRGB corrupts normals + PBR. The
             * isSrgb flag is decided by vote across material slots
             * (see material.c); mirrors vulkan's classification. */
            GLint internalFmt = textures[i].isSrgb ? GL_SRGB8_ALPHA8 : GL_RGBA8;
            glTexImage2D(GL_TEXTURE_2D, 0, internalFmt, textures[i].width, textures[i].height, 0, GL_RGBA,
                         GL_UNSIGNED_BYTE, textures[i].pixels);
            glGenerateMipmap(GL_TEXTURE_2D);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
            if (aniso > 1.0f)
            {
                glTexParameterf(GL_TEXTURE_2D, GL_TEXTURE_MAX_ANISOTROPY_EXT, aniso);
            }

            gpu->allocatedBytes += (uint64_t)textures[i].width * (uint64_t)textures[i].height * 4;
        }
        gpu->matTexCount = ntextures;
    }

    glBindTexture(GL_TEXTURE_2D, 0);
    liteGlLog(ISAACSIM_LITE_GL_LOG_INFO, "gpu_gles", "uploaded %d materials, %d textures", nmaterials, ntextures);
    return 1;
}

/* Once-per-frame: bind UBO/IBL & set sampler→unit mappings + IBL uniforms
 * & last-bound-pipeline-wide uniforms. Caller invokes after binding the
 * material pipeline + buffers and BEFORE the per-mesh loop, so
 * `gpuCmdBindMaterial` can stay tight. */
void gpuCmdBeginMaterialPass(Gpu* gpu)
{
    if (!gpu || !gpu->currentPipeline)
    {
        return;
    }
    GpuPipeline pipe = gpu->currentPipeline;

    /* No glBindBufferBase here — gpuCmdBindMaterial uses
     * glBindBufferRange per draw to point at this material's slice of
     * the all-materials UBO. */

    if (!pipe->samplersAssigned)
    {
        if (pipe->locTexDiffuse >= 0)
        {
            glUniform1i(pipe->locTexDiffuse, 0);
        }
        if (pipe->locTexNormal >= 0)
        {
            glUniform1i(pipe->locTexNormal, 1);
        }
        if (pipe->locTexRoughness >= 0)
        {
            glUniform1i(pipe->locTexRoughness, 2);
        }
        if (pipe->locTexMetallic >= 0)
        {
            glUniform1i(pipe->locTexMetallic, 3);
        }
        if (pipe->locTexEmissive >= 0)
        {
            glUniform1i(pipe->locTexEmissive, 4);
        }
        if (pipe->locTexOcclusion >= 0)
        {
            glUniform1i(pipe->locTexOcclusion, 5);
        }
        if (pipe->locUEnvMap >= 0)
        {
            glUniform1i(pipe->locUEnvMap, 6);
        }
        if (pipe->locUBrdfLut >= 0)
        {
            glUniform1i(pipe->locUBrdfLut, 7);
        }
        if (pipe->locUIrrMap >= 0)
        {
            glUniform1i(pipe->locUIrrMap, 8);
        }
        if (pipe->locTexOpacity >= 0)
        {
            glUniform1i(pipe->locTexOpacity, 9);
        }
        /* Unit 10 only: the atlas collapsed the former shadowMap0/1 pair onto
         * one sampler, which frees unit 11 again. */
        if (pipe->locUShadowAtlas >= 0)
        {
            glUniform1i(pipe->locUShadowAtlas, 10);
        }
        if (pipe->locUSsaoTex >= 0)
        {
            glUniform1i(pipe->locUSsaoTex, 11);
        }
        pipe->samplersAssigned = 1;
    }

    if (pipe->locUDebugMode >= 0)
    {
        glUniform1i(pipe->locUDebugMode, gpu->debugMode);
    }

    if (gpu->hasIbl)
    {
        glActiveTexture(GL_TEXTURE6);
        glBindTexture(GL_TEXTURE_2D, gpu->envMap);
        glActiveTexture(GL_TEXTURE7);
        glBindTexture(GL_TEXTURE_2D, gpu->brdfLut);
        if (gpu->irrMap)
        {
            glActiveTexture(GL_TEXTURE8);
            glBindTexture(GL_TEXTURE_2D, gpu->irrMap);
        }
        if (pipe->locUEnvMipLevels >= 0)
        {
            glUniform1i(pipe->locUEnvMipLevels, gpu->envMipLevels);
        }
        if (pipe->locUHasIbl >= 0)
        {
            glUniform1i(pipe->locUHasIbl, 1);
        }
    }
    else if (pipe->locUHasIbl >= 0)
    {
        GLuint dummy = gpu->matDummyTex;
        glActiveTexture(GL_TEXTURE6);
        glBindTexture(GL_TEXTURE_2D, dummy);
        glActiveTexture(GL_TEXTURE7);
        glBindTexture(GL_TEXTURE_2D, dummy);
        glActiveTexture(GL_TEXTURE8);
        glBindTexture(GL_TEXTURE_2D, dummy);
        glUniform1i(pipe->locUHasIbl, 0);
    }
    gpuApplyShadowUniforms(gpu, pipe);
}

void gpuCmdBindMaterial(Gpu* gpu, int materialIndex)
{
    if (!gpu || !gpu->matParams || materialIndex < 0 || materialIndex >= gpu->matCount)
    {
        return;
    }

    /* Same material as last bind? Bail — the UBO + textures are still
     * correctly bound. Important when meshes are sorted by material:
     * runs of N same-material meshes collapse to one bind + N-1 cheap
     * cached calls. */
    if (gpu->lastBoundMaterial == materialIndex)
    {
        return;
    }
    const GpuMaterialParams* mat = &gpu->matParams[materialIndex];
    if (gpu->retainEquivalentMaterials && gpu->lastBoundMaterial >= 0 && gpu->lastBoundMaterial < gpu->matCount &&
        memcmp(mat, &gpu->matParams[gpu->lastBoundMaterial], sizeof(*mat)) == 0)
    {
        /* The currently bound slice has the same bytes and texture indices. Keep its binding while
         * tracking the requested logical slot; upload/replacement and frame start invalidate this cache. */
        gpu->lastBoundMaterial = materialIndex;
        return;
    }
    gpu->lastBoundMaterial = materialIndex;

    /* Bind the slice of the all-materials UBO that holds this material.
     * We pre-uploaded everything once at load time so per-draw cost is
     * a binding (essentially a few ints in driver state) instead of a
     * 200-byte glBufferSubData copy. On Apple's GL-on-Metal driver
     * subdata costs ~65 μs per call due to validation + staging — the
     * single biggest frame-time win we found, ~75 ms → ~3 ms / frame. */
    GLintptr offset = (GLintptr)materialIndex * (GLintptr)gpu->matStride;
    glBindBufferRange(GL_UNIFORM_BUFFER, 0, gpu->matUbo, offset, (GLsizeiptr)sizeof(GpuMaterialParams));
    (void)mat;

    /* Bind PBR textures to units 0-5: diffuse, normal, roughness, metallic,
     * emissive, occlusion. Skip slots that match the previously-bound
     * material — Apple's GL driver still validates state on every bind
     * even when the texture is unchanged, and most adjacent materials
     * in the warehouse share the same diffuse/normal/ORM. */
    for (int slot = 0; slot < 6; slot++)
    {
        GLuint tex = gpu->matDummyTex;
        int idx = mat->texIndices[slot];
        if (idx >= 0 && idx < gpu->matTexCount)
        {
            tex = gpu->matTextures[idx];
        }
        if (tex == gpu->lastBoundTex[slot])
        {
            continue;
        }
        glActiveTexture(GL_TEXTURE0 + (GLenum)slot);
        glBindTexture(GL_TEXTURE_2D, tex);
        gpu->lastBoundTex[slot] = tex;
    }

    /* Opacity texture on unit 9 (cached too). */
    GLuint opaTex = gpu->matDummyTex;
    int opaIdx = mat->texIndices[6]; /* eTextureOpacity */
    if (opaIdx >= 0 && opaIdx < gpu->matTexCount)
    {
        opaTex = gpu->matTextures[opaIdx];
    }
    if (opaTex != gpu->lastBoundTex[6])
    {
        glActiveTexture(GL_TEXTURE9);
        glBindTexture(GL_TEXTURE_2D, opaTex);
        gpu->lastBoundTex[6] = opaTex;
    }
}

void gpuCmdBindMaterials(Gpu* gpu)
{
    /* For compatibility — bind material 0 as default */
    if (gpu && gpu->matCount > 0)
    {
        gpuCmdBindMaterial(gpu, 0);
    }
}

int gpuReplaceMaterials(
    Gpu* gpu, const GpuMaterialParams* materials, int nmaterials, const GpuTextureData* textures, int ntextures)
{
    if (!gpu)
    {
        return 0;
    }
    /* Free exactly the material-owned resources gpuUploadMaterials will
     * recreate. Deliberately NOT gpuDestroyMaterials: that also drops the
     * mesh UBO, which belongs to the (unchanged) geometry. */
    if (gpu->matTextures)
    {
        glDeleteTextures(gpu->matTexCount, gpu->matTextures);
        free(gpu->matTextures);
        gpu->matTextures = NULL;
    }
    gpu->matTexCount = 0;
    if (gpu->matUbo)
    {
        glDeleteBuffers(1, &gpu->matUbo);
        gpu->matUbo = 0;
    }
    if (gpu->matDummyTex)
    {
        glDeleteTextures(1, &gpu->matDummyTex);
        gpu->matDummyTex = 0;
    }
    free(gpu->matParams);
    gpu->matParams = NULL;
    gpu->matCount = 0;
    return gpuUploadMaterials(gpu, materials, nmaterials, textures, ntextures);
}

void gpuDestroyMaterials(Gpu* gpu)
{
    if (!gpu)
    {
        return;
    }
    if (gpu->matTextures)
    {
        glDeleteTextures(gpu->matTexCount, gpu->matTextures);
        free(gpu->matTextures);
        gpu->matTextures = NULL;
    }
    if (gpu->matUbo)
    {
        glDeleteBuffers(1, &gpu->matUbo);
        gpu->matUbo = 0;
    }
    if (gpu->meshUbo)
    {
        glDeleteBuffers(1, &gpu->meshUbo);
        gpu->meshUbo = 0;
    }
    if (gpu->matDummyTex)
    {
        glDeleteTextures(1, &gpu->matDummyTex);
        gpu->matDummyTex = 0;
    }
    free(gpu->matParams);
    gpu->matParams = NULL;
    gpu->matCount = 0;
    gpu->matTexCount = 0;
    gpu->meshCount = 0;
    gpu->meshStride = 0;
}

/* ---- IBL Environment ---- */

/* SH3 projection of equirectangular environment map */
static void shProjectEnvironment(const float* rgbData, int w, int h, float shCoeffs[9][3])
{
    memset(shCoeffs, 0, 9 * 3 * sizeof(float));
    const float pi = 3.14159265358979323846f;
    for (int y = 0; y < h; y++)
    {
        float theta = pi * ((float)y + 0.5f) / (float)h;
        float sinTheta = sinf(theta), cosTheta = cosf(theta);
        float da = (2.0f * pi / (float)w) * (pi / (float)h) * sinTheta;
        for (int x = 0; x < w; x++)
        {
            float phi = 2.0f * pi * ((float)x + 0.5f) / (float)w;
            const float domeOffset = 340.0f / 360.0f;
            float phiAligned = phi - (0.5f + domeOffset) * 2.0f * pi;
            float dx = sinTheta * sinf(phiAligned);
            float dy = sinTheta * cosf(phiAligned);
            float dz = cosTheta;
            int idx = (y * w + x) * 3;
            float r = rgbData[idx + 0] * da, g = rgbData[idx + 1] * da, b = rgbData[idx + 2] * da;
            float shBasis[9];
            shBasis[0] = 0.282095f;
            shBasis[1] = 0.488603f * dy;
            shBasis[2] = 0.488603f * dz;
            shBasis[3] = 0.488603f * dx;
            shBasis[4] = 1.092548f * dx * dy;
            shBasis[5] = 1.092548f * dy * dz;
            shBasis[6] = 0.315392f * (3.0f * dz * dz - 1.0f);
            shBasis[7] = 1.092548f * dx * dz;
            shBasis[8] = 0.546274f * (dx * dx - dy * dy);
            for (int c = 0; c < 9; c++)
            {
                shCoeffs[c][0] += r * shBasis[c];
                shCoeffs[c][1] += g * shBasis[c];
                shCoeffs[c][2] += b * shBasis[c];
            }
        }
    }
}

/* Render cosine-convolved SH irradiance to equirectangular RGBA map */
static void shRenderIrradiance(const float* shCoeffs, float* rgbaOut, int w, int h)
{
    const float pi = 3.14159265358979323846f;
    const float c1 = 0.429043f, c2 = 0.511664f;
    const float c3 = 0.743125f, c4 = 0.886227f, c5 = 0.247708f;
    for (int y = 0; y < h; y++)
    {
        float theta = pi * ((float)y + 0.5f) / (float)h;
        float sinTheta = sinf(theta), cosTheta = cosf(theta);
        for (int x = 0; x < w; x++)
        {
            float phi = 2.0f * pi * ((float)x + 0.5f) / (float)w;
            const float domeOffset = 340.0f / 360.0f;
            float phiAligned = phi - (0.5f + domeOffset) * 2.0f * pi;
            float nx = sinTheta * sinf(phiAligned);
            float ny = sinTheta * cosf(phiAligned);
            float nz = cosTheta;
            int idx = (y * w + x) * 4;
            for (int ch = 0; ch < 3; ch++)
            {
                float l[9];
                for (int i = 0; i < 9; i++)
                {
                    l[i] = shCoeffs[i * 3 + ch];
                }
                float irr = c4 * l[0] + 2.0f * c2 * (l[1] * ny + l[2] * nz + l[3] * nx) +
                            2.0f * c1 * (l[4] * nx * ny + l[5] * ny * nz + l[7] * nx * nz) + c3 * l[6] * (nz * nz) -
                            c5 * l[6] + c1 * l[8] * (nx * nx - ny * ny);
                if (irr < 0.0f)
                {
                    irr = 0.0f;
                }
                rgbaOut[idx + ch] = irr;
            }
            rgbaOut[idx + 3] = 1.0f;
        }
    }
}

/*
 * Generate BRDF integration LUT on CPU using importance-sampled GGX.
 * Output: 128x128 RG16F texture where R=scale, G=bias for split-sum.
 */
static void generateBrdfLut(float* out, int size)
{
    for (int y = 0; y < size; y++)
    {
        float roughness = (float)(y + 0.5f) / (float)size;
        float a = roughness * roughness;
        float a2 = a * a;

        for (int x = 0; x < size; x++)
        {
            float ndotV = (float)(x + 0.5f) / (float)size;
            if (ndotV < 0.001f)
            {
                ndotV = 0.001f;
            }

            float v[3] = { sqrtf(1.0f - ndotV * ndotV), 0.0f, ndotV };
            float scale = 0.0f, bias = 0.0f;
            const int nSamples = 256;

            for (int i = 0; i < nSamples; i++)
            {
                /* Hammersley sequence */
                float xi1 = (float)i / (float)nSamples;
                unsigned int bits = (unsigned int)i;
                bits = (bits << 16u) | (bits >> 16u);
                bits = ((bits & 0x55555555u) << 1u) | ((bits & 0xAAAAAAAAu) >> 1u);
                bits = ((bits & 0x33333333u) << 2u) | ((bits & 0xCCCCCCCCu) >> 2u);
                bits = ((bits & 0x0F0F0F0Fu) << 4u) | ((bits & 0xF0F0F0F0u) >> 4u);
                bits = ((bits & 0x00FF00FFu) << 8u) | ((bits & 0xFF00FF00u) >> 8u);
                float xi2 = (float)bits * 2.3283064365386963e-10f;

                /* GGX importance sampling */
                float phi = 2.0f * 3.14159265f * xi1;
                float cosTheta = sqrtf((1.0f - xi2) / (1.0f + (a2 - 1.0f) * xi2));
                float sinTheta = sqrtf(1.0f - cosTheta * cosTheta);

                float h[3] = { cosf(phi) * sinTheta, sinf(phi) * sinTheta, cosTheta };

                /* Reflect V around H */
                float vdotH = v[0] * h[0] + v[1] * h[1] + v[2] * h[2];
                float l[3] = { 2.0f * vdotH * h[0] - v[0], 2.0f * vdotH * h[1] - v[1], 2.0f * vdotH * h[2] - v[2] };
                float ndotL = l[2];

                if (ndotL > 0.0f)
                {
                    float ndotH = h[2];
                    if (vdotH < 0.0f)
                    {
                        vdotH = 0.0f;
                    }

                    /* Smith G2 (height-correlated) */
                    float k = a / 2.0f;
                    float gV = ndotV / (ndotV * (1.0f - k) + k);
                    float gL = ndotL / (ndotL * (1.0f - k) + k);
                    float g = gV * gL;

                    float gVis = (g * vdotH) / (ndotH * ndotV);
                    float fc = powf(1.0f - vdotH, 5.0f);

                    scale += (1.0f - fc) * gVis;
                    bias += fc * gVis;
                }
            }

            scale /= (float)nSamples;
            bias /= (float)nSamples;

            int idx = (y * size + x) * 2;
            out[idx + 0] = scale;
            out[idx + 1] = bias;
        }
    }
}

int gpuLoadEnvironment(Gpu* gpu, const char* hdrPath)
{
    return gpuLoadEnvironmentIntensity(gpu, hdrPath, -1.0f);
}

void gpuSetSceneRadius(Gpu* gpu, float radius)
{
    if (!gpu)
    {
        return;
    }
    gpu->sceneRadius = (radius > 1e-3f) ? radius : ISAACSIM_LITE_GL_HAZE_REFERENCE_RADIUS;
}

/* Re-stamp the shader marker AFTER a load. Same sign convention as
 * envBuildFromRgb: >= 0 is the radiometric marker (+1.0, never the authored
 * number -- that is baked into the texels), < 0 keeps the legacy auto-exposed
 * marker whose magnitude is the caller's intensity. */
void gpuSetEnvironmentIntensity(Gpu* gpu, float intensity)
{
    if (!gpu)
    {
        return;
    }
    gpu->envIntensity = (intensity < 0.0f) ? intensity : 1.0f;
}

/* Shared environment build: SH-project `rgbData` (equirectangular, 3 floats
 * per texel), derive the irradiance map, upload the radiance map + BRDF LUT and
 * compile the background shader. Split out of gpuLoadEnvironmentIntensity so
 * a synthesized environment can reach the same machinery as a decoded HDR file;
 * the caller owns rgbData. `tint` (may be NULL) is UsdLux `inputs:color`,
 * multiplied in BEFORE the SH projection so the irradiance map carries it too.
 *
 * TWO texel conventions, selected by the SIGN of `intensity`, and the sign is
 * also what the shaders branch on through u_envIntensity:
 *
 *   intensity >= 0  RADIOMETRIC (an authored UsdLuxDomeLight). Texels carry
 *                   FINAL linear radiance in nits, hdr * inputs:color *
 *                   intensity * 2^exposure, and gpu->envIntensity degrades to
 *                   a +1.0 MARKER the shaders must not multiply by. Both the
 *                   surface ambient and the sky then go through the ONE shared
 *                   camera transform aces(nits * NU_CAMERA_EXPOSURE), so the
 *                   frame is exactly linear in the authored number at every
 *                   intensity.
 *   intensity <  0  LEGACY (the host liteGlSetEnvironment override). Keeps the
 *                   old pi/avgIrr auto-exposure and stores the negative
 *                   marker; |value| is the caller's intensity. Unchanged, and
 *                   deliberately so -- that lane's 4.5/2000 tone pair is
 *                   calibrated against exactly this normalization.
 *
 * Why the split is not optional: auto-exposure normalizes an environment to
 * unit average irradiance, which for a CONSTANT map is precisely a divide by
 * its own radiance -- it erases the intensity it is handed. Keeping intensity
 * as a live uniform instead (what lite.gl did) forces a per-source tone lift and
 * a nonlinear ramp: measured surface/sky consistency ratio under that scheme
 * was 634.9 at intensity 1, 0.98 at 900 and 0.74 at 5000, i.e. self-consistent
 * only in a narrow band around 900-1200. Under the bake it is 1.0 everywhere.
 *
 * Calibration evidence (official ovrtx 0.4, attach lane, 0.5-albedo Lambertian
 * plate fully open to a white dome, intensity swept 3..3000): official's
 * scene-linear response is 4.54e-4 per unit intensity and LINEAR across three
 * decades (4.29/4.26/4.62/4.55/4.55/4.54/4.58 e-4 at I=3/10/30/100/300/1000/
 * 3000). This model predicts kD*albedo*NU_CAMERA_EXPOSURE = 0.914*0.5*8.82e-4
 * = 4.03e-4 for the diffuse term alone, and the split-sum specular closes the
 * rest. */
static int envBuildFromRgb(Gpu* gpu, const float* rgbData, int w, int h, float intensity, const float tint[3])
{
    float tintRgb[3] = { 1.0f, 1.0f, 1.0f };
    if (tint)
    {
        /* Negative radiance is not a thing a light can emit. */
        tintRgb[0] = tint[0] > 0.0f ? tint[0] : 0.0f;
        tintRgb[1] = tint[1] > 0.0f ? tint[1] : 0.0f;
        tintRgb[2] = tint[2] > 0.0f ? tint[2] : 0.0f;
    }
    float* tinted = (float*)malloc((size_t)w * (size_t)h * 3 * sizeof(float));
    if (!tinted)
    {
        return 0;
    }
    for (int i = 0; i < w * h; i++)
    {
        tinted[i * 3 + 0] = rgbData[i * 3 + 0] * tintRgb[0];
        tinted[i * 3 + 1] = rgbData[i * 3 + 1] * tintRgb[1];
        tinted[i * 3 + 2] = rgbData[i * 3 + 2] * tintRgb[2];
    }

    /* Project environment to SH3 for irradiance map and auto-exposure */
    float shCoeffs[9][3];
    shProjectEnvironment(tinted, w, h, shCoeffs);

    const int radiometric = (intensity >= 0.0f);
    float envScale;
    if (radiometric)
    {
        envScale = intensity;
        gpu->envIntensity = 1.0f; /* marker only; shaders must not scale by it */
    }
    else
    {
        /* Auto-exposure from SH DC coefficient (matches Vulkan viewer).
         * SH band-0 DC = average irradiance * Y00 (0.282095).
         * avgIrr = DC / Y00 * (PI convolution factor 0.886227). */
        double avgLum = 0.2126 * shCoeffs[0][0] + 0.7152 * shCoeffs[0][1] + 0.0722 * shCoeffs[0][2];
        double avgIrr = 0.886227 * avgLum;
        envScale = (avgIrr > 0.001) ? (float)(3.14159265 / avgIrr) : 1.0f;
        if (envScale > 20.0f)
        {
            envScale = 20.0f;
        }
        gpu->envIntensity = intensity;
    }
    liteGlLog(ISAACSIM_LITE_GL_LOG_INFO, "gpu_gles", "env %dx%d %s: tint=(%.3f,%.3f,%.3f) texel-scale=%.4f marker=%.3f",
              w, h, radiometric ? "radiometric" : "auto-exposed", tintRgb[0], tintRgb[1], tintRgb[2], envScale,
              gpu->envIntensity);

    {
        const int irrW = 256, irrH = 128;
        float* irrData = (float*)malloc((size_t)irrW * irrH * 4 * sizeof(float));
        if (irrData)
        {
            shRenderIrradiance(&shCoeffs[0][0], irrData, irrW, irrH);
            /* Apply the texel scale (authored radiance for a radiometric dome,
             * auto-exposure otherwise). Clamp for half-float safety, mirroring
             * the Vulkan host: a 5000-nit dome times a bright HDR texel
             * overflows fp16 (max 65504) to +inf, and +inf propagates through
             * the whole irradiance map. */
            for (int i = 0; i < irrW * irrH; i++)
            {
                irrData[i * 4 + 0] = fminf(irrData[i * 4 + 0] * envScale, 60000.0f);
                irrData[i * 4 + 1] = fminf(irrData[i * 4 + 1] * envScale, 60000.0f);
                irrData[i * 4 + 2] = fminf(irrData[i * 4 + 2] * envScale, 60000.0f);
            }
            glGenTextures(1, &gpu->irrMap);
            glBindTexture(GL_TEXTURE_2D, gpu->irrMap);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, irrW, irrH, 0, GL_RGBA, GL_FLOAT, irrData);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
            free(irrData);
            liteGlLog(ISAACSIM_LITE_GL_LOG_INFO, "gpu_gles", "SH irradiance map generated (%dx%d)", irrW, irrH);
        }
    }

    /* Convert RGB float to RGBA float with the texel scale, half-float clamped
     * for the same reason as the irradiance map above. */
    float* rgbaData = (float*)malloc((size_t)w * (size_t)h * 4 * sizeof(float));
    if (!rgbaData)
    {
        free(tinted);
        return 0;
    }
    for (int i = 0; i < w * h; i++)
    {
        rgbaData[i * 4 + 0] = fminf(tinted[i * 3 + 0] * envScale, 60000.0f);
        rgbaData[i * 4 + 1] = fminf(tinted[i * 3 + 1] * envScale, 60000.0f);
        rgbaData[i * 4 + 2] = fminf(tinted[i * 3 + 2] * envScale, 60000.0f);
        rgbaData[i * 4 + 3] = 1.0f;
    }
    free(tinted);

    /* Upload as RGBA16F texture with mip chain */
    glGenTextures(1, &gpu->envMap);
    glBindTexture(GL_TEXTURE_2D, gpu->envMap);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, w, h, 0, GL_RGBA, GL_FLOAT, rgbaData);

    GLenum err = glGetError();
    if (err != GL_NO_ERROR)
    {
        liteGlLog(ISAACSIM_LITE_GL_LOG_WARN, "gpu_gles", "env map upload error 0x%x, falling back to RGBA8", err);
        /* Fallback: convert to RGBA8 */
        unsigned char* ldr = (unsigned char*)malloc((size_t)w * (size_t)h * 4);
        if (ldr)
        {
            for (int i = 0; i < w * h * 4; i++)
            {
                float v = rgbaData[i];
                /* Simple Reinhard tonemap for LDR fallback */
                v = v / (1.0f + v);
                ldr[i] = (unsigned char)(v * 255.0f + 0.5f);
            }
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, ldr);
            free(ldr);
        }
    }
    free(rgbaData);

    glGenerateMipmap(GL_TEXTURE_2D);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

    /* Count mip levels */
    int mips = 1;
    int mw = w, mh = h;
    while (mw > 1 || mh > 1)
    {
        mw /= 2;
        mh /= 2;
        mips++;
    }
    gpu->envMipLevels = mips;

    gpu->allocatedBytes += (uint64_t)w * (uint64_t)h * 8; /* RGBA16F = 8 bytes/pixel */

    /* Generate BRDF integration LUT (128x128 RG float) */
    const int lutSize = 128;
    float* lutData = (float*)malloc((size_t)lutSize * (size_t)lutSize * 2 * sizeof(float));
    if (!lutData)
    {
        return 0;
    }

    generateBrdfLut(lutData, lutSize);

    glGenTextures(1, &gpu->brdfLut);
    glBindTexture(GL_TEXTURE_2D, gpu->brdfLut);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RG16F, lutSize, lutSize, 0, GL_RG, GL_FLOAT, lutData);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

    gpu->allocatedBytes += (uint64_t)lutSize * (uint64_t)lutSize * 4;
    free(lutData);

    glBindTexture(GL_TEXTURE_2D, 0);
    gpu->hasIbl = 1;

    /* Compile env background shader for skybox rendering */
    {
        GLuint vs = compileShader(GL_VERTEX_SHADER, g_kEnvBgVertGles);
        GLuint fs = compileShader(GL_FRAGMENT_SHADER, g_kEnvBgFragGles);
        if (vs && fs)
        {
            gpu->envBgProgram = linkProgram(vs, fs);
            /* linkProgram owns both shaders on success and failure. */
            vs = fs = 0;
            if (gpu->envBgProgram)
            {
                glGenVertexArrays(1, &gpu->envBgVao);
                liteGlLog(ISAACSIM_LITE_GL_LOG_INFO, "gpu_gles", "env background shader compiled");
            }
        }
        if (vs)
        {
            glDeleteShader(vs);
        }
        if (fs)
        {
            glDeleteShader(fs);
        }
    }

    liteGlLog(ISAACSIM_LITE_GL_LOG_INFO, "gpu_gles", "IBL loaded (%d mip levels, 128x128 BRDF LUT)", mips);
    return 1;
}

int gpuLoadEnvironmentTintedIntensity(Gpu* gpu, const char* hdrPath, float intensity, const float tint[3])
{
    if (!gpu || !hdrPath)
    {
        return 0;
    }

    /* Load HDR image via stb_image */
    int w, h, channels;
    float* hdrData = stbi_loadf(hdrPath, &w, &h, &channels, 3);
    if (!hdrData)
    {
        liteGlLog(ISAACSIM_LITE_GL_LOG_ERROR, "gpu_gles", "failed to load HDR: %s", hdrPath);
        return 0;
    }
    liteGlLog(ISAACSIM_LITE_GL_LOG_INFO, "gpu_gles", "loading HDR environment %dx%d from %s", w, h, hdrPath);
    int ok = envBuildFromRgb(gpu, hdrData, w, h, intensity, tint);
    stbi_image_free(hdrData);
    return ok;
}

int gpuLoadEnvironmentIntensity(Gpu* gpu, const char* hdrPath, float intensity)
{
    return gpuLoadEnvironmentTintedIntensity(gpu, hdrPath, intensity, NULL);
}

int gpuLoadEnvironmentUniform(Gpu* gpu, const float rgb[3], float intensity)
{
    if (!gpu)
    {
        return 0;
    }
    /* 32x16 rather than 1x1: the equirect map is also the specular source, and
     * the shader samples it at textureLod(roughness * (mips-1)), so it needs a
     * real mip chain to sample. Every texel is the same color, so the only
     * cost is the SH projection's 512 iterations -- and 16 rows keep its
     * midpoint quadrature of sin(theta) within ~0.1% of the analytic 4*pi, so
     * the DC band lands on the true pi*radiance irradiance.
     *
     * The color rides in as the `tint` rather than being baked into the texels
     * here, so a textureless dome and a textured one take byte-identical code
     * paths through envBuildFromRgb -- including the clamp and the SH
     * projection order. */
    float px[32 * 16 * 3];
    for (int i = 0; i < 32 * 16 * 3; i++)
    {
        px[i] = 1.0f;
    }
    liteGlLog(ISAACSIM_LITE_GL_LOG_INFO, "gpu_gles", "uniform environment rgb=(%.3f,%.3f,%.3f) intensity=%.3f",
              rgb ? rgb[0] : 1.0f, rgb ? rgb[1] : 1.0f, rgb ? rgb[2] : 1.0f, intensity);
    return envBuildFromRgb(gpu, px, 32, 16, intensity, rgb);
}

void gpuDrawEnvBackground(Gpu* gpu, const float viewInv[16], const float projInv[16])
{
    if (!gpu || !gpu->hasIbl || !gpu->envBgProgram)
    {
        return;
    }

    GLboolean cullFace = glIsEnabled(GL_CULL_FACE);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);
    glDepthMask(GL_FALSE);

    glUseProgram(gpu->envBgProgram);
    glBindVertexArray(gpu->envBgVao);

    float viewInvGl[16], projInvGl[16];
    mat4RowMajorToGl(viewInvGl, viewInv);
    mat4RowMajorToGl(projInvGl, projInv);

    GLint loc = glGetUniformLocation(gpu->envBgProgram, "u_viewInv");
    if (loc >= 0)
    {
        glUniformMatrix4fv(loc, 1, GL_FALSE, viewInvGl);
    }

    loc = glGetUniformLocation(gpu->envBgProgram, "u_projInv");
    if (loc >= 0)
    {
        glUniformMatrix4fv(loc, 1, GL_FALSE, projInvGl);
    }

    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, gpu->envMap);
    loc = glGetUniformLocation(gpu->envBgProgram, "u_envMap");
    if (loc >= 0)
    {
        glUniform1i(loc, 0);
    }

    loc = glGetUniformLocation(gpu->envBgProgram, "u_envMipLevels");
    if (loc >= 0)
    {
        glUniform1i(loc, gpu->envMipLevels);
    }

    loc = glGetUniformLocation(gpu->envBgProgram, "u_tone");
    if (loc >= 0)
    {
        glUniform4f(loc, gpu->toneExposureScale, gpu->toneSkyScale, gpu->toneWhitePoint, (float)gpu->toneFlags);
    }

    loc = glGetUniformLocation(gpu->envBgProgram, "u_envIntensity");
    if (loc >= 0)
    {
        glUniform1f(loc, gpu->envIntensity);
    }

    /* Must match the surface shader's envMapUV exactly, or the visible sky
     * and the sky the surfaces are lit by rotate apart. */
    loc = glGetUniformLocation(gpu->envBgProgram, "u_envRotation");
    if (loc >= 0)
    {
        glUniform1f(loc, gpu->envRotationDeg);
    }

    glDrawArrays(GL_TRIANGLES, 0, 3);

    /* Restore state for geometry rendering */
    glDepthMask(GL_TRUE);
    glEnable(GL_DEPTH_TEST);
    if (cullFace)
    {
        glEnable(GL_CULL_FACE);
    }
    glBindVertexArray(0);
}

/* ---- Depth-AOV pack + readback (see gpu.h) ---- */

int gpuDepthPackRead(Gpu* gpu, unsigned depthTex, int outW, int outH, unsigned char* outRgba8)
{
    if (!gpu || !depthTex || outW <= 0 || outH <= 0 || !outRgba8)
    {
        return 0;
    }

    /* Lazy one-time program + empty VAO (env-background pattern). A compile
     * or link failure leaves everything zero and the call fails closed. */
    if (!gpu->depthPackProgram)
    {
        GLuint vs = compileShader(GL_VERTEX_SHADER, g_kDepthPackVertGles);
        GLuint fs = compileShader(GL_FRAGMENT_SHADER, g_kDepthPackFragGles);
        if (vs && fs)
        {
            gpu->depthPackProgram = linkProgram(vs, fs);
            /* linkProgram owns both shaders on success and failure. */
            vs = fs = 0;
            if (gpu->depthPackProgram)
            {
                glGenVertexArrays(1, &gpu->depthPackVao);
                liteGlLog(ISAACSIM_LITE_GL_LOG_INFO, "gpu_gles", "depth pack shader compiled");
            }
        }
        if (vs)
        {
            glDeleteShader(vs);
        }
        if (fs)
        {
            glDeleteShader(fs);
        }
        if (!gpu->depthPackProgram)
        {
            return 0;
        }
    }

    /* Save the caller's render target + viewport (gpuShadowBegin pattern). */
    GLint savedFbo = 0, savedVp[4] = { 0, 0, 0, 0 };
    glGetIntegerv(GL_FRAMEBUFFER_BINDING, &savedFbo);
    glGetIntegerv(GL_VIEWPORT, savedVp);

    /* Lazy RGBA8 target, re-allocated when the requested size changes. */
    if (!gpu->depthPackFbo)
    {
        glGenFramebuffers(1, &gpu->depthPackFbo);
    }
    if (!gpu->depthPackTex || gpu->depthPackW != outW || gpu->depthPackH != outH)
    {
        if (!gpu->depthPackTex)
        {
            glGenTextures(1, &gpu->depthPackTex);
        }
        glBindTexture(GL_TEXTURE_2D, gpu->depthPackTex);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, outW, outH, 0, GL_RGBA, GL_UNSIGNED_BYTE, NULL);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        glBindTexture(GL_TEXTURE_2D, 0);
        glBindFramebuffer(GL_FRAMEBUFFER, gpu->depthPackFbo);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, gpu->depthPackTex, 0);
        if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE)
        {
            liteGlLog(ISAACSIM_LITE_GL_LOG_ERROR, "gpu_gles", "depth pack framebuffer incomplete");
            glBindFramebuffer(GL_FRAMEBUFFER, (GLuint)savedFbo);
            return 0;
        }
        gpu->depthPackW = outW;
        gpu->depthPackH = outH;
    }
    else
    {
        glBindFramebuffer(GL_FRAMEBUFFER, gpu->depthPackFbo);
    }

    glViewport(0, 0, outW, outH);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_BLEND);
    GLboolean cullFace = glIsEnabled(GL_CULL_FACE);
    glDisable(GL_CULL_FACE);
    glDepthMask(GL_FALSE);

    glUseProgram(gpu->depthPackProgram);
    glBindVertexArray(gpu->depthPackVao);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, (GLuint)depthTex);
    /* Plain (non-shadow) depth sampling: the texel value lands in .r. Force
     * compare mode off in case a future embedder shares the texture. */
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_NONE);
    GLint loc = glGetUniformLocation(gpu->depthPackProgram, "u_depth");
    if (loc >= 0)
    {
        glUniform1i(loc, 0);
    }
    glDrawArrays(GL_TRIANGLES, 0, 3);
    glBindTexture(GL_TEXTURE_2D, 0);
    glBindVertexArray(0);

    glReadPixels(0, 0, outW, outH, GL_RGBA, GL_UNSIGNED_BYTE, outRgba8);

    /* Restore the caller's target, viewport, and raster state. */
    glDepthMask(GL_TRUE);
    glEnable(GL_DEPTH_TEST);
    if (cullFace)
    {
        glEnable(GL_CULL_FACE);
    }
    glBindFramebuffer(GL_FRAMEBUFFER, (GLuint)savedFbo);
    glViewport(savedVp[0], savedVp[1], savedVp[2], savedVp[3]);
    return glGetError() == GL_NO_ERROR;
}

/* ---- SSAO (see gpu.h) ---- */

/* A fixed, deterministic hemisphere kernel.
 *
 * Points are pushed toward the origin by a quadratic ramp so most samples land
 * near the shaded point: occlusion within a few centimetres of a surface is
 * what reads as contact darkening, and spending samples out at the radius
 * mostly measures things the range check then fades away again.
 *
 * Generated once from a fixed table rather than rand(): lite.gl renders the same
 * frame to the same bytes twice, and a kernel that varied per process would
 * cost that for nothing -- there is no temporal accumulation here to decorrelate
 * against. */
static void gpuSsaoBuildKernel(Gpu* gpu)
{
    if (gpu->ssaoKernelBuilt)
    {
        return;
    }
    /* Low-discrepancy-ish fixed directions: golden-angle spiral over the
     * hemisphere, which spreads far more evenly than sampled uniform noise at
     * only 16 points. */
    for (int i = 0; i < GPU_SSAO_KERNEL_SIZE; i++)
    {
        /* R2 low-discrepancy sequence: the two dimensions are mutually
         * irrational, so direction and radius are effectively DECOUPLED. That
         * matters -- deriving both from the loop index put every tangential
         * direction at full radius, which is the exact pairing that grazes a
         * curved surface. */
        const float u1 = fmodf((float)i * 0.7548776662f + 0.5f, 1.0f);
        const float u2 = fmodf((float)i * 0.5698402909f + 0.5f, 1.0f);
        /* Cosine-weighted hemisphere: z = sqrt(1-u1) concentrates samples
         * around the normal, which is where the AO integrand actually has its
         * weight, so 16 samples go further than a uniform set would. */
        const float z = sqrtf(1.0f - u1);
        const float r = sqrtf(u1);
        const float phi = 6.28318530718f * u2;
        /* Radius ramp, floored so no sample degenerates to the origin. */
        const float t = ((float)i + 0.5f) / (float)GPU_SSAO_KERNEL_SIZE;
        const float scale = 0.3f + 0.7f * t * t;
        gpu->ssaoKernel[i * 3 + 0] = cosf(phi) * r * scale;
        gpu->ssaoKernel[i * 3 + 1] = sinf(phi) * r * scale;
        gpu->ssaoKernel[i * 3 + 2] = z * scale;
    }
    gpu->ssaoKernelBuilt = 1;
}

static int gpuSsaoEnsureTargets(Gpu* gpu, int w, int h)
{
    if (gpu->ssaoFbo && gpu->ssaoW == w && gpu->ssaoH == h)
    {
        return 1;
    }
    if (gpu->ssaoTex)
    {
        glDeleteTextures(1, &gpu->ssaoTex);
        gpu->ssaoTex = 0;
    }
    if (gpu->ssaoBlurTex)
    {
        glDeleteTextures(1, &gpu->ssaoBlurTex);
        gpu->ssaoBlurTex = 0;
    }
    if (!gpu->ssaoFbo)
    {
        glGenFramebuffers(1, &gpu->ssaoFbo);
    }
    if (!gpu->ssaoBlurFbo)
    {
        glGenFramebuffers(1, &gpu->ssaoBlurFbo);
    }

    GLuint* texs[2] = { &gpu->ssaoTex, &gpu->ssaoBlurTex };
    GLuint fbos[2] = { gpu->ssaoFbo, gpu->ssaoBlurFbo };
    for (int i = 0; i < 2; i++)
    {
        glGenTextures(1, texs[i]);
        glBindTexture(GL_TEXTURE_2D, *texs[i]);
        /* R8: AO is one scalar in [0,1]. 8 bits is what the frame is quantized
         * to anyway, and this is the buffer the material pass samples every
         * fragment. */
        glTexImage2D(GL_TEXTURE_2D, 0, GL_R8, w, h, 0, GL_RED, GL_UNSIGNED_BYTE, NULL);
        /* LINEAR on the blurred result: the material pass reads it at its own
         * pixel centers, which need not land on this grid's texel centers. */
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        glBindFramebuffer(GL_FRAMEBUFFER, fbos[i]);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, *texs[i], 0);
        if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE)
        {
            liteGlLog(ISAACSIM_LITE_GL_LOG_ERROR, "gpu_gles", "SSAO framebuffer %d incomplete", i);
            glBindTexture(GL_TEXTURE_2D, 0);
            return 0;
        }
    }
    glBindTexture(GL_TEXTURE_2D, 0);
    gpu->ssaoW = w;
    gpu->ssaoH = h;
    return 1;
}

int gpuSsaoCompute(Gpu* gpu,
                   unsigned depthTex,
                   unsigned normalTex,
                   int outW,
                   int outH,
                   const float proj[16],
                   const float projInv[16],
                   const float view[16],
                   float radius,
                   float bias,
                   float intensity)
{
    if (!gpu || !depthTex || !normalTex || outW <= 0 || outH <= 0)
    {
        return 0;
    }
    if (!proj || !projInv || !view)
    {
        return 0;
    }

    if (!gpu->ssaoProgram)
    {
        GLuint vs = compileShader(GL_VERTEX_SHADER, g_kSsaoVertGles);
        GLuint fs = compileShader(GL_FRAGMENT_SHADER, g_kSsaoFragGles);
        if (vs && fs)
        {
            gpu->ssaoProgram = linkProgram(vs, fs);
            vs = fs = 0;
        }
        if (vs)
        {
            glDeleteShader(vs);
        }
        if (fs)
        {
            glDeleteShader(fs);
        }
        GLuint bvs = compileShader(GL_VERTEX_SHADER, g_kSsaoVertGles);
        GLuint bfs = compileShader(GL_FRAGMENT_SHADER, g_kSsaoBlurFragGles);
        if (bvs && bfs)
        {
            gpu->ssaoBlurProgram = linkProgram(bvs, bfs);
            bvs = bfs = 0;
        }
        if (bvs)
        {
            glDeleteShader(bvs);
        }
        if (bfs)
        {
            glDeleteShader(bfs);
        }
        if (!gpu->ssaoProgram || !gpu->ssaoBlurProgram)
        {
            /* Fail CLOSED and once: leave ssaoBoundTex at 0 so the material
             * pass forces strength to 0 and renders exactly as it did before. */
            liteGlLog(ISAACSIM_LITE_GL_LOG_ERROR, "gpu_gles", "SSAO shaders failed to build; AO disabled");
            return 0;
        }
        if (!gpu->ssaoVao)
        {
            glGenVertexArrays(1, &gpu->ssaoVao);
        }
        liteGlLog(ISAACSIM_LITE_GL_LOG_INFO, "gpu_gles", "SSAO shaders compiled");
    }
    if (!gpuSsaoEnsureTargets(gpu, outW, outH))
    {
        return 0;
    }
    gpuSsaoBuildKernel(gpu);

    GLint savedFbo = 0, savedVp[4] = { 0, 0, 0, 0 };
    glGetIntegerv(GL_FRAMEBUFFER_BINDING, &savedFbo);
    glGetIntegerv(GL_VIEWPORT, savedVp);

    float projGl[16], projInvGl[16], viewGl[16];
    mat4RowMajorToGl(projGl, proj);
    mat4RowMajorToGl(projInvGl, projInv);
    mat4RowMajorToGl(viewGl, view);
    /* Rotation part of the view matrix, column-major for GL: turns the
     * prepass's WORLD normal into the view space the estimate works in. */
    const float viewRot[9] = {
        viewGl[0], viewGl[1], viewGl[2], viewGl[4], viewGl[5], viewGl[6], viewGl[8], viewGl[9], viewGl[10],
    };

    GLboolean cullFace = glIsEnabled(GL_CULL_FACE);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_BLEND);
    glDisable(GL_CULL_FACE);
    glDepthMask(GL_FALSE);
    glViewport(0, 0, outW, outH);
    glBindVertexArray(gpu->ssaoVao);

    /* --- estimate --- */
    glBindFramebuffer(GL_FRAMEBUFFER, gpu->ssaoFbo);
    glUseProgram(gpu->ssaoProgram);
    GLint loc;
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, (GLuint)depthTex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_NONE);
    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_2D, (GLuint)normalTex);
    if ((loc = glGetUniformLocation(gpu->ssaoProgram, "u_depth")) >= 0)
    {
        glUniform1i(loc, 0);
    }
    if ((loc = glGetUniformLocation(gpu->ssaoProgram, "u_normal")) >= 0)
    {
        glUniform1i(loc, 1);
    }
    if ((loc = glGetUniformLocation(gpu->ssaoProgram, "u_proj")) >= 0)
    {
        glUniformMatrix4fv(loc, 1, GL_FALSE, projGl);
    }
    if ((loc = glGetUniformLocation(gpu->ssaoProgram, "u_projInv")) >= 0)
    {
        glUniformMatrix4fv(loc, 1, GL_FALSE, projInvGl);
    }
    if ((loc = glGetUniformLocation(gpu->ssaoProgram, "u_viewRot")) >= 0)
    {
        glUniformMatrix3fv(loc, 1, GL_FALSE, viewRot);
    }
    if ((loc = glGetUniformLocation(gpu->ssaoProgram, "u_kernel[0]")) >= 0)
    {
        glUniform3fv(loc, GPU_SSAO_KERNEL_SIZE, gpu->ssaoKernel);
    }
    if ((loc = glGetUniformLocation(gpu->ssaoProgram, "u_radius")) >= 0)
    {
        glUniform1f(loc, radius);
    }
    if ((loc = glGetUniformLocation(gpu->ssaoProgram, "u_bias")) >= 0)
    {
        glUniform1f(loc, bias);
    }
    if ((loc = glGetUniformLocation(gpu->ssaoProgram, "u_intensity")) >= 0)
    {
        glUniform1f(loc, intensity);
    }
    glDrawArrays(GL_TRIANGLES, 0, 3);

    /* --- blur --- */
    glBindFramebuffer(GL_FRAMEBUFFER, gpu->ssaoBlurFbo);
    glUseProgram(gpu->ssaoBlurProgram);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, gpu->ssaoTex);
    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_2D, (GLuint)depthTex);
    if ((loc = glGetUniformLocation(gpu->ssaoBlurProgram, "u_ssao")) >= 0)
    {
        glUniform1i(loc, 0);
    }
    if ((loc = glGetUniformLocation(gpu->ssaoBlurProgram, "u_depth")) >= 0)
    {
        glUniform1i(loc, 1);
    }
    if ((loc = glGetUniformLocation(gpu->ssaoBlurProgram, "u_projInv")) >= 0)
    {
        glUniformMatrix4fv(loc, 1, GL_FALSE, projInvGl);
    }
    if ((loc = glGetUniformLocation(gpu->ssaoBlurProgram, "u_texel")) >= 0)
    {
        glUniform2f(loc, 1.0f / (float)outW, 1.0f / (float)outH);
    }
    glDrawArrays(GL_TRIANGLES, 0, 3);

    glBindVertexArray(0);
    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_2D, 0);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, 0);

    glDepthMask(GL_TRUE);
    glEnable(GL_DEPTH_TEST);
    if (cullFace)
    {
        glEnable(GL_CULL_FACE);
    }
    glBindFramebuffer(GL_FRAMEBUFFER, (GLuint)savedFbo);
    glViewport(savedVp[0], savedVp[1], savedVp[2], savedVp[3]);
    if (glGetError() != GL_NO_ERROR)
    {
        return 0;
    }
    return 1;
}

void gpuSetSsao(Gpu* gpu, unsigned tex, float strength)
{
    if (!gpu)
    {
        return;
    }
    gpu->ssaoBoundTex = (GLuint)tex;
    gpu->ssaoStrength = strength;
    /* Observable state, like gpuShadowClear: refresh the live program now
     * rather than depending on a later pipeline bind. */
    if (gpu->currentPipeline)
    {
        GLint currentProgram = 0;
        glGetIntegerv(GL_CURRENT_PROGRAM, &currentProgram);
        if ((GLuint)currentProgram == gpu->currentPipeline->program)
        {
            gpuApplySsaoUniforms(gpu, gpu->currentPipeline);
        }
    }
}

unsigned gpuSsaoResult(Gpu* gpu)
{
    return gpu ? gpu->ssaoBlurTex : 0u;
}

void gpuDestroyEnvironment(Gpu* gpu)
{
    if (!gpu)
    {
        return;
    }
    if (gpu->envMap)
    {
        glDeleteTextures(1, &gpu->envMap);
        gpu->envMap = 0;
    }
    if (gpu->irrMap)
    {
        glDeleteTextures(1, &gpu->irrMap);
        gpu->irrMap = 0;
    }
    if (gpu->brdfLut)
    {
        glDeleteTextures(1, &gpu->brdfLut);
        gpu->brdfLut = 0;
    }
    if (gpu->envBgProgram)
    {
        glDeleteProgram(gpu->envBgProgram);
        gpu->envBgProgram = 0;
    }
    if (gpu->envBgVao)
    {
        glDeleteVertexArrays(1, &gpu->envBgVao);
        gpu->envBgVao = 0;
    }
    gpu->hasIbl = 0;
    gpu->envIntensity = 0.0f;
    gpu->envOwnsLighting = 0;
    gpu->envRotationDeg = 0.0f;
}

/* ---- Debug ---- */

void gpuSetDebugMode(Gpu* gpu, int mode)
{
    if (gpu)
    {
        gpu->debugMode = mode;
    }
}

/* ---- Screenshot ---- */

int gpuScreenshot(Gpu* gpu, const char* path)
{
    if (!gpu || !path)
    {
        return 0;
    }

    int w = gpu->width, h = gpu->height;

    /* GLES only guarantees GL_RGBA for glReadPixels; read RGBA then strip alpha */
    unsigned char* rgba = (unsigned char*)malloc((size_t)w * (size_t)h * 4);
    if (!rgba)
    {
        return 0;
    }

    glFinish(); /* ensure all rendering is complete */
    glReadPixels(0, 0, w, h, GL_RGBA, GL_UNSIGNED_BYTE, rgba);

    FILE* f = fopen(path, "wb");
    if (!f)
    {
        free(rgba);
        return 0;
    }

    fprintf(f, "P6\n%d %d\n255\n", w, h);
    /* Flip vertically (OpenGL origin is bottom-left), strip alpha */
    for (int y = h - 1; y >= 0; y--)
    {
        for (int x = 0; x < w; x++)
        {
            fwrite(rgba + (y * w + x) * 4, 1, 3, f);
        }
    }

    fclose(f);
    free(rgba);
    liteGlLog(ISAACSIM_LITE_GL_LOG_INFO, "gpu_gles", "screenshot saved to %s", path);
    return 1;
}

/* ---- Text overlay ---- */

/*
 * Generate a signed-distance-field font texture from the 8x16 bitmap font.
 * Each glyph cell is CELL_W x CELL_H in the output texture.  The source
 * bitmap is rasterized at output resolution, then a distance transform
 * produces smooth edges at any display scale.
 */
#define SDF_SCALE 4 /* output pixels per source pixel */
#define SDF_SPREAD 8 /* search radius in output pixels */
#define SDF_CELL_W (8 * SDF_SCALE) /* 32 */
#define SDF_CELL_H (16 * SDF_SCALE) /* 64 */
#define SDF_COLS 16
#define SDF_ROWS 8
#define SDF_TEX_W (SDF_COLS * SDF_CELL_W) /* 512 */
#define SDF_TEX_H (SDF_ROWS * SDF_CELL_H) /* 512 */

static int fontBit(int ch, int bx, int by)
{
    if (ch < FONT_FIRST_CHAR || ch >= FONT_FIRST_CHAR + FONT_NUM_CHARS)
    {
        return 0;
    }
    if (bx < 0 || bx >= 8 || by < 0 || by >= 16)
    {
        return 0;
    }
    return (g_kFont8x16Data[ch - FONT_FIRST_CHAR][by] >> (7 - bx)) & 1;
}

/* Bilinearly sample the source 8x16 bitmap at a continuous coordinate.
 * Returns 0.0–1.0 with smooth gradients at every edge. */
static float fontBilerp(int ch, float sx, float sy)
{
    /* Shift to texel centers: source pixel (bx,by) has center at (bx+0.5, by+0.5) */
    float fx = sx - 0.5f, fy = sy - 0.5f;
    int x0 = (int)floorf(fx), y0 = (int)floorf(fy);
    float tx = fx - (float)x0, ty = fy - (float)y0;

    float s00 = (float)fontBit(ch, x0, y0);
    float s10 = (float)fontBit(ch, x0 + 1, y0);
    float s01 = (float)fontBit(ch, x0, y0 + 1);
    float s11 = (float)fontBit(ch, x0 + 1, y0 + 1);

    return (s00 * (1 - tx) * (1 - ty) + s10 * tx * (1 - ty) + s01 * (1 - tx) * ty + s11 * tx * ty);
}

/* Rasterize one glyph at 4x with bilinear interpolation of the source
 * bitmap.  This creates a smooth 1-source-pixel-wide gradient at every
 * edge — wide enough for the shader smoothstep to anti-alias, narrow
 * enough to preserve all thin strokes. */
static void sdfGlyph(int ch, unsigned char* out, int texW)
{
    int cellX = (ch % SDF_COLS) * SDF_CELL_W;
    int cellY = (ch / SDF_COLS) * SDF_CELL_H;

    for (int py = 0; py < SDF_CELL_H; py++)
    {
        for (int px = 0; px < SDF_CELL_W; px++)
        {
            /* Map output texel center to source glyph coordinates */
            float sx = ((float)px + 0.5f) / (float)SDF_SCALE;
            float sy = ((float)py + 0.5f) / (float)SDF_SCALE;
            float v = fontBilerp(ch, sx, sy);
            out[(cellY + py) * texW + cellX + px] = (unsigned char)(v * 255.0f + 0.5f);
        }
    }
}

int gpuOverlayInit(Gpu* gpu)
{
    if (!gpu)
    {
        return 0;
    }

    /* Build SDF font texture (512x512 R8). */
    unsigned char* pixels = (unsigned char*)calloc(SDF_TEX_W * SDF_TEX_H, 1);
    if (!pixels)
    {
        return 0;
    }

    for (int ch = FONT_FIRST_CHAR; ch < FONT_FIRST_CHAR + FONT_NUM_CHARS; ch++)
    {
        sdfGlyph(ch, pixels, SDF_TEX_W);
    }

    glGenTextures(1, &gpu->overlayFontTex);
    glBindTexture(GL_TEXTURE_2D, gpu->overlayFontTex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_R8, SDF_TEX_W, SDF_TEX_H, 0, GL_RED, GL_UNSIGNED_BYTE, pixels);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glBindTexture(GL_TEXTURE_2D, 0);
    free(pixels);

    /* Create overlay pipeline */
    GLuint vert = compileShader(GL_VERTEX_SHADER, g_kOverlayVertGles);
    GLuint frag = compileShader(GL_FRAGMENT_SHADER, g_kOverlayFragGles);
    if (!vert || !frag)
    {
        if (vert)
        {
            glDeleteShader(vert);
        }
        if (frag)
        {
            glDeleteShader(frag);
        }
        return 0;
    }

    /* linkProgram owns both shaders on success and failure. */
    gpu->overlayPipeline.program = linkProgram(vert, frag);
    if (!gpu->overlayPipeline.program)
    {
        return 0;
    }

    gpu->overlayPipeline.locScreenSize = glGetUniformLocation(gpu->overlayPipeline.program, "u_screen_size");

    /* Set font texture sampler uniform */
    glUseProgram(gpu->overlayPipeline.program);
    GLint loc = glGetUniformLocation(gpu->overlayPipeline.program, "fontTex");
    if (loc >= 0)
    {
        glUniform1i(loc, 0);
    }
    glUseProgram(0);

    glGenVertexArrays(1, &gpu->overlayPipeline.vao);
    glGenBuffers(1, &gpu->overlayVbo);

    gpu->overlayNchars = 0;

    return 1;
}

void gpuOverlayShutdown(Gpu* gpu)
{
    if (!gpu)
    {
        return;
    }
    if (gpu->overlayFontTex)
    {
        glDeleteTextures(1, &gpu->overlayFontTex);
    }
    if (gpu->overlayPipeline.program)
    {
        glDeleteProgram(gpu->overlayPipeline.program);
    }
    if (gpu->overlayPipeline.vao)
    {
        glDeleteVertexArrays(1, &gpu->overlayPipeline.vao);
    }
    if (gpu->overlayVbo)
    {
        glDeleteBuffers(1, &gpu->overlayVbo);
    }
    gpu->overlayFontTex = 0;
    gpu->overlayPipeline.program = 0;
    gpu->overlayPipeline.vao = 0;
    gpu->overlayVbo = 0;
    gpu->overlayNchars = 0;
}

void gpuOverlayText(Gpu* gpu, float x, float y, float scale, float r, float g, float b, float a, const char* text)
{
    if (!gpu || !text)
    {
        return;
    }

    float cx = x, cy = y;
    float charW = 8.0f * scale;
    float charH = 16.0f * scale;

    while (*text && gpu->overlayNchars < MAX_OVERLAY_CHARS)
    {
        unsigned char ch = (unsigned char)*text++;
        if (ch >= 128)
        {
            ch = '?';
        }

        float u0 = (float)(ch % SDF_COLS) * (float)SDF_CELL_W / (float)SDF_TEX_W;
        float v0 = (float)(ch / SDF_COLS) * (float)SDF_CELL_H / (float)SDF_TEX_H;
        float u1 = u0 + (float)SDF_CELL_W / (float)SDF_TEX_W;
        float v1 = v0 + (float)SDF_CELL_H / (float)SDF_TEX_H;

        float* dst = &gpu->overlayVerts[gpu->overlayNchars * OVERLAY_VERTS_PER_CHAR * OVERLAY_FLOATS_PER_VERT];

        /* Pixel-snap positions for crisp rendering */
        float x0 = floorf(cx);
        float y0 = floorf(cy);
        float x1 = floorf(cx + charW);
        float y1 = floorf(cy + charH);

        /* Triangle 1 */
        float verts[6][8] = {
            { x0, y0, u0, v0, r, g, b, a },
            { x1, y0, u1, v0, r, g, b, a },
            { x1, y1, u1, v1, r, g, b, a },
            /* Triangle 2 */
            { x0, y0, u0, v0, r, g, b, a },
            { x1, y1, u1, v1, r, g, b, a },
            { x0, y1, u0, v1, r, g, b, a },
        };
        memcpy(dst, verts, sizeof(verts));

        cx += charW;
        gpu->overlayNchars++;
    }
}

void gpuOverlayRect(Gpu* gpu, float x, float y, float w, float h, float r, float g, float b, float a)
{
    if (!gpu || gpu->overlayNchars + 1 > MAX_OVERLAY_CHARS)
    {
        return;
    }

    /* 6 vertices, UV = (-1,-1) signals solid fill to the fragment shader */
    float* base = gpu->overlayVerts + gpu->overlayNchars * OVERLAY_VERTS_PER_CHAR * OVERLAY_FLOATS_PER_VERT;

    float verts[6][8] = {
        { x, y, -1, -1, r, g, b, a }, { x + w, y, -1, -1, r, g, b, a },     { x + w, y + h, -1, -1, r, g, b, a },
        { x, y, -1, -1, r, g, b, a }, { x + w, y + h, -1, -1, r, g, b, a }, { x, y + h, -1, -1, r, g, b, a },
    };
    memcpy(base, verts, sizeof(verts));
    gpu->overlayNchars++;
}

void gpuOverlayFlush(Gpu* gpu, int screenWidth, int screenHeight)
{
    if (!gpu || gpu->overlayNchars == 0 || screenWidth <= 0 || screenHeight <= 0)
    {
        return;
    }

    /* Save state */
    GLboolean depthTest, cullFace;
    glGetBooleanv(GL_DEPTH_TEST, &depthTest);
    glGetBooleanv(GL_CULL_FACE, &cullFace);

    glDisable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE); /* Y-flip in shader reverses triangle winding */
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

    int nverts = gpu->overlayNchars * OVERLAY_VERTS_PER_CHAR;
    GLsizeiptr dataSize = (GLsizeiptr)(nverts * OVERLAY_FLOATS_PER_VERT * sizeof(float));

    /* Upload vertex data */
    glBindBuffer(GL_ARRAY_BUFFER, gpu->overlayVbo);
    glBufferData(GL_ARRAY_BUFFER, dataSize, gpu->overlayVerts, GL_STREAM_DRAW);

    /* Bind overlay pipeline */
    glUseProgram(gpu->overlayPipeline.program);
    glBindVertexArray(gpu->overlayPipeline.vao);
    glBindBuffer(GL_ARRAY_BUFFER, gpu->overlayVbo);

    /* Attributes: pos(2), uv(2), color(4) = 32 bytes */
    GLsizei stride = OVERLAY_FLOATS_PER_VERT * (GLsizei)sizeof(float);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, stride, (void*)0);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, stride, (void*)(2 * sizeof(float)));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 4, GL_FLOAT, GL_FALSE, stride, (void*)(4 * sizeof(float)));

    /* Set screen size uniform */
    if (gpu->overlayPipeline.locScreenSize >= 0)
    {
        glUniform2f(gpu->overlayPipeline.locScreenSize, (float)screenWidth, (float)screenHeight);
    }

    /* Bind font texture */
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, gpu->overlayFontTex);

    glDrawArrays(GL_TRIANGLES, 0, nverts);

    /* Restore state */
    glDisable(GL_BLEND);
    if (depthTest)
    {
        glEnable(GL_DEPTH_TEST);
    }
    if (cullFace)
    {
        glEnable(GL_CULL_FACE);
    }

    glBindVertexArray(0);
    glUseProgram(0);

    gpu->overlayNchars = 0;
}

/* ---- Diagnostics ---- */

uint64_t gpuGetAllocatedMemory(Gpu* gpu)
{
    return gpu ? gpu->allocatedBytes : 0;
}
