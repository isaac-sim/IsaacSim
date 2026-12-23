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

/* C ABI and per-frame orchestration for the OpenGL renderer over OVStage.
 *
 * attach_ovstage stores the stage; render_frame rebuilds the GL Scene from OVStage
 * (liteGlSceneBuild), draws it with the module-private GLES rasterizer, and reads
 * the framebuffer back into the caller's host RGBA8 buffer.
 *
 * Per-mesh transform/color reach the shader through the gl MeshBlock UBO
 * (binding=1, std140, ROW-major: mvp/model/color) via gpuAllocMeshBuffer +
 * gpuBeginMeshWrites + gpuCmdBindMeshBatch -- NOT push constants (those only
 * carry eyePos). Consecutive meshes sharing geometry and draw state are drawn
 * by one instanced call that reads one MeshBlock slot per instance. All matrices here are therefore row-major math
 * matrices (A[r][c] = a[r*4+c]); USD worldMatrix is also row-major (p_world = p_obj * W), so the column-vector model M
 * (world_col = M * obj_col) is W^T, i.e. M[r][c] = W[c][r].
 */
#include "LiteGl.h"

#include "TextureExport.hpp"
#include "gl/Scene.h"

#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/rendering/presentation/Completion.hpp>
#include <isaacsim/rendering/presentation/DmaBufImage.hpp>
#include <isaacsim/rendering/registration/DmaBufOutput.h>

#include <cstdint>
#include <memory>
#include <ratio>
#if defined(__linux__)
#    include <EGL/egl.h>
#    include <EGL/eglext.h>

#    include <fcntl.h>
#    include <unistd.h>
#endif

#include "AssetReader.hpp"
#include "CameraFrustum.hpp"
#include "CullingBounds.hpp"
#include "MeshClassification.hpp"
#include "ParallelFor.hpp"
#include "Scene.h"
#include "SpatialIndex.hpp"
#include "VertexBuffer.hpp"
#include "gl/EglHeadless.h"
#include "gl/GlApi.h"
#include "gl/GlLog.h"
#include "gl/Gpu.h"
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-variable"
#include "gl/ShadersGles.h" /* g_kPbrVertGles / g_kPbrFragGles (others unused) */
#pragma GCC diagnostic pop

#include <algorithm>
#include <array>
#include <cfloat> /* FLT_MAX — shadow-atlas light-space extent fitting */
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <mutex>
#include <new>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace
{
#if defined(__linux__)
/** @brief Own an EGL fence; the shared completion serializes its wait. */
class EglFence
{
public:
    EglFence(EGLDisplay display,
             PFNEGLCREATESYNCKHRPROC create,
             PFNEGLCLIENTWAITSYNCKHRPROC wait,
             PFNEGLDESTROYSYNCKHRPROC destroy)
        : m_display(display), m_sync(create(display, EGL_SYNC_FENCE_KHR, nullptr)), m_wait(wait), m_destroy(destroy)
    {
    }
    ~EglFence()
    {
        if (m_sync != EGL_NO_SYNC_KHR)
        {
            m_destroy(m_display, m_sync);
        }
    }
    EglFence(const EglFence&) = delete;
    EglFence& operator=(const EglFence&) = delete;

    bool isValid() const
    {
        return m_sync != EGL_NO_SYNC_KHR;
    }
    bool wait() const
    {
        return m_wait(m_display, m_sync, 0, 1000000000) == EGL_CONDITION_SATISFIED_KHR;
    }

private:
    EGLDisplay m_display;
    EGLSyncKHR m_sync;
    PFNEGLCLIENTWAITSYNCKHRPROC m_wait;
    PFNEGLDESTROYSYNCKHRPROC m_destroy;
};
#endif

thread_local std::string g_err;

/* egl_headless owns process-global display/refcount state on EGL platforms.
 * Serialize the complete create/destroy operations so distinct renderers may
 * cross lifecycle boundaries on different threads without losing a reference
 * or terminating a peer's display. The CGL implementation benefits from the
 * same conservative lifecycle ordering. */
std::mutex g_ownedContextLifecycleMutex;
/* Scene.cpp uses process-global vectors as build scratch for materials,
 * decoded texture pixels, and lights.  Keep one build plus its renderer-local
 * snapshot atomic so concurrent renderers cannot observe each other's scratch
 * state while the bridge is being populated. */
std::mutex g_sceneBuildMutex;

EglHeadless* createOwnedContext(int width, int height)
{
    std::lock_guard<std::mutex> lock(g_ownedContextLifecycleMutex);
    return liteGlEglHeadlessCreate(width, height);
}

void destroyOwnedContext(EglHeadless* context)
{
    std::lock_guard<std::mutex> lock(g_ownedContextLifecycleMutex);
    liteGlEglHeadlessDestroy(context);
}

/* Closes the bracket liteGlEglHeadlessMakeCurrent / liteGlEglHeadlessCreate open when
 * they suspend a host GLX context (egl_headless.h). Scope-guarded rather than
 * hand-placed: the owned render path has ~15 early returns, and a host whose UI
 * context is not handed back stops drawing — the ovui viewer would trade a
 * black viewport for a frozen window. A no-op when nothing was suspended, i.e.
 * on every headless lane. */
struct ForeignGlGuard
{
    ForeignGlGuard() = default;
    ~ForeignGlGuard()
    {
        liteGlEglHeadlessRestoreForeign();
    }
    ForeignGlGuard(const ForeignGlGuard&) = delete;
    ForeignGlGuard& operator=(const ForeignGlGuard&) = delete;
};

/**
 * @brief Scenes with at least this many meshes use the visibility hierarchy and keep retained batches while
 * moving; smaller scenes use retained batches only once their inputs settle.
 */
static constexpr int g_kLargeSceneMeshes = 2048;

/**
 * @brief Read a diagnostic optimization switch; only the exact value "0" disables it.
 * @details OVR_SCENE_PROOF_OPTIMIZATIONS in the scene library follows the same rule.
 * @param[in] name Environment variable name.
 * @return Whether the optimization is enabled.
 */
static bool optimizationEnabled(const char* name)
{
    const char* value = std::getenv(name);
    return !value || std::strcmp(value, "0") != 0;
}

/* --- optional per-stage profiling (ISAACSIM_LITE_GL_PROFILE=1) ---------------------- */
static const bool g_kProfilingEnabled = (std::getenv("ISAACSIM_LITE_GL_PROFILE") != nullptr);
static inline double nowMs()
{
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

/* Row-major 4x4 math matrices (A[r][c] == a[r*4+c]); used directly by the
 * MeshBlock UBO's `row_major` mat4 members. */
struct M4
{
    float m[16];
};

M4 mul(const M4& a, const M4& b)
{ /* C = A*B, row-major */
    M4 c{};
    for (int r = 0; r < 4; r++)
    {
        for (int col = 0; col < 4; col++)
        {
            float s = 0;
            for (int k = 0; k < 4; k++)
            {
                s += a.m[r * 4 + k] * b.m[k * 4 + col];
            }
            c.m[r * 4 + col] = s;
        }
    }
    return c;
}

M4 perspective(float fovy, float aspect, float znear, float zfar)
{ /* row-major */
    float f = 1.0f / std::tan(fovy * 0.5f);
    M4 m{};
    m.m[0] = f / aspect;
    m.m[5] = f;
    m.m[10] = (zfar + znear) / (znear - zfar);
    m.m[11] = (2.0f * zfar * znear) / (znear - zfar);
    m.m[14] = -1.0f;
    return m;
}

/* Fallback clip planes, in stage units. computeClipPlanes fits the planes to
 * the camera and scene bounds each frame and returns these only for empty or
 * degenerate bounds; the near value also caps the fitted near-plane floor.
 * They seed the per-frame planes the Depth-AOV linearization inverts. */
constexpr float g_kLiteGlNearPlane = 0.02f;
constexpr float g_kLiteGlFarPlane = 10000.0f;

/* Per-frame clip planes fitted to the camera eye + scene AABB. A fixed
 * 0.02–10000 span (near/far ratio ~5e5) starves the 24-bit depth buffer and
 * z-fights coplanar surfaces (e.g. Kitchen_set walls/floor). Fitting the planes
 * to the scene's bounding sphere from the eye pushes the near plane out as far
 * as it can go without clipping the nearest geometry and pulls the far plane in
 * to the back of the scene. The near-plane floor stays bounded even when
 * distant moving objects expand the scene bounds. The depth AOV
 * inverts the SAME planes, so linearized distances stay correct (and gain
 * precision). Degenerate/empty bounds fall back to the fixed span. */
static void computeClipPlanes(const double eye[3], const float bmin[3], const float bmax[3], float* outZnear, float* outZfar)
{
    const double cx = 0.5 * (static_cast<double>(bmin[0]) + bmax[0]);
    const double cy = 0.5 * (static_cast<double>(bmin[1]) + bmax[1]);
    const double cz = 0.5 * (static_cast<double>(bmin[2]) + bmax[2]);
    const double dx = static_cast<double>(bmax[0]) - bmin[0];
    const double dy = static_cast<double>(bmax[1]) - bmin[1];
    const double dz = static_cast<double>(bmax[2]) - bmin[2];
    /* An empty scene leaves the AABB inverted (min=+FLT_MAX, max=-FLT_MAX);
     * the squared extents still produce a huge FINITE positive R, which would
     * push the near plane out ~1e34 and clip everything — including the grid
     * overlay over an empty stage. Inverted bounds are degenerate: fall back. */
    if (!(dx >= 0.0 && dy >= 0.0 && dz >= 0.0))
    {
        *outZnear = g_kLiteGlNearPlane;
        *outZfar = g_kLiteGlFarPlane;
        return;
    }
    const double r = 0.5 * std::sqrt(dx * dx + dy * dy + dz * dz); /* bounding-sphere radius */
    const double ex = eye[0] - cx, ey = eye[1] - cy, ez = eye[2] - cz;
    const double dc = std::sqrt(ex * ex + ey * ey + ez * ez); /* eye -> scene center */
    if (!(r > 0.0) || !std::isfinite(r) || !std::isfinite(dc))
    {
        *outZnear = g_kLiteGlNearPlane;
        *outZfar = g_kLiteGlFarPlane;
        return;
    }
    double zf = dc + r * 1.05 + 1e-4; /* just past the far side of the scene */
    double zn = (dc - r) * 0.5; /* half-way to the nearest geometry (margin) */
    /* A far/near ratio target must not clip nearby geometry when an object
     * travels far away. Only the distance to the bounding sphere can safely
     * push the near plane beyond the default. */
    const double znFloor = std::min(zf * 1e-4, static_cast<double>(g_kLiteGlNearPlane));
    if (!(zn > znFloor))
    {
        zn = znFloor; /* also covers eye-inside-scene (dc < R) */
    }
    if (!(zf > zn))
    {
        zf = zn * 1.001 + 1e-3;
    }
    *outZnear = static_cast<float>(zn);
    *outZfar = static_cast<float>(zf);
}

M4 ortho(float l, float r, float b, float t, float n, float f)
{ /* row-major, GL clip */
    M4 m{};
    m.m[0] = 2.0f / (r - l);
    m.m[3] = -(r + l) / (r - l);
    m.m[5] = 2.0f / (t - b);
    m.m[7] = -(t + b) / (t - b);
    m.m[10] = -2.0f / (f - n);
    m.m[11] = -(f + n) / (f - n);
    m.m[15] = 1.0f;
    return m;
}

M4 lookAt(const double e[3], const double t[3], const double up[3])
{ /* row-major view */
    double fx = t[0] - e[0], fy = t[1] - e[1], fz = t[2] - e[2];
    double fn = std::sqrt(fx * fx + fy * fy + fz * fz);
    if (fn < 1e-12)
    {
        fn = 1;
    }
    fx /= fn;
    fy /= fn;
    fz /= fn;
    double sx = fy * up[2] - fz * up[1], sy = fz * up[0] - fx * up[2], sz = fx * up[1] - fy * up[0];
    double sn = std::sqrt(sx * sx + sy * sy + sz * sz);
    if (sn < 1e-12)
    {
        sn = 1;
    }
    sx /= sn;
    sy /= sn;
    sz /= sn;
    double ux = sy * fz - sz * fy, uy = sz * fx - sx * fz, uz = sx * fy - sy * fx;
    M4 m{};
    m.m[0] = static_cast<float>(sx);
    m.m[1] = static_cast<float>(sy);
    m.m[2] = static_cast<float>(sz);
    m.m[3] = static_cast<float>(-(sx * e[0] + sy * e[1] + sz * e[2]));
    m.m[4] = static_cast<float>(ux);
    m.m[5] = static_cast<float>(uy);
    m.m[6] = static_cast<float>(uz);
    m.m[7] = static_cast<float>(-(ux * e[0] + uy * e[1] + uz * e[2]));
    m.m[8] = static_cast<float>(-fx);
    m.m[9] = static_cast<float>(-fy);
    m.m[10] = static_cast<float>(-fz);
    m.m[11] = static_cast<float>(fx * e[0] + fy * e[1] + fz * e[2]);
    m.m[15] = 1.0f;
    return m;
}

/* USD row-major worldMatrix W (p_world = p_obj * W) -> column-vector model M
 * (world_col = M * obj_col) = W^T, stored row-major: M[r][c] = W[c][r]. */
M4 modelFromWorld(const double w[16])
{
    M4 m{};
    for (int r = 0; r < 4; r++)
    {
        for (int c = 0; c < 4; c++)
        {
            m.m[r * 4 + c] = static_cast<float>(w[c * 4 + r]);
        }
    }
    return m;
}

/* Insert the batched MeshBlock layout (see NUSD_MESH_BLOCK_BATCHED) after a shader's
 * #version line; defines may precede the #extension and precision lines that follow. */
std::string withMeshBatchLayout(const char* source, int capacity, int padding)
{
    std::string text(source);
    const size_t lineEnd = text.find('\n');
    text.insert(lineEnd == std::string::npos ? text.size() : lineEnd + 1,
                "#define LITE_GL_MESH_BATCH " + std::to_string(capacity) + "\n#define LITE_GL_MESH_PAD " +
                    std::to_string(padding) + "\n");
    return text;
}

/* Pipeline state applyMeshSidedness derives from a mesh: meshes that agree on it can share a draw. */
struct MeshSidedness
{
    bool frontFaceCw = false;
    bool cull = false;

    bool operator==(const MeshSidedness& other) const
    {
        return frontFaceCw == other.frontFaceCw && cull == other.cull;
    }
};

MeshSidedness meshSidedness(const SceneMesh& m, int backfaceCull)
{
    /* A negative-determinant transform reverses projected winding. USD's
     * orientation token describes the authored topology, so toggle it for
     * mirrored world transforms rather than culling a valid reflected mesh. */
    const double* w = m.worldXform;
    const double determinant =
        w[0] * (w[5] * w[10] - w[6] * w[9]) - w[1] * (w[4] * w[10] - w[6] * w[8]) + w[2] * (w[4] * w[9] - w[5] * w[8]);
    return { (m.frontFaceCw != 0) != (determinant < 0.0), backfaceCull != 0 && !m.doubleSided };
}

/* Per-mesh winding + face culling. `backfaceCull` is the renderer's
 * ISAACSIM_LITE_GL_BACKFACE_CULL opt-in (default 0 = draw both sides); see the field of
 * that name in LiteGlRenderer for why the USD-permitted optimization is not the
 * default here. */
void applyMeshSidedness(const SceneMesh& m, int backfaceCull)
{
    /* Set unconditionally, not just on the culling path: glFrontFace also
     * decides gl_FrontFacing, and leaving it at whatever the previous mesh
     * happened to want made the GL state depend on draw order. */
    const MeshSidedness sidedness = meshSidedness(m, backfaceCull);
    glFrontFace(sidedness.frontFaceCw ? GL_CW : GL_CCW);
    if (!sidedness.cull)
    {
        glDisable(GL_CULL_FACE);
        return;
    }
    glEnable(GL_CULL_FACE);
    glCullFace(GL_BACK);
}

/* General 4x4 inverse. Row-major in/out: the classic column-major glu algorithm
 * applied to a row-major array yields the row-major inverse (it inverts Aᵀ and
 * stores the result transposed, which is A⁻¹ row-major). Identity if singular.
 * Used to feed gpuDrawEnvBackground's viewInv / projInv (also row-major). */
M4 inverse(const M4& a)
{
    const float* m = a.m;
    M4 r;
    float* o = r.m;
    o[0] = m[5] * m[10] * m[15] - m[5] * m[11] * m[14] - m[9] * m[6] * m[15] + m[9] * m[7] * m[14] +
           m[13] * m[6] * m[11] - m[13] * m[7] * m[10];
    o[4] = -m[4] * m[10] * m[15] + m[4] * m[11] * m[14] + m[8] * m[6] * m[15] - m[8] * m[7] * m[14] -
           m[12] * m[6] * m[11] + m[12] * m[7] * m[10];
    o[8] = m[4] * m[9] * m[15] - m[4] * m[11] * m[13] - m[8] * m[5] * m[15] + m[8] * m[7] * m[13] +
           m[12] * m[5] * m[11] - m[12] * m[7] * m[9];
    o[12] = -m[4] * m[9] * m[14] + m[4] * m[10] * m[13] + m[8] * m[5] * m[14] - m[8] * m[6] * m[13] -
            m[12] * m[5] * m[10] + m[12] * m[6] * m[9];
    o[1] = -m[1] * m[10] * m[15] + m[1] * m[11] * m[14] + m[9] * m[2] * m[15] - m[9] * m[3] * m[14] -
           m[13] * m[2] * m[11] + m[13] * m[3] * m[10];
    o[5] = m[0] * m[10] * m[15] - m[0] * m[11] * m[14] - m[8] * m[2] * m[15] + m[8] * m[3] * m[14] +
           m[12] * m[2] * m[11] - m[12] * m[3] * m[10];
    o[9] = -m[0] * m[9] * m[15] + m[0] * m[11] * m[13] + m[8] * m[1] * m[15] - m[8] * m[3] * m[13] -
           m[12] * m[1] * m[11] + m[12] * m[3] * m[9];
    o[13] = m[0] * m[9] * m[14] - m[0] * m[10] * m[13] - m[8] * m[1] * m[14] + m[8] * m[2] * m[13] +
            m[12] * m[1] * m[10] - m[12] * m[2] * m[9];
    o[2] = m[1] * m[6] * m[15] - m[1] * m[7] * m[14] - m[5] * m[2] * m[15] + m[5] * m[3] * m[14] + m[13] * m[2] * m[7] -
           m[13] * m[3] * m[6];
    o[6] = -m[0] * m[6] * m[15] + m[0] * m[7] * m[14] + m[4] * m[2] * m[15] - m[4] * m[3] * m[14] -
           m[12] * m[2] * m[7] + m[12] * m[3] * m[6];
    o[10] = m[0] * m[5] * m[15] - m[0] * m[7] * m[13] - m[4] * m[1] * m[15] + m[4] * m[3] * m[13] +
            m[12] * m[1] * m[7] - m[12] * m[3] * m[5];
    o[14] = -m[0] * m[5] * m[14] + m[0] * m[6] * m[13] + m[4] * m[1] * m[14] - m[4] * m[2] * m[13] -
            m[12] * m[1] * m[6] + m[12] * m[2] * m[5];
    o[3] = -m[1] * m[6] * m[11] + m[1] * m[7] * m[10] + m[5] * m[2] * m[11] - m[5] * m[3] * m[10] - m[9] * m[2] * m[7] +
           m[9] * m[3] * m[6];
    o[7] = m[0] * m[6] * m[11] - m[0] * m[7] * m[10] - m[4] * m[2] * m[11] + m[4] * m[3] * m[10] + m[8] * m[2] * m[7] -
           m[8] * m[3] * m[6];
    o[11] = -m[0] * m[5] * m[11] + m[0] * m[7] * m[9] + m[4] * m[1] * m[11] - m[4] * m[3] * m[9] - m[8] * m[1] * m[7] +
            m[8] * m[3] * m[5];
    o[15] = m[0] * m[5] * m[10] - m[0] * m[6] * m[9] - m[4] * m[1] * m[10] + m[4] * m[2] * m[9] + m[8] * m[1] * m[6] -
            m[8] * m[2] * m[5];
    float det = m[0] * o[0] + m[1] * o[4] + m[2] * o[8] + m[3] * o[12];
    if (det == 0.0f)
    {
        M4 i{};
        i.m[0] = i.m[5] = i.m[10] = i.m[15] = 1.0f;
        return i;
    }
    det = 1.0f / det;
    for (int i = 0; i < 16; i++)
    {
        o[i] *= det;
    }
    return r;
}

/* The PBR material pipeline uses gl's g_kPbrVertGles / g_kPbrFragGles
 * (full UsdPreviewSurface BRDF + fallback lighting); lite.gl defines no shaders. */

/* Depth-only shadow pass: `u_shadowPassVP * mesh.model`, NOT the MeshBlock's
 * own mvp. The pre-atlas pass reused mvp, which meant the whole MeshBlock had
 * to be re-uploaded with light-space matrices before the pass and re-uploaded
 * again with camera-space ones after it. With the atlas that would be one
 * extra full UBO rewrite PER SHADOW-CASTING LIGHT per frame. Reading `model`
 * instead lets every tile share the color pass's single upload and change
 * exactly one uniform -- see gpuShadowBegin's pass-VP push. */
#if defined(NUSD_DESKTOP_GL)
constexpr const char* g_kShadowVertexShader =
    "#version 410\n" NUSD_MESH_BLOCK_BATCHED
    "uniform mat4 u_shadowPassVP;\n"
    "layout(location = 0) in vec3 inPosition;\n"
    "void main(){ gl_Position = u_shadowPassVP * mesh.model * vec4(inPosition, 1.0); }\n";
constexpr const char* g_kShadowFragmentShader =
    "#version 410\n"
    "void main(){}\n";
#else
constexpr const char* g_kShadowVertexShader =
    "#version 310 es\n"
    "precision highp float;\n" NUSD_MESH_BLOCK_BATCHED
    "uniform mat4 u_shadowPassVP;\n"
    "layout(location = 0) in vec3 inPosition;\n"
    "void main(){ gl_Position = u_shadowPassVP * mesh.model * vec4(inPosition, 1.0); }\n";
constexpr const char* g_kShadowFragmentShader =
    "#version 310 es\n"
    "precision highp float;\n"
    "void main(){}\n";
#endif

/* Ambient-occlusion prepass: window depth + world-space normal, camera view.
 *
 * SSAO has to read the depth of the frame it is shading, and during the color
 * pass that depth texture is the BOUND depth attachment -- sampling it there is
 * a feedback loop, which GL leaves undefined. So the geometry is rasterized
 * once more, first, into a target the color pass does not touch. That is the
 * whole reason this pass exists; it is not a Z-prepass optimization and it
 * deliberately does NOT share renderFbo's depth (see ensureAoTargets).
 *
 * It reads the MeshBlock's own `mvp` -- unlike the shadow pass above, which
 * needs a light-space VP -- so it rasterizes with exactly the matrix the color
 * pass will use and their depths agree bit for bit.
 *
 * The normal math is copied verbatim from g_kPbrVertGles rather than
 * simplified: an SSAO hemisphere oriented off a normal that disagrees with the
 * shading normal self-occludes, and the disagreement would show up precisely on
 * the non-uniformly-scaled instanced meshes where it is hardest to attribute. */
#if defined(NUSD_DESKTOP_GL)
constexpr const char* g_kAmbientOcclusionPrepassVertexShader = "#version 410\n" NUSD_MESH_BLOCK_BATCHED
                                                               "layout(location = 0) in vec3 inPosition;\n"
                                                               "layout(location = 1) in vec3 inNormal;\n"
                                                               "out vec3 vNormal;\n"
                                                               "void main(){\n"
                                                               "    gl_Position = mesh.mvp * vec4(inPosition, 1.0);\n"
                                                               "    mat3 normalModel = mat3(mesh.model);\n"
                                                               "    vec3 n = normalModel * inNormal;\n"
                                                               "    if (abs(determinant(normalModel)) > 1e-12)\n"
                                                               "        n = transpose(inverse(normalModel)) * inNormal;\n"
                                                               "    if (dot(n, n) < 1e-20) n = inNormal;\n"
                                                               "    vNormal = normalize(n);\n"
                                                               "}\n";
constexpr const char* g_kAmbientOcclusionPrepassFragmentShader =
    "#version 410\n"
    "in vec3 vNormal;\n"
    "out vec4 outNormal;\n"
    "void main(){ outNormal = vec4(normalize(vNormal) * 0.5 + 0.5, 1.0); }\n";
#else
constexpr const char* g_kAmbientOcclusionPrepassVertexShader =
    "#version 310 es\n"
    "precision highp float;\n" NUSD_MESH_BLOCK_BATCHED
    "layout(location = 0) in vec3 inPosition;\n"
    "layout(location = 1) in vec3 inNormal;\n"
    "out vec3 vNormal;\n"
    "void main(){\n"
    "    gl_Position = mesh.mvp * vec4(inPosition, 1.0);\n"
    "    mat3 normalModel = mat3(mesh.model);\n"
    "    vec3 n = normalModel * inNormal;\n"
    "    if (abs(determinant(normalModel)) > 1e-12)\n"
    "        n = transpose(inverse(normalModel)) * inNormal;\n"
    "    if (dot(n, n) < 1e-20) n = inNormal;\n"
    "    vNormal = normalize(n);\n"
    "}\n";
constexpr const char* g_kAmbientOcclusionPrepassFragmentShader =
    "#version 310 es\n"
    "precision highp float;\n"
    "in vec3 vNormal;\n"
    "out vec4 outNormal;\n"
    "void main(){ outNormal = vec4(normalize(vNormal) * 0.5 + 0.5, 1.0); }\n";
#endif

/* Grid + axes overlay (LiteGl.h::liteGlSetGridOverlay): one ground-plane quad
 * with a procedural fwidth-anti-aliased line pattern. The up-axis-dependent
 * plane mapping and axis-line colors are baked into the VERTEX DATA (world
 * position + in-plane coordinates + the two in-plane axis colors), so the
 * shader itself is up-axis agnostic and needs only the per-frame u_view /
 * u_proj (gpuCmdSetViewProj) and u_eyePos (gpuCmdSetEyePos) uniforms
 * gl already knows how to set. `vPlane` interpolates the fragment's
 * ground-plane coordinates in STAGE UNITS; fwidth(vPlane) is therefore the
 * world-units-per-pixel footprint that turns world distances into pixel
 * distances for ~1px anti-aliased lines at any zoom.
 *
 * The line at plane v == 0 runs ALONG the u direction and is colored by u's
 * world axis (vAxisColorU); symmetrically for u == 0 / vAxisColorV. Priority
 * when patterns overlap: axis > major (10-unit) > minor (1-unit). Minor
 * lines fade out once a 1-unit cell nears the pixel footprint (moire guard);
 * everything fades quadratically with eye distance like the stock viewport's
 * horizon falloff. Fragments that end up fully transparent are discarded so
 * the overlay writes nothing outside its lines. */
#if defined(NUSD_DESKTOP_GL)
#    define LITE_GL_GRID_GLSL_HEADER "#version 410\n"
#else
#    define LITE_GL_GRID_GLSL_HEADER "#version 310 es\nprecision highp float;\n"
#endif
constexpr const char* g_kGridVertexShader = LITE_GL_GRID_GLSL_HEADER
    "uniform mat4 u_view;\n"
    "uniform mat4 u_proj;\n"
    "layout(location = 0) in vec3 inPosition;\n"
    "layout(location = 1) in vec2 inPlane;\n"
    "layout(location = 2) in vec3 inAxisColorU;\n"
    "layout(location = 3) in vec3 inAxisColorV;\n"
    "out vec2 vPlane;\n"
    "out vec3 vWorld;\n"
    "out vec3 vAxisColorU;\n"
    "out vec3 vAxisColorV;\n"
    "void main() {\n"
    "    vPlane = inPlane;\n"
    "    vWorld = inPosition;\n"
    "    vAxisColorU = inAxisColorU;\n"
    "    vAxisColorV = inAxisColorV;\n"
    "    gl_Position = u_proj * (u_view * vec4(inPosition, 1.0));\n"
    "}\n";
constexpr const char* g_kGridFragmentShader = LITE_GL_GRID_GLSL_HEADER
    "uniform vec3 u_eyePos;\n"
    "in vec2 vPlane;\n"
    "in vec3 vWorld;\n"
    "in vec3 vAxisColorU;\n"
    "in vec3 vAxisColorV;\n"
    "layout(location = 0) out vec4 outColor;\n"
    "float lineCoverage(vec2 plane, float spacing, vec2 fw) {\n"
    "    vec2 dist = abs(fract(plane / spacing - 0.5) - 0.5) * spacing / fw;\n"
    "    return 1.0 - smoothstep(0.45, 1.0, min(dist.x, dist.y));\n"
    "}\n"
    "void main() {\n"
    "    vec2 fw = max(fwidth(vPlane), vec2(1e-6));\n"
    "    /* Minor 1-unit lines vanish as their cells shrink toward the pixel\n"
    "     * footprint; major 10-unit lines carry the pattern from there. */\n"
    "    float minorVis = 1.0 - smoothstep(0.50, 0.95, max(fw.x, fw.y));\n"
    "    float alpha = lineCoverage(vPlane, 1.0, fw) * 0.52 * minorVis;\n"
    "    vec3 color = vec3(0.40);\n"
    "    float major = lineCoverage(vPlane, 10.0, fw) * 0.72;\n"
    "    if (major > alpha) { alpha = major; color = vec3(0.56); }\n"
    "    /* In-plane origin axes, slightly brighter and a touch wider. */\n"
    "    float axisU = (1.0 - smoothstep(0.5, 1.5, abs(vPlane.y) / fw.y)) * 0.9;\n"
    "    float axisV = (1.0 - smoothstep(0.5, 1.5, abs(vPlane.x) / fw.x)) * 0.9;\n"
    "    if (axisU > alpha) { alpha = axisU; color = vAxisColorU; }\n"
    "    if (axisV > alpha) { alpha = axisV; color = vAxisColorV; }\n"
    "    float fade = clamp(1.0 - length(vWorld - u_eyePos) / 200.0, 0.0, 1.0);\n"
    "    alpha *= fade;\n"
    "    if (alpha < 0.004) discard;\n"
    "    outColor = vec4(color, alpha);\n"
    "}\n";

/* Grid quad geometry: ±g_kGridExtent stage units in the up-axis' ground plane,
 * through the origin. 6 vertices × (pos3 | plane2 | axisColorU3 | axisColorV3)
 * = 11 floats, stride 44 bytes. */
constexpr float g_kGridExtent = 100.0f;
constexpr int g_kGridVertexFloats = 11;
constexpr int g_kGridVertexStride = g_kGridVertexFloats * static_cast<int>(sizeof(float));
constexpr int g_kGridVertexCount = 6;

void buildGridQuad(int upAxis, float out[g_kGridVertexCount * g_kGridVertexFloats])
{
    static const float s_kAxisColor[3][3] = {
        { 0.85f, 0.30f, 0.30f }, /* X — red   */
        { 0.30f, 0.78f, 0.32f }, /* Y — green */
        { 0.32f, 0.48f, 0.92f }, /* Z — blue  */
    };
    /* World-axis indices of the two in-plane directions (u, v) per up axis.
     * lite_gl_scene emits 1 (Y-up) or 2 (Z-up, default); 0 (X-up) is scene.h's
     * remaining enumerant, mapped to the YZ plane for completeness. */
    int axisU = 0, axisV = 1, axisUp = 2; /* Z-up: XY plane */
    if (upAxis == 1)
    {
        axisU = 0;
        axisV = 2;
        axisUp = 1;
    } /* Y-up: XZ */
    else if (upAxis == 0)
    {
        axisU = 1;
        axisV = 2;
        axisUp = 0;
    } /* X-up: YZ */
    static const float s_kCorners[g_kGridVertexCount][2] = {
        { -1.0f, -1.0f }, { 1.0f, -1.0f }, { 1.0f, 1.0f }, { -1.0f, -1.0f }, { 1.0f, 1.0f }, { -1.0f, 1.0f },
    };
    for (int i = 0; i < g_kGridVertexCount; i++)
    {
        float* v = out + i * g_kGridVertexFloats;
        const float u = s_kCorners[i][0] * g_kGridExtent;
        const float w = s_kCorners[i][1] * g_kGridExtent;
        v[axisU] = u;
        v[axisV] = w;
        v[axisUp] = 0.0f;
        v[3] = u;
        v[4] = w;
        for (int c = 0; c < 3; c++)
        {
            v[5 + c] = s_kAxisColor[axisU][c];
            v[8 + c] = s_kAxisColor[axisV][c];
        }
    }
}
} // namespace

// Each resolution keeps its attachments together. Cache entries contain GL names
// only; their owner destroys them while the creating context is current.
struct FrameTargets
{
    /* With samples > 1, renderFbo is multisampled and resolves into flatFbo, whose depth is renderDepth; otherwise
     * renderFbo draws straight into renderColor and renderDepth. */
    unsigned renderFbo = 0, renderColor = 0, renderDepth = 0;
    unsigned msaaDepth = 0, flatFbo = 0, flatColor = 0;
    int samples = 0;
    unsigned resolveFbo = 0, resolveColor = 0;
    int fboW = 0, fboH = 0;
    unsigned aoFbo = 0, aoNormal = 0, aoDepth = 0;
    int aoW = 0, aoH = 0;
    unsigned packPbo = 0;

    size_t byteSize() const
    {
        const size_t pixels = static_cast<size_t>(fboW) * fboH;
        return pixels * 8 * (samples > 1 ? samples + 1 : 1) + static_cast<size_t>(aoW) * aoH * 8 +
               pixels * (packPbo ? 8 : 4);
    }
};

static void destroyFrameTargets(FrameTargets& targets)
{
    glDeleteFramebuffers(1, &targets.renderFbo);
    glDeleteRenderbuffers(1, &targets.renderColor);
    glDeleteTextures(1, &targets.renderDepth);
    glDeleteRenderbuffers(1, &targets.msaaDepth);
    glDeleteFramebuffers(1, &targets.flatFbo);
    glDeleteRenderbuffers(1, &targets.flatColor);
    glDeleteFramebuffers(1, &targets.resolveFbo);
    glDeleteTextures(1, &targets.resolveColor);
    glDeleteFramebuffers(1, &targets.aoFbo);
    glDeleteTextures(1, &targets.aoNormal);
    glDeleteTextures(1, &targets.aoDepth);
    glDeleteBuffers(1, &targets.packPbo);
    targets = {};
}

struct LiteGlRenderer
{
    LiteGlRendererDesc desc{};
    ovstage_instance_t* stage = nullptr;
    LiteGlCamera cam{};
    bool camValid = false;
    int pullPaused = 0;
    ovstage_ordinal_t lastOrdinal = 0;
    ovstage_ordinal_t lastShadowOrdinal = static_cast<ovstage_ordinal_t>(-1); /* shadow map is camera-independent */
    bool firstRender = true;
    std::string envPath; /* host IBL override HDR ("" = none) */
    float envIntensity = 1.0f;
    bool envLoaded = false;
    bool envFailed = false;
    bool envDirty = false;
    /* The environment actually loaded on the GPU right now, so a rebuilt scene
     * whose DomeLight changed reloads and one whose dome did not keeps its
     * textures. Source: 0 = none, 1 = host liteGlSetEnvironment, 2 = an
     * authored UsdLuxDomeLight. See applyEnvironment(). */
    int envSource = 0;
    /* Initialized to the request applyEnvironment() computes for "no
     * environment", so a dome-free scene never even enters that branch: the
     * no-environment GPU state (fallback rig on, neutral tone, no IBL) is
     * already what renderer creation establishes, and re-applying it would be
     * a pointless per-renderer no-op. */
    std::string envAppliedPath;
    float envAppliedIntensity = 1.0f;
    float envAppliedColor[3] = { 1.0f, 1.0f, 1.0f };
    /* Every non-dome light prim in the scene: the ones lite.gl can evaluate
     * (sceneLights) plus the ones it had to drop (Scene::nlightsUnsupported).
     * Part of the reload key because envOwnsLighting is a function of exactly
     * this count, and a rebuild -- or the transform fast lane, which re-reads
     * the light set at liteGlRefreshTransforms():1341 -- can add or remove a
     * light without touching the dome, which flips ownership while the dome
     * request itself stays byte-identical. */
    int envAppliedNlights = 0;
    /* The environment is the scene's whole lighting rig, so the synthetic
     * MuJoCo headlight and hemisphere fill stand down (applyEnvironment).
     * Distinct from envLoaded: a dome that shares the stage with authored
     * lights is loaded and contributes its real radiance on top of a fill rig
     * that stays. */
    bool envOwnsLighting = false;

    EglHeadless* egl = nullptr;
    Gpu* gpu = nullptr;
    GpuPipeline pipe = nullptr;
    GpuPipeline shadowPipe = nullptr; /* depth-only pass for shadow maps */
    /* Procedural MuJoCo ground checker for floor-named meshes with no resolved
     * appearance (MeshClassification.hpp::isFloorMesh; env
     * ISAACSIM_LITE_GL_FLOOR_CHECKER). Default OFF: lite.gl exists to be a drop-in
     * for official ovrtx 0.4, official has no counterpart, and leaving it on
     * made any scene with an unmaterialed floor-named prim impossible to
     * pixel-compare -- measured 89% of the whole lite-gl-vs-official frame-0
     * divergence on the spot orbit scene (MAE 52.16 -> 5.52, 86.6% -> 1.4% of
     * pixels differing by >32; `max` stays 207, that residual is the contact
     * shadow lite.gl does not cast). Set ISAACSIM_LITE_GL_FLOOR_CHECKER=1 for the MuJoCo
     * look -- with it set, frames are bit-identical to the pre-switch build,
     * 12/12 by md5 on that same orbit. */
    int floorChecker = 0;
    /* Back-face culling of gprims with doubleSided=false (env
     * ISAACSIM_LITE_GL_BACKFACE_CULL; applyMeshSidedness). Default OFF -- i.e. lite.gl
     * draws BOTH sides of every mesh, and doubleSided only ever mattered here
     * as a culling hint.
     *
     * UsdGeomGprim (gprim.h:170-190) does not require the cull: it says only
     * that "some renderers derive significant optimizations by considering
     * these surfaces to have only a single outward side", and defines
     * doubleSided=true as the instruction to DISABLE that optimization. So
     * culling on doubleSided=false is permitted, not mandated -- and neither
     * of the two reference implementations takes it. Official ovrtx 0.4 draws
     * the away-facing face, and so does OpenUSD's own Hydra Storm
     * (`usdrecord --renderer GL`), which the same paragraph promises "always
     * will" provide forward-facing normals on each side. 2 of 3 renderers
     * drew it and lite.gl was the outlier, which for a library whose whole
     * purpose is to substitute for ovrtx 0.4 is the defect.
     *
     * Measured, 3-quad control (+Z single-sided, -Z single-sided, -Z
     * doubleSided; camera above): lite.gl drew 2 of 3, missing exactly the
     * away-facing single-sided quad (0 green pixels of official's 1057), at
     * 2.8% coverage against official's 4.4%. On Kitchen_set, whose ceiling
     * `Arch_grp/Kitchen_1/Geom/Ceiling/pPlane5`+`pPlane20` are single quads
     * with a -Z normal that the orbit camera sees from behind, lite.gl rendered
     * straight through the roof into the room: orbit frame_000 28.63% of
     * pixels differing from official, MAE 33.99.
     *
     * Lighting is already two-sided and needed no shader change: the PBR
     * fragment shader flips N when dot(N, V) < 0 (shaders_gles.h, "Two-sided
     * rendering"), which is exactly the forward-facing-normal-per-side
     * behavior gprim.h ascribes to the reference GL renderer.
     *
     * Set ISAACSIM_LITE_GL_BACKFACE_CULL=1 to take the optimization back on closed-mesh
     * content where the hidden back halves are pure fill-rate waste; =0 pins
     * it off. It is a fill-rate/parity trade, not a correctness knob, so the
     * parity-correct state is the default. */
    int backfaceCull = 0;
    /* Grid + axes overlay (LiteGl.h::liteGlSetGridOverlay). Default OFF so
     * every existing offscreen capture stays bit-identical; resources are
     * created lazily on the first ENABLED frame and rebuilt when the scene's
     * up axis changes (the quad bakes the plane orientation). */
    int gridOverlay = 0;
    GpuPipeline gridPipe = nullptr;
    GpuBuffer gridVb = nullptr;
    int gridVbUpAxis = -1;
    int w = 0, h = 0;
    int meshUboCap = 0;
    bool retainedScene = true;
    bool retainedBatches = true;
    bool retainedBatchesActive = false;
    bool meshDataDirty = true;
    bool shadowDataDirty = true;
    bool batchLayoutDirty = true;
    bool meshViewValid = false;
    M4 meshViewProjection{};
    int uploadedLightCount = -1;
    std::array<GpuLight, GPU_MAX_SCENE_LIGHTS> uploadedLights{};
    /* Multisampled render target the meshes draw into, and the w x h resolve target it is resolved into.
     * Recreated only when dimensions change. */
    FrameTargets targets;
    std::vector<FrameTargets> targetCache;
    struct ExportSlot
    {
        GLuint texture = 0;
#if defined(__linux__)
        EGLImageKHR eglImage = EGL_NO_IMAGE_KHR;
#endif
        int width = 0, height = 0;
        std::shared_ptr<isaacsim::rendering::presentation::DmaBufImage> image;
    };
    std::vector<ExportSlot> exportSlots;
    bool exportEnabled = false;
    std::shared_ptr<const isaacsim::rendering::presentation::DmaBufImage> renderedTexture;
    GpuPipeline aoPipe = nullptr;
    /* Master switch (env ISAACSIM_LITE_GL_AO, default ON). 0 skips the prepass entirely, so
     * the frame is produced by exactly the GL command stream a build without any
     * of this would produce -- the escape hatch if AO is ever implicated in a
     * parity regression. */
    int aoEnabled = 1;
    /* SSAO tuning, all env-overridable (ISAACSIM_LITE_GL_AO_RADIUS / _BIAS / _INTENSITY /
     * _STRENGTH) so parity can be swept without a rebuild.
     *
     * radius is in STAGE UNITS and is the one knob that has to suit the scene:
     * it is the distance within which geometry counts as occluding. 0.6 suits
     * the metres-per-unit robotics scenes this renderer exists for (the G1's
     * links are 0.05-0.2 m and the probe spheres are r=0.4); a scene authored
     * in centimetres wants 100x that.
     *
     * radius=0.6 / intensity=1.0 was CHOSEN on the probe set, against official,
     * because it lands probe_no_occluder at min 62 / mean 218.2 where official
     * is 64 / 219.4 -- that fixture has nothing to occlude against, so agreeing
     * there is the evidence the estimator is calibrated rather than merely
     * dark. intensity=2.0 reaches deeper crevices but takes that same fixture
     * to min 49, i.e. it buys contrast by inventing occlusion. */
    float aoRadius = 0.6f;
    float aoBias = 0.02f;
    float aoIntensity = 1.0f;
    float aoStrength = 1.0f;
    /* Optional PBO transfer, completed before publishing this frame. The legacy
     * environment name is retained, but never trades away ordinal correctness. */
    int asyncReadback = -1; /* -1 unset; resolved from env once */
    /* Depth AOV capture (LiteGl.h): while enabled, every successful headless
     * render_frame also reads the depth buffer back as linear image-plane
     * distance (stage units; +inf = no hit). haveDepth describes the LAST
     * frame only; adopted-path renders invalidate it. */
    int depthCapture = 0;
    bool haveDepth = false;
    int depthW = 0, depthH = 0;
    std::vector<float> depthHost;
    std::vector<unsigned char> depthPackStaging; /* packed RGBA8 readback scratch */
    /* GL-context mode: -1 unset, 0 headless (lite.gl owns an EGL pbuffer context, render_frame
     * reads back to a host buffer), 1 adopt (render_to_texture runs in the CALLER's already-
     * current GL context -- e.g. a Qt QOpenGLWidget -- and returns the resolve texture). */
    int glAdopt = -1;
    bool msaaUnavailable = false; /* multisampled targets failed on this context; render single-sample */
    uintptr_t adoptedContextId = 0; /* pinned on first successful adopt */
    bool overlayInitialized = false;

    Scene scene{};
    /* lite_gl_scene's auxiliary accessors expose build-scratch storage.  Snapshot
     * every payload into the renderer immediately after a successful build;
     * cached frames must never consult whichever scene another renderer built
     * most recently.  Texture descriptors point into sceneTexturePixels. */
    std::vector<GpuMaterialParams> sceneMaterials;
    std::vector<std::vector<unsigned char>> sceneTexturePixels;
    std::vector<GpuTextureData> sceneTextures;
    std::vector<GpuLight> sceneLights;
    /* Parallel to sceneLights: each light's prim path and the extents its pose scales by. */
    std::vector<std::string> sceneLightPaths;
    std::vector<LiteGlSceneLightFrame> sceneLightFrames;
    bool topoBuilt = false; /* geometry + GL buffers cached */
    bool expandedInstances = false;
    /* Clip planes actually used by the LAST render's projection, fitted per
     * frame to the camera + scene bounds (computeClipPlanes). The depth-AOV
     * linearization must invert the SAME projection, so it reads these rather
     * than the kLiteGl*Plane fallbacks. */
    float curZnear = g_kLiteGlNearPlane;
    float curZfar = g_kLiteGlFarPlane;
    /* Set by liteGlRefreshMaterials after a CPU-side re-resolution: the next
     * render_frame replaces the GPU material state (gpuReplaceMaterials)
     * on the render thread before drawing. Full rebuilds clear it — they
     * re-upload everything anyway. */
    bool materialsDirty = false;
    /* The cache is the sole owner of mesh GL objects. Draw-index arrays below are
     * non-owning views and are therefore safe to discard when a scene is replaced.
     *
     * Entries retain every source byte that can affect the uploaded vertex/index
     * payload. Reuse requires exact byte equality, not a sampled hash: normals-only
     * and bounds-preserving edits cannot go stale. A vector (rather than a path-keyed
     * map) permits unnamed meshes and multiple different payloads with the same path.
     * Identical same-path entries, including PointInstancer clones, share one owner. */
    struct GlMeshEntry
    {
        GpuBuffer vb = nullptr;
        GpuBuffer ib = nullptr;
        unsigned vao = 0;
        /* Hash of the payload below; equal payloads share one entry whatever prim they come from. */
        uint64_t payloadHash = 0;
        std::vector<float> positions;
        std::vector<float> normals;
        std::vector<float> colors;
        std::vector<float> texcoords;
        std::vector<uint32_t> indices;
        bool hasNormals = false;
        bool hasColors = false;
        bool hasTexcoords = false;
        bool used = false;
    };
    std::vector<GlMeshEntry> glCache;

    std::vector<GpuBuffer> meshVb, meshIb; /* per-mesh, uploaded once */
    std::vector<uint8_t> meshIsFloor; /* cached ground flag (path test, once) */
    std::vector<uint8_t> viewVisible; /* current camera visibility; shadow casters use the full scene */
    std::vector<isaacsim::rendering::lite::gl::details::CullingBounds> cullingBounds;
    bool spatialCulling = true;
    bool visibilityValid = false;
    M4 visibilityViewProjection{};
    isaacsim::rendering::lite::gl::details::SpatialIndex spatialIndex;
    std::vector<isaacsim::rendering::lite::gl::details::SpatialBounds> spatialBounds;
    std::vector<unsigned> meshVao; /* per-mesh VAO: baked attribs (one bind/draw) */
    struct MeshBatch
    {
        int meshIndex = 0;
        int firstSlot = 0;
        int count = 0;
    };
    std::vector<int> gatheredMeshes;
    std::vector<MeshBatch> opaqueBatches;
    std::vector<MeshBatch> ambientOcclusionBatches;
    bool gatheredBatches = false;
    size_t meshCount = 0, triCount = 0;
    size_t drawCount = 0; /* mesh draw calls in the last frame, all passes (ISAACSIM_LITE_GL_PROFILE) */
    uint64_t structureGen = 0;
};

static bool finiteOrderedBounds(const float lower[3], const float upper[3])
{
    for (int component = 0; component < 3; ++component)
    {
        if (!std::isfinite(lower[component]) || !std::isfinite(upper[component]) || lower[component] > upper[component])
        {
            return false;
        }
    }
    return true;
}

/* ---- Shadow-atlas frustum fitting ----
 *
 * The single most important number in a shadow map is the world size of one
 * texel, and lite.gl used to derive it from the WHOLE scene: a symmetric ortho
 * cube of half-extent 1.3 * the scene's bounding-sphere radius. That is fine
 * for a tabletop and catastrophic for a locomotion scene, because those author
 * a ground plane far larger than anything on it. Measured on this bench,
 * spot_view.usda + render_orbit's OrbitSun:
 *
 *   scene bounds     = the 200 x 200 m `def Plane "GroundCollider"`
 *   -> radius 141.4 m, ortho half-extent 183.8 m, span 367.7 m
 *   -> 2048 map      = 179 mm per texel, and Spot's whole body is ~1.1 m
 *   -> ortho depth   = [0.01, 565.7], so the fixed 0.0065 window-depth bias
 *                      is 3.68 METRES of world depth -- five times the
 *                      robot's height. The map was rendered every frame and
 *                      then biased out of existence.
 *
 * Both failures are the same root cause and both are fixed by fitting to the
 * CASTERS rather than to the scene. Note the fit is exact, not a heuristic
 * margin: for a directional light the shadow of a caster travels along the
 * light-space z axis, so it lands inside that caster's light-space x/y box by
 * construction, at any obliquity. Receivers outside the box are lit, which is
 * right -- nothing casts over them. The depth range still spans the whole
 * scene so a receiver behind the casters is testable, and the bias is derived
 * from the tile's own texel footprint instead of being a constant that means a
 * different world distance in every scene. */

/* Meshes that are environment-scale relative to the scene's median mesh are
 * receivers, not the thing the map should resolve. Rather than a name test
 * (lite.gl already has one of those, and divergence #3 is what it cost), rank by
 * AABB diagonal and drop the outliers: a ground plane is 283 m of diagonal
 * against a robot link's 0.2 m, a factor of 1400. g_kShadowCoreRatio is
 * deliberately loose so a room's WALLS -- a few times the props, not a
 * thousand -- stay in the fit and keep casting. */
static constexpr float g_kShadowCoreRatio = 12.0f;
/* Then re-admit context around the casters, bounded: the fitted box is grown
 * to this multiple of its own half-extent before being clipped back to the
 * real scene bounds, so a modest ground still receives beyond the robot's
 * silhouette without a 200 m plane dragging the extent with it. */
static constexpr float g_kShadowContextGrowth = 3.0f;
/* Depth bias, in TEXELS of the tile's own world footprint. Scale-free by
 * construction: 2 texels is 2 texels whether a texel is 5 mm or 5 m. */
static constexpr float g_kShadowBiasTexels = 2.0f;

/* Fit one shadow-casting light's view-projection.
 *   coreLo/hi  the caster box the map should resolve (world AABB)
 *   sceneLo/hi the full drawable bounds, used only to extend the depth range
 *   tilePx     the atlas tile edge, for the texel-derived bias
 * Returns false for light kinds with no supported map (Sphere: needs a cube
 * or dual-paraboloid map, not one frustum). */
static bool buildShadowLightVp(const GpuLight& light,
                               const float coreLo[3],
                               const float coreHi[3],
                               const float sceneLo[3],
                               const float sceneHi[3],
                               int tilePx,
                               M4* outVp,
                               float* outBias)
{
    if (!outVp || !outBias)
    {
        return false;
    }
    const bool distant = (light.kind == 1);
    const bool rect = (light.kind == 0);
    if (!distant && !rect)
    {
        return false;
    }

    double fwd[3] = { light.normal[0], light.normal[1], light.normal[2] };
    double fn = std::sqrt(fwd[0] * fwd[0] + fwd[1] * fwd[1] + fwd[2] * fwd[2]);
    if (!(fn > 1e-8))
    {
        fwd[0] = 0.0;
        fwd[1] = 0.0;
        fwd[2] = -1.0;
        fn = 1.0;
    }
    fwd[0] /= fn;
    fwd[1] /= fn;
    fwd[2] /= fn;

    double up[3] = { 0.0, 0.0, 1.0 };
    if (std::fabs(fwd[2]) > 0.95)
    {
        up[0] = 0.0;
        up[1] = 1.0;
        up[2] = 0.0;
    }

    /* Grow the caster box by g_kShadowContextGrowth about its own center, then
     * clip to the scene: context without the scene's own extent. */
    float lo[3], hi[3];
    for (int a = 0; a < 3; ++a)
    {
        const float c = 0.5f * (coreLo[a] + coreHi[a]);
        const float h = 0.5f * (coreHi[a] - coreLo[a]) * g_kShadowContextGrowth;
        lo[a] = std::max(c - h, sceneLo[a]);
        hi[a] = std::min(c + h, sceneHi[a]);
        if (!(hi[a] > lo[a]))
        {
            lo[a] = c - 1e-3f;
            hi[a] = c + 1e-3f;
        }
    }

    const double cx = 0.5 * (static_cast<double>(lo[0]) + hi[0]);
    const double cy = 0.5 * (static_cast<double>(lo[1]) + hi[1]);
    const double cz = 0.5 * (static_cast<double>(lo[2]) + hi[2]);
    const double sdx = static_cast<double>(sceneHi[0]) - sceneLo[0];
    const double sdy = static_cast<double>(sceneHi[1]) - sceneLo[1];
    const double sdz = static_cast<double>(sceneHi[2]) - sceneLo[2];
    double sceneDiag = std::sqrt(sdx * sdx + sdy * sdy + sdz * sdz);
    if (!(sceneDiag > 1e-5))
    {
        sceneDiag = 1.0;
    }

    double eye[3], tgt[3] = { cx, cy, cz };
    if (distant)
    {
        /* Park the light origin outside the whole scene along -shine, so every
         * scene point is in front of the near plane no matter which corner. */
        eye[0] = cx - fwd[0] * sceneDiag;
        eye[1] = cy - fwd[1] * sceneDiag;
        eye[2] = cz - fwd[2] * sceneDiag;
    }
    else
    {
        eye[0] = light.position[0];
        eye[1] = light.position[1];
        eye[2] = light.position[2];
    }
    const M4 view = lookAt(eye, tgt, up);

    /* Light-space extents. x/y come from the fitted box only; the depth range
     * spans the FULL scene so a receiver behind the casters still resolves. */
    float minx = FLT_MAX, maxx = -FLT_MAX, miny = FLT_MAX, maxy = -FLT_MAX;
    float nearD = FLT_MAX, farD = -FLT_MAX; /* distances in front of the light */
    float maxTan = 0.0f;
    auto accumulate = [&](const float bLo[3], const float bHi[3], bool lateral)
    {
        for (int i = 0; i < 8; ++i)
        {
            const float p[3] = {
                (i & 1) ? bHi[0] : bLo[0],
                (i & 2) ? bHi[1] : bLo[1],
                (i & 4) ? bHi[2] : bLo[2],
            };
            const float qx = view.m[0] * p[0] + view.m[1] * p[1] + view.m[2] * p[2] + view.m[3];
            const float qy = view.m[4] * p[0] + view.m[5] * p[1] + view.m[6] * p[2] + view.m[7];
            const float qz = view.m[8] * p[0] + view.m[9] * p[1] + view.m[10] * p[2] + view.m[11];
            const float d = -qz; /* GL view space looks down -Z */
            if (d < nearD)
            {
                nearD = d;
            }
            if (d > farD)
            {
                farD = d;
            }
            if (!lateral)
            {
                continue;
            }
            if (qx < minx)
            {
                minx = qx;
            }
            if (qx > maxx)
            {
                maxx = qx;
            }
            if (qy < miny)
            {
                miny = qy;
            }
            if (qy > maxy)
            {
                maxy = qy;
            }
            if (d > 1e-4f)
            {
                const float t = std::max(std::fabs(qx), std::fabs(qy)) / d;
                if (t > maxTan)
                {
                    maxTan = t;
                }
            }
        }
    };
    accumulate(lo, hi, true);
    accumulate(sceneLo, sceneHi, false);
    if (!(maxx > minx) || !(maxy > miny) || !(farD > nearD))
    {
        return false;
    }

    /* Square the lateral box so one texel is square, then a small margin. */
    float half = 0.5f * std::max(maxx - minx, maxy - miny);
    half *= 1.04f;
    if (!(half > 1e-6f))
    {
        half = 1e-6f;
    }
    const float mx = 0.5f * (minx + maxx), my = 0.5f * (miny + maxy);

    const float zm = std::max(0.01f * (farD - nearD), 1e-3f);
    float zn = nearD - zm;
    const float zf = farD + zm;
    if (!(zn > 0.0f))
    {
        zn = std::max(zf * 1e-5f, 1e-4f);
    }

    if (distant)
    {
        *outVp = mul(ortho(mx - half, mx + half, my - half, my + half, zn, zf), view);
        /* World bias -> window depth. An ortho map's window depth is linear in
         * distance, so the conversion is exactly 1/(zf - zn). */
        const float texelWorld = (2.0f * half) / static_cast<float>(std::max(tilePx, 1));
        *outBias = (g_kShadowBiasTexels * texelWorld) / (zf - zn);
    }
    else
    {
        /* Symmetric perspective covering the fitted box from the light's own
         * position. Window depth is nonlinear here, so the world-bias
         * conversion above does not apply; use a small constant and let the
         * shader's NdotL term and the map's polygon offset do the rest. */
        float t = std::min(maxTan * 1.15f + 1e-3f, 57.0f);
        M4 proj{};
        proj.m[0] = 1.0f / t;
        proj.m[5] = 1.0f / t;
        proj.m[10] = -(zf + zn) / (zf - zn);
        proj.m[11] = -2.0f * zf * zn / (zf - zn);
        proj.m[14] = -1.0f;
        *outVp = mul(proj, view);
        *outBias = 0.0015f;
    }
    return std::isfinite(outVp->m[0]) && std::isfinite(*outBias);
}

/* Scene.nmeshes includes PointInstancer prototype storage that is deliberately
 * retained but never drawn.  Such a scene has sentinel aggregate bounds and
 * must not seed either public bounds or the light-space shadow matrix. */
static bool sceneHasDrawableBounds(const Scene& scene)
{
    if (scene.nmeshes <= 0 || !scene.meshes || !finiteOrderedBounds(scene.boundsMin, scene.boundsMax))
    {
        return false;
    }
    for (int index = 0; index < scene.nmeshes; ++index)
    {
        const SceneMesh& mesh = scene.meshes[index];
        if (mesh.visible && !mesh.isProtoOnly && mesh.nvertices > 0 && mesh.nindices >= 3 && mesh.positions &&
            mesh.indices)
        {
            return true;
        }
    }
    return false;
}

/* Bound dimensions before any GL allocation. The backend-wide portable ceiling plus aggregate limit prevents a
 * legal-but-hostile skinny or square request from committing unbounded multisampled color/depth storage. */
constexpr int g_kMsaaSamples = 4;
constexpr int g_kMaxRenderDimension = 16384;
constexpr uint64_t g_kMaxRenderSamples = 64ull * 1024ull * 1024ull;

static bool validateRenderDimensions(int width, int height)
{
    if (width <= 0 || height <= 0)
    {
        g_err = "render dimensions must be positive";
        return false;
    }
    if (width > g_kMaxRenderDimension || height > g_kMaxRenderDimension)
    {
        g_err = "render dimensions exceed the portable limit";
        return false;
    }
    if (static_cast<uint64_t>(width) * static_cast<uint64_t>(height) * g_kMsaaSamples > g_kMaxRenderSamples)
    {
        g_err = "render target exceeds the portable sample limit";
        return false;
    }
    return true;
}

static bool validateCamera(const LiteGlCamera& camera)
{
    for (int component = 0; component < 3; ++component)
    {
        if (!std::isfinite(camera.eye[component]) || !std::isfinite(camera.target[component]) ||
            !std::isfinite(camera.up[component]))
        {
            g_err = "camera vectors must be finite";
            return false;
        }
    }
    const double forward[3] = {
        camera.target[0] - camera.eye[0],
        camera.target[1] - camera.eye[1],
        camera.target[2] - camera.eye[2],
    };
    const double forwardNorm = std::hypot(std::hypot(forward[0], forward[1]), forward[2]);
    const double upNorm = std::hypot(std::hypot(camera.up[0], camera.up[1]), camera.up[2]);
    if (!std::isfinite(forwardNorm) || !std::isfinite(upNorm) || forwardNorm <= 1e-12 || upNorm <= 1e-12)
    {
        g_err = "camera eye/target direction and up vector must be non-zero";
        return false;
    }
    const double side[3] = {
        forward[1] * camera.up[2] - forward[2] * camera.up[1],
        forward[2] * camera.up[0] - forward[0] * camera.up[2],
        forward[0] * camera.up[1] - forward[1] * camera.up[0],
    };
    const double sideNorm = std::hypot(std::hypot(side[0], side[1]), side[2]);
    if (!std::isfinite(sideNorm) || sideNorm <= 1e-12 * forwardNorm * upNorm)
    {
        g_err = "camera up vector must not be parallel to the view direction";
        return false;
    }
    constexpr double pi = 3.14159265358979323846;
    if (!std::isfinite(camera.fovYRad) || camera.fovYRad <= 0.0 || camera.fovYRad >= pi)
    {
        g_err = "camera field of view must be finite and in (0, pi)";
        return false;
    }
    return true;
}

/* Copy the scene's light paths and frames for the renderer. Throws std::bad_alloc, or std::length_error when the
 * scene's light records disagree; the caller assigns the results only after the copy succeeded. */
static void copySceneLightFrames(size_t lightCount,
                                 std::vector<std::string>* paths,
                                 std::vector<LiteGlSceneLightFrame>* frames)
{
    size_t frameCount = 0;
    const LiteGlSceneLightFrame* source = liteGlSceneLightFrames(&frameCount);
    if (frameCount != lightCount)
    {
        throw std::length_error("lite.gl scene light frames do not match its lights");
    }
    paths->clear();
    frames->assign(source, source + lightCount);
    for (size_t index = 0; index < lightCount; ++index)
    {
        const char* path = liteGlSceneLightPath(static_cast<int>(index));
        if (!path)
        {
            throw std::length_error("lite.gl scene light paths do not match its lights");
        }
        paths->emplace_back(path);
    }
}

static bool snapshotSceneAuxiliaries(LiteGlRenderer* r)
{
    const GpuMaterialParams* materials = nullptr;
    const GpuTextureData* textures = nullptr;
    const GpuLight* lights = nullptr;
    const int materialCount = liteGlSceneMaterials(&materials);
    const int textureCount = liteGlSceneTextures(&textures);
    const int lightCount = liteGlSceneLights(&lights);
    if (materialCount < 0 || textureCount < 0 || lightCount < 0 || (materialCount > 0 && !materials) ||
        (textureCount > 0 && !textures) || (lightCount > 0 && !lights))
    {
        g_err = "invalid lite.gl scene auxiliary snapshot";
        return false;
    }

    try
    {
        std::vector<GpuMaterialParams> materialSnapshot;
        std::vector<std::vector<unsigned char>> pixelSnapshot(static_cast<size_t>(textureCount));
        std::vector<GpuTextureData> textureSnapshot(static_cast<size_t>(textureCount));
        std::vector<GpuLight> lightSnapshot;
        std::vector<std::string> lightPaths;
        std::vector<LiteGlSceneLightFrame> lightFrames;
        copySceneLightFrames(static_cast<size_t>(lightCount), &lightPaths, &lightFrames);
        if (materialCount > 0)
        {
            materialSnapshot.assign(materials, materials + static_cast<size_t>(materialCount));
        }
        if (lightCount > 0)
        {
            lightSnapshot.assign(lights, lights + static_cast<size_t>(lightCount));
        }
        for (int index = 0; index < textureCount; ++index)
        {
            const GpuTextureData& source = textures[index];
            if (source.width <= 0 || source.height <= 0 || !source.pixels)
            {
                g_err = "invalid lite.gl scene texture snapshot";
                return false;
            }
            const size_t width = static_cast<size_t>(source.width);
            const size_t height = static_cast<size_t>(source.height);
            if (width > std::numeric_limits<size_t>::max() / height ||
                width * height > std::numeric_limits<size_t>::max() / 4)
            {
                g_err = "lite.gl scene texture snapshot size overflow";
                return false;
            }
            const size_t byteCount = width * height * 4;
            pixelSnapshot[static_cast<size_t>(index)].assign(source.pixels, source.pixels + byteCount);
            textureSnapshot[static_cast<size_t>(index)] = source;
            textureSnapshot[static_cast<size_t>(index)].pixels = pixelSnapshot[static_cast<size_t>(index)].data();
        }

        r->sceneMaterials.swap(materialSnapshot);
        r->sceneTexturePixels.swap(pixelSnapshot);
        r->sceneTextures.swap(textureSnapshot);
        r->sceneLights.swap(lightSnapshot);
        r->sceneLightPaths.swap(lightPaths);
        r->sceneLightFrames.swap(lightFrames);
        return true;
    }
    catch (const std::bad_alloc&)
    {
        g_err = "allocating lite.gl renderer scene auxiliaries failed";
        return false;
    }
    catch (const std::length_error& error)
    {
        g_err = error.what();
        return false;
    }
}

static const char* glErrorName(GLenum err)
{
    switch (err)
    {
    case GL_INVALID_ENUM:
        return "GL_INVALID_ENUM";
    case GL_INVALID_VALUE:
        return "GL_INVALID_VALUE";
    case GL_INVALID_OPERATION:
        return "GL_INVALID_OPERATION";
    case GL_INVALID_FRAMEBUFFER_OPERATION:
        return "GL_INVALID_FRAMEBUFFER_OPERATION";
    case GL_OUT_OF_MEMORY:
        return "GL_OUT_OF_MEMORY";
    default:
        return "unknown";
    }
}

/* OpenGL commands do not return status.  Turn every error raised inside a lite.gl
 * render boundary into the C API's explicit failure result instead of letting a
 * failed draw/blit look like a successful (but blank) frame. */
static bool glErrorsOk(const char* where)
{
    GLenum first = glGetError();
    if (first == GL_NO_ERROR)
    {
        return true;
    }
    int count = 1;
    while (glGetError() != GL_NO_ERROR)
    {
        ++count;
    }
    char msg[256];
    std::snprintf(msg, sizeof(msg), "%s: %s (0x%04x)%s", where, glErrorName(first), static_cast<unsigned>(first),
                  count > 1 ? " (additional GL errors drained)" : "");
    g_err = msg;
    return false;
}

static void glDiscardErrors()
{
    while (glGetError() != GL_NO_ERROR)
    {
    }
}

static bool ensureGlFunctionsLoaded()
{
#if defined(_WIN32) || defined(__linux__)
    if (!liteGlGlLoad())
    {
        g_err = "failed to load OpenGL functions for the current context";
        return false;
    }
#endif
    return true;
}

static bool glFramebufferComplete(GLenum target, const char* label)
{
    GLenum status = glCheckFramebufferStatus(target);
    if (status == GL_FRAMEBUFFER_COMPLETE)
    {
        return true;
    }
    char msg[192];
    std::snprintf(msg, sizeof(msg), "%s incomplete (0x%04x)", label, static_cast<unsigned>(status));
    g_err = msg;
    return false;
}

static bool validateAdoptedContext(const LiteGlRenderer* r, const char* operation)
{
    uintptr_t current = liteGlEglHeadlessCurrentContextId();
    if (!current)
    {
        g_err = std::string(operation) + ": no current GL context";
        return false;
    }
    if (r->adoptedContextId && current != r->adoptedContextId)
    {
        g_err = std::string(operation) + ": current GL context does not match the renderer's adopted context";
        return false;
    }
    return true;
}

template <typename T>
static bool exactPayloadEquals(const std::vector<T>& stored, const T* source, size_t count)
{
    return stored.size() == count &&
           (count == 0 || (source && std::memcmp(stored.data(), source, count * sizeof(T)) == 0));
}

/* Hash of the attribute flags and every payload byte the cache entry snapshots, eight
 * bytes at a time. It only spreads candidates across buckets: cacheEntryMatches still
 * compares payloads exactly, so a collision costs a comparison, never a wrong match. */
static uint64_t meshPayloadHash(const SceneMesh& mesh)
{
    uint64_t hash = 14695981039346656037ULL;
    auto mixWord = [&hash](uint64_t word)
    {
        hash = (hash ^ word) * 1099511628211ULL;
        hash ^= hash >> 32;
    };
    auto mix = [&mixWord](const void* data, size_t bytes)
    {
        const unsigned char* cursor = static_cast<const unsigned char*>(data);
        mixWord(bytes);
        for (; bytes >= sizeof(uint64_t); bytes -= sizeof(uint64_t), cursor += sizeof(uint64_t))
        {
            uint64_t word;
            std::memcpy(&word, cursor, sizeof(word));
            mixWord(word);
        }
        uint64_t tail = 0;
        std::memcpy(&tail, cursor, bytes);
        mixWord(tail);
    };
    const size_t vertexCount = static_cast<size_t>(mesh.nvertices);
    mixWord((mesh.normals ? 1u : 0u) | (mesh.colors ? 2u : 0u) | (mesh.texcoords ? 4u : 0u));
    mix(mesh.positions, vertexCount * 3 * sizeof(float));
    if (mesh.normals)
    {
        mix(mesh.normals, vertexCount * 3 * sizeof(float));
    }
    if (mesh.colors)
    {
        mix(mesh.colors, vertexCount * 3 * sizeof(float));
    }
    if (mesh.texcoords)
    {
        mix(mesh.texcoords, vertexCount * 2 * sizeof(float));
    }
    mix(mesh.indices, static_cast<size_t>(mesh.nindices) * sizeof(uint32_t));
    return hash;
}

static bool cacheEntryMatches(const LiteGlRenderer::GlMeshEntry& entry, const SceneMesh& mesh)
{
    if (entry.hasNormals != (mesh.normals != nullptr) || entry.hasColors != (mesh.colors != nullptr) ||
        entry.hasTexcoords != (mesh.texcoords != nullptr))
    {
        return false;
    }
    const size_t vertexCount = static_cast<size_t>(mesh.nvertices);
    const size_t indexCount = static_cast<size_t>(mesh.nindices);
    return exactPayloadEquals(entry.positions, mesh.positions, vertexCount * 3) &&
           exactPayloadEquals(entry.normals, mesh.normals, entry.hasNormals ? vertexCount * 3 : 0) &&
           exactPayloadEquals(entry.colors, mesh.colors, entry.hasColors ? vertexCount * 3 : 0) &&
           exactPayloadEquals(entry.texcoords, mesh.texcoords, entry.hasTexcoords ? vertexCount * 2 : 0) &&
           exactPayloadEquals(entry.indices, mesh.indices, indexCount);
}

static void destroyGlMeshEntry(Gpu* gpu, LiteGlRenderer::GlMeshEntry& entry)
{
    if (entry.vao)
    {
        glDeleteVertexArrays(1, &entry.vao);
    }
    if (entry.vb)
    {
        gpuDestroyBuffer(gpu, entry.vb);
    }
    if (entry.ib)
    {
        gpuDestroyBuffer(gpu, entry.ib);
    }
    entry.vao = 0;
    entry.vb = nullptr;
    entry.ib = nullptr;
}

static void snapshotMeshPayload(const SceneMesh& mesh, LiteGlRenderer::GlMeshEntry& entry)
{
    const size_t vertexCount = static_cast<size_t>(mesh.nvertices);
    const size_t indexCount = static_cast<size_t>(mesh.nindices);
    entry.hasNormals = mesh.normals != nullptr;
    entry.hasColors = mesh.colors != nullptr;
    entry.hasTexcoords = mesh.texcoords != nullptr;
    entry.positions.assign(mesh.positions, mesh.positions + vertexCount * 3);
    if (entry.hasNormals)
    {
        entry.normals.assign(mesh.normals, mesh.normals + vertexCount * 3);
    }
    if (entry.hasColors)
    {
        entry.colors.assign(mesh.colors, mesh.colors + vertexCount * 3);
    }
    if (entry.hasTexcoords)
    {
        entry.texcoords.assign(mesh.texcoords, mesh.texcoords + vertexCount * 2);
    }
    entry.indices.assign(mesh.indices, mesh.indices + indexCount);
}

/* Build exactly the vertex bytes consumed by MAT_VERTEX_STRIDE. This work is
 * needed only for a new/changed cache entry; exact source comparisons let the
 * common transform-only edit skip both interleaving and GL upload. */
static bool rebuildGlBuffers(LiteGlRenderer* r)
{
    const int meshCount = r->scene.nmeshes;
    if (meshCount < 0 || (meshCount > 0 && !r->scene.meshes))
    {
        g_err = "invalid scene mesh storage";
        return false;
    }

    try
    {
        const size_t additional = static_cast<size_t>(meshCount);
        if (r->glCache.size() > r->glCache.max_size() - additional)
        {
            g_err = "mesh GL cache capacity overflow";
            return false;
        }
        /* Reserve before creating any GL object. Once this succeeds, moving a
         * completed owner into the cache cannot allocate or strand resources. */
        r->glCache.reserve(r->glCache.size() + additional);
        r->meshVb.assign(additional, nullptr);
        r->meshIb.assign(additional, nullptr);
        r->meshVao.assign(additional, 0);
        r->meshIsFloor.assign(additional, 0);
    }
    catch (const std::bad_alloc&)
    {
        g_err = "allocating mesh GL cache state failed";
        return false;
    }

    /* Entries by payload hash, so meshes from different prims with identical geometry
     * share one vertex array (and can be drawn as one batch) without a quadratic scan. */
    std::unordered_multimap<uint64_t, size_t> entriesByHash;
    try
    {
        entriesByHash.reserve(r->glCache.size() + static_cast<size_t>(meshCount));
        for (size_t slot = 0; slot < r->glCache.size(); ++slot)
        {
            r->glCache[slot].used = false;
            entriesByHash.emplace(r->glCache[slot].payloadHash, slot);
        }
    }
    catch (const std::bad_alloc&)
    {
        g_err = "allocating mesh GL cache index failed";
        return false;
    }
    for (int index = 0; index < meshCount; ++index)
    {
        r->meshIsFloor[static_cast<size_t>(index)] =
            isaacsim::rendering::lite::gl::details::isFloorMesh(r->scene.meshes[index].path) ? 1u : 0u;
    }

    std::vector<float> interleaved;
    for (int index = 0; index < meshCount; ++index)
    {
        const SceneMesh& mesh = r->scene.meshes[index];
        if (mesh.nvertices <= 0 || mesh.nindices <= 0)
        {
            continue;
        }
        if (!mesh.positions || !mesh.indices)
        {
            g_err = "mesh is missing required vertex or index storage";
            return false;
        }

        const uint64_t payloadHash = meshPayloadHash(mesh);
        LiteGlRenderer::GlMeshEntry* match = nullptr;
        const auto candidates = entriesByHash.equal_range(payloadHash);
        for (auto candidate = candidates.first; candidate != candidates.second; ++candidate)
        {
            LiteGlRenderer::GlMeshEntry& entry = r->glCache[candidate->second];
            if (cacheEntryMatches(entry, mesh) && entry.vb && entry.ib && entry.vao)
            {
                match = &entry;
                break;
            }
        }
        if (match)
        {
            match->used = true;
            r->meshVb[static_cast<size_t>(index)] = match->vb;
            r->meshIb[static_cast<size_t>(index)] = match->ib;
            r->meshVao[static_cast<size_t>(index)] = match->vao;
            continue;
        }

        LiteGlRenderer::GlMeshEntry entry;
        try
        {
            snapshotMeshPayload(mesh, entry);
            isaacsim::rendering::lite::gl::details::interleaveMeshVertices(mesh, interleaved);
        }
        catch (const std::bad_alloc&)
        {
            g_err = "allocating exact mesh cache payload failed";
            return false;
        }
        entry.used = true;
        entry.payloadHash = payloadHash;

        /* GL_ELEMENT_ARRAY_BUFFER is VAO state. Create and bind the VAO before
         * uploading the index buffer, and keep all partially-created objects in
         * the local owner until every setup command succeeds. */
        glGenVertexArrays(1, &entry.vao);
        if (entry.vao)
        {
            glBindVertexArray(entry.vao);
        }
        GpuBufferDesc vertexDesc{ ISAACSIM_LITE_GL_GPU_BUFFER_VERTEX,
                                  static_cast<uint64_t>(mesh.nvertices) * 15 * sizeof(float), interleaved.data() };
        GpuBufferDesc indexDesc{ ISAACSIM_LITE_GL_GPU_BUFFER_INDEX,
                                 static_cast<uint64_t>(entry.indices.size()) * sizeof(uint32_t), entry.indices.data() };
        if (entry.vao)
        {
            entry.vb = gpuCreateBuffer(r->gpu, &vertexDesc);
            entry.ib = gpuCreateBuffer(r->gpu, &indexDesc);
        }
        if (!entry.vao || !entry.vb || !entry.ib || !gpuBufferGlHandle(entry.vb) || !gpuBufferGlHandle(entry.ib))
        {
            glBindVertexArray(0);
            destroyGlMeshEntry(r->gpu, entry);
            g_err = "failed to create mesh VAO/buffers";
            return false;
        }

        glBindBuffer(GL_ARRAY_BUFFER, gpuBufferGlHandle(entry.vb));
        const struct
        {
            int location, size, offset;
        } attributes[6] = { { 0, 3, 0 }, { 1, 3, 12 }, { 2, 3, 24 }, { 3, 2, 36 }, { 4, 3, 44 }, { 5, 1, 56 } };
        for (const auto& attribute : attributes)
        {
            glEnableVertexAttribArray(attribute.location);
            glVertexAttribPointer(attribute.location, attribute.size, GL_FLOAT, GL_FALSE, 60,
                                  reinterpret_cast<const void*>(static_cast<uintptr_t>(attribute.offset)));
        }
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, gpuBufferGlHandle(entry.ib));
        glBindVertexArray(0);
        if (!glErrorsOk("rebuildGlBuffers"))
        {
            destroyGlMeshEntry(r->gpu, entry);
            return false;
        }

        /* The reserved vector becomes the sole owner. The draw arrays receive
         * only raw views, so duplicate instances can reference this entry safely. */
        r->glCache.push_back(std::move(entry));
        LiteGlRenderer::GlMeshEntry& owner = r->glCache.back();
        try
        {
            entriesByHash.emplace(payloadHash, r->glCache.size() - 1);
        }
        catch (const std::bad_alloc&)
        {
            /* The cache already owns the entry; later identical meshes just get their own. */
        }
        r->meshVb[static_cast<size_t>(index)] = owner.vb;
        r->meshIb[static_cast<size_t>(index)] = owner.ib;
        r->meshVao[static_cast<size_t>(index)] = owner.vao;
    }

    /* Entries not referenced by the rebuilt scene are retired only after the
     * complete pass succeeds. This keeps failure/retry and scene reattachment
     * safe while still releasing deleted or changed geometry promptly. */
    for (auto entry = r->glCache.begin(); entry != r->glCache.end();)
    {
        if (entry->used)
        {
            ++entry;
            continue;
        }
        destroyGlMeshEntry(r->gpu, *entry);
        entry = r->glCache.erase(entry);
    }
    return true;
}

static LiteGlResult ok()
{
    return LiteGlResult{ 0 };
}
static LiteGlResult fail(const std::string& s)
{
    g_err = s;
    return LiteGlResult{ 1 };
}

extern "C" void liteGlGetVersion(uint32_t* a, uint32_t* b, uint32_t* c)
{
    if (a)
    {
        *a = 0;
    }
    if (b)
    {
        *b = 3;
    }
    if (c)
    {
        *c = 0; /* 0.3.0: liteGlSetGridOverlay (0.2.1: liteGlPick) */
    }
}

/**
 * @brief Apply the environment switches that no renderer API sets to a renderer and its GPU state.
 * @details ISAACSIM_LITE_GL_AO and ISAACSIM_LITE_GL_GRID_OVERLAY are read only at creation because renderer settings
 * can override them.
 * @param[in,out] r Renderer to configure.
 */
static void readEnvironmentSwitches(LiteGlRenderer* r)
{
    /* Back-face culling of doubleSided=false gprims and the MuJoCo ground checker are opt-in (default OFF -- see
     * the backfaceCull and floorChecker fields). Both accept either direction, so a caller can pin the state it
     * wants without depending on what this build happens to default to. */
    const char* backfaceCull = std::getenv("ISAACSIM_LITE_GL_BACKFACE_CULL");
    r->backfaceCull = backfaceCull && backfaceCull[0] == '1' ? 1 : 0;
    const char* floorChecker = std::getenv("ISAACSIM_LITE_GL_FLOOR_CHECKER");
    r->floorChecker = floorChecker && floorChecker[0] == '1' ? 1 : 0;
    r->retainedScene = optimizationEnabled("ISAACSIM_LITE_GL_RETAINED_SCENE");
    r->retainedBatches = optimizationEnabled("ISAACSIM_LITE_GL_RETAINED_BATCHES");
    r->spatialCulling = optimizationEnabled("ISAACSIM_LITE_GL_SPATIAL_CULLING");
    // A renderer without GL yet applies the material flag when GL initialization creates its GPU state.
    gpuSetRetainEquivalentMaterials(r->gpu, r->retainedBatches);
}

extern "C" LiteGlResult liteGlCreateRenderer(const LiteGlRendererDesc* desc, LiteGlRenderer** out)
{
    if (!desc || !out)
    {
        return fail("null arg");
    }
    auto* r = new LiteGlRenderer();
    r->desc = *desc;
    readEnvironmentSwitches(r);
    /* Ad-hoc debugging override for the grid overlay (default OFF; the API
     * contract lives at LiteGl.h::liteGlSetGridOverlay). */
    if (const char* e = std::getenv("ISAACSIM_LITE_GL_GRID_OVERLAY"))
    {
        if (e[0] == '1')
        {
            r->gridOverlay = 1;
        }
    }
    /* Screen-space ambient occlusion (default ON). Both directions, so a caller
     * can pin the state it wants; ISAACSIM_LITE_GL_AO=0 skips the prepass and the SSAO pass
     * and reproduces a build without either. */
    if (const char* e = std::getenv("ISAACSIM_LITE_GL_AO"))
    {
        r->aoEnabled = (e[0] == '1') ? 1 : 0;
    }
    /* Tuning knobs. Each is taken only when it parses to a finite, sensible
     * value, so a typo leaves the default rather than silently zeroing AO. */
    struct AoKnob
    {
        const char* name;
        float* dst;
        float lo, hi;
    };
    const AoKnob aoKnobs[] = {
        { "ISAACSIM_LITE_GL_AO_RADIUS", &r->aoRadius, 1e-4f, 1e4f },
        { "ISAACSIM_LITE_GL_AO_BIAS", &r->aoBias, 0.0f, 1e3f },
        { "ISAACSIM_LITE_GL_AO_INTENSITY", &r->aoIntensity, 0.0f, 8.0f },
        { "ISAACSIM_LITE_GL_AO_STRENGTH", &r->aoStrength, 0.0f, 1.0f },
    };
    for (const AoKnob& k : aoKnobs)
    {
        const char* e = std::getenv(k.name);
        if (!e || !e[0])
        {
            continue;
        }
        char* end = nullptr;
        const double v = std::strtod(e, &end);
        if (end && end != e && std::isfinite(v) && v >= k.lo && v <= k.hi)
        {
            *k.dst = (float)v;
        }
        else
        {
            liteGlLog(ISAACSIM_LITE_GL_LOG_WARN, "lite.gl", "ignoring %s='%s' (want %.4g..%.4g)", k.name, e,
                      (double)k.lo, (double)k.hi);
        }
    }
    *out = r;
    return ok();
}

extern "C" LiteGlResult liteGlDestroyRenderer(LiteGlRenderer* r)
{
    if (!r)
    {
        return ok();
    }
    for (const auto& slot : r->exportSlots)
    {
        slot.image->waitUntilReady();
    }
    if (r->gpu)
    {
        /* GL objects can only be deleted with their creating context current. Another
         * EGL client can terminate the shared, process-global display this owned context
         * lives on, which loses the context if it was not current, so
         * liteGlEglHeadlessMakeCurrent fails. This used to hard-fail here (`return fail(...)`),
         * which leaked the renderer and raised on shutdown. When the context is gone the
         * GL objects are already invalid, so skip GL deletion and still free the CPU-side
         * state below. */
        bool glCurrent;
        if (r->glAdopt == 1)
        {
            glCurrent = validateAdoptedContext(r, "liteGlDestroyRenderer");
        }
        else
        {
            glCurrent = r->egl && liteGlEglHeadlessMakeCurrent(r->egl);
        }
        if (glCurrent)
        {
            /* Delete every object while its creating context is current.  Pipelines,
             * GPU-owned material/environment state, and renderer-owned buffers/FBOs
             * all precede gpuShutdown; the latter releases remaining internal
             * shadow/overlay/instance objects and the CPU-side Gpu allocation. */
            if (r->shadowPipe)
            {
                gpuDestroyPipeline(r->gpu, r->shadowPipe);
            }
            if (r->pipe)
            {
                gpuDestroyPipeline(r->gpu, r->pipe);
            }
            if (r->aoPipe)
            {
                gpuDestroyPipeline(r->gpu, r->aoPipe);
            }
            r->shadowPipe = r->pipe = r->aoPipe = nullptr;
            if (r->gridPipe)
            {
                gpuDestroyPipeline(r->gpu, r->gridPipe);
            }
            r->gridPipe = nullptr;
            if (r->gridVb)
            {
                gpuDestroyBuffer(r->gpu, r->gridVb);
            }
            r->gridVb = nullptr;
            gpuDestroyMaterials(r->gpu);
            gpuDestroyEnvironment(r->gpu);
            /* Destroy only owner entries. meshVb/meshIb/meshVao are views and
             * must never participate in lifetime decisions, even after the live
             * scene has been freed by a stage reattachment. */
            for (auto& entry : r->glCache)
            {
                destroyGlMeshEntry(r->gpu, entry);
            }
            r->glCache.clear();
            r->meshVb.clear();
            r->meshIb.clear();
            r->meshVao.clear();
            for (auto& slot : r->exportSlots)
            {
#if defined(__linux__)
                const auto destroyImage =
                    reinterpret_cast<PFNEGLDESTROYIMAGEKHRPROC>(eglGetProcAddress("eglDestroyImageKHR"));
                destroyImage(eglGetCurrentDisplay(), slot.eglImage);
#endif
                glDeleteTextures(1, &slot.texture);
            }
            r->exportSlots.clear();
            destroyFrameTargets(r->targets);
            for (auto& targets : r->targetCache)
            {
                destroyFrameTargets(targets);
            }
            r->targetCache.clear();
            gpuShutdown(r->gpu);
        }
        /* else: owned context already gone; GL objects invalid. gpuShutdown is skipped
         * (it would glDelete without a context); the CPU-side Gpu allocation is left to
         * process teardown. destroyOwnedContext below is safe on a terminated display. */
        r->gpu = nullptr;
    }
    liteGlSceneFree(&r->scene);
    if (r->egl)
    {
        destroyOwnedContext(r->egl);
    }
    delete r;
    return ok();
}

extern "C" LiteGlResult liteGlAttachOvstage(LiteGlRenderer* r, ovstage_instance_t* stage)
{
    if (!r)
    {
        return fail("null renderer");
    }
    if (!stage)
    {
        return fail("null stage");
    }
    if (r->stage != stage)
    {
        liteGlSceneFree(&r->scene);
        r->sceneMaterials.clear();
        r->sceneTextures.clear();
        r->sceneTexturePixels.clear();
        r->sceneLights.clear();
        r->sceneLightPaths.clear();
        r->sceneLightFrames.clear();
        /* Draw-index storage is non-owning. Drop stale views immediately; the
         * owner cache remains alive until the next current-context rebuild (or
         * renderer destruction), where entries can be reused or retired. */
        r->meshVb.clear();
        r->meshIb.clear();
        r->meshVao.clear();
        r->meshIsFloor.clear();
        r->meshDataDirty = true;
        r->shadowDataDirty = true;
        r->batchLayoutDirty = true;
        r->meshViewValid = false;
        r->visibilityValid = false;
        r->spatialBounds.clear();
        r->cullingBounds.clear();
        r->uploadedLightCount = -1;
        r->gatheredMeshes.clear();
        r->opaqueBatches.clear();
        r->ambientOcclusionBatches.clear();
        r->gatheredBatches = false;
        r->structureGen = 0;
        r->lastOrdinal = 0;
        r->lastShadowOrdinal = (ovstage_ordinal_t)-1;
        r->firstRender = true;
        r->topoBuilt = false; /* next render rebuilds geometry + GL buffers */
    }
    r->stage = stage;
    return ok();
}

extern "C" void liteGlReloadEnvironmentSwitches(LiteGlRenderer* r)
{
    readEnvironmentSwitches(r);
    // Retained caches were built under the previous switches; the rebuild recreates all of them.
    r->meshDataDirty = true;
    r->shadowDataDirty = true;
    r->batchLayoutDirty = true;
    r->meshViewValid = false;
    r->visibilityValid = false;
    r->spatialBounds.clear();
    r->cullingBounds.clear();
    r->uploadedLightCount = -1;
    r->gatheredMeshes.clear();
    r->opaqueBatches.clear();
    r->ambientOcclusionBatches.clear();
    r->gatheredBatches = false;
    r->retainedBatchesActive = false;
    r->topoBuilt = false;
}

extern "C" LiteGlResult liteGlSetCamera(LiteGlRenderer* r, const LiteGlCamera* c)
{
    if (!r || !c)
    {
        return fail("null arg");
    }
    if (!validateCamera(*c))
    {
        return fail(g_err);
    }
    if (!validateRenderDimensions(c->imageWidth, c->imageHeight))
    {
        return fail(g_err);
    }
    r->cam = *c;
    r->camValid = true;
    return ok();
}

extern "C" LiteGlResult liteGlSetPullPaused(LiteGlRenderer* r, int paused)
{
    if (!r)
    {
        return fail("null renderer");
    }
    r->pullPaused = paused ? 1 : 0;
    return ok();
}

extern "C" LiteGlResult liteGlSetGridOverlay(LiteGlRenderer* r, int enabled)
{
    if (!r)
    {
        return fail("liteGlSetGridOverlay: null renderer");
    }
    r->gridOverlay = enabled ? 1 : 0;
    return ok();
}

/* AO settings (LiteGl.h::liteGlSetAoSettings). A NEGATIVE float means "leave
 * this one alone", so a front-end driving one slider does not have to resend
 * -- or invent -- the other three. Values are clamped to the same ranges the
 * env knobs accept, because a UI slider and a typo deserve the same floor. */
extern "C" LiteGlResult liteGlSetAoSettings(
    LiteGlRenderer* r, int enabled, float radius, float bias, float intensity, float strength)
{
    if (!r)
    {
        return fail("liteGlSetAoSettings: null renderer");
    }
    if (enabled >= 0)
    {
        r->aoEnabled = enabled ? 1 : 0;
    }
    auto take = [](float v, float* dst, float lo, float hi)
    {
        if (v < 0.0f || !std::isfinite(v))
        {
            return; /* unchanged */
        }
        *dst = v < lo ? lo : (v > hi ? hi : v);
    };
    take(radius, &r->aoRadius, 1e-4f, 1e4f);
    take(bias, &r->aoBias, 0.0f, 1.0f);
    take(intensity, &r->aoIntensity, 0.0f, 8.0f);
    take(strength, &r->aoStrength, 0.0f, 1.0f);
    return ok();
}

extern "C" LiteGlResult liteGlGetAoSettings(
    LiteGlRenderer* r, int* enabled, float* radius, float* bias, float* intensity, float* strength)
{
    if (!r)
    {
        return fail("liteGlGetAoSettings: null renderer");
    }
    if (enabled)
    {
        *enabled = r->aoEnabled;
    }
    if (radius)
    {
        *radius = r->aoRadius;
    }
    if (bias)
    {
        *bias = r->aoBias;
    }
    if (intensity)
    {
        *intensity = r->aoIntensity;
    }
    if (strength)
    {
        *strength = r->aoStrength;
    }
    return ok();
}

/* Scene mutations invalidate retained shadow content even when the ordinal is reused, as when a frame rendered
 * ahead of its proof is rendered again from proven poses. Keep the ordinal path for the resource-cache ablation. */
static void invalidateShadowsAt(LiteGlRenderer* r, ovstage_ordinal_t ordinal)
{
    r->shadowDataDirty = true;
    if (ordinal == r->lastShadowOrdinal)
    {
        r->lastShadowOrdinal = static_cast<ovstage_ordinal_t>(-1);
    }
}

extern "C" LiteGlResult liteGlRefreshTransforms(LiteGlRenderer* r, ovstage_ordinal_t ordinal)
{
    if (!r)
    {
        return fail("liteGlRefreshTransforms: null renderer");
    }
    if (!r->stage)
    {
        return fail("liteGlRefreshTransforms: no attached ovstage");
    }
    if (!r->topoBuilt)
    {
        return fail("liteGlRefreshTransforms: topology is not built yet (render once first)");
    }
    if (r->pullPaused)
    {
        return ok();
    }
    /* Expanded instances share their prototype prim path, so a path-only
     * worldMatrix refresh would collapse every clone onto the prototype. Keep
     * lastOrdinal unchanged and let the next render rebuild the authoritative
     * instance transforms from the sealed snapshot. */
    if (liteGlSceneRequiresPointInstancerRebuild(&r->scene))
    {
        return ok();
    }
    r->meshDataDirty = true;
    r->batchLayoutDirty = true;
    r->shadowDataDirty = true;
    if (!liteGlSceneRefreshXforms(r->stage, ordinal, &r->scene))
    {
        return fail(std::string("liteGlSceneRefreshXforms: ") + liteGlSceneLastError());
    }
    /* Lights bake their composed world pose into GpuLight at scene-build time,
     * so the transform-only refresh must re-derive them as well — otherwise a
     * moved DistantLight keeps lighting/shadowing from its stale pose on every
     * cheap-path frame (2026-07-19 fast-path adversary F1). Same lock as the
     * builds: readSceneLights fills the shared scene-light scratch. The
     * render compares the refreshed light payload with its retained upload before drawing. Any failure returns
     * BEFORE lastOrdinal is published, so the next render falls back to the
     * full-rebuild correctness baseline. */
    {
        std::lock_guard<std::mutex> lock(g_sceneBuildMutex);
        if (!liteGlSceneRefreshLights(r->stage, ordinal))
        {
            return fail(std::string("liteGlSceneRefreshLights: ") + liteGlSceneLastError());
        }
        const GpuLight* lights = nullptr;
        const int lightCount = liteGlSceneLights(&lights);
        if (lightCount < 0 || (lightCount > 0 && !lights))
        {
            return fail("invalid lite.gl scene light snapshot");
        }
        try
        {
            std::vector<std::string> lightPaths;
            std::vector<LiteGlSceneLightFrame> lightFrames;
            copySceneLightFrames(static_cast<size_t>(lightCount), &lightPaths, &lightFrames);
            r->sceneLights.assign(lights, lights + static_cast<size_t>(lightCount));
            r->sceneLightPaths.swap(lightPaths);
            r->sceneLightFrames.swap(lightFrames);
        }
        catch (const std::bad_alloc&)
        {
            return fail("allocating lite.gl renderer light snapshot failed");
        }
        catch (const std::length_error& error)
        {
            return fail(error.what());
        }
        /* The DomeLight is NOT in that snapshot — it becomes the IBL
         * environment instead (applyEnvironment) — and readSceneDome ran
         * only inside the full liteGlSceneBuild. So publishing lastOrdinal
         * below with r->scene.dome_* untouched froze the environment at
         * cold-attach values for the life of the attach, and a live dome
         * inputs:intensity edit rendered BIT-IDENTICALLY to no edit at all
         * (dome 500 -> 15 -> 5000 -> 0 all at frame mean 156.8241; official
         * 210.4 / 85.0 / 252.4 / 73.8). Same aspect-forgotten shape as the
         * 2026-07-19 F1 light-pose finding one block up, and the same
         * remedy: re-derive it here, inside the same lock, before the
         * publish. Refreshes nlightsUnsupported too — applyEnvironment's
         * request depends on it and it was build-only as well. */
        if (!liteGlSceneRefreshDome(r->stage, ordinal, &r->scene))
        {
            return fail(std::string("liteGlSceneRefreshDome: ") + liteGlSceneLastError());
        }
    }
    /* Draw the cached geometry at this ordinal: render_frame rebuilds only when the ordinal
     * it is handed differs from the last one it consumed, so publishing it here is what makes
     * the next frame take the cheap path. */
    invalidateShadowsAt(r, ordinal);
    r->lastOrdinal = ordinal;
    return ok();
}

extern "C" int liteGlCanApplyTransformBatch(LiteGlRenderer* r)
{
    // The same conditions liteGlRefreshTransformBatch refuses.
    const bool batchable = r && r->topoBuilt && !r->pullPaused && r->scene.ncurves == 0 && r->scene.npiBatches == 0 &&
                           !r->expandedInstances;
    return batchable ? 1 : 0;
}

extern "C" LiteGlResult liteGlRefreshTransformBatch(LiteGlRenderer* r,
                                                    ovstage_ordinal_t ordinal,
                                                    const int32_t* meshIndices,
                                                    const double* worldMatrices,
                                                    size_t meshCount,
                                                    const int32_t* lightIndices,
                                                    const double* lightWorldMatrices,
                                                    size_t lightCount)
{
    if (!r)
    {
        return fail("liteGlRefreshTransformBatch: null renderer");
    }
    if (!r->topoBuilt)
    {
        return fail("liteGlRefreshTransformBatch: topology is not built yet (render once first)");
    }
    if (r->pullPaused)
    {
        return fail("liteGlRefreshTransformBatch: pulls are paused");
    }
    if (r->scene.ncurves != 0)
    {
        return fail("liteGlRefreshTransformBatch: curves require a sealed-snapshot refresh");
    }
    if (r->scene.npiBatches != 0 || r->expandedInstances)
    {
        return fail("liteGlRefreshTransformBatch: point instances require a sealed-snapshot refresh");
    }
    if (lightCount && (!lightIndices || !lightWorldMatrices))
    {
        return fail("liteGlRefreshTransformBatch: missing light poses");
    }
    if (meshCount && !meshIndices)
    {
        return fail("liteGlRefreshTransformBatch: missing mesh indices");
    }
    // Validate every light before the atomic mesh update. Re-posing a validated
    // light changes only its fixed-size pose fields and cannot allocate or fail.
    for (size_t row = 0; row < lightCount; ++row)
    {
        const int32_t index = lightIndices[row];
        if (index < 0 || static_cast<size_t>(index) >= r->sceneLights.size() ||
            static_cast<size_t>(index) >= r->sceneLightFrames.size())
        {
            return fail("liteGlRefreshTransformBatch: light index out of range");
        }
        for (size_t component = 0; component < 16; ++component)
        {
            if (!std::isfinite(lightWorldMatrices[row * 16 + component]))
            {
                return fail("liteGlRefreshTransformBatch: non-finite light pose");
            }
        }
    }
    bool meshChanged = false;
    if (worldMatrices)
    {
        for (size_t row = 0; row < meshCount; ++row)
        {
            const int32_t index = meshIndices[row];
            if (index >= 0 && index < r->scene.nmeshes)
            {
                meshChanged = meshChanged || std::memcmp(r->scene.meshes[index].worldXform, worldMatrices + row * 16,
                                                         sizeof(r->scene.meshes[index].worldXform)) != 0;
            }
        }
    }
    if (!liteGlSceneApplyXforms(&r->scene, meshIndices, worldMatrices, meshCount))
    {
        return fail(std::string("liteGlSceneApplyXforms: ") + liteGlSceneLastError());
    }
    bool lightsChanged = false;
    for (size_t row = 0; row < lightCount; ++row)
    {
        const size_t index = static_cast<size_t>(lightIndices[row]);
        const GpuLight previous = r->sceneLights[index];
        liteGlSceneSetLightWorld(&r->sceneLights[index], &r->sceneLightFrames[index], lightWorldMatrices + row * 16);
        lightsChanged = lightsChanged || std::memcmp(&previous, &r->sceneLights[index], sizeof(previous)) != 0;
    }

    /* The backend composed every light this batch moves and the cameras it renders with; it proves no changed
     * transform affects the dome. Publishing only after the atomic scene update keeps render_frame from observing
     * a partly applied batch. */
    if (meshChanged || lightsChanged || !r->retainedScene)
    {
        invalidateShadowsAt(r, ordinal);
    }
    r->meshDataDirty = r->meshDataDirty || meshChanged;
    r->batchLayoutDirty = r->batchLayoutDirty || meshChanged;
    r->lastOrdinal = ordinal;
    return ok();
}

extern "C" int32_t liteGlGetLightCount(LiteGlRenderer* r)
{
    if (!r)
    {
        fail("liteGlGetLightCount: null renderer");
        return -1;
    }
    if (!r->topoBuilt)
    {
        fail("liteGlGetLightCount: topology is not built yet (render once first)");
        return -1;
    }
    return static_cast<int32_t>(r->sceneLights.size());
}

extern "C" LiteGlResult liteGlGetLightPath(LiteGlRenderer* r, int32_t index, const char** outPath)
{
    if (!r || !outPath)
    {
        return fail("liteGlGetLightPath: null argument");
    }
    if (index < 0 || static_cast<size_t>(index) >= r->sceneLightPaths.size())
    {
        return fail("liteGlGetLightPath: index out of range");
    }
    *outPath = r->sceneLightPaths[static_cast<size_t>(index)].c_str();
    return ok();
}

extern "C" LiteGlResult liteGlInvalidateScene(LiteGlRenderer* r)
{
    if (!r)
    {
        return fail("liteGlInvalidateScene: null renderer");
    }
    r->topoBuilt = false;
    return ok();
}

static LiteGlResult refreshMaterials(LiteGlRenderer* r, ovstage_ordinal_t at, const char* const* paths, size_t count);

/* Targeted material refresh (DESIGN_CHANGE_TRACKING.md D4, the tier past
 * kColumnsOnly): re-resolve the cached meshes' bound materials at `ordinal`
 * CPU-side and mark the GPU material state for replacement on the next
 * render_frame — geometry, mesh constants, and vertex/index buffers stay
 * untouched, and SceneMesh.materialIndex stays valid because materials are
 * one-per-mesh in mesh order. Companion to liteGlRefreshTransforms: callers
 * whose change window carries only shader-input edits (and optionally
 * transforms) call these instead of letting the ordinal move force a full
 * scene rebuild.
 *
 * Deliberately does NOT publish lastOrdinal: with two independent refresh
 * entry points, whichever published first would leave the cheap path serving
 * the OTHER aspect stale if its refresh then failed. The publish point is
 * liteGlRefreshTransforms — call it AFTER this succeeds (it also re-reads
 * lights, whose inputs:* edits classify like shader inputs). Any failure
 * here therefore leaves the renderer un-published and the next render_frame
 * takes the full-rebuild correctness baseline. */
extern "C" LiteGlResult liteGlRefreshMaterials(LiteGlRenderer* r, ovstage_ordinal_t ordinal)
{
    return refreshMaterials(r, ordinal, nullptr, 0);
}

extern "C" LiteGlResult liteGlRefreshMeshMaterials(LiteGlRenderer* r,
                                                   ovstage_ordinal_t ordinal,
                                                   const char* const* paths,
                                                   size_t pathCount)
{
    if (!paths)
    {
        return fail("liteGlRefreshMeshMaterials: null paths");
    }
    return refreshMaterials(r, ordinal, paths, pathCount);
}

static LiteGlResult refreshMaterials(LiteGlRenderer* r, ovstage_ordinal_t ordinal, const char* const* paths, size_t count)
{
    if (!r)
    {
        return fail("liteGlRefreshMaterials: null renderer");
    }
    if (!r->stage)
    {
        return fail("liteGlRefreshMaterials: no attached ovstage");
    }
    if (!r->topoBuilt)
    {
        return fail("liteGlRefreshMaterials: topology is not built yet (render once first)");
    }
    if (r->pullPaused)
    {
        return ok();
    }
    /* Expanded instances share their prototype prim path; the per-slot
     * material update is idempotent across clones, but stay symmetric with
     * liteGlRefreshTransforms' conservative bail: no publish, so the next
     * render rebuilds from the sealed snapshot. */
    if (liteGlSceneRequiresPointInstancerRebuild(&r->scene))
    {
        return ok();
    }
    if (r->sceneMaterials.empty())
    {
        return fail("liteGlRefreshMaterials: no retained material snapshot");
    }
    {
        /* Refresh IN the renderer's own retained snapshot — never the build's
         * global scratch, which belongs to whichever scene was built last.
         * The scene-side refresh guarantees texture bindings are unchanged
         * (slot equality), so r->sceneTextures stays valid as-is and no
         * auxiliary re-snapshot happens. The lock covers the shared read
         * scratch the re-resolution uses. */
        std::lock_guard<std::mutex> lock(g_sceneBuildMutex);
        if (!liteGlSceneRefreshMaterials(r->stage, ordinal, &r->scene, r->sceneMaterials.data(),
                                         static_cast<int>(r->sceneMaterials.size()), paths, count))
        {
            return fail(std::string("liteGlSceneRefreshMaterials: ") + liteGlSceneLastError());
        }
    }
    r->materialsDirty = true;
    r->meshDataDirty = true;
    r->shadowDataDirty = true;
    r->batchLayoutDirty = true;
    return ok();
}

/* --- liteGlPick: CPU ray cast against the resident scene cache ------------- */

/* General 4x4 inverse in double, row-major in/out (same glu algorithm as the
 * float `inverse` above). Returns false if singular. */
static bool inverse4x4D(const double* a, double* o)
{
    double inv[16];
    inv[0] = a[5] * a[10] * a[15] - a[5] * a[11] * a[14] - a[9] * a[6] * a[15] + a[9] * a[7] * a[14] +
             a[13] * a[6] * a[11] - a[13] * a[7] * a[10];
    inv[4] = -a[4] * a[10] * a[15] + a[4] * a[11] * a[14] + a[8] * a[6] * a[15] - a[8] * a[7] * a[14] -
             a[12] * a[6] * a[11] + a[12] * a[7] * a[10];
    inv[8] = a[4] * a[9] * a[15] - a[4] * a[11] * a[13] - a[8] * a[5] * a[15] + a[8] * a[7] * a[13] +
             a[12] * a[5] * a[11] - a[12] * a[7] * a[9];
    inv[12] = -a[4] * a[9] * a[14] + a[4] * a[10] * a[13] + a[8] * a[5] * a[14] - a[8] * a[6] * a[13] -
              a[12] * a[5] * a[10] + a[12] * a[6] * a[9];
    inv[1] = -a[1] * a[10] * a[15] + a[1] * a[11] * a[14] + a[9] * a[2] * a[15] - a[9] * a[3] * a[14] -
             a[13] * a[2] * a[11] + a[13] * a[3] * a[10];
    inv[5] = a[0] * a[10] * a[15] - a[0] * a[11] * a[14] - a[8] * a[2] * a[15] + a[8] * a[3] * a[14] +
             a[12] * a[2] * a[11] - a[12] * a[3] * a[10];
    inv[9] = -a[0] * a[9] * a[15] + a[0] * a[11] * a[13] + a[8] * a[1] * a[15] - a[8] * a[3] * a[13] -
             a[12] * a[1] * a[11] + a[12] * a[3] * a[9];
    inv[13] = a[0] * a[9] * a[14] - a[0] * a[10] * a[13] - a[8] * a[1] * a[14] + a[8] * a[2] * a[13] +
              a[12] * a[1] * a[10] - a[12] * a[2] * a[9];
    inv[2] = a[1] * a[6] * a[15] - a[1] * a[7] * a[14] - a[5] * a[2] * a[15] + a[5] * a[3] * a[14] +
             a[13] * a[2] * a[7] - a[13] * a[3] * a[6];
    inv[6] = -a[0] * a[6] * a[15] + a[0] * a[7] * a[14] + a[4] * a[2] * a[15] - a[4] * a[3] * a[14] -
             a[12] * a[2] * a[7] + a[12] * a[3] * a[6];
    inv[10] = a[0] * a[5] * a[15] - a[0] * a[7] * a[13] - a[4] * a[1] * a[15] + a[4] * a[3] * a[13] +
              a[12] * a[1] * a[7] - a[12] * a[3] * a[5];
    inv[14] = -a[0] * a[5] * a[14] + a[0] * a[6] * a[13] + a[4] * a[1] * a[14] - a[4] * a[2] * a[13] -
              a[12] * a[1] * a[6] + a[12] * a[2] * a[5];
    inv[3] = -a[1] * a[6] * a[11] + a[1] * a[7] * a[10] + a[5] * a[2] * a[11] - a[5] * a[3] * a[10] -
             a[9] * a[2] * a[7] + a[9] * a[3] * a[6];
    inv[7] = a[0] * a[6] * a[11] - a[0] * a[7] * a[10] - a[4] * a[2] * a[11] + a[4] * a[3] * a[10] +
             a[8] * a[2] * a[7] - a[8] * a[3] * a[6];
    inv[11] = -a[0] * a[5] * a[11] + a[0] * a[7] * a[9] + a[4] * a[1] * a[11] - a[4] * a[3] * a[9] -
              a[8] * a[1] * a[7] + a[8] * a[3] * a[5];
    inv[15] = a[0] * a[5] * a[10] - a[0] * a[6] * a[9] - a[4] * a[1] * a[10] + a[4] * a[2] * a[9] + a[8] * a[1] * a[6] -
              a[8] * a[2] * a[5];
    double det = a[0] * inv[0] + a[1] * inv[4] + a[2] * inv[8] + a[3] * inv[12];
    if (det == 0.0)
    {
        return false;
    }
    det = 1.0 / det;
    for (int i = 0; i < 16; i++)
    {
        o[i] = inv[i] * det;
    }
    return true;
}

/* Row-vector transforms against a USD row-major matrix (p' = p * M). */
static void xformPointRv(const double m[16], const double p[3], double o[3])
{
    o[0] = p[0] * m[0] + p[1] * m[4] + p[2] * m[8] + m[12];
    o[1] = p[0] * m[1] + p[1] * m[5] + p[2] * m[9] + m[13];
    o[2] = p[0] * m[2] + p[1] * m[6] + p[2] * m[10] + m[14];
}
static void xformVectorRv(const double m[16], const double v[3], double o[3])
{
    o[0] = v[0] * m[0] + v[1] * m[4] + v[2] * m[8];
    o[1] = v[0] * m[1] + v[1] * m[5] + v[2] * m[9];
    o[2] = v[0] * m[2] + v[1] * m[6] + v[2] * m[10];
}

/* Ray/AABB slab test; true when [tmin_out, tmax_out] intersects t >= 0. */
static bool rayAabb(const double o[3], const double d[3], const float lo[3], const float hi[3], double* tEnter)
{
    double tmin = 0.0, tmax = std::numeric_limits<double>::max();
    for (int i = 0; i < 3; i++)
    {
        if (std::abs(d[i]) < 1e-15)
        {
            if (o[i] < static_cast<double>(lo[i]) || o[i] > static_cast<double>(hi[i]))
            {
                return false;
            }
            continue;
        }
        double inv = 1.0 / d[i];
        double t0 = (static_cast<double>(lo[i]) - o[i]) * inv;
        double t1 = (static_cast<double>(hi[i]) - o[i]) * inv;
        if (t0 > t1)
        {
            std::swap(t0, t1);
        }
        if (t0 > tmin)
        {
            tmin = t0;
        }
        if (t1 < tmax)
        {
            tmax = t1;
        }
        if (tmin > tmax)
        {
            return false;
        }
    }
    *tEnter = tmin;
    return true;
}

/* Möller–Trumbore, both sides. Returns t > eps on hit. */
static bool rayTriangle(const double o[3], const double d[3], const float* v0, const float* v1, const float* v2, double* tOut)
{
    const double eps = 1e-9;
    double e1[3] = { v1[0] - v0[0], v1[1] - v0[1], v1[2] - v0[2] };
    double e2[3] = { v2[0] - v0[0], v2[1] - v0[1], v2[2] - v0[2] };
    double p[3] = { d[1] * e2[2] - d[2] * e2[1], d[2] * e2[0] - d[0] * e2[2], d[0] * e2[1] - d[1] * e2[0] };
    double det = e1[0] * p[0] + e1[1] * p[1] + e1[2] * p[2];
    if (std::abs(det) < eps)
    {
        return false;
    }
    double invDet = 1.0 / det;
    double s[3] = { o[0] - v0[0], o[1] - v0[1], o[2] - v0[2] };
    double u = (s[0] * p[0] + s[1] * p[1] + s[2] * p[2]) * invDet;
    if (u < 0.0 || u > 1.0)
    {
        return false;
    }
    double q[3] = { s[1] * e1[2] - s[2] * e1[1], s[2] * e1[0] - s[0] * e1[2], s[0] * e1[1] - s[1] * e1[0] };
    double v = (d[0] * q[0] + d[1] * q[1] + d[2] * q[2]) * invDet;
    if (v < 0.0 || u + v > 1.0)
    {
        return false;
    }
    double t = (e2[0] * q[0] + e2[1] * q[1] + e2[2] * q[2]) * invDet;
    if (t <= eps)
    {
        return false;
    }
    *tOut = t;
    return true;
}

extern "C" LiteGlResult liteGlPick(LiteGlRenderer* r, double ndcX, double ndcY, LiteGlPickResult* out)
{
    if (!r || !out)
    {
        return fail("liteGlPick: null arg");
    }
    std::memset(out, 0, sizeof(*out));
    if (!r->stage)
    {
        return fail("liteGlPick: no attached ovstage");
    }
    if (!r->camValid)
    {
        return fail("liteGlPick: no camera set");
    }
    if (r->cam.imageWidth <= 0 || r->cam.imageHeight <= 0)
    {
        return fail("liteGlPick: camera has no image size");
    }

    /* World ray through NDC, matching the render's perspective(fovY, w/h). */
    const double* e = r->cam.eye;
    double f[3] = { r->cam.target[0] - e[0], r->cam.target[1] - e[1], r->cam.target[2] - e[2] };
    double fn = std::sqrt(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]);
    if (fn < 1e-12)
    {
        return fail("liteGlPick: degenerate camera (eye == target)");
    }
    for (double& c : f)
    {
        c /= fn;
    }
    double s[3] = { f[1] * r->cam.up[2] - f[2] * r->cam.up[1], f[2] * r->cam.up[0] - f[0] * r->cam.up[2],
                    f[0] * r->cam.up[1] - f[1] * r->cam.up[0] };
    double sn = std::sqrt(s[0] * s[0] + s[1] * s[1] + s[2] * s[2]);
    if (sn < 1e-12)
    {
        return fail("liteGlPick: degenerate camera (up parallel to view)");
    }
    for (double& c : s)
    {
        c /= sn;
    }
    double u[3] = { s[1] * f[2] - s[2] * f[1], s[2] * f[0] - s[0] * f[2], s[0] * f[1] - s[1] * f[0] };
    const double th = std::tan(r->cam.fovYRad * 0.5);
    const double aspect = (double)r->cam.imageWidth / (double)r->cam.imageHeight;
    double dir[3];
    for (int i = 0; i < 3; i++)
    {
        dir[i] = f[i] + ndcX * th * aspect * s[i] + ndcY * th * u[i];
    }
    double dn = std::sqrt(dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2]);
    for (double& c : dir)
    {
        c /= dn;
    }

    double bestT = std::numeric_limits<double>::max();
    const SceneMesh* best = nullptr;
    for (int i = 0; i < r->scene.nmeshes; i++)
    {
        const SceneMesh& m = r->scene.meshes[i];
        if (m.isProtoOnly || !m.visible)
        {
            continue;
        }
        if (m.nvertices <= 0 || m.nindices < 3 || !m.positions || !m.indices)
        {
            continue;
        }
        double tEnter;
        if (!rayAabb(e, dir, m.boundsMin, m.boundsMax, &tEnter))
        {
            continue;
        }
        if (tEnter > bestT)
        {
            continue; /* box is entirely behind the best hit */
        }
        double winv[16];
        if (!inverse4x4D(m.worldXform, winv))
        {
            continue;
        }
        double lo[3], ld[3];
        xformPointRv(winv, e, lo);
        xformVectorRv(winv, dir, ld);
        for (int k = 0; k + 2 < m.nindices; k += 3)
        {
            const float* v0 = m.positions + 3 * m.indices[k];
            const float* v1 = m.positions + 3 * m.indices[k + 1];
            const float* v2 = m.positions + 3 * m.indices[k + 2];
            double tObj;
            if (!rayTriangle(lo, ld, v0, v1, v2, &tObj))
            {
                continue;
            }
            /* Object-space t is not world t under scale: take the world-space
             * distance of the transformed hit point along the world ray. */
            double hpObj[3] = { lo[0] + tObj * ld[0], lo[1] + tObj * ld[1], lo[2] + tObj * ld[2] };
            double hpW[3];
            xformPointRv(m.worldXform, hpObj, hpW);
            double tW = (hpW[0] - e[0]) * dir[0] + (hpW[1] - e[1]) * dir[1] + (hpW[2] - e[2]) * dir[2];
            if (tW <= 0.0 || tW >= bestT)
            {
                continue;
            }
            bestT = tW;
            best = &m;
            out->worldPos[0] = hpW[0];
            out->worldPos[1] = hpW[1];
            out->worldPos[2] = hpW[2];
        }
    }
    if (best)
    {
        size_t pathLength = 0;
        while (best->path && pathLength < sizeof(out->path) && best->path[pathLength] != '\0')
        {
            ++pathLength;
        }
        // A hit whose path cannot fit with its terminating byte is reported as a miss.
        if (pathLength == sizeof(out->path))
        {
            *out = LiteGlPickResult{};
            return ok();
        }
        out->hit = 1;
        out->distance = bestT;
        if (best->path)
        {
            std::copy_n(best->path, pathLength + 1, out->path);
        }
    }
    return ok();
}

static bool ensureGl(LiteGlRenderer* r, int w, int h, bool adopt)
{
    const int requestedMode = adopt ? 1 : 0;
    const uintptr_t currentAdoptedContext = adopt ? liteGlEglHeadlessCurrentContextId() : 0;
    if (adopt && !currentAdoptedContext)
    {
        g_err = "adopted renderer requires a current GL context";
        return false;
    }
    if (r->gpu)
    {
        if (r->glAdopt != requestedMode)
        {
            g_err = "renderer cannot switch between owned and adopted GL contexts";
            return false;
        }
        if (!r->pipe || !r->shadowPipe)
        {
            g_err = "renderer GL initialization is incomplete";
            return false;
        }
        if (adopt && r->adoptedContextId != currentAdoptedContext)
        {
            g_err = "current GL context does not match the renderer's adopted context";
            return false;
        }
        if (r->w == w && r->h == h)
        {
            return true;
        }
        if (!adopt)
        {
            if (!r->egl || !liteGlEglHeadlessMakeCurrent(r->egl))
            {
                g_err = "egl_headless_make_current failed";
                return false;
            }
        }
        gpuResize(r->gpu, w, h);
        if (!glErrorsOk("gpu_resize"))
        {
            return false;
        }
        r->w = w;
        r->h = h;
        return true;
    }

    /* Build into locals and publish only after every context/pipeline step has
     * succeeded.  Previously a shader failure left r->gpu non-null; the next
     * frame then skipped pipeline creation and permanently reported success
     * while drawing with a null program. */
    EglHeadless* newEgl = nullptr;
    Gpu* newGpu = nullptr;
    GpuPipeline newPipe = nullptr;
    GpuPipeline newShadowPipe = nullptr;
    GpuPipeline newAoPipe = nullptr;
    auto discardPartial = [&]()
    {
        if (newAoPipe)
        {
            gpuDestroyPipeline(newGpu, newAoPipe);
        }
        if (newShadowPipe)
        {
            gpuDestroyPipeline(newGpu, newShadowPipe);
        }
        if (newPipe)
        {
            gpuDestroyPipeline(newGpu, newPipe);
        }
        if (newGpu)
        {
            gpuShutdown(newGpu);
        }
        if (newEgl)
        {
            destroyOwnedContext(newEgl);
        }
    };

    {
        if (!adopt)
        {
            // All rendering targets FBOs; keep the unused default surface minimal.
            newEgl = createOwnedContext(1, 1);
            if (!newEgl)
            {
                g_err = "egl_headless_create failed";
                return false;
            }
            if (!liteGlEglHeadlessMakeCurrent(newEgl))
            {
                g_err = "egl_headless_make_current failed";
                discardPartial();
                return false;
            }
        } /* adopt: the caller's GL context (e.g. a Qt QOpenGLWidget) is already current */
        newGpu = gpuInit(nullptr, w, h);
        if (!newGpu)
        {
            g_err = "gpu_init failed";
            discardPartial();
            return false;
        }
        if (!glErrorsOk("gpu_init"))
        {
            discardPartial();
            return false;
        }
        /* PBR material pipeline: 60-byte vertex (pos|normal|color|uv|tangent|sign). */
        GpuVertexAttrib attrs[6] = {
            { 0, 0, ISAACSIM_LITE_GL_GPU_FORMAT_FLOAT3 }, /* pos          */
            { 1, 12, ISAACSIM_LITE_GL_GPU_FORMAT_FLOAT3 }, /* normal       */
            { 2, 24, ISAACSIM_LITE_GL_GPU_FORMAT_FLOAT3 }, /* color        */
            { 3, 36, ISAACSIM_LITE_GL_GPU_FORMAT_FLOAT2 }, /* texcoord     */
            { 4, 44, ISAACSIM_LITE_GL_GPU_FORMAT_FLOAT3 }, /* tangent      */
            { 5, 56, ISAACSIM_LITE_GL_GPU_FORMAT_FLOAT1 }, /* tangent sign */
        };
        /* The mesh passes draw consecutive meshes per instanced call; their shaders
         * declare MeshBlock as a batch of mesh structs padded to the UBO slot stride. */
        const int meshBatch = gpuMeshBatchCapacity(newGpu);
        const int meshPadding =
            meshBatch > 1 ? (gpuMeshSlotStride(newGpu) - static_cast<int>(sizeof(GpuMeshData))) / 16 : 0;
        const std::string pbrVertex = withMeshBatchLayout(g_kPbrVertGles, meshBatch, meshPadding);
        const std::string pbrFragment = withMeshBatchLayout(g_kPbrFragGles, meshBatch, meshPadding);
        const std::string shadowVertex = withMeshBatchLayout(g_kShadowVertexShader, meshBatch, meshPadding);
        const std::string aoVertex = withMeshBatchLayout(g_kAmbientOcclusionPrepassVertexShader, meshBatch, meshPadding);
        GpuPipelineDesc pd{};
        pd.vertGlsl = pbrVertex.c_str();
        pd.fragGlsl = pbrFragment.c_str();
        pd.pushConstantSize = sizeof(GpuMeshPushConstants);
        pd.vertexStride = 60; /* MAT_VERTEX_STRIDE */
        pd.attribs = attrs;
        pd.nattribs = 6;
        newPipe = gpuCreateMaterialPipeline(newGpu, &pd);
        if (!newPipe)
        {
            g_err = "gpu_create_material_pipeline failed";
            discardPartial();
            return false;
        }
        /* Depth-only shadow pipeline: position attribute only, same 60-byte stride. */
        GpuVertexAttrib spos = { 0, 0, ISAACSIM_LITE_GL_GPU_FORMAT_FLOAT3 };
        GpuPipelineDesc spd{};
        spd.vertGlsl = shadowVertex.c_str();
        spd.fragGlsl = g_kShadowFragmentShader;
        spd.pushConstantSize = sizeof(GpuMeshPushConstants);
        spd.vertexStride = 60;
        spd.attribs = &spos;
        spd.nattribs = 1;
        newShadowPipe = gpuCreatePipeline(newGpu, &spd);
        if (!newShadowPipe)
        {
            g_err = "gpu_create_pipeline (shadow) failed";
            discardPartial();
            return false;
        }
        /* AO prepass pipeline: position + normal, same 60-byte stride. */
        GpuVertexAttrib aoattrs[2] = {
            { 0, 0, ISAACSIM_LITE_GL_GPU_FORMAT_FLOAT3 }, /* pos    */
            { 1, 12, ISAACSIM_LITE_GL_GPU_FORMAT_FLOAT3 }, /* normal */
        };
        GpuPipelineDesc apd{};
        apd.vertGlsl = aoVertex.c_str();
        apd.fragGlsl = g_kAmbientOcclusionPrepassFragmentShader;
        apd.pushConstantSize = sizeof(GpuMeshPushConstants);
        apd.vertexStride = 60;
        apd.attribs = aoattrs;
        apd.nattribs = 2;
        newAoPipe = gpuCreatePipeline(newGpu, &apd);
        if (!newAoPipe)
        {
            g_err = "gpu_create_pipeline (AO prepass) failed";
            discardPartial();
            return false;
        }
        /* No scene lights -> synthetic fallback rig; neutral tone mapping. */
        if (!gpuUploadLights(newGpu, nullptr, 0))
        {
            g_err = "gpu_upload_lights failed";
            discardPartial();
            return false;
        }
        gpuSetAuthoredLightCount(newGpu, 0);
        gpuSetFallbackLighting(newGpu, 1);
        gpuSetToneMapping(newGpu, 1.0f, 1.0f, 1.0f, 0u);
        if (!glErrorsOk("GL pipeline initialization"))
        {
            discardPartial();
            return false;
        }
    }

    r->egl = newEgl;
    r->gpu = newGpu;
    gpuSetRetainEquivalentMaterials(r->gpu, r->retainedBatches);
    r->pipe = newPipe;
    r->shadowPipe = newShadowPipe;
    r->aoPipe = newAoPipe;
    r->glAdopt = requestedMode;
    r->adoptedContextId = currentAdoptedContext;
    r->w = w;
    r->h = h;
    r->meshUboCap = 0;
    r->meshDataDirty = true;
    r->shadowDataDirty = true;
    r->meshViewValid = false;
    r->uploadedLightCount = -1;
    return true;
}

extern "C" LiteGlResult liteGlSetEnvironment(LiteGlRenderer* r, const char* hdrPath, float intensity)
{
    if (!r)
    {
        return fail("null renderer");
    }
    r->envPath = (hdrPath && hdrPath[0]) ? hdrPath : "";
    r->envIntensity = (intensity > 0.0f) ? intensity : 1.0f;
    r->envLoaded = false; /* (re)load on the next render_frame */
    r->envFailed = false;
    r->envDirty = true;
    return ok();
}

/* Create the w×h render target the meshes draw into. With samples > 1 its color and depth are multisampled and
 * resolve into flatFbo, whose depth texture the depth output samples; otherwise renderFbo carries that texture
 * itself. Leaves `targets` partially built on failure; the caller destroys it. GL must be current. */
static bool createRenderTargets(FrameTargets& targets, int w, int h, int samples)
{
    targets.samples = samples;
    glGenFramebuffers(1, &targets.renderFbo);
    glBindFramebuffer(GL_FRAMEBUFFER, targets.renderFbo);
    glGenRenderbuffers(1, &targets.renderColor);
    glBindRenderbuffer(GL_RENDERBUFFER, targets.renderColor);
    /* Zero samples is the single-sample storage glRenderbufferStorage would allocate. */
    glRenderbufferStorageMultisample(GL_RENDERBUFFER, samples > 1 ? samples : 0, GL_RGBA8, w, h);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, targets.renderColor);
    if (samples > 1)
    {
        glGenRenderbuffers(1, &targets.msaaDepth);
        glBindRenderbuffer(GL_RENDERBUFFER, targets.msaaDepth);
        glRenderbufferStorageMultisample(GL_RENDERBUFFER, samples, GL_DEPTH_COMPONENT24, w, h);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, targets.msaaDepth);
        if (!glFramebufferComplete(GL_FRAMEBUFFER, "multisampled render FBO") || !glErrorsOk("multisampled render FBO"))
        {
            return false;
        }
        glGenFramebuffers(1, &targets.flatFbo);
        glBindFramebuffer(GL_FRAMEBUFFER, targets.flatFbo);
        glGenRenderbuffers(1, &targets.flatColor);
        glBindRenderbuffer(GL_RENDERBUFFER, targets.flatColor);
        glRenderbufferStorage(GL_RENDERBUFFER, GL_RGBA8, w, h);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, targets.flatColor);
    }
    /* Depth is a TEXTURE (same DEPTH_COMPONENT24 storage a renderbuffer would
     * carry, so rasterization is unchanged): the Depth-AOV pack pass samples
     * it (gpuDepthPackRead) — GLES renderbuffers cannot be sampled or
     * read back. NEAREST + compare-mode NONE = plain depth-value sampling. */
    glGenTextures(1, &targets.renderDepth);
    glBindTexture(GL_TEXTURE_2D, targets.renderDepth);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, w, h, 0, GL_DEPTH_COMPONENT, GL_UNSIGNED_INT, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glBindTexture(GL_TEXTURE_2D, 0);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, targets.renderDepth, 0);
    return glFramebufferComplete(GL_FRAMEBUFFER, samples > 1 ? "multisample resolve FBO" : "render FBO") &&
           glErrorsOk("render FBO");
}

/* (Re)create the w×h render target the meshes draw into -- multisampled RGBA8 color and DEPTH24 when the context
 * supports it -- and the w×h RGBA8 resolve target. Only recreated when the dimensions change. GL must be current. */
static bool ensureFbos(LiteGlRenderer* r, int w, int h)
{
    if (r->targets.renderFbo && r->targets.fboW == w && r->targets.fboH == h)
    {
        return true;
    }
    FrameTargets next;
    for (auto it = r->targetCache.begin(); it != r->targetCache.end(); ++it)
    {
        if (it->fboW == w && it->fboH == h)
        {
            next = *it;
            r->targetCache.erase(it);
            break;
        }
    }
    if (r->targets.fboW)
    {
        r->targetCache.push_back(r->targets);
    }
    else
    {
        destroyFrameTargets(r->targets); // Discard a partially constructed target after failure.
    }
    r->targets = next;
    // Bound retained memory during resize drags as well as the number of resolutions.
    constexpr size_t cacheBudget = 256 * 1024 * 1024;
    size_t cachedBytes = 0;
    for (const auto& targets : r->targetCache)
    {
        cachedBytes += targets.byteSize();
    }
    while (r->targetCache.size() > 3 || cachedBytes > cacheBudget)
    {
        cachedBytes -= r->targetCache.front().byteSize();
        destroyFrameTargets(r->targetCache.front());
        r->targetCache.erase(r->targetCache.begin());
    }
    if (r->targets.renderFbo)
    {
        return true;
    }

    GLint maxSamples = 0;
    glGetIntegerv(GL_MAX_SAMPLES, &maxSamples);
    int samples = std::min(g_kMsaaSamples, static_cast<int>(maxSamples));
    /* Software rasterizers shade every sample, so they render single-sample (see EglHeadless.c). A context whose
     * multisampled targets failed once keeps rendering single-sample rather than retrying on every resize. */
    if (r->msaaUnavailable || (r->glAdopt == 0 && r->egl && liteGlEglHeadlessIsSoftware(r->egl)))
    {
        samples = 1;
    }
    if (samples > 1 && !createRenderTargets(r->targets, w, h, samples))
    {
        liteGlLog(ISAACSIM_LITE_GL_LOG_WARN, "lite.gl",
                  "multisampled render targets unavailable (%s); rendering without MSAA", g_err.c_str());
        destroyFrameTargets(r->targets);
        glDiscardErrors();
        r->msaaUnavailable = true;
        samples = 1;
        g_err.clear();
    }
    if (samples <= 1 && !createRenderTargets(r->targets, w, h, 1))
    {
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        return false;
    }

    glGenFramebuffers(1, &r->targets.resolveFbo);
    glBindFramebuffer(GL_FRAMEBUFFER, r->targets.resolveFbo);
    /* resolveColor is a TEXTURE (not a renderbuffer) so the adopt/GUI path can sample it
     * directly into the Qt widget -- and glReadPixels still works for the headless path. */
    glGenTextures(1, &r->targets.resolveColor);
    glBindTexture(GL_TEXTURE_2D, r->targets.resolveColor);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, r->targets.resolveColor, 0);
    glBindTexture(GL_TEXTURE_2D, 0);
    if (!glFramebufferComplete(GL_FRAMEBUFFER, "resolve FBO"))
    {
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        return false;
    }

    glBindFramebuffer(GL_FRAMEBUFFER, 0);

    /* The adopted/FBO path never reads pixels.  Do not allocate or perturb PBO
     * state there; keep these buffers exclusive to the owned headless path. */
    if (r->glAdopt == 0 &&
        (getenv("ISAACSIM_LITE_GL_ASYNC_READBACK") && getenv("ISAACSIM_LITE_GL_ASYNC_READBACK")[0] == '1'))
    {
        if (!r->targets.packPbo)
        {
            glGenBuffers(1, &r->targets.packPbo);
        }
        glBindBuffer(GL_PIXEL_PACK_BUFFER, r->targets.packPbo);
        glBufferData(
            GL_PIXEL_PACK_BUFFER, static_cast<GLsizeiptr>(w) * static_cast<GLsizeiptr>(h) * 4, nullptr, GL_STREAM_READ);
        glBindBuffer(GL_PIXEL_PACK_BUFFER, 0);
    }

    if (!glErrorsOk("ensureFbos"))
    {
        return false;
    }

    r->targets.fboW = w;
    r->targets.fboH = h;

    return true;
}

/* (Re)create the AO prepass target: an RGBA8 world-normal color attachment and
 * its OWN DEPTH_COMPONENT24 texture, both w x h -- the pixel grid the color pass
 * shades on, so a fragment's AO is looked up at its own gl_FragCoord with no
 * rescale.
 *
 * It does NOT reuse renderFbo's depth. That depth is multisampled, so SSAO
 * cannot sample it, and sharing would also mean the color pass either re-clears
 * it (and throws the prepass away) or skips its depth clear (and depends on the
 * prepass having run). One extra depth texture, ~1.9 MB at 800x600, buys a
 * prepass the color pass cannot interact with at all. GL must be current. */
static bool ensureAoTargets(LiteGlRenderer* r, int w, int h)
{
    if (r->targets.aoFbo && r->targets.aoW == w && r->targets.aoH == h)
    {
        return true;
    }
    if (r->targets.aoFbo)
    {
        glDeleteFramebuffers(1, &r->targets.aoFbo);
    }
    if (r->targets.aoNormal)
    {
        glDeleteTextures(1, &r->targets.aoNormal);
    }
    if (r->targets.aoDepth)
    {
        glDeleteTextures(1, &r->targets.aoDepth);
    }
    r->targets.aoFbo = r->targets.aoNormal = r->targets.aoDepth = 0;
    r->targets.aoW = r->targets.aoH = 0;

    glGenFramebuffers(1, &r->targets.aoFbo);
    glBindFramebuffer(GL_FRAMEBUFFER, r->targets.aoFbo);

    glGenTextures(1, &r->targets.aoNormal);
    glBindTexture(GL_TEXTURE_2D, r->targets.aoNormal);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    /* NEAREST both ways: a filtered normal on a silhouette is the average of
     * two unrelated surfaces, which tilts the SSAO hemisphere into the geometry
     * and draws a dark rim exactly where the occlusion estimate is already
     * least reliable. */
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, r->targets.aoNormal, 0);

    glGenTextures(1, &r->targets.aoDepth);
    glBindTexture(GL_TEXTURE_2D, r->targets.aoDepth);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, w, h, 0, GL_DEPTH_COMPONENT, GL_UNSIGNED_INT, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    /* Plain depth-VALUE sampling, not a shadow compare -- the SSAO pass needs
     * the number, not a <= test against a reference. */
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_NONE);
    glBindTexture(GL_TEXTURE_2D, 0);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, r->targets.aoDepth, 0);

    if (!glFramebufferComplete(GL_FRAMEBUFFER, "AO prepass FBO"))
    {
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        return false;
    }
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    if (!glErrorsOk("ensureAoTargets"))
    {
        return false;
    }
    r->targets.aoW = w;
    r->targets.aoH = h;
    return true;
}

/* Snapshot + restore every caller-owned state value the adopted-context path
 * changes.  Qt guarantees only a current context, its FBO, and a viewport on
 * entry to paintGL; all other state may be inherited from its compositor or a
 * prior QPainter pass. */
struct IndexedBufferSave
{
    GLint name = 0;
    GLint64 start = 0;
    GLint64 size = 0;
};

struct GlStateSave
{
    static constexpr int s_kTextureUnits = 12; /* material 0..9 + shadow 10..11 */
    GLint fbo, readFbo, vp[4], prog, vao;
    GLint activeTex, tex2d[s_kTextureUnits], sampler[s_kTextureUnits];
    GLint ubuf, abuf, ebuf, packBuf, unpackBuf, renderbuffer;
    GLint packAlignment, packRowLength, packSkipPixels, packSkipRows;
    GLint unpackAlignment, unpackRowLength, unpackSkipPixels, unpackSkipRows;
    IndexedBufferSave uboIndexed[2];
    GLint frontFace, cullFaceMode, depthFunc;
    GLint blendSrcRgb, blendDstRgb, blendSrcAlpha, blendDstAlpha;
    GLint blendEqRgb, blendEqAlpha;
    GLboolean colorMask[4], depthMask;
    GLboolean depth, cull, blend, scissor, stencil, rasterizerDiscard;
    GLboolean polygonOffset, sampleAlphaToCoverage, sampleCoverage, sampleMask, dither;
#if defined(NUSD_DESKTOP_GL)
    GLboolean framebufferSrgb, colorLogicOp, multisample;
    GLboolean primitiveRestart, depthClamp;
    GLint primitiveRestartIndex, polygonMode[2];
    std::vector<GLboolean> clipDistance;
#endif
    GLfloat clear[4], clearDepth, depthRange[2], blendColor[4];
    GLfloat polygonOffsetFactor, polygonOffsetUnits;
};

static void glIndexedBufferSave(IndexedBufferSave* state, GLenum target, GLenum startTarget, GLenum sizeTarget, GLuint index)
{
    glGetIntegeri_v(target, index, &state->name);
    if (state->name)
    {
        glGetInteger64i_v(startTarget, index, &state->start);
        glGetInteger64i_v(sizeTarget, index, &state->size);
    }
}

static void glIndexedBufferRestore(const IndexedBufferSave* s, GLenum target, GLuint index)
{
    if (s->name && s->size > 0)
    {
        glBindBufferRange(target, index, static_cast<GLuint>(s->name), static_cast<GLintptr>(s->start),
                          static_cast<GLsizeiptr>(s->size));
    }
    else
    {
        glBindBufferBase(target, index, static_cast<GLuint>(s->name));
    }
}

static void glStateSave(GlStateSave* s)
{
    glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &s->fbo);
    glGetIntegerv(GL_READ_FRAMEBUFFER_BINDING, &s->readFbo);
    glGetIntegerv(GL_VIEWPORT, s->vp);
    glGetIntegerv(GL_CURRENT_PROGRAM, &s->prog);
    glGetIntegerv(GL_VERTEX_ARRAY_BINDING, &s->vao);
    glGetIntegerv(GL_ACTIVE_TEXTURE, &s->activeTex);
    for (int i = 0; i < GlStateSave::s_kTextureUnits; ++i)
    {
        glActiveTexture(GL_TEXTURE0 + i);
        glGetIntegerv(GL_TEXTURE_BINDING_2D, &s->tex2d[i]);
        glGetIntegerv(GL_SAMPLER_BINDING, &s->sampler[i]);
    }
    glActiveTexture(static_cast<GLenum>(s->activeTex));
    glGetIntegerv(GL_UNIFORM_BUFFER_BINDING, &s->ubuf);
    glGetIntegerv(GL_ARRAY_BUFFER_BINDING, &s->abuf);
    glGetIntegerv(GL_ELEMENT_ARRAY_BUFFER_BINDING, &s->ebuf);
    glGetIntegerv(GL_PIXEL_PACK_BUFFER_BINDING, &s->packBuf);
    glGetIntegerv(GL_PIXEL_UNPACK_BUFFER_BINDING, &s->unpackBuf);
    glGetIntegerv(GL_RENDERBUFFER_BINDING, &s->renderbuffer);
    glGetIntegerv(GL_PACK_ALIGNMENT, &s->packAlignment);
    glGetIntegerv(GL_PACK_ROW_LENGTH, &s->packRowLength);
    glGetIntegerv(GL_PACK_SKIP_PIXELS, &s->packSkipPixels);
    glGetIntegerv(GL_PACK_SKIP_ROWS, &s->packSkipRows);
    glGetIntegerv(GL_UNPACK_ALIGNMENT, &s->unpackAlignment);
    glGetIntegerv(GL_UNPACK_ROW_LENGTH, &s->unpackRowLength);
    glGetIntegerv(GL_UNPACK_SKIP_PIXELS, &s->unpackSkipPixels);
    glGetIntegerv(GL_UNPACK_SKIP_ROWS, &s->unpackSkipRows);
    glIndexedBufferSave(&s->uboIndexed[0], GL_UNIFORM_BUFFER_BINDING, GL_UNIFORM_BUFFER_START, GL_UNIFORM_BUFFER_SIZE, 0);
    glIndexedBufferSave(&s->uboIndexed[1], GL_UNIFORM_BUFFER_BINDING, GL_UNIFORM_BUFFER_START, GL_UNIFORM_BUFFER_SIZE, 1);
    glGetIntegerv(GL_FRONT_FACE, &s->frontFace);
    glGetIntegerv(GL_CULL_FACE_MODE, &s->cullFaceMode);
    glGetIntegerv(GL_DEPTH_FUNC, &s->depthFunc);
    glGetIntegerv(GL_BLEND_SRC_RGB, &s->blendSrcRgb);
    glGetIntegerv(GL_BLEND_DST_RGB, &s->blendDstRgb);
    glGetIntegerv(GL_BLEND_SRC_ALPHA, &s->blendSrcAlpha);
    glGetIntegerv(GL_BLEND_DST_ALPHA, &s->blendDstAlpha);
    glGetIntegerv(GL_BLEND_EQUATION_RGB, &s->blendEqRgb);
    glGetIntegerv(GL_BLEND_EQUATION_ALPHA, &s->blendEqAlpha);
    glGetBooleanv(GL_COLOR_WRITEMASK, s->colorMask);
    glGetBooleanv(GL_DEPTH_WRITEMASK, &s->depthMask);
    s->depth = glIsEnabled(GL_DEPTH_TEST);
    s->cull = glIsEnabled(GL_CULL_FACE);
    s->blend = glIsEnabled(GL_BLEND);
    s->scissor = glIsEnabled(GL_SCISSOR_TEST);
    s->stencil = glIsEnabled(GL_STENCIL_TEST);
    s->rasterizerDiscard = glIsEnabled(GL_RASTERIZER_DISCARD);
    s->polygonOffset = glIsEnabled(GL_POLYGON_OFFSET_FILL);
    s->sampleAlphaToCoverage = glIsEnabled(GL_SAMPLE_ALPHA_TO_COVERAGE);
    s->sampleCoverage = glIsEnabled(GL_SAMPLE_COVERAGE);
    s->sampleMask = glIsEnabled(GL_SAMPLE_MASK);
    s->dither = glIsEnabled(GL_DITHER);
#if defined(NUSD_DESKTOP_GL)
    s->multisample = glIsEnabled(GL_MULTISAMPLE);
    s->framebufferSrgb = glIsEnabled(GL_FRAMEBUFFER_SRGB);
    s->colorLogicOp = glIsEnabled(GL_COLOR_LOGIC_OP);
    s->primitiveRestart = glIsEnabled(GL_PRIMITIVE_RESTART);
    s->depthClamp = glIsEnabled(GL_DEPTH_CLAMP);
    glGetIntegerv(GL_PRIMITIVE_RESTART_INDEX, &s->primitiveRestartIndex);
    glGetIntegerv(GL_POLYGON_MODE, s->polygonMode);
    GLint maxClipDistances = 0;
    glGetIntegerv(GL_MAX_CLIP_DISTANCES, &maxClipDistances);
    s->clipDistance.resize(static_cast<size_t>(maxClipDistances));
    for (GLint i = 0; i < maxClipDistances; ++i)
    {
        s->clipDistance[static_cast<size_t>(i)] = glIsEnabled(GL_CLIP_DISTANCE0 + i);
    }
#endif
    glGetFloatv(GL_COLOR_CLEAR_VALUE, s->clear);
    glGetFloatv(GL_DEPTH_CLEAR_VALUE, &s->clearDepth);
    glGetFloatv(GL_DEPTH_RANGE, s->depthRange);
    glGetFloatv(GL_BLEND_COLOR, s->blendColor);
    glGetFloatv(GL_POLYGON_OFFSET_FACTOR, &s->polygonOffsetFactor);
    glGetFloatv(GL_POLYGON_OFFSET_UNITS, &s->polygonOffsetUnits);
}

static void glSetEnabled(GLenum cap, GLboolean enabled)
{
    if (enabled)
    {
        glEnable(cap);
    }
    else
    {
        glDisable(cap);
    }
}

/* Establish the state the renderer actually assumes.  gpuInit used to set
 * some of this once, but the adopted path restores Qt's state after every
 * frame, so relying on initialization made all later frames caller-dependent. */
static void glStatePrepareForLiteGl(const GlStateSave* callerState = nullptr)
{
#if !defined(NUSD_DESKTOP_GL)
    (void)callerState;
#endif
    glDisable(GL_SCISSOR_TEST);
    glDisable(GL_STENCIL_TEST);
    glDisable(GL_BLEND);
    glDisable(GL_RASTERIZER_DISCARD);
    glDisable(GL_POLYGON_OFFSET_FILL);
    glDisable(GL_SAMPLE_ALPHA_TO_COVERAGE);
    glDisable(GL_SAMPLE_COVERAGE);
    /* The render target is multisampled: a caller's sample mask would drop samples from every edge. */
    glDisable(GL_SAMPLE_MASK);
#if defined(NUSD_DESKTOP_GL)
    glEnable(GL_MULTISAMPLE);
    /* lite.gl's shaders already gamma-encode their output. */
    glDisable(GL_FRAMEBUFFER_SRGB);
    glDisable(GL_COLOR_LOGIC_OP);
    glDisable(GL_PRIMITIVE_RESTART);
    glDisable(GL_DEPTH_CLAMP);
    glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    GLint maxClipDistances = callerState ? static_cast<GLint>(callerState->clipDistance.size()) : 0;
    if (!callerState)
    {
        glGetIntegerv(GL_MAX_CLIP_DISTANCES, &maxClipDistances);
    }
    for (GLint i = 0; i < maxClipDistances; ++i)
    {
        glDisable(GL_CLIP_DISTANCE0 + i);
    }
#endif
    glEnable(GL_DITHER); /* match a fresh headless GL context */
    glDisable(GL_CULL_FACE); /* applyMeshSidedness sets it per mesh */
    glCullFace(GL_BACK);
    glFrontFace(GL_CW);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
    glDepthMask(GL_TRUE);
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    /* Empty background is BLACK, matching the measured official ovrtx 0.4
     * product output (rig frames 2026-07-18: official corner pixels (0,0,0);
     * the previous 0.66 gray read as (168,168,168) and alone dominated the
     * whole-frame MAE against the official engine). */
    glClearColor(0.0f, 0.0f, 0.0f, 1.0f);
#if defined(NUSD_DESKTOP_GL)
    glClearDepth(1.0);
    glDepthRange(0.0, 1.0);
#else
    glClearDepthf(1.0f);
    glDepthRangef(0.0f, 1.0f);
#endif
    /* Client pointers passed to texture upload must not be interpreted as PBO
     * offsets inherited from the embedding application. */
    glBindBuffer(GL_PIXEL_PACK_BUFFER, 0);
    glBindBuffer(GL_PIXEL_UNPACK_BUFFER, 0);
    glPixelStorei(GL_PACK_ALIGNMENT, 4);
    glPixelStorei(GL_PACK_ROW_LENGTH, 0);
    glPixelStorei(GL_PACK_SKIP_PIXELS, 0);
    glPixelStorei(GL_PACK_SKIP_ROWS, 0);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
    glPixelStorei(GL_UNPACK_ROW_LENGTH, 0);
    glPixelStorei(GL_UNPACK_SKIP_PIXELS, 0);
    glPixelStorei(GL_UNPACK_SKIP_ROWS, 0);
    /* A sampler object overrides the filtering/wrap parameters on the texture
     * itself.  Inherited Qt/caller samplers must not affect lite.gl units. */
    for (int i = 0; i < GlStateSave::s_kTextureUnits; ++i)
    {
        glBindSampler(static_cast<GLuint>(i), 0);
    }
    glActiveTexture(GL_TEXTURE0);
}

static void glStateRestore(const GlStateSave* s)
{
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, static_cast<GLuint>(s->fbo));
    glBindFramebuffer(GL_READ_FRAMEBUFFER, static_cast<GLuint>(s->readFbo));
    glViewport(s->vp[0], s->vp[1], s->vp[2], s->vp[3]);
    glUseProgram(static_cast<GLuint>(s->prog));
    glBindVertexArray(static_cast<GLuint>(s->vao));
#if defined(NUSD_DESKTOP_GL)
    if (s->vao)
    {
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, static_cast<GLuint>(s->ebuf));
    }
#else
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, static_cast<GLuint>(s->ebuf));
#endif
    glIndexedBufferRestore(&s->uboIndexed[0], GL_UNIFORM_BUFFER, 0);
    glIndexedBufferRestore(&s->uboIndexed[1], GL_UNIFORM_BUFFER, 1);
    glBindBuffer(GL_UNIFORM_BUFFER, static_cast<GLuint>(s->ubuf));
    glBindBuffer(GL_ARRAY_BUFFER, static_cast<GLuint>(s->abuf));
    glBindBuffer(GL_PIXEL_PACK_BUFFER, static_cast<GLuint>(s->packBuf));
    glBindBuffer(GL_PIXEL_UNPACK_BUFFER, static_cast<GLuint>(s->unpackBuf));
    glBindRenderbuffer(GL_RENDERBUFFER, static_cast<GLuint>(s->renderbuffer));
    glPixelStorei(GL_PACK_ALIGNMENT, s->packAlignment);
    glPixelStorei(GL_PACK_ROW_LENGTH, s->packRowLength);
    glPixelStorei(GL_PACK_SKIP_PIXELS, s->packSkipPixels);
    glPixelStorei(GL_PACK_SKIP_ROWS, s->packSkipRows);
    glPixelStorei(GL_UNPACK_ALIGNMENT, s->unpackAlignment);
    glPixelStorei(GL_UNPACK_ROW_LENGTH, s->unpackRowLength);
    glPixelStorei(GL_UNPACK_SKIP_PIXELS, s->unpackSkipPixels);
    glPixelStorei(GL_UNPACK_SKIP_ROWS, s->unpackSkipRows);
    glFrontFace(static_cast<GLenum>(s->frontFace));
    glCullFace(static_cast<GLenum>(s->cullFaceMode));
    glDepthFunc(static_cast<GLenum>(s->depthFunc));
    glDepthMask(s->depthMask);
    glColorMask(s->colorMask[0], s->colorMask[1], s->colorMask[2], s->colorMask[3]);
    glBlendFuncSeparate(static_cast<GLenum>(s->blendSrcRgb), static_cast<GLenum>(s->blendDstRgb),
                        static_cast<GLenum>(s->blendSrcAlpha), static_cast<GLenum>(s->blendDstAlpha));
    glBlendEquationSeparate(static_cast<GLenum>(s->blendEqRgb), static_cast<GLenum>(s->blendEqAlpha));
    glBlendColor(s->blendColor[0], s->blendColor[1], s->blendColor[2], s->blendColor[3]);
    glPolygonOffset(s->polygonOffsetFactor, s->polygonOffsetUnits);
    for (int i = 0; i < GlStateSave::s_kTextureUnits; ++i)
    {
        glActiveTexture(GL_TEXTURE0 + i);
        glBindTexture(GL_TEXTURE_2D, static_cast<GLuint>(s->tex2d[i]));
        glBindSampler(static_cast<GLuint>(i), static_cast<GLuint>(s->sampler[i]));
    }
    glActiveTexture(static_cast<GLenum>(s->activeTex));
    glClearColor(s->clear[0], s->clear[1], s->clear[2], s->clear[3]);
#if defined(NUSD_DESKTOP_GL)
    glClearDepth(static_cast<GLdouble>(s->clearDepth));
    glDepthRange(static_cast<GLdouble>(s->depthRange[0]), static_cast<GLdouble>(s->depthRange[1]));
#else
    glClearDepthf(s->clearDepth);
    glDepthRangef(s->depthRange[0], s->depthRange[1]);
#endif
    glSetEnabled(GL_DEPTH_TEST, s->depth);
    glSetEnabled(GL_CULL_FACE, s->cull);
    glSetEnabled(GL_BLEND, s->blend);
    glSetEnabled(GL_SCISSOR_TEST, s->scissor);
    glSetEnabled(GL_STENCIL_TEST, s->stencil);
    glSetEnabled(GL_RASTERIZER_DISCARD, s->rasterizerDiscard);
    glSetEnabled(GL_POLYGON_OFFSET_FILL, s->polygonOffset);
    glSetEnabled(GL_SAMPLE_ALPHA_TO_COVERAGE, s->sampleAlphaToCoverage);
    glSetEnabled(GL_SAMPLE_COVERAGE, s->sampleCoverage);
    glSetEnabled(GL_SAMPLE_MASK, s->sampleMask);
    glSetEnabled(GL_DITHER, s->dither);
#if defined(NUSD_DESKTOP_GL)
    glSetEnabled(GL_MULTISAMPLE, s->multisample);
    glSetEnabled(GL_FRAMEBUFFER_SRGB, s->framebufferSrgb);
    glSetEnabled(GL_COLOR_LOGIC_OP, s->colorLogicOp);
    glPrimitiveRestartIndex(static_cast<GLuint>(s->primitiveRestartIndex));
    glSetEnabled(GL_PRIMITIVE_RESTART, s->primitiveRestart);
    glSetEnabled(GL_DEPTH_CLAMP, s->depthClamp);
    /* Core profile exposes one front-and-back mode; the query returns the
     * same value in both slots and GL_FRONT/GL_BACK are invalid enums. */
    glPolygonMode(GL_FRONT_AND_BACK, static_cast<GLenum>(s->polygonMode[0]));
    for (size_t i = 0; i < s->clipDistance.size(); ++i)
    {
        glSetEnabled(GL_CLIP_DISTANCE0 + static_cast<GLenum>(i), s->clipDistance[i]);
    }
#endif
}

static LiteGlResult glStateFinishAdopted(const GlStateSave* s, LiteGlResult rc, const char* where)
{
    /* Preserve the render/setup diagnostic if restoration also fails. */
    std::string primaryError = g_err;
    glStateRestore(s);
    bool restored = glErrorsOk(where);
    if (rc.status != 0)
    {
        g_err = primaryError;
        return rc;
    }
    return restored ? rc : fail(g_err);
}

/* Lazily create (or up-axis-rebuild) the grid overlay's pipeline + quad
 * vertex buffer. Called only from an ENABLED frame with GL current, so a
 * disabled renderer never allocates GL objects for the overlay. */
static bool ensureGridResources(LiteGlRenderer* r)
{
    if (!r->gridPipe)
    {
        GpuVertexAttrib attrs[4] = {
            { 0, 0, ISAACSIM_LITE_GL_GPU_FORMAT_FLOAT3 }, /* world position       */
            { 1, 12, ISAACSIM_LITE_GL_GPU_FORMAT_FLOAT2 }, /* ground-plane coords  */
            { 2, 20, ISAACSIM_LITE_GL_GPU_FORMAT_FLOAT3 }, /* u-axis line color    */
            { 3, 32, ISAACSIM_LITE_GL_GPU_FORMAT_FLOAT3 }, /* v-axis line color    */
        };
        GpuPipelineDesc gd{};
        gd.vertGlsl = g_kGridVertexShader;
        gd.fragGlsl = g_kGridFragmentShader;
        gd.vertexStride = g_kGridVertexStride;
        gd.attribs = attrs;
        gd.nattribs = 4;
        r->gridPipe = gpuCreatePipeline(r->gpu, &gd);
        if (!r->gridPipe)
        {
            g_err = "gpu_create_pipeline (grid overlay) failed";
            return false;
        }
    }
    const int upAxis = r->scene.upAxis;
    if (!r->gridVb || r->gridVbUpAxis != upAxis)
    {
        if (r->gridVb)
        {
            gpuDestroyBuffer(r->gpu, r->gridVb);
            r->gridVb = nullptr;
        }
        float verts[g_kGridVertexCount * g_kGridVertexFloats];
        buildGridQuad(upAxis, verts);
        GpuBufferDesc vd{ ISAACSIM_LITE_GL_GPU_BUFFER_VERTEX, sizeof(verts), verts };
        r->gridVb = gpuCreateBuffer(r->gpu, &vd);
        if (!r->gridVb)
        {
            g_err = "gpu_create_buffer (grid overlay quad) failed";
            return false;
        }
        r->gridVbUpAxis = upAxis;
    }
    return true;
}

/* Draw the grid + axes overlay into the current render target. Runs between
 * the opaque and transparent scene passes: depth-TESTED (opaque geometry
 * occludes the grid, matching stock) with depth WRITES off (the grid can
 * never occlude scene content or leak into the Depth AOV), alpha-blended
 * over the frame so transparent geometry later blends on top of it. The
 * caller re-binds the material pipeline afterwards. */
static bool drawGridOverlay(LiteGlRenderer* r, const M4& view, const M4& proj, const float eye3[3])
{
    if (!ensureGridResources(r))
    {
        return false;
    }
    gpuCmdBindPipeline(r->gpu, r->gridPipe);
    gpuCmdSetViewProj(r->gpu, view.m, proj.m);
    gpuCmdSetEyePos(r->gpu, eye3);
    gpuCmdBindVertexBuffer(r->gpu, r->gridVb);
    glDisable(GL_CULL_FACE); /* plane is visible from both sides */
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    /* Pull the editor grid slightly toward the camera so an authored floor on
     * the same mathematical plane cannot z-fight it into a blurred/dim pattern.
     * Depth testing remains enabled, so real geometry still occludes the grid. */
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(-1.0f, -1.0f);
    glDepthMask(GL_FALSE);
    gpuCmdDraw(r->gpu, g_kGridVertexCount, 0);
    glDepthMask(GL_TRUE);
    glDisable(GL_POLYGON_OFFSET_FILL);
    glDisable(GL_BLEND);
    glBindVertexArray(0);
    return glErrorsOk("grid overlay draw");
}

/* Make the GPU's environment match what this scene + host asked for. Called
 * once per frame with GL current (the environment creates GL textures) and
 * AFTER any scene rebuild, because the scene is where the DomeLight comes from.
 *
 * Precedence:
 *   1. liteGlSetEnvironment() -- an explicit host override, e.g. robot-usdview's
 *      LITE_GL_ENV_HDR inspection knob. A host that names an HDR means it.
 *   2. the scene's first authored UsdLuxDomeLight (Scene::hasDome). Textured
 *      domes go through the same HDR loader; a TEXTURELESS dome is a uniform
 *      environment of color * intensity * 2^exposure, which is the whole point:
 *      it is what makes official ovrtx render this scene's sky (222,223,225)
 *      where lite.gl rendered (0,0,0) over all 252,166 background pixels.
 *   3. nothing -- the synthetic hemisphere rig + MuJoCo headlight, unchanged.
 *
 * An environment removes the synthetic rig only when it IS the scene's rig --
 * see envOwnsLighting below. Keying that on hasDome alone was a measured
 * regression (robot-usdview/welcome.usda authors a dome AND a DistantLight,
 * and lost 13% of its brightness to a 0.84-nit dome evicting the fill), and so
 * was the radiance threshold that replaced it: a threshold makes the frame
 * discontinuous in a number the author is entitled to sweep.
 *
 * Reloading is keyed on the resolved request, not on a dirty bit alone, so a
 * per-frame rebuild of an unchanged dome does not re-project SH and re-upload
 * textures every frame, while a live intensity/color edit does. Clearing
 * first means NULL really disables IBL, replacing an HDR cannot leak the
 * previous textures/program, and a failed replacement falls back cleanly
 * instead of retaining half of either environment. */
static void applyEnvironment(LiteGlRenderer* r)
{
    int wantSource = 0;
    std::string wantPath;
    float wantColor[3] = { 1.0f, 1.0f, 1.0f };
    float wantIntensity = 1.0f;
    if (!r->envPath.empty())
    {
        wantSource = 1;
        wantPath = r->envPath;
        wantIntensity = r->envIntensity;
    }
    else if (r->scene.hasDome)
    {
        wantSource = 2;
        wantPath = r->scene.domeHdrPath;
        /* Floor at 0. A negative dome intensity is not a thing a light can
         * emit, and gpu.h reserves envIntensity < -1 as an INTERNAL
         * visible-dome marker the fragment shaders branch on -- an authored
         * negative would silently land on that sentinel. */
        wantIntensity = r->scene.domeIntensity > 0.0f ? r->scene.domeIntensity : 0.0f;
        for (int c = 0; c < 3; c++)
        {
            wantColor[c] = r->scene.domeColor[c];
        }
    }
    /* Every non-dome light prim the scene declares, whether or not lite.gl has a
     * GpuLight::kind for it. Resolved here, above the early-out, because
     * envOwnsLighting is a function of exactly this count, so a light
     * appearing or disappearing has to re-open a dome request that is otherwise
     * byte-identical. Only source 2 reads it: a host-named HDR owns the frame
     * whatever else is authored, and a dome-free scene must keep resolving to
     * the no-environment state the renderer already holds (see the field
     * comment on envAppliedPath) rather than be dragged through a pointless
     * destroy/reset every time a light count changes. */
    const int wantNlights = wantSource == 2 ? static_cast<int>(r->sceneLights.size()) + r->scene.nlightsUnsupported : 0;
    if (!r->envDirty && wantSource == r->envSource && wantPath == r->envAppliedPath &&
        wantIntensity == r->envAppliedIntensity && wantNlights == r->envAppliedNlights &&
        wantColor[0] == r->envAppliedColor[0] && wantColor[1] == r->envAppliedColor[1] &&
        wantColor[2] == r->envAppliedColor[2])
    {
        return;
    }
    r->envDirty = false;
    r->envSource = wantSource;
    r->envAppliedPath = wantPath;
    r->envAppliedIntensity = wantIntensity;
    r->envAppliedNlights = wantNlights;
    for (int c = 0; c < 3; c++)
    {
        r->envAppliedColor[c] = wantColor[c];
    }

    gpuDestroyEnvironment(r->gpu);
    gpuSetFallbackLighting(r->gpu, 1);
    gpuSetToneMapping(r->gpu, 1.0f, 1.0f, 1.0f, 0u);
    r->envLoaded = false;
    r->envFailed = false;
    r->envOwnsLighting = false;
    if (wantSource == 0)
    {
        return;
    }

    /* Sign of the intensity argument selects the texel convention (gl/
     * gpu.h): a DomeLight is RADIOMETRIC -- the authored number is baked into
     * the radiance texels and the shaders see a +1.0 marker -- while the host
     * override stays on the LEGACY auto-exposed path its 4.5/2000 tone pair
     * was calibrated against. */
    const float loadIntensity = (wantSource == 1) ? -wantIntensity : wantIntensity;
    bool ok = false;
    if (wantPath.empty())
    {
        ok = gpuLoadEnvironmentUniform(r->gpu, wantColor, loadIntensity) != 0;
    }
    else
    {
        isaacsim::rendering::lite::gl::details::LocalAssetFile localEnvironment;
        std::string assetError;
        if (!localEnvironment.open(wantPath, assetError))
        {
            liteGlLog(ISAACSIM_LITE_GL_LOG_ERROR, "lite.gl", "%s", assetError.c_str());
        }
        else
        {
            ok = gpuLoadEnvironmentTintedIntensity(r->gpu, localEnvironment.getPath().c_str(), loadIntensity,
                                                   wantSource == 1 ? nullptr : wantColor) != 0;
        }
    }
    if (!ok)
    {
        gpuDestroyEnvironment(r->gpu);
        gpuSetFallbackLighting(r->gpu, 1);
        gpuSetToneMapping(r->gpu, 1.0f, 1.0f, 1.0f, 0u);
        r->envFailed = true; /* sticky: do not retry a bad HDR every frame */
        return;
    }
    gpuSetEnvironmentIntensity(r->gpu, loadIntensity);
    /* Tone mapping stays on the HOST override only. A radiometric dome needs no
     * lift at all -- that is the entire point of baking the authored intensity
     * into the texels: the sky and the surfaces then share one camera transform
     * and both are exactly linear in the authored number, so there is nothing
     * left for a per-source tone pair to compensate. The host override's
     * `intensity` is a different quantity (a viewer knob defaulting to 1.0 on
     * an auto-exposed HDR), so it keeps its long-standing lift. */
    if (wantSource == 1)
    {
        gpuSetToneMapping(r->gpu, 4.5f, 2000.0f, 1.0f, 0u);
    }
    else
    {
        gpuSetToneMapping(r->gpu, 1.0f, 1.0f, 1.0f, 0u);
    }
    r->envLoaded = true;

    /* Does this environment actually LIGHT the frame, or is it merely present?
     *
     * A host that names an HDR always means it (source 1). For a DomeLight the
     * question is answered by ONE fact about the scene graph -- is the dome the
     * only light prim in it? -- and by NOTHING about how bright it is:
     *
     *     owns == (no other authored light prim exists)
     *
     * `sceneLights` holds the authored lights lite.gl can evaluate and
     * `nlightsUnsupported` the active ones it cannot (DiskLight, CylinderLight
     * -- there is no GpuLight::kind for either), so the two together are every
     * non-dome light prim in the scene and the predicate is their sum being 0.
     * This is the shape upstream uses (nanousd viewer.c:1620,
     * `gpuSetFallbackLighting(gpu, hasAuthoredLight ? 0 : 1)`): a boolean
     * fact about what the author put in the stage, no radiometric threshold.
     *
     * It REPLACES a `radiance >= 67.6 nits` gate that was a cliff, not a
     * partition. That gate switched off BOTH the headlight here and the
     * shader's hemisphere fill (u_envOwnsLighting, shaders_gles.h:983) the
     * instant a dome crossed it, and the two together are worth ~20 frame
     * luminance -- so the frame got DARKER as the author made the light
     * brighter. Measured on this bench, sweeping only inputs:intensity:
     *   robot_ground_scene 71 -> 72 (67.25 -> 68.20 nits): lite.gl frame luminance
     *     80.742 -> 61.058 (-24%) while official went 95.033 -> 95.615 (+0.6%);
     *     cross-stack MAE 19.029 -> 34.997.
     *   franka_factory 67 -> 68 (its dome is white, so nits == intensity):
     *     87.091 -> 20.244 (-77%), MAE 68.994 -> 2.364.
     * Under the scene-graph predicate those same steps are 80.742 -> 81.379
     * (official 94.979 -> 95.615) and 20.004 -> 20.244, and both scenes are
     * monotone in intensity over 1..2000 with no reversal anywhere.
     *
     * The dark end is what proves the threshold was answering the wrong
     * question. franka_factory is dome-ONLY, and at intensity 1 official
     * renders it at frame luminance 0.029 -- essentially black, because the
     * attach lane has no synthetic rig at all. The 67.6-nit gate kept lite.gl's
     * fill there and rendered 75.211, MAE 74.822 / 98.61% of pixels off by
     * >32. Owning by scene graph renders 0.001, MAE 0.046. A dome that is the
     * whole rig is the whole answer at EVERY intensity, including a dim one.
     *
     * Both halves of the sum are load-bearing, each measured by knocking it
     * out on the scene that needs it:
     *   - evaluable lights: robot-usdview/welcome.usda is a 0.84-nit dome plus
     *     a DistantLight. Letting the dome own it drops frame luminance
     *     107.060 -> 93.091 (-13%) and MAE 22.002 -> 32.748. The synthetic
     *     hemisphere there is not standing in for the dome; it stands in for
     *     the bounce lite.gl does not compute, which is why the shader dims it to
     *     0.18x once a scene light exists (shaders_gles.h:836) rather than
     *     dropping it. A dome supplies no bounce.
     *   - unsupported lights: franka_factory_pickplace is a 226-nit dome plus a
     *     DiskLight of intensity 100 at exposure 5 that lite.gl drops on the
     *     floor. Letting the dome own it gives MAE 57.116 / 83.73% against
     *     22.062 / 15.37%: a scene whose key light is invisible to this
     *     renderer is not a scene its dome can light on its own. */
    r->envOwnsLighting = (wantSource == 1) || (wantNlights == 0);
    gpuSetFallbackLighting(r->gpu, r->envOwnsLighting ? 0 : 1);
    gpuSetEnvironmentOwnsLighting(r->gpu, r->envOwnsLighting ? 1 : 0);
    /* Host-override HDRs have no authored rotation; only a DomeLight does. */
    gpuSetEnvironmentRotation(r->gpu, wantSource == 2 ? r->scene.domeRotationY : 0.0f);
}

static GLuint prepareExportTexture(LiteGlRenderer* r);

namespace
{

bool updateViewVisibility(LiteGlRenderer* r, const M4& projectionView)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.rendering.lite.gl");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "LiteGl.cullViewMeshes");
    if (r->spatialCulling && r->visibilityValid && !r->meshDataDirty &&
        r->viewVisible.size() == static_cast<size_t>(r->scene.nmeshes) &&
        std::memcmp(&projectionView, &r->visibilityViewProjection, sizeof(projectionView)) == 0)
    {
        return true;
    }
    try
    {
        if (r->meshDataDirty || r->cullingBounds.size() != static_cast<size_t>(r->scene.nmeshes))
        {
            ISAACSIM_PROFILE_REGION(
                s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "LiteGl.updateCullingBounds");
            r->cullingBounds.resize(static_cast<size_t>(r->scene.nmeshes));
            for (int index = 0; index < r->scene.nmeshes; ++index)
            {
                const SceneMesh& mesh = r->scene.meshes[index];
                r->cullingBounds[index] = isaacsim::rendering::lite::gl::details::computeCullingBounds(
                    mesh.localBoundsMin, mesh.localBoundsMax, mesh.worldXform);
            }
        }
        r->viewVisible.resize(static_cast<size_t>(r->scene.nmeshes));
        const isaacsim::rendering::lite::gl::details::CameraFrustum frustum(projectionView.m);
        // Small moving scenes retain the linear test rather than paying to refit a hierarchy.
        const bool useHierarchy = r->spatialCulling && r->scene.nmeshes >= g_kLargeSceneMeshes;
        if (useHierarchy)
        {
            bool changed = r->spatialBounds.size() != static_cast<size_t>(r->scene.nmeshes);
            r->spatialBounds.resize(static_cast<size_t>(r->scene.nmeshes));
            // Like the culling bounds above, mesh bounds change only with mesh data, so a camera-only move skips this
            // pass and queries the unchanged hierarchy.
            if (changed || r->meshDataDirty)
            {
                for (int index = 0; index < r->scene.nmeshes; ++index)
                {
                    const SceneMesh& mesh = r->scene.meshes[index];
                    auto& bounds = r->spatialBounds[index];
                    const auto& culling = r->cullingBounds[index];
                    const bool conservative = culling.conservative;
                    changed = changed || bounds.conservative != conservative ||
                              std::memcmp(bounds.lower, mesh.boundsMin, sizeof(bounds.lower)) != 0 ||
                              std::memcmp(bounds.upper, mesh.boundsMax, sizeof(bounds.upper)) != 0 ||
                              std::memcmp(bounds.uncertainty, culling.uncertainty, sizeof(bounds.uncertainty)) != 0;
                    std::copy_n(mesh.boundsMin, 3, bounds.lower);
                    std::copy_n(mesh.boundsMax, 3, bounds.upper);
                    bounds.conservative = conservative;
                    std::copy_n(culling.uncertainty, 4, bounds.uncertainty);
                }
            }
            if (r->spatialIndex.size() != r->spatialBounds.size())
            {
                r->spatialIndex.build(r->spatialBounds);
            }
            else if (changed)
            {
                r->spatialIndex.refit(r->spatialBounds);
            }
            r->spatialIndex.query(frustum, r->viewVisible);
        }
        for (int index = 0; index < r->scene.nmeshes; ++index)
        {
            const SceneMesh& mesh = r->scene.meshes[index];
            const auto& culling = r->cullingBounds[index];
            const bool intersects =
                useHierarchy ? r->viewVisible[index] != 0 :
                               culling.conservative ||
                                   frustum.intersectsBounds(mesh.boundsMin, mesh.boundsMax, culling.uncertainty);
            r->viewVisible[index] = mesh.visible && !mesh.isProtoOnly && mesh.nvertices > 0 && intersects;
        }
        r->visibilityViewProjection = projectionView;
        r->visibilityValid = true;
    }
    catch (const std::bad_alloc&)
    {
        // Retry a failed build/refit even when the next frame supplies the same bounds.
        r->spatialBounds.clear();
        r->visibilityValid = false;
        return false;
    }
    return true;
}

bool hasMeshBuffers(const LiteGlRenderer* r, int index)
{
    return static_cast<size_t>(index) < r->meshVb.size() && r->meshVb[index] && r->meshIb[index];
}

/* Scene loading gives every mesh its own material slot, so meshes that resolved to
 * the same parameters (and textures) only compare equal by content. Binding either
 * slot then shades identically. Indices below zero bind material 0, as in
 * gpuCmdBindMaterial. */
bool sameMaterial(const LiteGlRenderer* r, int a, int b)
{
    a = a >= 0 ? a : 0;
    b = b >= 0 ? b : 0;
    if (a == b)
    {
        return true;
    }
    const size_t count = r->sceneMaterials.size();
    return static_cast<size_t>(a) < count && static_cast<size_t>(b) < count &&
           std::memcmp(&r->sceneMaterials[a], &r->sceneMaterials[b], sizeof(GpuMaterialParams)) == 0;
}

/* Draw `count` consecutive mesh slots from `first` with one instanced draw. They must
 * share the first mesh's vertex array, index count, sidedness and, with bindMaterials,
 * material. The bound pipeline must declare the batched MeshBlock. */
void drawMeshBatch(LiteGlRenderer* r, int first, int count, bool bindMaterials, int firstSlot = -1)
{
    const SceneMesh& mesh = r->scene.meshes[first];
    applyMeshSidedness(mesh, r->backfaceCull);
    gpuCmdBindMeshBatch(r->gpu, firstSlot < 0 ? first : firstSlot);
    if (bindMaterials)
    {
        gpuCmdBindMaterial(r->gpu, mesh.materialIndex >= 0 ? mesh.materialIndex : 0);
    }
    glBindVertexArray(r->meshVao[first]);
    gpuCmdDrawIndexedBatch(r->gpu, static_cast<uint32_t>(mesh.nindices), static_cast<uint32_t>(count));
    ++r->drawCount;
    /* triCount reports the color pass, the only one that binds materials. */
    if (bindMaterials)
    {
        r->triCount += static_cast<size_t>(mesh.nindices / 3) * static_cast<size_t>(count);
    }
}

bool meshesShareBatch(const LiteGlRenderer* r, int first, int next, bool bindMaterials)
{
    const SceneMesh& head = r->scene.meshes[first];
    const SceneMesh& mesh = r->scene.meshes[next];
    return r->meshVao[first] == r->meshVao[next] && head.nindices == mesh.nindices &&
           meshSidedness(head, r->backfaceCull) == meshSidedness(mesh, r->backfaceCull) &&
           (!bindMaterials || sameMaterial(r, head.materialIndex, mesh.materialIndex));
}

template <typename Include>
bool updateDrawBatches(LiteGlRenderer* r, bool viewChanged, Include include)
{
    r->retainedBatchesActive = r->retainedBatches;
    if (!r->retainedBatches)
    {
        r->gatheredBatches = false;
        return true;
    }
    if (r->scene.nmeshes < g_kLargeSceneMeshes && (r->meshDataDirty || viewChanged))
    {
        // Small moving scenes already have compact runs; retain canonical draws until their inputs settle.
        r->retainedBatchesActive = false;
        r->gatheredBatches = false;
        r->batchLayoutDirty = true;
        return true;
    }
    if (!r->batchLayoutDirty && !viewChanged)
    {
        return true;
    }
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.rendering.lite.gl");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "LiteGl.updateDrawBatches");
    try
    {
        std::vector<int> accepted;
        accepted.reserve(static_cast<size_t>(r->scene.nmeshes));
        for (int index = 0; index < r->scene.nmeshes; ++index)
        {
            if (include(index) && hasMeshBuffers(r, index))
            {
                accepted.push_back(index);
            }
        }
        const int capacity = gpuMeshBatchCapacity(r->gpu);
        const auto compile = [&](bool bindMaterials, bool gather, std::vector<LiteGlRenderer::MeshBatch>& batches)
        {
            batches.clear();
            int previous = -2;
            for (size_t slot = 0; slot < accepted.size(); ++slot)
            {
                const int index = accepted[slot];
                if (!batches.empty() && (gather || index == previous + 1) && batches.back().count < capacity &&
                    meshesShareBatch(r, batches.back().meshIndex, index, bindMaterials))
                {
                    ++batches.back().count;
                }
                else
                {
                    batches.push_back({ index, gather ? r->scene.nmeshes + static_cast<int>(slot) : index, 1 });
                }
                previous = index;
            }
        };
        compile(false, false, r->ambientOcclusionBatches);
        compile(true, false, r->opaqueBatches);
        const size_t ordinaryDraws = r->ambientOcclusionBatches.size() + r->opaqueBatches.size();
        std::vector<LiteGlRenderer::MeshBatch> gatheredAmbient;
        std::vector<LiteGlRenderer::MeshBatch> gatheredOpaque;
        if (accepted.size() <= static_cast<size_t>(std::numeric_limits<int>::max() - r->scene.nmeshes))
        {
            compile(false, true, gatheredAmbient);
            compile(true, true, gatheredOpaque);
        }
        // Keep already compact scenes on the canonical layout: copying a second set of constants must save calls.
        const bool gather = !gatheredOpaque.empty() && gatheredAmbient.size() + gatheredOpaque.size() + 8 < ordinaryDraws;
        if (gather)
        {
            r->ambientOcclusionBatches.swap(gatheredAmbient);
            r->opaqueBatches.swap(gatheredOpaque);
        }
        if (gather != r->gatheredBatches || (gather && accepted != r->gatheredMeshes))
        {
            r->meshDataDirty = true;
        }
        r->gatheredBatches = gather;
        r->gatheredMeshes.swap(accepted);
        r->batchLayoutDirty = false;
        return true;
    }
    catch (const std::bad_alloc&)
    {
        r->batchLayoutDirty = true;
        return false;
    }
}

void drawRetainedBatches(LiteGlRenderer* r, bool bindMaterials)
{
    const auto& batches = bindMaterials ? r->opaqueBatches : r->ambientOcclusionBatches;
    for (const auto& batch : batches)
    {
        drawMeshBatch(r, batch.meshIndex, batch.count, bindMaterials, batch.firstSlot);
    }
}

/* Draw the meshes `include` accepts, in index order, as instanced runs of consecutive
 * mesh slots that share geometry, sidedness and (with bindMaterials) material. GL draws
 * instances in order, so the image matches drawing each mesh on its own; only the
 * number of draw calls changes. */
template <typename Include>
void drawMeshBatches(LiteGlRenderer* r, int meshCount, bool bindMaterials, Include include)
{
    const int capacity = gpuMeshBatchCapacity(r->gpu);
    int first = -1;
    int count = 0;
    for (int index = 0; index < meshCount; ++index)
    {
        if (!include(index) || !hasMeshBuffers(r, index))
        {
            /* A skipped slot would shift every later instance onto the wrong mesh. */
            if (count > 0)
            {
                drawMeshBatch(r, first, count, bindMaterials);
                count = 0;
            }
            continue;
        }
        if (count > 0 && count < capacity && meshesShareBatch(r, first, index, bindMaterials))
        {
            ++count;
            continue;
        }
        if (count > 0)
        {
            drawMeshBatch(r, first, count, bindMaterials);
        }
        first = index;
        count = 1;
    }
    if (count > 0)
    {
        drawMeshBatch(r, first, count, bindMaterials);
    }
}

} // namespace

/* Shared render core: draws the scene into r->targets.resolveFbo (the resolveColor TEXTURE) at
 * w×h, multisampled when the context supports it. GL must already be current and the FBOs ensured. Does NOT read
 * back or unbind to a default framebuffer. liteGlRenderFrame (headless host readback) and
 * liteGlRenderToTexture (GUI, returns the texture) both call this. */
static LiteGlResult renderSceneToResolve(LiteGlRenderer* r, ovstage_ordinal_t ordinal, int w, int h)
{
    double tXform0 = g_kProfilingEnabled ? nowMs() : 0.0;
    /* Rebuild from the sealed ovstage snapshot whenever its ordinal changes.
     * This correctness baseline covers topology, geometry, primitive params,
     * materials, visibility/purpose, lights, bounds, and transforms. A future
     * fast path may use explicit per-column value/layout generations, but a
     * worldMatrix-only refresh silently leaves most Property edits stale. */
    if (!r->topoBuilt || (!r->pullPaused && ordinal != r->lastOrdinal))
    {
        r->meshDataDirty = true;
        r->shadowDataDirty = true;
        r->batchLayoutDirty = true;
        double tBuild0 = g_kProfilingEnabled ? nowMs() : 0.0;
        {
            std::lock_guard<std::mutex> lock(g_sceneBuildMutex);
            if (!liteGlSceneBuild(r->stage, ordinal, &r->scene))
            {
                return fail(std::string("liteGlSceneBuild: ") + liteGlSceneLastError());
            }
            if (!snapshotSceneAuxiliaries(r))
            {
                return fail(g_err);
            }
        }
        double tGlbuf0 = g_kProfilingEnabled ? nowMs() : 0.0;
        /* A topology rebuild replaces all material/mesh UBO state as well as
         * vertex/index buffers.  Reset it before upload so a failed attempt is
         * retryable and a later scene does not leak the prior resources. */
        gpuDestroyMaterials(r->gpu);
        r->meshUboCap = 0;
        /* The rebuilt scene needs its own shadow atlas even at an ordinal an earlier scene state used. */
        r->lastShadowOrdinal = static_cast<ovstage_ordinal_t>(-1);
        if (!rebuildGlBuffers(r))
        {
            return fail(g_err);
        }
        double tMatup0 = g_kProfilingEnabled ? nowMs() : 0.0;
        const int nmat = static_cast<int>(r->sceneMaterials.size());
        const int ntex = static_cast<int>(r->sceneTextures.size());
        if (nmat > 0 && !gpuUploadMaterials(
                            r->gpu, r->sceneMaterials.data(), nmat, ntex > 0 ? r->sceneTextures.data() : nullptr, ntex))
        {
            return fail("gpu_upload_materials failed");
        }
        if (!glErrorsOk("scene resource upload"))
        {
            return fail(g_err);
        }
        r->materialsDirty = false; /* the rebuild re-uploaded everything */
        if (g_kProfilingEnabled)
        {
            std::fprintf(stderr, "LITEGLPROF rebuild build=%.3f glbuf=%.3f matup=%.3f\n", tGlbuf0 - tBuild0,
                         tMatup0 - tGlbuf0, nowMs() - tMatup0);
        }

        r->expandedInstances = liteGlSceneRequiresPointInstancerRebuild(&r->scene) != 0;
        r->topoBuilt = true;
        ++r->structureGen;
        r->firstRender = false;
    }
    /* Targeted material refresh (cheap path): liteGlRefreshMaterials already
     * re-resolved the CPU-side snapshot; replace only the GPU material state
     * here, on the render thread, against unchanged geometry. Failure falls
     * back to the full-rebuild baseline on the next frame by re-marking the
     * ordinal stale. */
    if (r->materialsDirty)
    {
        const int nmat = static_cast<int>(r->sceneMaterials.size());
        const int ntex = static_cast<int>(r->sceneTextures.size());
        if (nmat > 0 && !gpuReplaceMaterials(
                            r->gpu, r->sceneMaterials.data(), nmat, ntex > 0 ? r->sceneTextures.data() : nullptr, ntex))
        {
            r->lastOrdinal = static_cast<ovstage_ordinal_t>(-1);
            return fail("gpu_replace_materials failed");
        }
        if (!glErrorsOk("material refresh upload"))
        {
            r->lastOrdinal = static_cast<ovstage_ordinal_t>(-1);
            return fail(g_err);
        }
        r->materialsDirty = false;
    }
    /* The no-IBL haze fades geometry toward the backdrop over a distance measured in
     * scene radii, so it needs the scene's size.  Without this it uses absolute world
     * units tuned for a sim-sized scene, and an asset authored in centimetres (hundreds
     * of units across) renders as a flat wash into the gray backdrop.
     *
     * EVERY frame, not just a rebuild. It lived inside the rebuild block above
     * until 2026-07-25, which made the cheap path haze with whatever radius the
     * last FULL rebuild computed — while liteGlSceneRefreshXforms recomputes
     * r->scene.bounds_* on exactly those frames, so the two disagreed. The
     * shader divides by it (`hazeDist = length(fragWorldPos - u_eyePos) /
     * sceneRadius`), so a stale radius perturbs precisely the pixels inside the
     * fade window and nothing else: that is the 566 px / max_abs=1 band at
     * y[73..106] across the full width of smoke_fastpath_delete_color's o6
     * frame, whose scene grows 16x2.0x16 -> 16x2.8x16 (radius 11.3578 ->
     * 11.3999, 0.37%) when the cube lifts. Only reachable with u_hasIBL == 0 —
     * a scene with a dome never runs this branch, which is why the two dome-free
     * fast-path fixtures were the ones that saw it. Recomputing per frame costs
     * one sqrt against a float store. */
    {
        const float* lo = r->scene.boundsMin;
        const float* hi = r->scene.boundsMax;
        const float ex = hi[0] - lo[0], ey = hi[1] - lo[1], ez = hi[2] - lo[2];
        const float rad = 0.5f * std::sqrt(ex * ex + ey * ey + ez * ez);
        gpuSetSceneRadius(r->gpu, std::isfinite(rad) ? rad : 0.0f);
    }
    /* After the rebuild, never before it: the scene owns the DomeLight, and
     * the light-upload block below has to know whether an environment took
     * over (it drops the synthetic headlight when one did). */
    applyEnvironment(r);
    r->lastOrdinal = ordinal;
    const int n = r->scene.nmeshes;
    r->meshCount = static_cast<size_t>(n);
    r->drawCount = 0;
    double tUbo0 = g_kProfilingEnabled ? nowMs() : 0.0;

    M4 view = lookAt(r->cam.eye, r->cam.target, r->cam.up);
    computeClipPlanes(r->cam.eye, r->scene.boundsMin, r->scene.boundsMax, &r->curZnear, &r->curZfar);
    M4 proj = perspective(
        static_cast<float>(r->cam.fovYRad), static_cast<float>(w) / static_cast<float>(h), r->curZnear, r->curZfar);
    if (g_kProfilingEnabled)
    {
        std::fprintf(stderr,
                     "[lite.gl] camera eye=(%.3f, %.3f, %.3f) target=(%.3f, %.3f, %.3f) "
                     "bounds=[(%.3f, %.3f, %.3f), (%.3f, %.3f, %.3f)] "
                     "clip=(%.4f, %.4f) meshes=%d\n",
                     r->cam.eye[0], r->cam.eye[1], r->cam.eye[2], r->cam.target[0], r->cam.target[1], r->cam.target[2],
                     r->scene.boundsMin[0], r->scene.boundsMin[1], r->scene.boundsMin[2], r->scene.boundsMax[0],
                     r->scene.boundsMax[1], r->scene.boundsMax[2], r->curZnear, r->curZfar, n);
    }
    M4 vp = mul(proj, view);
    const bool viewChanged = !r->meshViewValid || std::memcmp(&vp, &r->meshViewProjection, sizeof(vp)) != 0;
    if (!updateViewVisibility(r, vp))
    {
        return fail("allocating view visibility failed");
    }
    const GpuMaterialParams* sceneMats = r->sceneMaterials.empty() ? nullptr : r->sceneMaterials.data();
    const int sceneNmat = static_cast<int>(r->sceneMaterials.size());
    auto materialForMesh = [&](const SceneMesh& mesh) -> const GpuMaterialParams*
    {
        if (!sceneMats || mesh.materialIndex < 0 || mesh.materialIndex >= sceneNmat)
        {
            return nullptr;
        }
        return &sceneMats[mesh.materialIndex];
    };
    auto isTransparent = [&](const SceneMesh& mesh)
    {
        const GpuMaterialParams* material = materialForMesh(mesh);
        if (!material)
        {
            return false;
        }
        /* A positive opacity cutoff makes opacity binary. Surviving fragments
         * belong in the depth-writing opaque pass even when a map is present. */
        const bool alphaCutout = material->opacityThreshold > 0.0f;
        return !alphaCutout && (material->opacity < 0.999f || material->texIndices[6] >= 0);
    };
    auto hasZeroScalarOpacity = [&](const SceneMesh& mesh)
    {
        const GpuMaterialParams* material = materialForMesh(mesh);
        /* A non-positive opacity/base-alpha factor multiplies every fragment
         * to zero, including textured and cutout materials. Do not broadly
         * reject blend/cutout materials: nonzero translucent and masked
         * geometry still casts. */
        return material && (material->opacity <= 0.0f || material->baseColor[3] <= 0.0f);
    };
    if (!updateDrawBatches(
            r, viewChanged, [&](int index) { return r->viewVisible[index] && !isTransparent(r->scene.meshes[index]); }))
    {
        return fail("allocating retained draw batches failed");
    }

    /* Per-frame lights: authored USD lights + (no-IBL) a MuJoCo-style HEADLIGHT -- a
     * directional fill aimed along the view so surfaces facing the camera stay
     * readable (MuJoCo's signature). The headlight casts no shadow; the sun (light 0)
     * does. When the environment OWNS the lighting, no headlight is added.
     *
     * "Owns the lighting" is r->envOwnsLighting, not merely envLoaded: a
     * host-named HDR always owns it, and an authored DomeLight owns it exactly
     * when it is the scene's ONLY light prim (applyEnvironment). Gating on
     * hasDome/envLoaded instead was a measured regression -- it dropped the
     * fill for robot-usdview/welcome.usda, which authors a dome AND a
     * DistantLight, costing it 13% of its frame luminance.
     *
     * The headlight is a SYNTHETIC stand-in that no USD prim asked for and it
     * follows the camera, so it cannot be part of a view-independent model.
     * Official ovrtx 0.4 has no counterpart ON THE ATTACH LANE -- measured on
     * this bench, robot_ground_scene with BOTH lights removed renders pure
     * black there (mean luminance 0.00, 1 unique color) while lite.gl renders
     * 28.07, which is the 79%-of-lit-brightness term the ledger records. It
     * does have one on the FILE lane (open_usd_from_string): the same
     * light-free scene renders at 35.72 through official's own default
     * environment, against lite.gl's 21.61. The headlight is therefore kept: it
     * is right for one official lane and wrong for the other, and removing it
     * would black out every lightless locomotion demo. */
    {
        GpuLight lts[GPU_MAX_SCENE_LIGHTS];
        int nl = 0;
        const int na = static_cast<int>(r->sceneLights.size());
        /* Authored lights own the capacity. Reserve a headlight slot only by
         * appending it when room remains; an IBL frame has no headlight at all,
         * and a no-IBL fallback must not evict the 32nd authored light. */
        for (int i = 0; i < na && nl < GPU_MAX_SCENE_LIGHTS; i++)
        {
            lts[nl++] = r->sceneLights[static_cast<size_t>(i)];
        }
        if (!r->envOwnsLighting && nl < GPU_MAX_SCENE_LIGHTS)
        {
            GpuLight hl;
            std::memset(&hl, 0, sizeof(hl));
            hl.kind = 1;
            hl.intensity = 3000.0f;
            hl.normalize = 1; /* ~MuJoCo headlight diffuse 0.4 */
            hl.color[0] = hl.color[1] = hl.color[2] = 1.0f;
            double vx = r->cam.target[0] - r->cam.eye[0], vy = r->cam.target[1] - r->cam.eye[1],
                   vz = r->cam.target[2] - r->cam.eye[2];
            double vn = std::sqrt(vx * vx + vy * vy + vz * vz);
            if (vn < 1e-9)
            {
                vn = 1.0;
            }
            hl.normal[0] = static_cast<float>(vx / vn);
            hl.normal[1] = static_cast<float>(vy / vn);
            hl.normal[2] = static_cast<float>(vz / vn); /* shine along view */
            lts[nl++] = hl;
        }
        /* Zero is an important state: when the environment owns the lighting
         * there is no synthetic headlight, so removing the final USD light must
         * explicitly erase the prior GPU payload. `na`, unlike `nl`, excludes
         * the synthetic headlight. */
        const bool lightsChanged =
            !r->retainedScene || nl != r->uploadedLightCount ||
            (nl > 0 && std::memcmp(lts, r->uploadedLights.data(), static_cast<size_t>(nl) * sizeof(GpuLight)) != 0);
        if (lightsChanged)
        {
            ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.rendering.lite.gl");
            ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "LiteGl.uploadLights");
            if (!gpuUploadLights(r->gpu, nl > 0 ? lts : nullptr, nl))
            {
                return fail("gpu_upload_lights failed");
            }
            std::copy_n(lts, nl, r->uploadedLights.begin());
            r->uploadedLightCount = nl;
        }
        gpuSetAuthoredLightCount(r->gpu, na);
        if (!r->envOwnsLighting && nl > 0)
        {
            gpuSetFallbackLighting(r->gpu, 0);
        }
    }

    bool meshDataUploaded = false;
    /* Upload per-mesh transforms into the MeshBlock UBO (gl's bind path) before any pass draws:
     * the shadow pass reads `model`, and the AO prepass and color pass read `mvp` and the rest. */
    if (n > 0 && (!r->retainedScene || r->meshDataDirty || viewChanged))
    {
        ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.rendering.lite.gl");
        ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "LiteGl.uploadMeshData");
        const int slots = n + (r->gatheredBatches ? static_cast<int>(r->gatheredMeshes.size()) : 0);
        if (r->meshUboCap < slots)
        {
            if (!gpuAllocMeshBuffer(r->gpu, slots))
            {
                return fail("gpu_alloc_mesh_buffer failed");
            }
            r->meshUboCap = slots;
        }
        unsigned char* base = static_cast<unsigned char*>(gpuBeginMeshWrites(r->gpu));
        if (!base)
        {
            return fail("gpu_begin_mesh_writes failed");
        }
        int stride = gpuMeshStride(r->gpu);
        size_t gatheredSlot = 0;
        for (int i = 0; i < n; i++)
        {
            const SceneMesh& m = r->scene.meshes[i];
            M4 model = modelFromWorld(m.worldXform);
            M4 mvp = mul(vp, model);
            GpuMeshData data{};
            GpuMeshData* d = &data;
            std::memcpy(d->mvp, mvp.m, sizeof(d->mvp));
            std::memcpy(d->model, model.m, sizeof(d->model));
            d->color[0] = m.hasDisplayColor ? m.displayColor[0] : 0.7f;
            d->color[1] = m.hasDisplayColor ? m.displayColor[1] : 0.7f;
            d->color[2] = m.hasDisplayColor ? m.displayColor[2] : 0.7f;
            /* MuJoCo-style ground checker: an OPT-IN fallback convenience for
             * floor-named meshes with no appearance of their own. Off unless
             * ISAACSIM_LITE_GL_FLOOR_CHECKER=1, because official ovrtx 0.4 has no such
             * behavior and this silently repainted the ground of the spot,
             * anymal, go2 and g1 locomotion scenes, which all author the same
             * `def Plane "GroundCollider"`.
             *
             * `hasDisplayColor` is the "no resolved appearance" test, not
             * merely "no displayColor": Scene.cpp:2372-2374 also sets it
             * when a bound render material resolves, so a mesh named
             * GroundSlab carrying a UsdPreviewSurface never checkers either.
             * That guard predates the switch and stays -- official renders the
             * rig's Ground cube with its authored displayColor, and the
             * checker overriding it was itself a measured parity defect.
             * Spot's GroundCollider still qualified because its only binding
             * is material:binding:physics, which is not a render material. */
            const bool checkerFloor = r->floorChecker && i < static_cast<int>(r->meshIsFloor.size()) &&
                                      r->meshIsFloor[i] && !m.hasDisplayColor;
            /* .w > 0.5 => use mesh.color (we have no vertex colors); .w = 2 also flags the checker floor. */
            d->color[3] = checkerFloor ? 2.0f : 1.0f;
            std::memcpy(base + static_cast<size_t>(i) * stride, &data, sizeof(data));
            if (r->gatheredBatches && gatheredSlot < r->gatheredMeshes.size() && r->gatheredMeshes[gatheredSlot] == i)
            {
                // The mapped buffer is write-only; copy from CPU data rather than reading its canonical slot.
                std::memcpy(base + (static_cast<size_t>(n) + gatheredSlot) * stride, &data, sizeof(data));
                ++gatheredSlot;
            }
        }
        gpuEndMeshWrites(r->gpu);
        if (!glErrorsOk("mesh-data upload"))
        {
            return fail(g_err);
        }
        r->meshDataDirty = false;
        r->meshViewProjection = vp;
        r->meshViewValid = true;
        meshDataUploaded = true;
    }

    /* ---- Shadow-caster selection ----
     *
     * Up to GPU_MAX_SHADOW_LIGHTS authored lights get an atlas tile, taken in
     * SOURCE ORDER so the assignment is deterministic across frames and across
     * runs. The pre-atlas rule was "light 0, and only if it is a DistantLight":
     * on the spot orbit scene render_orbit's WRAP authors OrbitSun AND
     * OrbitFill and only the first could ever cast, and any scene whose first
     * light happened to be a Rect got no shadow at all.
     *
     * SphereLight is skipped on purpose (one frustum cannot cover a point
     * light; it needs a cube or dual-paraboloid map) and falls through to
     * unoccluded lighting rather than to a wrong single-frustum guess. */
    const GpuLight* slights = r->sceneLights.empty() ? nullptr : r->sceneLights.data();
    const int nSlights = static_cast<int>(r->sceneLights.size());
    int shadowLightIdx[GPU_MAX_SHADOW_LIGHTS];
    int nShadowLights = 0;
    if (sceneHasDrawableBounds(r->scene))
    {
        for (int i = 0; i < nSlights && nShadowLights < GPU_MAX_SHADOW_LIGHTS; i++)
        {
            if (slights[i].kind == 1 || slights[i].kind == 0)
            {
                shadowLightIdx[nShadowLights++] = i;
            }
        }
    }
    if (nShadowLights == 0)
    {
        /* Keep the allocated atlas for reuse, but make it impossible for a
         * Sphere/no-light replacement to sample a departed light's tile. */
        gpuShadowClear(r->gpu);
        r->lastShadowOrdinal = static_cast<ovstage_ordinal_t>(-1);
    }
    else if (r->retainedScene ? r->shadowDataDirty : ordinal != r->lastShadowOrdinal)
    {
        ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.rendering.lite.gl");
        ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "LiteGl.renderShadowAtlas");
        /* Each tile uses its light's view and current scene geometry. The atlas survives camera changes and
         * redraws after a retained scene mutation, or an ordinal change when resource reuse is disabled. */
        double tShadow0 = g_kProfilingEnabled ? nowMs() : 0.0;
        if (g_kProfilingEnabled)
        {
            const float* blo = r->scene.boundsMin;
            const float* bhi = r->scene.boundsMax;
            const float ex = bhi[0] - blo[0], ey = bhi[1] - blo[1], ez = bhi[2] - blo[2];
            std::fprintf(stderr,
                         "[lite.gl] shadow fit input: scene %.2f x %.2f x %.2f m "
                         "(radius %.2f)\n",
                         ex, ey, ez, 0.5f * std::sqrt(ex * ex + ey * ey + ez * ez));
        }

        /* Caster box: the drawable meshes minus the environment-scale
         * outliers (see g_kShadowCoreRatio). Rank by AABB diagonal and take
         * everything within g_kShadowCoreRatio of the MEDIAN, which is robust to
         * a scene having several ground planes -- excluding "the largest mesh"
         * would keep the second one and fit to it. */
        float coreLo[3] = { FLT_MAX, FLT_MAX, FLT_MAX };
        float coreHi[3] = { -FLT_MAX, -FLT_MAX, -FLT_MAX };
        {
            std::vector<float> diagonals;
            std::vector<int> drawn;
            try
            {
                diagonals.reserve(static_cast<size_t>(n));
                drawn.reserve(static_cast<size_t>(n));
            }
            catch (const std::bad_alloc&)
            {
                return fail("allocating shadow caster ranking failed");
            }
            for (int i = 0; i < n; i++)
            {
                const SceneMesh& mm = r->scene.meshes[i];
                if (!mm.visible || mm.isProtoOnly || mm.nvertices <= 0 || hasZeroScalarOpacity(mm) ||
                    !finiteOrderedBounds(mm.boundsMin, mm.boundsMax))
                {
                    continue;
                }
                const float dx = mm.boundsMax[0] - mm.boundsMin[0];
                const float dy = mm.boundsMax[1] - mm.boundsMin[1];
                const float dz = mm.boundsMax[2] - mm.boundsMin[2];
                drawn.push_back(i);
                diagonals.push_back(std::sqrt(dx * dx + dy * dy + dz * dz));
            }
            float limit = FLT_MAX;
            if (!diagonals.empty())
            {
                std::vector<float> sorted = diagonals;
                std::nth_element(sorted.begin(), sorted.begin() + sorted.size() / 2, sorted.end());
                const float median = sorted[sorted.size() / 2];
                if (median > 0.0f)
                {
                    limit = median * g_kShadowCoreRatio;
                }
            }
            for (size_t k = 0; k < drawn.size(); k++)
            {
                if (diagonals[k] > limit)
                {
                    continue;
                }
                const SceneMesh& mm = r->scene.meshes[drawn[k]];
                for (int a = 0; a < 3; a++)
                {
                    coreLo[a] = std::min(coreLo[a], mm.boundsMin[a]);
                    coreHi[a] = std::max(coreHi[a], mm.boundsMax[a]);
                }
            }
        }
        /* Every mesh an outlier (a scene of nothing but ground): fall back to
         * the full bounds, i.e. exactly the pre-atlas behavior. */
        if (!finiteOrderedBounds(coreLo, coreHi))
        {
            for (int a = 0; a < 3; a++)
            {
                coreLo[a] = r->scene.boundsMin[a];
                coreHi[a] = r->scene.boundsMax[a];
            }
        }

        int filled = 0;
        for (int s = 0; s < nShadowLights; s++)
        {
            const int li = shadowLightIdx[s];
            M4 lvp{};
            float bias = 0.0f;
            if (!buildShadowLightVp(slights[li], coreLo, coreHi, r->scene.boundsMin, r->scene.boundsMax,
                                    GPU_SHADOW_TILE_SIZE, &lvp, &bias))
            {
                continue;
            }
            if (g_kProfilingEnabled)
            {
                /* The two numbers that decide whether a shadow is visible at
                 * all: the world size of one tile texel, and the bias
                 * expressed back in world units. Both come straight out of
                 * the fitted projection (row 0 scale = 2/width, row 2 scale
                 * = -2/(far-near)), so this reports the matrix actually used. */
                const float orthoW = 2.0f / std::fabs(lvp.m[0] != 0.0f ? lvp.m[0] : 1.0f);
                const float depthSpan = 2.0f / std::fabs(lvp.m[10] != 0.0f ? lvp.m[10] : 1.0f);
                std::fprintf(stderr,
                             "[lite.gl] shadow tile %d light %d kind %d: extent %.3f m, "
                             "texel %.4f m, bias %.5f (=%.4f m)\n",
                             filled, li, slights[li].kind, orthoW, orthoW / static_cast<float>(GPU_SHADOW_TILE_SIZE),
                             bias, bias * depthSpan);
            }
            if (!gpuShadowBegin(r->gpu, filled, nShadowLights, lvp.m, li, bias))
            {
                return fail("gpuShadowBegin failed");
            }
            gpuCmdBindPipeline(r->gpu, r->shadowPipe);
            /* Same sidedness rule as the color pass on purpose: a face that
             * gets drawn must also be able to occlude the light, or the
             * shadow map disagrees with the image it is shading. */
            drawMeshBatches(r, n, false,
                            [&](int i)
                            {
                                const SceneMesh& mm = r->scene.meshes[i];
                                return mm.visible && !mm.isProtoOnly && mm.nvertices > 0 && !hasZeroScalarOpacity(mm);
                            });
            gpuShadowEnd(r->gpu);
            if (!glErrorsOk("shadow pass"))
            {
                return fail(g_err);
            }
            filled++;
        }
        if (filled == 0)
        {
            gpuShadowClear(r->gpu);
        }
        if (g_kProfilingEnabled)
        {
            std::fprintf(stderr, "[lite.gl] shadow atlas: %d tile(s) %.2f ms\n", filled, nowMs() - tShadow0);
        }
        r->lastShadowOrdinal = ordinal;
        r->shadowDataDirty = false;
    }

    struct TransparentDraw
    {
        int meshIndex = 0;
        double viewDepth = 0.0;
        bool finite = false;
    };
    std::vector<TransparentDraw> transparentDraws;
    try
    {
        transparentDraws.reserve(static_cast<size_t>(n));
        for (int index = 0; index < n; ++index)
        {
            const SceneMesh& mesh = r->scene.meshes[index];
            if (!r->viewVisible[index] || !isTransparent(mesh))
            {
                continue;
            }
            const double centerX = (static_cast<double>(mesh.boundsMin[0]) + mesh.boundsMax[0]) * 0.5;
            const double centerY = (static_cast<double>(mesh.boundsMin[1]) + mesh.boundsMax[1]) * 0.5;
            const double centerZ = (static_cast<double>(mesh.boundsMin[2]) + mesh.boundsMax[2]) * 0.5;
            const double depth = static_cast<double>(view.m[8]) * centerX + static_cast<double>(view.m[9]) * centerY +
                                 static_cast<double>(view.m[10]) * centerZ + static_cast<double>(view.m[11]);
            transparentDraws.push_back(TransparentDraw{ index, depth, std::isfinite(depth) });
        }
        /* GL view space looks down -Z, so the more-negative finite depth is
         * farther and must draw first. stable_sort preserves scene order for
         * equal-depth and non-finite fallback entries, while the explicit
         * finite partition keeps NaNs out of the comparator. */
        std::stable_sort(transparentDraws.begin(), transparentDraws.end(),
                         [](const TransparentDraw& left, const TransparentDraw& right)
                         {
                             if (left.finite != right.finite)
                             {
                                 return left.finite;
                             }
                             if (!left.finite)
                             {
                                 return false;
                             }
                             return left.viewDepth < right.viewDepth;
                         });
    }
    catch (const std::bad_alloc&)
    {
        return fail("allocating transparent draw order failed");
    }

    /* ---- AO prepass: window depth + world normal, before anything is bound ----
     *
     * Placed HERE, after the MeshBlock upload above, precisely so it can reuse
     * that upload: it reads each mesh's camera `mvp` and needs no matrices of
     * its own. Opaque geometry only -- a transparent surface does not occlude
     * in this model, and letting it write depth here would carve an AO shadow
     * out of something the color pass then blends straight through. */
    double tAo0 = g_kProfilingEnabled ? nowMs() : 0.0;
    if (r->aoEnabled && r->aoPipe && n > 0)
    {
        if (!ensureAoTargets(r, w, h))
        {
            return fail(g_err);
        }
        glBindFramebuffer(GL_FRAMEBUFFER, r->targets.aoFbo);
        if (!glErrorsOk("bind AO prepass FBO") || !glFramebufferComplete(GL_FRAMEBUFFER, "AO prepass FBO before draw"))
        {
            return fail(g_err);
        }
        glViewport(0, 0, w, h);
        glDisable(GL_SCISSOR_TEST);
        glDisable(GL_BLEND);
        glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
        glDepthMask(GL_TRUE);
        glEnable(GL_DEPTH_TEST);
        glDepthFunc(GL_LESS);
        /* Clear to a +Z normal at the baseline clear depth of 1 (nothing).
         * Where no geometry is drawn the SSAO pass reads depth == 1.0 and skips
         * the pixel, so the cleared normal is never consumed; it is a defined
         * value rather than a meaningful one.
         *
         * Put the clear COLOR back immediately. gpuBeginFrame() issues the
         * color pass's glClear without setting one -- it inherits whatever
         * glStatePrepareForLiteGl established, and that black is load-bearing:
         * it is the measured official ovrtx 0.4 empty background, and leaving
         * this pass's (0.5,0.5,1.0) behind would repaint every backgroundless
         * frame light blue. Clear depth is untouched, so the 1.0 the baseline
         * already set is what this clear uses. */
        glClearColor(0.5f, 0.5f, 1.0f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        glClearColor(0.0f, 0.0f, 0.0f, 1.0f);
        gpuCmdBindPipeline(r->gpu, r->aoPipe);
        /* Same sidedness rule as the color and shadow passes: a face that
         * gets drawn must also be able to occlude. */
        if (r->retainedBatchesActive)
        {
            drawRetainedBatches(r, false);
        }
        else
        {
            drawMeshBatches(r, n, false,
                            [&](int index)
                            {
                                const SceneMesh& mesh = r->scene.meshes[index];
                                return r->viewVisible[index] && !isTransparent(mesh);
                            });
        }
        glBindVertexArray(0);
        if (!glErrorsOk("AO prepass"))
        {
            return fail(g_err);
        }

        /* SSAO at the output resolution, the same grid the AO prepass draws on. The estimate is noisy by
         * construction and gets blurred and then sampled with LINEAR. */
        const int aw = w;
        const int ah = h;
        M4 projInvAo = inverse(proj);
        if (gpuSsaoCompute(r->gpu, r->targets.aoDepth, r->targets.aoNormal, aw, ah, proj.m, projInvAo.m, view.m,
                           r->aoRadius, r->aoBias, r->aoIntensity))
        {
            gpuSetSsao(r->gpu, gpuSsaoResult(r->gpu), r->aoStrength);
        }
        else
        {
            /* Fail closed: no AO texture bound means the material pass forces
             * strength to 0 and renders exactly as it did before SSAO. */
            gpuSetSsao(r->gpu, 0, 0.0f);
        }
        if (!glErrorsOk("SSAO pass"))
        {
            return fail(g_err);
        }
        if (g_kProfilingEnabled)
        {
            std::fprintf(stderr, "[lite.gl] AO prepass %dx%d + SSAO %dx%d %.2f ms\n", w, h, aw, ah, nowMs() - tAo0);
        }
    }
    else
    {
        /* Disabled, or nothing to draw. Unbind rather than leave the previous
         * frame's AO applied to this one. */
        gpuSetSsao(r->gpu, 0, 0.0f);
    }

    double tDraw0 = g_kProfilingEnabled ? nowMs() : 0.0;
    glBindFramebuffer(GL_FRAMEBUFFER, r->targets.renderFbo); /* draw into the multisampled render target */
    if (!glErrorsOk("bind render FBO") || !glFramebufferComplete(GL_FRAMEBUFFER, "render FBO before draw"))
    {
        return fail(g_err);
    }
    if (!gpuBeginFrame(r->gpu))
    {
        return fail("gpu_begin_frame failed");
    }
    /* Environment background FIRST: gpuDrawEnvBackground disables the depth test
     * and writes only color (a full-screen pass), so it must run before the meshes
     * -- they then draw on top with depth testing on. */
    if (r->envLoaded)
    {
        M4 viewInv = inverse(view);
        M4 projInv = inverse(proj);
        gpuDrawEnvBackground(r->gpu, viewInv.m, projInv.m);
    }
    gpuCmdBindPipeline(r->gpu, r->pipe);
    gpuCmdBeginMaterialPass(r->gpu);
    float eye3[3] = { static_cast<float>(r->cam.eye[0]), static_cast<float>(r->cam.eye[1]),
                      static_cast<float>(r->cam.eye[2]) };
    gpuCmdSetEyePos(r->gpu, eye3);
    r->triCount = 0;
    /* Draw opaque geometry first to seed depth.  Transparent geometry then blends over it
     * without writing depth, so a direct MaterialX opacity value reaches the resolved frame. */
    glDisable(GL_BLEND);
    glDepthMask(GL_TRUE);
    if (r->retainedBatchesActive)
    {
        drawRetainedBatches(r, true);
    }
    else
    {
        drawMeshBatches(r, n, true,
                        [&](int index)
                        {
                            const SceneMesh& mesh = r->scene.meshes[index];
                            return r->viewVisible[index] && !isTransparent(mesh);
                        });
    }
    /* Grid + axes overlay: after opaque (their depth occludes it), before
     * transparent (which then blends OVER the grid). When disabled this
     * frame's GL command stream is bit-identical to a build without the
     * overlay — the hard no-effect contract in LiteGl.h. */
    if (r->gridOverlay)
    {
        if (!drawGridOverlay(r, view, proj, eye3))
        {
            return fail(g_err);
        }
        /* Restore the material pipeline for the transparent pass. Program
         * uniforms are per-program state (still intact), but the bind also
         * re-applies gl's per-pipeline tone/light/shadow bookkeeping. */
        gpuCmdBindPipeline(r->gpu, r->pipe);
        gpuCmdSetEyePos(r->gpu, eye3);
    }
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDepthMask(GL_FALSE);
    /* Back-to-front order is not slot order, so each transparent mesh is its own batch. */
    for (const TransparentDraw& draw : transparentDraws)
    {
        if (hasMeshBuffers(r, draw.meshIndex))
        {
            drawMeshBatch(r, draw.meshIndex, 1, true);
        }
    }
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
    gpuEndFrame(r->gpu);

    /* In profile mode, force a GPU sync here so t_draw measures GPU render time
     * and t_readback measures only the glReadPixels transfer (normally
     * glReadPixels implicitly absorbs both). */
    if (g_kProfilingEnabled)
    {
        glFinish();
    }
    double tRead0 = g_kProfilingEnabled ? nowMs() : 0.0;

    /* Resolve the samples, then blit (vertical flip) into the w×h resolve TEXTURE: the inverted dst-Y rect
     * (0,h -> w,0) flips GL's bottom-up origin for free. Leaves the result in resolveColor; the caller reads it
     * back (host) or samples it (GUI). */
    if (!glErrorsOk("scene draw before resolve blit"))
    {
        return fail(g_err);
    }
    r->renderedTexture.reset();
    const GLuint sharedTarget = r->exportEnabled ? prepareExportTexture(r) : 0;
    GLuint resolveSource = r->targets.renderFbo;
    if (r->targets.samples > 1)
    {
        /* Average the samples into the single-sample target, and keep a depth sample there for the depth output.
         * A multisample resolve cannot scale or flip, so the flip below reads the resolved copy. */
        glBindFramebuffer(GL_READ_FRAMEBUFFER, r->targets.renderFbo);
        glBindFramebuffer(GL_DRAW_FRAMEBUFFER, r->targets.flatFbo);
        glBlitFramebuffer(
            0, 0, w, h, 0, 0, w, h, GL_COLOR_BUFFER_BIT | (r->depthCapture ? GL_DEPTH_BUFFER_BIT : 0), GL_NEAREST);
        if (!glErrorsOk("multisample resolve glBlitFramebuffer"))
        {
            return fail(g_err);
        }
        resolveSource = r->targets.flatFbo;
    }
    glBindFramebuffer(GL_READ_FRAMEBUFFER, resolveSource);
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, r->targets.resolveFbo);
    glFramebufferTexture2D(GL_DRAW_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D,
                           sharedTarget ? sharedTarget : r->targets.resolveColor, 0);
    if (!glErrorsOk("bind resolve-blit FBOs") || !glFramebufferComplete(GL_READ_FRAMEBUFFER, "resolve-blit source FBO") ||
        !glFramebufferComplete(GL_DRAW_FRAMEBUFFER, "resolve-blit destination FBO"))
    {
        return fail(g_err);
    }
    glBlitFramebuffer(0, 0, w, h, 0, h, w, 0, GL_COLOR_BUFFER_BIT, GL_NEAREST);
    if (!glErrorsOk("resolve glBlitFramebuffer"))
    {
        return fail(g_err);
    }
    if (g_kProfilingEnabled)
    {
        glFinish();
        double tEnd = nowMs();
        std::fprintf(stderr,
                     "LITEGLPROF res=%dx%d samples=%d xform=%.3f ubo=%.3f gpu=%.3f blit=%.3f total=%.3f draws=%zu "
                     "meshUpload=%d gathered=%zu retainedBatches=%d retainedScene=%d spatialCulling=%d "
                     "equivalentMaterials=%d\n",
                     w, h, r->targets.samples, tUbo0 - tXform0, tDraw0 - tUbo0, tRead0 - tDraw0, tEnd - tRead0,
                     tEnd - tXform0, r->drawCount, meshDataUploaded ? 1 : 0,
                     r->gatheredBatches ? r->gatheredMeshes.size() : 0, r->retainedBatchesActive ? 1 : 0,
                     r->retainedScene ? 1 : 0, r->spatialCulling ? 1 : 0, gpuRetainsEquivalentMaterials(r->gpu));
    }
    return ok();
}

extern "C" LiteGlResult liteGlRenderFrame(LiteGlRenderer* r, ovstage_ordinal_t ordinal, void* outRgba8Host, int w, int h)
{
    if (!r)
    {
        return fail("null renderer");
    }
    /* Hand any suspended host GLX context back on EVERY exit from here. */
    ForeignGlGuard foreignGlGuard;
    /* Whatever happens below, a previously captured depth plane no longer
     * describes the newest frame; only a successful capture re-arms it. */
    r->haveDepth = false;
    if (!r->stage)
    {
        return fail("no stage attached");
    }
    if (!r->camValid)
    {
        return fail("no camera set");
    }
    if (!validateRenderDimensions(w, h))
    {
        return fail(g_err);
    }
    if (!ensureGl(r, w, h, false))
    {
        return fail(g_err);
    }
    if (!liteGlEglHeadlessMakeCurrent(r->egl))
    {
        return fail("egl_headless_make_current failed");
    }
    if (!glErrorsOk("headless render entry"))
    {
        return fail(g_err);
    }
    glStatePrepareForLiteGl();
    if (!glErrorsOk("headless render state baseline"))
    {
        return fail(g_err);
    }
    if (!ensureFbos(r, w, h))
    {
        return fail(g_err);
    }
    LiteGlResult rc = renderSceneToResolve(r, ordinal, w, h);
    if (rc.status != 0)
    {
        return rc;
    }
    if (outRgba8Host)
    {
        /* Read the resolve texture back into the caller's host RGBA8 buffer. */
        glBindFramebuffer(GL_READ_FRAMEBUFFER, r->targets.resolveFbo);
        if (r->asyncReadback < 0)
        {
            const char* e = getenv("ISAACSIM_LITE_GL_ASYNC_READBACK");
            r->asyncReadback = (e && e[0] == '1') ? 1 : 0;
        }
        if (r->asyncReadback && r->targets.packPbo)
        {
            // Complete this exact frame before publication. Returning the previous PBO
            // under the current ordinal mislabels color and disagrees with its depth AOV.
            const size_t bytes = size_t(w) * h * 4;
            glBindBuffer(GL_PIXEL_PACK_BUFFER, r->targets.packPbo);
            glReadPixels(0, 0, w, h, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
            void* pixels = glMapBufferRange(GL_PIXEL_PACK_BUFFER, 0, GLsizeiptr(bytes), GL_MAP_READ_BIT);
            if (pixels)
            {
                std::memcpy(outRgba8Host, pixels, bytes);
                if (!glUnmapBuffer(GL_PIXEL_PACK_BUFFER))
                {
                    glBindBuffer(GL_PIXEL_PACK_BUFFER, 0);
                    return fail("Pixel readback storage became invalid");
                }
            }
            glBindBuffer(GL_PIXEL_PACK_BUFFER, 0);
            if (!pixels)
            {
                return fail("Pixel readback mapping failed");
            }
        }
        else
        {
            /* Headless contract: this ordinal's pixels are in outRgba8Host when we return. */
            glReadPixels(0, 0, w, h, GL_RGBA, GL_UNSIGNED_BYTE, outRgba8Host);
        }
        if (!glErrorsOk("headless glReadPixels"))
        {
            return fail(g_err);
        }
    }
    if (r->depthCapture)
    {
        /* Depth AOV: pack THIS frame's depth buffer (24-bit lossless) into an
         * RGBA8 target, read it back, and linearize to image-plane distance
         * in stage units (+inf where the frame drew nothing). Color and depth both describe this activation, including
         * PBO readback. */
        r->depthPackStaging.resize(static_cast<size_t>(w) * h * 4);
        if (!gpuDepthPackRead(r->gpu, r->targets.renderDepth, w, h, r->depthPackStaging.data()))
        {
            return fail("depth capture: gpu_depth_pack_read failed");
        }
        r->depthHost.resize(static_cast<size_t>(w) * h);
        const double zn = r->curZnear, zf = r->curZfar; /* the planes THIS frame drew with */
        const unsigned char* packed = r->depthPackStaging.data();
        float* depth = r->depthHost.data();
        namespace parallel = isaacsim::rendering::lite::gl::details;
        parallel::parallelFor(
            size_t{ 0 }, static_cast<size_t>(w) * h, static_cast<size_t>(parallel::g_kParallelElementGrain),
            [&](size_t i)
            {
                const unsigned char* px = packed + i * 4;
                const uint32_t s = (static_cast<uint32_t>(px[0]) << 16) | (static_cast<uint32_t>(px[1]) << 8) | px[2];
                if (s >= 16777215u)
                {
                    depth[i] = std::numeric_limits<float>::infinity();
                }
                else
                {
                    const double zw = s / 16777215.0; /* window depth in [0,1) */
                    depth[i] = static_cast<float>(zn * zf / (zf - zw * (zf - zn)));
                }
            });
        r->depthW = w;
        r->depthH = h;
        r->haveDepth = true;
    }
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    return ok();
}

/* GUI / zero-readback path: render in the CALLER's already-current GL context (e.g. a Qt
 * QOpenGLWidget paintGL) and return the resolve color texture for the caller to draw with a
 * fullscreen quad -- no glReadPixels, no host buffer, no EGL context switch. The GL state the
 * render touches is saved + restored so it cannot corrupt the caller's compositor. */
extern "C" LiteGlResult liteGlRenderToTexture(
    LiteGlRenderer* r, ovstage_ordinal_t ordinal, int w, int h, unsigned* outGlTexture, int* outW, int* outH)
{
    if (!r)
    {
        return fail("null renderer");
    }
    /* Adopted paths never capture depth; drop any older plane so it cannot
     * be paired with the newer frame this call produces. */
    r->haveDepth = false;
    if (!r->stage)
    {
        return fail("no stage attached");
    }
    if (!r->camValid)
    {
        return fail("no camera set");
    }
    if (!outGlTexture)
    {
        return fail("bad output");
    }
    if (!validateRenderDimensions(w, h))
    {
        return fail(g_err);
    }
    if (!validateAdoptedContext(r, "liteGlRenderToTexture"))
    {
        return fail(g_err);
    }
    if (!ensureGlFunctionsLoaded())
    {
        return fail(g_err);
    }
    /* Error flags are not restorable GL state.  Drain caller-owned errors at
     * the boundary so capture validation only diagnoses commands lite.gl issued. */
    glDiscardErrors();
    GlStateSave gs{};
    glStateSave(&gs);
    LiteGlResult rc;
    if (!glErrorsOk("liteGlRenderToTexture state capture"))
    {
        rc = fail(g_err);
    }
    else
    {
        glStatePrepareForLiteGl(&gs);
        bool setup = glErrorsOk("liteGlRenderToTexture state baseline") && ensureGl(r, w, h, true) && ensureFbos(r, w, h);
        rc = setup ? renderSceneToResolve(r, ordinal, w, h) : fail(g_err);
    }
    rc = glStateFinishAdopted(&gs, rc, "liteGlRenderToTexture state restore");
    if (rc.status != 0)
    {
        return rc;
    }
    *outGlTexture = r->targets.resolveColor;
    if (outW)
    {
        *outW = w;
    }
    if (outH)
    {
        *outH = h;
    }
    return ok();
}

/* GUI present: render against `ordinal` in the caller's current GL context, aspect-fit the
 * result into `dstFbo`, and optionally compose an overlay. dstFbo must be single-sample.
 * NO host readback, NO context switch. */
extern "C" LiteGlResult liteGlRenderToFbo(LiteGlRenderer* r,
                                          ovstage_ordinal_t ordinal,
                                          unsigned dstFbo,
                                          int w,
                                          int h,
                                          int sourceX0,
                                          int sourceY0,
                                          int sourceX1,
                                          int sourceY1,
                                          int destinationW,
                                          int destinationH,
                                          const char* overlayText)
{
    if (!r)
    {
        return fail("null renderer");
    }
    /* Adopted paths never capture depth (see liteGlRenderToTexture). */
    r->haveDepth = false;
    if (!r->stage)
    {
        return fail("no stage attached");
    }
    if (!r->camValid)
    {
        return fail("no camera set");
    }
    if (sourceX0 < 0 || sourceY0 < 0 || sourceX1 <= sourceX0 || sourceY1 <= sourceY0 || sourceX1 > w || sourceY1 > h ||
        destinationW <= 0 || destinationH <= 0)
    {
        return fail("invalid source or destination dimensions");
    }
    if (!validateRenderDimensions(w, h))
    {
        return fail(g_err);
    }
    if (!validateAdoptedContext(r, "liteGlRenderToFbo"))
    {
        return fail(g_err);
    }
    if (!ensureGlFunctionsLoaded())
    {
        return fail(g_err);
    }
    /* Error flags are not restorable GL state.  Drain caller-owned errors at
     * the boundary so capture validation only diagnoses commands lite.gl issued. */
    glDiscardErrors();
    GlStateSave gs{};
    glStateSave(&gs);
    LiteGlResult rc;
    if (!glErrorsOk("liteGlRenderToFbo state capture"))
    {
        rc = fail(g_err);
    }
    else
    {
        glStatePrepareForLiteGl(&gs);
        bool setup = glErrorsOk("liteGlRenderToFbo state baseline") && ensureGl(r, w, h, true) && ensureFbos(r, w, h);
        rc = setup ? renderSceneToResolve(r, ordinal, w, h) : fail(g_err);
    }
    if (rc.status == 0)
    {
        /* Present: blit the resolve (top-down, as the host path wants it) into the caller's
         * FBO with the destination Y inverted so it lands GL bottom-up and displays upright. */
        if (dstFbo != 0 && !glIsFramebuffer(dstFbo))
        {
            rc = fail("present destination is not a framebuffer object");
        }
        else
        {
            glBindFramebuffer(GL_READ_FRAMEBUFFER, r->targets.resolveFbo);
            glBindFramebuffer(GL_DRAW_FRAMEBUFFER, dstFbo);
            if (!glErrorsOk("bind present FBOs") || !glFramebufferComplete(GL_READ_FRAMEBUFFER, "present source FBO") ||
                !glFramebufferComplete(GL_DRAW_FRAMEBUFFER, "present destination FBO"))
            {
                rc = fail(g_err);
            }
            else
            {
                GLint dstSamples = 0;
                glGetIntegerv(GL_SAMPLES, &dstSamples);
                if (!glErrorsOk("query present destination samples"))
                {
                    rc = fail(g_err);
                }
                else if (dstSamples != 0)
                {
                    char msg[160];
                    std::snprintf(msg, sizeof(msg), "present destination must be single-sample (got %d samples)",
                                  (int)dstSamples);
                    rc = fail(msg);
                }
                else
                {
                    const int sourceW = sourceX1 - sourceX0;
                    const int sourceH = sourceY1 - sourceY0;
                    const double scale = std::min(
                        static_cast<double>(destinationW) / sourceW, static_cast<double>(destinationH) / sourceH);
                    const int presentedW =
                        std::max(1, std::min(destinationW, static_cast<int>(std::lround(sourceW * scale))));
                    const int presentedH =
                        std::max(1, std::min(destinationH, static_cast<int>(std::lround(sourceH * scale))));
                    const int destinationX = (destinationW - presentedW) / 2;
                    const int destinationY = (destinationH - presentedH) / 2;
                    glViewport(0, 0, destinationW, destinationH);
                    glClearColor(0.0f, 0.0f, 0.0f, 1.0f);
                    glClear(GL_COLOR_BUFFER_BIT);
                    glBlitFramebuffer(sourceX0, sourceY0, sourceX1, sourceY1, destinationX, destinationY + presentedH,
                                      destinationX + presentedW, destinationY, GL_COLOR_BUFFER_BIT, GL_LINEAR);
                    if (!glErrorsOk("present glBlitFramebuffer"))
                    {
                        rc = fail(g_err);
                    }
                    else if (overlayText && overlayText[0] != '\0')
                    {
                        if (!r->overlayInitialized)
                        {
                            r->overlayInitialized = gpuOverlayInit(r->gpu) != 0;
                        }
                        if (!r->overlayInitialized)
                        {
                            rc = fail("initializing present overlay failed");
                        }
                        else
                        {
                            const float textWidth = static_cast<float>(std::strlen(overlayText) * 8);
                            gpuOverlayRect(r->gpu, 10.0f, 10.0f, textWidth + 12.0f, 28.0f, 0.0f, 0.0f, 0.0f, 1.0f);
                            gpuOverlayText(r->gpu, 16.0f, 16.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, overlayText);
                            gpuOverlayFlush(r->gpu, destinationW, destinationH);
                            if (!glErrorsOk("present overlay"))
                            {
                                rc = fail(g_err);
                            }
                        }
                    }
                }
            }
        }
    }
    return glStateFinishAdopted(&gs, rc, "liteGlRenderToFbo state restore");
}

/* --- read-only scene views for sibling consumers -------------------------- */

extern "C" int32_t liteGlGetMeshCount(LiteGlRenderer* r)
{
    if (!r)
    {
        fail("liteGlGetMeshCount: null renderer");
        return -1;
    }
    if (!r->topoBuilt)
    {
        fail("liteGlGetMeshCount: topology is not built yet (render once first)");
        return -1;
    }
    return (int32_t)r->scene.nmeshes;
}

extern "C" LiteGlResult liteGlGetMeshView(LiteGlRenderer* r, int32_t index, LiteGlMeshView* out)
{
    if (!r || !out)
    {
        return fail("liteGlGetMeshView: null arg");
    }
    if (!r->topoBuilt)
    {
        return fail("liteGlGetMeshView: topology is not built yet (render once first)");
    }
    if (index < 0 || index >= r->scene.nmeshes)
    {
        return fail("liteGlGetMeshView: index out of range");
    }

    const SceneMesh& m = r->scene.meshes[index];
    out->positions = m.positions;
    out->vertexCount = (uint32_t)(m.nvertices > 0 ? m.nvertices : 0);
    out->indices = m.indices;
    out->indexCount = (uint32_t)(m.nindices > 0 ? m.nindices : 0);
    std::memcpy(out->worldXform, m.worldXform, sizeof(out->worldXform));
    out->path = m.path;
    out->visible = m.visible;
    out->isProtoOnly = m.isProtoOnly;
    return ok();
}

/* --- Depth AOV (contract in LiteGl.h) --------------------------------------- */

extern "C" LiteGlResult liteGlSetDepthCapture(LiteGlRenderer* r, int enabled)
{
    if (!r)
    {
        return fail("liteGlSetDepthCapture: null renderer");
    }
    r->depthCapture = enabled ? 1 : 0;
    /* Disabling is also an invalidation: a consumer that turned capture off
     * must not read a plane from an older frame. */
    if (!r->depthCapture)
    {
        r->haveDepth = false;
    }
    return ok();
}

extern "C" LiteGlResult liteGlGetDepthView(LiteGlRenderer* r, const float** outDepth, int* outWidth, int* outHeight)
{
    if (!r || !outDepth)
    {
        return fail("liteGlGetDepthView: null arg");
    }
    if (!r->haveDepth)
    {
        return fail(
            "liteGlGetDepthView: no captured depth plane "
            "(enable liteGlSetDepthCapture, then render a headless frame)");
    }
    *outDepth = r->depthHost.data();
    if (outWidth)
    {
        *outWidth = r->depthW;
    }
    if (outHeight)
    {
        *outHeight = r->depthH;
    }
    return ok();
}

extern "C" LiteGlResult liteGlGetStats(LiteGlRenderer* r, LiteGlStats* s)
{
    if (!r || !s)
    {
        return fail("null arg");
    }
    s->meshCount = r->meshCount;
    s->triangleCount = r->triCount;
    s->lastRenderOrdinal = r->lastOrdinal;
    s->lastStructureGen = r->structureGen;
    s->boundsValid = r->topoBuilt && sceneHasDrawableBounds(r->scene);
    s->upAxis = r->scene.upAxis;
    for (int i = 0; i < 3; ++i)
    {
        s->boundsMin[i] = r->scene.boundsMin[i];
        s->boundsMax[i] = r->scene.boundsMax[i];
        s->boundsValid = s->boundsValid && std::isfinite(s->boundsMin[i]) && std::isfinite(s->boundsMax[i]) &&
                         s->boundsMin[i] <= s->boundsMax[i];
    }
    return ok();
}

extern "C" ovx_string_t liteGlGetLastError(void)
{
    ovx_string_t out{};
    out.ptr = g_err.c_str();
    out.length = g_err.size();
    return out;
}


static GLuint prepareExportTexture(LiteGlRenderer* r)
{
#if defined(__linux__)
    if (!r || r->glAdopt != 0 || !r->targets.resolveColor || !liteGlEglHeadlessMakeCurrent(r->egl))
    {
        return 0;
    }
    const auto createImage = reinterpret_cast<PFNEGLCREATEIMAGEKHRPROC>(eglGetProcAddress("eglCreateImageKHR"));
    const auto destroyImage = reinterpret_cast<PFNEGLDESTROYIMAGEKHRPROC>(eglGetProcAddress("eglDestroyImageKHR"));
    const auto query =
        reinterpret_cast<PFNEGLEXPORTDMABUFIMAGEQUERYMESAPROC>(eglGetProcAddress("eglExportDMABUFImageQueryMESA"));
    const auto exportImage =
        reinterpret_cast<PFNEGLEXPORTDMABUFIMAGEMESAPROC>(eglGetProcAddress("eglExportDMABUFImageMESA"));
    if (!createImage || !destroyImage || !query || !exportImage)
    {
        return 0;
    }
    // Reuse only after all in-process and acknowledged remote consumers release their frame.
    for (auto iterator = r->exportSlots.begin(); iterator != r->exportSlots.end();)
    {
        if (!iterator->image->reusable || (iterator->image.use_count() == 1 &&
                                           (iterator->width != r->targets.fboW || iterator->height != r->targets.fboH)))
        {
            iterator->image->waitUntilReady();
            destroyImage(eglGetCurrentDisplay(), iterator->eglImage);
            glDeleteTextures(1, &iterator->texture);
            iterator = r->exportSlots.erase(iterator);
        }
        else
        {
            ++iterator;
        }
    }
    auto available = std::find_if(
        r->exportSlots.begin(), r->exportSlots.end(), [](const auto& slot) { return slot.image.use_count() == 1; });
    if (available == r->exportSlots.end() && r->exportSlots.size() >= 16)
    {
        return 0;
    }
    const bool fresh = available == r->exportSlots.end();
    GLuint texture = fresh ? 0 : available->texture;
    if (fresh)
    {
        glGenTextures(1, &texture);
    }
    glBindTexture(GL_TEXTURE_2D, texture);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    if (fresh)
    {
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, r->targets.fboW, r->targets.fboH, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    }
    glBindTexture(GL_TEXTURE_2D, 0);
    if (!fresh)
    {
        if (!available->image->waitUntilReady())
        {
            return 0;
        }
        r->renderedTexture = available->image;
        return texture;
    }
    const EGLDisplay display = eglGetCurrentDisplay();
    const EGLint attributes[] = { EGL_IMAGE_PRESERVED_KHR, EGL_TRUE, EGL_NONE };
    const auto image = createImage(display, eglGetCurrentContext(), EGL_GL_TEXTURE_2D_KHR,
                                   reinterpret_cast<EGLClientBuffer>(static_cast<uintptr_t>(texture)), attributes);
    auto result = std::make_shared<isaacsim::rendering::presentation::DmaBufImage>();
    EGLint format = 0, planes = 0, stride = 0, offset = 0;
    EGLuint64KHR modifier = 0;
    bool valid = image != EGL_NO_IMAGE_KHR && query(display, image, &format, &planes, &modifier);
    // DRM_FORMAT_ABGR8888 is byte-addressed RGBA on the supported little-endian hosts.
    valid = valid && planes == 1 && format == ISAACSIM_DMA_BUF_OUTPUT_DRM_FORMAT;
    if (valid)
    {
        valid = exportImage(display, image, &result->descriptor, &stride, &offset);
    }

    // Optional export failure must not leave errors that poison the next CPU render.
    while (glGetError() != GL_NO_ERROR)
    {
        valid = false;
    }
    eglGetError();
    // Consumers import one plane at offset zero, as DmaBufOutput.h describes it; another layout is not exported.
    if (!valid || result->descriptor < 0 || stride <= 0 || offset != 0)
    {
        if (image != EGL_NO_IMAGE_KHR)
        {
            destroyImage(display, image);
        }
        glDeleteTextures(1, &texture);
        return 0;
    }
    if (fcntl(result->descriptor, F_SETFD, FD_CLOEXEC) < 0)
    {
        if (image != EGL_NO_IMAGE_KHR)
        {
            destroyImage(display, image);
        }
        glDeleteTextures(1, &texture);
        return 0;
    }
    const auto bytes = lseek(result->descriptor, 0, SEEK_END);
    if (bytes <= 0 ||
        static_cast<uint64_t>(bytes) < static_cast<uint64_t>(offset) + static_cast<uint64_t>(stride) * r->targets.fboH)
    {
        if (image != EGL_NO_IMAGE_KHR)
        {
            destroyImage(display, image);
        }
        glDeleteTextures(1, &texture);
        return 0;
    }
    result->width = r->targets.fboW;
    result->height = r->targets.fboH;
    result->stride = stride;
    result->offset = offset;
    result->modifier = modifier;
    result->size = bytes;
    r->exportSlots.push_back({ texture, image, r->targets.fboW, r->targets.fboH, result });
    r->renderedTexture = result;
    return texture;
#else
    return 0;
#endif
}

void setTextureExport(LiteGlRenderer* renderer, bool enabled)
{
    renderer->exportEnabled = enabled;
}

std::shared_ptr<const isaacsim::rendering::presentation::DmaBufImage> exportNativeTexture(LiteGlRenderer* r)
{
#if defined(__linux__)
    if (!r || !r->renderedTexture)
    {
        return {};
    }
    // EGL client waits do not require a current context. Flush here, then let the broker wait before exposing
    // descriptors to Electron. Simulation can advance while these GPU commands finish; pool reuse and shutdown
    // drain the same completion under its mutex, before destroying the EGL display.
    const auto createSync = reinterpret_cast<PFNEGLCREATESYNCKHRPROC>(eglGetProcAddress("eglCreateSyncKHR"));
    const auto waitSync = reinterpret_cast<PFNEGLCLIENTWAITSYNCKHRPROC>(eglGetProcAddress("eglClientWaitSyncKHR"));
    const auto destroySync = reinterpret_cast<PFNEGLDESTROYSYNCKHRPROC>(eglGetProcAddress("eglDestroySyncKHR"));
    const auto flush = reinterpret_cast<void (*)()>(eglGetProcAddress("glFlush"));
    const auto display = eglGetCurrentDisplay();
    if (createSync && waitSync && destroySync && flush && display != EGL_NO_DISPLAY)
    {
        const auto fence = std::make_shared<EglFence>(display, createSync, waitSync, destroySync);
        if (fence->isValid())
        {
            flush();
            r->renderedTexture->setCompletion(
                std::make_shared<isaacsim::rendering::presentation::Completion>([fence] { return fence->wait(); }));
            return r->renderedTexture;
        }
    }
    // Retain the synchronous fallback on drivers without cross-thread EGL fence support.
    const auto fenceSync = reinterpret_cast<PFNGLFENCESYNCPROC>(eglGetProcAddress("glFenceSync"));
    const auto clientWaitSync = reinterpret_cast<PFNGLCLIENTWAITSYNCPROC>(eglGetProcAddress("glClientWaitSync"));
    const auto deleteSync = reinterpret_cast<PFNGLDELETESYNCPROC>(eglGetProcAddress("glDeleteSync"));
    if (!fenceSync || !clientWaitSync || !deleteSync)
    {
        return {};
    }
    // Electron accepts no acquire fence. Complete the resolve and initial DMA-BUF
    // export before another process can import the retained image.
    const GLsync fence = fenceSync(GL_SYNC_GPU_COMMANDS_COMPLETE, 0);
    const GLenum completed = fence ? clientWaitSync(fence, GL_SYNC_FLUSH_COMMANDS_BIT, 1000000000) : GL_WAIT_FAILED;
    if (fence)
    {
        deleteSync(fence);
    }
    if (completed != GL_ALREADY_SIGNALED && completed != GL_CONDITION_SATISFIED)
    {
        r->renderedTexture->reusable = false;
        r->renderedTexture.reset();
    }
    return r->renderedTexture;
#else
    return {};
#endif
}
