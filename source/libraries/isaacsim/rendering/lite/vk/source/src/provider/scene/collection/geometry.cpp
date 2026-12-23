#include "context.h"
#include "compact_mesh.h"
#include <algorithm>
#include <new>
#include <numbers>
#include <stdexcept>

namespace ovr::provider::collection {

void face_normal(const float a[3], const float b[3], const float c[3], float o[3]){
    float u[3] = { b[0]-a[0], b[1]-a[1], b[2]-a[2] };
    float v[3] = { c[0]-a[0], c[1]-a[1], c[2]-a[2] };
    o[0] = u[1]*v[2]-u[2]*v[1]; o[1] = u[2]*v[0]-u[0]*v[2]; o[2] = u[0]*v[1]-u[1]*v[0];
    float n = std::sqrt(o[0]*o[0]+o[1]*o[1]+o[2]*o[2]); if (n < 1e-12f) n = 1.0f;
    o[0]/=n; o[1]/=n; o[2]/=n;
}

void push_flat(std::vector<float>& P, std::vector<float>& N,
                      const float a[3], const float b[3], const float c[3]){
    P.insert(P.end(), a, a+3); P.insert(P.end(), b, b+3); P.insert(P.end(), c, c+3);
    float fn[3]; face_normal(a, b, c, fn);
    for (int k = 0; k < 3; k++) N.insert(N.end(), fn, fn+3);
}

void push_smooth(std::vector<float>& P, std::vector<float>& N,
                        const float a[3], const float b[3], const float c[3]){
    P.insert(P.end(), a, a+3); P.insert(P.end(), b, b+3); P.insert(P.end(), c, c+3);
    for (const float* p : { a, b, c }) {
        float n = std::sqrt(p[0]*p[0]+p[1]*p[1]+p[2]*p[2]); if (n < 1e-12f) n = 1.0f;
        N.push_back(p[0]/n); N.push_back(p[1]/n); N.push_back(p[2]/n);
    }
}

void synth_cube(float h, std::vector<float>& P, std::vector<float>& N){
    const float v[8][3] = {
        {-h,-h,-h},{ h,-h,-h},{ h, h,-h},{-h, h,-h},
        {-h,-h, h},{ h,-h, h},{ h, h, h},{-h, h, h} };
    static const int F[12][3] = {
        {0,2,1},{0,3,2},{4,5,6},{4,6,7},{0,1,5},{0,5,4},
        {3,7,6},{3,6,2},{0,4,7},{0,7,3},{1,2,6},{1,6,5} };
    for (auto& f : F) push_flat(P, N, v[f[0]], v[f[1]], v[f[2]]);
}

void sphere_subdiv(std::vector<float>& P, std::vector<float>& N,
                   const float a[3], const float b[3], const float c[3],
                   float radius, int depth){
    if (depth <= 0) { push_smooth(P, N, a, b, c); return; }
    auto mid = [&](const float* p, const float* q, float* o) {
        o[0]=(p[0]+q[0])*0.5f; o[1]=(p[1]+q[1])*0.5f; o[2]=(p[2]+q[2])*0.5f;
        float n = std::sqrt(o[0]*o[0]+o[1]*o[1]+o[2]*o[2]); if (n < 1e-12f) n = 1.0f;
        o[0]=o[0]/n*radius; o[1]=o[1]/n*radius; o[2]=o[2]/n*radius;
    };
    float ab[3], bc[3], ca[3]; mid(a,b,ab); mid(b,c,bc); mid(c,a,ca);
    sphere_subdiv(P, N, a, ab, ca, radius, depth-1);
    sphere_subdiv(P, N, ab, b, bc, radius, depth-1);
    sphere_subdiv(P, N, ca, bc, c, radius, depth-1);
    sphere_subdiv(P, N, ab, bc, ca, radius, depth-1);
}

void synth_sphere(float radius, std::vector<float>& P, std::vector<float>& N){
    const float t = (1.0f + std::sqrt(5.0f)) * 0.5f;
    float v[12][3] = {
        {-1, t, 0},{ 1, t, 0},{-1,-t, 0},{ 1,-t, 0},
        { 0,-1, t},{ 0, 1, t},{ 0,-1,-t},{ 0, 1,-t},
        { t, 0,-1},{ t, 0, 1},{-t, 0,-1},{-t, 0, 1} };
    auto norm = [&](float* a) {
        float n = std::sqrt(a[0]*a[0]+a[1]*a[1]+a[2]*a[2]); if (n < 1e-12f) n = 1.0f;
        a[0]=a[0]/n*radius; a[1]=a[1]/n*radius; a[2]=a[2]/n*radius;
    };
    for (auto& a : v) norm(a);
    static const int B[20][3] = {
        {0,11,5},{0,5,1},{0,1,7},{0,7,10},{0,10,11},{1,5,9},{5,11,4},{11,10,2},
        {10,7,6},{7,1,8},{3,9,4},{3,4,2},{3,2,6},{3,6,8},{3,8,9},{4,9,5},
        {2,4,11},{6,2,10},{8,6,7},{9,8,1} };
    /* 2 subdivision levels -> 20*4^2 = 320 tris: a noticeably rounder icosphere. */
    for (auto& f : B)
        sphere_subdiv(P, N, v[f[0]], v[f[1]], v[f[2]], radius, 2);
}

int axis_index(const std::string& axis){
    if (axis == "X") return 0;
    if (axis == "Y") return 1;
    return 2; /* USD default */
}

void axial(int ax, float u, float v, float along, float o[3]){
    const int a = ax, b = (ax + 1) % 3, c = (ax + 2) % 3;
    o[a] = along;
    o[b] = u;
    o[c] = v;
}

void synth_cylinder(float radius, float height, int ax,
                    std::vector<float>& P, std::vector<float>& N){
    const float h = height * 0.5f;
    for (int i = 0; i < kQuadricSegments; i++) {
        const float t0 = (float)(2.0 * std::numbers::pi * i / kQuadricSegments);
        const float t1 = (float)(2.0 * std::numbers::pi * (i + 1) / kQuadricSegments);
        const float c0 = std::cos(t0) * radius, s0 = std::sin(t0) * radius;
        const float c1 = std::cos(t1) * radius, s1 = std::sin(t1) * radius;
        float b0[3], b1[3], u0[3], u1[3], cb[3], ct[3];
        axial(ax, c0, s0, -h, b0);
        axial(ax, c1, s1, -h, b1);
        axial(ax, c0, s0, h, u0);
        axial(ax, c1, s1, h, u1);
        axial(ax, 0.0f, 0.0f, -h, cb);
        axial(ax, 0.0f, 0.0f, h, ct);
        push_flat(P, N, b0, b1, u1);   /* wall */
        push_flat(P, N, b0, u1, u0);
        push_flat(P, N, cb, b1, b0);   /* bottom cap */
        push_flat(P, N, ct, u0, u1);   /* top cap */
    }
}

void synth_cone(float radius, float height, int ax,
                std::vector<float>& P, std::vector<float>& N){
    const float h = height * 0.5f;
    float apex[3], cb[3];
    axial(ax, 0.0f, 0.0f, h, apex);
    axial(ax, 0.0f, 0.0f, -h, cb);
    for (int i = 0; i < kQuadricSegments; i++) {
        const float t0 = (float)(2.0 * std::numbers::pi * i / kQuadricSegments);
        const float t1 = (float)(2.0 * std::numbers::pi * (i + 1) / kQuadricSegments);
        float b0[3], b1[3];
        axial(ax, std::cos(t0) * radius, std::sin(t0) * radius, -h, b0);
        axial(ax, std::cos(t1) * radius, std::sin(t1) * radius, -h, b1);
        push_flat(P, N, b0, b1, apex);
        push_flat(P, N, cb, b1, b0);
    }
}

void synth_capsule(float radius, float height, int ax,
                   std::vector<float>& P, std::vector<float>& N){
    synth_cylinder(radius, height, ax, P, N);
    const float h = height * 0.5f;
    const int rings = 8;
    for (int cap = 0; cap < 2; cap++) {
        const float dir = cap == 0 ? 1.0f : -1.0f;   /* +axis cap, then -axis cap */
        const float base = dir * h;
        for (int r = 0; r < rings; r++) {
            const float p0 = (float)(std::numbers::pi * 0.5 * r / rings);
            const float p1 = (float)(std::numbers::pi * 0.5 * (r + 1) / rings);
            const float r0 = std::cos(p0) * radius, a0 = std::sin(p0) * radius * dir;
            const float r1 = std::cos(p1) * radius, a1 = std::sin(p1) * radius * dir;
            for (int i = 0; i < kQuadricSegments; i++) {
                const float t0 = (float)(2.0 * std::numbers::pi * i / kQuadricSegments);
                const float t1 = (float)(2.0 * std::numbers::pi * (i + 1) / kQuadricSegments);
                float v00[3], v01[3], v10[3], v11[3];
                axial(ax, std::cos(t0) * r0, std::sin(t0) * r0, base + a0, v00);
                axial(ax, std::cos(t1) * r0, std::sin(t1) * r0, base + a0, v01);
                axial(ax, std::cos(t0) * r1, std::sin(t0) * r1, base + a1, v10);
                axial(ax, std::cos(t1) * r1, std::sin(t1) * r1, base + a1, v11);
                if (cap == 0) {
                    push_flat(P, N, v00, v01, v11);
                    push_flat(P, N, v00, v11, v10);
                } else {  /* keep the winding consistent on the mirrored cap */
                    push_flat(P, N, v00, v11, v01);
                    push_flat(P, N, v00, v10, v11);
                }
            }
        }
    }
}

void synth_plane(float width, float length, int ax,
                 std::vector<float>& P, std::vector<float>& N){
    const float w = width * 0.5f, l = length * 0.5f;
    const int wc = ax == 0 ? 2 : 0;   /* component width spans */
    const int lc = ax == 1 ? 2 : 1;   /* component length spans */
    float v00[3] = { 0.0f, 0.0f, 0.0f }, v10[3] = { 0.0f, 0.0f, 0.0f };
    float v11[3] = { 0.0f, 0.0f, 0.0f }, v01[3] = { 0.0f, 0.0f, 0.0f };
    v00[wc] = -w; v00[lc] = -l;
    v10[wc] =  w; v10[lc] = -l;
    v11[wc] =  w; v11[lc] =  l;
    v01[wc] = -w; v01[lc] =  l;
    push_flat(P, N, v00, v10, v11);
    push_flat(P, N, v00, v11, v01);
}

SceneMesh make_mesh(const std::vector<float>& P, const std::vector<float>& Nrm,
                    const std::vector<float>& UV,
                    uint32_t validation_flags,
                    const float color[3], int has_color,
                    const double world16[16], const std::string& path,
                    int double_sided, int front_face_cw,
                    const std::vector<uint32_t>* source_indices,
                    const std::vector<uint8_t>* boundary_locks,
                    bool boundary_ownership_known, MeshPreparationMetrics* metrics){
    using Clock = std::chrono::steady_clock;
    const auto now = [&] { return metrics ? Clock::now() : Clock::time_point{}; };
    const auto elapsed = [&](Clock::time_point start) {
        return std::chrono::duration<double, std::milli>(Clock::now()-start).count();
    };
    SceneMesh m;
    std::memset(&m, 0, sizeof(m));
    struct Cleanup {
        SceneMesh& mesh;
        bool published = false;
        ~Cleanup() { if (!published) release_scene_mesh_payload(mesh); }
    } cleanup{m};
    if (P.size() / 3 > size_t(std::numeric_limits<int>::max()) ||
        (source_indices && source_indices->size() > size_t(std::numeric_limits<int>::max())))
        throw std::overflow_error("Mesh exceeds scene index capacity");
    int nverts = (int)(P.size() / 3);
    if (boundary_locks && boundary_locks->size() != size_t(nverts))
        throw std::invalid_argument("Material boundary mask differs from geometry");
    if ((!source_indices || source_indices->empty()) && nverts >= 256) {
        const auto start = now();
        auto compact = compactMesh(P, Nrm, UV, boundary_locks);
        if (metrics) metrics->compaction_ms += elapsed(start);
        if (!compact.indices.empty())
            return make_mesh(compact.points, compact.normals, compact.uv,
                validation_flags, color, has_color, world16, path,
                double_sided, front_face_cw, &compact.indices,
                boundary_locks ? &compact.boundaries : nullptr, boundary_ownership_known, metrics);
    }
    const auto storage_start = now();
    m.geometry_boundaries_known = boundary_ownership_known ? 1 : 0;
    if (boundary_ownership_known && boundary_locks &&
        std::any_of(boundary_locks->begin(), boundary_locks->end(),
                    [](uint8_t value) { return value != 0; })) {
        m.vertex_boundary_locks = static_cast<uint8_t*>(std::malloc(size_t(nverts)));
        if (!m.vertex_boundary_locks) throw std::bad_alloc();
        std::memcpy(m.vertex_boundary_locks, boundary_locks->data(), size_t(nverts));
    }
    const bool indexed = source_indices && !source_indices->empty();
    m.nvertices = nverts;
    m.nindices  = indexed ? int(source_indices->size()) : nverts;
    if (nverts > 0) {
        m.positions = (float*)std::malloc(P.size() * sizeof(float));
        if (!m.positions) throw std::bad_alloc();
        std::memcpy(m.positions, P.data(), P.size() * sizeof(float));
        m.indices = (uint32_t*)std::malloc(size_t(m.nindices) * sizeof(uint32_t));
        if (!m.indices) throw std::bad_alloc();
        if (indexed) std::memcpy(m.indices, source_indices->data(), size_t(m.nindices) * sizeof(uint32_t));
        else for (int i = 0; i < nverts; i++) m.indices[i] = (uint32_t)i;
    }
    if (nverts > 0 && Nrm.size() == P.size()) {
        m.normals = (float*)std::malloc(Nrm.size() * sizeof(float));
        if (!m.normals) throw std::bad_alloc();
        std::memcpy(m.normals, Nrm.data(), Nrm.size() * sizeof(float));
        // Generated normals follow the right-handed (Newell) winding. A
        // leftHanded mesh's front side is the other one: without this flip,
        // Lit shaded such a surface from behind (luxtest's floor rendered
        // black under an overhead sun), while Fast Diffuse hid it by facing
        // every normal to the eye. Authored normals are used as authored.
        if (front_face_cw && !(validation_flags & kHasAuthoredNormals))
            for (size_t i = 0; i < Nrm.size(); ++i) m.normals[i] = -m.normals[i];
    } else {
        m.normals = nullptr;
    }
    /* Per-vertex colour is UNREAD, not merely unassigned, and deleting this
     * line changes nothing: `m` is memset to zero above, so it would still be
     * null. Everything DOWNSTREAM of it is plumbed -- the 60-byte vertex
     * (ovgl.cpp MAT_VERTEX_STRIDE), GlMeshEntry/MergedGeometry's
     * colors/has_colors, and both exact-memcmp dedup keys -- but nothing
     * upstream produces a value: the displayColor read above takes the FIRST
     * THREE FLOATS of `primvars:displayColor` as one per-prim constant and
     * never looks at its interpolation. Making per-vertex colour work means
     * reading the whole array plus its interpolation and expanding it through
     * the same triangulation that expands P/N/UV, which also changes the
     * merged static path's dedup keys. Recorded here because
     * PLAN_FLEET_LIDAR.md section 10.2 calls this line "the one line between
     * plumbed and working"; it is not, and the lidar point path does not need
     * it (it carries its own vertex buffer and its own shader). */
    m.colors = nullptr;
    /* One UV per emitted vertex, or nothing: gl_core reads texcoords in lockstep with
     * positions, so a partial UV array would sample garbage. */
    if (nverts > 0 && UV.size() == (size_t)nverts * 2) {
        m.texcoords = (float*)std::malloc(UV.size() * sizeof(float));
        if (!m.texcoords) throw std::bad_alloc();
        std::memcpy(m.texcoords, UV.data(), UV.size() * sizeof(float));
    } else {
        m.texcoords = nullptr;
    }
    m.validation_flags = validation_flags;
    std::memcpy(m.world_xform, world16, sizeof(m.world_xform));
    m.display_color[0] = color[0]; m.display_color[1] = color[1]; m.display_color[2] = color[2];
    m.has_display_color = has_color;
    m.material_index = -1;
    m.prototype_idx = -1;   /* set to own index by caller */
    m.visible = 1;
    m.double_sided = double_sided;
    m.front_face_cw = front_face_cw;
    m.path = (char*)std::malloc(path.size() + 1);
    if (!m.path) throw std::bad_alloc();
    std::memcpy(m.path, path.c_str(), path.size() + 1);
    if (metrics) metrics->storage_ms += elapsed(storage_start);
    const auto bounds_start = now();
    /* Preserve both object- and world-space bounds. The transform-only path
     * reuses the former when a new worldMatrix arrives; storing the initial
     * world bounds in both fields would apply a non-identity transform twice. */
    float local_lo[3] = { 1e30f, 1e30f, 1e30f };
    float local_hi[3] = { -1e30f, -1e30f, -1e30f };
    float lo[3] = { 1e30f, 1e30f, 1e30f };
    float hi[3] = { -1e30f, -1e30f, -1e30f };
    ovr::LocalMeshBounds ovr_bounds;
    const char* ovr_bounds_setting = std::getenv("OVR_SIMD_MESH_BOUNDS");
    if ((!ovr_bounds_setting || std::strcmp(ovr_bounds_setting, "0") != 0) &&
        ovr::trySimdLocalMeshBounds(P.data(), (nverts > 0 ? static_cast<size_t>(nverts) : 0), ovr_bounds)) {
        std::memcpy(local_lo, ovr_bounds.min, sizeof(local_lo));
        std::memcpy(local_hi, ovr_bounds.max, sizeof(local_hi));
    } else {
        for (int v = 0; v < nverts; v++) {
            const float* p = &P[(size_t)v * 3];
            for (int c = 0; c < 3; ++c) {
                if (p[c] < local_lo[c]) local_lo[c] = p[c];
                if (p[c] > local_hi[c]) local_hi[c] = p[c];
            }
        }
    }
    // Match transform refresh: conservative local-box bounds must not change
    // merely because the same pose arrived through population or a value edit.
    // Scene framing, viewport haze and shadow fitting consume these bounds.
    if (nverts > 0) {
        ovr::scene::Transform world;
        std::copy_n(world16, 16, world.begin());
        const auto bounds = ovr::scene::transformedBounds(local_lo, local_hi, world);
        std::copy(bounds.min.begin(), bounds.min.end(), lo);
        std::copy(bounds.max.begin(), bounds.max.end(), hi);
    }
    std::memcpy(m.bounds_min, lo, sizeof(lo));
    std::memcpy(m.bounds_max, hi, sizeof(hi));
    std::memcpy(m.local_bounds_min, local_lo, sizeof(local_lo));
    std::memcpy(m.local_bounds_max, local_hi, sizeof(local_hi));
    if (metrics) metrics->bounds_ms += elapsed(bounds_start);

    cleanup.published = true;
    return m;
}

size_t release_scene_mesh_geometry(SceneMesh& mesh, const SceneMesh* prototype) {
    size_t bytes = 0;
    const auto release = [&](auto*& data, const auto* shared, size_t count) {
        if (data && data != shared) {
            bytes += count * sizeof(*data);
            std::free(data);
        }
        data = nullptr;
    };
    const size_t vertices = size_t(std::max(mesh.nvertices, 0));
    const size_t indices = size_t(std::max(mesh.nindices, 0));
    release(mesh.positions, prototype ? prototype->positions : nullptr, vertices*3);
    release(mesh.normals, prototype ? prototype->normals : nullptr, vertices*3);
    release(mesh.colors, prototype ? prototype->colors : nullptr, vertices*3);
    release(mesh.texcoords, prototype ? prototype->texcoords : nullptr, vertices*2);
    release(mesh.indices, prototype ? prototype->indices : nullptr, indices);
    release(mesh.vertex_boundary_locks, prototype ? prototype->vertex_boundary_locks : nullptr, vertices);
    release(mesh.ptex_tri_colors, prototype ? prototype->ptex_tri_colors : nullptr,
            size_t(std::max(mesh.ptex_tri_color_count, 0)));
    return bytes;
}

void release_scene_mesh_payload(SceneMesh& mesh, const SceneMesh* prototype){
    release_scene_mesh_geometry(mesh, prototype);
    std::free(mesh.path);
    std::memset(&mesh, 0, sizeof(mesh));
}

SceneMesh reference_mesh(const SceneMesh& prototype, int prototype_index,
                         const double world16[16], const std::string& path,
                         const float color[3], int has_color,
                         int double_sided, int front_face_cw) {
    SceneMesh mesh = prototype;
    mesh.path = static_cast<char*>(std::malloc(path.size() + 1));
    if (!mesh.path) throw std::bad_alloc();
    std::memcpy(mesh.path, path.c_str(), path.size() + 1);
    mesh.prototype_idx = prototype_index;
    std::copy_n(world16, 16, mesh.world_xform);
    std::copy_n(color, 3, mesh.display_color);
    mesh.has_display_color = has_color;
    mesh.double_sided = double_sided;
    mesh.front_face_cw = front_face_cw;
    ovr::scene::Transform world;
    std::copy_n(world16, 16, world.begin());
    const auto bounds = ovr::scene::transformedBounds(
        mesh.local_bounds_min, mesh.local_bounds_max, world);
    std::copy(bounds.min.begin(), bounds.min.end(), mesh.bounds_min);
    std::copy(bounds.max.begin(), bounds.max.end(), mesh.bounds_max);
    return mesh;
}

} // namespace ovr::provider::collection
