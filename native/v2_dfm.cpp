// v2_dfm.cpp - Phase 3 High-Speed C++ Injection-Molding DFM Audit Engine (v2_dfm_audit):
// Single ProPartTessellate + dedicated local DfmMeshCache + FlatBvh (<150ms hard budget cold & warm):
//   1. Multi-direction draft / surface-finish / undercut / 3-tier shutoff-face audit
//   2. Local wall thickness & hotspot detection via 5-ray 15deg cone (anti-oblique dot < -0.5 gate)
//      + Iterative Shrinking Sphere (medial-axis inscribed ball) + 4T solid_core cutoff
//   3. Negative-space thin mold-steel (<0.8mm) & deep narrow slot (aspect > 5) detection
//   4. Compact mesh_scalars export directly aligned with #63/#65/#66 DfmHeatmapPort bitmask.
#include "pch.h"
#include "v2_context.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <limits>
#include <map>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace creov2 {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;
constexpr double kDegToRad = kPi / 180.0;

// Canonical DFM_FLAG_* bitmask aligned 1:1 with Python DfmMeshScalars (#63/#65/#66)
constexpr int kFlagDraftFail = 1;
constexpr int kFlagThinWall = 2;
constexpr int kFlagHotspot = 4;
constexpr int kFlagThinSteel = 8;
constexpr int kFlagShutoffFail = 16;
constexpr int kFlagSolidCore = 32;

inline double dot3(const double a[3], const double b[3]) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

inline void cross3(const double a[3], const double b[3], double out[3]) {
    out[0] = a[1] * b[2] - a[2] * b[1];
    out[1] = a[2] * b[0] - a[0] * b[2];
    out[2] = a[0] * b[1] - a[1] * b[0];
}

inline bool normalize3(double v[3]) {
    double n = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    if (n < 1e-12)
        return false;
    v[0] /= n;
    v[1] /= n;
    v[2] /= n;
    return true;
}

inline void ortho_basis(const double n[3], double u[3], double v[3]) {
    double up[3] = {0.0, 0.0, 1.0};
    if (std::fabs(n[2]) > 0.9) {
        up[0] = 1.0;
        up[1] = 0.0;
        up[2] = 0.0;
    }
    cross3(up, n, u);
    normalize3(u);
    cross3(n, u, v);
    normalize3(v);
}

inline double round3(double x) {
    return std::round(x * 1000.0) / 1000.0;
}

inline double round4(double x) {
    return std::round(x * 10000.0) / 10000.0;
}

std::string to_upper_ascii_dfm(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
    return s;
}

double surface_finish_min_draft_deg(const std::string &finish) {
    std::string f = to_upper_ascii_dfm(finish);
    if (f == "POLISH" || f == "MIRROR" || f == "GLOSS")
        return 0.5;
    if (f == "SPARK_ERODE" || f == "EDM" || f == "SEMI_GLOSS")
        return 1.0;
    if (f == "TEXTURE_FINE" || f == "FINE_TEXTURE" || f == "MT11010")
        return 1.5;
    if (f == "TEXTURE_HEAVY" || f == "HEAVY_TEXTURE" || f == "COARSE_TEXTURE")
        return 2.5;
    return 1.0;
}

double get_dfm_mm_scale(DaemonSessionState &session, ProMdl mdl) {
    auto it = session.mm_scale_cache.find(mdl);
    if (it != session.mm_scale_cache.end() && it->second > 0.0)
        return it->second;
    InspectionLengthUnits lu = inspect_length_units(mdl);
    double s = 1.0;
    if (lu.length.name == L"cm")
        s = 10.0;
    else if (lu.length.name == L"m")
        s = 1000.0;
    else if (lu.length.name == L"in" || lu.length.name == L"inch")
        s = 25.4;
    else if (lu.length.name == L"ft")
        s = 304.8;
    session.mm_scale_cache[mdl] = s;
    return s;
}

// Moller-Trumbore ray-triangle intersection (returns true if hit with t in [t_min, t_max]).
bool ray_tri_hit(const double orig[3], const double dir[3], const TopoTri &tri, double t_min,
                 double t_max, double &out_t) {
    const double e1[3] = {tri.v1[0] - tri.v0[0], tri.v1[1] - tri.v0[1], tri.v1[2] - tri.v0[2]};
    const double e2[3] = {tri.v2[0] - tri.v0[0], tri.v2[1] - tri.v0[1], tri.v2[2] - tri.v0[2]};
    double h[3];
    cross3(dir, e2, h);
    double a = dot3(e1, h);
    if (std::fabs(a) < 1e-11)
        return false;
    double f = 1.0 / a;
    double s[3] = {orig[0] - tri.v0[0], orig[1] - tri.v0[1], orig[2] - tri.v0[2]};
    double u = f * dot3(s, h);
    if (u < -1e-6 || u > 1.0 + 1e-6)
        return false;
    double q[3];
    cross3(s, e1, q);
    double v = f * dot3(dir, q);
    if (v < -1e-6 || u + v > 1.0 + 1e-6)
        return false;
    double t = f * dot3(e2, q);
    if (t < t_min || t > t_max)
        return false;
    out_t = t;
    return true;
}

// Closest point on triangle ABC to query point P (Ericson).
void closest_point_on_tri(const double p[3], const double a[3], const double b[3],
                          const double c[3], double out[3]) {
    const double ab[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]};
    const double ac[3] = {c[0] - a[0], c[1] - a[1], c[2] - a[2]};
    const double ap[3] = {p[0] - a[0], p[1] - a[1], p[2] - a[2]};
    const double d1 = dot3(ab, ap);
    const double d2 = dot3(ac, ap);
    if (d1 <= 0.0 && d2 <= 0.0) {
        out[0] = a[0];
        out[1] = a[1];
        out[2] = a[2];
        return;
    }

    const double bp[3] = {p[0] - b[0], p[1] - b[1], p[2] - b[2]};
    const double d3 = dot3(ab, bp);
    const double d4 = dot3(ac, bp);
    if (d3 >= 0.0 && d4 <= d3) {
        out[0] = b[0];
        out[1] = b[1];
        out[2] = b[2];
        return;
    }

    const double vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
        double v = d1 / (d1 - d3);
        for (int k = 0; k < 3; ++k)
            out[k] = a[k] + v * ab[k];
        return;
    }

    const double cp[3] = {p[0] - c[0], p[1] - c[1], p[2] - c[2]};
    const double d5 = dot3(ab, cp);
    const double d6 = dot3(ac, cp);
    if (d6 >= 0.0 && d5 <= d6) {
        out[0] = c[0];
        out[1] = c[1];
        out[2] = c[2];
        return;
    }

    const double vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
        double w = d2 / (d2 - d6);
        for (int k = 0; k < 3; ++k)
            out[k] = a[k] + w * ac[k];
        return;
    }

    const double va = d3 * d6 - d5 * d4;
    if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
        double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        for (int k = 0; k < 3; ++k)
            out[k] = b[k] + w * (c[k] - b[k]);
        return;
    }

    const double denom = 1.0 / (va + vb + vc);
    const double v = vb * denom;
    const double w = vc * denom;
    for (int k = 0; k < 3; ++k)
        out[k] = a[k] + ab[k] * v + ac[k] * w;
}

inline bool ray_aabb_hit(const Aabb3 &b, const double orig[3], const double inv_dir[3],
                         double t_min, double t_max) {
    double t0 = t_min, t1 = t_max;
    for (int k = 0; k < 3; ++k) {
        double a = (b.lo[k] - orig[k]) * inv_dir[k];
        double c = (b.hi[k] - orig[k]) * inv_dir[k];
        if (a > c)
            std::swap(a, c);
        if (a > t0)
            t0 = a;
        if (c < t1)
            t1 = c;
        if (t1 < t0)
            return false;
    }
    return true;
}

struct DfmTriInfo {
    double centroid[3] = {0, 0, 0};
    double normal[3] = {0, 0, 1};
    double area = 0.0;
    int surface_id = -1;
};

struct DfmSurfMeta {
    int id = -1;
    double area_mm2 = 0.0;
    Aabb3 bbox;
    bool is_inner = false;
    bool is_shutoff_label = false;
    std::vector<size_t> tri_indices;
};

// Dedicated single-RPC DFM mesh + BVH cache (pure in-memory PODs only — ZERO raw Creo
// ProSurfaceTessellationData* pointers ever stored in global cache to guarantee 0 UAF risk!).
struct DfmMeshCacheEntry {
    ProMdl mdl = nullptr;
    uint64_t fast_sig = 0;
    std::string model_name;
    std::string state_hash;
    Aabb3 global_bbox;
    std::vector<TopoTri> triangles;
    std::vector<Aabb3> tri_boxes;
    std::vector<DfmTriInfo> tinfo;
    FlatBvh tri_bvh;
    std::unordered_map<int, DfmSurfMeta> surfs;
    std::unordered_map<int, std::string> feat_name_cache;
    std::unordered_map<int, int> resolved_surf_ids;
    uint64_t last_use_seq = 0;
    ProError last_tess_error = PRO_TK_NO_ERROR;
};

// Stack-scoped RAII guard holding ProPartTessellate array strictly within a single RPC call so
// ProSurfaceIdGet is invoked lazily ONLY for reported defect faces and ALWAYS freed before return!
struct ScopedTessGuard {
    ProSurfaceTessellationData *tess = nullptr;
    int nsurf = 0;
    std::unordered_map<int, int> group_to_tess_idx;

    ScopedTessGuard() = default;
    ScopedTessGuard(const ScopedTessGuard &) = delete;
    ScopedTessGuard &operator=(const ScopedTessGuard &) = delete;
    void reset() {
        if (tess) {
            ProPartTessellationFree(&tess);
            tess = nullptr;
        }
        nsurf = 0;
        group_to_tess_idx.clear();
    }
    ~ScopedTessGuard() {
        reset();
    }
};

struct DfmBuildTimings {
    long long sig_scale_ms = 0;
    long long tess_ms = 0;
    long long bvh_orient_ms = 0;
};

// Lazily resolve positive Creo ProSurface ID from local tessellation group key -(i+1) using
// the current call's stack-scoped ScopedTessGuard (0 raw pointers stored in g_dfm_cache!).
int resolve_real_surf_id(DfmMeshCacheEntry &mesh, const ScopedTessGuard *live_tess, int key_sid) {
    if (key_sid > 0)
        return key_sid;
    auto it = mesh.resolved_surf_ids.find(key_sid);
    if (it != mesh.resolved_surf_ids.end())
        return it->second;
    int real_id = key_sid;
    if (live_tess && live_tess->tess) {
        auto git = live_tess->group_to_tess_idx.find(key_sid);
        if (git != live_tess->group_to_tess_idx.end()) {
            const int ti = git->second;
            if (ti >= 0 && ti < live_tess->nsurf && live_tess->tess[ti].surface) {
                int qid = -1;
                if (ProSurfaceIdGet(live_tess->tess[ti].surface, &qid) == PRO_TK_NO_ERROR &&
                    qid > 0) {
                    real_id = qid;
                }
            }
        }
    }
    if (real_id > 0)
        mesh.resolved_surf_ids[key_sid] = real_id;
    return real_id;
}

std::vector<std::shared_ptr<DfmMeshCacheEntry>> g_dfm_cache;
uint64_t g_dfm_seq = 0;

struct RayHit {
    bool hit = false;
    double t = 1e18;
    int tri_idx = -1;
};

RayHit bvh_closest_ray_hit(const DfmMeshCacheEntry &mesh, const double orig[3], const double dir[3],
                           double t_min, double t_max, int ignore_surf_id, double min_self_t,
                           bool apply_normal_gate = false, const double *ref_normal = nullptr,
                           double max_dot_allowed = -0.5) {
    RayHit best;
    best.t = t_max;
    if (mesh.tri_bvh.nodes.empty())
        return best;

    double inv_d[3] = {
        std::fabs(dir[0]) > 1e-12 ? 1.0 / dir[0] : (dir[0] >= 0 ? 1e12 : -1e12),
        std::fabs(dir[1]) > 1e-12 ? 1.0 / dir[1] : (dir[1] >= 0 ? 1e12 : -1e12),
        std::fabs(dir[2]) > 1e-12 ? 1.0 / dir[2] : (dir[2] >= 0 ? 1e12 : -1e12),
    };

    int stack[128];
    int sp = 0;
    stack[sp++] = 0;
    while (sp > 0) {
        const auto &nd = mesh.tri_bvh.nodes[static_cast<size_t>(stack[--sp])];
        if (!ray_aabb_hit(nd.box, orig, inv_d, t_min, best.t))
            continue;
        if (nd.count > 0) {
            for (int k = 0; k < nd.count; ++k) {
                int ti = mesh.tri_bvh.item_indices[static_cast<size_t>(nd.start + k)];
                const auto &tri = mesh.triangles[static_cast<size_t>(ti)];
                double local_tmin =
                    (tri.surface_id == ignore_surf_id) ? std::max(t_min, min_self_t) : t_min;
                double t = 0.0;
                if (ray_tri_hit(orig, dir, tri, local_tmin, best.t, t)) {
                    if (apply_normal_gate && ref_normal) {
                        double dp = dot3(mesh.tinfo[static_cast<size_t>(ti)].normal, ref_normal);
                        if (dp > max_dot_allowed)
                            continue;
                    }
                    best.hit = true;
                    best.t = t;
                    best.tri_idx = ti;
                }
            }
        } else {
            if (nd.left >= 0 && sp < 126)
                stack[sp++] = nd.left;
            if (nd.right >= 0 && sp < 126)
                stack[sp++] = nd.right;
        }
    }
    return best;
}

bool bvh_any_ray_hit(const DfmMeshCacheEntry &mesh, const double orig[3], const double dir[3],
                     double t_min, double t_max, int ignore_surf_id, double min_self_t) {
    if (mesh.tri_bvh.nodes.empty())
        return false;
    double inv_d[3] = {
        std::fabs(dir[0]) > 1e-12 ? 1.0 / dir[0] : (dir[0] >= 0 ? 1e12 : -1e12),
        std::fabs(dir[1]) > 1e-12 ? 1.0 / dir[1] : (dir[1] >= 0 ? 1e12 : -1e12),
        std::fabs(dir[2]) > 1e-12 ? 1.0 / dir[2] : (dir[2] >= 0 ? 1e12 : -1e12),
    };
    int stack[128];
    int sp = 0;
    stack[sp++] = 0;
    while (sp > 0) {
        const auto &nd = mesh.tri_bvh.nodes[static_cast<size_t>(stack[--sp])];
        if (!ray_aabb_hit(nd.box, orig, inv_d, t_min, t_max))
            continue;
        if (nd.count > 0) {
            for (int k = 0; k < nd.count; ++k) {
                int ti = mesh.tri_bvh.item_indices[static_cast<size_t>(nd.start + k)];
                const auto &tri = mesh.triangles[static_cast<size_t>(ti)];
                double local_tmin =
                    (tri.surface_id == ignore_surf_id) ? std::max(t_min, min_self_t) : t_min;
                double t = 0.0;
                if (ray_tri_hit(orig, dir, tri, local_tmin, t_max, t))
                    return true;
            }
        } else {
            if (nd.left >= 0 && sp < 126)
                stack[sp++] = nd.left;
            if (nd.right >= 0 && sp < 126)
                stack[sp++] = nd.right;
        }
    }
    return false;
}

// True physical mold-pull occlusion query: a hit blocks ejection along `dir` ONLY when the ray
// enters another solid region head-on (dot(n_hit, dir) < -0.08), filtering out grazing rays along
// drafted side walls (1~3 deg) and tangent fillet transitions whose normals are parallel or aligned.
bool bvh_any_occluding_hit(const DfmMeshCacheEntry &mesh, const double orig[3], const double dir[3],
                           const double src_normal[3], double t_min, double t_max,
                           int ignore_surf_id, double min_self_t) {
    if (mesh.tri_bvh.nodes.empty())
        return false;
    double inv_d[3] = {
        std::fabs(dir[0]) > 1e-12 ? 1.0 / dir[0] : (dir[0] >= 0 ? 1e12 : -1e12),
        std::fabs(dir[1]) > 1e-12 ? 1.0 / dir[1] : (dir[1] >= 0 ? 1e12 : -1e12),
        std::fabs(dir[2]) > 1e-12 ? 1.0 / dir[2] : (dir[2] >= 0 ? 1e12 : -1e12),
    };
    int stack[128];
    int sp = 0;
    stack[sp++] = 0;
    while (sp > 0) {
        const auto &nd = mesh.tri_bvh.nodes[static_cast<size_t>(stack[--sp])];
        if (!ray_aabb_hit(nd.box, orig, inv_d, t_min, t_max))
            continue;
        if (nd.count > 0) {
            for (int k = 0; k < nd.count; ++k) {
                int ti = mesh.tri_bvh.item_indices[static_cast<size_t>(nd.start + k)];
                const auto &tri = mesh.triangles[static_cast<size_t>(ti)];
                double local_tmin =
                    (tri.surface_id == ignore_surf_id) ? std::max(t_min, min_self_t) : t_min;
                double t = 0.0;
                if (ray_tri_hit(orig, dir, tri, local_tmin, t_max, t)) {
                    const double *hn = mesh.tinfo[static_cast<size_t>(ti)].normal;
                    // Must genuinely enter obstructing solid (outward hit normal opposes ray dir)
                    if (dot3(hn, dir) >= -0.08)
                        continue;
                    // Ignore smooth adjacent fillet seam triangles immediately next to launch point
                    if (src_normal && t < 0.08 && dot3(hn, src_normal) > 0.70)
                        continue;
                    return true;
                }
            }
        } else {
            if (nd.left >= 0 && sp < 126)
                stack[sp++] = nd.left;
            if (nd.right >= 0 && sp < 126)
                stack[sp++] = nd.right;
        }
    }
    return false;
}

int bvh_count_ray_hits(const DfmMeshCacheEntry &mesh, const double orig[3], const double dir[3],
                       double t_min, double t_max) {
    if (mesh.tri_bvh.nodes.empty())
        return 0;
    double inv_d[3] = {
        std::fabs(dir[0]) > 1e-12 ? 1.0 / dir[0] : (dir[0] >= 0 ? 1e12 : -1e12),
        std::fabs(dir[1]) > 1e-12 ? 1.0 / dir[1] : (dir[1] >= 0 ? 1e12 : -1e12),
        std::fabs(dir[2]) > 1e-12 ? 1.0 / dir[2] : (dir[2] >= 0 ? 1e12 : -1e12),
    };
    double stack_ts[64];
    int n_stack = 0;
    std::vector<double> extra_ts;
    int stack[128];
    int sp = 0;
    stack[sp++] = 0;
    while (sp > 0) {
        const auto &nd = mesh.tri_bvh.nodes[static_cast<size_t>(stack[--sp])];
        if (!ray_aabb_hit(nd.box, orig, inv_d, t_min, t_max))
            continue;
        if (nd.count > 0) {
            for (int k = 0; k < nd.count; ++k) {
                int ti = mesh.tri_bvh.item_indices[static_cast<size_t>(nd.start + k)];
                double t = 0.0;
                if (ray_tri_hit(orig, dir, mesh.triangles[static_cast<size_t>(ti)], t_min, t_max,
                                t)) {
                    if (n_stack < 64)
                        stack_ts[n_stack++] = t;
                    else
                        extra_ts.push_back(t);
                }
            }
        } else {
            if (nd.left >= 0 && sp < 126)
                stack[sp++] = nd.left;
            if (nd.right >= 0 && sp < 126)
                stack[sp++] = nd.right;
        }
    }
    if (n_stack == 0)
        return 0;
    if (extra_ts.empty()) {
        std::sort(stack_ts, stack_ts + n_stack);
        int uniq = 1;
        for (int i = 1; i < n_stack; ++i)
            if (stack_ts[i] - stack_ts[i - 1] > 1e-4)
                uniq++;
        return uniq;
    }
    extra_ts.insert(extra_ts.end(), stack_ts, stack_ts + n_stack);
    std::sort(extra_ts.begin(), extra_ts.end());
    int uniq = 1;
    for (size_t i = 1; i < extra_ts.size(); ++i)
        if (extra_ts[i] - extra_ts[i - 1] > 1e-4)
            uniq++;
    return uniq;
}

bool bvh_nearest_other_point(const DfmMeshCacheEntry &mesh, const double c[3], double max_r,
                             const double p_seed[3], int seed_surf_id, double out_q[3],
                             double &out_dist, const double p_normal[3] = nullptr,
                             double max_dot_allowed = -0.65) {
    if (mesh.tri_bvh.nodes.empty())
        return false;
    double best_d2 = max_r * max_r;
    bool found = false;

    int stack[128];
    int sp = 0;
    stack[sp++] = 0;
    while (sp > 0) {
        const auto &nd = mesh.tri_bvh.nodes[static_cast<size_t>(stack[--sp])];
        if (nd.box.dist_sq_to_point(c[0], c[1], c[2]) >= best_d2)
            continue;
        if (nd.count > 0) {
            for (int k = 0; k < nd.count; ++k) {
                int ti = mesh.tri_bvh.item_indices[static_cast<size_t>(nd.start + k)];
                if (mesh.tri_boxes[static_cast<size_t>(ti)].dist_sq_to_point(c[0], c[1], c[2]) >=
                    best_d2)
                    continue;
                // Require genuinely opposing wall normal so 90-deg adjacent walls, fillets,
                // and sharp acute chamfer corners never collapse the shrinking sphere!
                if (p_normal &&
                    dot3(mesh.tinfo[static_cast<size_t>(ti)].normal, p_normal) > max_dot_allowed)
                    continue;
                const auto &tri = mesh.triangles[static_cast<size_t>(ti)];
                double q[3];
                closest_point_on_tri(c, tri.v0, tri.v1, tri.v2, q);
                double dx = q[0] - c[0], dy = q[1] - c[1], dz = q[2] - c[2];
                double d2 = dx * dx + dy * dy + dz * dz;
                if (d2 >= best_d2)
                    continue;
                double sx = q[0] - p_seed[0], sy = q[1] - p_seed[1], sz = q[2] - p_seed[2];
                double sd2 = sx * sx + sy * sy + sz * sz;
                double min_seed_d2 = (tri.surface_id == seed_surf_id) ? 0.0025 : 0.0004;
                if (sd2 < min_seed_d2)
                    continue;
                best_d2 = d2;
                out_q[0] = q[0];
                out_q[1] = q[1];
                out_q[2] = q[2];
                found = true;
            }
        } else {
            int l = nd.left, r = nd.right;
            double dl = (l >= 0) ? mesh.tri_bvh.nodes[static_cast<size_t>(l)].box.dist_sq_to_point(
                                       c[0], c[1], c[2])
                                 : 1e30;
            double dr = (r >= 0) ? mesh.tri_bvh.nodes[static_cast<size_t>(r)].box.dist_sq_to_point(
                                       c[0], c[1], c[2])
                                 : 1e30;
            if (dl < dr) {
                if (r >= 0 && dr < best_d2 && sp < 126)
                    stack[sp++] = r;
                if (l >= 0 && dl < best_d2 && sp < 126)
                    stack[sp++] = l;
            } else {
                if (l >= 0 && dl < best_d2 && sp < 126)
                    stack[sp++] = l;
                if (r >= 0 && dr < best_d2 && sp < 126)
                    stack[sp++] = r;
            }
        }
    }
    if (found)
        out_dist = std::sqrt(best_d2);
    return found;
}

// Fast single-RPC DFM mesh builder (1x ProPartTessellate + lightweight shutoff_* feature scan).
// When `out_live_tess` is provided, ownership of `tess` stays strictly on the caller's stack for
// lazy defect-only ProSurfaceIdGet resolution and is ALWAYS freed before the RPC returns.
std::shared_ptr<DfmMeshCacheEntry> get_or_build_dfm_mesh(DaemonSessionState &session, ProMdl mdl,
                                                         bool &out_cache_hit,
                                                         ScopedTessGuard *out_live_tess = nullptr,
                                                         DfmBuildTimings *out_timings = nullptr) {
    const auto tb0 = std::chrono::steady_clock::now();
    const uint64_t sig = compute_fast_model_sig(mdl);
    for (auto &e : g_dfm_cache) {
        if (e && e->mdl == mdl && e->fast_sig == sig && sig != 0) {
            e->last_use_seq = ++g_dfm_seq;
            out_cache_hit = true;
            if (out_timings) {
                out_timings->sig_scale_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                                std::chrono::steady_clock::now() - tb0)
                                                .count();
            }
            return e;
        }
    }
    out_cache_hit = false;

    auto entry = std::make_shared<DfmMeshCacheEntry>();
    entry->mdl = mdl;
    entry->fast_sig = sig;
    entry->last_use_seq = ++g_dfm_seq;

    ProMdlName mn = {};
    if (ProMdlMdlnameGet(mdl, mn) == PRO_TK_NO_ERROR)
        entry->model_name = utf8(mn);

    // Derive compact state_hash from fast_sig (zero MassProperty RPC!)
    char hbuf[32];
    std::snprintf(hbuf, sizeof(hbuf), "%016llx", static_cast<unsigned long long>(sig));
    entry->state_hash = hbuf;
    // Reuse existing cached summary state_hash & tessellation from topo_cache when fast_sig matches (0 RPCs!)
    std::shared_ptr<ModelTopologyEntry> reusable_topo;
    for (const auto &tc : session.topo_cache) {
        if (tc && tc->mdl == mdl && tc->fast_sig == sig) {
            if (!tc->state_hash.empty())
                entry->state_hash = tc->state_hash;
            if (tc->has_tessellation && !tc->triangles.empty())
                reusable_topo = tc;
            break;
        }
    }

    const double s = get_dfm_mm_scale(session, mdl);
    const auto tb1 = std::chrono::steady_clock::now();
    if (out_timings) {
        out_timings->sig_scale_ms =
            std::chrono::duration_cast<std::chrono::milliseconds>(tb1 - tb0).count();
    }

    // 1. Reuse topo_cache triangles OR single ProPartTessellate RPC (chord 0.03mm, angle 0.5 for zero false-positives on R0.4 fillets)
    if (reusable_topo) {
        entry->triangles = reusable_topo->triangles;
        entry->tri_boxes = reusable_topo->tri_boxes;
        entry->global_bbox = reusable_topo->global_bbox;
        entry->tinfo.resize(entry->triangles.size());
        entry->surfs.reserve(reusable_topo->surfaces.size() * 2 + 1);
        for (size_t idx = 0; idx < entry->triangles.size(); ++idx) {
            const auto &tri = entry->triangles[idx];
            const int sid = tri.surface_id;
            auto &sm = entry->surfs[sid];
            sm.id = sid;
            sm.bbox.expand(entry->tri_boxes[idx]);
            DfmTriInfo &ti = entry->tinfo[idx];
            ti.surface_id = sid;
            for (int k = 0; k < 3; ++k)
                ti.centroid[k] = (tri.v0[k] + tri.v1[k] + tri.v2[k]) / 3.0;
            double e1[3] = {tri.v1[0] - tri.v0[0], tri.v1[1] - tri.v0[1], tri.v1[2] - tri.v0[2]};
            double e2[3] = {tri.v2[0] - tri.v0[0], tri.v2[1] - tri.v0[1], tri.v2[2] - tri.v0[2]};
            double cr[3];
            cross3(e1, e2, cr);
            double clen = std::sqrt(dot3(cr, cr));
            ti.area = 0.5 * clen;
            if (clen > 1e-12) {
                ti.normal[0] = cr[0] / clen;
                ti.normal[1] = cr[1] / clen;
                ti.normal[2] = cr[2] / clen;
            }
            sm.tri_indices.push_back(idx);
            sm.area_mm2 += ti.area;
        }
        // Populate feat_name_cache from topo_cache surfaces if already available (zero extra RPCs!)
        for (const auto &sf : reusable_topo->surfaces) {
            if (!sf.feature_name.empty()) {
                entry->feat_name_cache[sf.id] = sf.feature_name;
                if (to_upper_ascii_dfm(sf.feature_name).find("SHUTOFF") != std::string::npos) {
                    auto it = entry->surfs.find(sf.id);
                    if (it != entry->surfs.end())
                        it->second.is_shutoff_label = true;
                }
            }
        }
    } else {
        // Accept PRO_TK_INCOMPLETE_TESS and gracefully relax chord/angle across 3 tiers so
        // complex multi-window drafted thin shells never fail tessellation at ultra-fine 0.03mm.
        static const double kTessTiers[3][2] = {
            {0.03, 0.5},
            {0.06, 0.5},
            {0.12, 0.3},
        };
        ProSurfaceTessellationData *tess = nullptr;
        ProError last_terr = PRO_TK_NO_ERROR;
        int nsurf = 0;
        for (int tier = 0; tier < 3; ++tier) {
            ProSurfaceTessellationData *cand = nullptr;
            ProError terr = ProPartTessellate(static_cast<ProPart>(mdl), kTessTiers[tier][0] / s,
                                              kTessTiers[tier][1], PRO_B_FALSE, &cand);
            last_terr = terr;
            if ((terr == PRO_TK_NO_ERROR || terr == PRO_TK_INCOMPLETE_TESS) && cand) {
                int cand_nsurf = 0;
                ProArraySizeGet(reinterpret_cast<ProArray>(cand), &cand_nsurf);
                bool has_facets = false;
                for (int si = 0; si < cand_nsurf; ++si) {
                    if (cand[si].n_facets > 0 && cand[si].n_vertices > 0 && cand[si].facets &&
                        cand[si].vertices) {
                        has_facets = true;
                        break;
                    }
                }
                if (has_facets) {
                    tess = cand;
                    nsurf = cand_nsurf;
                    break;
                }
            }
            if (cand)
                ProPartTessellationFree(&cand);
        }
        entry->last_tess_error = last_terr;
        if (tess && nsurf > 0) {
            // Keep tess on caller's stack (if provided) for lazy defect-only ProSurfaceIdGet;
            // ZERO ProSurfaceIdGet RPCs during mesh build and ZERO raw pointers in global cache!
            if (out_live_tess) {
                out_live_tess->reset();
                out_live_tess->tess = tess;
                out_live_tess->nsurf = nsurf;
                out_live_tess->group_to_tess_idx.reserve(static_cast<size_t>(nsurf) * 2 + 1);
            }
            entry->surfs.reserve(static_cast<size_t>(nsurf) * 2 + 1);
            for (int i = 0; i < nsurf; ++i) {
                const int nf = tess[i].n_facets;
                const int nv = tess[i].n_vertices;
                if (nf <= 0 || nv <= 0 || !tess[i].facets || !tess[i].vertices)
                    continue;
                const int sid = -(i + 1);
                if (out_live_tess)
                    out_live_tess->group_to_tess_idx[sid] = i;
                auto &sm = entry->surfs[sid];
                sm.id = sid;
                for (int f = 0; f < nf; ++f) {
                    int i0 = tess[i].facets[f][0];
                    int i1 = tess[i].facets[f][1];
                    int i2 = tess[i].facets[f][2];
                    if (i0 < 0 || i0 >= nv || i1 < 0 || i1 >= nv || i2 < 0 || i2 >= nv)
                        continue;
                    TopoTri tri;
                    tri.surface_id = sid;
                    Aabb3 tb;
                    for (int k = 0; k < 3; ++k) {
                        tri.v0[k] = tess[i].vertices[i0][k] * s;
                        tri.v1[k] = tess[i].vertices[i1][k] * s;
                        tri.v2[k] = tess[i].vertices[i2][k] * s;
                    }
                    tb.expand(tri.v0[0], tri.v0[1], tri.v0[2]);
                    tb.expand(tri.v1[0], tri.v1[1], tri.v1[2]);
                    tb.expand(tri.v2[0], tri.v2[1], tri.v2[2]);
                    entry->global_bbox.expand(tb);
                    sm.bbox.expand(tb);

                    DfmTriInfo ti;
                    ti.surface_id = sid;
                    for (int k = 0; k < 3; ++k)
                        ti.centroid[k] = (tri.v0[k] + tri.v1[k] + tri.v2[k]) / 3.0;
                    double e1[3] = {tri.v1[0] - tri.v0[0], tri.v1[1] - tri.v0[1],
                                    tri.v1[2] - tri.v0[2]};
                    double e2[3] = {tri.v2[0] - tri.v0[0], tri.v2[1] - tri.v0[1],
                                    tri.v2[2] - tri.v0[2]};
                    double cr[3];
                    cross3(e1, e2, cr);
                    double clen = std::sqrt(dot3(cr, cr));
                    ti.area = 0.5 * clen;

                    // Prefer Creo's exact vertex normals when provided (already outward-oriented!), fall back to cross product
                    bool got_n = false;
                    if (tess[i].normals) {
                        double an[3] = {
                            tess[i].normals[i0][0] + tess[i].normals[i1][0] + tess[i].normals[i2][0],
                            tess[i].normals[i0][1] + tess[i].normals[i1][1] + tess[i].normals[i2][1],
                            tess[i].normals[i0][2] + tess[i].normals[i1][2] + tess[i].normals[i2][2],
                        };
                        if (normalize3(an)) {
                            ti.normal[0] = an[0];
                            ti.normal[1] = an[1];
                            ti.normal[2] = an[2];
                            got_n = true;
                        }
                    }
                    if (!got_n && clen > 1e-12) {
                        ti.normal[0] = cr[0] / clen;
                        ti.normal[1] = cr[1] / clen;
                        ti.normal[2] = cr[2] / clen;
                    }

                    size_t idx = entry->triangles.size();
                    entry->triangles.push_back(tri);
                    entry->tri_boxes.push_back(tb);
                    entry->tinfo.push_back(ti);
                    sm.tri_indices.push_back(idx);
                    sm.area_mm2 += ti.area;
                }
            }
            if (!out_live_tess)
                ProPartTessellationFree(&tess);
        }
    }

    const auto tb2 = std::chrono::steady_clock::now();
    if (out_timings) {
        out_timings->tess_ms =
            std::chrono::duration_cast<std::chrono::milliseconds>(tb2 - tb1).count();
    }

    if (entry->triangles.empty())
        return entry;

    entry->tri_bvh.build(entry->tri_boxes);

    // 2. Verify outward normal orientation & inner-cavity tag per surface in pure local memory (<2ms!)
    for (auto &[sid, sm] : entry->surfs) {
        if (sm.tri_indices.empty())
            continue;
        size_t best_ti = sm.tri_indices[0];
        for (size_t idx : sm.tri_indices)
            if (entry->tinfo[idx].area > entry->tinfo[best_ti].area)
                best_ti = idx;
        if (entry->tinfo[best_ti].area < 1e-6)
            continue;
        const double *c = entry->tinfo[best_ti].centroid;
        const double *n = entry->tinfo[best_ti].normal;
        double u_chk[3], v_chk[3];
        ortho_basis(n, u_chk, v_chk);
        // 3-ray non-coplanar majority vote prevents thin-wall edge-grazing parity flips
        double probe[3] = {c[0] + 0.008 * n[0], c[1] + 0.008 * n[1], c[2] + 0.008 * n[2]};
        const double kRayWeights[3][3] = {
            {0.95, 0.21, 0.23},
            {0.92, -0.31, 0.24},
            {0.93, 0.14, -0.34},
        };
        int odd_votes = 0;
        for (int ri = 0; ri < 3; ++ri) {
            double rdir[3] = {
                kRayWeights[ri][0] * n[0] + kRayWeights[ri][1] * u_chk[0] + kRayWeights[ri][2] * v_chk[0],
                kRayWeights[ri][0] * n[1] + kRayWeights[ri][1] * u_chk[1] + kRayWeights[ri][2] * v_chk[1],
                kRayWeights[ri][0] * n[2] + kRayWeights[ri][1] * u_chk[2] + kRayWeights[ri][2] * v_chk[2],
            };
            normalize3(rdir);
            int hits = bvh_count_ray_hits(*entry, probe, rdir, 0.002, 1e5);
            if ((hits % 2) == 1)
                odd_votes++;
            // Early-exit when first 2 rays unanimously agree (saves 33% parity queries)
            if (ri == 1 && (odd_votes == 0 || odd_votes == 2))
                break;
        }
        if (odd_votes >= 2) {
            for (size_t idx : sm.tri_indices) {
                entry->tinfo[idx].normal[0] = -entry->tinfo[idx].normal[0];
                entry->tinfo[idx].normal[1] = -entry->tinfo[idx].normal[1];
                entry->tinfo[idx].normal[2] = -entry->tinfo[idx].normal[2];
            }
        }
        // Quick 6-ray hemisphere occlusion for inner-cavity / lifter attribution
        const double *nn = entry->tinfo[best_ti].normal;
        double orig[3] = {c[0] + 0.02 * nn[0], c[1] + 0.02 * nn[1], c[2] + 0.02 * nn[2]};
        double u[3], v[3];
        ortho_basis(nn, u, v);
        constexpr double c45 = 0.7071067811865475;
        int ohits = bvh_any_ray_hit(*entry, orig, nn, 0.02, 1e5, sid, 0.05) ? 1 : 0;
        for (int r = 0; r < 5; ++r) {
            double ang = (2.0 * kPi * r) / 5.0;
            double ca = std::cos(ang), sa = std::sin(ang);
            double rd[3] = {c45 * nn[0] + c45 * (ca * u[0] + sa * v[0]),
                            c45 * nn[1] + c45 * (ca * u[1] + sa * v[1]),
                            c45 * nn[2] + c45 * (ca * u[2] + sa * v[2])};
            if (bvh_any_ray_hit(*entry, orig, rd, 0.02, 1e5, sid, 0.05))
                ohits++;
        }
        sm.is_inner = (ohits >= 4);
    }
    if (out_timings) {
        out_timings->bvh_orient_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                         std::chrono::steady_clock::now() - tb2)
                                         .count();
    }

    // 3. Deferred shutoff_* feature-name lookup: zero upfront full-tree ProSolidFeatVisit RPCs!
    // Candidate low-draft side walls (< shutoff_min_deg) are lazily resolved during audit and cached in feat_name_cache.

    // Keep at most 8 cached DFM meshes for hot multi-part batch DFM reuse
    g_dfm_cache.erase(std::remove_if(g_dfm_cache.begin(), g_dfm_cache.end(),
                                     [mdl](const auto &e) { return !e || e->mdl == mdl; }),
                      g_dfm_cache.end());
    if (g_dfm_cache.size() >= 8) {
        auto oldest = std::min_element(g_dfm_cache.begin(), g_dfm_cache.end(),
                                       [](const auto &a, const auto &b) {
                                           return a->last_use_seq < b->last_use_seq;
                                       });
        if (oldest != g_dfm_cache.end())
            g_dfm_cache.erase(oldest);
    }
    g_dfm_cache.push_back(entry);
    return entry;
}

// Lazily query owning feature name ONLY for the <= 12 reported defect faces!
std::string lookup_defect_feature_name(DfmMeshCacheEntry &mesh, const ScopedTessGuard *live_tess,
                                       ProMdl mdl, int sid) {
    if (sid == 0)
        return "";
    auto it = mesh.feat_name_cache.find(sid);
    if (it != mesh.feat_name_cache.end())
        return it->second;
    const int real_sid = resolve_real_surf_id(mesh, live_tess, sid);
    if (real_sid <= 0) {
        mesh.feat_name_cache[sid] = "";
        return "";
    }
    std::string out;
    ProModelitem mi = {};
    mi.owner = mdl;
    mi.id = real_sid;
    mi.type = PRO_SURFACE;
    ProFeature feat = {};
    if (ProGeomitemFeatureGet(&mi, &feat) == PRO_TK_NO_ERROR) {
        ProName fn = {};
        if (ProModelitemNameGet(&feat, fn) == PRO_TK_NO_ERROR && fn[0])
            out = utf8(fn);
    }
    mesh.feat_name_cache[sid] = out;
    return out;
}

// Compute local wall thickness via 5-ray 15deg cone (strict opposing-wall dot < -0.75 gate)
// + normal-gated Iterative Shrinking Sphere (2 medial-axis iterations, dot < -0.65).
double compute_local_thickness(const DfmMeshCacheEntry &mesh, const double p[3], const double n[3],
                               int surf_id, double max_search_mm) {
    double d_neg[3] = {-n[0], -n[1], -n[2]};
    double u[3], v[3];
    ortho_basis(n, u, v);
    const double c15 = std::cos(15.0 * kDegToRad);
    const double s15 = std::sin(15.0 * kDegToRad);
    double dirs[5][3] = {
        {d_neg[0], d_neg[1], d_neg[2]},
        {c15 * d_neg[0] + s15 * u[0], c15 * d_neg[1] + s15 * u[1], c15 * d_neg[2] + s15 * u[2]},
        {c15 * d_neg[0] - s15 * u[0], c15 * d_neg[1] - s15 * u[1], c15 * d_neg[2] - s15 * u[2]},
        {c15 * d_neg[0] + s15 * v[0], c15 * d_neg[1] + s15 * v[1], c15 * d_neg[2] + s15 * v[2]},
        {c15 * d_neg[0] - s15 * v[0], c15 * d_neg[1] - s15 * v[1], c15 * d_neg[2] - s15 * v[2]},
    };
    double orig[3] = {p[0] - 0.01 * n[0], p[1] - 0.01 * n[1], p[2] - 0.01 * n[2]};

    double d_ray = 1e18;
    for (int ri = 0; ri < 5; ++ri) {
        RayHit h = bvh_closest_ray_hit(mesh, orig, dirs[ri], 0.015, max_search_mm, surf_id, 0.04,
                                       true, n, -0.75);
        if (h.hit) {
            double proj = (h.t + 0.01) * (ri == 0 ? 1.0 : c15);
            if (proj < d_ray)
                d_ray = proj;
        }
    }

    // Iterative Shrinking Sphere (2 medial-axis iterations, strictly gated to opposing walls
    // dot(n_q, n_p) < -0.65 so 90-deg edges, chamfers, and fillets never produce false micro-walls)
    double init_d = (d_ray < 1e9) ? d_ray : max_search_mm;
    double r = std::min(init_d * 0.5, max_search_mm * 0.55);
    bool ball_valid = (r > 0.02);
    bool ball_hit = false;
    for (int iter = 0; iter < 2 && ball_valid; ++iter) {
        double center[3] = {p[0] - r * n[0], p[1] - r * n[1], p[2] - r * n[2]};
        double q[3] = {0, 0, 0};
        double dist = 0.0;
        if (!bvh_nearest_other_point(mesh, center, r * 0.998, p, surf_id, q, dist, n, -0.65))
            break;
        double pq[3] = {q[0] - p[0], q[1] - p[1], q[2] - p[2]};
        double pq2 = dot3(pq, pq);
        double denom = -2.0 * dot3(pq, n);
        if (denom > 1e-5) {
            double r_new = pq2 / denom;
            ball_hit = true;
            if (r_new < r - 0.005)
                r = std::max(0.01, r_new);
            else
                break;
        } else {
            break;
        }
    }

    double d_ball = (ball_valid && ball_hit) ? (2.0 * r) : 1e18;
    // Guard against pathological corner wedge collapse when direct opposing rays already measured wall
    if (d_ray < 1e9 && d_ball < d_ray * 0.45 && d_ball < 0.35)
        d_ball = d_ray;
    double res = std::min(d_ray, d_ball);
    if (res > 1e9)
        res = max_search_mm + 1.0;
    return res;
}

// Effective thermal thick-hotspot thickness: for candidate hotspots (raw_th > thick_hotspot_limit),
// shoot 4 pairs of 45-deg spaced tangential rays through the interior midpoint `c = p - 0.5*span*n`
// to measure the true minimum cross-sectional width `d_cross`. A thin pin (e.g. dia 2.0 x 5.2mm)
// or thin plate edge (1.4mm thick) cools radially and reports `min(raw_th, d_cross) <= 2.0mm`,
// whereas a genuine bulky sink mass (e.g. 4.2x10x5.4mm boss or 8x8x8mm lump) remains flagged.
double compute_thermal_cross_thickness(const DfmMeshCacheEntry &mesh, const double p[3],
                                       const double n[3], double raw_th, double max_search_mm,
                                       double stop_below_mm) {
    if (raw_th <= 0.1)
        return raw_th;
    double d_probe = std::min(raw_th, max_search_mm);
    double d_neg[3] = {-n[0], -n[1], -n[2]};
    double p_in[3] = {p[0] - 0.01 * n[0], p[1] - 0.01 * n[1], p[2] - 0.01 * n[2]};
    // Clamp midpoint inside the actual first solid segment along -n
    RayHit h_in = bvh_closest_ray_hit(mesh, p_in, d_neg, 0.015, d_probe, -1, 0.0, false, nullptr, 0.0);
    double actual_span = (h_in.hit && (h_in.t + 0.01) < d_probe) ? (h_in.t + 0.01) : d_probe;
    if (actual_span <= 0.05)
        return raw_th;

    double c[3] = {p[0] - 0.5 * actual_span * n[0], p[1] - 0.5 * actual_span * n[1],
                   p[2] - 0.5 * actual_span * n[2]};
    double u[3], v[3];
    ortho_basis(n, u, v);
    constexpr double kInvSqrt2 = 0.7071067811865475;
    double axes[4][3] = {
        {u[0], u[1], u[2]},
        {v[0], v[1], v[2]},
        {kInvSqrt2 * (u[0] + v[0]), kInvSqrt2 * (u[1] + v[1]), kInvSqrt2 * (u[2] + v[2])},
        {kInvSqrt2 * (u[0] - v[0]), kInvSqrt2 * (u[1] - v[1]), kInvSqrt2 * (u[2] - v[2])},
    };

    double d_cross = raw_th;
    const double cross_lim = raw_th;
    for (int ai = 0; ai < 4; ++ai) {
        const double *dp = axes[ai];
        double dn[3] = {-dp[0], -dp[1], -dp[2]};
        RayHit hp = bvh_closest_ray_hit(mesh, c, dp, 0.005, cross_lim, -1, 0.0, false, nullptr, 0.0);
        if (!hp.hit || hp.tri_idx < 0)
            continue;
        // Ray exiting solid from interior midpoint must align with outward wall normal (dot > +0.05)
        if (dot3(mesh.tinfo[static_cast<size_t>(hp.tri_idx)].normal, dp) <= 0.05)
            continue;
        RayHit hn = bvh_closest_ray_hit(mesh, c, dn, 0.005, cross_lim, -1, 0.0, false, nullptr, 0.0);
        if (!hn.hit || hn.tri_idx < 0)
            continue;
        if (dot3(mesh.tinfo[static_cast<size_t>(hn.tri_idx)].normal, dn) <= 0.05)
            continue;
        double span = hp.t + hn.t;
        if (span > 0.05 && span < d_cross) {
            d_cross = span;
            // Early-exit once radial cross-section already clears hotspot threshold
            if (d_cross <= stop_below_mm)
                return d_cross;
        }
    }
    return std::min(raw_th, d_cross);
}

// Measure continuous mold-steel blade depth along main_pull (or tangential axes for horizontal
// slots) from the slot centerline `m = p + 0.5*gap*n`. Early-exits as soon as accumulated depth
// proves a genuine steel blade (>= max(0.50, gap_mm)) for ~5x faster BVH traversal.
double compute_steel_slot_depth(const DfmMeshCacheEntry &mesh, const double p[3], const double n[3],
                                double gap_mm, double min_steel_mm, const double main_pull[3]) {
    const double m[3] = {p[0] + 0.5 * gap_mm * n[0], p[1] + 0.5 * gap_mm * n[1],
                         p[2] + 0.5 * gap_mm * n[2]};
    const double n_neg[3] = {-n[0], -n[1], -n[2]};
    const double target_depth = std::max(0.50, gap_mm);
    const double max_slot_w = std::max(min_steel_mm + 0.05, gap_mm * 1.6);
    const double side_lim = max_slot_w * 0.85;
    const double probe_lim = std::max(0.60, std::min(1.10, target_depth * 1.15));
    static const double kSteps[4] = {0.14, 0.30, 0.52, 0.85};

    auto is_pinched_at = [&](const double dir[3], double s_dist) -> bool {
        double pt[3] = {m[0] + s_dist * dir[0], m[1] + s_dist * dir[1], m[2] + s_dist * dir[2]};
        RayHit h1 = bvh_closest_ray_hit(mesh, pt, n_neg, 0.005, side_lim, -1, 0.0, true, n_neg, -0.50);
        if (!h1.hit)
            return false;
        RayHit h2 = bvh_closest_ray_hit(mesh, pt, n, 0.005, side_lim, -1, 0.0, true, n, -0.50);
        if (!h2.hit)
            return false;
        return (h1.t + h2.t) <= max_slot_w;
    };

    auto probe_half = [&](const double dir[3], double need_more) -> double {
        if (need_more <= 0.0)
            return 0.0;
        const double local_lim = std::min(probe_lim, std::max(0.55, need_more + 0.05));
        RayHit hw = bvh_closest_ray_hit(mesh, m, dir, 0.01, local_lim, -1, 0.0, false, nullptr, 0.0);
        const double wall_lim = hw.hit ? hw.t : local_lim;
        if (wall_lim <= 0.02)
            return 0.0;
        double reached = 0.0;
        for (double s : kSteps) {
            if (s >= wall_lim) {
                if (wall_lim - 0.02 > reached && is_pinched_at(dir, wall_lim - 0.02))
                    reached = wall_lim;
                return reached;
            }
            if (is_pinched_at(dir, s)) {
                reached = s;
                if (reached >= need_more)
                    return reached;
            } else {
                double mid = 0.5 * (reached + s);
                if (mid - reached > 0.05 && is_pinched_at(dir, mid))
                    reached = mid;
                return reached;
            }
        }
        if (wall_lim > reached + 0.04 && is_pinched_at(dir, wall_lim - 0.02))
            reached = wall_lim;
        return reached;
    };

    auto probe_axis = [&](const double axis[3]) -> double {
        double d1 = probe_half(axis, target_depth);
        if (d1 >= target_depth)
            return d1;
        double neg_ax[3] = {-axis[0], -axis[1], -axis[2]};
        return d1 + probe_half(neg_ax, target_depth - d1);
    };

    const double dp = dot3(main_pull, n);
    double d_proj[3] = {main_pull[0] - dp * n[0], main_pull[1] - dp * n[1], main_pull[2] - dp * n[2]};
    if (std::sqrt(dot3(d_proj, d_proj)) >= 0.25 && normalize3(d_proj)) {
        return probe_axis(d_proj);
    }
    double u[3], v[3];
    ortho_basis(n, u, v);
    double du = probe_axis(u);
    if (du < target_depth)
        return du;
    return std::min(du, probe_axis(v));
}

// Measure mold-steel gap between genuinely opposing walls (dot(n_hit, n_src) < -0.80, >=143 deg).
// Rejects 90-deg inside corners, fillet curvature self-hits, and grazing corner misses.
double compute_steel_gap(const DfmMeshCacheEntry &mesh, const double p[3], const double n[3],
                         int surf_id, double max_gap_mm) {
    double u[3], v[3];
    ortho_basis(n, u, v);
    const double c5 = std::cos(5.0 * kDegToRad);
    const double s5 = std::sin(5.0 * kDegToRad);
    double dirs[5][3] = {
        {n[0], n[1], n[2]},
        {c5 * n[0] + s5 * u[0], c5 * n[1] + s5 * u[1], c5 * n[2] + s5 * u[2]},
        {c5 * n[0] - s5 * u[0], c5 * n[1] - s5 * u[1], c5 * n[2] - s5 * u[2]},
        {c5 * n[0] + s5 * v[0], c5 * n[1] + s5 * v[1], c5 * n[2] + s5 * v[2]},
        {c5 * n[0] - s5 * v[0], c5 * n[1] - s5 * v[1], c5 * n[2] - s5 * v[2]},
    };
    double orig[3] = {p[0] + 0.02 * n[0], p[1] + 0.02 * n[1], p[2] + 0.02 * n[2]};
    double best_gap = 99.0;
    bool center_hit = false;
    int off_hits = 0;
    double best_off_gap = 99.0;
    for (int ri = 0; ri < 5; ++ri) {
        RayHit h = bvh_closest_ray_hit(mesh, orig, dirs[ri], 0.03, max_gap_mm, surf_id, 0.15, true,
                                       n, -0.80);
        if (h.hit) {
            double g = (h.t + 0.02) * (ri == 0 ? 1.0 : c5);
            if (ri == 0) {
                center_hit = true;
                best_gap = std::min(best_gap, g);
            } else {
                off_hits++;
                best_off_gap = std::min(best_off_gap, g);
            }
        }
    }
    if (center_hit) {
        if (best_off_gap < best_gap && best_off_gap >= 0.20)
            best_gap = best_off_gap;
        return best_gap;
    }
    // Without a direct center-ray hit, require >=2 off-axis rays & non-corner distance (>=0.20mm)
    if (off_hits >= 2 && best_off_gap >= 0.20)
        return best_off_gap;
    return 99.0;
}

bool is_cosmetic_or_detail_feature_name(const std::string &fn) {
    if (fn.empty())
        return false;
    std::string up = to_upper_ascii_dfm(fn);
    return up.find("TEXT") != std::string::npos || up.find("LOGO") != std::string::npos ||
           up.find("EMBOSS") != std::string::npos || up.find("ENGRAVE") != std::string::npos ||
           up.find("PANEL_LINE") != std::string::npos || up.find("CHAMFER") != std::string::npos ||
           up.find("FILLET") != std::string::npos || up.find("ROUND") != std::string::npos;
}

bool is_shutoff_feature_name(const std::string &fn) {
    if (fn.empty())
        return false;
    std::string up = to_upper_ascii_dfm(fn);
    return up.find("SHUTOFF") != std::string::npos || up.find("SNAP_WINDOW") != std::string::npos;
}

struct DefectAgg {
    std::string category;
    std::string severity;
    double measured = 0.0;
    double threshold = 0.0;
    std::string unit;
    int face_id = -1;
    double point[3] = {0, 0, 0};
    double normal[3] = {0, 0, 1};
    double area_mm2 = 0.0;
    double bad_area_mm2 = 0.0;
    double score = 0.0;
    std::string message;
};

} // namespace

// ============================================================================
// Command: v2_dfm_audit
// ============================================================================
J handle_v2_dfm_audit(JobContext &ctx, const J &req) {
    namespace fs = std::filesystem;
    const auto t_start = std::chrono::steady_clock::now();

    const std::string target = req.value("target", "");
    if (target.empty())
        return ctx.err("VALIDATION_ERROR", "target is required for v2_dfm_audit");

    ctx.set_stage("dfm_load");
    ProMdl mdl = nullptr;
    bool loaded_by_daemon = false;
    std::string lmsg;
    ProError lerr = ctx.session.resolve_or_load_model(target, mdl, loaded_by_daemon, lmsg);
    if ((lerr != PRO_TK_NO_ERROR || !mdl) && req.contains("work_dir") &&
        req["work_dir"].is_string() && !req["work_dir"].get<std::string>().empty()) {
        fs::path tp(wide(target));
        if (!tp.is_absolute()) {
            fs::path wd(wide(req["work_dir"].get<std::string>()));
            std::wstring cand = DaemonSessionState::resolve_disk_file((wd / tp).wstring());
            if (!cand.empty()) {
                lerr = ctx.session.resolve_or_load_model(utf8(cand), mdl, loaded_by_daemon, lmsg);
            }
        }
    }
    if (lerr != PRO_TK_NO_ERROR || !mdl)
        return ctx.err("VALIDATION_ERROR", lmsg, "dfm_load", static_cast<int>(lerr));

    ProMdlType mt = PRO_MDL_PART;
    ProMdlTypeGet(mdl, &mt);
    if (mt != PRO_MDL_PART)
        return ctx.err("VALIDATION_ERROR", "v2_dfm_audit requires a solid part (.prt).",
                       "dfm_load");
    const long long load_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                  std::chrono::steady_clock::now() - t_start)
                                  .count();

    double main_pull[3] = {0.0, 0.0, 1.0};
    if (req.contains("main_pull_dir") && req["main_pull_dir"].is_array() &&
        req["main_pull_dir"].size() == 3) {
        for (int k = 0; k < 3; ++k)
            main_pull[k] = req["main_pull_dir"][k].get<double>();
        if (!normalize3(main_pull)) {
            main_pull[0] = 0.0;
            main_pull[1] = 0.0;
            main_pull[2] = 1.0;
        }
    }

    std::vector<std::array<double, 3>> slider_dirs;
    if (req.contains("slider_dirs") && req["slider_dirs"].is_array()) {
        for (const auto &sd : req["slider_dirs"]) {
            if (sd.is_array() && sd.size() == 3) {
                double d[3] = {sd[0].get<double>(), sd[1].get<double>(), sd[2].get<double>()};
                if (normalize3(d))
                    slider_dirs.push_back({d[0], d[1], d[2]});
            }
        }
    }

    const std::string material = req.value("material", "ABS");
    const std::string surface_finish = req.value("surface_finish", "spark_erode");
    const double min_draft_req = surface_finish_min_draft_deg(surface_finish);
    const double min_wall_mm = req.value("min_wall_mm", 0.8);
    const double max_wall_ratio = req.value("max_wall_ratio", 1.5);
    const double min_steel_mm = req.value("min_steel_mm", 0.8);
    const double max_slot_aspect = req.value("max_slot_aspect_ratio", 5.0);
    const bool shutoff_check = req.value("shutoff_check", true);
    const double shutoff_min_deg = req.value("shutoff_min_deg", 3.0);
    const bool include_mesh = req.value("include_mesh_scalars", false);
    const int max_defects = std::max(1, std::min(128, req.value("max_defects", 32)));
    const bool has_user_nominal =
        req.contains("nominal_wall_mm") && req["nominal_wall_mm"].is_number() &&
        req["nominal_wall_mm"].get<double>() > 0.1;
    double nominal_wall_mm = has_user_nominal ? req["nominal_wall_mm"].get<double>() : 1.4;

    // 1. Single-RPC ProPartTessellate + local FlatBvh cache (stack-scoped RAII tess guard!)
    ctx.set_stage("dfm_bvh");
    bool bvh_cache_hit = false;
    ScopedTessGuard live_tess;
    DfmBuildTimings build_tm;
    auto mesh = get_or_build_dfm_mesh(ctx.session, mdl, bvh_cache_hit, &live_tess, &build_tm);
    if (!mesh || mesh->triangles.empty()) {
        const ProError te = mesh ? mesh->last_tess_error : PRO_TK_GENERAL_ERROR;
        return ctx.err("REGEN_FAILED",
                       "Part has no tessellated solid geometry for DFM audit (ProPartTessellate ProError=" +
                           std::to_string(static_cast<int>(te)) + ").",
                       "dfm_bvh", static_cast<int>(te));
    }

    // 2. Three-tier Shutoff Surface Identification
    ctx.set_stage("dfm_shutoff");
    std::unordered_set<int> shutoff_sids;
    double pull_neg[3] = {-main_pull[0], -main_pull[1], -main_pull[2]};
    if (shutoff_check) {
        // Tier 1: `shutoff_*` feature name label (side walls only)
        for (const auto &[sid, sm] : mesh->surfs) {
            if (!sm.is_shutoff_label || sm.tri_indices.empty())
                continue;
            const auto &ti0 = mesh->tinfo[sm.tri_indices[0]];
            if (std::fabs(dot3(ti0.normal, main_pull)) < 0.85)
                shutoff_sids.insert(sid);
        }
        // Tier 2: Explicit `shutoff_selectors[]` overrides
        if (req.contains("shutoff_selectors") && req["shutoff_selectors"].is_array() &&
            !req["shutoff_selectors"].empty()) {
            std::unordered_set<int> want_real_ids;
            for (const auto &sel : req["shutoff_selectors"]) {
                if (!sel.is_object())
                    continue;
                try {
                    J resolved = resolve_selector_v2_public(ctx.session, mdl, sel, "face");
                    if (resolved.is_array()) {
                        for (const auto &item : resolved)
                            if (item.is_object() && item.contains("id") &&
                                item["id"].is_number_integer()) {
                                int rid = item["id"].get<int>();
                                shutoff_sids.insert(rid);
                                want_real_ids.insert(rid);
                            }
                    }
                } catch (...) {
                }
            }
            if (!want_real_ids.empty() && live_tess.tess) {
                for (const auto &[gk, tidx] : live_tess.group_to_tess_idx) {
                    (void)tidx;
                    int rid = resolve_real_surf_id(*mesh, &live_tess, gk);
                    if (want_real_ids.count(rid))
                        shutoff_sids.insert(gk);
                }
            }
        }
        // Tier 1 & Tier 2 shutoff identification:
        // Only explicitly labeled shutoff/snap_window features (Tier 1) or explicit
        // shutoff_selectors[] (Tier 2) trigger the strict 3~5 deg steel-to-steel shutoff redline.
        // Ordinary through-holes/pins are evaluated against standard surface_finish draft rules.
    }

    // 3. Per-triangle evaluation (spatially stratified sampling above 900 tris; 100% exact below 900!)
    ctx.set_stage("dfm_kernel");
    const auto t_eval0 = std::chrono::steady_clock::now();
    const size_t ntris = mesh->triangles.size();
    const size_t kMaxExactSamples = 900;
    std::vector<uint8_t> eval_mask(ntris, 1);
    size_t samples_count = ntris;
    if (ntris > kMaxExactSamples) {
        std::fill(eval_mask.begin(), eval_mask.end(), 0);
        samples_count = 0;
        const size_t stride = (ntris + kMaxExactSamples - 1) / kMaxExactSamples;
        for (const auto &[sid, sm] : mesh->surfs) {
            if (sm.tri_indices.empty())
                continue;
            size_t best_ti = sm.tri_indices[0];
            for (size_t idx : sm.tri_indices)
                if (mesh->tinfo[idx].area > mesh->tinfo[best_ti].area)
                    best_ti = idx;
            eval_mask[best_ti] = 1;
            samples_count++;
            for (size_t k = 0; k < sm.tri_indices.size(); k += stride) {
                if (!eval_mask[sm.tri_indices[k]]) {
                    eval_mask[sm.tri_indices[k]] = 1;
                    samples_count++;
                }
            }
        }
    }
    const bool has_skipped_tris = (samples_count < ntris);

    std::vector<double> tri_draft_deg(ntris, 90.0);
    std::vector<double> tri_thick_raw(ntris, -1.0);
    std::vector<double> tri_steel_gap(ntris, 99.0);
    std::vector<int> tri_flags(ntris, 0);
    std::vector<uint8_t> tri_undercut(ntris, 0);
    std::vector<int> tri_slider_idx(ntris, -1);

    const double max_search_mm = has_user_nominal ? std::max(8.0, 4.5 * nominal_wall_mm) : 16.0;
    const double max_steel_search = std::max(3.5, min_steel_mm * 4.0);

    std::vector<double> valid_thickness_samples;
    valid_thickness_samples.reserve(samples_count);

    for (size_t i = 0; i < ntris; ++i) {
        if (!eval_mask[i])
            continue;
        const auto &ti = mesh->tinfo[i];
        if (ti.area < 1e-6)
            continue;

        const double dp0 = dot3(ti.normal, main_pull);
        const double abs_dp0 = std::min(1.0, std::fabs(dp0));
        double draft_main = std::asin(abs_dp0) * kRadToDeg;

        double p_out[3] = {ti.centroid[0] + 0.04 * ti.normal[0],
                           ti.centroid[1] + 0.04 * ti.normal[1],
                           ti.centroid[2] + 0.04 * ti.normal[2]};
        bool vis_cav =
            (dp0 >= -0.015) &&
            !bvh_any_occluding_hit(*mesh, p_out, main_pull, ti.normal, 0.02, 1e5, ti.surface_id,
                                   0.06);
        bool vis_core =
            (dp0 <= 0.015) &&
            !bvh_any_occluding_hit(*mesh, p_out, pull_neg, ti.normal, 0.02, 1e5, ti.surface_id,
                                   0.06);

        bool is_undercut = (!vis_cav && !vis_core);
        double eff_draft = draft_main;
        if (is_undercut) {
            int best_si = -1;
            double best_sd_draft = -1.0;
            for (size_t si = 0; si < slider_dirs.size(); ++si) {
                const double *sd = slider_dirs[si].data();
                double dps = dot3(ti.normal, sd);
                if (dps >= -0.015 &&
                    !bvh_any_occluding_hit(*mesh, p_out, sd, ti.normal, 0.02, 1e5, ti.surface_id,
                                           0.06)) {
                    double sd_draft = std::asin(std::min(1.0, std::fabs(dps))) * kRadToDeg;
                    if (best_si < 0 || sd_draft > best_sd_draft) {
                        best_si = static_cast<int>(si);
                        best_sd_draft = sd_draft;
                    }
                }
            }
            if (best_si >= 0) {
                is_undercut = false;
                tri_slider_idx[i] = best_si;
                eff_draft = best_sd_draft;
            }
        } else if (!slider_dirs.empty()) {
            // Non-undercut faces molded by an active side slider (e.g. horizontal pin end faces
            // with 90-deg slider draft or drafted side-pin/slot sidewalls where dot(n, main_pull) ~ 0)
            // evaluate their effective draft along unoccluded slider directions when main_pull
            // yields insufficient draft.
            const double need_draft = shutoff_sids.count(ti.surface_id)
                                          ? std::max(min_draft_req, shutoff_min_deg)
                                          : min_draft_req;
            if (eff_draft < need_draft) {
                for (size_t si = 0; si < slider_dirs.size(); ++si) {
                    const double *sd = slider_dirs[si].data();
                    double dps = dot3(ti.normal, sd);
                    if (dps >= -0.015 &&
                        !bvh_any_occluding_hit(*mesh, p_out, sd, ti.normal, 0.02, 1e5,
                                               ti.surface_id, 0.06)) {
                        double sd_draft = std::asin(std::min(1.0, std::fabs(dps))) * kRadToDeg;
                        if (sd_draft > eff_draft + 1e-4) {
                            eff_draft = sd_draft;
                            tri_slider_idx[i] = static_cast<int>(si);
                        }
                    }
                }
            }
        }
        if (is_undercut) {
            tri_undercut[i] = 1;
            tri_draft_deg[i] = -std::max(1.0, draft_main);
        } else {
            tri_draft_deg[i] = eff_draft;
        }

        double th =
            compute_local_thickness(*mesh, ti.centroid, ti.normal, ti.surface_id, max_search_mm);
        tri_thick_raw[i] = th;
        if (th > 0.05 && th < max_search_mm)
            valid_thickness_samples.push_back(th);

        double sg =
            compute_steel_gap(*mesh, ti.centroid, ti.normal, ti.surface_id, max_steel_search);
        if (sg > 0.02 && sg < min_steel_mm - 0.01) {
            double slot_depth = compute_steel_slot_depth(*mesh, ti.centroid, ti.normal, sg,
                                                         min_steel_mm, main_pull);
            if (slot_depth < 0.50 || (slot_depth / std::max(sg, 0.05)) < 1.0)
                sg = 99.0;
        }
        tri_steel_gap[i] = sg;
    }

    std::vector<size_t> tri_nearest_sample(ntris, 0);
    for (size_t i = 0; i < ntris; ++i)
        tri_nearest_sample[i] = i;

    if (has_skipped_tris) {
        for (const auto &[sid, sm] : mesh->surfs) {
            if (sm.tri_indices.empty())
                continue;
            std::vector<size_t> sampled;
            sampled.reserve(sm.tri_indices.size());
            for (size_t idx : sm.tri_indices)
                if (eval_mask[idx])
                    sampled.push_back(idx);
            if (sampled.empty())
                continue;
            const size_t sample_step = (sampled.size() > 16) ? (sampled.size() / 16) : 1;
            for (size_t idx : sm.tri_indices) {
                if (eval_mask[idx])
                    continue;
                size_t nearest = sampled[0];
                if (sampled.size() > 1) {
                    const double *c = mesh->tinfo[idx].centroid;
                    double best_d2 = 1e30;
                    for (size_t si = 0; si < sampled.size(); si += sample_step) {
                        size_t sidx = sampled[si];
                        const double *sc = mesh->tinfo[sidx].centroid;
                        double dx = c[0] - sc[0], dy = c[1] - sc[1], dz = c[2] - sc[2];
                        double d2 = dx * dx + dy * dy + dz * dz;
                        if (d2 < best_d2) {
                            best_d2 = d2;
                            nearest = sidx;
                        }
                    }
                }
                tri_nearest_sample[idx] = nearest;
                tri_draft_deg[idx] = tri_draft_deg[nearest];
                tri_thick_raw[idx] = tri_thick_raw[nearest];
                tri_steel_gap[idx] = tri_steel_gap[nearest];
                tri_undercut[idx] = tri_undercut[nearest];
                tri_slider_idx[idx] = tri_slider_idx[nearest];
            }
        }
    }

    const long long eval_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                  std::chrono::steady_clock::now() - t_eval0)
                                  .count();

    // Hard wall-clock budget guard for non-essential cross-process feature-name RPCs
    // (guarantees cold audit stays <100ms even under 30+ resident-model session load!)
    auto elapsed_ms_now = [&]() -> long long {
        return std::chrono::duration_cast<std::chrono::milliseconds>(
                   std::chrono::steady_clock::now() - t_start)
            .count();
    };
    constexpr long long kRpcTimeBudgetMs = 25;

    // Lazy Tier-1 shutoff_* label check ONLY on largest non-Tier-3 side walls whose draft < shutoff_min_deg!
    if (shutoff_check) {
        std::vector<std::pair<double, int>> cand_surfs;
        for (const auto &[sid, sm] : mesh->surfs) {
            if (shutoff_sids.count(sid) || sm.tri_indices.empty())
                continue;
            double surf_min_draft = 90.0;
            bool has_side_tri = false;
            for (size_t idx : sm.tri_indices) {
                const auto &ti = mesh->tinfo[idx];
                if (ti.area < 1e-6)
                    continue;
                if (std::fabs(dot3(ti.normal, main_pull)) < 0.85) {
                    has_side_tri = true;
                    if (!tri_undercut[idx] && tri_draft_deg[idx] < surf_min_draft)
                        surf_min_draft = tri_draft_deg[idx];
                }
            }
            if (!has_side_tri || surf_min_draft >= shutoff_min_deg - 1e-4)
                continue;
            cand_surfs.push_back({sm.area_mm2, sid});
        }
        std::sort(cand_surfs.begin(), cand_surfs.end(),
                  [](const auto &a, const auto &b) { return a.first > b.first; });
        size_t lazy_shutoff_rpcs = 0;
        constexpr size_t kMaxLazyShutoffRpcs = 1;
        for (const auto &cs : cand_surfs) {
            int sid = cs.second;
            auto cit = mesh->feat_name_cache.find(sid);
            std::string fn;
            if (cit != mesh->feat_name_cache.end()) {
                fn = cit->second;
            } else if (lazy_shutoff_rpcs < kMaxLazyShutoffRpcs &&
                       elapsed_ms_now() < kRpcTimeBudgetMs) {
                fn = lookup_defect_feature_name(*mesh, &live_tess, mdl, sid);
                lazy_shutoff_rpcs++;
            }
            if (is_shutoff_feature_name(fn)) {
                mesh->surfs[sid].is_shutoff_label = true;
                shutoff_sids.insert(sid);
            }
        }
    }

    double median_wall = nominal_wall_mm;
    double p95_wall = nominal_wall_mm;
    if (!valid_thickness_samples.empty()) {
        std::sort(valid_thickness_samples.begin(), valid_thickness_samples.end());
        median_wall = valid_thickness_samples[valid_thickness_samples.size() / 2];
        p95_wall = valid_thickness_samples[static_cast<size_t>(
            std::min<size_t>(valid_thickness_samples.size() - 1,
                             valid_thickness_samples.size() * 95 / 100))];
        if (!has_user_nominal)
            nominal_wall_mm = std::max(0.8, std::min(5.0, median_wall));
    }

    const double thick_hotspot_limit = nominal_wall_mm * max_wall_ratio;
    const double solid_core_cutoff = nominal_wall_mm * 4.0;

    // Cross-sectional thermal hotspot calibration (IT-024): refine candidate thick hotspots only
    // so thin pins/ribs/plate edges report their radial cross-section width instead of long-axis
    // length, while genuine thick solid sink lumps remain strictly detected.
    const auto t_hot0 = std::chrono::steady_clock::now();
    bool hotspot_refined = false;
    for (size_t i = 0; i < ntris; ++i) {
        if (!eval_mask[i])
            continue;
        const double th0 = tri_thick_raw[i];
        if (th0 > thick_hotspot_limit + 0.02 && th0 <= solid_core_cutoff) {
            const auto &ti = mesh->tinfo[i];
            if (ti.area >= 1e-6) {
                double t_eff = compute_thermal_cross_thickness(
                    *mesh, ti.centroid, ti.normal, th0, max_search_mm, thick_hotspot_limit);
                if (t_eff < th0 - 1e-4) {
                    tri_thick_raw[i] = t_eff;
                    hotspot_refined = true;
                }
            }
        }
    }
    if (hotspot_refined && has_skipped_tris) {
        for (size_t i = 0; i < ntris; ++i) {
            if (!eval_mask[i])
                tri_thick_raw[i] = tri_thick_raw[tri_nearest_sample[i]];
        }
    }
    const long long hotspot_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                     std::chrono::steady_clock::now() - t_hot0)
                                     .count();

    std::vector<double> tri_thick_out(ntris, -1.0);
    double min_wall_obs = 1e9, max_non_core_obs = 0.0;
    double min_draft_obs = 90.0;
    double min_steel_obs = 99.0;
    int solid_core_samples = 0;

    std::unordered_set<int> used_slider_dirs;
    std::unordered_set<int> undercut_sids, lifter_sids, low_draft_sids, shutoff_fail_sids;
    std::unordered_set<int> thin_wall_sids, hotspot_sids, thin_steel_sids;
    std::map<std::pair<int, std::string>, DefectAgg> defect_map;

    auto record_defect = [&](int sid, const std::string &cat, const std::string &sev,
                             double measured, double threshold, const std::string &unit,
                             const DfmTriInfo &ti, double surf_area, double bad_score,
                             const std::string &msg) {
        auto key = std::make_pair(sid, cat);
        auto it = defect_map.find(key);
        if (it == defect_map.end()) {
            DefectAgg da;
            da.category = cat;
            da.severity = sev;
            da.measured = measured;
            da.threshold = threshold;
            da.unit = unit;
            da.face_id = sid;
            for (int k = 0; k < 3; ++k) {
                da.point[k] = ti.centroid[k];
                da.normal[k] = ti.normal[k];
            }
            da.area_mm2 = surf_area;
            da.bad_area_mm2 = ti.area;
            da.score = bad_score;
            da.message = msg;
            defect_map[key] = std::move(da);
        } else {
            it->second.bad_area_mm2 += ti.area;
            if (bad_score > it->second.score) {
                it->second.measured = measured;
                it->second.score = bad_score;
                it->second.message = msg;
                for (int k = 0; k < 3; ++k) {
                    it->second.point[k] = ti.centroid[k];
                    it->second.normal[k] = ti.normal[k];
                }
            }
        }
    };

    for (size_t i = 0; i < ntris; ++i) {
        const auto &ti = mesh->tinfo[i];
        if (ti.area < 1e-6)
            continue;
        const int sid = ti.surface_id;
        auto sit = mesh->surfs.find(sid);
        const bool surf_is_inner = (sit != mesh->surfs.end() && sit->second.is_inner);
        const double sarea = (sit != mesh->surfs.end()) ? sit->second.area_mm2 : ti.area;
        const bool is_shutoff = shutoff_sids.count(sid) > 0;

        if (tri_slider_idx[i] >= 0)
            used_slider_dirs.insert(tri_slider_idx[i]);

        if (tri_undercut[i]) {
            tri_flags[i] |= kFlagDraftFail;
            undercut_sids.insert(sid);
            if (surf_is_inner)
                lifter_sids.insert(sid);
            min_draft_obs = std::min(min_draft_obs, tri_draft_deg[i]);
            record_defect(sid, "undercut", "error", round3(tri_draft_deg[i]), 0.0, "deg", ti, sarea,
                          100.0 + ti.area, "存在前后模双向遮挡倒扣面，需增设穿孔/斜顶或侧抽滑块");
        } else {
            const double ddeg = tri_draft_deg[i];
            const bool is_side_wall = (ddeg < 45.0);
            if (is_side_wall && ddeg < min_draft_obs)
                min_draft_obs = ddeg;
            if (is_shutoff && is_side_wall && ddeg < shutoff_min_deg - 0.05) {
                tri_flags[i] |= kFlagShutoffFail;
                shutoff_fail_sids.insert(sid);
                record_defect(sid, "shutoff_draft", "error", round3(ddeg), shutoff_min_deg, "deg",
                              ti, sarea, 90.0 + (shutoff_min_deg - ddeg) * 5.0,
                              "插穿/碰穿面拔模角 " + std::to_string(round3(ddeg)).substr(0, 5) +
                                  "° 低于模具红线 " +
                                  std::to_string(round3(shutoff_min_deg)).substr(0, 4) +
                                  "° (建议 >= 5.0° 防拉毛起批锋)");
            } else if (is_side_wall && ddeg < min_draft_req - 0.05) {
                tri_flags[i] |= kFlagDraftFail;
                low_draft_sids.insert(sid);
                const std::string sev = (ddeg < 0.25) ? "error" : "warning";
                record_defect(sid, "low_draft", sev, round3(ddeg), min_draft_req, "deg", ti, sarea,
                              (ddeg < 0.25 ? 70.0 : 35.0) + (min_draft_req - ddeg) * 5.0,
                              "侧壁拔模角 " + std::to_string(round3(ddeg)).substr(0, 5) +
                                  "° 低于 " + surface_finish + " 工艺要求 " +
                                  std::to_string(round3(min_draft_req)).substr(0, 4) + "°");
            }
        }

        double th = tri_thick_raw[i];
        if (th > solid_core_cutoff || th <= 0.0) {
            tri_thick_out[i] = -1.0;
            tri_flags[i] |= kFlagSolidCore;
            solid_core_samples++;
        } else {
            tri_thick_out[i] = th;
            if (th < min_wall_obs)
                min_wall_obs = th;
            if (th > max_non_core_obs)
                max_non_core_obs = th;

            if (th < min_wall_mm - 0.01) {
                // Exempt tiny shallow cosmetic/logo emboss & micro-fillet detail faces from
                // structural thin_wall FAIL (real structural thin zones have area >= 1.5mm2).
                double surf_pull_span = 99.0;
                if (sit != mesh->surfs.end()) {
                    const Aabb3 &sb = sit->second.bbox;
                    surf_pull_span = std::fabs((sb.hi[0] - sb.lo[0]) * main_pull[0]) +
                                     std::fabs((sb.hi[1] - sb.lo[1]) * main_pull[1]) +
                                     std::fabs((sb.hi[2] - sb.lo[2]) * main_pull[2]);
                }
                const bool is_micro_detail =
                    (sarea < 1.5) || (surf_pull_span <= 0.55 && sarea < 4.0);
                if (!is_micro_detail) {
                    tri_flags[i] |= kFlagThinWall;
                    thin_wall_sids.insert(sid);
                    record_defect(sid, "thin_wall", "error", round3(th), min_wall_mm, "mm", ti,
                                  sarea, 85.0 + (min_wall_mm - th) * 20.0,
                                  "局部壁厚 " + std::to_string(round3(th)).substr(0, 5) +
                                      "mm 低于注塑过薄红线 " +
                                      std::to_string(round3(min_wall_mm)).substr(0, 4) +
                                      "mm (易走胶不满/断裂)");
                }
            } else if (th > thick_hotspot_limit + 0.02) {
                tri_flags[i] |= kFlagHotspot;
                hotspot_sids.insert(sid);
                record_defect(sid, "thick_hotspot", "error", round3(th),
                              round3(thick_hotspot_limit), "mm", ti, sarea,
                              80.0 + (th - thick_hotspot_limit) * 10.0,
                              "局部厚肉热节 " + std::to_string(round3(th)).substr(0, 5) +
                                  "mm 超过 1.5T 红线 " +
                                  std::to_string(round3(thick_hotspot_limit)).substr(0, 5) +
                                  "mm (易产生外观缩水凹痕)");
            }
        }

        double gap = tri_steel_gap[i];
        if (gap < 90.0 && gap < min_steel_obs)
            min_steel_obs = gap;
        double steel_depth_proj = 99.0;
        if (sit != mesh->surfs.end()) {
            const Aabb3 &sb = sit->second.bbox;
            steel_depth_proj = std::fabs((sb.hi[0] - sb.lo[0]) * main_pull[0]) +
                               std::fabs((sb.hi[1] - sb.lo[1]) * main_pull[1]) +
                               std::fabs((sb.hi[2] - sb.lo[2]) * main_pull[2]);
        }
        // Only flag thin_steel when an actual steel blade of meaningful depth (>=0.45mm) and
        // area (>=0.8mm2) is pinched between opposing walls (filters shallow grooves & corner slivers)
        if (gap > 0.02 && gap < min_steel_mm - 0.01 && steel_depth_proj >= 0.45 && sarea >= 0.8) {
            tri_flags[i] |= kFlagThinSteel;
            thin_steel_sids.insert(sid);
            record_defect(sid, "thin_steel", "error", round3(gap), min_steel_mm, "mm", ti, sarea,
                          82.0 + (min_steel_mm - gap) * 20.0,
                          "模具薄钢料/窄槽间距 " + std::to_string(round3(gap)).substr(0, 5) +
                              "mm 小于红线 " +
                              std::to_string(round3(min_steel_mm)).substr(0, 4) +
                              "mm (模具钢片易崩断)");
        } else if (gap > 0.02 && gap < 3.0 && sit != mesh->surfs.end()) {
            double aspect = steel_depth_proj / gap;
            if (steel_depth_proj >= 0.8 && aspect > max_slot_aspect) {
                tri_flags[i] |= kFlagThinSteel;
                thin_steel_sids.insert(sid);
                record_defect(sid, "deep_slot", "warning", round3(aspect), max_slot_aspect,
                              "ratio", ti, sarea, 40.0 + (aspect - max_slot_aspect) * 3.0,
                              "深窄槽深宽比 " + std::to_string(round3(aspect)).substr(0, 5) +
                                  " 超过红线 " +
                                  std::to_string(round3(max_slot_aspect)).substr(0, 4) +
                                  " (加工排屑/散热困难)");
            }
        }
    }

    std::vector<DefectAgg> defects_vec;
    defects_vec.reserve(defect_map.size());
    size_t cosmetic_rpcs_used = 0;
    constexpr size_t kMaxCosmeticRpcs = 1;
    for (auto &[k, da] : defect_map) {
        if (da.bad_area_mm2 < 0.05 && da.area_mm2 < 0.15)
            continue;
        if (da.category == "thin_steel" && da.bad_area_mm2 < 0.35) {
            thin_steel_sids.erase(da.face_id);
            continue;
        }
        if (da.category == "undercut" && da.bad_area_mm2 < 0.15 && da.area_mm2 < 0.5) {
            undercut_sids.erase(da.face_id);
            lifter_sids.erase(da.face_id);
            continue;
        }
        if (da.category == "thin_wall") {
            // Suppress isolated micro-sliver corner tips (< 0.60 mm2) and tiny boundary wedges
            // on large healthy faces (< 1.2 mm2 AND < 3% of face area); genuine structural thin
            // zones (e.g. thin webs/shells >= 1 mm2) remain 100% detected.
            if (da.bad_area_mm2 < 0.60 ||
                (da.area_mm2 >= 10.0 && da.bad_area_mm2 < 1.2 &&
                 da.bad_area_mm2 < 0.03 * da.area_mm2)) {
                thin_wall_sids.erase(da.face_id);
                continue;
            }
            if (da.area_mm2 < 6.0 || da.bad_area_mm2 < 3.0) {
                auto cit = mesh->feat_name_cache.find(da.face_id);
                std::string fn;
                if (cit != mesh->feat_name_cache.end()) {
                    fn = cit->second;
                } else if (cosmetic_rpcs_used < kMaxCosmeticRpcs &&
                           elapsed_ms_now() < kRpcTimeBudgetMs) {
                    fn = lookup_defect_feature_name(*mesh, &live_tess, mdl, da.face_id);
                    cosmetic_rpcs_used++;
                }
                if (is_cosmetic_or_detail_feature_name(fn)) {
                    da.severity = "warning";
                    thin_wall_sids.erase(da.face_id);
                }
            }
        }
        defects_vec.push_back(std::move(da));
    }
    std::sort(defects_vec.begin(), defects_vec.end(), [](const DefectAgg &a, const DefectAgg &b) {
        if (a.severity != b.severity)
            return a.severity == "error";
        return a.score > b.score;
    });

    int error_count = 0, warn_count = 0;
    for (const auto &d : defects_vec) {
        if (d.severity == "error")
            error_count++;
        else
            warn_count++;
    }
    std::string verdict = error_count > 0 ? "FAIL" : (warn_count > 0 ? "WARN" : "PASS");

    // Lazily resolve real ProSurface ID (<= 8 defect faces) & owning feature name (<= 2 categories)
    // strictly within tight latency budgets so healthy surfaces incur ZERO cross-process RPCs!
    const auto t_drpc0 = std::chrono::steady_clock::now();
    J defects_json = J::array();
    const size_t emit_n = std::min<size_t>(defects_vec.size(), static_cast<size_t>(max_defects));
    const size_t kMaxFeatLookupRpc = 2;
    const size_t kMaxSurfIdResolve = 8;
    constexpr long long kSurfIdBudgetMs = 45;
    size_t rpc_lookups_used = 0;
    size_t surf_id_rpcs_used = 0;
    std::unordered_set<std::string> enriched_cats;
    for (size_t i = 0; i < emit_n; ++i) {
        const auto &d = defects_vec[i];
        std::string feat_nm;
        auto cit = mesh->feat_name_cache.find(d.face_id);
        if (cit != mesh->feat_name_cache.end()) {
            feat_nm = cit->second;
        } else if (rpc_lookups_used < kMaxFeatLookupRpc && !enriched_cats.count(d.category) &&
                   elapsed_ms_now() < kRpcTimeBudgetMs) {
            feat_nm = lookup_defect_feature_name(*mesh, &live_tess, mdl, d.face_id);
            rpc_lookups_used++;
            enriched_cats.insert(d.category);
        }
        int out_face_id = d.face_id;
        if (out_face_id < 0) {
            auto rit = mesh->resolved_surf_ids.find(out_face_id);
            if (rit != mesh->resolved_surf_ids.end()) {
                out_face_id = rit->second;
            } else if (surf_id_rpcs_used < kMaxSurfIdResolve &&
                       elapsed_ms_now() < kSurfIdBudgetMs) {
                out_face_id = resolve_real_surf_id(*mesh, &live_tess, out_face_id);
                surf_id_rpcs_used++;
            }
        }
        char id_buf[16];
        std::snprintf(id_buf, sizeof(id_buf), "DFM-%02d", static_cast<int>(i + 1));
        J where = {
            {"point", {round3(d.point[0]), round3(d.point[1]), round3(d.point[2])}},
            {"normal", {round4(d.normal[0]), round4(d.normal[1]), round4(d.normal[2])}},
            {"tol_mm", 0.2},
        };
        if (!feat_nm.empty())
            where["feature"] = feat_nm;
        defects_json.push_back({
            {"id", id_buf},
            {"category", d.category},
            {"severity", d.severity},
            {"measured", round3(d.measured)},
            {"threshold", round3(d.threshold)},
            {"unit", d.unit},
            {"face_id", out_face_id},
            {"feature", feat_nm},
            {"point_mm", {round3(d.point[0]), round3(d.point[1]), round3(d.point[2])}},
            {"normal", {round4(d.normal[0]), round4(d.normal[1]), round4(d.normal[2])}},
            {"area_mm2", round3(d.area_mm2)},
            {"selector", {{"select", "face"}, {"where", std::move(where)}, {"cardinality", "one"}}},
            {"message", d.message},
        });
    }
    const long long defects_rpc_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                         std::chrono::steady_clock::now() - t_drpc0)
                                         .count();
    // Explicitly free ProPartTessellation array right here — guaranteed before returning!
    live_tess.reset();

    const int sliders_needed = static_cast<int>(used_slider_dirs.size());
    const int lifters_needed = static_cast<int>(lifter_sids.size());
    const int dead_undercuts = static_cast<int>(undercut_sids.size());

    // When residual undercuts remain along main_pull, suggest up to 2 orthogonal slider directions
    // using pure in-memory BVH visibility (<2ms, 0 RPCs) for direct tooling decision support.
    J rec_sliders_json = J::array();
    if (dead_undercuts > 0) {
        double u_ax[3], v_ax[3];
        ortho_basis(main_pull, u_ax, v_ax);
        std::array<std::array<double, 3>, 4> orth_dirs = {{
            {u_ax[0], u_ax[1], u_ax[2]},
            {-u_ax[0], -u_ax[1], -u_ax[2]},
            {v_ax[0], v_ax[1], v_ax[2]},
            {-v_ax[0], -v_ax[1], -v_ax[2]},
        }};
        std::vector<size_t> uc_tris;
        for (size_t i = 0; i < ntris; ++i) {
            if (eval_mask[i] && tri_undercut[i] && undercut_sids.count(mesh->tinfo[i].surface_id))
                uc_tris.push_back(i);
        }
        if (!uc_tris.empty()) {
            std::vector<uint8_t> vis_mask(uc_tris.size(), 0);
            for (size_t ui = 0; ui < uc_tris.size(); ++ui) {
                const auto &ti = mesh->tinfo[uc_tris[ui]];
                const double p_out[3] = {ti.centroid[0] + 0.04 * ti.normal[0],
                                         ti.centroid[1] + 0.04 * ti.normal[1],
                                         ti.centroid[2] + 0.04 * ti.normal[2]};
                uint8_t mask = 0;
                for (int sd_i = 0; sd_i < 4; ++sd_i) {
                    const double *sd = orth_dirs[static_cast<size_t>(sd_i)].data();
                    if (dot3(ti.normal, sd) >= -0.015 &&
                        !bvh_any_occluding_hit(*mesh, p_out, sd, ti.normal, 0.02, 1e5,
                                               ti.surface_id, 0.06)) {
                        mask |= static_cast<uint8_t>(1u << sd_i);
                    }
                }
                vis_mask[ui] = mask;
            }
            std::vector<uint8_t> resolved_uc(uc_tris.size(), 0);
            std::array<bool, 4> used_orth = {false, false, false, false};
            for (int step = 0; step < 2; ++step) {
                int best_sd = -1;
                double best_gain = 0.2;
                for (int sd_i = 0; sd_i < 4; ++sd_i) {
                    if (used_orth[static_cast<size_t>(sd_i)])
                        continue;
                    double gain = 0.0;
                    const uint8_t bit = static_cast<uint8_t>(1u << sd_i);
                    for (size_t ui = 0; ui < uc_tris.size(); ++ui) {
                        if (!resolved_uc[ui] && (vis_mask[ui] & bit))
                            gain += mesh->tinfo[uc_tris[ui]].area;
                    }
                    if (gain > best_gain) {
                        best_gain = gain;
                        best_sd = sd_i;
                    }
                }
                if (best_sd < 0)
                    break;
                used_orth[static_cast<size_t>(best_sd)] = true;
                const auto &sd = orth_dirs[static_cast<size_t>(best_sd)];
                rec_sliders_json.push_back({round4(sd[0]), round4(sd[1]), round4(sd[2])});
                const uint8_t bit = static_cast<uint8_t>(1u << best_sd);
                for (size_t ui = 0; ui < uc_tris.size(); ++ui) {
                    if (vis_mask[ui] & bit)
                        resolved_uc[ui] = 1;
                }
            }
        }
    }

    std::string complexity_level =
        (dead_undercuts > 0 || sliders_needed >= 2 || lifters_needed >= 2 || error_count >= 4)
            ? "high"
            : ((sliders_needed > 0 || lifters_needed > 0 || error_count > 0) ? "medium" : "low");

    // 4. Optional compact mesh_scalars export (1:1 aligned with #63/#65/#66 DfmMeshScalars)
    const auto t_mesh0 = std::chrono::steady_clock::now();
    J mesh_scalars_json = nullptr;
    if (include_mesh) {
        ctx.set_stage("dfm_mesh_scalars");
        struct VKey {
            int64_t x, y, z;
            bool operator==(const VKey &o) const {
                return x == o.x && y == o.y && z == o.z;
            }
        };
        struct VKeyHash {
            size_t operator()(const VKey &k) const {
                uint64_t h = static_cast<uint64_t>(k.x) * 73856093ULL ^
                             static_cast<uint64_t>(k.y) * 19349663ULL ^
                             static_cast<uint64_t>(k.z) * 83492791ULL;
                return static_cast<size_t>(h);
            }
        };
        std::unordered_map<VKey, int, VKeyHash> vmap;
        J verts = J::array();
        J tris = J::array();
        J tnorms = J::array();
        J tdraft = J::array();
        J tthick = J::array();
        J tsteel = J::array();
        J tflags = J::array();
        J tfids = J::array();

        const size_t kMaxOutTris = 10000;
        std::vector<size_t> selected_tris;
        if (ntris <= kMaxOutTris) {
            selected_tris.resize(ntris);
            for (size_t i = 0; i < ntris; ++i)
                selected_tris[i] = i;
        } else {
            // Tier 1: Preserve 100% of non-zero defect/warning triangles (never drop critical zones!)
            std::vector<uint8_t> kept(ntris, 0);
            for (size_t i = 0; i < ntris; ++i) {
                if (tri_flags[i] != 0) {
                    kept[i] = 1;
                    selected_tris.push_back(i);
                }
            }
            // Tier 2: Fill remaining quota with per-surface stratified safe triangles (prevents mesh holes!)
            const size_t safe_budget =
                (selected_tris.size() < kMaxOutTris) ? (kMaxOutTris - selected_tris.size()) : 0;
            const size_t safe_total = ntris - selected_tris.size();
            if (safe_budget > 0 && safe_total > 0) {
                // Guarantee at least 1 largest safe triangle per surface for silhouette completeness
                size_t added_safe = 0;
                for (const auto &[sid, sm] : mesh->surfs) {
                    if (added_safe >= safe_budget)
                        break;
                    size_t best_safe = ntris;
                    double best_area = -1.0;
                    for (size_t idx : sm.tri_indices) {
                        if (!kept[idx] && mesh->tinfo[idx].area > best_area) {
                            best_area = mesh->tinfo[idx].area;
                            best_safe = idx;
                        }
                    }
                    if (best_safe < ntris) {
                        kept[best_safe] = 1;
                        selected_tris.push_back(best_safe);
                        added_safe++;
                    }
                }
                // Distribute remaining safe quota uniformly across each surface's remaining triangles
                if (added_safe < safe_budget) {
                    const size_t rem_budget = safe_budget - added_safe;
                    const size_t rem_safe = (safe_total > added_safe) ? (safe_total - added_safe) : 1;
                    const size_t stride = std::max<size_t>(1, (rem_safe + rem_budget - 1) / rem_budget);
                    for (const auto &[sid, sm] : mesh->surfs) {
                        size_t local_seen = 0;
                        for (size_t idx : sm.tri_indices) {
                            if (kept[idx])
                                continue;
                            if (local_seen % stride == 0 && added_safe < safe_budget) {
                                kept[idx] = 1;
                                selected_tris.push_back(idx);
                                added_safe++;
                            }
                            local_seen++;
                        }
                    }
                }
            }
            std::sort(selected_tris.begin(), selected_tris.end());
        }

        auto intern_vert = [&](const double v[3]) -> int {
            VKey k{static_cast<int64_t>(std::llround(v[0] * 1000.0)),
                   static_cast<int64_t>(std::llround(v[1] * 1000.0)),
                   static_cast<int64_t>(std::llround(v[2] * 1000.0))};
            auto it = vmap.find(k);
            if (it != vmap.end())
                return it->second;
            int idx = static_cast<int>(verts.size());
            vmap.emplace(k, idx);
            verts.push_back({round3(v[0]), round3(v[1]), round3(v[2])});
            return idx;
        };

        for (size_t i : selected_tris) {
            const auto &tr = mesh->triangles[i];
            const auto &ti = mesh->tinfo[i];
            int i0 = intern_vert(tr.v0);
            int i1 = intern_vert(tr.v1);
            int i2 = intern_vert(tr.v2);
            tris.push_back({i0, i1, i2});
            tnorms.push_back({round3(ti.normal[0]), round3(ti.normal[1]), round3(ti.normal[2])});
            tdraft.push_back(round3(tri_draft_deg[i]));
            tthick.push_back(tri_thick_out[i] < 0.0 ? -1.0 : round3(tri_thick_out[i]));
            tsteel.push_back(round3(tri_steel_gap[i]));
            tflags.push_back(tri_flags[i]);
            auto rf_it = mesh->resolved_surf_ids.find(ti.surface_id);
            tfids.push_back(rf_it != mesh->resolved_surf_ids.end() ? rf_it->second : ti.surface_id);
        }

        mesh_scalars_json = {
            {"vertices", std::move(verts)},
            {"triangles", std::move(tris)},
            {"tri_normals", std::move(tnorms)},
            {"tri_draft_deg", std::move(tdraft)},
            {"tri_thickness_mm", std::move(tthick)},
            {"tri_steel_gap_mm", std::move(tsteel)},
            {"tri_flags", std::move(tflags)},
            {"tri_face_ids", std::move(tfids)},
            {"bbox_min",
             {round3(mesh->global_bbox.lo[0]), round3(mesh->global_bbox.lo[1]),
              round3(mesh->global_bbox.lo[2])}},
            {"bbox_max",
             {round3(mesh->global_bbox.hi[0]), round3(mesh->global_bbox.hi[1]),
              round3(mesh->global_bbox.hi[2])}},
        };
    }
    const long long mesh_json_ms =
        include_mesh ? std::chrono::duration_cast<std::chrono::milliseconds>(
                           std::chrono::steady_clock::now() - t_mesh0)
                           .count()
                     : 0;

    const long long elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                                  std::chrono::steady_clock::now() - t_start)
                                  .count();

    J sdirs_json = J::array();
    for (const auto &sd : slider_dirs)
        sdirs_json.push_back({round4(sd[0]), round4(sd[1]), round4(sd[2])});

    J resp = {
        {"model",
         {{"name", mesh->model_name},
          {"type", "part"},
          {"state_hash", mesh->state_hash}}},
        {"verdict", verdict},
        {"elapsed_ms", elapsed},
        {"params",
         {{"main_pull_dir", {round4(main_pull[0]), round4(main_pull[1]), round4(main_pull[2])}},
          {"slider_dirs", std::move(sdirs_json)},
          {"material", material},
          {"surface_finish", surface_finish},
          {"min_draft_deg_required", min_draft_req},
          {"shutoff_min_deg_required", shutoff_min_deg},
          {"nominal_wall_mm", round3(nominal_wall_mm)},
          {"thin_wall_limit_mm", min_wall_mm},
          {"thick_hotspot_limit_mm", round3(thick_hotspot_limit)},
          {"thin_steel_limit_mm", min_steel_mm}}},
        {"stats",
         {{"surfaces_checked", mesh->surfs.size()},
          {"triangles_checked", ntris},
          {"samples_evaluated", samples_count},
          {"wall_thickness_mm",
           {{"min", min_wall_obs < 1e8 ? round3(min_wall_obs) : 0.0},
            {"median", round3(median_wall)},
            {"p95", round3(p95_wall)},
            {"max_non_core", round3(max_non_core_obs)},
            {"solid_core_samples", solid_core_samples}}},
          {"min_draft_deg", round3(min_draft_obs)},
          {"min_steel_gap_mm", round3(min_steel_obs)},
          {"shutoff_surfaces_count", shutoff_sids.size()},
          {"bvh_cache_hit", bvh_cache_hit},
          {"stage_ms",
           {{"load", load_ms},
            {"sig_scale", build_tm.sig_scale_ms},
            {"tess", build_tm.tess_ms},
            {"bvh_orient", build_tm.bvh_orient_ms},
            {"eval", eval_ms},
            {"hotspot", hotspot_ms},
            {"defects_rpc", defects_rpc_ms},
            {"mesh_json", mesh_json_ms}}}}},
        {"mold_complexity_estimate",
         {{"sliders_needed", sliders_needed},
          {"lifters_needed", lifters_needed},
          {"dead_undercut_faces", dead_undercuts},
          {"zero_or_low_draft_faces", low_draft_sids.size()},
          {"shutoff_violations", shutoff_fail_sids.size()},
          {"thin_wall_zones", thin_wall_sids.size()},
          {"thick_hotspot_zones", hotspot_sids.size()},
          {"thin_steel_zones", thin_steel_sids.size()},
          {"recommended_slider_dirs", rec_sliders_json},
          {"complexity_level", complexity_level}}},
        {"recommended_slider_dirs", rec_sliders_json},
        {"defects", std::move(defects_json)},
    };
    if (req.contains("interference_allowlist") && req["interference_allowlist"].is_array())
        resp["params"]["interference_allowlist"] = req["interference_allowlist"];
    if (include_mesh)
        resp["mesh_scalars"] = std::move(mesh_scalars_json);

    return ctx.ok(std::move(resp));
}

// ============================================================================
// Command: v2_dfm_optimize_pull
// Single ProPartTessellate + local FlatBvh (<150ms budget): evaluates 6 orthogonal
// axes (+ optional custom candidate_dirs) + 1~2 orthogonal slider combinations and
// ranks optimal main mold pull directions.
// ============================================================================
J handle_v2_dfm_optimize_pull(JobContext &ctx, const J &req) {
    namespace fs = std::filesystem;
    const auto t_start = std::chrono::steady_clock::now();

    const std::string target = req.value("target", "");
    if (target.empty())
        return ctx.err("VALIDATION_ERROR", "target is required for v2_dfm_optimize_pull");

    ctx.set_stage("dfm_opt_load");
    ProMdl mdl = nullptr;
    bool loaded_by_daemon = false;
    std::string lmsg;
    ProError lerr = ctx.session.resolve_or_load_model(target, mdl, loaded_by_daemon, lmsg);
    if ((lerr != PRO_TK_NO_ERROR || !mdl) && req.contains("work_dir") &&
        req["work_dir"].is_string() && !req["work_dir"].get<std::string>().empty()) {
        fs::path tp(wide(target));
        if (!tp.is_absolute()) {
            fs::path wd(wide(req["work_dir"].get<std::string>()));
            std::wstring cand = DaemonSessionState::resolve_disk_file((wd / tp).wstring());
            if (!cand.empty())
                lerr = ctx.session.resolve_or_load_model(utf8(cand), mdl, loaded_by_daemon, lmsg);
        }
    }
    if (lerr != PRO_TK_NO_ERROR || !mdl)
        return ctx.err("VALIDATION_ERROR", lmsg, "dfm_opt_load", static_cast<int>(lerr));

    ProMdlType mt = PRO_MDL_PART;
    ProMdlTypeGet(mdl, &mt);
    if (mt != PRO_MDL_PART)
        return ctx.err("VALIDATION_ERROR", "v2_dfm_optimize_pull requires a solid part (.prt).",
                       "dfm_opt_load");

    const std::string surface_finish = req.value("surface_finish", "spark_erode");
    const double min_draft_req = surface_finish_min_draft_deg(surface_finish);
    const int max_sliders = std::max(0, std::min(2, req.value("max_sliders", 2)));

    struct CandidatePull {
        std::string label;
        double dir[3];
        int priority = 0; // higher prefers +Z > -Z > +Y > -Y > +X > -X on tie
    };
    std::vector<CandidatePull> candidates;
    auto push_candidate = [&](const std::string &lbl, const double raw[3], int prio) {
        double d[3] = {raw[0], raw[1], raw[2]};
        if (!normalize3(d))
            return;
        for (const auto &ex : candidates) {
            if (dot3(ex.dir, d) > 0.9995)
                return;
        }
        candidates.push_back({lbl, {d[0], d[1], d[2]}, prio});
    };

    if (req.contains("candidate_dirs") && req["candidate_dirs"].is_array() &&
        !req["candidate_dirs"].empty()) {
        int idx = 0;
        for (const auto &cd : req["candidate_dirs"]) {
            if (!cd.is_array() || cd.size() != 3)
                continue;
            double v[3] = {cd[0].get<double>(), cd[1].get<double>(), cd[2].get<double>()};
            std::string lbl = "custom_" + std::to_string(++idx);
            if (std::fabs(v[2] - 1.0) < 1e-4 && std::fabs(v[0]) < 1e-4 && std::fabs(v[1]) < 1e-4)
                lbl = "+Z";
            else if (std::fabs(v[2] + 1.0) < 1e-4 && std::fabs(v[0]) < 1e-4 && std::fabs(v[1]) < 1e-4)
                lbl = "-Z";
            else if (std::fabs(v[1] - 1.0) < 1e-4 && std::fabs(v[0]) < 1e-4 && std::fabs(v[2]) < 1e-4)
                lbl = "+Y";
            else if (std::fabs(v[1] + 1.0) < 1e-4 && std::fabs(v[0]) < 1e-4 && std::fabs(v[2]) < 1e-4)
                lbl = "-Y";
            else if (std::fabs(v[0] - 1.0) < 1e-4 && std::fabs(v[1]) < 1e-4 && std::fabs(v[2]) < 1e-4)
                lbl = "+X";
            else if (std::fabs(v[0] + 1.0) < 1e-4 && std::fabs(v[1]) < 1e-4 && std::fabs(v[2]) < 1e-4)
                lbl = "-X";
            push_candidate(lbl, v, 0);
        }
    }
    if (candidates.empty()) {
        const double d_pz[3] = {0.0, 0.0, 1.0};
        const double d_nz[3] = {0.0, 0.0, -1.0};
        const double d_py[3] = {0.0, 1.0, 0.0};
        const double d_ny[3] = {0.0, -1.0, 0.0};
        const double d_px[3] = {1.0, 0.0, 0.0};
        const double d_nx[3] = {-1.0, 0.0, 0.0};
        push_candidate("+Z", d_pz, 6);
        push_candidate("-Z", d_nz, 5);
        push_candidate("+Y", d_py, 4);
        push_candidate("-Y", d_ny, 3);
        push_candidate("+X", d_px, 2);
        push_candidate("-X", d_nx, 1);
    }

    ctx.set_stage("dfm_opt_bvh");
    bool bvh_cache_hit = false;
    auto mesh = get_or_build_dfm_mesh(ctx.session, mdl, bvh_cache_hit);
    if (!mesh || mesh->triangles.empty()) {
        const ProError te = mesh ? mesh->last_tess_error : PRO_TK_GENERAL_ERROR;
        return ctx.err("REGEN_FAILED",
                       "Part has no tessellated solid geometry for pull direction optimization (ProPartTessellate ProError=" +
                           std::to_string(static_cast<int>(te)) + ").",
                       "dfm_opt_bvh", static_cast<int>(te));
    }

    ctx.set_stage("dfm_opt_eval");
    const size_t ntris = mesh->triangles.size();
    const size_t kMaxOptSamples = 900;
    struct OptSample {
        size_t tri_idx = 0;
        double weight_area = 0.0;
        int surface_id = -1;
        bool is_inner = false;
    };
    std::vector<OptSample> samples;
    double total_surface_area = 0.0;
    for (const auto &[sid, sm] : mesh->surfs)
        total_surface_area += sm.area_mm2;
    if (total_surface_area < 1e-6)
        total_surface_area = 1.0;

    if (ntris <= kMaxOptSamples) {
        samples.reserve(ntris);
        for (const auto &[sid, sm] : mesh->surfs) {
            for (size_t idx : sm.tri_indices) {
                if (mesh->tinfo[idx].area < 1e-6)
                    continue;
                samples.push_back({idx, mesh->tinfo[idx].area, sid, sm.is_inner});
            }
        }
    } else {
        const size_t stride = (ntris + kMaxOptSamples - 1) / kMaxOptSamples;
        samples.reserve(kMaxOptSamples + mesh->surfs.size());
        for (const auto &[sid, sm] : mesh->surfs) {
            if (sm.tri_indices.empty())
                continue;
            size_t best_ti = sm.tri_indices[0];
            for (size_t idx : sm.tri_indices)
                if (mesh->tinfo[idx].area > mesh->tinfo[best_ti].area)
                    best_ti = idx;
            std::vector<size_t> picked;
            picked.push_back(best_ti);
            for (size_t k = 0; k < sm.tri_indices.size(); k += stride) {
                size_t idx = sm.tri_indices[k];
                if (idx != best_ti && mesh->tinfo[idx].area >= 1e-6)
                    picked.push_back(idx);
            }
            double picked_area = 0.0;
            for (size_t idx : picked)
                picked_area += mesh->tinfo[idx].area;
            const double scale_w =
                (picked_area > 1e-9 && sm.area_mm2 > 0.0) ? (sm.area_mm2 / picked_area) : 1.0;
            for (size_t idx : picked)
                samples.push_back({idx, mesh->tinfo[idx].area * scale_w, sid, sm.is_inner});
        }
    }

    struct PullEvalResult {
        std::string axis_label;
        double dir[3] = {0, 0, 1};
        int priority = 0;
        double score = 0.0;
        double undercut_area_mm2 = 0.0;
        int undercut_faces = 0;
        double residual_undercut_area_mm2 = 0.0;
        int residual_undercut_faces = 0;
        double low_draft_area_mm2 = 0.0;
        int low_draft_faces = 0;
        double projected_area_mm2 = 0.0;
        int estimated_sliders = 0;
        int estimated_lifters = 0;
        std::vector<std::array<double, 3>> rec_slider_dirs;
    };

    std::vector<PullEvalResult> results;
    results.reserve(candidates.size());

    for (const auto &cand : candidates) {
        PullEvalResult r;
        r.axis_label = cand.label;
        r.dir[0] = cand.dir[0];
        r.dir[1] = cand.dir[1];
        r.dir[2] = cand.dir[2];
        r.priority = cand.priority;
        double pull_neg[3] = {-r.dir[0], -r.dir[1], -r.dir[2]};

        std::vector<size_t> undercut_sample_indices;
        std::unordered_set<int> undercut_sids;
        std::unordered_set<int> low_draft_sids;
        double proj_sum = 0.0;

        for (size_t si = 0; si < samples.size(); ++si) {
            const auto &sp = samples[si];
            const auto &ti = mesh->tinfo[sp.tri_idx];
            const double dp = dot3(ti.normal, r.dir);
            const double abs_dp = std::min(1.0, std::fabs(dp));
            proj_sum += sp.weight_area * abs_dp;

            const double p_out[3] = {ti.centroid[0] + 0.04 * ti.normal[0],
                                     ti.centroid[1] + 0.04 * ti.normal[1],
                                     ti.centroid[2] + 0.04 * ti.normal[2]};
            const bool vis_cav =
                (dp >= -0.015) &&
                !bvh_any_occluding_hit(*mesh, p_out, r.dir, ti.normal, 0.02, 1e5, ti.surface_id,
                                       0.06);
            const bool vis_core =
                (dp <= 0.015) &&
                !bvh_any_occluding_hit(*mesh, p_out, pull_neg, ti.normal, 0.02, 1e5, ti.surface_id,
                                       0.06);
            if (!vis_cav && !vis_core) {
                r.undercut_area_mm2 += sp.weight_area;
                undercut_sids.insert(sp.surface_id);
                undercut_sample_indices.push_back(si);
            } else {
                const double draft_deg = std::asin(abs_dp) * kRadToDeg;
                if (draft_deg < 45.0 && draft_deg < min_draft_req - 0.05) {
                    r.low_draft_area_mm2 += sp.weight_area;
                    low_draft_sids.insert(sp.surface_id);
                }
            }
        }
        r.projected_area_mm2 = 0.5 * proj_sum;
        r.undercut_faces = static_cast<int>(undercut_sids.size());
        r.low_draft_faces = static_cast<int>(low_draft_sids.size());

        // Evaluate up to max_sliders orthogonal slider directions to relieve external undercuts
        std::vector<uint8_t> resolved(undercut_sample_indices.size(), 0);
        if (max_sliders > 0 && !undercut_sample_indices.empty()) {
            double u_ax[3], v_ax[3];
            ortho_basis(r.dir, u_ax, v_ax);
            std::array<std::array<double, 3>, 4> orth_dirs = {{
                {u_ax[0], u_ax[1], u_ax[2]},
                {-u_ax[0], -u_ax[1], -u_ax[2]},
                {v_ax[0], v_ax[1], v_ax[2]},
                {-v_ax[0], -v_ax[1], -v_ax[2]},
            }};
            // Precompute visibility mask of each undercut sample for the 4 orthogonal sliders
            std::vector<uint8_t> vis_mask(undercut_sample_indices.size(), 0);
            for (size_t ui = 0; ui < undercut_sample_indices.size(); ++ui) {
                const auto &sp = samples[undercut_sample_indices[ui]];
                const auto &ti = mesh->tinfo[sp.tri_idx];
                const double p_out[3] = {ti.centroid[0] + 0.04 * ti.normal[0],
                                         ti.centroid[1] + 0.04 * ti.normal[1],
                                         ti.centroid[2] + 0.04 * ti.normal[2]};
                uint8_t mask = 0;
                for (int sd_i = 0; sd_i < 4; ++sd_i) {
                    const double *sd = orth_dirs[static_cast<size_t>(sd_i)].data();
                    if (dot3(ti.normal, sd) >= -0.015 &&
                        !bvh_any_occluding_hit(*mesh, p_out, sd, ti.normal, 0.02, 1e5,
                                               ti.surface_id, 0.06)) {
                        mask |= static_cast<uint8_t>(1u << sd_i);
                    }
                }
                vis_mask[ui] = mask;
            }

            std::array<bool, 4> used_sd = {false, false, false, false};
            for (int step = 0; step < max_sliders; ++step) {
                int best_sd = -1;
                double best_gain = 0.5; // require meaningful >= 0.5 mm2 relief (filters micro noise)
                for (int sd_i = 0; sd_i < 4; ++sd_i) {
                    if (used_sd[static_cast<size_t>(sd_i)])
                        continue;
                    double gain = 0.0;
                    const uint8_t bit = static_cast<uint8_t>(1u << sd_i);
                    for (size_t ui = 0; ui < undercut_sample_indices.size(); ++ui) {
                        if (!resolved[ui] && (vis_mask[ui] & bit))
                            gain += samples[undercut_sample_indices[ui]].weight_area;
                    }
                    if (gain > best_gain) {
                        best_gain = gain;
                        best_sd = sd_i;
                    }
                }
                if (best_sd < 0)
                    break;
                used_sd[static_cast<size_t>(best_sd)] = true;
                r.rec_slider_dirs.push_back(orth_dirs[static_cast<size_t>(best_sd)]);
                const uint8_t bit = static_cast<uint8_t>(1u << best_sd);
                for (size_t ui = 0; ui < undercut_sample_indices.size(); ++ui) {
                    if (vis_mask[ui] & bit)
                        resolved[ui] = 1;
                }
            }
        }

        std::unordered_set<int> res_sids, lifter_sids;
        for (size_t ui = 0; ui < undercut_sample_indices.size(); ++ui) {
            if (resolved[ui])
                continue;
            const auto &sp = samples[undercut_sample_indices[ui]];
            r.residual_undercut_area_mm2 += sp.weight_area;
            res_sids.insert(sp.surface_id);
            if (sp.is_inner)
                lifter_sids.insert(sp.surface_id);
        }
        r.residual_undercut_faces = static_cast<int>(res_sids.size());
        r.estimated_sliders = static_cast<int>(r.rec_slider_dirs.size());
        r.estimated_lifters = static_cast<int>(lifter_sids.size());

        const double res_ratio = r.residual_undercut_area_mm2 / total_surface_area;
        const double raw_ratio = r.undercut_area_mm2 / total_surface_area;
        const double ld_ratio = r.low_draft_area_mm2 / total_surface_area;
        const double proj_bonus = 8.0 * std::min(0.5, r.projected_area_mm2 / total_surface_area);
        r.score = 100.0 - 180.0 * res_ratio - 40.0 * raw_ratio -
                  12.0 * static_cast<double>(r.estimated_sliders) -
                  18.0 * static_cast<double>(r.estimated_lifters) - 25.0 * ld_ratio + proj_bonus;
        results.push_back(std::move(r));
    }

    std::sort(results.begin(), results.end(), [](const PullEvalResult &a, const PullEvalResult &b) {
        if (std::fabs(a.score - b.score) > 1e-4)
            return a.score > b.score;
        if (std::fabs(a.residual_undercut_area_mm2 - b.residual_undercut_area_mm2) > 1e-3)
            return a.residual_undercut_area_mm2 < b.residual_undercut_area_mm2;
        if (a.estimated_sliders != b.estimated_sliders)
            return a.estimated_sliders < b.estimated_sliders;
        if (std::fabs(a.undercut_area_mm2 - b.undercut_area_mm2) > 1e-3)
            return a.undercut_area_mm2 < b.undercut_area_mm2;
        return a.priority > b.priority;
    });

    const int top_k = std::max(1, std::min(static_cast<int>(results.size()),
                                           req.value("top_k", static_cast<int>(results.size()))));
    J rankings = J::array();
    for (int i = 0; i < top_k; ++i) {
        const auto &r = results[static_cast<size_t>(i)];
        J sdirs = J::array();
        for (const auto &sd : r.rec_slider_dirs)
            sdirs.push_back({round4(sd[0]), round4(sd[1]), round4(sd[2])});
        rankings.push_back({
            {"rank", i + 1},
            {"axis_label", r.axis_label},
            {"label", r.axis_label},
            {"pull_dir", {round4(r.dir[0]), round4(r.dir[1]), round4(r.dir[2])}},
            {"score", round3(r.score)},
            {"undercut_area_mm2", round3(r.undercut_area_mm2)},
            {"undercut_faces", r.undercut_faces},
            {"residual_undercut_area_mm2", round3(r.residual_undercut_area_mm2)},
            {"residual_undercut_faces", r.residual_undercut_faces},
            {"low_draft_area_mm2", round3(r.low_draft_area_mm2)},
            {"low_draft_faces", r.low_draft_faces},
            {"projected_area_mm2", round3(r.projected_area_mm2)},
            {"estimated_sliders", r.estimated_sliders},
            {"estimated_lifters", r.estimated_lifters},
            {"recommended_slider_dirs", std::move(sdirs)},
        });
    }

    const auto &best = results.front();
    J best_sdirs = J::array();
    for (const auto &sd : best.rec_slider_dirs)
        best_sdirs.push_back({round4(sd[0]), round4(sd[1]), round4(sd[2])});
    J best_pull_arr = {round4(best.dir[0]), round4(best.dir[1]), round4(best.dir[2])};

    const long long elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                                  std::chrono::steady_clock::now() - t_start)
                                  .count();
    J resp = {
        {"target", req.value("target", mesh->model_name)},
        {"model",
         {{"name", mesh->model_name},
          {"type", "part"},
          {"state_hash", mesh->state_hash}}},
        {"elapsed_ms", elapsed},
        {"bvh_cache_hit", bvh_cache_hit},
        {"samples_evaluated", samples.size()},
        {"surface_finish", surface_finish},
        {"min_draft_deg_required", min_draft_req},
        {"max_sliders", max_sliders},
        {"recommended_pull_dir", best_pull_arr},
        {"best_pull_dir", std::move(best_pull_arr)},
        {"best_axis_label", best.axis_label},
        {"best_slider_dirs", best_sdirs},
        {"recommended_slider_dirs", std::move(best_sdirs)},
        {"best_score", round3(best.score)},
        {"candidates", rankings},
        {"rankings", std::move(rankings)},
    };
    return ctx.ok(std::move(resp));
}

// ============================================================================
// Command: v2_batch_dfm (single-IPC batch DFM sharing tessellation + FlatBvh)
// ============================================================================
J handle_v2_batch_dfm(JobContext &ctx, const J &req) {
    const auto t_batch0 = std::chrono::steady_clock::now();
    J items = J::array();
    if (req.contains("items") && req["items"].is_array() && !req["items"].empty()) {
        items = req["items"];
    } else if (req.contains("targets") && req["targets"].is_array() && !req["targets"].empty()) {
        for (const auto &t : req["targets"]) {
            if (t.is_string())
                items.push_back(J{{"target", t.get<std::string>()}});
            else if (t.is_object())
                items.push_back(t);
        }
    }
    if (items.empty()) {
        return ctx.err("VALIDATION_ERROR",
                       "items or targets must be a non-empty array for v2_batch_dfm.",
                       "batch_dfm_preflight");
    }

    const bool stop_on_error = req.value("stop_on_error", false);
    const std::string default_work_dir =
        req.value("work_dir", req.value("default_work_dir", std::string()));
    const bool default_auto_opt =
        req.value("auto_optimize_pull", req.value("optimize_pull_dir", false));
    const bool default_apply_sliders = req.value("apply_recommended_sliders", false);
    const int default_max_sliders = req.value("max_sliders", 2);
    const bool default_include_mesh =
        req.value("include_mesh_scalars", req.value("generate_heatmap_mesh", false));
    static const char *kInheritableKeys[] = {
        "main_pull_dir", "slider_dirs", "nominal_wall_mm", "min_wall_mm", "max_wall_ratio",
        "min_steel_mm",  "max_slot_aspect_ratio", "surface_finish", "material",
        "shutoff_check", "shutoff_min_deg", "max_defects",
    };

    J results = J::array();
    int succeeded = 0;
    int failed = 0;
    int pass_count = 0;
    int warn_count = 0;
    int fail_count = 0;
    bool stopped_early = false;

    for (size_t idx = 0; idx < items.size(); ++idx) {
        const auto t_item0 = std::chrono::steady_clock::now();
        ctx.set_stage("batch_dfm_" + std::to_string(idx), static_cast<int>(idx));
        const J &raw_item = items[idx];
        if (!raw_item.is_object()) {
            ++failed;
            results.push_back({
                {"index", static_cast<int>(idx)},
                {"target", ""},
                {"ok", false},
                {"elapsed_ms", 0},
                {"error", {{"code", "VALIDATION_ERROR"}, {"message", "Batch DFM item must be an object."}}},
            });
            if (stop_on_error) {
                stopped_early = (idx + 1 < items.size());
                break;
            }
            continue;
        }

        J audit_req = raw_item;
        if (!default_work_dir.empty() &&
            (!audit_req.contains("work_dir") || !audit_req["work_dir"].is_string() ||
             audit_req["work_dir"].get<std::string>().empty())) {
            audit_req["work_dir"] = default_work_dir;
        }
        for (const char *k : kInheritableKeys) {
            if (!audit_req.contains(k) && req.contains(k))
                audit_req[k] = req[k];
        }
        if (!audit_req.contains("include_mesh_scalars")) {
            if (audit_req.contains("generate_heatmap_mesh") &&
                audit_req["generate_heatmap_mesh"].is_boolean()) {
                audit_req["include_mesh_scalars"] = audit_req["generate_heatmap_mesh"];
            } else {
                audit_req["include_mesh_scalars"] = default_include_mesh;
            }
        }

        const bool has_explicit_pull = raw_item.contains("main_pull_dir") &&
                                       raw_item["main_pull_dir"].is_array() &&
                                       raw_item["main_pull_dir"].size() == 3;
        const bool has_explicit_sliders = raw_item.contains("slider_dirs") &&
                                          raw_item["slider_dirs"].is_array() &&
                                          !raw_item["slider_dirs"].empty();
        const bool want_opt = raw_item.value(
            "auto_optimize_pull", raw_item.value("optimize_pull_dir", default_auto_opt));
        const bool apply_rec_sliders =
            raw_item.value("apply_recommended_sliders", default_apply_sliders);

        J pull_opt_data = nullptr;
        bool opt_ran = false;
        if (want_opt) {
            J opt_req = {
                {"target", audit_req.value("target", std::string())},
                {"surface_finish", audit_req.value("surface_finish", std::string("spark_erode"))},
                {"max_sliders", raw_item.value("max_sliders", default_max_sliders)},
            };
            if (audit_req.contains("work_dir"))
                opt_req["work_dir"] = audit_req["work_dir"];
            if (raw_item.contains("candidate_dirs") && raw_item["candidate_dirs"].is_array())
                opt_req["candidate_dirs"] = raw_item["candidate_dirs"];
            J opt_resp = handle_v2_dfm_optimize_pull(ctx, opt_req);
            if (opt_resp.value("ok", false) && opt_resp.contains("data") &&
                opt_resp["data"].is_object()) {
                opt_ran = true;
                pull_opt_data = opt_resp["data"];
                if (!has_explicit_pull && pull_opt_data.contains("recommended_pull_dir") &&
                    pull_opt_data["recommended_pull_dir"].is_array() &&
                    pull_opt_data["recommended_pull_dir"].size() == 3) {
                    audit_req["main_pull_dir"] = pull_opt_data["recommended_pull_dir"];
                }
                if (apply_rec_sliders && !has_explicit_sliders &&
                    pull_opt_data.contains("recommended_slider_dirs") &&
                    pull_opt_data["recommended_slider_dirs"].is_array() &&
                    !pull_opt_data["recommended_slider_dirs"].empty()) {
                    audit_req["slider_dirs"] = pull_opt_data["recommended_slider_dirs"];
                }
            }
        }

        // Audit immediately reuses the cached tessellation + FlatBvh built by optimize_pull (0 RPCs!)
        J audit_resp = handle_v2_dfm_audit(ctx, audit_req);
        const long long item_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                      std::chrono::steady_clock::now() - t_item0)
                                      .count();
        const bool item_ok = audit_resp.value("ok", false);
        J entry = {
            {"index", static_cast<int>(idx)},
            {"target", audit_req.value("target", std::string())},
            {"ok", item_ok},
            {"elapsed_ms", item_ms},
        };
        if (opt_ran)
            entry["pull_opt"] = std::move(pull_opt_data);
        if (item_ok) {
            ++succeeded;
            J d = audit_resp.contains("data") ? audit_resp["data"] : J::object();
            const std::string verdict = d.value("verdict", std::string());
            if (verdict == "PASS")
                ++pass_count;
            else if (verdict == "WARN")
                ++warn_count;
            else if (verdict == "FAIL")
                ++fail_count;
            entry["data"] = std::move(d);
        } else {
            ++failed;
            entry["error"] = audit_resp.contains("error")
                                 ? audit_resp["error"]
                                 : J{{"code", "UNKNOWN"}, {"message", "Batch DFM item failed."}};
        }
        results.push_back(std::move(entry));
        if (!item_ok && stop_on_error) {
            stopped_early = (idx + 1 < items.size());
            break;
        }
    }

    const long long total_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                   std::chrono::steady_clock::now() - t_batch0)
                                   .count();
    return ctx.ok({
        {"total", static_cast<int>(items.size())},
        {"succeeded", succeeded},
        {"failed", failed},
        {"stopped_early", stopped_early},
        {"pass_count", pass_count},
        {"warn_count", warn_count},
        {"fail_count", fail_count},
        {"elapsed_ms", total_ms},
        {"results", std::move(results)},
    });
}

void invalidate_dfm_cache(ProMdl mdl) {
    if (!mdl)
        return;
    g_dfm_cache.erase(
        std::remove_if(g_dfm_cache.begin(), g_dfm_cache.end(),
                       [mdl](const std::shared_ptr<DfmMeshCacheEntry> &e) {
                           return !e || e->mdl == mdl;
                       }),
        g_dfm_cache.end());
}

void clear_all_dfm_cache() {
    g_dfm_cache.clear();
}

} // namespace creov2
