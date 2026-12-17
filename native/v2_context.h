#pragma once
// v2_context.h - Stack-isolated JobContext, RAII work-dir guard, daemon_loaded_models LRU (cap 8),
// ModelTopologyCache (ProPartTessellate + flat AABB/BVH), CtrlProbeState, and L1 fast summary/fingerprint.

#include "worker_core.h"
#include "feat_types_generated.inc"
#include "inspection_units.h"
#include <ProPart.h>
#include <ProSurface.h>
#include <ProEdge.h>
#include <ProGeomitem.h>
#include <ProGeomitemdata.h>
#include <ProSurfacedata.h>
#include <ProCurvedata.h>
#include <ProSolid.h>
#include <ProSolidBody.h>
#include <ProWindows.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <mutex>
#include <sstream>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace creov2 {

// Implemented in v2_dfm.cpp to prevent stale handle reuse / memory leak on erase.
void invalidate_dfm_cache(ProMdl mdl);
void clear_all_dfm_cache();

// Resolve a Creo template path without hardcoding drive letters:
// 1) explicit_path if provided & exists
// 2) env CREO_ROOT / CREO_ROOT
// 3) config.json ("creo_root") next to worker's parent project root
// 4) standard PTC/Creo installation locations
inline std::wstring resolve_creo_template_path(const std::vector<std::wstring> &filenames,
                                               const std::string &explicit_path = "") {
    namespace fs = std::filesystem;
    std::error_code ec;
    if (!explicit_path.empty()) {
        std::wstring ep = wide(explicit_path);
        if (fs::is_regular_file(ep, ec))
            return ep;
    }

    std::vector<fs::path> roots;
    auto push_env_root = [&](const char *var_name) {
        char *val = nullptr;
        size_t len = 0;
        if (_dupenv_s(&val, &len, var_name) == 0 && val && *val) {
            roots.emplace_back(wide(std::string(val)));
        }
        if (val)
            free(val);
    };
    push_env_root("CREO_ROOT");
    push_env_root("CREO_ROOT");

    // Check config.json in repository root (parent of build/creo_worker.exe)
    wchar_t exe_buf[MAX_PATH] = {};
    if (GetModuleFileNameW(nullptr, exe_buf, MAX_PATH) > 0) {
        fs::path repo_root = fs::path(exe_buf).parent_path().parent_path();
        fs::path cfg_p = repo_root / L"config.json";
        if (fs::is_regular_file(cfg_p, ec)) {
            try {
                std::ifstream in(cfg_p);
                J cfg;
                in >> cfg;
                if (cfg.contains("creo_root") && cfg["creo_root"].is_string() &&
                    !cfg["creo_root"].get<std::string>().empty()) {
                    roots.emplace_back(wide(cfg["creo_root"].get<std::string>()));
                }
            } catch (...) {
            }
        }
    }

    // Fallback discovery of common Creo installations
    const wchar_t *common_roots[] = {
        L"F:\\creo12\\Creo 12.4.0.0",
        L"C:\\Program Files\\PTC\\Creo 12.4.0.0",
        L"C:\\Program Files\\PTC\\Creo 12.0.0.0",
        L"C:\\Program Files\\PTC\\Creo 11.0.0.0",
        L"C:\\Program Files\\PTC\\Creo 10.0.0.0",
    };
    for (const wchar_t *cr : common_roots)
        roots.emplace_back(cr);

    // Also scan C:\Program Files\PTC for any Creo* folder
    fs::path ptc_dir(L"C:\\Program Files\\PTC");
    if (fs::is_directory(ptc_dir, ec)) {
        for (const auto &ent : fs::directory_iterator(ptc_dir, ec)) {
            if (ent.is_directory(ec)) {
                std::wstring fn = ent.path().filename().wstring();
                if (fn.rfind(L"Creo", 0) == 0 || fn.rfind(L"creo", 0) == 0)
                    roots.push_back(ent.path());
            }
        }
    }

    for (const auto &root : roots) {
        fs::path tmpl_dir = root / L"Common Files" / L"templates";
        if (!fs::is_directory(tmpl_dir, ec))
            continue;
        for (const auto &fname : filenames) {
            fs::path cand = tmpl_dir / fname;
            if (fs::is_regular_file(cand, ec))
                return cand.wstring();
        }
    }
    return L"";
}

// ============================================================================
// Ctrl-probe shared health state (read lock-free/fast by Ctrl-probe control thread)
// ============================================================================
struct CtrlProbeState {
    std::mutex mu;
    DWORD pid = 0;
    std::string connect_id;
    std::string session_fingerprint;
    int creo_release_numeric = 0;
    bool gui_available = false;
    bool creo_alive = true;

    std::string state = "idle"; // "idle" | "busy"
    std::string current_cmd;
    std::string stage;
    int op_index = -1;
    ULONGLONG busy_since_tick = 0;
    ULONGLONG started_tick = 0;

    void mark_busy(const std::string &cmd, const std::string &st = "starting", int op_idx = -1) {
        std::lock_guard<std::mutex> lk(mu);
        state = "busy";
        current_cmd = cmd;
        stage = st;
        op_index = op_idx;
        busy_since_tick = GetTickCount64();
    }

    void update_stage(const std::string &st, int op_idx = -1) {
        std::lock_guard<std::mutex> lk(mu);
        stage = st;
        if (op_idx >= 0)
            op_index = op_idx;
    }

    void mark_idle() {
        std::lock_guard<std::mutex> lk(mu);
        state = "idle";
        current_cmd.clear();
        stage.clear();
        op_index = -1;
        busy_since_tick = 0;
    }

    J snapshot() {
        std::lock_guard<std::mutex> lk(mu);
        ULONGLONG now = GetTickCount64();
        ULONGLONG elapsed = (state == "busy" && busy_since_tick > 0 && now >= busy_since_tick)
                                ? (now - busy_since_tick)
                                : 0;
        return J{
            {"ok", true},
            {"state", state},
            {"cmd", current_cmd},
            {"stage", stage},
            {"op_index", op_index},
            {"elapsed_ms", elapsed},
            {"uptime_ms", (started_tick > 0 && now >= started_tick) ? (now - started_tick) : 0},
            {"pid", pid},
            {"creo_alive", creo_alive},
            {"gui_available", gui_available},
            {"creo_release_numeric", creo_release_numeric},
            {"connect_id", connect_id},
            {"session_fingerprint", session_fingerprint},
        };
    }
};

// ============================================================================
// RAII working-directory guard for ProDirectoryCurrentGet/Change
// ============================================================================
class ScopedWorkDir {
  public:
    ScopedWorkDir() = default;
    explicit ScopedWorkDir(const std::wstring &target_dir) {
        change_to(target_dir);
    }
    ScopedWorkDir(const ScopedWorkDir &) = delete;
    ScopedWorkDir &operator=(const ScopedWorkDir &) = delete;

    bool change_to(const std::wstring &target_dir) {
        if (target_dir.empty())
            return true;
        ProPath cur = {};
        if (ProDirectoryCurrentGet(cur) == PRO_TK_NO_ERROR) {
            std::wstring cur_s(cur);
            while (!cur_s.empty() && (cur_s.back() == L'\\' || cur_s.back() == L'/'))
                cur_s.pop_back();
            std::wstring tgt_s = target_dir;
            while (!tgt_s.empty() && (tgt_s.back() == L'\\' || tgt_s.back() == L'/'))
                tgt_s.pop_back();
            if (_wcsicmp(cur_s.c_str(), tgt_s.c_str()) == 0)
                return true; // Already in target directory, skip expensive ProDirectoryChange
            if (!saved_) {
                original_ = cur;
                saved_ = true;
            }
        }
        ProPath dest = {};
        if (target_dir.size() >= PRO_PATH_SIZE)
            return false;
        wcscpy_s(dest, PRO_PATH_SIZE, target_dir.c_str());
        return ProDirectoryChange(dest) == PRO_TK_NO_ERROR;
    }

    void restore() {
        if (saved_ && !original_.empty()) {
            ProPath orig = {};
            wcscpy_s(orig, PRO_PATH_SIZE, original_.c_str());
            ProDirectoryChange(orig);
            saved_ = false;
        }
    }

    ~ScopedWorkDir() {
        restore();
    }

  private:
    std::wstring original_;
    bool saved_ = false;
};

// ============================================================================
// Flat AABB + BVH topology cache structures (in-memory only, 0 KB disk write)
// ============================================================================
struct Aabb3 {
    double lo[3] = {1e30, 1e30, 1e30};
    double hi[3] = {-1e30, -1e30, -1e30};

    void expand(double x, double y, double z) {
        if (x < lo[0]) lo[0] = x;
        if (y < lo[1]) lo[1] = y;
        if (z < lo[2]) lo[2] = z;
        if (x > hi[0]) hi[0] = x;
        if (y > hi[1]) hi[1] = y;
        if (z > hi[2]) hi[2] = z;
    }
    void expand(const Aabb3 &o) {
        for (int i = 0; i < 3; ++i) {
            if (o.lo[i] < lo[i]) lo[i] = o.lo[i];
            if (o.hi[i] > hi[i]) hi[i] = o.hi[i];
        }
    }
    bool valid() const {
        return lo[0] <= hi[0] && lo[1] <= hi[1] && lo[2] <= hi[2];
    }
    double dist_sq_to_point(double x, double y, double z) const {
        double p[3] = {x, y, z};
        double d2 = 0.0;
        for (int i = 0; i < 3; ++i) {
            if (p[i] < lo[i]) {
                double d = lo[i] - p[i];
                d2 += d * d;
            } else if (p[i] > hi[i]) {
                double d = p[i] - hi[i];
                d2 += d * d;
            }
        }
        return d2;
    }
    double center(int axis) const {
        return 0.5 * (lo[axis] + hi[axis]);
    }
};

struct BvhNode {
    Aabb3 box;
    int left = -1;
    int right = -1;
    int start = 0; // index into item_indices when leaf
    int count = 0; // > 0 means leaf
};

struct FlatBvh {
    std::vector<BvhNode> nodes;
    std::vector<int> item_indices;

    void clear() {
        nodes.clear();
        item_indices.clear();
    }

    bool empty() const {
        return nodes.empty();
    }

    void build(const std::vector<Aabb3> &boxes) {
        clear();
        if (boxes.empty())
            return;
        item_indices.resize(boxes.size());
        for (size_t i = 0; i < boxes.size(); ++i)
            item_indices[i] = static_cast<int>(i);
        nodes.reserve(boxes.size() * 2);
        build_recursive(boxes, 0, static_cast<int>(boxes.size()));
    }

    // Return up to k indices with smallest AABB distance to point (x, y, z).
    std::vector<int> query_nearest_k(const std::vector<Aabb3> &boxes, double x, double y, double z,
                                     int k = 16) const {
        if (nodes.empty() || k <= 0)
            return {};
        struct HeapItem {
            double d2;
            int idx;
            bool operator<(const HeapItem &o) const {
                return d2 < o.d2; // max-heap
            }
        };
        std::vector<HeapItem> best;
        best.reserve(static_cast<size_t>(k) + 1);

        // Simple priority traversal stack
        std::vector<std::pair<double, int>> stack;
        stack.reserve(64);
        stack.push_back({nodes[0].box.dist_sq_to_point(x, y, z), 0});

        while (!stack.empty()) {
            auto [node_d2, ni] = stack.back();
            stack.pop_back();
            if (static_cast<int>(best.size()) >= k && node_d2 > best.front().d2)
                continue;
            const BvhNode &nd = nodes[static_cast<size_t>(ni)];
            if (nd.count > 0) {
                for (int i = 0; i < nd.count; ++i) {
                    int item = item_indices[static_cast<size_t>(nd.start + i)];
                    double d2 = boxes[static_cast<size_t>(item)].dist_sq_to_point(x, y, z);
                    if (static_cast<int>(best.size()) < k) {
                        best.push_back({d2, item});
                        std::push_heap(best.begin(), best.end());
                    } else if (d2 < best.front().d2) {
                        std::pop_heap(best.begin(), best.end());
                        best.back() = {d2, item};
                        std::push_heap(best.begin(), best.end());
                    }
                }
            } else {
                double dl = (nd.left >= 0)
                                ? nodes[static_cast<size_t>(nd.left)].box.dist_sq_to_point(x, y, z)
                                : 1e30;
                double dr = (nd.right >= 0)
                                ? nodes[static_cast<size_t>(nd.right)].box.dist_sq_to_point(x, y, z)
                                : 1e30;
                // Push farther child first so nearer child is popped first
                if (dl < dr) {
                    if (nd.right >= 0) stack.push_back({dr, nd.right});
                    if (nd.left >= 0) stack.push_back({dl, nd.left});
                } else {
                    if (nd.left >= 0) stack.push_back({dl, nd.left});
                    if (nd.right >= 0) stack.push_back({dr, nd.right});
                }
            }
        }
        std::sort(best.begin(), best.end(),
                  [](const HeapItem &a, const HeapItem &b) { return a.d2 < b.d2; });
        std::vector<int> out;
        out.reserve(best.size());
        for (const auto &it : best)
            out.push_back(it.idx);
        return out;
    }

  private:
    int build_recursive(const std::vector<Aabb3> &boxes, int start, int end) {
        int ni = static_cast<int>(nodes.size());
        nodes.push_back(BvhNode{});
        Aabb3 bounds;
        Aabb3 centroid_bounds;
        for (int i = start; i < end; ++i) {
            const Aabb3 &b = boxes[static_cast<size_t>(item_indices[static_cast<size_t>(i)])];
            bounds.expand(b);
            centroid_bounds.expand(b.center(0), b.center(1), b.center(2));
        }
        nodes[static_cast<size_t>(ni)].box = bounds;
        int cnt = end - start;
        if (cnt <= 4) {
            nodes[static_cast<size_t>(ni)].start = start;
            nodes[static_cast<size_t>(ni)].count = cnt;
            return ni;
        }
        int axis = 0;
        double ext0 = centroid_bounds.hi[0] - centroid_bounds.lo[0];
        double ext1 = centroid_bounds.hi[1] - centroid_bounds.lo[1];
        double ext2 = centroid_bounds.hi[2] - centroid_bounds.lo[2];
        if (ext1 > ext0 && ext1 >= ext2)
            axis = 1;
        else if (ext2 > ext0 && ext2 > ext1)
            axis = 2;

        int mid = start + cnt / 2;
        std::nth_element(item_indices.begin() + start, item_indices.begin() + mid,
                         item_indices.begin() + end, [&](int a, int b) {
                             return boxes[static_cast<size_t>(a)].center(axis) <
                                    boxes[static_cast<size_t>(b)].center(axis);
                         });
        int left = build_recursive(boxes, start, mid);
        int right = build_recursive(boxes, mid, end);
        nodes[static_cast<size_t>(ni)].left = left;
        nodes[static_cast<size_t>(ni)].right = right;
        return ni;
    }
};

struct TopoSurface {
    int id = -1;
    std::string type;
    double area_mm2 = 0.0;
    int orient = 0; // +1 outward, -1 inward
    bool has_normal = false;
    double normal[3] = {0, 0, 0};
    bool has_axis = false;
    double axis[3] = {0, 0, 0};
    double origin[3] = {0, 0, 0};
    double radius_mm = 0.0;
    int feature_id = -1;
    std::string feature_name;
    std::string feature_type;
    std::string role; // top | bottom | side | inner | outer
    bool is_inner = false;
    double occlusion_ratio = 0.0;
    Aabb3 bbox;
};

struct FastSummaryResult;

struct TopoEdge {
    enum GeomKind : uint8_t { kOther = 0, kLine = 1, kCircle = 2, kArc = 3 };
    int id = -1;
    std::string curve_type;
    double length_mm = 0.0;
    double radius_mm = 0.0;
    int feature_id = -1;
    int adj_feat_ids[2] = {-1, -1};
    int adj_surf_ids[2] = {-1, -1};
    bool adj_has_normal[2] = {false, false};
    double adj_normals[2][3] = {{0, 0, 0}, {0, 0, 0}};
    GeomKind geom_kind = kOther;
    bool has_segment = false;
    double end1[3] = {0, 0, 0};
    double end2[3] = {0, 0, 0};
    double center[3] = {0, 0, 0};
    double axis_v1[3] = {1, 0, 0};
    double axis_v2[3] = {0, 1, 0};
    double plane_normal[3] = {0, 0, 1};
    double start_angle = 0.0;
    double end_angle = 0.0;
    double midpoint[3] = {0, 0, 0};
    Aabb3 bbox;
};

struct TopoTri {
    double v0[3], v1[3], v2[3];
    int surface_id = -1;
};

struct ModelTopologyEntry {
    ProMdl mdl = nullptr;
    std::string state_hash;
    uint64_t fast_sig = 0;
    bool has_tessellation = false;
    bool has_edges = false;
    bool has_surface_area = false;
    uint64_t last_use_seq = 0;
    int build_ms = 0;
    std::shared_ptr<FastSummaryResult> cached_summary;
    Aabb3 global_bbox;
    std::vector<TopoSurface> surfaces;
    std::vector<Aabb3> surface_boxes;
    FlatBvh surface_bvh;

    std::vector<TopoEdge> edges;
    std::vector<Aabb3> edge_boxes;
    FlatBvh edge_bvh;

    std::vector<TopoTri> triangles;
    std::vector<Aabb3> tri_boxes;
    std::unordered_map<int, std::vector<int>> surf_tri_indices;
    FlatBvh tri_bvh;

    // Ray-triangle intersection test for BVH external hemisphere occlusion (inner/outer determination).
    // Ignores hits on `ignore_surf_id` only within `min_self_t` so concave single-surface bores still self-occlude!
    bool ray_hits_any_other_surface(const double orig[3], const double dir[3], int ignore_surf_id,
                                    double max_t = 1e6, double min_self_t = 0.05) const;

    // Exact point-to-surface distance using BVH/tessellated triangles (falls back to analytic plane/AABB).
    double point_to_surface_dist(int surf_id, const double p[3], const TopoSurface *sf_opt = nullptr) const;
};

// ============================================================================
// DaemonSessionState: daemon_loaded_models LRU (cap 8) + ModelTopologyCache
// ============================================================================
struct DaemonLoadedEntry {
    ProMdl handle = nullptr;
    std::wstring name_upper;
    ProMdlType type = PRO_MDL_PART;
    std::wstring origin_path;
    uint64_t last_access_seq = 0;
};

class DaemonSessionState {
  public:
    static constexpr size_t kMaxLoadedLru = 32;
    static constexpr size_t kMaxTopoCache = 4;

    ProProcessHandle process = {};
    CtrlProbeState ctrl_probe;
    bool running = true;

    std::vector<DaemonLoadedEntry> loaded_lru;
    std::vector<std::shared_ptr<ModelTopologyEntry>> topo_cache;
    // Per-model feature-id -> ProFeattype cache (a feature's type never changes for its id).
    std::unordered_map<ProMdl, std::unordered_map<int, int>> feat_type_cache;
    // Per-model cached principal datum plane surface IDs (axis 0=X, 1=Y, 2=Z).
    std::unordered_map<ProMdl, std::array<int, 3>> principal_planes_cache;
    // Per-model cached mm scale factor (avoids repeated unit RPCs during a write transaction).
    std::unordered_map<ProMdl, double> mm_scale_cache;
    uint64_t access_seq = 0;

    static std::wstring to_upper(std::wstring s) {
        for (auto &ch : s)
            ch = towupper(ch);
        return s;
    }

    static std::wstring strip_creo_version(const std::wstring &p) {
        size_t last_slash = p.find_last_of(L"\\/");
        std::wstring fname = (last_slash == std::wstring::npos) ? p : p.substr(last_slash + 1);
        size_t dot = fname.rfind(L'.');
        if (dot != std::wstring::npos && dot + 1 < fname.size()) {
            bool all_digits = true;
            for (size_t i = dot + 1; i < fname.size(); ++i) {
                if (fname[i] < L'0' || fname[i] > L'9') {
                    all_digits = false;
                    break;
                }
            }
            if (all_digits) {
                std::wstring stem = fname.substr(0, dot);
                std::wstring low = stem;
                for (auto &c : low)
                    c = towlower(c);
                if (low.size() >= 4 &&
                    (low.substr(low.size() - 4) == L".prt" ||
                     low.substr(low.size() - 4) == L".asm" ||
                     low.substr(low.size() - 4) == L".drw")) {
                    if (last_slash == std::wstring::npos)
                        return stem;
                    return p.substr(0, last_slash + 1) + stem;
                }
            }
        }
        return p;
    }

    static void parse_target_spec(const std::string &target_utf8, std::wstring &out_path,
                                  std::wstring &out_name, ProMdlType &out_type) {
        std::wstring w = wide(target_utf8);
        for (auto &ch : w)
            if (ch == L'/')
                ch = L'\\';
        out_path = w;
        std::wstring clean = strip_creo_version(w);
        size_t slash = clean.find_last_of(L"\\");
        std::wstring fname = (slash == std::wstring::npos) ? clean : clean.substr(slash + 1);
        std::wstring low = fname;
        for (auto &ch : low)
            ch = towlower(ch);
        out_type = PRO_MDL_PART;
        if (low.size() >= 4 && low.substr(low.size() - 4) == L".asm") {
            out_type = PRO_MDL_ASSEMBLY;
            out_name = fname.substr(0, fname.size() - 4);
        } else if (low.size() >= 4 && low.substr(low.size() - 4) == L".drw") {
            out_type = PRO_MDL_DRAWING;
            out_name = fname.substr(0, fname.size() - 4);
        } else if (low.size() >= 4 && low.substr(low.size() - 4) == L".prt") {
            out_type = PRO_MDL_PART;
            out_name = fname.substr(0, fname.size() - 4);
        } else {
            out_name = fname;
        }
    }

    // Resolve actual file path on disk (handles versioned .prt.N when caller passes .prt)
    static std::wstring resolve_disk_file(const std::wstring &path_spec) {
        namespace fs = std::filesystem;
        std::error_code ec;
        if (fs::is_regular_file(path_spec, ec))
            return fs::absolute(path_spec, ec).wstring();
        std::wstring base = strip_creo_version(path_spec);
        if (fs::is_regular_file(base, ec))
            return fs::absolute(base, ec).wstring();
        fs::path bp(base);
        fs::path dir = bp.parent_path();
        if (dir.empty())
            dir = L".";
        std::wstring stem_ext = bp.filename().wstring();
        std::wstring prefix = to_upper(stem_ext) + L".";
        int best_ver = -1;
        fs::path best_file;
        if (fs::is_directory(dir, ec)) {
            for (const auto &entry : fs::directory_iterator(dir, ec)) {
                if (!entry.is_regular_file(ec))
                    continue;
                std::wstring fn = entry.path().filename().wstring();
                std::wstring fn_up = to_upper(fn);
                if (fn_up.rfind(prefix, 0) == 0) {
                    std::wstring tail = fn_up.substr(prefix.size());
                    if (!tail.empty() &&
                        std::all_of(tail.begin(), tail.end(),
                                    [](wchar_t c) { return c >= L'0' && c <= L'9'; })) {
                        int ver = _wtoi(tail.c_str());
                        if (ver > best_ver) {
                            best_ver = ver;
                            best_file = entry.path();
                        }
                    }
                }
            }
        }
        if (best_ver >= 0)
            return fs::absolute(best_file, ec).wstring();
        return L"";
    }

    bool is_daemon_loaded(ProMdl mdl) const {
        for (const auto &e : loaded_lru)
            if (e.handle == mdl)
                return true;
        return false;
    }

    void invalidate_topo_cache(ProMdl mdl) {
        topo_cache.erase(std::remove_if(topo_cache.begin(), topo_cache.end(),
                                        [mdl](const std::shared_ptr<ModelTopologyEntry> &e) {
                                            return !e || e->mdl == mdl;
                                        }),
                         topo_cache.end());
    }

    void forget_loaded(ProMdl mdl) {
        loaded_lru.erase(
            std::remove_if(loaded_lru.begin(), loaded_lru.end(),
                           [mdl](const DaemonLoadedEntry &e) { return e.handle == mdl; }),
            loaded_lru.end());
        invalidate_topo_cache(mdl);
        invalidate_dfm_cache(mdl);
        feat_type_cache.erase(mdl);
        principal_planes_cache.erase(mdl);
        mm_scale_cache.erase(mdl);
    }

    // Evict oldest unmodified daemon-loaded models when over cap.
    // Bounded to at most kMaxEvictProbes=4 oldest candidates per call, and cools down
    // unevictable (modified/windowed/E_IN_USE) entries to tail so hot multi-assembly
    // sessions never trigger O(N) cross-process RPC storms on every load!
    void enforce_lru_cap(ProMdl protect_mdl = nullptr) {
        if (loaded_lru.size() <= kMaxLoadedLru)
            return;
        ProMdl current_gui_mdl = nullptr;
        ProMdlCurrentGet(&current_gui_mdl);
        std::unordered_set<ProMdl> unevictable;
        constexpr size_t kMaxEvictProbes = 4;
        size_t probes_used = 0;
        while (loaded_lru.size() > kMaxLoadedLru && probes_used < kMaxEvictProbes) {
            // Sort candidate indices locally from oldest to newest to avoid O(K) RPCs per eviction
            std::vector<size_t> order;
            order.reserve(loaded_lru.size());
            for (size_t i = 0; i < loaded_lru.size(); ++i) {
                ProMdl h = loaded_lru[i].handle;
                if (h == protect_mdl || h == current_gui_mdl || unevictable.count(h))
                    continue;
                order.push_back(i);
            }
            std::sort(order.begin(), order.end(), [&](size_t a, size_t b) {
                return loaded_lru[a].last_access_seq < loaded_lru[b].last_access_seq;
            });

            bool evicted_one = false;
            for (size_t idx : order) {
                if (probes_used >= kMaxEvictProbes)
                    break;
                ++probes_used;
                ProMdl h = loaded_lru[idx].handle;
                ProBoolean modified = PRO_B_TRUE;
                if (ProMdlModificationVerify(h, &modified) != PRO_TK_NO_ERROR ||
                    modified == PRO_B_TRUE) {
                    loaded_lru[idx].last_access_seq = ++access_seq;
                    unevictable.insert(h);
                    continue;
                }
                int wid = -1;
                if (ProMdlWindowGet(h, &wid) == PRO_TK_NO_ERROR && wid >= 0) {
                    // Protect user GUI window and cool down to tail
                    loaded_lru[idx].last_access_seq = ++access_seq;
                    unevictable.insert(h);
                    continue;
                }
                // Always invalidate local topology/DFM caches BEFORE ProMdlErase so no dangling
                // ProMdl / ProSurface pointers can ever be touched after Creo frees the model.
                invalidate_topo_cache(h);
                invalidate_dfm_cache(h);
                ProError eerr = ProMdlErase(h);
                if (eerr == PRO_TK_NO_ERROR) {
                    feat_type_cache.erase(h);
                    principal_planes_cache.erase(h);
                    mm_scale_cache.erase(h);
                    loaded_lru.erase(loaded_lru.begin() + static_cast<ptrdiff_t>(idx));
                    evicted_one = true;
                    break;
                }
                // Model is referenced by an open assembly (PRO_TK_E_IN_USE) or busy: cool down to tail!
                loaded_lru[idx].last_access_seq = ++access_seq;
                unevictable.insert(h);
            }
            if (!evicted_one)
                break;
        }
    }

    // Clean all unmodified daemon-loaded models on daemon shutdown.
    void cleanup_all_daemon_loaded() {
        // Clear all cached topology/DFM entries BEFORE erasing models from Creo session.
        topo_cache.clear();
        clear_all_dfm_cache();
        ProMdl current_gui_mdl = nullptr;
        ProMdlCurrentGet(&current_gui_mdl);
        // Multi-pass erase: assemblies first, then leaf parts (avoids PRO_TK_E_IN_USE order failures)
        for (int pass = 0; pass < 3; ++pass) {
            bool any = false;
            for (auto it = loaded_lru.begin(); it != loaded_lru.end();) {
                ProMdl h = it->handle;
                if (!h || h == current_gui_mdl) {
                    ++it;
                    continue;
                }
                if (pass == 0 && it->type != PRO_MDL_ASSEMBLY) {
                    ++it;
                    continue;
                }
                ProBoolean modified = PRO_B_TRUE;
                if (ProMdlModificationVerify(h, &modified) == PRO_TK_NO_ERROR &&
                    modified == PRO_B_FALSE) {
                    int wid = -1;
                    if (ProMdlWindowGet(h, &wid) != PRO_TK_NO_ERROR || wid < 0) {
                        if (ProMdlErase(h) == PRO_TK_NO_ERROR) {
                            it = loaded_lru.erase(it);
                            any = true;
                            continue;
                        }
                    }
                }
                ++it;
            }
            if (!any && pass > 0)
                break;
        }
        loaded_lru.clear();
        topo_cache.clear();
        clear_all_dfm_cache();
        feat_type_cache.clear();
        principal_planes_cache.clear();
        mm_scale_cache.clear();
    }

    // Resolve or load a model by ModelRef/path/name. Only records in loaded_lru if this daemon loaded it.
    ProError resolve_or_load_model(const std::string &target_utf8, ProMdl &out_mdl,
                                   bool &out_loaded_by_daemon, std::string &out_err_msg) {
        out_mdl = nullptr;
        out_loaded_by_daemon = false;
        std::wstring raw_path, mname;
        ProMdlType mtype = PRO_MDL_PART;
        parse_target_spec(target_utf8, raw_path, mname, mtype);
        if (mname.empty() || mname.size() >= PRO_MDLNAME_SIZE) {
            out_err_msg = "Invalid target model name: " + target_utf8;
            return PRO_TK_BAD_INPUTS;
        }
        ProMdlfileType ftype = (mtype == PRO_MDL_ASSEMBLY)  ? PRO_MDLFILE_ASSEMBLY
                               : (mtype == PRO_MDL_DRAWING) ? PRO_MDLFILE_DRAWING
                                                            : PRO_MDLFILE_PART;
        ProMdlName mn = {};
        wcscpy_s(mn, PRO_MDLNAME_SIZE, mname.c_str());

        // Check if already in session
        ProMdl existing = nullptr;
        if (ProMdlnameInit(mn, ftype, &existing) == PRO_TK_NO_ERROR && existing) {
            out_mdl = existing;
            for (auto &e : loaded_lru) {
                if (e.handle == existing) {
                    e.last_access_seq = ++access_seq;
                    out_loaded_by_daemon = true;
                    break;
                }
            }
            return PRO_TK_NO_ERROR;
        }

        // Not in session -> resolve file on disk and load
        std::wstring disk = resolve_disk_file(raw_path);
        if (disk.empty()) {
            out_err_msg = "Model not in Creo session and file not found on disk: " + target_utf8;
            return PRO_TK_E_NOT_FOUND;
        }
        if (disk.size() >= PRO_PATH_SIZE) {
            out_err_msg = "File path exceeds PRO_PATH_SIZE: " + utf8(disk);
            return PRO_TK_BAD_INPUTS;
        }

        // Only switch workdir for assemblies/drawings so sub-components resolve cleanly;
        // single parts loaded by absolute path need zero ProDirectoryChange RPCs!
        ScopedWorkDir wd_guard;
        if (mtype == PRO_MDL_ASSEMBLY || mtype == PRO_MDL_DRAWING) {
            std::filesystem::path dp = std::filesystem::path(disk).parent_path();
            wd_guard.change_to(dp.wstring());
        }

        ProPath p = {};
        wcscpy_s(p, PRO_PATH_SIZE, disk.c_str());
        ProError lerr = ProMdlFiletypeLoad(p, PRO_MDLFILE_UNUSED, PRO_B_FALSE, &out_mdl);
        if (lerr != PRO_TK_NO_ERROR || !out_mdl) {
            out_err_msg = "ProMdlFiletypeLoad failed (" + std::to_string(static_cast<int>(lerr)) +
                          ") for " + utf8(disk);
            return lerr == PRO_TK_NO_ERROR ? PRO_TK_GENERAL_ERROR : lerr;
        }
        out_loaded_by_daemon = true;
        loaded_lru.push_back(
            DaemonLoadedEntry{out_mdl, to_upper(mname), mtype, disk, ++access_seq});
        enforce_lru_cap(out_mdl);
        return PRO_TK_NO_ERROR;
    }

    std::shared_ptr<ModelTopologyEntry> find_topo_cache(ProMdl mdl, const std::string &state_hash) {
        for (auto &e : topo_cache) {
            if (e && e->mdl == mdl && e->state_hash == state_hash) {
                e->last_use_seq = ++access_seq;
                return e;
            }
        }
        return nullptr;
    }

    std::shared_ptr<ModelTopologyEntry> find_topo_cache_by_sig(ProMdl mdl, uint64_t fast_sig) {
        if (fast_sig == 0)
            return nullptr;
        for (auto &e : topo_cache) {
            if (e && e->mdl == mdl && e->fast_sig == fast_sig && e->has_tessellation &&
                e->has_edges) {
                e->last_use_seq = ++access_seq;
                return e;
            }
        }
        return nullptr;
    }

    void put_topo_cache(std::shared_ptr<ModelTopologyEntry> entry) {
        invalidate_topo_cache(entry->mdl);
        entry->last_use_seq = ++access_seq;
        topo_cache.push_back(std::move(entry));
        while (topo_cache.size() > kMaxTopoCache) {
            size_t oldest_idx = 0;
            for (size_t i = 1; i < topo_cache.size(); ++i) {
                if (topo_cache[i]->last_use_seq < topo_cache[oldest_idx]->last_use_seq)
                    oldest_idx = i;
            }
            topo_cache.erase(topo_cache.begin() + static_cast<ptrdiff_t>(oldest_idx));
        }
    }
};

// ============================================================================
// Stack-allocated per-request JobContext
// ============================================================================
struct JobContext {
    DaemonSessionState &session;
    std::string req_id;
    std::string cmd;
    std::chrono::steady_clock::time_point started_at;
    ScopedWorkDir work_dir_guard;

    JobContext(DaemonSessionState &s, const J &req)
        : session(s),
          req_id(req.value("req_id", std::string())),
          cmd(req.value("cmd", std::string())),
          started_at(std::chrono::steady_clock::now()) {
        session.ctrl_probe.mark_busy(cmd, "dispatch");
    }

    ~JobContext() {
        session.ctrl_probe.mark_idle();
    }

    long long elapsed_ms() const {
        return std::chrono::duration_cast<std::chrono::milliseconds>(
                   std::chrono::steady_clock::now() - started_at)
            .count();
    }

    void set_stage(const std::string &stage, int op_index = -1) {
        session.ctrl_probe.update_stage(stage, op_index);
    }

    J ok(J data) const {
        return J{
            {"ok", true},
            {"req_id", req_id},
            {"cmd", cmd},
            {"elapsed_ms", elapsed_ms()},
            {"data", std::move(data)},
        };
    }

    J err(const std::string &code, const std::string &message, const std::string &stage = "",
          J tk_code = nullptr, int op_index = -1, const std::string &op_label = "",
          J candidates = nullptr, const std::string &fix_hint = "",
          J details = nullptr, const std::string &error_category = "") const {
        J e = {
            {"code", code},
            {"message", message},
        };
        if (!stage.empty())
            e["stage"] = stage;
        if (!tk_code.is_null())
            e["tk_code"] = tk_code;
        if (op_index >= 0)
            e["op_index"] = op_index;
        if (!op_label.empty())
            e["op_label"] = op_label;
        if (!candidates.is_null())
            e["candidates"] = std::move(candidates);
        if (!fix_hint.empty())
            e["fix_hint"] = fix_hint;
        if (!error_category.empty())
            e["error_category"] = error_category;
        if (!details.is_null())
            e["details"] = std::move(details);
        return J{
            {"ok", false},
            {"req_id", req_id},
            {"cmd", cmd},
            {"elapsed_ms", elapsed_ms()},
            {"error", std::move(e)},
        };
    }
};

// ============================================================================
// Fast L1 summary & deterministic state_hash / GeometryFingerprint (0 KB write)
// ============================================================================
struct FastSummaryResult {
    std::string model_name;
    std::string model_type;
    std::string origin_path;
    std::string units_system = "mmNs";
    std::string units_length = "mm";
    double mm_scale = 1.0;

    bool solid = false;
    double volume_mm3 = 0.0;
    double area_mm2 = 0.0;
    bool mass_known = false;
    double mass_g = 0.0;
    double bbox_min[3] = {0, 0, 0};
    double bbox_max[3] = {0, 0, 0};
    double bbox_mm[3] = {0, 0, 0};

    int bodies_total = 0;
    int active_bodies = 0;
    std::string accuracy_type = "relative";
    double accuracy_mm = 0.001;
    int external_refs_count = 0;
    std::vector<std::string> external_refs_targets;

    int features_total = 0;
    int features_active = 0;
    int features_suppressed = 0;
    int features_failed = 0;
    int features_incomplete = 0;
    int other_feature_count = 0;
    std::map<std::string, int> feature_type_counts;

    std::string feature_digest;
    std::string feature_status_digest;
    std::string state_hash;
    long long prof_mass_ms = 0;
    long long prof_meta_ms = 0;
    long long prof_feats_ms = 0;

    J to_summary_json() const {
        J s = {
            {"solid", solid},
            {"volume_mm3", std::round(volume_mm3 * 10000.0) / 10000.0},
            {"area_mm2", std::round(area_mm2 * 10000.0) / 10000.0},
            {"mass_g", mass_known ? J(std::round(mass_g * 10000.0) / 10000.0) : J(nullptr)},
            {"bbox_mm", J::array({std::round(bbox_mm[0] * 10000.0) / 10000.0,
                                  std::round(bbox_mm[1] * 10000.0) / 10000.0,
                                  std::round(bbox_mm[2] * 10000.0) / 10000.0})},
            {"features", features_total},
            {"other_features", other_feature_count},
            {"failed_features", features_failed},
            {"bodies", active_bodies > 0 ? active_bodies : bodies_total},
            {"accuracy_mm", accuracy_mm},
            {"external_refs_count", external_refs_count},
            {"units", units_system},
        };
        return s;
    }

    J to_fingerprint_json() const {
        return J{
            {"units", units_system},
            {"active_bodies", active_bodies},
            {"volume_mm3", std::round(volume_mm3 * 10000.0) / 10000.0},
            {"area_mm2", std::round(area_mm2 * 10000.0) / 10000.0},
            {"bbox_mm", J::array({std::round(bbox_mm[0] * 10000.0) / 10000.0,
                                  std::round(bbox_mm[1] * 10000.0) / 10000.0,
                                  std::round(bbox_mm[2] * 10000.0) / 10000.0})},
            {"feature_digest", feature_digest},
        };
    }

    bool fingerprint_matches(const FastSummaryResult &o, double tol = 1e-3) const {
        if (units_system != o.units_system)
            return false;
        if (active_bodies != o.active_bodies)
            return false;
        if (!feature_status_digest.empty() && !o.feature_status_digest.empty()) {
            if (feature_status_digest != o.feature_status_digest)
                return false;
        } else if (feature_digest != o.feature_digest) {
            return false;
        }
        if (std::fabs(volume_mm3 - o.volume_mm3) > std::max(tol, std::fabs(volume_mm3) * 1e-4))
            return false;
        if (std::fabs(area_mm2 - o.area_mm2) > std::max(tol, std::fabs(area_mm2) * 1e-4))
            return false;
        for (int i = 0; i < 3; ++i) {
            if (std::fabs(bbox_mm[i] - o.bbox_mm[i]) > tol)
                return false;
        }
        return true;
    }
};

// Shared functions implemented in v2_inspect.cpp / v2_render.cpp / v2_exec.cpp
bool compute_solid_geom_outline(ProMdl mdl, Pro3dPnt out_box[2]);
uint64_t compute_fast_model_sig(ProMdl mdl);
FastSummaryResult compute_fast_summary(ProMdl mdl, DaemonSessionState *session = nullptr,
                                       bool full_types = true, bool include_ext_refs = true);
std::shared_ptr<ModelTopologyEntry> get_or_build_topology(DaemonSessionState &session, ProMdl mdl,
                                                          const std::string &state_hash,
                                                          bool &out_cache_hit,
                                                          bool need_tessellation = true,
                                                          bool need_edges = true,
                                                          uint64_t fast_sig = 0,
                                                          const FastSummaryResult *summary_opt = nullptr,
                                                          bool need_area = false);

J handle_v2_ping(JobContext &ctx, const J &req);
J handle_v2_session(JobContext &ctx, const J &req);
J handle_v2_fast_inspect(JobContext &ctx, const J &req);
J handle_v2_render(JobContext &ctx, const J &req);
J handle_v2_exec_plan(JobContext &ctx, const J &req);
J handle_v2_export(JobContext &ctx, const J &req);
J handle_v2_factory_archive(JobContext &ctx, const J &req);
J handle_v2_probe_licenses(JobContext &ctx, const J &req);
J handle_v2_setup_callback(JobContext &ctx, const J &req);
J handle_v2_mirror_part(JobContext &ctx, const J &req);
J handle_v2_split_bodies(JobContext &ctx, const J &req);
J handle_v2_assemble(JobContext &ctx, const J &req);
J handle_v2_dfm_audit(JobContext &ctx, const J &req);
J handle_v2_dfm_optimize_pull(JobContext &ctx, const J &req);
J handle_v2_import(JobContext &ctx, const J &req);
J handle_v2_batch_exec(JobContext &ctx, const J &req);
J handle_v2_batch_dfm(JobContext &ctx, const J &req);
J handle_v2_batch_inspect(JobContext &ctx, const J &req);

// Shared Phase 2 helpers (implemented in v2_phase2_part.cpp / v2_exec.cpp)
ProError apply_absolute_accuracy_mm(DaemonSessionState &session, ProMdl mdl, double accuracy_mm);
J resolve_selector_v2_public(DaemonSessionState &session, ProMdl mdl, const J &sel,
                             const std::string &default_select = "face");
void set_active_v2_session(DaemonSessionState *session);
DaemonSessionState *get_active_v2_session();
ProSelection resolve_selector_v2_to_selection(const J &sel,
                                              const std::string &default_select = "face");

struct ScopedActiveV2Session {
    DaemonSessionState *prev = nullptr;
    explicit ScopedActiveV2Session(DaemonSessionState *cur) : prev(get_active_v2_session()) {
        set_active_v2_session(cur);
    }
    ~ScopedActiveV2Session() {
        set_active_v2_session(prev);
    }
};

J v2_dispatch_request(DaemonSessionState &session, const J &req);

} // namespace creov2
