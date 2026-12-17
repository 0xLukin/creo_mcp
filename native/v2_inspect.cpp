// v2_inspect.cpp - v2_ping, v2_session, v2_fast_inspect (L1/L2/L3 + BVH cache).
#include "pch.h"
#include "v2_context.h"
#include "v2_asm_internal.h"
#include "generic_internal.h"
#include <ProFit.h>
#include <ProContour.h>
#include <ProDimension.h>
#include <ProSkeleton.h>

#include <unordered_set>

namespace creov2 {

namespace {

uint64_t fnv1a_update(uint64_t h, const void *data, size_t len) noexcept {
    const auto *p = static_cast<const uint8_t *>(data);
    for (size_t i = 0; i < len; ++i) {
        h ^= static_cast<uint64_t>(p[i]);
        h *= 1099511628211ULL;
    }
    return h;
}

uint64_t fnv1a_str(uint64_t h, const std::string &s) noexcept {
    return fnv1a_update(h, s.data(), s.size());
}

std::string hex64(uint64_t v) {
    char buf[17] = {};
    sprintf_s(buf, "%016llx", static_cast<unsigned long long>(v));
    return std::string(buf);
}

std::string mdl_type_str(ProMdlType t) {
    switch (t) {
    case PRO_MDL_PART:
        return "part";
    case PRO_MDL_ASSEMBLY:
        return "assembly";
    case PRO_MDL_DRAWING:
        return "drawing";
    default:
        return "other";
    }
}

std::string mdl_filetype_str(ProMdlfileType t) {
    switch (t) {
    case PRO_MDLFILE_PART:
        return "part";
    case PRO_MDLFILE_ASSEMBLY:
        return "assembly";
    case PRO_MDLFILE_DRAWING:
        return "drawing";
    default:
        return "other";
    }
}

struct AsmCompMeta {
    std::string model_name;
    std::string model_type = "other";
    std::string instance_name;
    ProMdl child_mdl = nullptr;
    bool is_skeleton = false;
};

AsmCompMeta resolve_asmcomp_meta(ProFeature &fh, bool suppressed, const std::string &feat_name) {
    AsmCompMeta meta;
    ProAsmcomp comp = fh;
    if (!suppressed) {
        ProMdl child = nullptr;
        if (ProAsmcompMdlGet(&comp, &child) == PRO_TK_NO_ERROR && child) {
            meta.child_mdl = child;
            ProMdlName mn = {};
            if (ProMdlMdlnameGet(child, mn) == PRO_TK_NO_ERROR)
                meta.model_name = utf8(mn);
            ProMdlType ct = PRO_MDL_PART;
            if (ProMdlTypeGet(child, &ct) == PRO_TK_NO_ERROR)
                meta.model_type = mdl_type_str(ct);
            ProBoolean skel = PRO_B_FALSE;
            if (ProMdlIsSkeleton(child, &skel) == PRO_TK_NO_ERROR)
                meta.is_skeleton = (skel == PRO_B_TRUE);
        }
    }
    if (meta.model_name.empty()) {
        ProMdlfileType ft = PRO_MDLFILE_UNUSED;
        ProFamilyMdlName fam_mn = {};
        if (ProAsmcompMdlMdlnameGet(&comp, &ft, fam_mn) == PRO_TK_NO_ERROR) {
            meta.model_name = utf8(fam_mn);
            meta.model_type = mdl_filetype_str(ft);
        }
    }
    if (!feat_name.empty()) {
        meta.instance_name = feat_name;
    } else if (!meta.model_name.empty()) {
        meta.instance_name = meta.model_name + "#" + std::to_string(fh.id);
    } else {
        meta.instance_name = "COMP#" + std::to_string(fh.id);
    }
    return meta;
}

struct CachedLocalGeomBox {
    bool valid = false;
    Pro3dPnt box[2] = {};
};

void collect_assembly_components_recursive(
    ProSolid root_asm, double root_mm_scale, ProMdl cur_asm, const std::string &parent_model_name,
    const std::string &prefix, std::vector<int> &cur_path, int depth,
    DaemonSessionState &session, std::unordered_map<ProMdl, CachedLocalGeomBox> &box_cache,
    J &out_components) {
    if (!cur_asm || depth > PRO_MAX_ASSEM_LEVEL)
        return;

    int *fids = nullptr;
    ProFeatStatus *fsts = nullptr;
    int nf = 0;
    ProArrayAlloc(0, sizeof(int), 1, reinterpret_cast<ProArray *>(&fids));
    ProArrayAlloc(0, sizeof(ProFeatStatus), 1, reinterpret_cast<ProArray *>(&fsts));
    ProError serr = ProSolidFeatstatusGet(static_cast<ProSolid>(cur_asm), &fids, &fsts, &nf);
    if (serr != PRO_TK_NO_ERROR || !fids || !fsts) {
        if (fids)
            ProArrayFree(reinterpret_cast<ProArray *>(&fids));
        if (fsts)
            ProArrayFree(reinterpret_cast<ProArray *>(&fsts));
        return;
    }

    auto &ft_map = session.feat_type_cache[cur_asm];
    for (int i = 0; i < nf; ++i) {
        const int fid = fids[i];
        const ProFeatStatus fs = fsts[i];
        int ftype_int = -1;
        auto it = ft_map.find(fid);
        if (it != ft_map.end()) {
            ftype_int = it->second;
        } else {
            ProFeature fh_q = {PRO_FEATURE, fid, cur_asm};
            ProFeattype ft = PRO_FEAT_FIRST_FEAT;
            if (ProFeatureTypeGet(&fh_q, &ft) == PRO_TK_NO_ERROR)
                ftype_int = ft_map[fid] = static_cast<int>(ft);
        }
        if (ftype_int != static_cast<int>(PRO_FEAT_COMPONENT))
            continue;

        ProFeature fh = {PRO_FEATURE, fid, cur_asm};
        const bool is_suppressed =
            (fs == PRO_FEAT_SUPPRESSED || fs == PRO_FEAT_FAMTAB_SUPPRESSED ||
             fs == PRO_FEAT_SIMP_REP_SUPPRESSED || fs == PRO_FEAT_PROG_SUPPRESSED);
        ProName fname = {};
        std::string feat_name;
        if (ProModelitemNameGet(&fh, fname) == PRO_TK_NO_ERROR && fname[0])
            feat_name = utf8(fname);

        AsmCompMeta meta = resolve_asmcomp_meta(fh, is_suppressed, feat_name);
        cur_path.push_back(fid);
        const std::string full_inst =
            prefix.empty() ? meta.instance_name : (prefix + "/" + meta.instance_name);

        J trf_json = nullptr;
        J bbox_min_json = nullptr;
        J bbox_max_json = nullptr;

        if (!is_suppressed && meta.child_mdl) {
            ProIdTable id_tab = {};
            const int plen = static_cast<int>(cur_path.size());
            for (int k = 0; k < plen && k < PRO_MAX_ASSEM_LEVEL; ++k)
                id_tab[k] = cur_path[static_cast<size_t>(k)];
            ProAsmcomppath cpath = {};
            ProMatrix trf = {{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}};
            bool trf_ok =
                (ProAsmcomppathInit(root_asm, id_tab, plen, &cpath) == PRO_TK_NO_ERROR &&
                 ProAsmcomppathTrfGet(&cpath, PRO_B_TRUE, trf) == PRO_TK_NO_ERROR);
            if (trf_ok) {
                J trf_arr = J::array();
                for (int r = 0; r < 4; ++r) {
                    double c0 = trf[r][0], c1 = trf[r][1], c2 = trf[r][2], c3 = trf[r][3];
                    if (r == 3) {
                        c0 *= root_mm_scale;
                        c1 *= root_mm_scale;
                        c2 *= root_mm_scale;
                    }
                    trf_arr.push_back({std::round(c0 * 1e6) / 1e6, std::round(c1 * 1e6) / 1e6,
                                       std::round(c2 * 1e6) / 1e6, std::round(c3 * 1e6) / 1e6});
                }
                trf_json = std::move(trf_arr);

                auto bit = box_cache.find(meta.child_mdl);
                if (bit == box_cache.end()) {
                    CachedLocalGeomBox cb;
                    cb.valid = compute_solid_geom_outline(meta.child_mdl, cb.box);
                    bit = box_cache.emplace(meta.child_mdl, cb).first;
                }
                if (bit->second.valid) {
                    Aabb3 wb;
                    for (int ix = 0; ix < 2; ++ix) {
                        for (int iy = 0; iy < 2; ++iy) {
                            for (int iz = 0; iz < 2; ++iz) {
                                ProVector lp = {bit->second.box[ix][0], bit->second.box[iy][1],
                                                bit->second.box[iz][2]};
                                ProVector wp = {};
                                ProPntTrfEval(lp, trf, wp);
                                wb.expand(wp[0] * root_mm_scale, wp[1] * root_mm_scale,
                                          wp[2] * root_mm_scale);
                            }
                        }
                    }
                    if (wb.valid()) {
                        bbox_min_json = J::array({std::round(wb.lo[0] * 1e4) / 1e4,
                                                  std::round(wb.lo[1] * 1e4) / 1e4,
                                                  std::round(wb.lo[2] * 1e4) / 1e4});
                        bbox_max_json = J::array({std::round(wb.hi[0] * 1e4) / 1e4,
                                                  std::round(wb.hi[1] * 1e4) / 1e4,
                                                  std::round(wb.hi[2] * 1e4) / 1e4});
                    }
                }
            }
        }

        out_components.push_back({
            {"feature_id", fid},
            {"path_ids", cur_path},
            {"depth", depth},
            {"parent_model", parent_model_name},
            {"model_name", meta.model_name},
            {"model_type", meta.model_type},
            {"instance_name", full_inst},
            {"suppressed", is_suppressed},
            {"is_skeleton", meta.is_skeleton},
            {"world_transform", std::move(trf_json)},
            {"world_bbox_min", std::move(bbox_min_json)},
            {"world_bbox_max", std::move(bbox_max_json)},
        });

        if (!is_suppressed && meta.child_mdl && meta.model_type == "assembly" &&
            depth < PRO_MAX_ASSEM_LEVEL) {
            collect_assembly_components_recursive(root_asm, root_mm_scale, meta.child_mdl,
                                                  meta.model_name, full_inst, cur_path, depth + 1,
                                                  session, box_cache, out_components);
        }
        cur_path.pop_back();
    }

    ProArrayFree(reinterpret_cast<ProArray *>(&fids));
    ProArrayFree(reinterpret_cast<ProArray *>(&fsts));
}

std::string surface_type_str(ProSrftype t) {
    switch (t) {
    case PRO_SRF_PLANE:
        return "plane";
    case PRO_SRF_CYL:
        return "cylinder";
    case PRO_SRF_CONE:
        return "cone";
    case PRO_SRF_TORUS:
        return "torus";
    case PRO_SRF_SPL:
        return "spline";
    case PRO_SRF_FIL:
        return "fillet";
    case PRO_SRF_RUL:
        return "ruled";
    case PRO_SRF_REV:
        return "revolve";
    case PRO_SRF_TABCYL:
        return "tabcyl";
    case PRO_SRF_B_SPL:
        return "bspline";
    case PRO_SRF_CYL_SPL:
        return "cyl_spline";
    default:
        return "surface_" + std::to_string(static_cast<int>(t));
    }
}

std::string curve_type_str(ProEnttype t) {
    switch (t) {
    case PRO_ENT_LINE:
        return "line";
    case PRO_ENT_ARC:
        return "arc";
    case PRO_ENT_CIRCLE:
        return "circle";
    case PRO_ENT_SPLINE:
        return "spline";
    case PRO_ENT_B_SPLINE:
        return "bspline";
    case PRO_ENT_ELLIPSE:
        return "ellipse";
    default:
        return "curve_" + std::to_string(static_cast<int>(t));
    }
}

std::string feat_status_str(ProFeatStatus fs) {
    switch (fs) {
    case PRO_FEAT_ACTIVE:
        return "active";
    case PRO_FEAT_INACTIVE:
        return "inactive";
    case PRO_FEAT_FAMTAB_SUPPRESSED:
    case PRO_FEAT_SIMP_REP_SUPPRESSED:
    case PRO_FEAT_PROG_SUPPRESSED:
    case PRO_FEAT_SUPPRESSED:
        return "suppressed";
    case PRO_FEAT_UNREGENERATED:
        return "failed";
    default:
        return "status_" + std::to_string(static_cast<int>(fs));
    }
}

double unit_scale_to_mm(const std::wstring &len_unit) {
    if (len_unit == L"mm")
        return 1.0;
    if (len_unit == L"cm")
        return 10.0;
    if (len_unit == L"m")
        return 1000.0;
    if (len_unit == L"in" || len_unit == L"inch")
        return 25.4;
    if (len_unit == L"ft")
        return 304.8;
    return 1.0;
}

bool ray_aabb_intersect(const double orig[3], const double inv_dir[3], const Aabb3 &b,
                        double max_t) noexcept {
    double tmin = 0.0;
    double tmax = max_t;
    for (int i = 0; i < 3; ++i) {
        double t1 = (b.lo[i] - orig[i]) * inv_dir[i];
        double t2 = (b.hi[i] - orig[i]) * inv_dir[i];
        if (t1 > t2)
            std::swap(t1, t2);
        if (t1 > tmin) tmin = t1;
        if (t2 < tmax) tmax = t2;
        if (tmax < tmin)
            return false;
    }
    return true;
}

bool ray_triangle_hit_t(const double orig[3], const double dir[3], const TopoTri &tri,
                        double max_t, double &out_t) noexcept {
    constexpr double kEps = 1e-9;
    double e1[3] = {tri.v1[0] - tri.v0[0], tri.v1[1] - tri.v0[1], tri.v1[2] - tri.v0[2]};
    double e2[3] = {tri.v2[0] - tri.v0[0], tri.v2[1] - tri.v0[1], tri.v2[2] - tri.v0[2]};
    double h[3] = {dir[1] * e2[2] - dir[2] * e2[1], dir[2] * e2[0] - dir[0] * e2[2],
                   dir[0] * e2[1] - dir[1] * e2[0]};
    double a = e1[0] * h[0] + e1[1] * h[1] + e1[2] * h[2];
    if (std::fabs(a) < kEps)
        return false;
    double f = 1.0 / a;
    double s[3] = {orig[0] - tri.v0[0], orig[1] - tri.v0[1], orig[2] - tri.v0[2]};
    double u = f * (s[0] * h[0] + s[1] * h[1] + s[2] * h[2]);
    if (u < 0.0 || u > 1.0)
        return false;
    double q[3] = {s[1] * e1[2] - s[2] * e1[1], s[2] * e1[0] - s[0] * e1[2],
                   s[0] * e1[1] - s[1] * e1[0]};
    double v = f * (dir[0] * q[0] + dir[1] * q[1] + dir[2] * q[2]);
    if (v < 0.0 || u + v > 1.0)
        return false;
    double t = f * (e2[0] * q[0] + e2[1] * q[1] + e2[2] * q[2]);
    if (t > 1e-4 && t < max_t) {
        out_t = t;
        return true;
    }
    return false;
}

double point_triangle_dist_sq(const double p[3], const double a[3], const double b[3],
                              const double c[3]) noexcept {
    // Christer Ericson, "Real-Time Collision Detection" ClosestPtPointTriangle
    double ab[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]};
    double ac[3] = {c[0] - a[0], c[1] - a[1], c[2] - a[2]};
    double ap[3] = {p[0] - a[0], p[1] - a[1], p[2] - a[2]};
    auto dot3 = [](const double u[3], const double v[3]) {
        return u[0] * v[0] + u[1] * v[1] + u[2] * v[2];
    };
    auto dsq = [&](double qx, double qy, double qz) {
        double dx = p[0] - qx, dy = p[1] - qy, dz = p[2] - qz;
        return dx * dx + dy * dy + dz * dz;
    };

    double d1 = dot3(ab, ap);
    double d2 = dot3(ac, ap);
    if (d1 <= 0.0 && d2 <= 0.0)
        return dsq(a[0], a[1], a[2]);

    double bp[3] = {p[0] - b[0], p[1] - b[1], p[2] - b[2]};
    double d3 = dot3(ab, bp);
    double d4 = dot3(ac, bp);
    if (d3 >= 0.0 && d4 <= d3)
        return dsq(b[0], b[1], b[2]);

    double vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
        double v = d1 / (d1 - d3);
        return dsq(a[0] + v * ab[0], a[1] + v * ab[1], a[2] + v * ab[2]);
    }

    double cp[3] = {p[0] - c[0], p[1] - c[1], p[2] - c[2]};
    double d5 = dot3(ab, cp);
    double d6 = dot3(ac, cp);
    if (d6 >= 0.0 && d5 <= d6)
        return dsq(c[0], c[1], c[2]);

    double vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
        double w = d2 / (d2 - d6);
        return dsq(a[0] + w * ac[0], a[1] + w * ac[1], a[2] + w * ac[2]);
    }

    double va = d3 * d6 - d5 * d4;
    if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
        double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return dsq(b[0] + w * (c[0] - b[0]), b[1] + w * (c[1] - b[1]), b[2] + w * (c[2] - b[2]));
    }

    double denom = 1.0 / (va + vb + vc);
    double v = vb * denom;
    double w = vc * denom;
    return dsq(a[0] + ab[0] * v + ac[0] * w, a[1] + ab[1] * v + ac[1] * w,
               a[2] + ab[2] * v + ac[2] * w);
}

struct L1FeatAccum {
    FastSummaryResult *res = nullptr;
    uint64_t digest = 14695981039346656037ULL;
};

ProError l1_feat_visit_cb(ProFeature *f, ProError status, ProAppData data) {
    if (status != PRO_TK_NO_ERROR)
        return PRO_TK_NO_ERROR;
    auto *acc = static_cast<L1FeatAccum *>(data);
    ProFeattype ft = PRO_FEAT_FIRST_FEAT;
    ProFeatStatus fs = PRO_FEAT_INVALID;
    ProBoolean inc = PRO_B_FALSE;
    ProFeatureTypeGet(f, &ft);
    ProFeatureStatusGet(f, &fs);
    ProFeatureIsIncomplete(f, &inc);

    acc->res->features_total++;
    if (fs == PRO_FEAT_ACTIVE) {
        acc->res->features_active++;
    } else if (fs == PRO_FEAT_SUPPRESSED || fs == PRO_FEAT_FAMTAB_SUPPRESSED ||
               fs == PRO_FEAT_SIMP_REP_SUPPRESSED || fs == PRO_FEAT_PROG_SUPPRESSED) {
        acc->res->features_suppressed++;
    } else if (fs == PRO_FEAT_UNREGENERATED) {
        acc->res->features_failed++;
    }
    if (inc == PRO_B_TRUE) {
        acc->res->features_incomplete++;
    }

    const char *known_cstr = feat_type_name_cstr(static_cast<int>(ft));
    std::string tname = known_cstr ? std::string(known_cstr) : feat_type_name(static_cast<int>(ft));
    if (tname == "other")
        acc->res->other_feature_count++;
    acc->res->feature_type_counts[tname]++;

    int triple[3] = {f->id, static_cast<int>(ft), static_cast<int>(fs)};
    acc->digest = fnv1a_update(acc->digest, triple, sizeof(triple));
    return PRO_TK_NO_ERROR;
}

// L2 tree feature collector
struct L2DimVisitCtx {
    J dims = J::array();
};

ProError l2_dim_cb(ProDimension *d, ProError status, ProAppData data) {
    if (status != PRO_TK_NO_ERROR)
        return PRO_TK_NO_ERROR;
    auto *ctx = static_cast<L2DimVisitCtx *>(data);
    double val = 0.0;
    if (ProDimensionValueGet(d, &val) == PRO_TK_NO_ERROR) {
        ProName sym = {};
        ProDimensionSymbolGet(d, sym);
        ctx->dims.push_back({{"id", d->id}, {"symbol", utf8(sym)}, {"value", val}});
    }
    return PRO_TK_NO_ERROR;
}

struct L2FeatCollector {
    bool include_dims = false;
    bool include_deps = false;
    std::string type_filter;
    std::string status_filter;
    int offset = 0;
    int limit = 50;
    int matched_total = 0;
    J items = J::array();
};

ProError l2_feat_visit_cb(ProFeature *f, ProError status, ProAppData data) {
    if (status != PRO_TK_NO_ERROR)
        return PRO_TK_NO_ERROR;
    auto *col = static_cast<L2FeatCollector *>(data);
    ProFeattype ft = PRO_FEAT_FIRST_FEAT;
    ProFeatStatus fs = PRO_FEAT_INVALID;
    ProBoolean inc = PRO_B_FALSE;
    ProFeatureTypeGet(f, &ft);
    ProFeatureStatusGet(f, &fs);
    ProFeatureIsIncomplete(f, &inc);

    std::string tname = feat_type_name(static_cast<int>(ft));
    std::string sname = feat_status_str(fs);

    if (!col->type_filter.empty() && tname != col->type_filter)
        return PRO_TK_NO_ERROR;
    if (!col->status_filter.empty() && sname != col->status_filter)
        return PRO_TK_NO_ERROR;

    int idx = col->matched_total++;
    if (idx < col->offset || static_cast<int>(col->items.size()) >= col->limit)
        return PRO_TK_NO_ERROR;

    ProName fname = {};
    std::string name_utf8;
    if (ProModelitemNameGet(f, fname) == PRO_TK_NO_ERROR)
        name_utf8 = utf8(fname);

    J item = {
        {"id", f->id},
        {"name", name_utf8},
        {"type_id", static_cast<int>(ft)},
        {"type_name", tname},
        {"status", sname},
        {"incomplete", inc == PRO_B_TRUE},
        {"suppressed", sname == "suppressed"},
    };
    if (ft == PRO_FEAT_COMPONENT) {
        AsmCompMeta cmeta = resolve_asmcomp_meta(*f, sname == "suppressed", name_utf8);
        item["component_model"] = cmeta.model_name;
        item["component_type"] = cmeta.model_type;
        item["instance_name"] = cmeta.instance_name;
        if (cmeta.is_skeleton)
            item["is_skeleton"] = true;
    }
    if (col->include_dims) {
        L2DimVisitCtx dctx;
        ProFeatureDimensionVisit(f, l2_dim_cb, nullptr, &dctx);
        item["dims"] = std::move(dctx.dims);
    }
    if (col->include_deps) {
        int *parents = nullptr;
        int pcount = 0;
        J parr = J::array();
        if (ProFeatureParentsGet(f, &parents, &pcount) == PRO_TK_NO_ERROR && parents) {
            for (int i = 0; i < pcount; ++i)
                parr.push_back(parents[i]);
            ProArrayFree(reinterpret_cast<ProArray *>(&parents));
        }
        item["parents"] = std::move(parr);
    }
    col->items.push_back(std::move(item));
    return PRO_TK_NO_ERROR;
}

// L3 topology collectors
struct TopoBuildCtx {
    ProMdl mdl = nullptr;
    ProSurface current_surf = nullptr;
    int current_surf_id = -1;
    int current_surf_feat_id = -1;
    bool current_surf_has_normal = false;
    double current_surf_normal[3] = {0, 0, 0};
    double scale = 1.0;
    bool collect_edges = true;
    bool compute_surface_area = true;
    bool compute_feat_names = true;
    ModelTopologyEntry *entry = nullptr;
    std::unordered_map<int, size_t> edge_index_by_id;
};

constexpr double kPi = 3.14159265358979323846;

ProError topo_edge_cb(ProEdge edge, ProError status, ProAppData data) {
    if (status != PRO_TK_NO_ERROR)
        return PRO_TK_NO_ERROR;
    auto *ctx = static_cast<TopoBuildCtx *>(data);
    int eid = -1;
    if (ProEdgeIdGet(edge, &eid) != PRO_TK_NO_ERROR || eid < 0)
        return PRO_TK_NO_ERROR;
    auto it = ctx->edge_index_by_id.find(eid);
    if (it != ctx->edge_index_by_id.end()) {
        TopoEdge &existing = ctx->entry->edges[it->second];
        if (ctx->current_surf_id >= 0 && existing.adj_surf_ids[0] != ctx->current_surf_id &&
            existing.adj_surf_ids[1] < 0) {
            existing.adj_surf_ids[1] = ctx->current_surf_id;
            existing.adj_feat_ids[1] = ctx->current_surf_feat_id;
            existing.adj_has_normal[1] = ctx->current_surf_has_normal;
            if (ctx->current_surf_has_normal) {
                memcpy(existing.adj_normals[1], ctx->current_surf_normal,
                       sizeof(existing.adj_normals[1]));
            }
        }
        return PRO_TK_NO_ERROR;
    }

    TopoEdge te;
    te.id = eid;
    te.adj_surf_ids[0] = ctx->current_surf_id;
    te.adj_feat_ids[0] = ctx->current_surf_feat_id;
    te.adj_has_normal[0] = ctx->current_surf_has_normal;
    if (ctx->current_surf_has_normal)
        memcpy(te.adj_normals[0], ctx->current_surf_normal, sizeof(te.adj_normals[0]));

    ProGeomitem gi = {};
    if (ProModelitemInit(ctx->mdl, eid, PRO_EDGE, &gi) == PRO_TK_NO_ERROR) {
        ProFeature owner_feat = {};
        if (ProGeomitemFeatureGet(&gi, &owner_feat) == PRO_TK_NO_ERROR)
            te.feature_id = owner_feat.id;
    }

    // Single ProEdgeDataGet yields curve_type + analytic length + exact local geometry (saves 2 RPCs/edge!)
    bool got_analytic_len = false;
    ProGeomitemdata *gdata = nullptr;
    if (ProEdgeDataGet(edge, &gdata) == PRO_TK_NO_ERROR && gdata && gdata->data.p_curve_data) {
        const ProCurvedata *cd = gdata->data.p_curve_data;
        const ProEnttype et = static_cast<ProEnttype>(cd->line.type);
        te.curve_type = curve_type_str(et);
        if (et == PRO_ENT_LINE) {
            te.geom_kind = TopoEdge::kLine;
            te.has_segment = true;
            for (int k = 0; k < 3; ++k) {
                te.end1[k] = cd->line.end1[k] * ctx->scale;
                te.end2[k] = cd->line.end2[k] * ctx->scale;
                te.midpoint[k] = 0.5 * (te.end1[k] + te.end2[k]);
            }
            double dx = te.end2[0] - te.end1[0];
            double dy = te.end2[1] - te.end1[1];
            double dz = te.end2[2] - te.end1[2];
            te.length_mm = std::sqrt(dx * dx + dy * dy + dz * dz);
            got_analytic_len = true;
            te.bbox.expand(te.end1[0], te.end1[1], te.end1[2]);
            te.bbox.expand(te.end2[0], te.end2[1], te.end2[2]);
        } else if (et == PRO_ENT_ARC) {
            te.geom_kind = TopoEdge::kArc;
            te.radius_mm = cd->arc.radius * ctx->scale;
            for (int k = 0; k < 3; ++k) {
                te.center[k] = cd->arc.origin[k] * ctx->scale;
                te.axis_v1[k] = cd->arc.vector1[k];
                te.axis_v2[k] = cd->arc.vector2[k];
            }
            te.plane_normal[0] = te.axis_v1[1] * te.axis_v2[2] - te.axis_v1[2] * te.axis_v2[1];
            te.plane_normal[1] = te.axis_v1[2] * te.axis_v2[0] - te.axis_v1[0] * te.axis_v2[2];
            te.plane_normal[2] = te.axis_v1[0] * te.axis_v2[1] - te.axis_v1[1] * te.axis_v2[0];
            te.start_angle = cd->arc.start_angle;
            te.end_angle = cd->arc.end_angle;
            double span = te.end_angle - te.start_angle;
            if (span < 0.0)
                span += 2.0 * kPi;
            if (span > 2.0 * kPi)
                span = 2.0 * kPi;
            te.length_mm = te.radius_mm * span;
            got_analytic_len = true;
            double mid_ang = te.start_angle + 0.5 * span;
            for (int k = 0; k < 3; ++k) {
                te.midpoint[k] = te.center[k] + te.radius_mm * (std::cos(mid_ang) * te.axis_v1[k] +
                                                                std::sin(mid_ang) * te.axis_v2[k]);
            }
            // Exact analytic 3D AABB for circular arc (endpoints + midpoint + per-axis extrema)
            auto expand_arc_ang = [&](double ang) {
                const double ca = std::cos(ang);
                const double sa = std::sin(ang);
                te.bbox.expand(te.center[0] + te.radius_mm * (ca * te.axis_v1[0] + sa * te.axis_v2[0]),
                               te.center[1] + te.radius_mm * (ca * te.axis_v1[1] + sa * te.axis_v2[1]),
                               te.center[2] + te.radius_mm * (ca * te.axis_v1[2] + sa * te.axis_v2[2]));
            };
            expand_arc_ang(te.start_angle);
            expand_arc_ang(te.start_angle + span);
            expand_arc_ang(mid_ang);
            const double two_pi = 2.0 * kPi;
            for (int k = 0; k < 3; ++k) {
                if (std::fabs(te.axis_v1[k]) < 1e-12 && std::fabs(te.axis_v2[k]) < 1e-12)
                    continue;
                double base_ang = std::atan2(te.axis_v2[k], te.axis_v1[k]);
                for (int half = 0; half < 2; ++half) {
                    double cand = base_ang + (half ? kPi : 0.0);
                    double delta = std::fmod(cand - te.start_angle, two_pi);
                    if (delta < 0.0)
                        delta += two_pi;
                    if (delta <= span + 1e-9)
                        expand_arc_ang(te.start_angle + delta);
                }
            }
        } else if (et == PRO_ENT_CIRCLE) {
            te.geom_kind = TopoEdge::kCircle;
            te.radius_mm = cd->circle.radius * ctx->scale;
            for (int k = 0; k < 3; ++k) {
                te.center[k] = cd->circle.center[k] * ctx->scale;
                te.plane_normal[k] = cd->circle.norm_axis_unit_vect[k];
                te.midpoint[k] = te.center[k];
            }
            te.length_mm = 2.0 * kPi * te.radius_mm;
            got_analytic_len = true;
            // Exact analytic 3D AABB for circle in plane with normal n: extent_k = r * sqrt(1 - n_k^2)
            double nlen = std::sqrt(te.plane_normal[0] * te.plane_normal[0] +
                                    te.plane_normal[1] * te.plane_normal[1] +
                                    te.plane_normal[2] * te.plane_normal[2]);
            double ex = te.radius_mm, ey = te.radius_mm, ez = te.radius_mm;
            if (nlen > 1e-9) {
                double nx = te.plane_normal[0] / nlen;
                double ny = te.plane_normal[1] / nlen;
                double nz = te.plane_normal[2] / nlen;
                ex = te.radius_mm * std::sqrt(std::max(0.0, 1.0 - nx * nx));
                ey = te.radius_mm * std::sqrt(std::max(0.0, 1.0 - ny * ny));
                ez = te.radius_mm * std::sqrt(std::max(0.0, 1.0 - nz * nz));
            }
            te.bbox.expand(te.center[0] - ex, te.center[1] - ey, te.center[2] - ez);
            te.bbox.expand(te.center[0] + ex, te.center[1] + ey, te.center[2] + ez);
        }
        ProGeomitemdataFree(&gdata);
    }

    if (!got_analytic_len) {
        double len = 0.0;
        if (ProEdgeLengthEval(edge, &len) == PRO_TK_NO_ERROR && std::isfinite(len))
            te.length_mm = len * ctx->scale;
    }

    // Fallback for spline/general edges: 3 cheap sample points (0.0, 0.5, 1.0) only!
    if (!te.bbox.valid()) {
        double ts[3] = {0.0, 0.5, 1.0};
        for (int i = 0; i < 3; ++i) {
            ProVector pt = {};
            if (ProEdgeXyzdataEval(edge, ts[i], pt, nullptr, nullptr, nullptr) == PRO_TK_NO_ERROR) {
                double px = pt[0] * ctx->scale, py = pt[1] * ctx->scale, pz = pt[2] * ctx->scale;
                te.bbox.expand(px, py, pz);
                if (i == 1) {
                    te.midpoint[0] = px;
                    te.midpoint[1] = py;
                    te.midpoint[2] = pz;
                }
            }
        }
    }
    if (!te.bbox.valid()) {
        te.bbox.expand(0, 0, 0);
    }

    ctx->edge_index_by_id[eid] = ctx->entry->edges.size();
    ctx->entry->edges.push_back(std::move(te));
    ctx->entry->edge_boxes.push_back(ctx->entry->edges.back().bbox);
    return PRO_TK_NO_ERROR;
}

ProError topo_contour_cb(ProContour contour, ProError status, ProAppData data) {
    if (status != PRO_TK_NO_ERROR)
        return PRO_TK_NO_ERROR;
    auto *ctx = static_cast<TopoBuildCtx *>(data);
    ProContourEdgeVisit(ctx->current_surf, contour, topo_edge_cb, nullptr, ctx);
    return PRO_TK_NO_ERROR;
}

ProError topo_surface_cb(ProSurface surf, ProError status, ProAppData data) {
    if (status != PRO_TK_NO_ERROR)
        return PRO_TK_NO_ERROR;
    auto *ctx = static_cast<TopoBuildCtx *>(data);
    int sid = -1;
    if (ProSurfaceIdGet(surf, &sid) != PRO_TK_NO_ERROR || sid < 0)
        return PRO_TK_NO_ERROR;

    TopoSurface ts;
    ts.id = sid;
    if (ctx->compute_surface_area) {
        double area = 0.0;
        if (ProSurfaceAreaEval(surf, &area) == PRO_TK_NO_ERROR && std::isfinite(area))
            ts.area_mm2 = area * ctx->scale * ctx->scale;
    }

    ProGeomitem gi = {};
    if (ProModelitemInit(ctx->mdl, sid, PRO_SURFACE, &gi) == PRO_TK_NO_ERROR) {
        ProFeature feat = {};
        if (ProGeomitemFeatureGet(&gi, &feat) == PRO_TK_NO_ERROR) {
            ts.feature_id = feat.id;
            if (ctx->compute_feat_names) {
                ProName fn = {};
                if (ProModelitemNameGet(&feat, fn) == PRO_TK_NO_ERROR)
                    ts.feature_name = utf8(fn);
                ProFeattype ft = PRO_FEAT_FIRST_FEAT;
                if (ProFeatureTypeGet(&feat, &ft) == PRO_TK_NO_ERROR)
                    ts.feature_type = feat_type_name(static_cast<int>(ft));
            }
        }
    }

    ProGeomitemdata *gdata = nullptr;
    if (ProSurfaceDataGet(surf, &gdata) == PRO_TK_NO_ERROR && gdata && gdata->data.p_surface_data) {
        const ProSurfacedata *sd = gdata->data.p_surface_data;
        ts.type = surface_type_str(sd->type);
        ts.orient = (sd->orient == PRO_SURF_ORIENT_OUT) ? 1 : -1;
        double s = ctx->scale;
        ts.bbox.expand(sd->xyz_min[0] * s, sd->xyz_min[1] * s, sd->xyz_min[2] * s);
        ts.bbox.expand(sd->xyz_max[0] * s, sd->xyz_max[1] * s, sd->xyz_max[2] * s);

        if (sd->type == PRO_SRF_PLANE) {
            ts.has_normal = true;
            double sign = static_cast<double>(ts.orient);
            for (int k = 0; k < 3; ++k) {
                ts.normal[k] = sd->srf_shape.plane.e3[k] * sign;
                ts.origin[k] = sd->srf_shape.plane.origin[k] * s;
            }
        } else if (sd->type == PRO_SRF_CYL) {
            ts.has_axis = true;
            ts.radius_mm = sd->srf_shape.cylinder.radius * s;
            for (int k = 0; k < 3; ++k) {
                ts.axis[k] = sd->srf_shape.cylinder.e3[k];
                ts.origin[k] = sd->srf_shape.cylinder.origin[k] * s;
            }
        } else if (sd->type == PRO_SRF_CONE) {
            ts.has_axis = true;
            for (int k = 0; k < 3; ++k) {
                ts.axis[k] = sd->srf_shape.cone.e3[k];
                ts.origin[k] = sd->srf_shape.cone.origin[k] * s;
            }
        }
        ProGeomitemdataFree(&gdata);
    }
    if (!ts.bbox.valid())
        ts.bbox.expand(0, 0, 0);

    // Collect edges on this surface's contours only when requested
    if (ctx->collect_edges) {
        ctx->current_surf = surf;
        ctx->current_surf_id = ts.id;
        ctx->current_surf_feat_id = ts.feature_id;
        ctx->current_surf_has_normal = ts.has_normal;
        if (ts.has_normal)
            memcpy(ctx->current_surf_normal, ts.normal, sizeof(ctx->current_surf_normal));
        ProSurfaceContourVisit(surf, topo_contour_cb, nullptr, ctx);
        ctx->current_surf = nullptr;
        ctx->current_surf_id = -1;
        ctx->current_surf_feat_id = -1;
        ctx->current_surf_has_normal = false;
    }

    ctx->entry->surfaces.push_back(std::move(ts));
    ctx->entry->surface_boxes.push_back(ctx->entry->surfaces.back().bbox);
    return PRO_TK_NO_ERROR;
}

} // namespace

// ============================================================================
// ModelTopologyEntry BVH ray occlusion helper (for inner/outer role)
// ============================================================================
bool ModelTopologyEntry::ray_hits_any_other_surface(const double orig[3], const double dir[3],
                                                    int ignore_surf_id, double max_t,
                                                    double min_self_t) const {
    if (tri_bvh.empty())
        return false;
    double inv_dir[3] = {
        std::fabs(dir[0]) > 1e-12 ? 1.0 / dir[0] : 1e12,
        std::fabs(dir[1]) > 1e-12 ? 1.0 / dir[1] : 1e12,
        std::fabs(dir[2]) > 1e-12 ? 1.0 / dir[2] : 1e12,
    };
    int stack[64];
    int sp = 0;
    stack[sp++] = 0;
    while (sp > 0) {
        int ni = stack[--sp];
        const BvhNode &nd = tri_bvh.nodes[static_cast<size_t>(ni)];
        if (!ray_aabb_intersect(orig, inv_dir, nd.box, max_t))
            continue;
        if (nd.count > 0) {
            for (int i = 0; i < nd.count; ++i) {
                const TopoTri &tri = triangles[static_cast<size_t>(
                    tri_bvh.item_indices[static_cast<size_t>(nd.start + i)])];
                double hit_t = 0.0;
                if (ray_triangle_hit_t(orig, dir, tri, max_t, hit_t)) {
                    if (tri.surface_id == ignore_surf_id && hit_t < min_self_t)
                        continue;
                    return true;
                }
            }
        } else {
            if (nd.left >= 0 && sp < 63) stack[sp++] = nd.left;
            if (nd.right >= 0 && sp < 63) stack[sp++] = nd.right;
        }
    }
    return false;
}

double ModelTopologyEntry::point_to_surface_dist(int surf_id, const double p[3],
                                                 const TopoSurface *sf_opt) const {
    auto it = surf_tri_indices.find(surf_id);
    if (it != surf_tri_indices.end() && !it->second.empty()) {
        double best_d2 = 1e30;
        for (int idx : it->second) {
            if (idx < 0 || static_cast<size_t>(idx) >= triangles.size())
                continue;
            const TopoTri &tri = triangles[static_cast<size_t>(idx)];
            double d2 = point_triangle_dist_sq(p, tri.v0, tri.v1, tri.v2);
            if (d2 < best_d2)
                best_d2 = d2;
        }
        if (best_d2 < 1e29)
            return std::sqrt(best_d2);
    }

    const TopoSurface *sf = sf_opt;
    if (!sf) {
        for (const auto &s : surfaces) {
            if (s.id == surf_id) {
                sf = &s;
                break;
            }
        }
    }
    if (!sf)
        return 1e15;

    double aabb_d2 = sf->bbox.dist_sq_to_point(p[0], p[1], p[2]);
    if (sf->has_normal) {
        double nlen = std::sqrt(sf->normal[0] * sf->normal[0] + sf->normal[1] * sf->normal[1] +
                                sf->normal[2] * sf->normal[2]);
        if (nlen > 1e-9) {
            double plane_d = std::fabs((p[0] - sf->origin[0]) * sf->normal[0] +
                                       (p[1] - sf->origin[1]) * sf->normal[1] +
                                       (p[2] - sf->origin[2]) * sf->normal[2]) /
                             nlen;
            return std::sqrt(std::max(aabb_d2, plane_d * plane_d));
        }
    }
    return std::sqrt(aabb_d2);
}

// Ultra-fast 2-RPC model signature (~2 ms) for L3 topology cache validation
uint64_t compute_fast_model_sig(ProMdl mdl) {
    if (!mdl)
        return 0;
    uint64_t h = 14695981039346656037ULL;
    const ProSolid solid = static_cast<ProSolid>(mdl);
    int *fids = nullptr;
    ProFeatStatus *fsts = nullptr;
    int nf = 0;
    ProArrayAlloc(0, sizeof(int), 1, reinterpret_cast<ProArray *>(&fids));
    ProArrayAlloc(0, sizeof(ProFeatStatus), 1, reinterpret_cast<ProArray *>(&fsts));
    if (ProSolidFeatstatusGet(solid, &fids, &fsts, &nf) == PRO_TK_NO_ERROR && fids && fsts) {
        h = fnv1a_update(h, &nf, sizeof(nf));
        h = fnv1a_update(h, fids, static_cast<size_t>(nf) * sizeof(int));
        h = fnv1a_update(h, fsts, static_cast<size_t>(nf) * sizeof(ProFeatStatus));
    }
    if (fids) ProArrayFree(reinterpret_cast<ProArray *>(&fids));
    if (fsts) ProArrayFree(reinterpret_cast<ProArray *>(&fsts));

    Pro3dPnt box[2] = {};
    if (ProSolidOutlineGet(solid, box) == PRO_TK_NO_ERROR) {
        int64_t qb[6] = {
            static_cast<int64_t>(std::llround(box[0][0] * 1e4)),
            static_cast<int64_t>(std::llround(box[0][1] * 1e4)),
            static_cast<int64_t>(std::llround(box[0][2] * 1e4)),
            static_cast<int64_t>(std::llround(box[1][0] * 1e4)),
            static_cast<int64_t>(std::llround(box[1][1] * 1e4)),
            static_cast<int64_t>(std::llround(box[1][2] * 1e4)),
        };
        h = fnv1a_update(h, qb, sizeof(qb));
    }
    return h == 0 ? 1ULL : h;
}

// ============================================================================
// Fast L1 summary & fingerprint (0 KB disk write, target 15~40 ms warm)
// Uses 1-shot ProSolidFeatstatusGet + per-model feat_type_cache to avoid
// 3*N cross-process RPC storms on 1000+ feature models.
// ============================================================================
bool compute_solid_geom_outline(ProMdl mdl, Pro3dPnt out_box[2]) {
    if (!mdl)
        return false;
    ProMdlType mt = PRO_MDL_UNUSED;
    if (ProMdlTypeGet(mdl, &mt) != PRO_TK_NO_ERROR)
        return false;
    if (mt != PRO_MDL_PART && mt != PRO_MDL_ASSEMBLY)
        return false;
    ProSolid solid = static_cast<ProSolid>(mdl);

    // 1. For solid parts: union active ProSolidBody outlines ONLY (strictly excludes leftover
    // sketches, curves, datums, CSYS, and removed/mirrored-away construction bodies!).
    if (mt == PRO_MDL_PART) {
        ProSolidBody *bodies = nullptr;
        if (ProSolidBodiesCollect(solid, &bodies) == PRO_TK_NO_ERROR && bodies) {
            int nb = 0;
            ProArraySizeGet(reinterpret_cast<ProArray>(bodies), &nb);
            Aabb3 ub;
            for (int i = 0; i < nb; ++i) {
                ProSolidBodyState st = PRO_BODY_STATE_NONE;
                if (ProSolidBodyStateGet(&bodies[i], &st) == PRO_TK_NO_ERROR &&
                    st == PRO_BODY_STATE_ACTIVE) {
                    ProOutline bb = {};
                    if (ProSolidBodyOutlineGet(&bodies[i], bb) == PRO_TK_NO_ERROR) {
                        ub.expand(bb[0][0], bb[0][1], bb[0][2]);
                        ub.expand(bb[1][0], bb[1][1], bb[1][2]);
                    }
                }
            }
            ProArrayFree(reinterpret_cast<ProArray *>(&bodies));
            if (ub.valid()) {
                for (int k = 0; k < 3; ++k) {
                    out_box[0][k] = ub.lo[k];
                    out_box[1][k] = ub.hi[k];
                }
                return true;
            }
        }
    }

    // 2. For assemblies or surface-only parts: ProSolidOutlineCompute excluding non-solid datums & curves.
    ProMatrix ident = {{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}};
    ProSolidOutlExclTypes excl[] = {
        PRO_OUTL_EXC_DATUM_PLANE, PRO_OUTL_EXC_DATUM_POINT, PRO_OUTL_EXC_DATUM_CSYS,
        PRO_OUTL_EXC_DATUM_AXES,  PRO_OUTL_EXC_ALL_CRVS,
    };
    if (ProSolidOutlineCompute(solid, ident, excl, 5, out_box) == PRO_TK_NO_ERROR)
        return true;

    return ProSolidOutlineGet(solid, out_box) == PRO_TK_NO_ERROR;
}

FastSummaryResult compute_fast_summary(ProMdl mdl, DaemonSessionState *session, bool full_types,
                                       bool include_ext_refs) {
    FastSummaryResult res;
    if (!mdl)
        return res;
    const auto t_start = std::chrono::steady_clock::now();

    ProMdlName mn = {};
    if (ProMdlMdlnameGet(mdl, mn) == PRO_TK_NO_ERROR)
        res.model_name = utf8(mn);
    ProMdlType mt = PRO_MDL_PART;
    ProMdlTypeGet(mdl, &mt);
    res.model_type = mdl_type_str(mt);
    ProPath orig = {};
    if (include_ext_refs && ProMdlOriginGet(mdl, orig) == PRO_TK_NO_ERROR)
        res.origin_path = utf8(orig);

    // 1. Units (1-2 calls; cached per model for fast reuse)
    ProUnitsystem us = {};
    if (ProMdlPrincipalunitsystemGet(mdl, &us) == PRO_TK_NO_ERROR) {
        if (us.name[0])
            res.units_system = utf8(us.name);
        ProUnititem lu = {};
        if (ProUnitsystemUnitGet(&us, PRO_UNITTYPE_LENGTH, &lu) == PRO_TK_NO_ERROR) {
            res.units_length = utf8(lu.name);
            res.mm_scale = unit_scale_to_mm(lu.name);
            if (session)
                session->mm_scale_cache[mdl] = res.mm_scale;
        }
    }

    const double s = res.mm_scale;
    const ProSolid solid = static_cast<ProSolid>(mdl);

    if (mt == PRO_MDL_PART || mt == PRO_MDL_ASSEMBLY) {
        // 2. Mass properties (1 call; fallback density=1.0 if missing material)
        const auto t_mass0 = std::chrono::steady_clock::now();
        ProMassProperty mp = {};
        ProError mperr = ProSolidMassPropertyWithDensityGet(solid, nullptr,
                                                            PRO_MP_DENS_USE_IF_MISSING, 1.0, &mp);
        if (mperr != PRO_TK_NO_ERROR)
            mperr = ProSolidMassPropertyGet(solid, nullptr, &mp);
        if (mperr == PRO_TK_NO_ERROR) {
            if (std::isfinite(mp.volume) && mp.volume > 0.0) {
                res.volume_mm3 = mp.volume * s * s * s;
                res.solid = true;
            }
            if (std::isfinite(mp.surface_area) && mp.surface_area > 0.0)
                res.area_mm2 = mp.surface_area * s * s;
            if (std::isfinite(mp.mass) && mp.mass > 0.0) {
                res.mass_known = true;
                res.mass_g = mp.mass;
            }
        }
        res.prof_mass_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                               std::chrono::steady_clock::now() - t_mass0)
                               .count();

        const auto t_meta0 = std::chrono::steady_clock::now();
        // 3 & 4. Bodies + active solid geometry bounding box (excludes leftover sketches/datums/curves!)
        bool got_bbox = false;
        Pro3dPnt box[2] = {};
        if (mt == PRO_MDL_PART) {
            ProSolidBody *bodies = nullptr;
            if (ProSolidBodiesCollect(solid, &bodies) == PRO_TK_NO_ERROR && bodies) {
                int nb = 0;
                ProArraySizeGet(reinterpret_cast<ProArray>(bodies), &nb);
                res.bodies_total = nb;
                Aabb3 ub;
                for (int i = 0; i < nb; ++i) {
                    ProSolidBodyState st = PRO_BODY_STATE_NONE;
                    if (ProSolidBodyStateGet(&bodies[i], &st) == PRO_TK_NO_ERROR &&
                        st == PRO_BODY_STATE_ACTIVE) {
                        res.active_bodies++;
                        ProOutline bb = {};
                        if (ProSolidBodyOutlineGet(&bodies[i], bb) == PRO_TK_NO_ERROR) {
                            ub.expand(bb[0][0], bb[0][1], bb[0][2]);
                            ub.expand(bb[1][0], bb[1][1], bb[1][2]);
                        }
                    }
                }
                ProArrayFree(reinterpret_cast<ProArray *>(&bodies));
                if (ub.valid()) {
                    for (int i = 0; i < 3; ++i) {
                        box[0][i] = ub.lo[i];
                        box[1][i] = ub.hi[i];
                    }
                    got_bbox = true;
                }
            }
            if (res.active_bodies > 0)
                res.solid = true;
        }
        if (!got_bbox) {
            ProMatrix ident = {{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}};
            ProSolidOutlExclTypes excl[] = {
                PRO_OUTL_EXC_DATUM_PLANE, PRO_OUTL_EXC_DATUM_POINT, PRO_OUTL_EXC_DATUM_CSYS,
                PRO_OUTL_EXC_DATUM_AXES,  PRO_OUTL_EXC_ALL_CRVS,
            };
            if (ProSolidOutlineCompute(solid, ident, excl, 5, box) == PRO_TK_NO_ERROR ||
                ProSolidOutlineGet(solid, box) == PRO_TK_NO_ERROR) {
                got_bbox = true;
            }
        }
        if (got_bbox) {
            for (int i = 0; i < 3; ++i) {
                res.bbox_min[i] = box[0][i] * s;
                res.bbox_max[i] = box[1][i] * s;
                res.bbox_mm[i] = std::max(0.0, (box[1][i] - box[0][i]) * s);
            }
        }

        // 5. Solid accuracy (1 call; skipped only on internal pre-save light check)
        if (include_ext_refs) {
            ProAccuracyType acc_type = PRO_ACCURACY_RELATIVE;
            double acc_val = 0.0;
            if (ProSolidAccuracyGet(solid, &acc_type, &acc_val) == PRO_TK_NO_ERROR) {
                if (acc_type == PRO_ACCURACY_ABSOLUTE) {
                    res.accuracy_type = "absolute";
                    res.accuracy_mm = acc_val * s;
                } else {
                    res.accuracy_type = "relative";
                    double max_dim =
                        std::max({res.bbox_mm[0], res.bbox_mm[1], res.bbox_mm[2], 1.0});
                    res.accuracy_mm = acc_val * max_dim;
                }
            }
        }

        // 6. External dependencies count & target model names (1 single RPC!)
        if (include_ext_refs && mt == PRO_MDL_PART) {
            ProMdlnameShortdata *deps = nullptr;
            ProMdlfileType *dep_types = nullptr;
            int dep_count = 0;
            if (ProMdlDependenciesDataList(mdl, &deps, &dep_types, &dep_count) == PRO_TK_NO_ERROR) {
                res.external_refs_count = dep_count;
                std::set<std::string> uniq_targets;
                std::string self_up = res.model_name;
                std::transform(self_up.begin(), self_up.end(), self_up.begin(),
                               [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
                if (deps) {
                    const int cap = std::min(dep_count, 256);
                    for (int k = 0; k < cap; ++k) {
                        std::string dn = utf8(deps[k].name);
                        if (dn.empty())
                            continue;
                        std::string dn_up = dn;
                        std::transform(dn_up.begin(), dn_up.end(), dn_up.begin(),
                                       [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
                        if (dn_up == self_up)
                            continue;
                        std::string ext = utf8(deps[k].type);
                        if (!ext.empty()) {
                            std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) {
                                return static_cast<char>(std::tolower(c));
                            });
                            uniq_targets.insert(dn + "." + ext);
                        } else {
                            uniq_targets.insert(dn);
                        }
                    }
                }
                res.external_refs_targets.assign(uniq_targets.begin(), uniq_targets.end());
                if (deps) ProArrayFree(reinterpret_cast<ProArray *>(&deps));
                if (dep_types) ProArrayFree(reinterpret_cast<ProArray *>(&dep_types));
            }
        }
        res.prof_meta_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                               std::chrono::steady_clock::now() - t_meta0)
                               .count();

        // 7. Batch feature status (1 single RPC!) + cached feature type lookup
        const auto t_feats0 = std::chrono::steady_clock::now();
        int *feat_ids = nullptr;
        ProFeatStatus *feat_statuses = nullptr;
        int num_feats = 0;
        ProArrayAlloc(0, sizeof(int), 1, reinterpret_cast<ProArray *>(&feat_ids));
        ProArrayAlloc(0, sizeof(ProFeatStatus), 1, reinterpret_cast<ProArray *>(&feat_statuses));
        ProError fserr = ProSolidFeatstatusGet(solid, &feat_ids, &feat_statuses, &num_feats);
        if (fserr == PRO_TK_NO_ERROR && feat_ids && feat_statuses) {
            auto *ft_map = session ? &session->feat_type_cache[mdl] : nullptr;
            uint64_t digest = 14695981039346656037ULL;
            uint64_t status_digest = 14695981039346656037ULL;
            res.features_total = num_feats;
            for (int i = 0; i < num_feats; ++i) {
                const int fid = feat_ids[i];
                const ProFeatStatus fs = feat_statuses[i];
                if (fs == PRO_FEAT_ACTIVE) {
                    res.features_active++;
                } else if (fs == PRO_FEAT_SUPPRESSED || fs == PRO_FEAT_FAMTAB_SUPPRESSED ||
                           fs == PRO_FEAT_SIMP_REP_SUPPRESSED || fs == PRO_FEAT_PROG_SUPPRESSED) {
                    res.features_suppressed++;
                } else if (fs == PRO_FEAT_UNREGENERATED) {
                    res.features_failed++;
                }

                // Only query ProFeatureIsIncomplete on suspicious non-active/non-suppressed features
                if (fs != PRO_FEAT_ACTIVE && fs != PRO_FEAT_SUPPRESSED &&
                    fs != PRO_FEAT_FAMTAB_SUPPRESSED && fs != PRO_FEAT_SIMP_REP_SUPPRESSED &&
                    fs != PRO_FEAT_PROG_SUPPRESSED) {
                    ProFeature fh = {};
                    fh.id = fid;
                    fh.type = PRO_FEATURE;
                    fh.owner = mdl;
                    ProBoolean inc = PRO_B_FALSE;
                    if (ProFeatureIsIncomplete(&fh, &inc) == PRO_TK_NO_ERROR && inc == PRO_B_TRUE)
                        res.features_incomplete++;
                }

                int pair[2] = {fid, static_cast<int>(fs)};
                status_digest = fnv1a_update(status_digest, pair, sizeof(pair));

                int ftype_int = 0;
                if (full_types) {
                    ftype_int = -1;
                    if (ft_map) {
                        auto it = ft_map->find(fid);
                        if (it != ft_map->end())
                            ftype_int = it->second;
                    }
                    if (ftype_int < 0) {
                        ProFeature fh = {};
                        fh.id = fid;
                        fh.type = PRO_FEATURE;
                        fh.owner = mdl;
                        ProFeattype ft = PRO_FEAT_FIRST_FEAT;
                        if (ProFeatureTypeGet(&fh, &ft) == PRO_TK_NO_ERROR) {
                            ftype_int = static_cast<int>(ft);
                            if (ft_map)
                                (*ft_map)[fid] = ftype_int;
                        } else {
                            ftype_int = 0;
                        }
                    }

                    const char *known_cstr = feat_type_name_cstr(ftype_int);
                    std::string tname =
                        known_cstr ? std::string(known_cstr) : feat_type_name(ftype_int);
                    if (tname == "other")
                        res.other_feature_count++;
                    res.feature_type_counts[tname]++;
                }

                int triple[3] = {fid, ftype_int, static_cast<int>(fs)};
                digest = fnv1a_update(digest, triple, sizeof(triple));
            }
            res.feature_digest = hex64(digest);
            res.feature_status_digest = hex64(status_digest);
        } else {
            // Fallback to visit if ProSolidFeatstatusGet is unsupported on this model
            L1FeatAccum acc;
            acc.res = &res;
            ProSolidFeatVisit(solid, l1_feat_visit_cb, nullptr, &acc);
            res.feature_digest = hex64(acc.digest);
            res.feature_status_digest = res.feature_digest;
        }
        if (feat_ids)
            ProArrayFree(reinterpret_cast<ProArray *>(&feat_ids));
        if (feat_statuses)
            ProArrayFree(reinterpret_cast<ProArray *>(&feat_statuses));
        res.prof_feats_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                std::chrono::steady_clock::now() - t_feats0)
                                .count();
    }
    (void)t_start;

    // 8. Deterministic state_hash (100% decoupled from ProMdlModificationVerify!)
    uint64_t sh = 14695981039346656037ULL;
    sh = fnv1a_str(sh, res.units_system);
    sh = fnv1a_str(sh, res.feature_digest);
    int64_t qvals[6] = {
        res.active_bodies,
        static_cast<int64_t>(std::llround(res.volume_mm3 * 1e4)),
        static_cast<int64_t>(std::llround(res.area_mm2 * 1e4)),
        static_cast<int64_t>(std::llround(res.bbox_mm[0] * 1e4)),
        static_cast<int64_t>(std::llround(res.bbox_mm[1] * 1e4)),
        static_cast<int64_t>(std::llround(res.bbox_mm[2] * 1e4)),
    };
    sh = fnv1a_update(sh, qvals, sizeof(qvals));
    res.state_hash = hex64(sh);
    return res;
}

// ============================================================================
// L3 ModelTopologyCache builder (single ProPartTessellate + flat AABB/BVH)
// ============================================================================
std::shared_ptr<ModelTopologyEntry> get_or_build_topology(DaemonSessionState &session, ProMdl mdl,
                                                          const std::string &state_hash,
                                                          bool &out_cache_hit,
                                                          bool need_tessellation,
                                                          bool need_edges,
                                                          uint64_t fast_sig,
                                                          const FastSummaryResult *summary_opt,
                                                          bool need_area) {
    const bool want_area = need_area || need_tessellation;
    if (auto cached = session.find_topo_cache(mdl, state_hash)) {
        if ((!need_tessellation || cached->has_tessellation) &&
            (!need_edges || cached->has_edges) && (!want_area || cached->has_surface_area)) {
            if (fast_sig != 0 && cached->fast_sig == 0)
                cached->fast_sig = fast_sig;
            if (summary_opt && !cached->cached_summary)
                cached->cached_summary = std::make_shared<FastSummaryResult>(*summary_opt);
            out_cache_hit = true;
            return cached;
        }
    }
    out_cache_hit = false;
    const auto t0 = std::chrono::steady_clock::now();

    auto entry = std::make_shared<ModelTopologyEntry>();
    entry->mdl = mdl;
    entry->state_hash = state_hash;
    entry->fast_sig = fast_sig;
    entry->has_tessellation = need_tessellation;
    entry->has_edges = need_edges;
    entry->has_surface_area = want_area;
    if (summary_opt)
        entry->cached_summary = std::make_shared<FastSummaryResult>(*summary_opt);

    double s = 1.0;
    auto sit = session.mm_scale_cache.find(mdl);
    if (sit != session.mm_scale_cache.end() && sit->second > 0.0) {
        s = sit->second;
    } else {
        InspectionLengthUnits lu = inspect_length_units(mdl);
        s = unit_scale_to_mm(lu.length.name);
        session.mm_scale_cache[mdl] = s;
    }

    Pro3dPnt box[2] = {};
    if (compute_solid_geom_outline(mdl, box) ||
        ProSolidOutlineGet(static_cast<ProSolid>(mdl), box) == PRO_TK_NO_ERROR) {
        entry->global_bbox.expand(box[0][0] * s, box[0][1] * s, box[0][2] * s);
        entry->global_bbox.expand(box[1][0] * s, box[1][1] * s, box[1][2] * s);
    }

    // 1. Single ProPartTessellate for closed triangle mesh + BVH + per-surface on-surface sample
    struct SurfSample {
        double max_area2 = -1.0;
        double pt[3] = {0, 0, 0};
        double normal[3] = {0, 0, 1};
    };
    std::unordered_map<int, SurfSample> surf_samples;

    ProMdlType mt = PRO_MDL_PART;
    ProMdlTypeGet(mdl, &mt);
    if (need_tessellation && mt == PRO_MDL_PART) {
        static const double kTopoTessTiers[3][2] = {
            {0.02, 0.5},
            {0.06, 0.5},
            {0.12, 0.3},
        };
        ProSurfaceTessellationData *tess = nullptr;
        int nsurf = 0;
        for (int tier = 0; tier < 3; ++tier) {
            ProSurfaceTessellationData *cand = nullptr;
            ProError terr = ProPartTessellate(static_cast<ProPart>(mdl), kTopoTessTiers[tier][0] / s,
                                              kTopoTessTiers[tier][1], PRO_B_FALSE, &cand);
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
        if (tess && nsurf > 0) {
            for (int i = 0; i < nsurf; ++i) {
                int sid = -1;
                if (tess[i].surface)
                    ProSurfaceIdGet(tess[i].surface, &sid);
                const int nf = tess[i].n_facets;
                const int nv = tess[i].n_vertices;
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

                    // Track largest triangle centroid & outward normal per surface for BVH hemisphere rays
                    double e1[3] = {tri.v1[0] - tri.v0[0], tri.v1[1] - tri.v0[1],
                                    tri.v1[2] - tri.v0[2]};
                    double e2[3] = {tri.v2[0] - tri.v0[0], tri.v2[1] - tri.v0[1],
                                    tri.v2[2] - tri.v0[2]};
                    double cr[3] = {e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2],
                                    e1[0] * e2[1] - e1[1] * e2[0]};
                    double area2 = cr[0] * cr[0] + cr[1] * cr[1] + cr[2] * cr[2];
                    auto &smp = surf_samples[sid];
                    if (area2 > smp.max_area2) {
                        smp.max_area2 = area2;
                        for (int k = 0; k < 3; ++k)
                            smp.pt[k] = (tri.v0[k] + tri.v1[k] + tri.v2[k]) / 3.0;
                        double nx = cr[0], ny = cr[1], nz = cr[2];
                        if (tess[i].normals) {
                            double anx = (tess[i].normals[i0][0] + tess[i].normals[i1][0] +
                                          tess[i].normals[i2][0]);
                            double any = (tess[i].normals[i0][1] + tess[i].normals[i1][1] +
                                          tess[i].normals[i2][1]);
                            double anz = (tess[i].normals[i0][2] + tess[i].normals[i1][2] +
                                          tess[i].normals[i2][2]);
                            if (anx * anx + any * any + anz * anz > 1e-12) {
                                nx = anx;
                                ny = any;
                                nz = anz;
                            }
                        }
                        double nl = std::sqrt(nx * nx + ny * ny + nz * nz);
                        if (nl > 1e-12) {
                            smp.normal[0] = nx / nl;
                            smp.normal[1] = ny / nl;
                            smp.normal[2] = nz / nl;
                        }
                    }

                    int tri_idx = static_cast<int>(entry->triangles.size());
                    entry->triangles.push_back(tri);
                    entry->tri_boxes.push_back(tb);
                    if (sid >= 0)
                        entry->surf_tri_indices[sid].push_back(tri_idx);
                }
            }
            ProPartTessellationFree(&tess);
        }
        entry->tri_bvh.build(entry->tri_boxes);
    }

    // 2. Per-surface analytic metadata + edges (zero edge_near_polylines!)
    TopoBuildCtx bctx;
    bctx.mdl = mdl;
    bctx.scale = s;
    bctx.collect_edges = need_edges;
    bctx.compute_surface_area = want_area;
    bctx.compute_feat_names = need_tessellation;
    bctx.entry = entry.get();
    ProSolidSurfaceVisit(static_cast<ProSolid>(mdl), topo_surface_cb, nullptr, &bctx);

    // 3. Deterministic surface role assignment (top|bottom|side|inner|outer):
    // Dual-proof for inner|outer:
    //   Proof 1: ProGeomitemFeatureGet belongs to PRO_FEAT_SHELL -> direct inner.
    //   Proof 2: BVH external hemisphere 6-ray occlusion (>65%, i.e. >=4/6 hits -> inner; else outer).
    const double tol_z = 0.05;
    constexpr double kCos45 = 0.7071067811865475;
    constexpr double kSin45 = 0.7071067811865475;
    for (auto &sf : entry->surfaces) {
        if (sf.feature_type == "shell") {
            sf.is_inner = true;
            sf.occlusion_ratio = 1.0;
            sf.role = "inner";
            continue;
        }
        // Compute external hemisphere 6-ray occlusion on BVH when available
        bool bvh_inner = false;
        if (!entry->tri_bvh.empty()) {
            double c[3] = {sf.bbox.center(0), sf.bbox.center(1), sf.bbox.center(2)};
            double n[3] = {0, 0, 1};
            bool have_n = false;
            auto it_s = surf_samples.find(sf.id);
            if (it_s != surf_samples.end() && it_s->second.max_area2 >= 0.0) {
                memcpy(c, it_s->second.pt, sizeof(c));
                memcpy(n, it_s->second.normal, sizeof(n));
                have_n = true;
                // Align sampled normal with exact analytic outward normal when planar
                if (sf.has_normal) {
                    double d = n[0] * sf.normal[0] + n[1] * sf.normal[1] + n[2] * sf.normal[2];
                    if (d < 0.0) {
                        n[0] = -n[0];
                        n[1] = -n[1];
                        n[2] = -n[2];
                    }
                }
            } else if (sf.has_normal) {
                memcpy(n, sf.normal, sizeof(n));
                have_n = true;
            }
            if (have_n) {
                double orig[3] = {c[0] + n[0] * 0.02, c[1] + n[1] * 0.02, c[2] + n[2] * 0.02};
                // Build orthonormal tangent basis (u, v) perpendicular to outward normal n
                double arb[3] = {std::fabs(n[0]) < 0.9 ? 1.0 : 0.0,
                                 std::fabs(n[0]) < 0.9 ? 0.0 : 1.0, 0.0};
                double u[3] = {n[1] * arb[2] - n[2] * arb[1], n[2] * arb[0] - n[0] * arb[2],
                               n[0] * arb[1] - n[1] * arb[0]};
                double ul = std::sqrt(u[0] * u[0] + u[1] * u[1] + u[2] * u[2]);
                if (ul > 1e-12) {
                    u[0] /= ul;
                    u[1] /= ul;
                    u[2] /= ul;
                }
                double v[3] = {n[1] * u[2] - n[2] * u[1], n[2] * u[0] - n[0] * u[2],
                               n[0] * u[1] - n[1] * u[0]};
                double rays[6][3];
                memcpy(rays[0], n, sizeof(rays[0]));
                for (int r = 0; r < 5; ++r) {
                    double ang = (2.0 * kPi * static_cast<double>(r)) / 5.0;
                    double ca = std::cos(ang), sa = std::sin(ang);
                    for (int k = 0; k < 3; ++k)
                        rays[r + 1][k] = kCos45 * n[k] + kSin45 * (ca * u[k] + sa * v[k]);
                }
                int hits = 0;
                for (int r = 0; r < 6; ++r) {
                    if (entry->ray_hits_any_other_surface(orig, rays[r], sf.id))
                        hits++;
                }
                sf.occlusion_ratio = static_cast<double>(hits) / 6.0;
                if (hits >= 4) { // >= 66.7% (> 65%) occluded -> inner cavity surface
                    bvh_inner = true;
                }
            }
        }
        if (bvh_inner) {
            sf.is_inner = true;
            sf.role = "inner";
            continue;
        }
        sf.is_inner = false;
        if (sf.has_normal && entry->global_bbox.valid()) {
            if (sf.normal[2] > 0.95 && std::fabs(sf.bbox.hi[2] - entry->global_bbox.hi[2]) <= tol_z) {
                sf.role = "top";
                continue;
            }
            if (sf.normal[2] < -0.95 && std::fabs(sf.bbox.lo[2] - entry->global_bbox.lo[2]) <= tol_z) {
                sf.role = "bottom";
                continue;
            }
        }
        sf.role = (sf.has_normal && std::fabs(sf.normal[2]) < 0.25) ? "side" : "outer";
    }

    entry->surface_bvh.build(entry->surface_boxes);
    entry->edge_bvh.build(entry->edge_boxes);
    entry->build_ms = static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(
                                           std::chrono::steady_clock::now() - t0)
                                           .count());

    session.put_topo_cache(entry);
    return entry;
}

// ============================================================================
// Command handlers
// ============================================================================
J handle_v2_ping(JobContext &ctx, const J &) {
    ProConnectionId cid = {};
    if (ProEngineerConnectIdGet(cid) != PRO_TK_NO_ERROR) {
        ctx.session.ctrl_probe.creo_alive = false;
        ctx.session.running = false;
        return ctx.err("DAEMON_UNAVAILABLE", "Creo Toolkit session disconnected.", "ping");
    }
    int win_id = -1;
    bool gui_avail = (ProWindowCurrentGet(&win_id) == PRO_TK_NO_ERROR && win_id >= 0);
    ctx.session.ctrl_probe.gui_available = gui_avail;
    return ctx.ok({
        {"pid", GetCurrentProcessId()},
        {"connect_id", std::string(cid)},
        {"session_fingerprint", ctx.session.ctrl_probe.session_fingerprint},
        {"creo_release_numeric", ctx.session.ctrl_probe.creo_release_numeric},
        {"gui_available", gui_avail},
        {"daemon_loaded_count", ctx.session.loaded_lru.size()},
        {"topo_cache_count", ctx.session.topo_cache.size()},
        {"protocol_version", 2},
    });
}

J handle_v2_session(JobContext &ctx, const J &req) {
    const std::string action = req.value("action", "status");
    ctx.set_stage("session_" + action);

    if (action == "shutdown") {
        ctx.session.running = false;
        return ctx.ok({{"stopping", true}});
    }

    if (action == "status" || action == "list") {
        ProMdl cur = nullptr;
        ProMdlCurrentGet(&cur);
        J active_obj = nullptr;
        J models = J::array();
        const ProMdlType types[3] = {PRO_MDL_PART, PRO_MDL_ASSEMBLY, PRO_MDL_DRAWING};
        for (ProMdlType mt : types) {
            ProMdl *arr = nullptr;
            int cnt = 0;
            if (ProSessionMdlList(mt, &arr, &cnt) == PRO_TK_NO_ERROR && arr) {
                for (int i = 0; i < cnt; ++i) {
                    ProMdlName mn = {};
                    ProMdlMdlnameGet(arr[i], mn);
                    ProPath orig = {};
                    ProMdlOriginGet(arr[i], orig);
                    ProBoolean mod = PRO_B_FALSE;
                    ProMdlModificationVerify(arr[i], &mod);
                    J entry = {
                        {"name", utf8(mn)},
                        {"type", mdl_type_str(mt)},
                        {"path", utf8(orig)},
                        {"modified", mod == PRO_B_TRUE},
                        {"is_active", arr[i] == cur},
                        {"loaded_by_daemon", ctx.session.is_daemon_loaded(arr[i])},
                    };
                    if (arr[i] == cur)
                        active_obj = entry;
                    models.push_back(std::move(entry));
                }
                ProArrayFree(reinterpret_cast<ProArray *>(&arr));
            }
        }
        ProPath cwd = {};
        ProDirectoryCurrentGet(cwd);
        int win_id = -1;
        bool gui_avail = (ProWindowCurrentGet(&win_id) == PRO_TK_NO_ERROR && win_id >= 0);
        if (action == "list") {
            return ctx.ok({{"models", std::move(models)}, {"active_model", active_obj}});
        }
        return ctx.ok({
            {"connect_id", ctx.session.ctrl_probe.connect_id},
            {"session_fingerprint", ctx.session.ctrl_probe.session_fingerprint},
            {"creo_release_numeric", ctx.session.ctrl_probe.creo_release_numeric},
            {"gui_available", gui_avail},
            {"active_model", active_obj.is_object() ? active_obj["name"] : J(nullptr)},
            {"active_model_info", active_obj},
            {"work_dir", utf8(cwd)},
            {"loaded_models_count", models.size()},
            {"daemon_lru_count", ctx.session.loaded_lru.size()},
            {"open_models", [&]() {
                 J names = J::array();
                 for (const auto &m : models)
                     names.push_back(m["name"]);
                 return names;
             }()},
        });
    }

    if (action == "exists") {
        std::string target = req.value("target", "");
        if (target.empty())
            return ctx.err("VALIDATION_ERROR", "target is required for session action=exists");
        std::wstring rp, mname;
        ProMdlType mt = PRO_MDL_PART;
        DaemonSessionState::parse_target_spec(target, rp, mname, mt);
        ProMdlName mn = {};
        wcscpy_s(mn, PRO_MDLNAME_SIZE, mname.c_str());
        ProMdl existing = nullptr;
        ProMdlfileType ft = (mt == PRO_MDL_ASSEMBLY)  ? PRO_MDLFILE_ASSEMBLY
                            : (mt == PRO_MDL_DRAWING) ? PRO_MDLFILE_DRAWING
                                                      : PRO_MDLFILE_PART;
        bool exists = (ProMdlnameInit(mn, ft, &existing) == PRO_TK_NO_ERROR && existing != nullptr);
        return ctx.ok({{"exists", exists}, {"name", utf8(mname)}, {"type", mdl_type_str(mt)}});
    }

    if (action == "open") {
        std::string target = req.value("target", "");
        if (target.empty())
            return ctx.err("VALIDATION_ERROR", "target is required for session action=open");
        ProMdl mdl = nullptr;
        bool loaded_by_daemon = false;
        std::string errmsg;
        ProError err = ctx.session.resolve_or_load_model(target, mdl, loaded_by_daemon, errmsg);
        if (err != PRO_TK_NO_ERROR || !mdl)
            return ctx.err("VALIDATION_ERROR", errmsg, "session_open", static_cast<int>(err));
        FastSummaryResult fs = compute_fast_summary(mdl, &ctx.session);
        return ctx.ok({{"model",
                        {{"name", fs.model_name},
                         {"type", fs.model_type},
                         {"path", fs.origin_path},
                         {"state_hash", fs.state_hash}}},
                       {"loaded_by_daemon", loaded_by_daemon}});
    }

    if (action == "close" || action == "erase") {
        std::string target = req.value("target", "");
        bool force = req.value("force_erase", false);
        if (target.empty())
            return ctx.err("VALIDATION_ERROR", "target is required for session action=" + action);
        std::wstring rp, mname;
        ProMdlType mt = PRO_MDL_PART;
        DaemonSessionState::parse_target_spec(target, rp, mname, mt);
        ProMdlName mn = {};
        wcscpy_s(mn, PRO_MDLNAME_SIZE, mname.c_str());
        ProMdl mdl = nullptr;
        ProMdlfileType ft = (mt == PRO_MDL_ASSEMBLY)  ? PRO_MDLFILE_ASSEMBLY
                            : (mt == PRO_MDL_DRAWING) ? PRO_MDLFILE_DRAWING
                                                      : PRO_MDLFILE_PART;
        if (ProMdlnameInit(mn, ft, &mdl) != PRO_TK_NO_ERROR || !mdl)
            return ctx.ok({{"erased", false},
                           {"name", utf8(mname)},
                           {"reason", "not_in_session"},
                           {"absence_verified", true}});

        ProBoolean mod = PRO_B_FALSE;
        ProMdlModificationVerify(mdl, &mod);
        if (mod == PRO_B_TRUE && !force) {
            return ctx.ok({{"erased", false},
                           {"name", utf8(mname)},
                           {"skipped_modified", true},
                           {"reason", "model_has_unsaved_modifications"},
                           {"absence_verified", false}});
        }

        auto name_absent = [&]() -> bool {
            ProMdl probe = nullptr;
            return ProMdlnameInit(mn, ft, &probe) != PRO_TK_NO_ERROR || !probe;
        };

        // Dual-query absence: ProMdlnameInit + ProSessionMdlList name scan.
        // NEVER report erased=true while the model remains observable.
        auto name_absent_dual = [&]() -> bool {
            if (!name_absent())
                return false;
            ProMdl *arr = nullptr;
            int cnt = 0;
            ProError listed = ProSessionMdlList(mt, &arr, &cnt);
            if (listed == PRO_TK_E_NOT_FOUND || cnt <= 0 || !arr)
                return true;
            if (listed != PRO_TK_NO_ERROR)
                return false;
            bool found = false;
            for (int i = 0; i < cnt; ++i) {
                if (!arr[i])
                    continue;
                ProMdlName other = {};
                if (ProMdlMdlnameGet(arr[i], other) == PRO_TK_NO_ERROR &&
                    _wcsicmp(other, mname.c_str()) == 0) {
                    found = true;
                    break;
                }
            }
            ProArrayFree(reinterpret_cast<ProArray *>(&arr));
            return !found;
        };

        // Display any other session model so victim is no longer current.
        // If the victim is sole-active, create an ephemeral scratch PART and
        // ProMdlDisplay it so the base window attaches to scratch instead.
        // Avoid ProWindowCurrentClose/ProEventProcess here: in async daemon RPC
        // they can hang waiting for Creo while the job still holds the pipe.
        ProMdl scratch_mdl = nullptr;
        auto demote_if_current = [&](ProMdl victim) {
            ProMdl cur = nullptr;
            if (ProMdlCurrentGet(&cur) != PRO_TK_NO_ERROR || !cur || cur != victim)
                return;
            const ProMdlType types[3] = {PRO_MDL_PART, PRO_MDL_ASSEMBLY, PRO_MDL_DRAWING};
            for (ProMdlType t : types) {
                ProMdl *arr = nullptr;
                int cnt = 0;
                if (ProSessionMdlList(t, &arr, &cnt) != PRO_TK_NO_ERROR || !arr)
                    continue;
                bool switched = false;
                for (int i = 0; i < cnt; ++i) {
                    if (arr[i] && arr[i] != victim && arr[i] != scratch_mdl) {
                        ProMdlDisplay(arr[i]);
                        switched = true;
                        break;
                    }
                }
                ProArrayFree(reinterpret_cast<ProArray *>(&arr));
                if (switched)
                    return;
            }
            if (mt == PRO_MDL_DRAWING)
                return;
            if (!scratch_mdl) {
                ProMdlName scratch_mn = {};
                unsigned tick = static_cast<unsigned>(GetTickCount() & 0xFFFFFF);
                swprintf_s(scratch_mn, L"MCP_ERASE_%u", tick);
                ProSolid scratch = nullptr;
                ProError cerr =
                    ProSolidMdlnameCreate(scratch_mn, PRO_MDLFILE_PART, &scratch);
                if (cerr == PRO_TK_E_FOUND) {
                    swprintf_s(scratch_mn, L"MCP_ERASE_%u", tick ^ 0xA5u);
                    cerr = ProSolidMdlnameCreate(scratch_mn, PRO_MDLFILE_PART, &scratch);
                }
                if (cerr == PRO_TK_NO_ERROR && scratch)
                    scratch_mdl = reinterpret_cast<ProMdl>(scratch);
            }
            if (scratch_mdl)
                ProMdlDisplay(scratch_mdl);
        };

        // Detach model from its window without killing the Creo main/base window.
        // ProWindowDelete fails on the currently active window (PRO_TK_BAD_CONTEXT)
        // and does not delete the base window. After demote/scratch, victim should
        // no longer be current — then Delete on a secondary window is safe.
        // For still-current / base: Clear graphics only (never Delete/CurrentClose).
        // Drawing windows: Clear only — Delete/CurrentClose AV on Creo 12.4.
        auto detach_from_window = [&](ProMdl victim) {
            int wid = -1;
            if (ProMdlWindowGet(victim, &wid) != PRO_TK_NO_ERROR || wid < 0)
                return;
            int cur_wid = -1;
            const bool is_current =
                (ProWindowCurrentGet(&cur_wid) == PRO_TK_NO_ERROR && cur_wid == wid);
            if (!is_current && mt != PRO_MDL_DRAWING) {
                ProWindowDelete(wid);
                return;
            }
            ProWindowClear(wid);
        };

        auto collect_referencing_assemblies = [&](ProMdl self) -> J {
            J refs = J::array();
            ProMdl *list = nullptr;
            int count = 0;
            ProError listed = ProSessionMdlList(PRO_MDL_ASSEMBLY, &list, &count);
            if (listed != PRO_TK_NO_ERROR || !list)
                return refs;
            for (int i = 0; i < count; ++i) {
                if (!list[i] || list[i] == self)
                    continue;
                ProMdlnameShortdata *names = nullptr;
                ProMdlfileType *types = nullptr;
                int dep_count = 0;
                ProError code =
                    ProMdlDependenciesDataList(list[i], &names, &types, &dep_count);
                if (code != PRO_TK_NO_ERROR || !names) {
                    if (names)
                        ProArrayFree(reinterpret_cast<ProArray *>(&names));
                    if (types)
                        ProArrayFree(reinterpret_cast<ProArray *>(&types));
                    continue;
                }
                bool hits = false;
                for (int j = 0; j < dep_count; ++j) {
                    if (_wcsicmp(names[j].name, mname.c_str()) == 0) {
                        hits = true;
                        break;
                    }
                }
                if (hits) {
                    ProMdlName an = {};
                    if (ProMdlMdlnameGet(list[i], an) == PRO_TK_NO_ERROR)
                        refs.push_back(utf8(an));
                }
                ProArrayFree(reinterpret_cast<ProArray *>(&names));
                ProArrayFree(reinterpret_cast<ProArray *>(&types));
            }
            ProArrayFree(reinterpret_cast<ProArray *>(&list));
            return refs;
        };

        auto erase_scratch_if_any = [&]() {
            if (!scratch_mdl)
                return;
            ProMdl s = scratch_mdl;
            scratch_mdl = nullptr;
            int wid = -1;
            if (ProMdlWindowGet(s, &wid) == PRO_TK_NO_ERROR && wid >= 0) {
                int cur_wid = -1;
                const bool is_current =
                    (ProWindowCurrentGet(&cur_wid) == PRO_TK_NO_ERROR && cur_wid == wid);
                if (!is_current)
                    ProWindowDelete(wid);
                else
                    ProWindowClear(wid);
            }
            ProMdlEraseNotDisplayed();
            ProMdlErase(s);
        };

        // Active-model erase: demote via scratch/other model, detach window, then
        // EraseNotDisplayed + ProMdlErase; confirm with dual-query absence.
        ProError eerr = PRO_TK_NO_ERROR;
        bool absent = false;
        bool in_window = false;
        J open_assemblies = J::array();
        for (int attempt = 0; attempt < 24 && !absent; ++attempt) {
            ProMdl cur_handle = nullptr;
            if (ProMdlnameInit(mn, ft, &cur_handle) != PRO_TK_NO_ERROR || !cur_handle) {
                absent = true;
                break;
            }
            demote_if_current(cur_handle);
            ctx.session.forget_loaded(cur_handle);
            detach_from_window(cur_handle);
            ProMdlEraseNotDisplayed();
            eerr = ProMdlErase(cur_handle);
            if (name_absent_dual()) {
                absent = true;
                break;
            }
            // Still present: clear again if still window-bound, then re-erase.
            ProMdl again = nullptr;
            if (ProMdlnameInit(mn, ft, &again) == PRO_TK_NO_ERROR && again) {
                detach_from_window(again);
                ProMdlEraseNotDisplayed();
                eerr = ProMdlErase(again);
            }
            if (name_absent_dual()) {
                absent = true;
                break;
            }
            Sleep(50);
        }

        erase_scratch_if_any();

        if (!absent) {
            ProMdl leftover = nullptr;
            if (ProMdlnameInit(mn, ft, &leftover) == PRO_TK_NO_ERROR && leftover) {
                int wid = -1;
                in_window =
                    (ProMdlWindowGet(leftover, &wid) == PRO_TK_NO_ERROR && wid >= 0);
                open_assemblies = collect_referencing_assemblies(leftover);
            }
        }

        J reason = nullptr;
        if (!absent) {
            if (!open_assemblies.empty() || eerr == PRO_TK_E_IN_USE)
                reason = "assembly_referenced";
            else if (in_window)
                reason = "window_occupied";
            else
                reason = "erase_unconfirmed";
        }

        return ctx.ok({{"erased", absent},
                       {"name", utf8(mname)},
                       {"tk_code", static_cast<int>(eerr)},
                       {"absence_verified", absent},
                       {"in_window", in_window},
                       {"open_assemblies", open_assemblies},
                       {"reason", reason}});
    }


    if (action == "purge") {
        namespace fs = std::filesystem;
        std::string wdir = req.value("work_dir", "");
        fs::path dir;
        if (wdir.empty()) {
            ProPath cwd = {};
            ProDirectoryCurrentGet(cwd);
            dir = fs::path(cwd);
        } else {
            dir = fs::path(wide(wdir));
        }
        std::error_code ec;
        if (!fs::is_directory(dir, ec))
            return ctx.err("VALIDATION_ERROR", "work_dir is not an existing directory: " + wdir);

        // Group versioned Creo files <base>.<ver> and remove all but the highest version
        std::map<std::wstring, std::vector<std::pair<int, fs::path>>> groups;
        for (const auto &entry : fs::directory_iterator(dir, ec)) {
            if (!entry.is_regular_file(ec))
                continue;
            std::wstring fn = entry.path().filename().wstring();
            size_t dot = fn.rfind(L'.');
            if (dot == std::wstring::npos || dot + 1 >= fn.size())
                continue;
            std::wstring ver_str = fn.substr(dot + 1);
            if (!std::all_of(ver_str.begin(), ver_str.end(),
                             [](wchar_t c) { return c >= L'0' && c <= L'9'; }))
                continue;
            std::wstring base = fn.substr(0, dot);
            std::wstring base_low = base;
            for (auto &c : base_low)
                c = towlower(c);
            if (base_low.size() < 4)
                continue;
            std::wstring ext = base_low.substr(base_low.size() - 4);
            if (ext != L".prt" && ext != L".asm" && ext != L".drw")
                continue;
            groups[base_low].push_back({_wtoi(ver_str.c_str()), entry.path()});
        }

        int deleted = 0;
        uint64_t freed = 0;
        for (auto &[base, list] : groups) {
            if (list.size() <= 1)
                continue;
            std::sort(list.begin(), list.end(),
                      [](const auto &a, const auto &b) { return a.first < b.first; });
            for (size_t i = 0; i + 1 < list.size(); ++i) {
                std::error_code sz_ec, rm_ec;
                auto sz = fs::file_size(list[i].second, sz_ec);
                if (fs::remove(list[i].second, rm_ec)) {
                    deleted++;
                    if (!sz_ec)
                        freed += sz;
                }
            }
        }
        return ctx.ok({{"work_dir", utf8(dir.wstring())},
                       {"deleted_files", deleted},
                       {"freed_bytes", freed}});
    }

    if (action == "restore_checkpoint") {
        namespace fs = std::filesystem;
        std::string target = req.value("target", "");
        std::string ckpt = req.value("checkpoint_file", "");
        if (target.empty() || ckpt.empty())
            return ctx.err("VALIDATION_ERROR",
                           "target and checkpoint_file are required for restore_checkpoint");
        std::wstring raw_path, mname;
        ProMdlType mt = PRO_MDL_PART;
        DaemonSessionState::parse_target_spec(target, raw_path, mname, mt);
        fs::path ckpt_p(wide(ckpt));
        std::error_code ec;
        if (!fs::is_regular_file(ckpt_p, ec))
            return ctx.err("VALIDATION_ERROR", "checkpoint_file not found: " + ckpt);

        // Erase in-session dirty model
        ProMdlName mn = {};
        wcscpy_s(mn, PRO_MDLNAME_SIZE, mname.c_str());
        ProMdl existing = nullptr;
        ProMdlfileType ft = (mt == PRO_MDL_ASSEMBLY) ? PRO_MDLFILE_ASSEMBLY : PRO_MDLFILE_PART;
        if (ProMdlnameInit(mn, ft, &existing) == PRO_TK_NO_ERROR && existing) {
            ctx.session.forget_loaded(existing);
            ProMdlErase(existing);
        }

        // Copy checkpoint back to target path (overwrite latest or base file)
        std::wstring dest_disk = DaemonSessionState::resolve_disk_file(raw_path);
        if (dest_disk.empty())
            dest_disk = raw_path;
        fs::path dest_p(dest_disk);
        fs::create_directories(dest_p.parent_path(), ec);
        if (!fs::copy_file(ckpt_p, dest_p, fs::copy_options::overwrite_existing, ec)) {
            return ctx.err("UNKNOWN_OUTCOME",
                           "Failed to restore checkpoint file: " + ec.message(),
                           "restore_checkpoint");
        }

        // Reload and regenerate to prove valid state
        ProMdl reloaded = nullptr;
        bool loaded_by_daemon = false;
        std::string errmsg;
        ProError lerr =
            ctx.session.resolve_or_load_model(utf8(dest_p.wstring()), reloaded, loaded_by_daemon,
                                              errmsg);
        if (lerr != PRO_TK_NO_ERROR || !reloaded)
            return ctx.err("UNKNOWN_OUTCOME", "Reload after checkpoint restore failed: " + errmsg,
                           "restore_checkpoint", static_cast<int>(lerr));
        ProSolidRegenerate(static_cast<ProSolid>(reloaded), PRO_REGEN_NO_FLAGS);
        FastSummaryResult fs_res = compute_fast_summary(reloaded, &ctx.session);
        return ctx.ok({{"restored", true},
                       {"model",
                        {{"name", fs_res.model_name},
                         {"type", fs_res.model_type},
                         {"path", fs_res.origin_path},
                         {"state_hash", fs_res.state_hash}}},
                       {"summary", fs_res.to_summary_json()},
                       {"fingerprint", fs_res.to_fingerprint_json()}});
    }

    return ctx.err("VALIDATION_ERROR", "Unsupported session action: " + action);
}

J handle_v2_fast_inspect(JobContext &ctx, const J &req) {
    const std::string target = req.value("target", "");
    const std::string level = req.value("level", "summary");
    if (target.empty())
        return ctx.err("VALIDATION_ERROR", "target is required for v2_fast_inspect");

    ctx.set_stage("inspect_load");
    const auto t_load0 = std::chrono::steady_clock::now();
    ProMdl mdl = nullptr;
    bool loaded_by_daemon = false;
    std::string errmsg;
    ProError err = ctx.session.resolve_or_load_model(target, mdl, loaded_by_daemon, errmsg);
    if (err != PRO_TK_NO_ERROR || !mdl)
        return ctx.err("VALIDATION_ERROR", errmsg, "inspect_load", static_cast<int>(err));
    const long long load_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                  std::chrono::steady_clock::now() - t_load0)
                                  .count();

    // Fast-path for level=="topology" cache hit: validate via 2-RPC fast_sig (~2ms) and skip 32ms mass query!
    std::shared_ptr<ModelTopologyEntry> prehit_topo;
    uint64_t fast_sig = 0;
    FastSummaryResult summary;
    if (level == "topology") {
        fast_sig = compute_fast_model_sig(mdl);
        if (auto hit = ctx.session.find_topo_cache_by_sig(mdl, fast_sig)) {
            if (hit->cached_summary) {
                prehit_topo = hit;
                summary = *hit->cached_summary;
            }
        }
    }
    if (!prehit_topo) {
        ctx.set_stage("inspect_summary");
        summary = compute_fast_summary(mdl, &ctx.session);
    }

    J data = {
        {"level", level},
        {"model",
         {{"name", summary.model_name},
          {"type", summary.model_type},
          {"path", summary.origin_path},
          {"state_hash", summary.state_hash}}},
        {"state_hash", summary.state_hash},
        {"units_length", summary.units_length},
        {"accuracy_mm", summary.accuracy_mm},
        {"accuracy_type", summary.accuracy_type},
        {"external_refs_count", summary.external_refs_count},
        {"summary", summary.to_summary_json()},
        {"fingerprint", summary.to_fingerprint_json()},
        {"disk_written_bytes", 0},
    };

    if (level == "summary") {
        data["solid"] = summary.solid;
        data["volume_mm3"] = std::round(summary.volume_mm3 * 10000.0) / 10000.0;
        data["surface_area_mm2"] = std::round(summary.area_mm2 * 10000.0) / 10000.0;
        data["bbox_mm"] = J::array({std::round(summary.bbox_mm[0] * 10000.0) / 10000.0,
                                    std::round(summary.bbox_mm[1] * 10000.0) / 10000.0,
                                    std::round(summary.bbox_mm[2] * 10000.0) / 10000.0});
        data["bbox_min"] = J::array({std::round(summary.bbox_min[0] * 10000.0) / 10000.0,
                                     std::round(summary.bbox_min[1] * 10000.0) / 10000.0,
                                     std::round(summary.bbox_min[2] * 10000.0) / 10000.0});
        data["bbox_max"] = J::array({std::round(summary.bbox_max[0] * 10000.0) / 10000.0,
                                     std::round(summary.bbox_max[1] * 10000.0) / 10000.0,
                                     std::round(summary.bbox_max[2] * 10000.0) / 10000.0});
        data["bodies_count"] = summary.bodies_total;
        data["active_bodies_count"] = summary.active_bodies;
        data["features_total"] = summary.features_total;
        data["features_active"] = summary.features_active;
        data["features_suppressed"] = summary.features_suppressed;
        data["features_failed"] = summary.features_failed;
        data["features_incomplete"] = summary.features_incomplete;
        data["other_feature_count"] = summary.other_feature_count;
        data["feature_type_counts"] = summary.feature_type_counts;
        data["external_refs_targets"] = summary.external_refs_targets;
        data["summary"]["external_refs_targets"] = summary.external_refs_targets;
        data["prof_ms"] = {{"load", load_ms},
                           {"mass", summary.prof_mass_ms},
                           {"meta", summary.prof_meta_ms},
                           {"feats", summary.prof_feats_ms}};
        return ctx.ok(std::move(data));
    }

    if (level == "tree") {
        ctx.set_stage("inspect_tree");
        int page = std::max(1, req.value("page", 1));
        int limit = std::clamp(req.value("limit", 50), 1, 200);
        int offset = (page - 1) * limit;
        bool include_dims = req.value("include_dims", false);
        bool include_deps = req.value("include_deps", false);
        bool include_components = req.value("include_components", true);
        ProMdlType tree_mt = PRO_MDL_PART;
        ProMdlTypeGet(mdl, &tree_mt);
        std::string type_filter, status_filter;
        if (req.contains("filter") && req["filter"].is_object()) {
            type_filter = req["filter"].value("type_name", "");
            status_filter = req["filter"].value("status", "");
        }

        auto attach_assembly_components = [&]() {
            if (tree_mt != PRO_MDL_ASSEMBLY || !include_components)
                return;
            J comps = J::array();
            std::vector<int> cur_path;
            std::unordered_map<ProMdl, CachedLocalGeomBox> box_cache;
            collect_assembly_components_recursive(static_cast<ProSolid>(mdl), summary.mm_scale, mdl,
                                                  summary.model_name, "", cur_path, 1, ctx.session,
                                                  box_cache, comps);
            data["components_count"] = comps.size();
            data["components"] = std::move(comps);
        };

        // Fast paginated slice using 1-shot ProSolidFeatstatusGet + feat_type_cache!
        int *feat_ids = nullptr;
        ProFeatStatus *feat_statuses = nullptr;
        int num_feats = 0;
        ProArrayAlloc(0, sizeof(int), 1, reinterpret_cast<ProArray *>(&feat_ids));
        ProArrayAlloc(0, sizeof(ProFeatStatus), 1, reinterpret_cast<ProArray *>(&feat_statuses));
        if (ProSolidFeatstatusGet(static_cast<ProSolid>(mdl), &feat_ids, &feat_statuses,
                                  &num_feats) == PRO_TK_NO_ERROR &&
            feat_ids && feat_statuses) {
            auto &ft_map = ctx.session.feat_type_cache[mdl];
            J items = J::array();
            int matched = 0;
            for (int i = 0; i < num_feats; ++i) {
                int fid = feat_ids[i];
                ProFeatStatus fs = feat_statuses[i];
                std::string sname = feat_status_str(fs);
                if (!status_filter.empty() && sname != status_filter)
                    continue;
                int ftype_int = -1;
                auto it = ft_map.find(fid);
                if (it != ft_map.end())
                    ftype_int = it->second;
                if (!type_filter.empty()) {
                    if (ftype_int < 0) {
                        ProFeature fh = {PRO_FEATURE, fid, mdl};
                        ProFeattype ft = PRO_FEAT_FIRST_FEAT;
                        if (ProFeatureTypeGet(&fh, &ft) == PRO_TK_NO_ERROR)
                            ftype_int = ft_map[fid] = static_cast<int>(ft);
                    }
                    if (feat_type_name(ftype_int) != type_filter)
                        continue;
                }
                int idx = matched++;
                if (idx < offset || static_cast<int>(items.size()) >= limit)
                    continue;
                ProFeature fh = {PRO_FEATURE, fid, mdl};
                if (ftype_int < 0) {
                    ProFeattype ft = PRO_FEAT_FIRST_FEAT;
                    if (ProFeatureTypeGet(&fh, &ft) == PRO_TK_NO_ERROR)
                        ftype_int = ft_map[fid] = static_cast<int>(ft);
                }
                ProName fname = {};
                std::string name_utf8;
                if (ProModelitemNameGet(&fh, fname) == PRO_TK_NO_ERROR)
                    name_utf8 = utf8(fname);
                J item = {
                    {"id", fid},
                    {"name", name_utf8},
                    {"type_id", ftype_int},
                    {"type_name", feat_type_name(ftype_int)},
                    {"status", sname},
                    {"incomplete", false},
                    {"suppressed", sname == "suppressed"},
                };
                if (tree_mt == PRO_MDL_ASSEMBLY &&
                    ftype_int == static_cast<int>(PRO_FEAT_COMPONENT)) {
                    AsmCompMeta cmeta =
                        resolve_asmcomp_meta(fh, sname == "suppressed", name_utf8);
                    item["component_model"] = cmeta.model_name;
                    item["component_type"] = cmeta.model_type;
                    item["instance_name"] = cmeta.instance_name;
                    if (cmeta.is_skeleton)
                        item["is_skeleton"] = true;
                }
                if (include_dims) {
                    L2DimVisitCtx dctx;
                    ProFeatureDimensionVisit(&fh, l2_dim_cb, nullptr, &dctx);
                    item["dims"] = std::move(dctx.dims);
                }
                if (include_deps) {
                    int *parents = nullptr;
                    int pcount = 0;
                    J parr = J::array();
                    if (ProFeatureParentsGet(&fh, &parents, &pcount) == PRO_TK_NO_ERROR &&
                        parents) {
                        for (int p = 0; p < pcount; ++p)
                            parr.push_back(parents[p]);
                        ProArrayFree(reinterpret_cast<ProArray *>(&parents));
                    }
                    item["parents"] = std::move(parr);
                }
                items.push_back(std::move(item));
            }
            ProArrayFree(reinterpret_cast<ProArray *>(&feat_ids));
            ProArrayFree(reinterpret_cast<ProArray *>(&feat_statuses));
            data["page"] = page;
            data["limit"] = limit;
            data["total"] = matched;
            data["total_items"] = matched;
            data["has_more"] = (offset + static_cast<int>(items.size())) < matched;
            data["items"] = std::move(items);
            attach_assembly_components();
            return ctx.ok(std::move(data));
        }
        if (feat_ids)
            ProArrayFree(reinterpret_cast<ProArray *>(&feat_ids));
        if (feat_statuses)
            ProArrayFree(reinterpret_cast<ProArray *>(&feat_statuses));

        L2FeatCollector col;
        col.include_dims = include_dims;
        col.include_deps = include_deps;
        col.offset = offset;
        col.limit = limit;
        col.type_filter = type_filter;
        col.status_filter = status_filter;
        ProSolidFeatVisit(static_cast<ProSolid>(mdl), l2_feat_visit_cb, nullptr, &col);
        data["page"] = page;
        data["limit"] = limit;
        data["total"] = col.matched_total;
        data["total_items"] = col.matched_total;
        data["has_more"] = (col.offset + static_cast<int>(col.items.size())) < col.matched_total;
        data["items"] = std::move(col.items);
        attach_assembly_components();
        return ctx.ok(std::move(data));
    }

    if (level == "topology") {
        ctx.set_stage("inspect_topology");
        bool cache_hit = false;
        std::shared_ptr<ModelTopologyEntry> topo;
        if (prehit_topo) {
            topo = prehit_topo;
            cache_hit = true;
        } else {
            topo = get_or_build_topology(ctx.session, mdl, summary.state_hash, cache_hit, true,
                                         true, fast_sig, &summary);
        }

        int page = std::max(1, req.value("page", 1));
        int limit = std::clamp(req.value("limit", 50), 1, 200);
        int offset = (page - 1) * limit;

        // Optional filters
        std::string f_role, f_type, f_feature;
        bool has_normal_filter = false;
        double f_normal[3] = {0, 0, 0};
        double tol_deg = 2.0;
        if (req.contains("filter") && req["filter"].is_object()) {
            const J &flt = req["filter"];
            f_role = flt.value("role", "");
            f_type = flt.value("type", "");
            f_feature = flt.value("feature", "");
            tol_deg = flt.value("tol_deg", 2.0);
            if (flt.contains("normal") && flt["normal"].is_array() && flt["normal"].size() == 3) {
                has_normal_filter = true;
                for (int k = 0; k < 3; ++k)
                    f_normal[k] = flt["normal"][k].get<double>();
                double nlen = std::sqrt(f_normal[0] * f_normal[0] + f_normal[1] * f_normal[1] +
                                        f_normal[2] * f_normal[2]);
                if (nlen > 1e-9)
                    for (int k = 0; k < 3; ++k) f_normal[k] /= nlen;
            }
        }
        const double cos_tol = std::cos(tol_deg * 3.14159265358979323846 / 180.0);

        J surfs_json = J::array();
        int matched = 0;
        for (const auto &sf : topo->surfaces) {
            if (!f_role.empty() && sf.role != f_role)
                continue;
            if (!f_type.empty() && sf.type != f_type)
                continue;
            if (!f_feature.empty() && sf.feature_name != f_feature)
                continue;
            if (has_normal_filter) {
                if (!sf.has_normal)
                    continue;
                double d = sf.normal[0] * f_normal[0] + sf.normal[1] * f_normal[1] +
                           sf.normal[2] * f_normal[2];
                if (d < cos_tol)
                    continue;
            }
            int idx = matched++;
            if (idx < offset || static_cast<int>(surfs_json.size()) >= limit)
                continue;
            J sj = {
                {"id", sf.id},
                {"type", sf.type},
                {"area_mm2", std::round(sf.area_mm2 * 10000.0) / 10000.0},
                {"orient", sf.orient},
                {"role", sf.role},
                {"is_inner", sf.is_inner},
                {"occlusion_ratio", std::round(sf.occlusion_ratio * 1000.0) / 1000.0},
                {"feature_id", sf.feature_id},
                {"feature_name", sf.feature_name},
                {"feature_type", sf.feature_type},
                {"bbox_min", {sf.bbox.lo[0], sf.bbox.lo[1], sf.bbox.lo[2]}},
                {"bbox_max", {sf.bbox.hi[0], sf.bbox.hi[1], sf.bbox.hi[2]}},
            };
            if (sf.has_normal)
                sj["normal"] = {sf.normal[0], sf.normal[1], sf.normal[2]};
            if (sf.has_axis) {
                sj["axis"] = {sf.axis[0], sf.axis[1], sf.axis[2]};
                sj["origin"] = {sf.origin[0], sf.origin[1], sf.origin[2]};
                if (sf.radius_mm > 0.0)
                    sj["radius_mm"] = sf.radius_mm;
            }
            surfs_json.push_back(std::move(sj));
        }

        // Spatial near query: BVH coarse Top-16 candidate edges -> exact ProEdgeParamEval!
        J near_edges = J::array();
        double query_pt[3] = {0, 0, 0};
        bool has_near = false;
        if (req.contains("near")) {
            if (req["near"].is_array() && req["near"].size() == 3) {
                has_near = true;
                for (int k = 0; k < 3; ++k) query_pt[k] = req["near"][k].get<double>();
            } else if (req["near"].is_object() && req["near"].contains("point") &&
                       req["near"]["point"].is_array() && req["near"]["point"].size() == 3) {
                has_near = true;
                for (int k = 0; k < 3; ++k) query_pt[k] = req["near"]["point"][k].get<double>();
            }
        }
        if (has_near && !topo->edge_bvh.empty()) {
            double s = summary.mm_scale;
            std::vector<int> top16 =
                topo->edge_bvh.query_nearest_k(topo->edge_boxes, query_pt[0], query_pt[1],
                                               query_pt[2], 16);
            struct EdgeDist {
                double dist;
                int idx;
                double cp[3];
            };
            std::vector<EdgeDist> refined;
            refined.reserve(top16.size());
            for (int eidx : top16) {
                const TopoEdge &te = topo->edges[static_cast<size_t>(eidx)];
                double best_d = std::sqrt(
                    te.bbox.dist_sq_to_point(query_pt[0], query_pt[1], query_pt[2]));
                double best_cp[3] = {te.midpoint[0], te.midpoint[1], te.midpoint[2]};

                if (te.geom_kind == TopoEdge::kLine) {
                    // Exact analytic point-to-segment distance in local memory (0 RPC!)
                    double ab[3] = {te.end2[0] - te.end1[0], te.end2[1] - te.end1[1],
                                    te.end2[2] - te.end1[2]};
                    double ap[3] = {query_pt[0] - te.end1[0], query_pt[1] - te.end1[1],
                                    query_pt[2] - te.end1[2]};
                    double ab2 = ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2];
                    double t = (ab2 > 1e-12)
                                   ? std::clamp((ap[0] * ab[0] + ap[1] * ab[1] + ap[2] * ab[2]) / ab2,
                                                0.0, 1.0)
                                   : 0.0;
                    for (int k = 0; k < 3; ++k)
                        best_cp[k] = te.end1[k] + t * ab[k];
                    double dx = best_cp[0] - query_pt[0], dy = best_cp[1] - query_pt[1],
                           dz = best_cp[2] - query_pt[2];
                    best_d = std::sqrt(dx * dx + dy * dy + dz * dz);
                } else if (te.geom_kind == TopoEdge::kCircle) {
                    // Exact analytic point-to-3D-circle distance in local memory (0 RPC!)
                    double d[3] = {query_pt[0] - te.center[0], query_pt[1] - te.center[1],
                                   query_pt[2] - te.center[2]};
                    double dn = d[0] * te.plane_normal[0] + d[1] * te.plane_normal[1] +
                                d[2] * te.plane_normal[2];
                    double p[3] = {d[0] - dn * te.plane_normal[0], d[1] - dn * te.plane_normal[1],
                                   d[2] - dn * te.plane_normal[2]};
                    double pl = std::sqrt(p[0] * p[0] + p[1] * p[1] + p[2] * p[2]);
                    if (pl > 1e-12) {
                        for (int k = 0; k < 3; ++k)
                            best_cp[k] = te.center[k] + te.radius_mm * (p[k] / pl);
                    } else {
                        // Query lies on circle axis; pick any unit vector orthogonal to normal
                        double arb[3] = {std::fabs(te.plane_normal[0]) < 0.9 ? 1.0 : 0.0,
                                         std::fabs(te.plane_normal[0]) < 0.9 ? 0.0 : 1.0, 0.0};
                        double w[3] = {te.plane_normal[1] * arb[2] - te.plane_normal[2] * arb[1],
                                       te.plane_normal[2] * arb[0] - te.plane_normal[0] * arb[2],
                                       te.plane_normal[0] * arb[1] - te.plane_normal[1] * arb[0]};
                        double wl = std::sqrt(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]);
                        if (wl > 1e-12)
                            for (int k = 0; k < 3; ++k)
                                best_cp[k] = te.center[k] + te.radius_mm * (w[k] / wl);
                    }
                    double dx = best_cp[0] - query_pt[0], dy = best_cp[1] - query_pt[1],
                           dz = best_cp[2] - query_pt[2];
                    best_d = std::sqrt(dx * dx + dy * dy + dz * dz);
                } else if (te.geom_kind == TopoEdge::kArc) {
                    // Exact analytic point-to-3D-arc distance in local memory (0 RPC!)
                    double d[3] = {query_pt[0] - te.center[0], query_pt[1] - te.center[1],
                                   query_pt[2] - te.center[2]};
                    double x = d[0] * te.axis_v1[0] + d[1] * te.axis_v1[1] + d[2] * te.axis_v1[2];
                    double y = d[0] * te.axis_v2[0] + d[1] * te.axis_v2[1] + d[2] * te.axis_v2[2];
                    double span = te.end_angle - te.start_angle;
                    if (span < 0.0) span += 2.0 * kPi;
                    if (span > 2.0 * kPi) span = 2.0 * kPi;
                    bool in_arc = false;
                    double ang = te.start_angle;
                    if (x * x + y * y > 1e-18) {
                        ang = std::atan2(y, x);
                        double rel = std::fmod(ang - te.start_angle, 2.0 * kPi);
                        if (rel < 0.0) rel += 2.0 * kPi;
                        if (rel <= span)
                            in_arc = true;
                    }
                    auto eval_arc_pt = [&](double a, double out[3]) {
                        double ca = std::cos(a), sa = std::sin(a);
                        for (int k = 0; k < 3; ++k)
                            out[k] = te.center[k] + te.radius_mm * (ca * te.axis_v1[k] + sa * te.axis_v2[k]);
                    };
                    auto dist3 = [&](const double p[3]) {
                        double dx = p[0] - query_pt[0], dy = p[1] - query_pt[1], dz = p[2] - query_pt[2];
                        return std::sqrt(dx * dx + dy * dy + dz * dz);
                    };
                    if (in_arc) {
                        eval_arc_pt(ang, best_cp);
                        best_d = dist3(best_cp);
                    } else {
                        double p0[3], p1[3];
                        eval_arc_pt(te.start_angle, p0);
                        eval_arc_pt(te.end_angle, p1);
                        double d0 = dist3(p0), d1 = dist3(p1);
                        if (d0 <= d1) {
                            memcpy(best_cp, p0, sizeof(best_cp));
                            best_d = d0;
                        } else {
                            memcpy(best_cp, p1, sizeof(best_cp));
                            best_d = d1;
                        }
                    }
                } else {
                    // General spline/bspline edge: exact ProEdgeParamEval on Top-16 candidate only
                    ProEdge edge_h = nullptr;
                    if (ProEdgeInit(static_cast<ProSolid>(mdl), te.id, &edge_h) == PRO_TK_NO_ERROR &&
                        edge_h) {
                        ProVector qv = {query_pt[0] / s, query_pt[1] / s, query_pt[2] / s};
                        double param = 0.5;
                        if (ProEdgeParamEval(edge_h, qv, &param) == PRO_TK_NO_ERROR) {
                            param = std::clamp(param, 0.0, 1.0);
                            ProVector ep = {};
                            if (ProEdgeXyzdataEval(edge_h, param, ep, nullptr, nullptr, nullptr) ==
                                PRO_TK_NO_ERROR) {
                                double ex = ep[0] * s, ey = ep[1] * s, ez = ep[2] * s;
                                double dx = ex - query_pt[0], dy = ey - query_pt[1],
                                       dz = ez - query_pt[2];
                                best_d = std::sqrt(dx * dx + dy * dy + dz * dz);
                                best_cp[0] = ex;
                                best_cp[1] = ey;
                                best_cp[2] = ez;
                            }
                        }
                    }
                }
                refined.push_back({best_d, eidx, {best_cp[0], best_cp[1], best_cp[2]}});
            }
            std::sort(refined.begin(), refined.end(),
                      [](const EdgeDist &a, const EdgeDist &b) { return a.dist < b.dist; });
            for (const auto &r : refined) {
                const TopoEdge &te = topo->edges[static_cast<size_t>(r.idx)];
                J ej = {
                    {"id", te.id},
                    {"curve_type", te.curve_type},
                    {"length_mm", std::round(te.length_mm * 10000.0) / 10000.0},
                    {"distance_mm", std::round(r.dist * 10000.0) / 10000.0},
                    {"closest_point", {r.cp[0], r.cp[1], r.cp[2]}},
                    {"feature_id", te.feature_id},
                };
                if (te.radius_mm > 0.0)
                    ej["radius_mm"] = std::round(te.radius_mm * 10000.0) / 10000.0;
                near_edges.push_back(std::move(ej));
            }
        }

        data["cache_hit"] = cache_hit;
        data["build_ms"] = topo->build_ms;
        data["surfaces_count"] = topo->surfaces.size();
        data["edges_count"] = topo->edges.size();
        data["triangles_count"] = topo->triangles.size();
        data["page"] = page;
        data["limit"] = limit;
        data["total"] = matched;
        data["total_items"] = matched;
        data["items"] = surfs_json;
        data["surfaces"] = std::move(surfs_json);
        if (has_near)
            data["near_edges"] = std::move(near_edges);
        return ctx.ok(std::move(data));
    }

    if (level == "mass") {
        ctx.set_stage("inspect_mass");
        ProMassProperty mp = {};
        ProError merr = ProSolidMassPropertyWithDensityGet(
            static_cast<ProSolid>(mdl), nullptr, PRO_MP_DENS_USE_IF_MISSING, 1.0, &mp);
        if (merr != PRO_TK_NO_ERROR)
            return ctx.err("VALIDATION_ERROR", "Mass property query failed", "inspect_mass",
                           static_cast<int>(merr));
        double s = summary.mm_scale;
        data["mass_properties"] = {
            {"volume_mm3", mp.volume * s * s * s},
            {"surface_area_mm2", mp.surface_area * s * s},
            {"density", mp.density},
            {"mass", mp.mass},
            {"center_of_gravity_mm",
             {mp.center_of_gravity[0] * s, mp.center_of_gravity[1] * s,
              mp.center_of_gravity[2] * s}},
        };
        return ctx.ok(std::move(data));
    }

    if (level == "interference") {
        ctx.set_stage("inspect_interference");
        ProMdlType mt = PRO_MDL_PART;
        ProMdlTypeGet(mdl, &mt);
        if (mt != PRO_MDL_ASSEMBLY)
            return ctx.err("VALIDATION_ERROR",
                           "Interference inspection requires an assembly target.");
        const bool include_touching = req.value("include_touching", false);

        // Compute exact B-Rep interference strictly scoped to `mdl` via explicit
        // ProAsmcomppath(owner = mdl) pairs (100% immune to ProFitGlobalinterferenceCompute
        // cross-assembly window crosstalk and false-negative silent zeros).
        std::vector<asm_detail::ExactInterfPair> exact_pairs;
        asm_detail::compute_assembly_interference_exact_for_asm(mdl, summary.mm_scale, exact_pairs,
                                                                true);

        struct InterfPairRow {
            int rank = 0; // 0=penetrating, 1=boolean_error, 2=touching
            double sort_vol = 0.0;
            J payload;
        };
        std::vector<InterfPairRow> rows;
        rows.reserve(exact_pairs.size());
        const int n = static_cast<int>(exact_pairs.size());
        int penetrating_count = 0;
        int touching_count = 0;
        int boolean_error_count = 0;

        for (const auto &ep : exact_pairs) {
            if (ep.status_kind == 0) {
                penetrating_count++;
                double vol_mm3 = (std::isfinite(ep.volume_mm3) && ep.volume_mm3 > 0.0)
                                     ? ep.volume_mm3
                                     : 0.0;
                rows.push_back(
                    {0,
                     vol_mm3,
                     {{"part_1", ep.part_1},
                      {"part_2", ep.part_2},
                      {"instance_1", ep.instance_1},
                      {"instance_2", ep.instance_2},
                      {"path_1", ep.path_1},
                      {"path_2", ep.path_2},
                      {"volume_mm3", std::round(vol_mm3 * 10000.0) / 10000.0},
                      {"status", "penetrating"},
                      {"volume_error_code", 0}}});
            } else if (ep.status_kind == 2) {
                touching_count++;
                if (include_touching) {
                    rows.push_back(
                        {2,
                         0.0,
                         {{"part_1", ep.part_1},
                          {"part_2", ep.part_2},
                          {"instance_1", ep.instance_1},
                          {"instance_2", ep.instance_2},
                          {"path_1", ep.path_1},
                          {"path_2", ep.path_2},
                          {"volume_mm3", 0.0},
                          {"status", "touching"},
                          {"volume_error_code", 0}}});
                }
            } else {
                boolean_error_count++;
                rows.push_back(
                    {1,
                     0.0,
                     {{"part_1", ep.part_1},
                      {"part_2", ep.part_2},
                      {"instance_1", ep.instance_1},
                      {"instance_2", ep.instance_2},
                      {"path_1", ep.path_1},
                      {"path_2", ep.path_2},
                      {"volume_mm3", -1.0},
                      {"status", "boolean_error"},
                      {"volume_error_code", ep.volume_error_code}}});
            }
        }

        std::sort(rows.begin(), rows.end(), [](const InterfPairRow &a, const InterfPairRow &b) {
            if (a.rank != b.rank)
                return a.rank < b.rank;
            return a.sort_vol > b.sort_vol;
        });

        J pairs = J::array();
        for (auto &r : rows)
            pairs.push_back(std::move(r.payload));

        data["interference_count"] = pairs.size();
        data["penetrating_count"] = penetrating_count;
        data["touching_count"] = touching_count;
        data["boolean_error_count"] = boolean_error_count;
        data["total_raw_pairs"] = n;
        data["owner_verified"] = true;
        data["items"] = std::move(pairs);
        return ctx.ok(std::move(data));
    }

    return ctx.err("VALIDATION_ERROR", "Unsupported inspect level: " + level);
}

// ============================================================================
// Command: v2_batch_inspect (single-IPC multi-model CT scan)
// ============================================================================
J handle_v2_batch_inspect(JobContext &ctx, const J &req) {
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
                       "items or targets must be a non-empty array for v2_batch_inspect.",
                       "batch_inspect_preflight");
    }

    const bool stop_on_error = req.value("stop_on_error", false);
    const std::string default_level = req.value("level", std::string("summary"));
    const std::string default_work_dir =
        req.value("work_dir", req.value("default_work_dir", std::string()));
    static const char *kInheritableKeys[] = {
        "include_dims", "include_touching", "page", "limit", "filter", "selector", "near",
    };

    J results = J::array();
    int succeeded = 0;
    int failed = 0;
    bool stopped_early = false;

    for (size_t idx = 0; idx < items.size(); ++idx) {
        const auto t_item0 = std::chrono::steady_clock::now();
        ctx.set_stage("batch_inspect_" + std::to_string(idx), static_cast<int>(idx));
        const J &raw_item = items[idx];
        if (!raw_item.is_object()) {
            ++failed;
            results.push_back({
                {"index", static_cast<int>(idx)},
                {"target", ""},
                {"level", default_level},
                {"ok", false},
                {"elapsed_ms", 0},
                {"error", {{"code", "VALIDATION_ERROR"}, {"message", "Batch inspect item must be an object."}}},
            });
            if (stop_on_error) {
                stopped_early = (idx + 1 < items.size());
                break;
            }
            continue;
        }

        J sub_req = raw_item;
        if (!sub_req.contains("level") || !sub_req["level"].is_string() ||
            sub_req["level"].get<std::string>().empty()) {
            sub_req["level"] = default_level;
        }
        if (!default_work_dir.empty() &&
            (!sub_req.contains("work_dir") || !sub_req["work_dir"].is_string() ||
             sub_req["work_dir"].get<std::string>().empty())) {
            sub_req["work_dir"] = default_work_dir;
        }
        for (const char *k : kInheritableKeys) {
            if (!sub_req.contains(k) && req.contains(k))
                sub_req[k] = req[k];
        }

        J item_resp = handle_v2_fast_inspect(ctx, sub_req);
        const long long item_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                      std::chrono::steady_clock::now() - t_item0)
                                      .count();
        const bool item_ok = item_resp.value("ok", false);
        J entry = {
            {"index", static_cast<int>(idx)},
            {"target", sub_req.value("target", std::string())},
            {"level", sub_req.value("level", default_level)},
            {"ok", item_ok},
            {"elapsed_ms", item_ms},
        };
        if (item_ok) {
            ++succeeded;
            entry["data"] = item_resp.contains("data") ? item_resp["data"] : J::object();
        } else {
            ++failed;
            entry["error"] = item_resp.contains("error")
                                 ? item_resp["error"]
                                 : J{{"code", "UNKNOWN"}, {"message", "Batch inspect item failed."}};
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
        {"elapsed_ms", total_ms},
        {"results", std::move(results)},
    });
}

} // namespace creov2
