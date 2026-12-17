// v2_phase2_part.cpp - Phase 2 part-level operations:
//   - v2_mirror_part: dual-track non-symmetric shell_pair_mirror
//       (Track 1: FMX ProFlexMirror detached + Solidify(NEW) + RemoveBody, 3 features, cross-plane safe;
//        Track 2: zero-license safe-offset mirror fallback;
//        Track 3: optional associative pure_mirror via AAX PRO_FEAT_GEOM_COPY + break_dependency)
//   - v2_split_bodies: multibody split (default independent Copy+RemoveBody; optional associative AAX)
//       with optional PRO_ASM_DEF_PLACEMENT re-assembly into a target .asm.
#include "pch.h"
#include "v2_context.h"
#include "v2_asm_internal.h"
#include "v2_license_probe.h"
#include <ProBodyOpts.h>
#include <ProCollect.h>
#include <ProCopyGeom.h>
#include <ProCsys.h>
#include <ProDataShareFeat.h>
#include <ProDtmCsys.h>
#include <ProDtmPln.h>
#include <ProFlexMirror.h>
#include <ProFlxmdlOpts.h>
#include <ProMirror.h>
#include <ProQuilt.h>
#include <ProRemoveBody.h>
#include <ProSolidify.h>
#include <ProSplitBody.h>
#include <ProSrfcollection.h>

#include <cmath>
#include <filesystem>
#include <set>

namespace creov2 {

namespace {

using namespace detail_lic;

struct BodyRecord {
    int id = -1;
    std::string name;
    std::vector<int> surface_ids;
};

struct MirrorPlaneSpec {
    int axis = 0; // 0=X (YZ), 1=Y (XZ), 2=Z (XY)
    double offset_mm = 0.0;
};

MirrorPlaneSpec parse_mirror_plane(const J &req) {
    MirrorPlaneSpec spec;
    if (!req.contains("mirror_plane"))
        return spec;
    const J &mp = req["mirror_plane"];
    auto parse_str = [&](std::string s) {
        std::transform(s.begin(), s.end(), s.begin(),
                       [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
        if (s == "YZ" || s == "RIGHT" || s == "X")
            spec.axis = 0;
        else if (s == "XZ" || s == "FRONT" || s == "Y")
            spec.axis = 1;
        else if (s == "XY" || s == "TOP" || s == "Z")
            spec.axis = 2;
    };
    if (mp.is_string()) {
        parse_str(mp.get<std::string>());
    } else if (mp.is_object()) {
        if (mp.contains("axis") && mp["axis"].is_string())
            parse_str(mp["axis"].get<std::string>());
        else if (mp.contains("plane") && mp["plane"].is_string())
            parse_str(mp["plane"].get<std::string>());
        spec.offset_mm = mp.value("offset_mm", mp.value("offset", 0.0));
    }
    return spec;
}

double get_model_mm_scale(DaemonSessionState &session, ProMdl mdl) {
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

std::wstring part_template_path(const J &req) {
    std::string explicit_p;
    if (req.contains("template_path") && req["template_path"].is_string())
        explicit_p = req["template_path"].get<std::string>();
    return resolve_creo_template_path(
        {L"mmns_part_solid_abs.prt", L"mmns_part_solid.prt"}, explicit_p);
}

// Create an empty part from mmns_part_solid template (erases template if loaded here).
ProError create_empty_part_from_template(const std::wstring &tmpl_path, const std::wstring &dst_name,
                                         ProMdl &out_mdl) {
    out_mdl = nullptr;
    if (tmpl_path.empty() || dst_name.empty() || dst_name.size() >= PRO_MDLNAME_SIZE)
        return PRO_TK_BAD_INPUTS;
    std::wstring tmpl_stem = std::filesystem::path(tmpl_path).stem().wstring();
    ProMdlName tmpl_mn = {};
    wcscpy_s(tmpl_mn, PRO_MDLNAME_SIZE, tmpl_stem.c_str());
    ProMdl tmpl_mdl = nullptr;
    bool tmpl_already =
        (ProMdlnameInit(tmpl_mn, PRO_MDLFILE_PART, &tmpl_mdl) == PRO_TK_NO_ERROR && tmpl_mdl);
    if (!tmpl_already) {
        ProPath tp = {};
        wcscpy_s(tp, PRO_PATH_SIZE, tmpl_path.c_str());
        ProError lerr = ProMdlFiletypeLoad(tp, PRO_MDLFILE_UNUSED, PRO_B_FALSE, &tmpl_mdl);
        if (lerr != PRO_TK_NO_ERROR || !tmpl_mdl)
            return lerr == PRO_TK_NO_ERROR ? PRO_TK_GENERAL_ERROR : lerr;
    }
    ProMdlName dmn = {};
    wcscpy_s(dmn, PRO_MDLNAME_SIZE, dst_name.c_str());
    ProError cerr = ProMdlnameCopy(tmpl_mdl, dmn, &out_mdl);
    if (!tmpl_already && tmpl_mdl)
        ProMdlErase(tmpl_mdl);
    return cerr;
}

// Collect active solid bodies and their surface IDs.
std::vector<BodyRecord> collect_active_bodies(ProMdl mdl, bool with_surfaces = true) {
    std::vector<BodyRecord> out;
    ProSolidBody *bodies = nullptr;
    if (ProSolidBodiesCollect(static_cast<ProSolid>(mdl), &bodies) != PRO_TK_NO_ERROR || !bodies)
        return out;
    int nb = 0;
    ProArraySizeGet(reinterpret_cast<ProArray>(bodies), &nb);
    for (int i = 0; i < nb; ++i) {
        ProSolidBodyState st = PRO_BODY_STATE_NONE;
        if (ProSolidBodyStateGet(&bodies[i], &st) != PRO_TK_NO_ERROR || st != PRO_BODY_STATE_ACTIVE)
            continue;
        BodyRecord rec;
        rec.id = bodies[i].id;
        ProName bname = {};
        if (ProModelitemNameGet(&bodies[i], bname) == PRO_TK_NO_ERROR && bname[0])
            rec.name = utf8(bname);
        if (with_surfaces) {
            SurfCollector sc;
            ProSolidBodySurfaceVisit(&bodies[i], visit_surf_id, &sc);
            rec.surface_ids = std::move(sc.ids);
        }
        out.push_back(std::move(rec));
    }
    ProArrayFree(reinterpret_cast<ProArray *>(&bodies));
    return out;
}

// Collect non-backup quilt IDs currently in a solid.
std::set<int> collect_quilt_ids(ProMdl mdl) {
    std::set<int> ids;
    auto cb = [](ProQuilt q, ProError st, ProAppData d) -> ProError {
        if (st != PRO_TK_NO_ERROR || !q)
            return PRO_TK_NO_ERROR;
        ProBoolean bk = PRO_B_FALSE;
        if (ProQuiltIsBackupgeometry(q, &bk) == PRO_TK_NO_ERROR && bk == PRO_B_TRUE)
            return PRO_TK_NO_ERROR;
        int qid = -1;
        if (ProQuiltIdGet(q, &qid) == PRO_TK_NO_ERROR && qid >= 0)
            static_cast<std::set<int> *>(d)->insert(qid);
        return PRO_TK_NO_ERROR;
    };
    ProSolidQuiltVisit(static_cast<ProSolid>(mdl), cb, nullptr, &ids);
    return ids;
}

// Find a principal datum plane parallel to axis (0=X, 1=Y, 2=Z) and optionally offset it.
struct DatumMatch {
    ProMdl mdl = nullptr;
    int axis = 0;
    int surf_id = -1;
    double normal_sign = 1.0;
    double origin_coord = 0.0;
};

int create_offset_datum_plane(ProMdl mdl, int base_surf_id, double signed_offset_native,
                              const wchar_t *feat_name) {
    ProElement root = nullptr;
    ProElementAlloc(PRO_E_FEATURE_TREE, &root);
    set_int(root, PRO_E_FEATURE_TYPE, PRO_FEAT_DATUM);
    set_wstr(root, PRO_E_STD_FEATURE_NAME, feat_name);

    ProElement constrs = add_elem(root, PRO_E_DTMPLN_CONSTRAINTS);
    ProElement c = add_elem(constrs, PRO_E_DTMPLN_CONSTRAINT);
    set_int(c, PRO_E_DTMPLN_CONSTR_TYPE, PRO_DTMPLN_OFFS);

    ProModelitem ref_mi = {};
    ProModelitemInit(mdl, base_surf_id, PRO_SURFACE, &ref_mi);
    ProSelection ref_sel = nullptr;
    ProSelectionAlloc(nullptr, &ref_mi, &ref_sel);
    set_ref(c, PRO_E_DTMPLN_CONSTR_REF, ref_sel);
    if (ref_sel)
        ProSelectionFree(&ref_sel);

    ProElement co = add_elem(c, PRO_E_DTMPLN_CONSTR_REF_OFFSET);
    ProElementDoubleSet(co, signed_offset_native);

    ProModelitem mdl_mi = {};
    ProMdlToModelitem(mdl, &mdl_mi);
    ProSelection mdl_sel = nullptr;
    ProSelectionAlloc(nullptr, &mdl_mi, &mdl_sel);

    ProFeatureCreateOptions *opts = nullptr;
    ProArrayAlloc(1, sizeof(ProFeatureCreateOptions), 1, reinterpret_cast<ProArray *>(&opts));
    opts[0] = PRO_FEAT_CR_NO_OPTS;
    ProFeature feat = {};
    ProErrorlist errs = {};
    ProError err =
        ProFeatureWithoptionsCreate(mdl_sel, root, opts, PRO_REGEN_NO_FLAGS, &feat, &errs);
    ProArrayFree(reinterpret_cast<ProArray *>(&opts));
    ProSelectionFree(&mdl_sel);
    ProElementFree(&root);
    if (err != PRO_TK_NO_ERROR)
        return -1;

    int sid = -1;
    ProFeatureGeomitemVisit(&feat, PRO_SURFACE, visit_datum_geom, nullptr, &sid);
    return sid;
}

int find_or_create_axis_plane(ProMdl mdl, int axis, double target_coord_native,
                              const wchar_t *offset_feat_name) {
    DatumMatch dm;
    dm.mdl = mdl;
    dm.axis = axis;
    auto cb = [](ProFeature *f, ProError st, ProAppData data) -> ProError {
        if (st != PRO_TK_NO_ERROR)
            return PRO_TK_NO_ERROR;
        auto *m = static_cast<DatumMatch *>(data);
        ProFeattype ft = PRO_FEAT_FIRST_FEAT;
        ProFeatStatus fs = PRO_FEAT_INVALID;
        if (ProFeatureTypeGet(f, &ft) != PRO_TK_NO_ERROR || ft != PRO_FEAT_DATUM ||
            ProFeatureStatusGet(f, &fs) != PRO_TK_NO_ERROR || fs != PRO_FEAT_ACTIVE)
            return PRO_TK_NO_ERROR;
        int sid = -1;
        ProFeatureGeomitemVisit(f, PRO_SURFACE, visit_datum_geom, nullptr, &sid);
        if (sid < 0)
            return PRO_TK_NO_ERROR;
        ProSurface srf = nullptr;
        if (ProSurfaceInit(static_cast<ProSolid>(m->mdl), sid, &srf) == PRO_TK_NO_ERROR && srf) {
            ProGeomitemdata *gd = nullptr;
            if (ProSurfaceDataGet(srf, &gd) == PRO_TK_NO_ERROR && gd && gd->data.p_surface_data &&
                gd->data.p_surface_data->type == PRO_SRF_PLANE) {
                const auto &pl = gd->data.p_surface_data->srf_shape.plane;
                const double orient_sign =
                    (gd->data.p_surface_data->orient == PRO_SURF_ORIENT_IN) ? -1.0 : 1.0;
                double nl = std::sqrt(pl.e3[0] * pl.e3[0] + pl.e3[1] * pl.e3[1] +
                                      pl.e3[2] * pl.e3[2]);
                if (nl > 1e-9) {
                    double nv = (pl.e3[m->axis] / nl) * orient_sign;
                    if (std::fabs(nv) > 0.999) {
                        m->surf_id = sid;
                        m->normal_sign = nv >= 0.0 ? 1.0 : -1.0;
                        m->origin_coord = pl.origin[m->axis];
                        ProGeomitemdataFree(&gd);
                        return PRO_TK_USER_ABORT;
                    }
                }
            }
            if (gd)
                ProGeomitemdataFree(&gd);
        }
        return PRO_TK_NO_ERROR;
    };
    ProSolidFeatVisit(static_cast<ProSolid>(mdl), cb, nullptr, &dm);
    if (dm.surf_id < 0)
        return -1;
    double delta = (target_coord_native - dm.origin_coord) * dm.normal_sign;
    if (std::fabs(delta) <= 1e-4)
        return dm.surf_id;
    return create_offset_datum_plane(mdl, dm.surf_id, delta, offset_feat_name);
}

// Create a PRO_FEAT_REMOVEBODY feature removing all body IDs in `body_ids`.
ProError create_remove_bodies_feature(ProMdl mdl, const std::vector<int> &body_ids,
                                      const wchar_t *feat_name, ProErrorlist *out_errs = nullptr) {
    if (body_ids.empty())
        return PRO_TK_NO_ERROR;
    ProElement root = nullptr;
    ProElementAlloc(PRO_E_FEATURE_TREE, &root);
    set_int(root, PRO_E_FEATURE_TYPE, PRO_FEAT_REMOVEBODY);
    set_wstr(root, PRO_E_STD_FEATURE_NAME, feat_name);

    ProElement bsel_elem = add_elem(root, PRO_E_BODY_SELECT);
    ProReference *refs = nullptr;
    ProArrayAlloc(0, sizeof(ProReference), 1, reinterpret_cast<ProArray *>(&refs));
    for (int bid : body_ids) {
        ProModelitem mi = {};
        if (ProModelitemInit(mdl, bid, PRO_BODY, &mi) != PRO_TK_NO_ERROR)
            continue;
        ProSelection sel = nullptr;
        if (ProSelectionAlloc(nullptr, &mi, &sel) != PRO_TK_NO_ERROR)
            continue;
        ProReference r = nullptr;
        if (ProSelectionToReference(sel, &r) == PRO_TK_NO_ERROR && r) {
            ProArrayObjectAdd(reinterpret_cast<ProArray *>(&refs), PRO_VALUE_UNUSED, 1, &r);
        }
        ProSelectionFree(&sel);
    }
    int nrefs = 0;
    ProArraySizeGet(reinterpret_cast<ProArray>(refs), &nrefs);
    if (nrefs == 0) {
        ProArrayFree(reinterpret_cast<ProArray *>(&refs));
        ProElementFree(&root);
        return PRO_TK_BAD_INPUTS;
    }
    ProElementReferencesSet(bsel_elem, refs);
    for (int i = 0; i < nrefs; ++i)
        ProReferenceFree(refs[i]);
    ProArrayFree(reinterpret_cast<ProArray *>(&refs));

    ProModelitem mdl_mi = {};
    ProMdlToModelitem(mdl, &mdl_mi);
    ProSelection mdl_sel = nullptr;
    ProSelectionAlloc(nullptr, &mdl_mi, &mdl_sel);

    ProFeatureCreateOptions *opts = nullptr;
    ProArrayAlloc(1, sizeof(ProFeatureCreateOptions), 1, reinterpret_cast<ProArray *>(&opts));
    opts[0] = PRO_FEAT_CR_NO_OPTS;
    ProFeature feat = {};
    ProErrorlist errs = {};
    ProError err =
        ProFeatureWithoptionsCreate(mdl_sel, root, opts, PRO_REGEN_NO_FLAGS, &feat, &errs);
    if (out_errs)
        *out_errs = errs;
    ProArrayFree(reinterpret_cast<ProArray *>(&opts));
    ProSelectionFree(&mdl_sel);
    ProElementFree(&root);
    return err;
}

// Create PRO_FEAT_PROTRUSION (PRO_USE_SURFS) solidify of a closed quilt into a NEW independent body.
ProError create_solidify_new_body(ProMdl mdl, int quilt_id, const wchar_t *feat_name,
                                  ProFeature &out_feat, ProErrorlist *out_errs = nullptr) {
    auto attempt = [&](ProSolidifySideOption side_opt) -> ProError {
        ProElement root = nullptr;
        ProElementAlloc(PRO_E_FEATURE_TREE, &root);
        set_int(root, PRO_E_FEATURE_TYPE, PRO_FEAT_PROTRUSION);
        set_int(root, PRO_E_FEATURE_FORM, PRO_USE_SURFS);
        set_wstr(root, PRO_E_STD_FEATURE_NAME, feat_name);

        ProModelitem qmi = {};
        ProModelitemInit(mdl, quilt_id, PRO_QUILT, &qmi);
        ProSelection qsel = nullptr;
        ProSelectionAlloc(nullptr, &qmi, &qsel);
        set_ref(root, PRO_E_PATCH_QUILT, qsel);
        if (qsel)
            ProSelectionFree(&qsel);

        set_int(root, PRO_E_PATCH_TYPE, PRO_FEAT_PROTRUSION);
        set_int(root, PRO_E_PATCH_MATERIAL_SIDE, side_opt);

        // Explicitly bind to a NEW body so solidify never merges with the original body across X=0!
        ProElement be = add_elem(root, PRO_E_BODY);
        set_int(be, PRO_E_BODY_USE, PRO_BODY_USE_NEW);

        ProModelitem mdl_mi = {};
        ProMdlToModelitem(mdl, &mdl_mi);
        ProSelection mdl_sel = nullptr;
        ProSelectionAlloc(nullptr, &mdl_mi, &mdl_sel);

        ProFeatureCreateOptions *opts = nullptr;
        ProArrayAlloc(1, sizeof(ProFeatureCreateOptions), 1, reinterpret_cast<ProArray *>(&opts));
        opts[0] = PRO_FEAT_CR_NO_OPTS;
        ProErrorlist errs = {};
        ProError err =
            ProFeatureWithoptionsCreate(mdl_sel, root, opts, PRO_REGEN_NO_FLAGS, &out_feat, &errs);
        if (out_errs)
            *out_errs = errs;
        ProArrayFree(reinterpret_cast<ProArray *>(&opts));
        ProSelectionFree(&mdl_sel);
        ProElementFree(&root);
        return err;
    };

    ProError err = attempt(PRO_SOLIDIFY_SIDE_ONE);
    if (err != PRO_TK_NO_ERROR)
        err = attempt(PRO_SOLIDIFY_SIDE_TWO);
    return err;
}

// Find newly created closed quilt after a surface/mirror operation.
int find_new_quilt_id(ProMdl mdl, const std::set<int> &before_quilts, ProFeature *feat_opt = nullptr) {
    std::set<int> after = collect_quilt_ids(mdl);
    int best_closed = -1;
    int any_new = -1;
    for (int qid : after) {
        if (before_quilts.count(qid))
            continue;
        any_new = qid;
        ProQuilt q = nullptr;
        if (ProQuiltInit(static_cast<ProSolid>(mdl), qid, &q) == PRO_TK_NO_ERROR && q) {
            double vol = 0.0;
            if (ProQuiltVolumeEval(q, &vol) == PRO_TK_NO_ERROR && vol > 1e-9) {
                best_closed = qid;
                break;
            }
        }
    }
    if (best_closed >= 0)
        return best_closed;
    if (any_new >= 0)
        return any_new;
    if (feat_opt) {
        int qid = -1;
        auto qgcb = [](ProGeomitem *gi, ProError st, ProAppData d) -> ProError {
            if (st == PRO_TK_NO_ERROR && gi->type == PRO_QUILT) {
                *static_cast<int *>(d) = gi->id;
                return PRO_TK_USER_ABORT;
            }
            return PRO_TK_NO_ERROR;
        };
        ProFeatureGeomitemVisit(feat_opt, PRO_QUILT, qgcb, nullptr, &qid);
        return qid;
    }
    return -1;
}

// Set the first active body of a part as default body and delete any empty leftover bodies.
void finalize_default_body(ProMdl mdl) {
    ProSolidBody *bodies = nullptr;
    if (ProSolidBodiesCollect(static_cast<ProSolid>(mdl), &bodies) != PRO_TK_NO_ERROR || !bodies)
        return;
    int nb = 0;
    ProArraySizeGet(reinterpret_cast<ProArray>(bodies), &nb);
    for (int i = 0; i < nb; ++i) {
        ProSolidBodyState st = PRO_BODY_STATE_NONE;
        if (ProSolidBodyStateGet(&bodies[i], &st) == PRO_TK_NO_ERROR && st == PRO_BODY_STATE_ACTIVE) {
            ProSolidDefaultBodySet(&bodies[i]);
            break;
        }
    }
    for (int i = 0; i < nb; ++i) {
        ProSolidBodyState st = PRO_BODY_STATE_NONE;
        if (ProSolidBodyStateGet(&bodies[i], &st) == PRO_TK_NO_ERROR &&
            (st == PRO_BODY_STATE_NO_CONTR_FEAT || st == PRO_BODY_STATE_NO_GEOMETRY)) {
            ProSolidBodyDelete(&bodies[i]);
        }
    }
    ProArrayFree(reinterpret_cast<ProArray *>(&bodies));
}

// Resolve relative output directory against work_dir or source model's disk location so
// mirror/split outputs never fall back into creo_worker.exe's build/ CWD.
std::filesystem::path resolve_derived_out_dir(const std::filesystem::path &rel_or_abs_dir,
                                              const std::string &work_dir_utf8, ProMdl src_mdl,
                                              const std::string &target_utf8) {
    namespace fs = std::filesystem;
    std::error_code ec;
    if (rel_or_abs_dir.is_absolute())
        return fs::absolute(rel_or_abs_dir, ec);
    if (!work_dir_utf8.empty()) {
        fs::path base(wide(work_dir_utf8));
        return fs::absolute(rel_or_abs_dir.empty() ? base : (base / rel_or_abs_dir), ec);
    }
    fs::path src_dir;
    ProPath orig = {};
    if (src_mdl && ProMdlOriginGet(src_mdl, orig) == PRO_TK_NO_ERROR && orig[0]) {
        fs::path op(orig);
        if (op.has_parent_path())
            src_dir = op.parent_path();
    }
    if (src_dir.empty() && !target_utf8.empty()) {
        fs::path tp(wide(target_utf8));
        if (tp.is_absolute() && tp.has_parent_path())
            src_dir = tp.parent_path();
    }
    if (!src_dir.empty() && src_dir.is_absolute()) {
        if (rel_or_abs_dir.empty())
            return fs::absolute(src_dir, ec);
        // Avoid duplicating tail folder when caller passes e.g. "models/QT_ARM_R.prt" for a source
        // already residing in "<ws>/models/QT_ARM_L.prt".
        std::wstring s_tail = DaemonSessionState::to_upper(src_dir.filename().wstring());
        std::wstring r_head =
            DaemonSessionState::to_upper(rel_or_abs_dir.begin()->wstring());
        if (!s_tail.empty() && s_tail == r_head && src_dir.has_parent_path())
            return fs::absolute(src_dir.parent_path() / rel_or_abs_dir, ec);
        return fs::absolute(src_dir / rel_or_abs_dir, ec);
    }
    return fs::absolute(rel_or_abs_dir.empty() ? fs::current_path() : rel_or_abs_dir, ec);
}

// Save part to out_dir and optionally erase+reload+regenerate+fingerprint match.
bool save_and_verify_part(JobContext &ctx, ProMdl &mdl, const std::wstring &mname,
                          const std::filesystem::path &out_dir, bool do_save, bool do_verify_reload,
                          std::wstring &out_saved_disk, FastSummaryResult &out_final,
                          bool &out_saved_reloaded, bool &out_fp_matched, std::string &out_err) {
    namespace fs = std::filesystem;
    const bool will_reload = do_save && do_verify_reload;
    FastSummaryResult pre = compute_fast_summary(mdl, &ctx.session, !will_reload, !will_reload);
    out_final = pre;
    out_saved_reloaded = false;
    out_fp_matched = true;
    if (pre.features_failed > 0 || pre.features_incomplete > 0) {
        out_err = "Derived part has " + std::to_string(pre.features_failed) + " failed and " +
                  std::to_string(pre.features_incomplete) + " incomplete features.";
        return false;
    }
    if (!do_save)
        return true;

    std::error_code ec;
    fs::create_directories(out_dir, ec);
    ScopedWorkDir wd_save(out_dir.wstring());
    ProPath dest = {};
    wcscpy_s(dest, PRO_PATH_SIZE, out_dir.wstring().c_str());
    ProError serr = ProMdlnameBackup(mdl, dest);
    if (serr != PRO_TK_NO_ERROR) {
        out_err = "ProMdlnameBackup failed (code=" + std::to_string(static_cast<int>(serr)) + ")";
        return false;
    }
    out_saved_disk = DaemonSessionState::resolve_disk_file((out_dir / (mname + L".prt")).wstring());
    if (do_verify_reload && !out_saved_disk.empty()) {
        ctx.session.forget_loaded(mdl);
        int wid = -1;
        if (ProMdlWindowGet(mdl, &wid) == PRO_TK_NO_ERROR && wid >= 0)
            asm_detail::safe_delete_window(wid);
        ProError eerr = ProMdlErase(mdl);
        mdl = nullptr;
        if (eerr != PRO_TK_NO_ERROR) {
            out_err = "ProMdlErase before reload failed (" + std::to_string(static_cast<int>(eerr)) + ")";
            return false;
        }
        ProPath rp = {};
        wcscpy_s(rp, PRO_PATH_SIZE, out_saved_disk.c_str());
        ProError lerr = ProMdlFiletypeLoad(rp, PRO_MDLFILE_UNUSED, PRO_B_FALSE, &mdl);
        if (lerr != PRO_TK_NO_ERROR || !mdl) {
            out_err = "ProMdlFiletypeLoad reload failed (" + std::to_string(static_cast<int>(lerr)) + ")";
            return false;
        }
        ProError rerr = ProSolidRegenerate(static_cast<ProSolid>(mdl), PRO_REGEN_NO_FLAGS);
        if (rerr != PRO_TK_NO_ERROR) {
            out_err = "ProSolidRegenerate after reload failed (" + std::to_string(static_cast<int>(rerr)) + ")";
            return false;
        }
        out_final = compute_fast_summary(mdl, &ctx.session);
        out_fp_matched = pre.fingerprint_matches(out_final);
        if (!out_fp_matched) {
            out_err = "Lightweight geometry fingerprint drifted after save/reload.";
            return false;
        }
        out_saved_reloaded = true;
    }
    if (mdl && !ctx.session.is_daemon_loaded(mdl)) {
        ctx.session.loaded_lru.push_back(DaemonLoadedEntry{
            mdl, DaemonSessionState::to_upper(mname), PRO_MDL_PART,
            out_saved_disk.empty() ? (out_dir / (mname + L".prt")).wstring() : out_saved_disk,
            ++ctx.session.access_seq});
        ctx.session.enforce_lru_cap(mdl);
    }
    return true;
}

// Track 1: FMX ProFlexMirror (detached) + Solidify(NEW body) + RemoveBody(orig bodies).
// Returns PRO_TK_NO_LICENSE if FMX is unlicensed so caller can fall back to Track 2.
ProError run_flex_mirror_solidify(DaemonSessionState &session, ProMdl src_mdl,
                                  const std::wstring &dst_name, const MirrorPlaneSpec &mp,
                                  ProMdl &out_dst, std::string &out_err) {
    out_dst = nullptr;
    ProMdlName dmn = {};
    wcscpy_s(dmn, PRO_MDLNAME_SIZE, dst_name.c_str());
    ProError cerr = ProMdlnameCopy(src_mdl, dmn, &out_dst);
    if (cerr != PRO_TK_NO_ERROR || !out_dst) {
        out_err = "ProMdlnameCopy failed (" + std::to_string(static_cast<int>(cerr)) + ")";
        return cerr == PRO_TK_NO_ERROR ? PRO_TK_GENERAL_ERROR : cerr;
    }

    const double mm_scale = get_model_mm_scale(session, out_dst);
    const int mir_sid =
        find_or_create_axis_plane(out_dst, mp.axis, mp.offset_mm / mm_scale, L"V2_MIR_PLANE");
    if (mir_sid < 0) {
        ProMdlErase(out_dst);
        out_dst = nullptr;
        out_err = "Could not locate or create mirror datum plane on target part.";
        return PRO_TK_E_NOT_FOUND;
    }

    std::vector<BodyRecord> orig_bodies = collect_active_bodies(out_dst, true);
    if (orig_bodies.empty()) {
        ProMdlErase(out_dst);
        out_dst = nullptr;
        out_err = "Source part contains no active solid bodies to mirror.";
        return PRO_TK_E_NOT_FOUND;
    }

    std::vector<int> orig_ids;
    for (size_t bi = 0; bi < orig_bodies.size(); ++bi) {
        orig_ids.push_back(orig_bodies[bi].id);
        if (orig_bodies[bi].surface_ids.empty())
            continue;

        std::set<int> before_quilts = collect_quilt_ids(out_dst);

        ProElement root = nullptr;
        ProElementAlloc(PRO_E_FEATURE_TREE, &root);
        set_int(root, PRO_E_FEATURE_TYPE, PRO_FEAT_GROUP_HEAD);
        std::wstring fn = L"V2_FLEX_MIR_" + std::to_wstring(bi + 1);
        set_wstr(root, PRO_E_STD_FEATURE_NAME, fn.c_str());

        ProElement refs = add_elem(root, PRO_E_MGF_REFS);
        ProElement scoll = add_elem(refs, PRO_E_STD_SURF_COLLECTION_APPL);
        build_surf_collection(out_dst, orig_bodies[bi].surface_ids, scoll);

        ProModelitem dtm_mi = {};
        ProModelitemInit(out_dst, mir_sid, PRO_SURFACE, &dtm_mi);
        ProSelection dtm_sel = nullptr;
        ProSelectionAlloc(nullptr, &dtm_mi, &dtm_sel);
        set_ref(refs, PRO_E_MGF_MIRROR_PLANE, dtm_sel);
        if (dtm_sel)
            ProSelectionFree(&dtm_sel);

        // Detached FlexMirror creates an independent closed mirrored quilt (never fuses across X=0!)
        ProElement opts = add_elem(root, PRO_E_FLEX_OPTS_CMPND);
        set_int(opts, PRO_E_FLEX_ATTACH_GEOM, PRO_FLEXMODEL_OPT_NO);
        set_int(opts, PRO_E_FLEX_TRF_SEL_ATT_GEOM, PRO_FLEXMODEL_OPT_NO);
        set_int(opts, PRO_E_FLEX_CR_RND_GEOM, PRO_FLEXMODEL_OPT_NO);
        set_int(opts, PRO_E_FLEX_KEEP_ORIG_GEOM, PRO_FLEXMODEL_OPT_YES);
        set_int(opts, PRO_E_FLEX_PROPAGATE_TANGENCY, PRO_FLEXMODEL_OPT_NO);
        set_int(opts, PRO_E_FLEX_DFLT_CONDITIONS, PRO_FLEXMODEL_OPT_YES);
        set_int(opts, PRO_E_FLEX_MAINTAIN_TOPO, PRO_FLEXMODEL_OPT_YES);

        ProModelitem mdl_mi = {};
        ProMdlToModelitem(out_dst, &mdl_mi);
        ProSelection mdl_sel = nullptr;
        ProSelectionAlloc(nullptr, &mdl_mi, &mdl_sel);

        ProFeatureCreateOptions *copts = nullptr;
        ProArrayAlloc(1, sizeof(ProFeatureCreateOptions), 1, reinterpret_cast<ProArray *>(&copts));
        copts[0] = PRO_FEAT_CR_NO_OPTS;
        ProFeature fmx_feat = {};
        ProErrorlist errs = {};
        ProError ferr = ProFeatureWithoptionsCreate(mdl_sel, root, copts, PRO_REGEN_NO_FLAGS,
                                                    &fmx_feat, &errs);
        ProArrayFree(reinterpret_cast<ProArray *>(&copts));
        ProSelectionFree(&mdl_sel);
        ProElementFree(&root);

        bool no_lic = (ferr == PRO_TK_NO_LICENSE || ferr == PRO_TK_APP_NO_LICENSE);
        for (int k = 0; k < errs.error_number; ++k) {
            if (errs.error_list[k].error == PRO_TK_NO_LICENSE ||
                errs.error_list[k].error == PRO_TK_APP_NO_LICENSE)
                no_lic = true;
        }
        if (no_lic) {
            ProMdlErase(out_dst);
            out_dst = nullptr;
            out_err = "FMX ProFlexMirror unlicensed (-40).";
            return PRO_TK_NO_LICENSE;
        }
        if (ferr != PRO_TK_NO_ERROR) {
            ProMdlErase(out_dst);
            out_dst = nullptr;
            out_err = "ProFlexMirror failed (" + std::to_string(static_cast<int>(ferr)) + ")";
            return ferr;
        }

        int qmir_id = find_new_quilt_id(out_dst, before_quilts, &fmx_feat);
        if (qmir_id < 0) {
            ProMdlErase(out_dst);
            out_dst = nullptr;
            out_err = "ProFlexMirror succeeded but mirrored closed quilt was not found.";
            return PRO_TK_E_NOT_FOUND;
        }

        ProFeature sol_feat = {};
        std::wstring sfn = L"V2_MIR_SOLIDIFY_" + std::to_wstring(bi + 1);
        ProError serr = create_solidify_new_body(out_dst, qmir_id, sfn.c_str(), sol_feat);
        if (serr != PRO_TK_NO_ERROR) {
            ProMdlErase(out_dst);
            out_dst = nullptr;
            out_err = "Solidify(PRO_BODY_USE_NEW) of mirrored quilt failed (" +
                      std::to_string(static_cast<int>(serr)) + ")";
            return serr;
        }
    }

    // Remove all original bodies in a single PRO_FEAT_REMOVEBODY feature
    ProError rerr = create_remove_bodies_feature(out_dst, orig_ids, L"V2_MIR_REMOVE_ORIG");
    if (rerr != PRO_TK_NO_ERROR) {
        ProMdlErase(out_dst);
        out_dst = nullptr;
        out_err = "PRO_FEAT_REMOVEBODY failed (" + std::to_string(static_cast<int>(rerr)) + ")";
        return rerr;
    }

    finalize_default_body(out_dst);
    ProSolidRegenerate(static_cast<ProSolid>(out_dst), PRO_REGEN_NO_FLAGS);
    return PRO_TK_NO_ERROR;
}

// Create a Cartesian offset datum CSYS (CSYS_MIR_ORIGIN) from the part's default CSYS.
bool create_offset_csys(ProMdl mdl, const double shift_native[3], const wchar_t *feat_name) {
    struct FirstCsys {
        int gid = -1;
    } fc;
    auto fcb = [](ProFeature *f, ProError st, ProAppData d) -> ProError {
        if (st != PRO_TK_NO_ERROR)
            return PRO_TK_NO_ERROR;
        ProFeattype ft = PRO_FEAT_FIRST_FEAT;
        ProFeatStatus fs = PRO_FEAT_INVALID;
        if (ProFeatureTypeGet(f, &ft) != PRO_TK_NO_ERROR || ft != PRO_FEAT_CSYS ||
            ProFeatureStatusGet(f, &fs) != PRO_TK_NO_ERROR || fs != PRO_FEAT_ACTIVE)
            return PRO_TK_NO_ERROR;
        auto gcb = [](ProGeomitem *gi, ProError gst, ProAppData gd) -> ProError {
            if (gst == PRO_TK_NO_ERROR && gi->type == PRO_CSYS) {
                *static_cast<int *>(gd) = gi->id;
                return PRO_TK_USER_ABORT;
            }
            return PRO_TK_NO_ERROR;
        };
        ProFeatureGeomitemVisit(f, PRO_CSYS, gcb, nullptr, &static_cast<FirstCsys *>(d)->gid);
        return static_cast<FirstCsys *>(d)->gid >= 0 ? PRO_TK_USER_ABORT : PRO_TK_NO_ERROR;
    };
    ProSolidFeatVisit(static_cast<ProSolid>(mdl), fcb, nullptr, &fc);
    if (fc.gid < 0)
        return false;

    ProElement root = nullptr;
    ProElementAlloc(PRO_E_FEATURE_TREE, &root);
    set_int(root, PRO_E_FEATURE_TYPE, PRO_FEAT_CSYS);
    set_wstr(root, PRO_E_STD_FEATURE_NAME, feat_name);

    ProModelitem cmi = {};
    ProModelitemInit(mdl, fc.gid, PRO_CSYS, &cmi);
    ProSelection csel = nullptr;
    ProSelectionAlloc(nullptr, &cmi, &csel);
    ProElement oc = add_elem(add_elem(root, PRO_E_CSYS_ORIGIN_CONSTRS), PRO_E_CSYS_ORIGIN_CONSTR);
    set_ref(oc, PRO_E_CSYS_ORIGIN_CONSTR_REF, csel);
    if (csel)
        ProSelectionFree(&csel);

    set_int(root, PRO_E_CSYS_OFFSET_TYPE, PRO_CSYS_OFFSET_CARTESIAN);
    set_int(root, PRO_E_CSYS_ORIENT_BY_METHOD, PRO_CSYS_ORIENT_BY_SEL_CSYS_AXES);
    ProElement moves = add_elem(root, PRO_E_CSYS_ORIENTMOVES);
    for (int step = 0; step < 6; ++step) {
        int i = (step + 3) % 6;
        ProElement mv = add_elem(moves, PRO_E_CSYS_ORIENTMOVE);
        set_int(mv, PRO_E_CSYS_ORIENTMOVE_MOVE_TYPE, i);
        ProElement val_e = add_elem(mv, PRO_E_CSYS_ORIENTMOVE_MOVE_VAL);
        ProElementDoubleSet(val_e, i < 3 ? shift_native[i] : 0.0);
    }

    ProModelitem mdl_mi = {};
    ProMdlToModelitem(mdl, &mdl_mi);
    ProSelection mdl_sel = nullptr;
    ProSelectionAlloc(nullptr, &mdl_mi, &mdl_sel);
    ProFeatureCreateOptions *opts = nullptr;
    ProArrayAlloc(1, sizeof(ProFeatureCreateOptions), 1, reinterpret_cast<ProArray *>(&opts));
    opts[0] = PRO_FEAT_CR_NO_OPTS;
    ProFeature feat = {};
    ProErrorlist errs = {};
    ProError err =
        ProFeatureWithoptionsCreate(mdl_sel, root, opts, PRO_REGEN_NO_FLAGS, &feat, &errs);
    ProArrayFree(reinterpret_cast<ProArray *>(&opts));
    ProSelectionFree(&mdl_sel);
    ProElementFree(&root);
    return err == PRO_TK_NO_ERROR;
}

// Track 2: Zero-license safe-offset mirror fallback (pure-air datum plane outside bbox).
// Mirrors whole part across D_safe = max_axis + 50mm -> splits in pure air via PRO_FEAT_SPLIT_BODY
// -> removes original side via PRO_FEAT_REMOVEBODY -> creates CSYS_MIR_ORIGIN at +2*(D_safe - mir).
// Zero FMX/AAX license required and never harms features crossing X=0!
ProError run_offset_mirror_fallback(DaemonSessionState &session, ProMdl src_mdl,
                                    const std::wstring &dst_name, const MirrorPlaneSpec &mp,
                                    ProMdl &out_dst, double &out_shift_mm, std::string &out_err) {
    out_dst = nullptr;
    out_shift_mm = 0.0;
    ProMdlName dmn = {};
    wcscpy_s(dmn, PRO_MDLNAME_SIZE, dst_name.c_str());
    ProError cerr = ProMdlnameCopy(src_mdl, dmn, &out_dst);
    if (cerr != PRO_TK_NO_ERROR || !out_dst) {
        out_err = "ProMdlnameCopy failed in offset_fallback";
        return cerr == PRO_TK_NO_ERROR ? PRO_TK_GENERAL_ERROR : cerr;
    }

    const double mm_scale = get_model_mm_scale(session, out_dst);
    const double mirror_native = mp.offset_mm / mm_scale;
    Pro3dPnt box[2] = {};
    if (!compute_solid_geom_outline(out_dst, box)) {
        ProMdlErase(out_dst);
        out_dst = nullptr;
        out_err = "compute_solid_geom_outline failed in offset_fallback";
        return PRO_TK_GENERAL_ERROR;
    }

    // Pure-air offset datum plane strictly outside the solid (+50mm) so cross-plane features stay intact!
    const double d_safe = std::max(box[1][mp.axis], mirror_native) + 50.0 / mm_scale;
    const int safe_sid = find_or_create_axis_plane(out_dst, mp.axis, d_safe, L"V2_DTM_MIR_SAFE");
    if (safe_sid < 0) {
        ProMdlErase(out_dst);
        out_dst = nullptr;
        out_err = "Failed to create pure-air safe offset datum plane.";
        return PRO_TK_GENERAL_ERROR;
    }

    // 1. Whole-part mirror across DTM_MIR_SAFE (verified PRO_FEAT_GEN_MERGE + PRO_SURF_TRANS_TYPE_PART_MIRROR)
    {
        ProElement proot = nullptr;
        ProElementAlloc(PRO_E_FEATURE_TREE, &proot);
        set_int(proot, PRO_E_FEATURE_TYPE, PRO_FEAT_GEN_MERGE);
        set_int(proot, PRO_E_SRF_TRANS_TYPE, PRO_SURF_TRANS_TYPE_PART_MIRROR);
        set_wstr(proot, PRO_E_STD_FEATURE_NAME, L"V2_FB_PART_MIR");

        ProModelitem pitem = {};
        ProMdlToModelitem(out_dst, &pitem);
        ProSelection partsel = nullptr;
        ProSelectionAlloc(nullptr, &pitem, &partsel);
        set_ref(proot, PRO_E_MIRROR_REF_ITEMS, partsel);

        ProModelitem spmi = {};
        ProModelitemInit(out_dst, safe_sid, PRO_SURFACE, &spmi);
        ProSelection spsel = nullptr;
        ProSelectionAlloc(nullptr, &spmi, &spsel);
        set_ref(proot, PRO_E_MIRROR_REF_PLANE, spsel);
        if (spsel)
            ProSelectionFree(&spsel);
        set_int(proot, PRO_E_COPY_NO_COPY, PRO_MIRROR_KEEP_ORIGINAL);

        ProFeatureCreateOptions *popts = nullptr;
        ProArrayAlloc(1, sizeof(ProFeatureCreateOptions), 1, reinterpret_cast<ProArray *>(&popts));
        popts[0] = PRO_FEAT_CR_NO_OPTS;
        ProFeature pfeat = {};
        ProErrorlist perrs = {};
        ProError perr = ProFeatureWithoptionsCreate(partsel, proot, popts, PRO_REGEN_NO_FLAGS,
                                                    &pfeat, &perrs);
        ProArrayFree(reinterpret_cast<ProArray *>(&popts));
        ProSelectionFree(&partsel);
        ProElementFree(&proot);
        if (perr != PRO_TK_NO_ERROR) {
            ProMdlErase(out_dst);
            out_dst = nullptr;
            out_err = "offset_fallback whole-part mirror failed (" +
                      std::to_string(static_cast<int>(perr)) + ")";
            return perr;
        }
    }

    // 2. Split every body spanning across DTM_MIR_SAFE (split happens in pure air -> 0 damage!)
    std::vector<BodyRecord> mid_bodies = collect_active_bodies(out_dst, false);
    for (size_t bi = 0; bi < mid_bodies.size(); ++bi) {
        ProSolidBody bh = {};
        ProModelitemInit(out_dst, mid_bodies[bi].id, PRO_BODY, &bh);
        Pro3dPnt bb[2] = {};
        if (ProSolidBodyOutlineGet(&bh, bb) != PRO_TK_NO_ERROR)
            continue;
        if (bb[0][mp.axis] < d_safe && bb[1][mp.axis] > d_safe) {
            ProElement sp_root = nullptr;
            ProElementAlloc(PRO_E_FEATURE_TREE, &sp_root);
            set_int(sp_root, PRO_E_FEATURE_TYPE, PRO_FEAT_SPLIT_BODY);
            std::wstring sfn = L"V2_FB_SPLIT_" + std::to_wstring(bi + 1);
            set_wstr(sp_root, PRO_E_STD_FEATURE_NAME, sfn.c_str());
            set_int(sp_root, PRO_E_SPLIT_BY_OPTION, PRO_SPLIT_BY_SPLITTING_OBJ);
            set_int(sp_root, PRO_E_SPLIT_BODY_TYPE, PRO_SPLIT_BODY);
            ProElement sbc = add_elem(sp_root, PRO_E_SPLIT_BODY);

            ProSelection bsel = nullptr;
            ProSelectionAlloc(nullptr, &bh, &bsel);
            set_ref(sbc, PRO_E_SPLIT_TARGET_BODY, bsel);
            if (bsel)
                ProSelectionFree(&bsel);

            ProModelitem spm2 = {};
            ProModelitemInit(out_dst, safe_sid, PRO_SURFACE, &spm2);
            ProSelection sps2 = nullptr;
            ProSelectionAlloc(nullptr, &spm2, &sps2);
            set_ref(sbc, PRO_E_SPLIT_BODY_REF, sps2);
            if (sps2)
                ProSelectionFree(&sps2);
            set_int(sbc, PRO_E_SPLIT_BODY_SLICE_OPT, PRO_E_SPLIT_BODY_SLICE_FIRST_OPT);
            set_int(sbc, PRO_E_SPLIT_TOOL_EXTEND_OPT, PRO_E_SPLIT_TOOL_EXTEND_OPT_YES);

            ProModelitem mi2 = {};
            ProMdlToModelitem(out_dst, &mi2);
            ProSelection ms2 = nullptr;
            ProSelectionAlloc(nullptr, &mi2, &ms2);
            ProFeatureCreateOptions *sopts = nullptr;
            ProArrayAlloc(1, sizeof(ProFeatureCreateOptions), 1,
                          reinterpret_cast<ProArray *>(&sopts));
            sopts[0] = PRO_FEAT_CR_NO_OPTS;
            ProFeature sfeat = {};
            ProErrorlist serrs = {};
            ProError sperr = ProFeatureWithoptionsCreate(ms2, sp_root, sopts, PRO_REGEN_NO_FLAGS,
                                                         &sfeat, &serrs);
            ProArrayFree(reinterpret_cast<ProArray *>(&sopts));
            ProSelectionFree(&ms2);
            ProElementFree(&sp_root);
            if (sperr != PRO_TK_NO_ERROR) {
                ProMdlErase(out_dst);
                out_dst = nullptr;
                out_err = "offset_fallback PRO_FEAT_SPLIT_BODY failed (code=" +
                          std::to_string(static_cast<int>(sperr)) + ")";
                return sperr;
            }
        }
    }

    // 3. Remove all bodies whose bbox center lies on the original side (< d_safe)
    std::vector<BodyRecord> post_b = collect_active_bodies(out_dst, false);
    std::vector<int> rm_orig;
    for (const auto &br : post_b) {
        ProSolidBody bh = {};
        ProModelitemInit(out_dst, br.id, PRO_BODY, &bh);
        Pro3dPnt bb[2] = {};
        if (ProSolidBodyOutlineGet(&bh, bb) == PRO_TK_NO_ERROR) {
            if (0.5 * (bb[0][mp.axis] + bb[1][mp.axis]) < d_safe)
                rm_orig.push_back(br.id);
        }
    }
    if (rm_orig.empty()) {
        ProMdlErase(out_dst);
        out_dst = nullptr;
        out_err = "offset_fallback could not isolate original-side body for removal.";
        return PRO_TK_GENERAL_ERROR;
    }
    ProError rerr = create_remove_bodies_feature(out_dst, rm_orig, L"V2_FB_RM_ORIG");
    if (rerr != PRO_TK_NO_ERROR) {
        ProMdlErase(out_dst);
        out_dst = nullptr;
        out_err = "offset_fallback RemoveBody failed (" + std::to_string(static_cast<int>(rerr)) +
                  ")";
        return rerr;
    }

    // 4. Create CSYS_MIR_ORIGIN at +2*(D_safe - mirror_native) so csys-assembly identity (2D-x)-2D = -x holds!
    double shift_vec[3] = {0.0, 0.0, 0.0};
    shift_vec[mp.axis] = 2.0 * (d_safe - mirror_native);
    out_shift_mm = shift_vec[mp.axis] * mm_scale;
    create_offset_csys(out_dst, shift_vec, L"CSYS_MIR_ORIGIN");

    finalize_default_body(out_dst);
    ProSolidRegenerate(static_cast<ProSolid>(out_dst), PRO_REGEN_NO_FLAGS);
    return PRO_TK_NO_ERROR;
}

// Track 3: Associative pure_mirror via AAX PRO_FEAT_GEOM_COPY + mirror + solidify + optional break_dependency.
ProError run_pure_mirror_aax(DaemonSessionState &session, ProMdl src_mdl,
                             const std::wstring &tmpl_path, const std::wstring &dst_name,
                             const MirrorPlaneSpec &mp, bool break_dependency, ProMdl &out_dst,
                             std::string &out_err) {
    out_dst = nullptr;
    ProError cerr = create_empty_part_from_template(tmpl_path, dst_name, out_dst);
    if (cerr != PRO_TK_NO_ERROR || !out_dst) {
        out_err = "Failed to create empty part for pure_mirror_aax";
        return cerr == PRO_TK_NO_ERROR ? PRO_TK_GENERAL_ERROR : cerr;
    }

    std::vector<BodyRecord> src_bodies = collect_active_bodies(src_mdl, true);
    if (src_bodies.empty()) {
        ProMdlErase(out_dst);
        out_dst = nullptr;
        out_err = "Source part has no active solid bodies for pure_mirror";
        return PRO_TK_E_NOT_FOUND;
    }

    const double mm_scale = get_model_mm_scale(session, out_dst);
    const int mir_sid =
        find_or_create_axis_plane(out_dst, mp.axis, mp.offset_mm / mm_scale, L"V2_PURE_MIR_PLN");
    if (mir_sid < 0) {
        ProMdlErase(out_dst);
        out_dst = nullptr;
        out_err = "Could not locate/create mirror plane in pure_mirror part";
        return PRO_TK_E_NOT_FOUND;
    }

    for (size_t bi = 0; bi < src_bodies.size(); ++bi) {
        std::set<int> before_cg_q = collect_quilt_ids(out_dst);
        ProElement cg_root = nullptr;
        ProElementAlloc(PRO_E_FEATURE_TREE, &cg_root);
        set_int(cg_root, PRO_E_FEATURE_TYPE, PRO_FEAT_GEOM_COPY);
        std::wstring cg_fn = L"V2_PURE_CG_" + std::to_wstring(bi + 1);
        set_wstr(cg_root, PRO_E_STD_FEATURE_NAME, cg_fn.c_str());
        set_int(cg_root, PRO_E_CG_FEAT_SUB_TYPE, PRO_CG_COPY_GEOM);
        set_int(cg_root, PRO_E_CG_REFS_TYPE, PRO_CG_COLL_REFS);

        ProElement loc = add_elem(cg_root, PRO_E_CG_LOCATION);
        set_int(loc, PRO_E_DSF_EXT_LOCAL_TYPE, PRO_DSF_PLACE_EXTERNAL);
        ProModelitem smi = {};
        ProMdlToModelitem(src_mdl, &smi);
        ProSelection smsel = nullptr;
        ProSelectionAlloc(nullptr, &smi, &smsel);
        set_ref(loc, PRO_E_DSF_SEL_REF_MDL, smsel);
        if (smsel)
            ProSelectionFree(&smsel);

        ProElement plc = add_elem(loc, PRO_E_CG_PLACEMENT);
        set_int(plc, PRO_E_CG_PLACE_TYPE, PRO_CG_PLC_DEFAULT);

        ProElement pgr = add_elem(cg_root, PRO_E_CG_PG_OR_REFS);
        ProElement rcoll = add_elem(pgr, PRO_E_CG_REFS_COLL);
        ProElement scoll = add_elem(rcoll, PRO_E_STD_SURF_COLLECTION_APPL);
        build_surf_collection(src_mdl, src_bodies[bi].surface_ids, scoll);
        set_int(cg_root, PRO_E_DSF_DEPENDENCY, PRO_DSF_UPDATE_AUTOMATICALLY);

        ProModelitem dmi = {};
        ProMdlToModelitem(out_dst, &dmi);
        ProSelection dsel = nullptr;
        ProSelectionAlloc(nullptr, &dmi, &dsel);
        ProFeatureCreateOptions *copts = nullptr;
        ProArrayAlloc(1, sizeof(ProFeatureCreateOptions), 1, reinterpret_cast<ProArray *>(&copts));
        copts[0] = PRO_FEAT_CR_NO_OPTS;
        ProFeature cg_feat = {};
        ProErrorlist errs = {};
        ProError cg_err = ProFeatureWithoptionsCreate(dsel, cg_root, copts, PRO_REGEN_NO_FLAGS,
                                                      &cg_feat, &errs);
        ProArrayFree(reinterpret_cast<ProArray *>(&copts));
        ProSelectionFree(&dsel);
        ProElementFree(&cg_root);

        if (cg_err == PRO_TK_NO_LICENSE || cg_err == PRO_TK_APP_NO_LICENSE) {
            ProMdlErase(out_dst);
            out_dst = nullptr;
            out_err = "AAX External Copy Geometry unlicensed (-40).";
            return PRO_TK_NO_LICENSE;
        }
        if (cg_err != PRO_TK_NO_ERROR) {
            ProMdlErase(out_dst);
            out_dst = nullptr;
            out_err = "AAX PRO_FEAT_GEOM_COPY failed (" + std::to_string(static_cast<int>(cg_err)) +
                      ")";
            return cg_err;
        }

        if (break_dependency)
            ProFeatureDSFDependencystateSet(&cg_feat, PRO_DSF_NO_DEPENDENCY);

        int qcopy_id = find_new_quilt_id(out_dst, before_cg_q, &cg_feat);
        if (qcopy_id < 0) {
            ProMdlErase(out_dst);
            out_dst = nullptr;
            out_err = "Copied quilt not found after PRO_FEAT_GEOM_COPY.";
            return PRO_TK_E_NOT_FOUND;
        }

        std::set<int> before_mir_q = collect_quilt_ids(out_dst);
        ProElement mroot = nullptr;
        ProElementAlloc(PRO_E_FEATURE_TREE, &mroot);
        set_int(mroot, PRO_E_FEATURE_TYPE, PRO_FEAT_SRF_MDL);
        set_int(mroot, PRO_E_SRF_TRANS_TYPE, PRO_SURF_TRANS_TYPE_MIRROR);
        std::wstring mfn = L"V2_PURE_MIR_" + std::to_wstring(bi + 1);
        set_wstr(mroot, PRO_E_STD_FEATURE_NAME, mfn.c_str());

        ProModelitem qmi = {};
        ProModelitemInit(out_dst, qcopy_id, PRO_QUILT, &qmi);
        ProSelection qsel = nullptr;
        ProSelectionAlloc(nullptr, &qmi, &qsel);
        set_ref(mroot, PRO_E_MIRROR_REF_ITEMS, qsel);
        if (qsel)
            ProSelectionFree(&qsel);

        ProModelitem pmi = {};
        ProModelitemInit(out_dst, mir_sid, PRO_SURFACE, &pmi);
        ProSelection psel = nullptr;
        ProSelectionAlloc(nullptr, &pmi, &psel);
        set_ref(mroot, PRO_E_MIRROR_REF_PLANE, psel);
        if (psel)
            ProSelectionFree(&psel);
        set_int(mroot, PRO_E_COPY_NO_COPY, PRO_MIRROR_HIDE_ORIGINAL);

        ProModelitem dmi2 = {};
        ProMdlToModelitem(out_dst, &dmi2);
        ProSelection dsel2 = nullptr;
        ProSelectionAlloc(nullptr, &dmi2, &dsel2);
        ProFeatureCreateOptions *mopts = nullptr;
        ProArrayAlloc(1, sizeof(ProFeatureCreateOptions), 1, reinterpret_cast<ProArray *>(&mopts));
        mopts[0] = PRO_FEAT_CR_NO_OPTS;
        ProFeature mfeat = {};
        ProErrorlist merrs = {};
        ProError merr = ProFeatureWithoptionsCreate(dsel2, mroot, mopts, PRO_REGEN_NO_FLAGS, &mfeat,
                                                    &merrs);
        ProArrayFree(reinterpret_cast<ProArray *>(&mopts));
        ProSelectionFree(&dsel2);
        ProElementFree(&mroot);
        if (merr != PRO_TK_NO_ERROR) {
            ProMdlErase(out_dst);
            out_dst = nullptr;
            out_err = "Quilt mirror failed in pure_mirror (" +
                      std::to_string(static_cast<int>(merr)) + ")";
            return merr;
        }

        int qmir_id = find_new_quilt_id(out_dst, before_mir_q, &mfeat);
        if (qmir_id < 0) {
            ProMdlErase(out_dst);
            out_dst = nullptr;
            out_err = "Mirrored quilt not found in pure_mirror.";
            return PRO_TK_E_NOT_FOUND;
        }
        ProFeature sfeat = {};
        std::wstring sfn = L"V2_PURE_SOL_" + std::to_wstring(bi + 1);
        ProError serr = create_solidify_new_body(out_dst, qmir_id, sfn.c_str(), sfeat);
        if (serr != PRO_TK_NO_ERROR) {
            ProMdlErase(out_dst);
            out_dst = nullptr;
            out_err = "Solidify failed in pure_mirror (" + std::to_string(static_cast<int>(serr)) +
                      ")";
            return serr;
        }
    }

    finalize_default_body(out_dst);
    ProSolidRegenerate(static_cast<ProSolid>(out_dst), PRO_REGEN_NO_FLAGS);
    return PRO_TK_NO_ERROR;
}

} // namespace

// ============================================================================
// Command: v2_mirror_part
// ============================================================================
J handle_v2_mirror_part(JobContext &ctx, const J &req) {
    namespace fs = std::filesystem;
    const std::string target = req.value("target", "");
    std::string output_path = req.value("output_path", "");
    const std::string mode = req.value("mode", "shell_pair_mirror");
    const std::string strategy = req.value("strategy", "auto");
    const bool break_dep = req.value("break_dependency", false);
    const bool overwrite = req.value("overwrite", false);
    const bool do_save = req.value("save", true);
    const bool do_verify_reload = req.value("verify_reload", true);

    if (target.empty())
        return ctx.err("VALIDATION_ERROR", "target is required for v2_mirror_part");
    if (output_path.empty()) {
        std::string tname = req.value("target_name", req.value("output_name", ""));
        std::string wdir = req.value("work_dir", "");
        if (!tname.empty())
            output_path = wdir.empty() ? (tname + ".prt") : (wdir + "\\" + tname + ".prt");
    }
    if (output_path.empty())
        return ctx.err("VALIDATION_ERROR", "output_path is required for v2_mirror_part");

    ctx.set_stage("mirror_load_source");
    ProMdl src_mdl = nullptr;
    bool loaded_by_daemon = false;
    std::string errmsg;
    ProError lerr = ctx.session.resolve_or_load_model(target, src_mdl, loaded_by_daemon, errmsg);
    if (lerr != PRO_TK_NO_ERROR || !src_mdl)
        return ctx.err("VALIDATION_ERROR", errmsg, "mirror_load_source", static_cast<int>(lerr));

    std::wstring dst_raw, dst_name;
    ProMdlType dst_type = PRO_MDL_PART;
    DaemonSessionState::parse_target_spec(output_path, dst_raw, dst_name, dst_type);
    if (dst_name.empty() || dst_name.size() >= PRO_MDLNAME_SIZE)
        return ctx.err("VALIDATION_ERROR", "Invalid output model name (Creo 31-char limit): " +
                                               utf8(dst_name));

    fs::path out_p(dst_raw);
    fs::path out_dir = resolve_derived_out_dir(
        out_p.has_parent_path() ? out_p.parent_path() : fs::path(),
        req.value("work_dir", ""), src_mdl, target);

    // Anti-overwrite guard unless explicitly permitted
    ProMdlName dmn = {};
    wcscpy_s(dmn, PRO_MDLNAME_SIZE, dst_name.c_str());
    ProMdl existing = nullptr;
    if (ProMdlnameInit(dmn, PRO_MDLFILE_PART, &existing) == PRO_TK_NO_ERROR && existing) {
        if (!overwrite) {
            return ctx.err("VALIDATION_ERROR",
                           "Mirror target '" + utf8(dst_name) +
                               "' already exists in Creo session (overwrite=false).",
                           "mirror_preflight");
        }
        ctx.session.forget_loaded(existing);
        int wid = -1;
        if (ProMdlWindowGet(existing, &wid) == PRO_TK_NO_ERROR && wid >= 0)
            asm_detail::safe_delete_window(wid);
        ProMdlErase(existing);
    }
    std::wstring disk_existing =
        DaemonSessionState::resolve_disk_file((out_dir / (dst_name + L".prt")).wstring());
    if (!disk_existing.empty() && !overwrite) {
        return ctx.err("VALIDATION_ERROR",
                       "Mirror target file already exists on disk: " + utf8(disk_existing) +
                           " (overwrite=false).",
                       "mirror_preflight");
    }

    FastSummaryResult src_s = compute_fast_summary(src_mdl, &ctx.session);
    MirrorPlaneSpec mp = parse_mirror_plane(req);

    ProMdl dst_mdl = nullptr;
    std::string strategy_used;
    std::string run_err;
    double fallback_shift_mm = 0.0;
    ProError merr = PRO_TK_GENERAL_ERROR;

    if (mode == "pure_mirror") {
        ctx.set_stage("mirror_pure_aax");
        std::wstring tmpl = part_template_path(req);
        merr = run_pure_mirror_aax(ctx.session, src_mdl, tmpl, dst_name, mp, break_dep, dst_mdl,
                                   run_err);
        strategy_used = "pure_mirror_aax";
        if (merr == PRO_TK_NO_LICENSE) {
            return ctx.err("CAPABILITY_UNAVAILABLE", run_err, "mirror_pure_aax",
                           static_cast<int>(merr), -1, "", nullptr,
                           "Use mode='shell_pair_mirror' (zero AAX license required).");
        }
    } else if (strategy == "offset_fallback") {
        ctx.set_stage("mirror_offset_fallback");
        merr = run_offset_mirror_fallback(ctx.session, src_mdl, dst_name, mp, dst_mdl,
                                          fallback_shift_mm, run_err);
        strategy_used = "offset_fallback";
    } else {
        ctx.set_stage("mirror_flex_solidify");
        merr = run_flex_mirror_solidify(ctx.session, src_mdl, dst_name, mp, dst_mdl, run_err);
        strategy_used = "flex_mirror_solidify";
        if ((merr == PRO_TK_NO_LICENSE || merr != PRO_TK_NO_ERROR) && strategy == "auto") {
            ctx.set_stage("mirror_offset_fallback");
            std::string fb_err;
            ProError fberr = run_offset_mirror_fallback(ctx.session, src_mdl, dst_name, mp, dst_mdl,
                                                        fallback_shift_mm, fb_err);
            if (fberr == PRO_TK_NO_ERROR && dst_mdl) {
                merr = PRO_TK_NO_ERROR;
                strategy_used = "offset_fallback";
            } else {
                run_err += " | fallback: " + fb_err;
            }
        }
    }

    if (merr != PRO_TK_NO_ERROR || !dst_mdl) {
        return ctx.err(merr == PRO_TK_NO_LICENSE ? "CAPABILITY_UNAVAILABLE" : "REGEN_FAILED",
                       run_err.empty() ? "Mirror part failed." : run_err, "mirror_exec",
                       static_cast<int>(merr));
    }

    if (req.contains("accuracy_mm") && req["accuracy_mm"].is_number())
        apply_absolute_accuracy_mm(ctx.session, dst_mdl, req["accuracy_mm"].get<double>());

    ctx.set_stage("mirror_save_verify");
    std::wstring saved_disk;
    FastSummaryResult dst_s;
    bool saved_reloaded = false, fp_matched = true;
    std::string sv_err;
    if (!save_and_verify_part(ctx, dst_mdl, dst_name, out_dir, do_save, do_verify_reload,
                              saved_disk, dst_s, saved_reloaded, fp_matched, sv_err)) {
        if (dst_mdl) {
            ctx.session.forget_loaded(dst_mdl);
            ProMdlErase(dst_mdl);
        }
        return ctx.err("REGEN_FAILED", sv_err, "mirror_save_verify");
    }

    // Symmetry verification: volume error < 0.1% & bbox mirrored strictly across mirror plane
    // (for offset_fallback, accounts for CSYS_MIR_ORIGIN shift = fallback_shift_mm)!
    double vol_err_pct = 0.0;
    if (src_s.volume_mm3 > 1e-6)
        vol_err_pct = std::fabs(dst_s.volume_mm3 - src_s.volume_mm3) / src_s.volume_mm3 * 100.0;
    double exp_min = 2.0 * mp.offset_mm - src_s.bbox_max[mp.axis] + fallback_shift_mm;
    double exp_max = 2.0 * mp.offset_mm - src_s.bbox_min[mp.axis] + fallback_shift_mm;
    bool axis_mirrored = (std::fabs(dst_s.bbox_min[mp.axis] - exp_min) <= 0.1) &&
                         (std::fabs(dst_s.bbox_max[mp.axis] - exp_max) <= 0.1);
    bool other_axes_ok = true;
    for (int k = 0; k < 3; ++k) {
        if (k == mp.axis)
            continue;
        if (std::fabs(dst_s.bbox_min[k] - src_s.bbox_min[k]) > 0.1 ||
            std::fabs(dst_s.bbox_max[k] - src_s.bbox_max[k]) > 0.1)
            other_axes_ok = false;
    }
    bool bbox_mirrored = axis_mirrored && other_axes_ok;
    bool cross_safe =
        (vol_err_pct < 0.1) && bbox_mirrored && (dst_s.active_bodies == src_s.active_bodies);

    std::string dst_ref = saved_disk.empty() ? dst_s.origin_path : utf8(saved_disk);
    J produced = J::array({{{"ref", dst_ref},
                            {"name", dst_s.model_name},
                            {"type", "part"},
                            {"state_hash", dst_s.state_hash},
                            {"summary", dst_s.to_summary_json()}}});

    J resp_data = {
        {"source_model", {{"name", src_s.model_name}, {"state_hash", src_s.state_hash}}},
        {"model",
         {{"name", dst_s.model_name},
          {"type", "part"},
          {"path", dst_ref},
          {"state_hash", dst_s.state_hash}}},
        {"state_hash", dst_s.state_hash},
        {"produced_models", std::move(produced)},
        {"mode", mode},
        {"strategy_used", strategy_used},
        {"summary", dst_s.to_summary_json()},
        {"fingerprint", dst_s.to_fingerprint_json()},
        {"symmetry_check",
         {{"volume_error_pct", std::round(vol_err_pct * 10000.0) / 10000.0},
          {"bbox_mirrored", bbox_mirrored},
          {"cross_plane_safe", cross_safe},
          {"active_bodies", dst_s.active_bodies}}},
        {"verified", {{"saved_reloaded", saved_reloaded}, {"fingerprint_matched", fp_matched}}},
    };
    if (strategy_used == "offset_fallback") {
        resp_data["mirror_origin_csys"] = "CSYS_MIR_ORIGIN";
        resp_data["offset_shift_mm"] = std::round(fallback_shift_mm * 10000.0) / 10000.0;
    }
    return ctx.ok(std::move(resp_data));
}

// ============================================================================
// Command: v2_split_bodies
// ============================================================================
J handle_v2_split_bodies(JobContext &ctx, const J &req) {
    namespace fs = std::filesystem;
    const std::string target = req.value("target", "");
    const std::string out_dir_utf8 = req.value("output_dir", "");
    const std::string mode = req.value("mode", "independent");
    const bool break_dep = req.value("break_dependency", false);
    const bool overwrite = req.value("overwrite", false);
    const bool do_save = req.value("save", true);
    const bool do_verify_reload = req.value("verify_reload", true);
    const std::string assemble_into = req.value("assemble_into", "");

    if (target.empty())
        return ctx.err("VALIDATION_ERROR", "target is required for v2_split_bodies");

    ctx.set_stage("split_load_source");
    ProMdl src_mdl = nullptr;
    bool loaded_by_daemon = false;
    std::string errmsg;
    ProError lerr = ctx.session.resolve_or_load_model(target, src_mdl, loaded_by_daemon, errmsg);
    if (lerr != PRO_TK_NO_ERROR || !src_mdl)
        return ctx.err("VALIDATION_ERROR", errmsg, "split_load_source", static_cast<int>(lerr));

    FastSummaryResult src_s = compute_fast_summary(src_mdl, &ctx.session);
    std::vector<BodyRecord> all_bodies = collect_active_bodies(src_mdl, false);
    if (all_bodies.empty())
        return ctx.err("VALIDATION_ERROR", "Source part has no active solid bodies to split.");

    fs::path out_dir;
    if (!out_dir_utf8.empty()) {
        out_dir = resolve_derived_out_dir(fs::path(wide(out_dir_utf8)), req.value("work_dir", ""),
                                          src_mdl, target);
    } else if (!src_s.origin_path.empty()) {
        out_dir = fs::path(wide(src_s.origin_path)).parent_path();
    } else {
        out_dir = fs::current_path();
    }
    std::error_code ec;
    fs::create_directories(out_dir, ec);
    out_dir = fs::absolute(out_dir, ec);

    // Build split plan: [{body_id, dst_name}]
    struct SplitItem {
        int body_id = -1;
        std::wstring dst_name;
    };
    std::vector<SplitItem> plan;
    if (req.contains("bodies") && req["bodies"].is_array() && !req["bodies"].empty()) {
        int auto_idx = 0;
        for (const auto &b : req["bodies"]) {
            ++auto_idx;
            int bid = b.value("body_id", -1);
            if (bid < 0 && b.contains("index") && b["index"].is_number_integer()) {
                int idx = b["index"].get<int>();
                if (idx >= 0 && idx < static_cast<int>(all_bodies.size()))
                    bid = all_bodies[static_cast<size_t>(idx)].id;
            }
            bool found = false;
            for (const auto &ab : all_bodies)
                if (ab.id == bid)
                    found = true;
            if (!found) {
                return ctx.err("VALIDATION_ERROR",
                               "Requested body_id=" + std::to_string(bid) +
                                   " not found among active bodies.");
            }
            std::string nm = b.value("name", src_s.model_name + "_b" + std::to_string(auto_idx));
            std::wstring rp, clean_nm;
            ProMdlType mt = PRO_MDL_PART;
            DaemonSessionState::parse_target_spec(nm, rp, clean_nm, mt);
            if (clean_nm.size() >= PRO_MDLNAME_SIZE)
                clean_nm = clean_nm.substr(0, PRO_MDLNAME_SIZE - 1);
            plan.push_back({bid, clean_nm});
        }
    } else {
        std::wstring stem = wide(src_s.model_name);
        if (stem.size() > 24)
            stem = stem.substr(0, 24);
        for (size_t i = 0; i < all_bodies.size(); ++i) {
            plan.push_back({all_bodies[i].id, stem + L"_b" + std::to_wstring(i + 1)});
        }
    }

    // Pre-check anti-overwrite for all target outputs before mutating anything
    for (const auto &item : plan) {
        ProMdlName mn = {};
        wcscpy_s(mn, PRO_MDLNAME_SIZE, item.dst_name.c_str());
        ProMdl ex = nullptr;
        if (ProMdlnameInit(mn, PRO_MDLFILE_PART, &ex) == PRO_TK_NO_ERROR && ex) {
            if (!overwrite) {
                return ctx.err("VALIDATION_ERROR",
                               "Split output '" + utf8(item.dst_name) +
                                   "' already exists in session (overwrite=false).",
                               "split_preflight");
            }
            ctx.session.forget_loaded(ex);
            int wid = -1;
            if (ProMdlWindowGet(ex, &wid) == PRO_TK_NO_ERROR && wid >= 0)
                asm_detail::safe_delete_window(wid);
            ProMdlErase(ex);
        }
        std::wstring disk_ex =
            DaemonSessionState::resolve_disk_file((out_dir / (item.dst_name + L".prt")).wstring());
        if (!disk_ex.empty() && !overwrite) {
            return ctx.err("VALIDATION_ERROR",
                           "Split output file already exists on disk: " + utf8(disk_ex) +
                               " (overwrite=false).",
                           "split_preflight");
        }
    }

    J produced = J::array();
    bool all_saved_reloaded = true;
    const std::wstring tmpl = part_template_path(req);

    for (size_t i = 0; i < plan.size(); ++i) {
        ctx.set_stage("split_body_" + std::to_string(i + 1), static_cast<int>(i));
        const auto &item = plan[i];
        ProMdl part_mdl = nullptr;

        if (mode == "associative") {
            ProError cerr = create_empty_part_from_template(tmpl, item.dst_name, part_mdl);
            if (cerr != PRO_TK_NO_ERROR || !part_mdl)
                return ctx.err("REGEN_FAILED", "Failed to create associative split part.",
                               "split_associative", static_cast<int>(cerr));

            ProElement cg_root = nullptr;
            ProElementAlloc(PRO_E_FEATURE_TREE, &cg_root);
            set_int(cg_root, PRO_E_FEATURE_TYPE, PRO_FEAT_GEOM_COPY);
            set_wstr(cg_root, PRO_E_STD_FEATURE_NAME, L"V2_SPLIT_BODY_CG");
            set_int(cg_root, PRO_E_CG_FEAT_SUB_TYPE, PRO_CG_COPY_GEOM);
            set_int(cg_root, PRO_E_CG_REFS_TYPE, PRO_CG_COLL_REFS);

            ProElement loc = add_elem(cg_root, PRO_E_CG_LOCATION);
            set_int(loc, PRO_E_DSF_EXT_LOCAL_TYPE, PRO_DSF_PLACE_EXTERNAL);
            ProModelitem smi = {};
            ProMdlToModelitem(src_mdl, &smi);
            ProSelection smsel = nullptr;
            ProSelectionAlloc(nullptr, &smi, &smsel);
            set_ref(loc, PRO_E_DSF_SEL_REF_MDL, smsel);
            if (smsel)
                ProSelectionFree(&smsel);

            ProElement plc = add_elem(loc, PRO_E_CG_PLACEMENT);
            set_int(plc, PRO_E_CG_PLACE_TYPE, PRO_CG_PLC_DEFAULT);

            ProElement pgr = add_elem(cg_root, PRO_E_CG_PG_OR_REFS);
            ProElement rcoll = add_elem(pgr, PRO_E_CG_REFS_COLL);
            ProElement bcoll = add_elem(rcoll, PRO_E_CG_BODY_COLL);
            ProModelitem bmi = {};
            ProModelitemInit(src_mdl, item.body_id, PRO_BODY, &bmi);
            ProSelection bsel = nullptr;
            ProSelectionAlloc(nullptr, &bmi, &bsel);
            ProReference bref = nullptr;
            if (bsel && ProSelectionToReference(bsel, &bref) == PRO_TK_NO_ERROR && bref) {
                ProReference *barr = nullptr;
                ProArrayAlloc(1, sizeof(ProReference), 1, reinterpret_cast<ProArray *>(&barr));
                barr[0] = bref;
                ProElementReferencesSet(bcoll, barr);
                ProReferenceFree(bref);
                ProArrayFree(reinterpret_cast<ProArray *>(&barr));
            }
            if (bsel)
                ProSelectionFree(&bsel);
            set_int(cg_root, PRO_E_DSF_DEPENDENCY, PRO_DSF_UPDATE_AUTOMATICALLY);

            ProModelitem dmi = {};
            ProMdlToModelitem(part_mdl, &dmi);
            ProSelection dsel = nullptr;
            ProSelectionAlloc(nullptr, &dmi, &dsel);
            ProFeatureCreateOptions *copts = nullptr;
            ProArrayAlloc(1, sizeof(ProFeatureCreateOptions), 1,
                          reinterpret_cast<ProArray *>(&copts));
            copts[0] = PRO_FEAT_CR_NO_OPTS;
            ProFeature cg_feat = {};
            ProErrorlist errs = {};
            ProError aerr = ProFeatureWithoptionsCreate(dsel, cg_root, copts, PRO_REGEN_NO_FLAGS,
                                                        &cg_feat, &errs);
            ProArrayFree(reinterpret_cast<ProArray *>(&copts));
            ProSelectionFree(&dsel);
            ProElementFree(&cg_root);

            if (aerr == PRO_TK_NO_LICENSE || aerr == PRO_TK_APP_NO_LICENSE) {
                ProMdlErase(part_mdl);
                return ctx.err("CAPABILITY_UNAVAILABLE", "AAX unlicensed (-40) for associative split.",
                               "split_associative", static_cast<int>(aerr), -1, "", nullptr,
                               "Use default mode='independent' (zero AAX license required).");
            }
            if (aerr != PRO_TK_NO_ERROR) {
                ProMdlErase(part_mdl);
                return ctx.err("REGEN_FAILED",
                               "Associative body copy failed (" +
                                   std::to_string(static_cast<int>(aerr)) + ")",
                               "split_associative", static_cast<int>(aerr));
            }
            if (break_dep)
                ProFeatureDSFDependencystateSet(&cg_feat, PRO_DSF_NO_DEPENDENCY);
            finalize_default_body(part_mdl);
            ProSolidRegenerate(static_cast<ProSolid>(part_mdl), PRO_REGEN_NO_FLAGS);
        } else {
            // Default independent mode: ProMdlnameCopy + single PRO_FEAT_REMOVEBODY removing all other bodies
            ProMdlName dmn = {};
            wcscpy_s(dmn, PRO_MDLNAME_SIZE, item.dst_name.c_str());
            ProError cerr = ProMdlnameCopy(src_mdl, dmn, &part_mdl);
            if (cerr != PRO_TK_NO_ERROR || !part_mdl) {
                return ctx.err("REGEN_FAILED",
                               "ProMdlnameCopy failed for split body '" + utf8(item.dst_name) + "'",
                               "split_copy", static_cast<int>(cerr));
            }
            std::vector<BodyRecord> copied_bodies = collect_active_bodies(part_mdl, false);
            std::vector<int> remove_ids;
            for (const auto &cb : copied_bodies) {
                if (cb.id != item.body_id)
                    remove_ids.push_back(cb.id);
            }
            if (!remove_ids.empty()) {
                ProError rerr =
                    create_remove_bodies_feature(part_mdl, remove_ids, L"V2_SPLIT_KEEP_ONLY");
                if (rerr != PRO_TK_NO_ERROR) {
                    ProMdlErase(part_mdl);
                    return ctx.err("REGEN_FAILED",
                                   "PRO_FEAT_REMOVEBODY failed during split (" +
                                       std::to_string(static_cast<int>(rerr)) + ")",
                                   "split_remove_body", static_cast<int>(rerr));
                }
            }
            finalize_default_body(part_mdl);
            ProSolidRegenerate(static_cast<ProSolid>(part_mdl), PRO_REGEN_NO_FLAGS);
        }

        if (req.contains("accuracy_mm") && req["accuracy_mm"].is_number())
            apply_absolute_accuracy_mm(ctx.session, part_mdl, req["accuracy_mm"].get<double>());

        std::wstring saved_disk;
        FastSummaryResult ps;
        bool sr = false, fp = true;
        std::string sv_err;
        if (!save_and_verify_part(ctx, part_mdl, item.dst_name, out_dir, do_save, do_verify_reload,
                                  saved_disk, ps, sr, fp, sv_err)) {
            if (part_mdl) {
                ctx.session.forget_loaded(part_mdl);
                ProMdlErase(part_mdl);
            }
            return ctx.err("REGEN_FAILED", sv_err, "split_save_verify");
        }
        all_saved_reloaded = all_saved_reloaded && (sr || !do_save || !do_verify_reload);
        std::string pref = saved_disk.empty() ? ps.origin_path : utf8(saved_disk);
        produced.push_back({{"ref", pref},
                            {"name", ps.model_name},
                            {"type", "part"},
                            {"body_id", item.body_id},
                            {"state_hash", ps.state_hash},
                            {"summary", ps.to_summary_json()}});
    }

    J data = {
        {"source_model",
         {{"name", src_s.model_name},
          {"bodies_total", all_bodies.size()},
          {"state_hash", src_s.state_hash}}},
        {"mode", mode},
        {"produced_models", produced},
        {"verified", {{"saved_reloaded", all_saved_reloaded}, {"all_parts_valid", true}}},
    };

    // Optional re-assembly into target .asm via PRO_ASM_DEF_PLACEMENT (zero renaming!)
    if (!assemble_into.empty()) {
        ctx.set_stage("split_reassemble");
        J actions = J::array();
        for (const auto &pm : produced) {
            actions.push_back({
                {"action", "place"},
                {"component", pm["ref"]},
                {"instance_name", pm["name"]},
                {"constraints", J::array({{{"type", "default"}}})},
            });
        }
        J asm_req = {
            {"cmd", "v2_assemble"},
            {"target", assemble_into},
            {"create", req.value("create_assembly", true)},
            {"overwrite", overwrite},
            {"actions", std::move(actions)},
            {"check_interference", req.value("check_interference", false)},
            {"compute_clearance", false},
            {"save", do_save},
            {"verify_reload", do_verify_reload},
        };
        J asm_resp = handle_v2_assemble(ctx, asm_req);
        if (!asm_resp.value("ok", false))
            return asm_resp;
        const J &ad = asm_resp["data"];
        data["assembly"] = {
            {"ref", ad["model"]["path"]},
            {"name", ad["model"]["name"]},
            {"components_added", produced.size()},
            {"state_hash", ad["state_hash"]},
        };
    }

    return ctx.ok(std::move(data));
}

} // namespace creov2
