// v2_skeleton.cpp - Phase 2/3 Top-Down Skeleton / Publish Geometry / Copy Geometry DAG Engine.
//   - v2_skeleton_create : AAX native skeleton (ProAsmSkeletonMdlnameCreate) with automatic
//                          graceful fallback to fixed-placement skeleton part when AAX is absent.
//   - v2_publish_geom    : Creates PRO_FEAT_GEOM_COPY (sub-type PRO_CG_PUB_GEOM) publishing
//                          datums, axes, csys, surfaces/quilts, curves, or bodies.
//   - v2_copy_geom       : Creates unidirectional PRO_FEAT_GEOM_COPY (sub-type PRO_CG_COPY_GEOM)
//                          subscribing to Publish Geometry or direct refs, with strict pre-flight
//                          DAG cycle detection via ProMdlDependenciesDataList!
#include "pch.h"
#include "v2_phase3_api.h"
#include "v2_asm_internal.h"
#include <ProSkeleton.h>
#include <ProDataShareFeat.h>
#include <ProDtmPln.h>
#include <ProDtmAxis.h>
#include <ProCsys.h>
#include <ProAxis.h>
#include <ProQuilt.h>
#include <ProParameter.h>
#include <ProParamval.h>
#include <ProReference.h>
#include <ProSrfcollection.h>
#include <ProCrvcollection.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <queue>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

namespace creov2 {

namespace {

namespace fs = std::filesystem;

std::string sk_upper(std::string s) {
    for (char &c : s)
        c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    return s;
}

std::string sk_lower(std::string s) {
    for (char &c : s)
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

std::string sk_mdl_name(ProMdl mdl) {
    ProMdlName mn = {};
    if (mdl && ProMdlMdlnameGet(mdl, mn) == PRO_TK_NO_ERROR)
        return utf8(mn);
    return "";
}

double sk_mm_scale(DaemonSessionState &session, ProMdl mdl) {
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

ProError sk_resolve_model(DaemonSessionState &session, const std::string &target,
                          const std::string &work_dir, ProMdl &out_mdl, std::string &out_err) {
    bool loaded = false;
    ProError err = session.resolve_or_load_model(target, out_mdl, loaded, out_err);
    if (err == PRO_TK_NO_ERROR && out_mdl)
        return PRO_TK_NO_ERROR;
    if (!work_dir.empty()) {
        fs::path wp(wide(work_dir));
        fs::path tp(wide(target));
        if (!tp.is_absolute()) {
            std::wstring cand = DaemonSessionState::resolve_disk_file((wp / tp).wstring());
            if (cand.empty() && !tp.has_extension()) {
                cand = DaemonSessionState::resolve_disk_file((wp / (tp.wstring() + L".prt")).wstring());
                if (cand.empty())
                    cand = DaemonSessionState::resolve_disk_file(
                        (wp / (tp.wstring() + L".asm")).wstring());
            }
            if (!cand.empty()) {
                ScopedWorkDir wd(fs::path(cand).parent_path().wstring());
                return session.resolve_or_load_model(utf8(cand), out_mdl, loaded, out_err);
            }
        }
    }
    return err;
}

ProElement sk_elem(ProElement parent, ProElemId id) {
    ProElement e = nullptr;
    ProElementAlloc(id, &e);
    if (parent && e)
        ProElemtreeElementAdd(parent, nullptr, e);
    return e;
}

void sk_int(ProElement parent, ProElemId id, int v) {
    ProElement e = sk_elem(parent, id);
    if (e)
        ProElementIntegerSet(e, v);
}

void sk_double(ProElement parent, ProElemId id, double v) {
    ProElement e = sk_elem(parent, id);
    if (e)
        ProElementDoubleSet(e, v);
}

void sk_wstr(ProElement parent, ProElemId id, const std::wstring &s) {
    ProElement e = sk_elem(parent, id);
    if (e)
        ProElementWstringSet(e, const_cast<wchar_t *>(s.c_str()));
}

ProError sk_set_ref(ProElement parent, ProElemId id, ProSelection sel) {
    if (!sel)
        return PRO_TK_BAD_INPUTS;
    ProElement e = sk_elem(parent, id);
    if (!e)
        return PRO_TK_GENERAL_ERROR;
    ProReference ref = nullptr;
    ProError err = ProSelectionToReference(sel, &ref);
    if (err != PRO_TK_NO_ERROR || !ref)
        return err == PRO_TK_NO_ERROR ? PRO_TK_GENERAL_ERROR : err;
    err = ProElementReferenceSet(e, ref);
    if (err != PRO_TK_NO_ERROR)
        ProReferenceFree(ref);
    return err;
}

ProError sk_set_refs(ProElement parent, ProElemId id, const std::vector<ProSelection> &sels) {
    if (sels.empty())
        return PRO_TK_BAD_INPUTS;
    ProElement e = sk_elem(parent, id);
    if (!e)
        return PRO_TK_GENERAL_ERROR;
    ProReference *refs = nullptr;
    if (ProArrayAlloc(0, sizeof(ProReference), 1, reinterpret_cast<ProArray *>(&refs)) !=
        PRO_TK_NO_ERROR)
        return PRO_TK_GENERAL_ERROR;
    for (ProSelection sel : sels) {
        ProReference r = nullptr;
        if (ProSelectionToReference(sel, &r) == PRO_TK_NO_ERROR && r)
            ProArrayObjectAdd(reinterpret_cast<ProArray *>(&refs), PRO_VALUE_UNUSED, 1, &r);
    }
    int n = 0;
    ProArraySizeGet(reinterpret_cast<ProArray>(refs), &n);
    ProError err = (n > 0) ? ProElementReferencesSet(e, refs) : PRO_TK_E_NOT_FOUND;
    for (int i = 0; i < n; ++i)
        if (refs[i])
            ProReferenceFree(refs[i]);
    ProArrayFree(reinterpret_cast<ProArray *>(&refs));
    return err;
}

ProError sk_set_srf_coll(ProElement parent, ProElemId id, const std::vector<ProSelection> &sels) {
    if (sels.empty())
        return PRO_TK_BAD_INPUTS;
    ProElement e = sk_elem(parent, id);
    if (!e)
        return PRO_TK_GENERAL_ERROR;
    ProCollection coll = nullptr;
    ProError err = ProSrfcollectionAlloc(&coll);
    if (err != PRO_TK_NO_ERROR || !coll)
        return err == PRO_TK_NO_ERROR ? PRO_TK_GENERAL_ERROR : err;
    for (ProSelection sel : sels) {
        ProSrfcollinstr instr = nullptr;
        if (ProSrfcollinstrAlloc(PRO_SURFCOLL_SINGLE_SURF, PRO_B_TRUE, &instr) != PRO_TK_NO_ERROR ||
            !instr)
            continue;
        ProReference ref = nullptr;
        if (ProSelectionToReference(sel, &ref) == PRO_TK_NO_ERROR && ref) {
            ProSrfcollref sref = nullptr;
            if (ProSrfcollrefAlloc(PRO_SURFCOLL_REF_SINGLE, ref, &sref) == PRO_TK_NO_ERROR &&
                sref) {
                ProSrfcollinstrReferenceAdd(instr, sref);
                ProSrfcollectionInstructionAdd(coll, instr);
                ProSrfcollrefFree(sref);
            }
            ProReferenceFree(ref);
        }
        ProSrfcollinstrFree(instr);
    }
    err = ProElementCollectionSet(e, coll);
    ProCollectionFree(&coll);
    return err;
}

ProError sk_set_crv_coll(ProElement parent, ProElemId id, const std::vector<ProSelection> &sels) {
    if (sels.empty())
        return PRO_TK_BAD_INPUTS;
    ProElement e = sk_elem(parent, id);
    if (!e)
        return PRO_TK_GENERAL_ERROR;
    ProCollection coll = nullptr;
    ProError err = ProCrvcollectionAlloc(&coll);
    if (err != PRO_TK_NO_ERROR || !coll)
        return err == PRO_TK_NO_ERROR ? PRO_TK_GENERAL_ERROR : err;
    for (ProSelection sel : sels) {
        ProCrvcollinstr instr = nullptr;
        if (ProCrvcollinstrAlloc(PRO_CURVCOLL_ADD_ONE_INSTR, &instr) != PRO_TK_NO_ERROR || !instr)
            continue;
        ProReference ref = nullptr;
        if (ProSelectionToReference(sel, &ref) == PRO_TK_NO_ERROR && ref) {
            ProCrvcollinstrReferenceAdd(instr, ref);
            ProCrvcollectionInstructionAdd(coll, instr);
            ProReferenceFree(ref);
        }
        ProCrvcollinstrFree(instr);
    }
    err = ProElementCollectionSet(e, coll);
    ProCollectionFree(&coll);
    return err;
}

// Create an offset datum plane inside `mdl` based on an existing datum plane.
bool create_offset_datum_plane(ProMdl mdl, const std::string &base_spec, double offset_native,
                               const std::string &name, int &out_feat_id, std::string &out_err) {
    out_feat_id = -1;
    int base_sid = asm_detail::find_datum_plane_sid(mdl, base_spec);
    if (base_sid < 0) {
        out_err = "Base datum plane not found: " + base_spec;
        return false;
    }
    ProElement root = nullptr;
    ProElementAlloc(PRO_E_FEATURE_TREE, &root);
    sk_int(root, PRO_E_FEATURE_TYPE, PRO_FEAT_DATUM);
    if (!name.empty())
        sk_wstr(root, PRO_E_STD_FEATURE_NAME, wide(name));

    ProElement constrs = sk_elem(root, PRO_E_DTMPLN_CONSTRAINTS);
    ProElement c = sk_elem(constrs, PRO_E_DTMPLN_CONSTRAINT);
    sk_int(c, PRO_E_DTMPLN_CONSTR_TYPE, PRO_DTMPLN_OFFS);

    ProModelitem ref_mi = {};
    ProModelitemInit(mdl, base_sid, PRO_SURFACE, &ref_mi);
    ProSelection ref_sel = nullptr;
    ProSelectionAlloc(nullptr, &ref_mi, &ref_sel);
    sk_set_ref(c, PRO_E_DTMPLN_CONSTR_REF, ref_sel);
    if (ref_sel)
        ProSelectionFree(&ref_sel);
    sk_double(c, PRO_E_DTMPLN_CONSTR_REF_OFFSET, offset_native);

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

    if (err != PRO_TK_NO_ERROR) {
        out_err = "Failed creating datum plane '" + name + "' (ProError=" +
                  std::to_string(static_cast<int>(err)) + ").";
        return false;
    }
    out_feat_id = feat.id;
    return true;
}

// Create a datum axis at the intersection of two datum planes (PRO_DTMAXIS_TWO_PLN).
bool create_two_plane_datum_axis(ProMdl mdl, const std::string &plane1, const std::string &plane2,
                                 const std::string &name, int &out_feat_id, std::string &out_err) {
    out_feat_id = -1;
    int sid1 = asm_detail::find_datum_plane_sid(mdl, plane1);
    int sid2 = asm_detail::find_datum_plane_sid(mdl, plane2);
    if (sid1 < 0 || sid2 < 0) {
        out_err = "Datum axis planes not found: " + plane1 + ", " + plane2;
        return false;
    }
    ProElement root = nullptr;
    ProElementAlloc(PRO_E_FEATURE_TREE, &root);
    sk_int(root, PRO_E_FEATURE_TYPE, PRO_FEAT_DATUM_AXIS);
    if (!name.empty())
        sk_wstr(root, PRO_E_STD_FEATURE_NAME, wide(name));

    ProElement constrs = sk_elem(root, PRO_E_DTMAXIS_CONSTRAINTS);
    for (int sid : {sid1, sid2}) {
        ProElement c = sk_elem(constrs, PRO_E_DTMAXIS_CONSTRAINT);
        sk_int(c, PRO_E_DTMAXIS_CONSTR_TYPE, PRO_DTMAXIS_CONSTR_TYPE_THRU);
        ProModelitem mi = {};
        ProModelitemInit(mdl, sid, PRO_SURFACE, &mi);
        ProSelection sel = nullptr;
        ProSelectionAlloc(nullptr, &mi, &sel);
        sk_set_ref(c, PRO_E_DTMAXIS_CONSTR_REF, sel);
        if (sel)
            ProSelectionFree(&sel);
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

    if (err != PRO_TK_NO_ERROR) {
        out_err = "Failed creating datum axis '" + name + "' (ProError=" +
                  std::to_string(static_cast<int>(err)) + ").";
        return false;
    }
    out_feat_id = feat.id;
    return true;
}

bool set_model_parameter(ProMdl mdl, const std::string &pname, const J &val, std::string &out_err) {
    ProModelitem owner = {};
    if (ProMdlToModelitem(mdl, &owner) != PRO_TK_NO_ERROR) {
        out_err = "ProMdlToModelitem failed for parameter " + pname;
        return false;
    }
    std::wstring wn = wide(sk_upper(pname));
    if (wn.empty() || wn.size() >= PRO_NAME_SIZE) {
        out_err = "Invalid parameter name: " + pname;
        return false;
    }
    ProName pn = {};
    wcscpy_s(pn, PRO_NAME_SIZE, wn.c_str());

    ProParamvalue pv = {};
    if (val.is_boolean()) {
        short bv = val.get<bool>() ? 1 : 0;
        ProParamvalueSet(&pv, &bv, PRO_PARAM_BOOLEAN);
    } else if (val.is_number_integer()) {
        int iv = val.get<int>();
        ProParamvalueSet(&pv, &iv, PRO_PARAM_INTEGER);
    } else if (val.is_number()) {
        double dv = val.get<double>();
        ProParamvalueSet(&pv, &dv, PRO_PARAM_DOUBLE);
    } else if (val.is_string()) {
        std::wstring ws = wide(val.get<std::string>());
        if (ws.size() >= PRO_LINE_SIZE)
            ws = ws.substr(0, PRO_LINE_SIZE - 1);
        ProLine pl = {};
        wcscpy_s(pl, PRO_LINE_SIZE, ws.c_str());
        ProParamvalueSet(&pv, pl, PRO_PARAM_STRING);
    } else {
        out_err = "Unsupported parameter value type for " + pname;
        return false;
    }

    ProParameter param = {};
    ProError err = ProParameterInit(&owner, pn, &param);
    if (err == PRO_TK_NO_ERROR) {
        err = ProParameterValueWithUnitsSet(&param, &pv, nullptr);
    } else {
        err = ProParameterWithUnitsCreate(&owner, pn, &pv, nullptr, &param);
    }
    if (err != PRO_TK_NO_ERROR) {
        out_err = "Failed setting parameter '" + pname + "' (ProError=" +
                  std::to_string(static_cast<int>(err)) + ").";
        return false;
    }
    return true;
}

// Lookup helpers inside a part/skeleton for Publish/Copy Geometry reference resolution
struct GeomItemByName {
    ProType want_geom_type = PRO_TYPE_UNUSED;
    std::string want_name_up;
    int geom_id = -1;
};

ProError sk_find_geom_cb(ProGeomitem *gi, ProError st, ProAppData d) {
    auto *ctx = static_cast<GeomItemByName *>(d);
    if (st == PRO_TK_NO_ERROR && gi && gi->type == ctx->want_geom_type) {
        ctx->geom_id = gi->id;
        return PRO_TK_USER_ABORT;
    }
    return PRO_TK_NO_ERROR;
}

ProError sk_find_feat_geom_cb(ProFeature *f, ProError st, ProAppData d) {
    if (st != PRO_TK_NO_ERROR || !f)
        return PRO_TK_NO_ERROR;
    auto *ctx = static_cast<GeomItemByName *>(d);
    ProFeatStatus fs = PRO_FEAT_INVALID;
    if (ProFeatureStatusGet(f, &fs) != PRO_TK_NO_ERROR || fs != PRO_FEAT_ACTIVE)
        return PRO_TK_NO_ERROR;
    if (!ctx->want_name_up.empty()) {
        ProName fn = {};
        if (ProModelitemNameGet(f, fn) != PRO_TK_NO_ERROR ||
            sk_upper(utf8(fn)) != ctx->want_name_up)
            return PRO_TK_NO_ERROR;
    }
    ProFeatureGeomitemVisit(f, ctx->want_geom_type, sk_find_geom_cb, nullptr, ctx);
    if (ctx->geom_id >= 0)
        return PRO_TK_USER_ABORT;
    return PRO_TK_NO_ERROR;
}

int find_geom_by_name(ProMdl mdl, ProType gtype, const std::string &name) {
    GeomItemByName ctx{gtype, sk_upper(name), -1};
    ProSolidFeatVisit(static_cast<ProSolid>(mdl), sk_find_feat_geom_cb, nullptr, &ctx);
    return ctx.geom_id;
}

// Find a Publish Geometry feature (PRO_FEAT_GEOM_COPY with subtype PRO_CG_PUB_GEOM, or by name)
struct PubGeomFinder {
    std::string want_name_up;
    int feat_id = -1;
    std::string found_name;
};

ProError find_pubgeom_cb(ProFeature *f, ProError st, ProAppData d) {
    if (st != PRO_TK_NO_ERROR || !f)
        return PRO_TK_NO_ERROR;
    auto *pf = static_cast<PubGeomFinder *>(d);
    ProFeattype ft = PRO_FEAT_FIRST_FEAT;
    ProFeatStatus fs = PRO_FEAT_INVALID;
    if (ProFeatureTypeGet(f, &ft) != PRO_TK_NO_ERROR ||
        ProFeatureStatusGet(f, &fs) != PRO_TK_NO_ERROR || fs != PRO_FEAT_ACTIVE)
        return PRO_TK_NO_ERROR;
    if (ft != PRO_FEAT_GEOM_COPY)
        return PRO_TK_NO_ERROR;

    ProName fn = {};
    std::string fname;
    if (ProModelitemNameGet(f, fn) == PRO_TK_NO_ERROR && fn[0])
        fname = utf8(fn);
    if (!pf->want_name_up.empty()) {
        if (sk_upper(fname) != pf->want_name_up)
            return PRO_TK_NO_ERROR;
    }
    pf->feat_id = f->id;
    pf->found_name = fname;
    return PRO_TK_USER_ABORT;
}

// Find a quilt's surfaces in `mdl` (by feature name or quilt id).
void collect_quilt_surfaces(ProMdl mdl, int quilt_id, ProAsmcomppath *cpath_opt,
                            std::vector<ProSelection> &out_sels) {
    ProQuilt q = nullptr;
    if (ProQuiltInit(static_cast<ProSolid>(mdl), quilt_id, &q) != PRO_TK_NO_ERROR || !q)
        return;
    struct QCtx {
        ProMdl mdl;
        ProAsmcomppath *cpath;
        std::vector<ProSelection> *out;
    } qctx{mdl, cpath_opt, &out_sels};
    auto cb = [](ProSurface srf, ProError st, ProAppData d) -> ProError {
        if (st != PRO_TK_NO_ERROR || !srf)
            return PRO_TK_NO_ERROR;
        auto *q = static_cast<QCtx *>(d);
        int sid = -1;
        if (ProSurfaceIdGet(srf, &sid) == PRO_TK_NO_ERROR && sid >= 0) {
            ProModelitem mi = {};
            ProModelitemInit(q->mdl, sid, PRO_SURFACE, &mi);
            ProSelection sel = nullptr;
            if (ProSelectionAlloc(q->cpath, &mi, &sel) == PRO_TK_NO_ERROR && sel)
                q->out->push_back(sel);
        }
        return PRO_TK_NO_ERROR;
    };
    ProQuiltSurfaceVisit(q, cb, nullptr, &qctx);
}

struct ClassifiedRefs {
    std::vector<ProSelection> surf_sels;
    std::vector<ProSelection> crv_sels;
    std::vector<ProSelection> obj_sels;
    std::vector<ProSelection> body_sels;
    std::vector<std::string> labels;

    bool empty() const {
        return surf_sels.empty() && crv_sels.empty() && obj_sels.empty() && body_sels.empty();
    }
    int total() const {
        return static_cast<int>(surf_sels.size() + crv_sels.size() + obj_sels.size() +
                                body_sels.size());
    }
    void free_all() {
        auto clr = [](std::vector<ProSelection> &v) {
            for (auto &s : v)
                if (s)
                    ProSelectionFree(&s);
            v.clear();
        };
        clr(surf_sels);
        clr(crv_sels);
        clr(obj_sels);
        clr(body_sels);
    }
    ~ClassifiedRefs() {
        free_all();
    }
};

// Resolve `refs` JSON list into categorized ProSelections (optionally carrying `cpath_opt` for Local CG).
bool resolve_dsf_refs(DaemonSessionState &session, ProMdl src_mdl, ProAsmcomppath *cpath_opt,
                      const J &refs_json, ClassifiedRefs &out, std::string &out_err) {
    J arr = refs_json.is_array() ? refs_json : J::array({refs_json});
    auto push_mi = [&](ProType t, int id, std::vector<ProSelection> &bucket,
                       const std::string &lbl) -> bool {
        ProModelitem mi = {};
        if (ProModelitemInit(src_mdl, id, t, &mi) != PRO_TK_NO_ERROR)
            return false;
        ProSelection sel = nullptr;
        if (ProSelectionAlloc(cpath_opt, &mi, &sel) != PRO_TK_NO_ERROR || !sel)
            return false;
        bucket.push_back(sel);
        out.labels.push_back(lbl);
        return true;
    };

    for (const auto &item : arr) {
        if (item.is_string()) {
            std::string s = item.get<std::string>();
            int sid = asm_detail::find_datum_plane_sid(src_mdl, s);
            if (sid >= 0) {
                push_mi(PRO_SURFACE, sid, out.obj_sels, "datum_plane:" + s);
                continue;
            }
            int aid = find_geom_by_name(src_mdl, PRO_AXIS, s);
            if (aid >= 0) {
                push_mi(PRO_AXIS, aid, out.obj_sels, "axis:" + s);
                continue;
            }
            int cid = find_geom_by_name(src_mdl, PRO_CSYS, s);
            if (cid >= 0) {
                push_mi(PRO_CSYS, cid, out.obj_sels, "csys:" + s);
                continue;
            }
            int qid = find_geom_by_name(src_mdl, PRO_QUILT, s);
            if (qid >= 0) {
                size_t before = out.surf_sels.size();
                collect_quilt_surfaces(src_mdl, qid, cpath_opt, out.surf_sels);
                if (out.surf_sels.size() > before) {
                    out.labels.push_back("quilt:" + s);
                    continue;
                }
            }
            int cvid = find_geom_by_name(src_mdl, PRO_CURVE, s);
            if (cvid >= 0) {
                push_mi(PRO_CURVE, cvid, out.crv_sels, "curve:" + s);
                continue;
            }
            out_err = "Could not resolve geometry reference '" + s + "' in " + sk_mdl_name(src_mdl);
            return false;
        }
        if (!item.is_object()) {
            out_err = "Each geometry reference must be a string or JSON object.";
            return false;
        }
        // Selector v2 object
        if (item.contains("select")) {
            std::string sk = item.value("select", "face");
            if (sk == "datum") {
                const J &w = item.contains("where") ? item["where"] : J::object();
                std::string ax = w.value("name", w.value("axis", "XY"));
                int sid = asm_detail::find_datum_plane_sid(src_mdl, ax);
                if (sid < 0) {
                    out_err = "Datum plane not found for selector: " + ax;
                    return false;
                }
                push_mi(PRO_SURFACE, sid, out.obj_sels, "datum_plane:" + ax);
                continue;
            }
            try {
                J sel_copy = item;
                if (!sel_copy.contains("cardinality"))
                    sel_copy["cardinality"] = "many";
                J resolved = resolve_selector_v2_public(session, src_mdl, sel_copy, sk);
                if (!resolved.is_array() || resolved.empty()) {
                    out_err = "Selector v2 matched 0 items in " + sk_mdl_name(src_mdl);
                    return false;
                }
                for (const auto &r : resolved) {
                    if (!r.contains("id") || !r["id"].is_number_integer())
                        continue;
                    int gid = r["id"].get<int>();
                    if (sk == "edge")
                        push_mi(PRO_EDGE, gid, out.crv_sels, "edge#" + std::to_string(gid));
                    else
                        push_mi(PRO_SURFACE, gid, out.surf_sels, "surface#" + std::to_string(gid));
                }
                continue;
            } catch (const std::exception &ex) {
                out_err = std::string("Selector v2 error: ") + ex.what();
                return false;
            }
        }

        std::string kind = sk_lower(item.value("kind", item.value("type", "")));
        std::string nm = item.value("name", item.value("axis", ""));
        int id = item.value("id", -1);
        if (kind == "datum_plane" || kind == "datum" || kind == "plane") {
            int sid = (id >= 0) ? id : asm_detail::find_datum_plane_sid(src_mdl, nm);
            if (sid < 0 || !push_mi(PRO_SURFACE, sid, out.obj_sels, "datum_plane:" + nm)) {
                out_err = "Datum plane not found: " + nm;
                return false;
            }
        } else if (kind == "axis" || kind == "datum_axis") {
            int aid = (id >= 0) ? id : find_geom_by_name(src_mdl, PRO_AXIS, nm);
            if (aid < 0 || !push_mi(PRO_AXIS, aid, out.obj_sels, "axis:" + nm)) {
                out_err = "Datum axis not found: " + nm;
                return false;
            }
        } else if (kind == "csys" || kind == "coord_sys" || kind == "datum_csys") {
            int cid = (id >= 0) ? id : find_geom_by_name(src_mdl, PRO_CSYS, nm);
            if (cid < 0 || !push_mi(PRO_CSYS, cid, out.obj_sels, "csys:" + nm)) {
                out_err = "CSYS not found: " + nm;
                return false;
            }
        } else if (kind == "point" || kind == "datum_point") {
            int pid = (id >= 0) ? id : find_geom_by_name(src_mdl, PRO_POINT, nm);
            if (pid < 0 || !push_mi(PRO_POINT, pid, out.obj_sels, "point:" + nm)) {
                out_err = "Datum point not found: " + nm;
                return false;
            }
        } else if (kind == "surface" || kind == "face") {
            if (id < 0 || !push_mi(PRO_SURFACE, id, out.surf_sels, "surface#" + std::to_string(id))) {
                out_err = "Surface reference requires valid integer id.";
                return false;
            }
        } else if (kind == "quilt") {
            int qid = (id >= 0) ? id : find_geom_by_name(src_mdl, PRO_QUILT, nm);
            size_t before = out.surf_sels.size();
            if (qid >= 0)
                collect_quilt_surfaces(src_mdl, qid, cpath_opt, out.surf_sels);
            if (out.surf_sels.size() == before) {
                out_err = "Quilt not found or has 0 surfaces: " + nm;
                return false;
            }
            out.labels.push_back("quilt:" + (nm.empty() ? std::to_string(qid) : nm));
        } else if (kind == "curve" || kind == "edge") {
            ProType pt = (kind == "edge") ? PRO_EDGE : PRO_CURVE;
            int cid = (id >= 0) ? id : find_geom_by_name(src_mdl, pt, nm);
            if (cid < 0 || !push_mi(pt, cid, out.crv_sels, kind + ":" + nm)) {
                out_err = "Curve/edge reference not found: " + nm;
                return false;
            }
        } else if (kind == "body") {
            if (id < 0 || !push_mi(PRO_BODY, id, out.body_sels, "body#" + std::to_string(id))) {
                out_err = "Body reference requires valid integer id.";
                return false;
            }
        } else {
            out_err = "Unsupported geometry reference kind '" + kind +
                      "'. Supported kinds (via 'kind' or 'type'): datum_plane (plane/datum), "
                      "axis (datum_axis), csys (datum_csys/coord_sys), point (datum_point), "
                      "surface (face), quilt, curve, edge, body (or pass a string name or "
                      "Selector v2 object with 'select').";
            return false;
        }
    }
    return !out.empty();
}

// Populate PRO_E_CG_REFS_COLL / PRO_E_CG_OBJS_COLL / PRO_E_CG_BODY_COLL into `pg_or_refs`.
void populate_refs_coll(ProElement pg_or_refs, const ClassifiedRefs &refs,
                        bool objs_under_refs_coll) {
    ProElement rcoll = sk_elem(pg_or_refs, PRO_E_CG_REFS_COLL);
    if (!refs.surf_sels.empty())
        sk_set_srf_coll(rcoll, PRO_E_STD_SURF_COLLECTION_APPL, refs.surf_sels);
    if (!refs.crv_sels.empty())
        sk_set_crv_coll(rcoll, PRO_E_STD_CURVE_COLLECTION_APPL, refs.crv_sels);
    ProElement obj_parent = objs_under_refs_coll ? rcoll : pg_or_refs;
    if (!refs.obj_sels.empty())
        sk_set_refs(obj_parent, PRO_E_CG_OBJS_COLL, refs.obj_sels);
    if (!refs.body_sels.empty())
        sk_set_refs(obj_parent, PRO_E_CG_BODY_COLL, refs.body_sels);
}

// Find a model's ProAsmcomppath inside `asm_mdl` (searches active components recursively, including skeletons).
bool find_model_path_in_asm(ProSolid root_asm, ProMdl cur_asm, ProMdl want_mdl,
                            std::vector<int> &cur_path, std::vector<int> &out_path) {
    struct Ctx {
        ProSolid root_asm;
        ProMdl want_mdl;
        std::vector<int> *cur;
        std::vector<int> *out;
        bool found = false;
    } ctx{root_asm, want_mdl, &cur_path, &out_path, false};

    auto cb = [](ProFeature *f, ProError st, ProAppData d) -> ProError {
        if (st != PRO_TK_NO_ERROR || !f)
            return PRO_TK_NO_ERROR;
        auto *c = static_cast<Ctx *>(d);
        if (c->found)
            return PRO_TK_USER_ABORT;
        ProFeattype ft = PRO_FEAT_FIRST_FEAT;
        ProFeatStatus fs = PRO_FEAT_INVALID;
        if (ProFeatureTypeGet(f, &ft) != PRO_TK_NO_ERROR || ft != PRO_FEAT_COMPONENT)
            return PRO_TK_NO_ERROR;
        if (ProFeatureStatusGet(f, &fs) != PRO_TK_NO_ERROR || fs != PRO_FEAT_ACTIVE)
            return PRO_TK_NO_ERROR;
        ProAsmcomp comp = *f;
        ProMdl child = nullptr;
        if (ProAsmcompMdlGet(&comp, &child) != PRO_TK_NO_ERROR || !child)
            return PRO_TK_NO_ERROR;
        if (c->cur->size() >= PRO_MAX_ASSEM_LEVEL)
            return PRO_TK_NO_ERROR;
        c->cur->push_back(f->id);
        if (child == c->want_mdl) {
            *c->out = *c->cur;
            c->found = true;
            c->cur->pop_back();
            return PRO_TK_USER_ABORT;
        }
        ProMdlType mt = PRO_MDL_PART;
        if (ProMdlTypeGet(child, &mt) == PRO_TK_NO_ERROR && mt == PRO_MDL_ASSEMBLY) {
            if (find_model_path_in_asm(c->root_asm, child, c->want_mdl, *c->cur, *c->out)) {
                c->found = true;
                c->cur->pop_back();
                return PRO_TK_USER_ABORT;
            }
        }
        c->cur->pop_back();
        return PRO_TK_NO_ERROR;
    };
    ProSolidFeatVisit(static_cast<ProSolid>(cur_asm), cb, nullptr, &ctx);
    return ctx.found;
}

// Strict DAG cycle check: starting from `source_mdl`, traverse ProMdlDependenciesDataList upstream.
// Returns true if a dependency path from `source_mdl` reaches `target_upper`, populating `cycle_path`.
bool detect_dependency_cycle(ProMdl source_mdl, const std::string &target_upper,
                             std::vector<std::string> &out_cycle_path, int &out_max_depth) {
    out_cycle_path.clear();
    out_max_depth = 0;
    const std::string src_up = sk_upper(sk_mdl_name(source_mdl));
    if (src_up == target_upper) {
        out_cycle_path = {target_upper, src_up};
        return true;
    }

    struct Node {
        ProMdl mdl;
        std::string name_up;
        int depth;
    };
    std::queue<Node> q;
    std::set<std::string> visited;
    std::unordered_map<std::string, std::string> parent;

    q.push({source_mdl, src_up, 0});
    visited.insert(src_up);

    while (!q.empty()) {
        Node cur = q.front();
        q.pop();
        if (cur.depth > out_max_depth)
            out_max_depth = cur.depth;
        if (!cur.mdl || cur.depth >= 16)
            continue;

        ProMdlDependenciesCleanup(cur.mdl);
        ProMdlnameShortdata *deps = nullptr;
        ProMdlfileType *ftypes = nullptr;
        int cnt = 0;
        if (ProMdlDependenciesDataList(cur.mdl, &deps, &ftypes, &cnt) == PRO_TK_NO_ERROR && deps) {
            for (int i = 0; i < cnt; ++i) {
                std::string dep_up = sk_upper(utf8(deps[i].name));
                if (dep_up.empty() || dep_up == cur.name_up)
                    continue;
                if (dep_up == target_upper) {
                    // Reconstruct cycle: target -> source -> ... -> cur -> target
                    std::vector<std::string> chain;
                    chain.push_back(target_upper);
                    std::string p = cur.name_up;
                    while (!p.empty()) {
                        chain.push_back(p);
                        auto it = parent.find(p);
                        if (it == parent.end())
                            break;
                        p = it->second;
                    }
                    chain.push_back(target_upper);
                    std::reverse(chain.begin(), chain.end());
                    out_cycle_path = std::move(chain);
                    ProArrayFree(reinterpret_cast<ProArray *>(&deps));
                    if (ftypes)
                        ProArrayFree(reinterpret_cast<ProArray *>(&ftypes));
                    return true;
                }
                if (visited.insert(dep_up).second) {
                    parent[dep_up] = cur.name_up;
                    ProMdl dep_mdl = nullptr;
                    ProMdlName dmn = {};
                    wcscpy_s(dmn, PRO_MDLNAME_SIZE, deps[i].name);
                    ProMdlfileType ft = ftypes ? ftypes[i] : PRO_MDLFILE_PART;
                    if (ProMdlnameInit(dmn, ft, &dep_mdl) != PRO_TK_NO_ERROR)
                        ProMdlnameInit(dmn, PRO_MDLFILE_PART, &dep_mdl);
                    q.push({dep_mdl, dep_up, cur.depth + 1});
                }
            }
            ProArrayFree(reinterpret_cast<ProArray *>(&deps));
            if (ftypes)
                ProArrayFree(reinterpret_cast<ProArray *>(&ftypes));
        }
    }
    return false;
}

bool is_model_skeleton_like(ProMdl mdl) {
    if (!mdl)
        return false;
    ProBoolean is_sk = PRO_B_FALSE;
    if (ProMdlIsSkeleton(mdl, &is_sk) == PRO_TK_NO_ERROR && is_sk == PRO_B_TRUE)
        return true;
    std::string nm = sk_upper(sk_mdl_name(mdl));
    return nm.find("SKEL") != std::string::npos || nm.find("MASTER") != std::string::npos;
}

} // namespace

// ============================================================================
// Command 1: v2_skeleton_create
// ============================================================================
J handle_v2_skeleton_create(JobContext &ctx, const J &req) {
    ctx.set_stage("skeleton_create_init");
    const std::string asm_spec = req.value("assembly", req.value("target", ""));
    const std::string work_dir = req.value("work_dir", "");
    const bool overwrite = req.value("overwrite", false);
    const bool do_save = req.value("save", true);
    const bool force_fallback = req.value("force_fallback", false);
    if (asm_spec.empty())
        return ctx.err("VALIDATION_ERROR", "assembly (or target) is required for v2_skeleton_create");

    ctx.set_stage("skeleton_load_asm");
    ProMdl asm_mdl = nullptr;
    std::string lerr_msg;
    ProError lerr = sk_resolve_model(ctx.session, asm_spec, work_dir, asm_mdl, lerr_msg);
    if (lerr != PRO_TK_NO_ERROR || !asm_mdl)
        return ctx.err("VALIDATION_ERROR", lerr_msg, "skeleton_load_asm", static_cast<int>(lerr));

    ProMdlType mt = PRO_MDL_PART;
    ProMdlTypeGet(asm_mdl, &mt);
    if (mt != PRO_MDL_ASSEMBLY)
        return ctx.err("VALIDATION_ERROR", "v2_skeleton_create requires an assembly (.asm) model.");

    const ProAssembly asm_handle = static_cast<ProAssembly>(asm_mdl);
    const std::string asm_name = sk_mdl_name(asm_mdl);

    std::string skel_name = req.value("skeleton_name", "");
    if (skel_name.empty()) {
        std::string base = asm_name.size() > 26 ? asm_name.substr(0, 26) : asm_name;
        skel_name = base + "_SKEL";
    }
    if (skel_name.size() >= PRO_MDLNAME_SIZE)
        return ctx.err("VALIDATION_ERROR",
                       "skeleton_name exceeds Creo 31-char limit: " + skel_name);

    // Anchor output directory to the host assembly's actual directory first so the skeleton .prt
    // always stays co-located with its parent .asm (never orphaned in workspace root).
    fs::path out_dir;
    {
        ProPath orig = {};
        if (ProMdlOriginGet(asm_mdl, orig) == PRO_TK_NO_ERROR && orig[0]) {
            fs::path op(orig);
            if (op.has_parent_path())
                out_dir = op.parent_path();
        }
        if (out_dir.empty()) {
            fs::path sp(wide(asm_spec));
            if (sp.is_absolute() && sp.has_parent_path()) {
                out_dir = sp.parent_path();
            } else if (!work_dir.empty()) {
                fs::path combined = fs::path(wide(work_dir)) / sp;
                out_dir = combined.has_parent_path() ? combined.parent_path()
                                                     : fs::path(wide(work_dir));
            } else if (sp.has_parent_path()) {
                out_dir = sp.parent_path();
            } else {
                out_dir = fs::current_path();
            }
        }
    }
    std::error_code ec;
    fs::create_directories(out_dir, ec);
    out_dir = fs::absolute(out_dir, ec);

    // Check existing skeleton on assembly
    ctx.set_stage("skeleton_cleanup_existing");
    ProMdl existing_skel = nullptr;
    if (ProAsmSkeletonGet(asm_handle, &existing_skel) == PRO_TK_NO_ERROR && existing_skel) {
        if (!overwrite) {
            return ctx.err("VALIDATION_ERROR",
                           "Assembly '" + asm_name + "' already has skeleton '" +
                               sk_mdl_name(existing_skel) + "' (pass overwrite=true to replace).");
        }
        int esw = -1;
        if (ProMdlWindowGet(existing_skel, &esw) == PRO_TK_NO_ERROR && esw >= 0)
            asm_detail::safe_delete_window(esw);
        ProAsmSkeletonDelete(asm_handle);
        ctx.session.forget_loaded(existing_skel);
        if (ProMdlErase(existing_skel) != PRO_TK_NO_ERROR)
            ProMdlEraseNotDisplayed();
    }

    ProMdlName skel_mn = {};
    wcscpy_s(skel_mn, PRO_MDLNAME_SIZE, wide(skel_name).c_str());

    // Clear stale same-name model if overwrite=true
    ProMdl stale = nullptr;
    if (ProMdlnameInit(skel_mn, PRO_MDLFILE_PART, &stale) == PRO_TK_NO_ERROR && stale) {
        if (!overwrite) {
            return ctx.err("VALIDATION_ERROR",
                           "Model '" + skel_name +
                               "' already exists in Creo session (pass overwrite=true).");
        }
        ctx.session.forget_loaded(stale);
        int sw = -1;
        if (ProMdlWindowGet(stale, &sw) == PRO_TK_NO_ERROR && sw >= 0)
            asm_detail::safe_delete_window(sw);
        if (ProMdlErase(stale) != PRO_TK_NO_ERROR)
            ProMdlEraseNotDisplayed();
    }

    // Load metric solid part template
    ctx.set_stage("skeleton_load_tmpl");
    std::string explicit_tmpl = req.value("template_path", "");
    std::wstring tmpl_path = resolve_creo_template_path(
        {L"mmns_part_solid_abs.prt", L"mmns_part_solid_rel.prt"}, explicit_tmpl);
    if (tmpl_path.empty())
        return ctx.err("VALIDATION_ERROR",
                       "Creo mmns_part_solid template not found (set CREO_ROOT or template_path).");

    std::wstring tmpl_stem = fs::path(tmpl_path).stem().wstring();
    ProMdlName tmn = {};
    wcscpy_s(tmn, PRO_MDLNAME_SIZE, tmpl_stem.c_str());
    ProMdl tmpl_mdl = nullptr;
    bool tmpl_preloaded =
        (ProMdlnameInit(tmn, PRO_MDLFILE_PART, &tmpl_mdl) == PRO_TK_NO_ERROR && tmpl_mdl);
    if (!tmpl_preloaded) {
        ProPath tp = {};
        wcscpy_s(tp, PRO_PATH_SIZE, tmpl_path.c_str());
        ProError terr = ProMdlFiletypeLoad(tp, PRO_MDLFILE_UNUSED, PRO_B_FALSE, &tmpl_mdl);
        if (terr != PRO_TK_NO_ERROR || !tmpl_mdl)
            return ctx.err("REGEN_FAILED", "Failed to load skeleton template part",
                           "skeleton_load_tmpl", static_cast<int>(terr));
    }

    ctx.set_stage("skeleton_create");
    ProMdl skel_mdl = nullptr;
    std::string track = "aax_skeleton";
    ProError sk_err = PRO_TK_NO_LICENSE;
    {
        ScopedWorkDir wd_create(out_dir.wstring());
        if (!force_fallback) {
            sk_err = ProAsmSkeletonMdlnameCreate(asm_handle, skel_mn, tmpl_mdl, &skel_mdl);
        }

        if (sk_err != PRO_TK_NO_ERROR || !skel_mdl) {
            // Graceful fallback: fixed-placement master skeleton part (zero AAX license required!)
            track = "fixed_part_fallback";
            ProError cerr = ProMdlnameCopy(tmpl_mdl, skel_mn, &skel_mdl);
            if (cerr != PRO_TK_NO_ERROR || !skel_mdl) {
                if (!tmpl_preloaded && tmpl_mdl)
                    ProMdlErase(tmpl_mdl);
                return ctx.err("REGEN_FAILED",
                               "Both ProAsmSkeletonMdlnameCreate (code=" +
                                   std::to_string(static_cast<int>(sk_err)) +
                                   ") and fixed-part fallback failed (code=" +
                                   std::to_string(static_cast<int>(cerr)) + ").",
                               "skeleton_create", static_cast<int>(cerr));
            }

            ProMatrix ident = {};
            asm_detail::set_identity_matrix(ident);
            ProAsmcomp comp = {};
            ProError aerr =
                ProAsmcompAssemble(asm_handle, static_cast<ProSolid>(skel_mdl), ident, &comp);
            if (aerr != PRO_TK_NO_ERROR) {
                ProMdlErase(skel_mdl);
                if (!tmpl_preloaded && tmpl_mdl)
                    ProMdlErase(tmpl_mdl);
                return ctx.err("REGEN_FAILED",
                               "Failed to assemble fallback skeleton part (ProError=" +
                                   std::to_string(static_cast<int>(aerr)) + ").",
                               "skeleton_assemble_fallback", static_cast<int>(aerr));
            }
            ProName cpn = {};
            wcscpy_s(cpn, PRO_NAME_SIZE, wide(skel_name).c_str());
            ProModelitemNameSet(&comp, cpn);

            ProAsmcompconstraint *clist = nullptr;
            ProArrayAlloc(0, sizeof(ProAsmcompconstraint), 1, reinterpret_cast<ProArray *>(&clist));
            ProAsmcompconstraint hc = nullptr;
            ProAsmcompconstraintAlloc(&hc);
            ProAsmcompconstraintTypeSet(hc, PRO_ASM_DEF_PLACEMENT);
            ProArrayObjectAdd(reinterpret_cast<ProArray *>(&clist), PRO_VALUE_UNUSED, 1, &hc);
            ProAsmcompConstraintsSet(nullptr, &comp, clist);
            ProAsmcompconstraintArrayFree(clist);
            ProAsmcompRegenerate(&comp, PRO_B_FALSE);
        }
    }

    if (!tmpl_preloaded && tmpl_mdl)
        ProMdlErase(tmpl_mdl);

    // Lock skeleton accuracy to 0.001mm absolute
    ctx.set_stage("skeleton_accuracy");
    apply_absolute_accuracy_mm(ctx.session, skel_mdl, req.value("accuracy_mm", 0.001));
    const double mm_scale = sk_mm_scale(ctx.session, skel_mdl);

    // Optional pre-built datums (planes & axes)
    J datums_created = J::array();
    if (req.contains("datums") && req["datums"].is_array()) {
        ctx.set_stage("skeleton_datums");
        for (const auto &d : req["datums"]) {
            if (!d.is_object())
                continue;
            std::string dtype = sk_lower(d.value("type", d.value("kind", "plane")));
            std::string dname = d.value("name", "");
            int fid = -1;
            std::string derr;
            if (dtype == "plane" || dtype == "datum_plane") {
                std::string base = d.value("base", "XY");
                double off_mm = d.value("offset_mm", 0.0);
                if (!create_offset_datum_plane(skel_mdl, base, off_mm / mm_scale, dname, fid,
                                               derr)) {
                    return ctx.err("REGEN_FAILED", derr, "skeleton_datum_plane");
                }
                datums_created.push_back(
                    {{"type", "plane"}, {"name", dname}, {"feature_id", fid}, {"offset_mm", off_mm}});
            } else if (dtype == "axis" || dtype == "datum_axis") {
                std::string p1 = d.value("plane1", "XY");
                std::string p2 = d.value("plane2", "XZ");
                if (!create_two_plane_datum_axis(skel_mdl, p1, p2, dname, fid, derr)) {
                    return ctx.err("REGEN_FAILED", derr, "skeleton_datum_axis");
                }
                datums_created.push_back({{"type", "axis"}, {"name", dname}, {"feature_id", fid}});
            }
        }
    }

    // Optional parameters on skeleton
    J params_set = J::array();
    if (req.contains("parameters") && req["parameters"].is_object()) {
        ctx.set_stage("skeleton_parameters");
        for (auto it = req["parameters"].begin(); it != req["parameters"].end(); ++it) {
            std::string perr;
            if (!set_model_parameter(skel_mdl, it.key(), it.value(), perr))
                return ctx.err("VALIDATION_ERROR", perr, "skeleton_parameters");
            params_set.push_back({{"name", sk_upper(it.key())}, {"value", it.value()}});
        }
    }

    // Regenerate strictly in non-interactive NO_RESOLVE_MODE; use UPDATE_ASSEMBLY_ONLY on the
    // parent assembly so existing sub-assemblies never trigger cascading full-tree rebuilds or modal UI.
    ctx.set_stage("skeleton_regen_skel");
    ProSolidRegenerate(static_cast<ProSolid>(skel_mdl), PRO_REGEN_NO_RESOLVE_MODE);
    ctx.set_stage("skeleton_regen_asm");
    ProError rerr = ProSolidRegenerate(static_cast<ProSolid>(asm_mdl),
                                       PRO_REGEN_UPDATE_ASSEMBLY_ONLY | PRO_REGEN_NO_RESOLVE_MODE);
    if (rerr == PRO_TK_BAD_CONTEXT)
        ProSolidRegenerate(static_cast<ProSolid>(asm_mdl), PRO_REGEN_NO_RESOLVE_MODE);

    std::wstring saved_skel_disk;
    if (do_save) {
        ctx.set_stage("skeleton_save");
        ScopedWorkDir wd(out_dir.wstring());
        ProPath dest = {};
        wcscpy_s(dest, PRO_PATH_SIZE, out_dir.wstring().c_str());
        ProError s1 = ProMdlnameBackup(skel_mdl, dest);
        ProError s2 = ProMdlnameBackup(asm_mdl, dest);
        if (s1 != PRO_TK_NO_ERROR || s2 != PRO_TK_NO_ERROR) {
            return ctx.err("REGEN_FAILED",
                           "Failed saving skeleton/assembly (s1=" +
                               std::to_string(static_cast<int>(s1)) +
                               ", s2=" + std::to_string(static_cast<int>(s2)) + ").",
                           "skeleton_save");
        }
        saved_skel_disk = DaemonSessionState::resolve_disk_file(
            (out_dir / (wide(skel_name) + L".prt")).wstring());
    }

    if (!ctx.session.is_daemon_loaded(skel_mdl)) {
        ctx.session.loaded_lru.push_back(DaemonLoadedEntry{
            skel_mdl, DaemonSessionState::to_upper(wide(skel_name)), PRO_MDL_PART,
            saved_skel_disk, ++ctx.session.access_seq});
        ctx.session.enforce_lru_cap(skel_mdl);
    }

    ctx.set_stage("skeleton_summary");
    ProBoolean is_real_skel = PRO_B_FALSE;
    ProMdlIsSkeleton(skel_mdl, &is_real_skel);
    FastSummaryResult sk_sum = compute_fast_summary(skel_mdl, &ctx.session, false, false);
    FastSummaryResult asm_sum = compute_fast_summary(asm_mdl, &ctx.session, false, false);

    return ctx.ok({
        {"assembly", asm_name},
        {"skeleton_model", sk_mdl_name(skel_mdl)},
        {"skeleton_path", saved_skel_disk.empty() ? sk_sum.origin_path : utf8(saved_skel_disk)},
        {"track", track},
        {"aax_status_code", static_cast<int>(sk_err)},
        {"is_creo_skeleton", is_real_skel == PRO_B_TRUE},
        {"datums_created", std::move(datums_created)},
        {"parameters_set", std::move(params_set)},
        {"state_hash", sk_sum.state_hash},
        {"assembly_state_hash", asm_sum.state_hash},
    });
}

// ============================================================================
// Command 2: v2_publish_geom (PRO_FEAT_GEOM_COPY with PRO_CG_PUB_GEOM)
// ============================================================================
J handle_v2_publish_geom(JobContext &ctx, const J &req) {
    ctx.set_stage("publish_geom_init");
    const std::string target = req.value("target", req.value("source", ""));
    const std::string work_dir = req.value("work_dir", "");
    const std::string feat_name = req.value("name", req.value("feature_name", "PUB_GEOM_1"));
    const bool do_save = req.value("save", true);

    if (target.empty())
        return ctx.err("VALIDATION_ERROR", "target (or source) is required for v2_publish_geom");
    if (!req.contains("refs") || (req["refs"].is_array() && req["refs"].empty()))
        return ctx.err("VALIDATION_ERROR", "refs is required for v2_publish_geom");

    ProMdl mdl = nullptr;
    std::string lmsg;
    ProError lerr = sk_resolve_model(ctx.session, target, work_dir, mdl, lmsg);
    if (lerr != PRO_TK_NO_ERROR || !mdl)
        return ctx.err("VALIDATION_ERROR", lmsg, "publish_geom_load", static_cast<int>(lerr));

    ClassifiedRefs refs;
    std::string rerr;
    if (!resolve_dsf_refs(ctx.session, mdl, nullptr, req["refs"], refs, rerr))
        return ctx.err("VALIDATION_ERROR", rerr, "publish_geom_refs");

    auto attempt_create = [&](bool objs_under_refs_coll, ProFeature &out_feat) -> ProError {
        ProElement root = nullptr;
        ProElementAlloc(PRO_E_FEATURE_TREE, &root);
        sk_int(root, PRO_E_FEATURE_TYPE, PRO_FEAT_GEOM_COPY);
        if (!feat_name.empty())
            sk_wstr(root, PRO_E_STD_FEATURE_NAME, wide(feat_name));
        sk_int(root, PRO_E_CG_FEAT_SUB_TYPE, PRO_CG_PUB_GEOM);

        ProElement pg_or_refs = sk_elem(root, PRO_E_CG_PG_OR_REFS);
        populate_refs_coll(pg_or_refs, refs, objs_under_refs_coll);

        ProModelitem mdl_mi = {};
        ProMdlToModelitem(mdl, &mdl_mi);
        ProSelection mdl_sel = nullptr;
        ProSelectionAlloc(nullptr, &mdl_mi, &mdl_sel);

        ProFeatureCreateOptions *opts = nullptr;
        ProArrayAlloc(1, sizeof(ProFeatureCreateOptions), 1, reinterpret_cast<ProArray *>(&opts));
        opts[0] = PRO_FEAT_CR_NO_OPTS;
        ProErrorlist elist = {};
        ProError err =
            ProFeatureWithoptionsCreate(mdl_sel, root, opts, PRO_REGEN_NO_FLAGS, &out_feat, &elist);
        ProArrayFree(reinterpret_cast<ProArray *>(&opts));
        ProSelectionFree(&mdl_sel);
        ProElementFree(&root);
        return err;
    };

    ctx.set_stage("publish_geom_create");
    ProFeature feat = {};
    ProError cerr = attempt_create(false, feat);
    if (cerr != PRO_TK_NO_ERROR)
        cerr = attempt_create(true, feat);

    if (cerr != PRO_TK_NO_ERROR) {
        return ctx.err("REGEN_FAILED",
                       "Failed creating Publish Geometry feature '" + feat_name +
                           "' (ProError=" + std::to_string(static_cast<int>(cerr)) + ").",
                       "publish_geom_create", static_cast<int>(cerr));
    }

    ProSolidRegenerate(static_cast<ProSolid>(mdl), PRO_REGEN_NO_RESOLVE_MODE);

    if (do_save) {
        ctx.set_stage("publish_geom_save");
        fs::path out_dir;
        if (!work_dir.empty()) {
            out_dir = fs::path(wide(work_dir));
        } else {
            ProPath orig = {};
            if (ProMdlOriginGet(mdl, orig) == PRO_TK_NO_ERROR && orig[0])
                out_dir = fs::path(orig).parent_path();
        }
        if (!out_dir.empty()) {
            ScopedWorkDir wd(out_dir.wstring());
            ProPath dest = {};
            wcscpy_s(dest, PRO_PATH_SIZE, out_dir.wstring().c_str());
            ProMdlnameBackup(mdl, dest);
        }
    }

    FastSummaryResult fsum = compute_fast_summary(mdl, &ctx.session, false, false);
    J lbls = J::array();
    for (const auto &l : refs.labels)
        lbls.push_back(l);

    return ctx.ok({
        {"target", sk_mdl_name(mdl)},
        {"feature_id", feat.id},
        {"feature_name", feat_name},
        {"refs_published", std::move(lbls)},
        {"refs_count", refs.total()},
        {"state_hash", fsum.state_hash},
    });
}

// ============================================================================
// Command 3: v2_copy_geom (Unidirectional Copy Geometry + Strict DAG Check)
// ============================================================================
J handle_v2_copy_geom(JobContext &ctx, const J &req) {
    ctx.set_stage("copy_geom_init");
    const std::string target_spec = req.value("target", "");
    const std::string source_spec = req.value("source", "");
    const std::string asm_spec = req.value("assembly", "");
    const std::string pub_geom_name = req.value("publish_geom", "");
    const std::string feat_name = req.value("name", req.value("feature_name", "COPY_GEOM_1"));
    const std::string dep_str = sk_lower(req.value("dependency", "automatic"));
    const std::string work_dir = req.value("work_dir", "");
    const bool enforce_dag = req.value("enforce_skeleton_dag", true);
    const bool reject_sibling = req.value("reject_sibling_refs", false);
    const bool do_save = req.value("save", true);

    if (target_spec.empty() || source_spec.empty())
        return ctx.err("VALIDATION_ERROR", "Both target and source are required for v2_copy_geom");
    const bool has_direct_refs =
        req.contains("refs") && (!req["refs"].is_array() || !req["refs"].empty());
    if (pub_geom_name.empty() && !has_direct_refs)
        return ctx.err("VALIDATION_ERROR",
                       "v2_copy_geom requires either 'publish_geom' or non-empty 'refs'.");

    ProMdl target_mdl = nullptr, source_mdl = nullptr, asm_mdl = nullptr;
    std::string lmsg;
    ProError lerr = sk_resolve_model(ctx.session, target_spec, work_dir, target_mdl, lmsg);
    if (lerr != PRO_TK_NO_ERROR || !target_mdl)
        return ctx.err("VALIDATION_ERROR", "Target load failed: " + lmsg, "copy_geom_load_target",
                       static_cast<int>(lerr));
    lerr = sk_resolve_model(ctx.session, source_spec, work_dir, source_mdl, lmsg);
    if (lerr != PRO_TK_NO_ERROR || !source_mdl)
        return ctx.err("VALIDATION_ERROR", "Source load failed: " + lmsg, "copy_geom_load_source",
                       static_cast<int>(lerr));
    if (!asm_spec.empty()) {
        lerr = sk_resolve_model(ctx.session, asm_spec, work_dir, asm_mdl, lmsg);
        if (lerr != PRO_TK_NO_ERROR || !asm_mdl)
            return ctx.err("VALIDATION_ERROR", "Assembly load failed: " + lmsg,
                           "copy_geom_load_asm", static_cast<int>(lerr));
    }

    const std::string target_name = sk_mdl_name(target_mdl);
    const std::string source_name = sk_mdl_name(source_mdl);
    const std::string target_up = sk_upper(target_name);
    const std::string source_up = sk_upper(source_name);

    // 1. Pre-flight strict DAG cycle & sibling-reference check!
    ctx.set_stage("copy_geom_dag_check");
    const bool src_is_skel = is_model_skeleton_like(source_mdl);
    if (target_up == source_up || target_mdl == source_mdl) {
        return ctx.err("VALIDATION_ERROR",
                       "DAG cycle rejected: target and source refer to the same model '" +
                           target_name + "'.",
                       "copy_geom_dag_check");
    }

    std::vector<std::string> cycle_path;
    int dep_depth = 0;
    if (enforce_dag && detect_dependency_cycle(source_mdl, target_up, cycle_path, dep_depth)) {
        std::string chain_str;
        for (size_t i = 0; i < cycle_path.size(); ++i) {
            if (i > 0)
                chain_str += " -> ";
            chain_str += cycle_path[i];
        }
        return ctx.err("VALIDATION_ERROR",
                       "DAG circular reference rejected! Source '" + source_name +
                           "' already depends on target '" + target_name + "' (" + chain_str + ").",
                       "copy_geom_dag_check", nullptr, -1, "", J(cycle_path),
                       "Publish shared geometry on a top-level Skeleton and copy strictly top-down (L0 -> L1 -> L2).");
    }

    // Check if both are placed in `asm_mdl`
    std::vector<int> src_path_vec, tgt_path_vec;
    bool both_in_asm = false;
    if (asm_mdl) {
        ProMdlType amt = PRO_MDL_PART;
        if (ProMdlTypeGet(asm_mdl, &amt) == PRO_TK_NO_ERROR && amt == PRO_MDL_ASSEMBLY) {
            std::vector<int> cur1, cur2;
            bool fs = find_model_path_in_asm(static_cast<ProSolid>(asm_mdl), asm_mdl, source_mdl,
                                             cur1, src_path_vec);
            bool ft = find_model_path_in_asm(static_cast<ProSolid>(asm_mdl), asm_mdl, target_mdl,
                                             cur2, tgt_path_vec);
            both_in_asm = (fs && ft && !src_path_vec.empty() && !tgt_path_vec.empty());
        }
    }
    if (reject_sibling && both_in_asm && !src_is_skel) {
        return ctx.err("VALIDATION_ERROR",
                       "Sibling-to-sibling Copy Geometry rejected (reject_sibling_refs=true): '" +
                           source_name + "' is not a skeleton model.",
                       "copy_geom_dag_check");
    }

    // 2. Resolve Publish Geometry feature id if requested
    int pub_feat_id = -1;
    std::string resolved_pub_name = pub_geom_name;
    if (!pub_geom_name.empty()) {
        PubGeomFinder pf{sk_upper(pub_geom_name), -1, ""};
        ProSolidFeatVisit(static_cast<ProSolid>(source_mdl), find_pubgeom_cb, nullptr, &pf);
        if (pf.feat_id < 0) {
            return ctx.err("VALIDATION_ERROR",
                           "Publish Geometry feature '" + pub_geom_name + "' not found in source '" +
                               source_name + "'.",
                           "copy_geom_find_pub");
        }
        pub_feat_id = pf.feat_id;
        if (!pf.found_name.empty())
            resolved_pub_name = pf.found_name;
    }

    ProDSFDependency dep_enum = PRO_DSF_UPDATE_AUTOMATICALLY;
    if (dep_str == "manual")
        dep_enum = PRO_DSF_UPDATE_MANUALLY;
    else if (dep_str == "independent" || dep_str == "none")
        dep_enum = PRO_DSF_NO_DEPENDENCY;

    // Builder supporting both Local (in-assembly) and External Copy Geometry modes
    auto attempt_copy_geom = [&](bool use_local, bool objs_under_refs_coll,
                                 ProFeature &out_feat, std::string &err_detail) -> ProError {
        ProAsmcomppath src_cpath = {}, tgt_cpath = {};
        ProAsmcomppath *src_cp_ptr = nullptr;
        ProAsmcomppath *tgt_cp_ptr = nullptr;
        if (use_local) {
            ProIdTable sit = {}, tit = {};
            for (size_t i = 0; i < src_path_vec.size() && i < PRO_MAX_ASSEM_LEVEL; ++i)
                sit[i] = src_path_vec[i];
            for (size_t i = 0; i < tgt_path_vec.size() && i < PRO_MAX_ASSEM_LEVEL; ++i)
                tit[i] = tgt_path_vec[i];
            if (ProAsmcomppathInit(static_cast<ProSolid>(asm_mdl), sit,
                                   static_cast<int>(src_path_vec.size()), &src_cpath) !=
                    PRO_TK_NO_ERROR ||
                ProAsmcomppathInit(static_cast<ProSolid>(asm_mdl), tit,
                                   static_cast<int>(tgt_path_vec.size()), &tgt_cpath) !=
                    PRO_TK_NO_ERROR) {
                err_detail = "ProAsmcomppathInit failed for local copy_geom.";
                return PRO_TK_BAD_INPUTS;
            }
            src_cp_ptr = &src_cpath;
            tgt_cp_ptr = &tgt_cpath;
        }

        ClassifiedRefs direct_refs;
        if (pub_feat_id < 0) {
            if (!resolve_dsf_refs(ctx.session, source_mdl, src_cp_ptr, req["refs"], direct_refs,
                                  err_detail))
                return PRO_TK_E_NOT_FOUND;
        }

        ProElement root = nullptr;
        ProElementAlloc(PRO_E_FEATURE_TREE, &root);
        sk_int(root, PRO_E_FEATURE_TYPE, PRO_FEAT_GEOM_COPY);
        if (!feat_name.empty())
            sk_wstr(root, PRO_E_STD_FEATURE_NAME, wide(feat_name));
        sk_int(root, PRO_E_CG_FEAT_SUB_TYPE, PRO_CG_COPY_GEOM);
        sk_int(root, PRO_E_CG_REFS_TYPE, pub_feat_id >= 0 ? PRO_CG_PG_REFS : PRO_CG_COLL_REFS);

        // Location compound
        ProElement loc = sk_elem(root, PRO_E_CG_LOCATION);
        sk_int(loc, PRO_E_DSF_EXT_LOCAL_TYPE,
               use_local ? PRO_DSF_PLACE_LOCAL : PRO_DSF_PLACE_EXTERNAL);
        {
            ProModelitem smi = {};
            ProMdlToModelitem(source_mdl, &smi);
            ProSelection ref_mdl_sel = nullptr;
            if (ProSelectionAlloc(src_cp_ptr, &smi, &ref_mdl_sel) == PRO_TK_NO_ERROR &&
                ref_mdl_sel) {
                sk_set_ref(loc, PRO_E_DSF_SEL_REF_MDL, ref_mdl_sel);
                ProSelectionFree(&ref_mdl_sel);
            }
        }
        if (!use_local) {
            ProElement plc = sk_elem(loc, PRO_E_CG_PLACEMENT);
            sk_int(plc, PRO_E_CG_PLACE_TYPE, PRO_CG_PLC_DEFAULT);
        }

        // References compound
        ProElement pg_or_refs = sk_elem(root, PRO_E_CG_PG_OR_REFS);
        if (pub_feat_id >= 0) {
            ProModelitem pmi = {};
            ProModelitemInit(source_mdl, pub_feat_id, PRO_FEATURE, &pmi);
            ProSelection psel = nullptr;
            if (ProSelectionAlloc(src_cp_ptr, &pmi, &psel) == PRO_TK_NO_ERROR && psel) {
                sk_set_ref(pg_or_refs, PRO_E_CG_PUBD_GEOM, psel);
                ProSelectionFree(&psel);
            }
        } else {
            populate_refs_coll(pg_or_refs, direct_refs, objs_under_refs_coll);
        }

        sk_int(root, PRO_E_DSF_DEPENDENCY, dep_enum);

        ProModelitem tgt_mi = {};
        ProMdlToModelitem(target_mdl, &tgt_mi);
        ProSelection tgt_sel = nullptr;
        ProSelectionAlloc(tgt_cp_ptr, &tgt_mi, &tgt_sel);

        ProFeatureCreateOptions *opts = nullptr;
        ProArrayAlloc(1, sizeof(ProFeatureCreateOptions), 1, reinterpret_cast<ProArray *>(&opts));
        opts[0] = PRO_FEAT_CR_NO_OPTS;
        ProErrorlist elist = {};
        ProError err =
            ProFeatureWithoptionsCreate(tgt_sel, root, opts, PRO_REGEN_NO_FLAGS, &out_feat, &elist);
        ProArrayFree(reinterpret_cast<ProArray *>(&opts));
        if (tgt_sel)
            ProSelectionFree(&tgt_sel);
        ProElementFree(&root);
        return err;
    };

    ctx.set_stage("copy_geom_create");
    ProFeature feat = {};
    std::string err_det;
    std::string used_mode = both_in_asm ? "local" : "external";
    ProError cerr = PRO_TK_GENERAL_ERROR;

    if (both_in_asm) {
        cerr = attempt_copy_geom(true, false, feat, err_det);
        if (cerr != PRO_TK_NO_ERROR && pub_feat_id < 0)
            cerr = attempt_copy_geom(true, true, feat, err_det);
    }
    if (cerr != PRO_TK_NO_ERROR) {
        // Fallback to External Copy Geometry (works cleanly even across decoupled sub-models or without AAX!)
        used_mode = "external";
        cerr = attempt_copy_geom(false, false, feat, err_det);
        if (cerr != PRO_TK_NO_ERROR && pub_feat_id < 0)
            cerr = attempt_copy_geom(false, true, feat, err_det);
    }

    if (cerr != PRO_TK_NO_ERROR) {
        return ctx.err(
            (cerr == PRO_TK_NO_LICENSE || cerr == PRO_TK_APP_NO_LICENSE) ? "CAPABILITY_UNAVAILABLE"
                                                                         : "REGEN_FAILED",
            "Failed creating Copy Geometry '" + feat_name + "' from '" + source_name + "' into '" +
                target_name + "' (ProError=" + std::to_string(static_cast<int>(cerr)) +
                (err_det.empty() ? "" : (": " + err_det)) + ").",
            "copy_geom_create", static_cast<int>(cerr));
    }

    ProSolidRegenerate(static_cast<ProSolid>(target_mdl), PRO_REGEN_NO_RESOLVE_MODE);
    if (asm_mdl) {
        ProError ar = ProSolidRegenerate(
            static_cast<ProSolid>(asm_mdl),
            PRO_REGEN_UPDATE_ASSEMBLY_ONLY | PRO_REGEN_NO_RESOLVE_MODE);
        if (ar == PRO_TK_BAD_CONTEXT)
            ProSolidRegenerate(static_cast<ProSolid>(asm_mdl), PRO_REGEN_NO_RESOLVE_MODE);
    }

    if (do_save) {
        ctx.set_stage("copy_geom_save");
        fs::path out_dir;
        if (!work_dir.empty()) {
            out_dir = fs::path(wide(work_dir));
        } else {
            ProPath orig = {};
            if (ProMdlOriginGet(target_mdl, orig) == PRO_TK_NO_ERROR && orig[0])
                out_dir = fs::path(orig).parent_path();
        }
        if (!out_dir.empty()) {
            ScopedWorkDir wd(out_dir.wstring());
            ProPath dest = {};
            wcscpy_s(dest, PRO_PATH_SIZE, out_dir.wstring().c_str());
            ProMdlnameBackup(target_mdl, dest);
        }
    }

    FastSummaryResult fsum = compute_fast_summary(target_mdl, &ctx.session, false, true);
    return ctx.ok({
        {"target", target_name},
        {"source", source_name},
        {"mode", used_mode},
        {"refs_mode", pub_feat_id >= 0 ? "publish_geom" : "direct_refs"},
        {"publish_geom", pub_feat_id >= 0 ? J(resolved_pub_name) : J(nullptr)},
        {"feature_id", feat.id},
        {"feature_name", feat_name},
        {"dag_audit",
         {{"checked", enforce_dag},
          {"cycle_detected", false},
          {"source_is_skeleton", src_is_skel},
          {"dependency_depth", dep_depth}}},
        {"state_hash", fsum.state_hash},
    });
}

} // namespace creov2
