#include "pch.h"
#include "worker_core.h"
#include <cstdio>
#include <cstdarg>
#include <cmath>
#include <cstring>
#include <vector>
#include <stdexcept>
#include <share.h>
#include <windows.h>
#include <ProToolkit.h>
#include <ProCore.h>
#include <ProView.h>
#include <ProSecdim.h>
#include <fstream>
#include <sstream>
#include <string>
#include <algorithm>
#include <ProMdl.h>
#include <ProMdlUnits.h>
#include <ProModelitem.h>
#include <ProSolid.h>
#include <ProSolidBody.h>
#include <ProFeature.h>
#include <ProFeatType.h>
#include <ProSelection.h>
#include <ProElement.h>
#include <ProElemId.h>
#include <ProElempath.h>
#include <ProValue.h>
#include <ProReference.h>
#include <ProArray.h>
#include "third_party/json.hpp"
#include <ProExtrude.h>
#include <ProStdSection.h>
#include <ProSection.h>
#include <ProSecdim.h>
#include <ProSecerror.h>
#include <Pro2dEntdef.h>
#include <ProSurface.h>
#include <ProGeomitem.h>
#include <ProGeomitemdata.h>
#include <ProSurfacedata.h>
#include <ProRound.h>
#include <ProHole.h>
#include <ProBodyOpts.h>
#include <ProUtil.h>
#include <ProWindows.h>
#include <map>
// Both the plate and generic hole implementations need the SDK probes.
#include "constants.inc"

FILE *board_log = nullptr;
ProMdl board = nullptr;
int win = -1;

std::wstring folder, model_name, template_file;
void log(const char *fmt, ...) {
    if (!board_log)
        return;
    va_list a;
    va_start(a, fmt);
    vfprintf(board_log, fmt, a);
    va_end(a);
    fflush(board_log);
}
std::string last_toolkit_error;
std::string last_feature_errors;
// BUG-097 L2: the ProErrorlist traversal below has always existed; what was
// missing was a bounded, structured copy of it for the failure receipt. The
// last CompleteFeature/create error list is kept here element by element (the
// sample is capped, the total is not) so generic.cpp can publish
// element/type/error triples instead of leaving them in native.log only.
std::vector<FeatureErrorEntry> feature_error_entries;
int feature_error_total = 0;
// BUG-097 L2: bounded capture of the raw section solver messages (solve,
// autodimension, regenerate phases). sketch_solver.cpp's section_errors()
// appends here; a CompleteFeature failure receipt carries them as the
// original section errors instead of forcing a log dig.
std::vector<std::string> section_error_messages;
int section_error_total = 0;
bool section_error_captured = false;
static const int SECTION_ERROR_SAMPLE_LIMIT = 20;
void reset_section_error_capture() {
    section_error_messages.clear();
    section_error_total = 0;
    section_error_captured = false;
}
void capture_section_error(const char *phase, const char *message) {
    section_error_captured = true;
    section_error_total++;
    if ((int)section_error_messages.size() < SECTION_ERROR_SAMPLE_LIMIT) {
        std::string entry = phase;
        entry += ": ";
        entry += message;
        section_error_messages.push_back(std::move(entry));
    }
}
void check(ProError e, const char *op) {
    log("%s=%d\n", op, e);
    if (e != PRO_TK_NO_ERROR) {
        last_toolkit_error = op;
        throw e;
    }
}
ProElement node(ProElement parent, int id) {
    ProElement e = nullptr;
    CK(ProElementAlloc((ProElemId)id, &e));
    if (parent)
        CK(ProElemtreeElementAdd(parent, nullptr, e));
    return e;
}
void integer(ProElement p, int id, int v) {
    CK(ProElementIntegerSet(node(p, id), v));
}
void real(ProElement p, int id, double v) {
    ProElement e = node(p, id);
    CK(ProElementDecimalsSet(e, 6));
    CK(ProElementDoubleSet(e, v));
}
void text(ProElement p, int id, const wchar_t *v) {
    CK(ProElementWstringSet(node(p, id), const_cast<wchar_t *>(v)));
}
ProSelection selection(int id, ProType t) {
    ProModelitem mi;
    ProError code = ProModelitemInit(board, id, t, &mi);
    if (code != PRO_TK_NO_ERROR) {
        const char *kind_name = (t == PRO_EDGE)      ? "edge"
                                : (t == PRO_SURFACE) ? "surface"
                                : (t == PRO_AXIS)    ? "axis"
                                : (t == PRO_FEATURE) ? "feature"
                                                     : "item";
        std::string msg = "ProModelitemInit failed with code " + std::to_string((int)code) +
                          " for " + kind_name + " id=" + std::to_string(id);
        if (code == PRO_TK_E_NOT_FOUND || code == PRO_TK_BAD_INPUTS ||
            code == PRO_TK_INVALID_ITEM || (int)code == -23) {
            msg += "; this id does not exist in the current model revision (prior edits or a "
                   "failed job rollback can renumber native ids) — re-inspect with "
                   "creo_inspect_model or use edge_filter / geometry_selector / semantic_ref "
                   "(or dry_run=true to preview before committing)";
        }
        throw std::runtime_error(msg);
    }
    ProSelection s = nullptr;
    CK(ProSelectionAlloc(nullptr, &mi, &s));
    return s;
}
void ref(ProElement p, int id, ProSelection s) {
    ProReference r = nullptr;
    CK(ProSelectionToReference(s, &r));
    CK(ProElementReferenceSet(node(p, id), r));
}
ProElement get(ProElement root, std::initializer_list<int> ids) {
    std::vector<ProElempathItem> items;
    for (int id : ids) {
        ProElempathItem p = {};
        p.type = PRO_ELEM_PATH_ITEM_TYPE_ID;
        p.path_item.elem_id = (ProElemId)id;
        items.push_back(p);
    }
    ProElempath path = nullptr;
    CK(ProElempathAlloc(&path));
    CK(ProElempathDataSet(path, items.data(), (int)items.size()));
    ProElement result = nullptr;
    CK(ProElemtreeElementGet(root, path, &result));
    CK(ProElempathFree(&path));
    return result;
}
void errors(const ProErrorlist &es) {
    last_feature_errors.clear();
    feature_error_entries.clear();
    feature_error_total = es.error_number;
    for (int i = 0; i < es.error_number; i++) {
        log("feature_error element=%d type=%d error=%d\n", es.error_list[i].err_item_id,
            es.error_list[i].err_item_type, es.error_list[i].error);
        if (i)
            last_feature_errors += "; ";
        last_feature_errors += "element=" + std::to_string(es.error_list[i].err_item_id) +
                               " type=" + std::to_string(es.error_list[i].err_item_type) +
                               " error=" + std::to_string(es.error_list[i].error);
        // Bounded structured sample: the full list stays in the log line above
        // and in last_feature_errors; the receipt carries at most the cap and
        // flags truncation through feature_error_total.
        if ((int)feature_error_entries.size() < FEATURE_ERROR_SAMPLE_LIMIT)
            feature_error_entries.push_back({es.error_list[i].err_item_id,
                                             es.error_list[i].err_item_type,
                                             es.error_list[i].error});
    }
}
ProFeature create(ProElement root, ProFeatureCreateOptions opt) {
    ProModelitem mi;
    CK(ProMdlToModelitem(board, &mi));
    ProSelection s = nullptr;
    CK(ProSelectionAlloc(nullptr, &mi, &s));
    ProFeatureCreateOptions *opts = nullptr;
    CK(ProArrayAlloc(1, sizeof(ProFeatureCreateOptions), 1, (ProArray *)&opts));
    opts[0] = opt;
    ProFeature feat = {};
    ProErrorlist es = {};
    ProError err = ProFeatureWithoptionsCreate(s, root, opts, PRO_REGEN_NO_FLAGS, &feat, &es);
    errors(es);
    ProArrayFree((ProArray *)&opts);
    ProSelectionFree(&s);
    check(err, "ProFeatureWithoptionsCreate");
    log("created_feature_id=%d\n", feat.id);
    return feat;
}

std::vector<Plane> planes;
ProError geom_cb(ProGeomitem *gi, ProError status, ProAppData data) {
    if (status)
        return PRO_TK_NO_ERROR;
    ProGeomitemdata *d = nullptr;
    if (ProGeomitemdataGet(gi, &d) == PRO_TK_NO_ERROR && d) {
        if (d->obj_type == PRO_SURFACE && d->data.p_surface_data &&
            d->data.p_surface_data->type == PRO_SRF_PLANE) {
            const ProPlanedata &p = d->data.p_surface_data->srf_shape.plane;
            Plane q = {};
            q.id = gi->id;
            if (auto *meta = static_cast<const DatumPlaneMeta *>(data)) {
                q.feature_id = meta->feature_id;
                q.name = meta->name;
            }
            memcpy(q.n, p.e3, sizeof(q.n));
            memcpy(q.o, p.origin, sizeof(q.o));
            planes.push_back(q);
            log("datum_plane id=%d normal=%.3f,%.3f,%.3f origin=%.3f,%.3f,%.3f\n", q.id, q.n[0],
                q.n[1], q.n[2], q.o[0], q.o[1], q.o[2]);
        }
        ProGeomitemdataFree(&d);
    }
    return PRO_TK_NO_ERROR;
}
ProSolidBody active_body() {
    ProSolidBody *all = nullptr;
    CK(ProSolidBodiesCollect((ProSolid)board, &all));
    int n = 0;
    ProArraySizeGet((ProArray)all, &n);
    ProSolidBody chosen = {};
    bool found = false;
    for (int i = 0; i < n; i++) {
        ProSolidBodyState state;
        CK(ProSolidBodyStateGet(&all[i], &state));
        log("body id=%d state=%d\n", all[i].id, state);
        if (state == PRO_BODY_STATE_ACTIVE) {
            if (found)
                throw PRO_TK_GENERAL_ERROR;
            chosen = all[i];
            found = true;
        }
    }
    ProArrayFree((ProArray *)&all);
    if (!found)
        throw PRO_TK_E_NOT_FOUND;
    return chosen;
}
ProError outline(Pro3dPnt bounds[2]) {
    auto body = active_body();
    return ProSolidBodyOutlineGet(&body, bounds);
}
nlohmann::json remove_empty_body() {
    nlohmann::json skipped = nlohmann::json::array();
    int deleted = 0;
    auto body = active_body();
    ProError def = ProSolidDefaultBodySet(&body);
    if (def != PRO_TK_NO_ERROR && def != PRO_TK_NO_CHANGE)
        check(def, "SetDefaultBody");
    ProSolidBody *all = nullptr;
    CK(ProSolidBodiesCollect((ProSolid)board, &all));
    int n = 0;
    ProArraySizeGet((ProArray)all, &n);
    for (int i = 0; i < n; i++) {
        ProSolidBodyState state;
        ProSolidBodyStateGet(&all[i], &state);
        if ((state == PRO_BODY_STATE_NO_CONTR_FEAT || state == PRO_BODY_STATE_NO_GEOMETRY)) {
            ProError code = ProSolidBodyDelete(&all[i]);
            if (code == PRO_TK_NO_ERROR) {
                deleted++;
                continue;
            }
            // BUG-208 (2026-11-28, Creo 10): Creo refuses to delete the empty base
            // body of a sheetmetal template (ProSolidBodyDelete=-1 during an
            // otherwise successful extrude). The feature itself already built;
            // keep the empty body and disclose the skip instead of rolling the
            // caller's work back over a cleanup step.
            log("EMPTY_BODY_DELETE_SKIPPED body=%d code=%d\n", all[i].id, (int)code);
            skipped.push_back({{"body_id", all[i].id}, {"code", (int)code}});
        }
    }
    ProArrayFree((ProArray *)&all);
    return {{"deleted", deleted}, {"skipped", skipped}};
}
double volume() {
    ProMassProperty p = {};
    CK(ProSolidMassPropertyWithDensityGet((ProSolid)board, nullptr, PRO_MP_DENS_USE_ALWAYS, 1.0,
                                          &p));
    log("volume_mm3=%.12f\n", p.volume);
    return p.volume;
}

const std::map<std::string, int> &creo_mcp_toolkit_constants() {
    return tk_constants;
}
