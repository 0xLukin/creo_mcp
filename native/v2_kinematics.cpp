// v2_kinematics.cpp - Phase 3 Kinematic Joints (Pin / Slider via PRO_E_COMPONENT_SETS & JAS),
// Discrete Kinematic Envelope Sweep (JAS_REGEN_VALUE + ProFitGlobalinterferenceCompute + Clearance),
// and Dual-Mode ProSnapshot Management (ProKinDrag.h).
#include "pch.h"
#include "v2_phase3_api.h"
#include "v2_asm_internal.h"
#include <ProAxis.h>
#include <ProKinDrag.h>
#include <ProPart.h>
#include <ProReference.h>
#include <ProWindows.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <set>
#include <sstream>
#include <unordered_map>

namespace creov2 {
namespace asm_detail {

namespace {

ProElement k_elem(ProElement parent, ProElemId id) {
    ProElement e = nullptr;
    ProElementAlloc(id, &e);
    if (parent && e)
        ProElemtreeElementAdd(parent, nullptr, e);
    return e;
}

void k_int(ProElement parent, ProElemId id, int v) {
    ProElement e = k_elem(parent, id);
    if (e)
        ProElementIntegerSet(e, v);
}

void k_bool(ProElement parent, ProElemId id, bool v) {
    ProElement e = k_elem(parent, id);
    if (e)
        ProElementBooleanSet(e, v ? PRO_B_TRUE : PRO_B_FALSE);
}

void k_double(ProElement parent, ProElemId id, double v) {
    ProElement e = k_elem(parent, id);
    if (e)
        ProElementDoubleSet(e, v);
}

void k_wstring(ProElement parent, ProElemId id, const std::wstring &s) {
    ProElement e = k_elem(parent, id);
    if (e)
        ProElementWstringSet(e, const_cast<wchar_t *>(s.c_str()));
}

ProError k_sel(ProElement parent, ProElemId id, ProSelection sel) {
    if (!sel)
        return PRO_TK_BAD_INPUTS;
    ProElement e = k_elem(parent, id);
    if (!e)
        return PRO_TK_GENERAL_ERROR;
    ProReference ref = nullptr;
    ProError err = ProSelectionToReference(sel, &ref);
    if (err == PRO_TK_NO_ERROR && ref) {
        err = ProElementReferenceSet(e, ref);
        if (err != PRO_TK_NO_ERROR)
            ProReferenceFree(ref);
        return err;
    }
    ProSelection copy = nullptr;
    ProSelectionCopy(sel, &copy);
    ProValue val = nullptr;
    ProValueAlloc(&val);
    ProValueData vd = {};
    vd.type = PRO_VALUE_TYPE_SELECTION;
    vd.v.r = copy ? copy : sel;
    ProValueDataSet(val, &vd);
    return ProElementValueSet(e, val);
}

// Extract unit direction vector of an axis (PRO_AXIS) or cylinder surface (PRO_SURFACE) in its owner model.
bool get_axis_direction(ProSelection sel, double out_dir[3]) {
    if (!sel)
        return false;
    ProModelitem mi = {};
    if (ProSelectionModelitemGet(sel, &mi) != PRO_TK_NO_ERROR || !mi.owner)
        return false;
    if (mi.type == PRO_AXIS) {
        ProAxis ax = nullptr;
        if (ProAxisInit(static_cast<ProSolid>(mi.owner), mi.id, &ax) == PRO_TK_NO_ERROR && ax) {
            ProGeomitemdata *gd = nullptr;
            if (ProAxisDataGet(ax, &gd) == PRO_TK_NO_ERROR && gd && gd->data.p_curve_data) {
                const auto &ln = gd->data.p_curve_data->line;
                double dx = ln.end2[0] - ln.end1[0];
                double dy = ln.end2[1] - ln.end1[1];
                double dz = ln.end2[2] - ln.end1[2];
                double n = std::sqrt(dx * dx + dy * dy + dz * dz);
                ProGeomitemdataFree(&gd);
                if (n > 1e-9) {
                    out_dir[0] = dx / n;
                    out_dir[1] = dy / n;
                    out_dir[2] = dz / n;
                    return true;
                }
            } else if (gd) {
                ProGeomitemdataFree(&gd);
            }
        }
    } else if (mi.type == PRO_SURFACE) {
        ProSurface srf = nullptr;
        if (ProSurfaceInit(static_cast<ProSolid>(mi.owner), mi.id, &srf) == PRO_TK_NO_ERROR &&
            srf) {
            ProGeomitemdata *gd = nullptr;
            if (ProSurfaceDataGet(srf, &gd) == PRO_TK_NO_ERROR && gd &&
                gd->data.p_surface_data) {
                if (gd->data.p_surface_data->type == PRO_SRF_CYL) {
                    const auto &cy = gd->data.p_surface_data->srf_shape.cylinder;
                    out_dir[0] = cy.e3[0];
                    out_dir[1] = cy.e3[1];
                    out_dir[2] = cy.e3[2];
                    ProGeomitemdataFree(&gd);
                    return true;
                }
                if (gd->data.p_surface_data->type == PRO_SRF_PLANE) {
                    const auto &pl = gd->data.p_surface_data->srf_shape.plane;
                    out_dir[0] = pl.e3[0];
                    out_dir[1] = pl.e3[1];
                    out_dir[2] = pl.e3[2];
                    ProGeomitemdataFree(&gd);
                    return true;
                }
            }
            if (gd)
                ProGeomitemdataFree(&gd);
        }
    }
    return false;
}

// Pick a default principal datum plane ("x"|"y"|"z") for JAS zero reference:
// - For Pin (rotation): pick a plane whose normal is perpendicular to axis_dir (plane contains axis direction).
// - For Slider (translation): pick a plane whose normal is parallel to axis_dir (measures offset along axis).
std::string pick_default_zero_plane_axis(const double axis_dir[3], bool is_pin) {
    const char *names[3] = {"x", "y", "z"};
    int best = 0;
    double best_score = is_pin ? 1e9 : -1.0;
    for (int k = 0; k < 3; ++k) {
        double a = std::fabs(axis_dir[k]);
        if (is_pin) {
            if (a < best_score) {
                best_score = a;
                best = k;
            }
        } else {
            if (a > best_score) {
                best_score = a;
                best = k;
            }
        }
    }
    return names[best];
}

// Find an axis or plane selection for a joint reference (accepts axis, cylinder face, plane, or datum).
// Handles Creo's 2x 180-deg half-cylinder surface split gracefully when selecting a bore/pin axis!
ProError resolve_joint_ref(DaemonSessionState &session, ProSolid asm_solid, ProMdl target_mdl,
                           const std::vector<int> &comp_path, const J &ref_spec,
                           ProSelection &out_sel, ProDatumside &out_side, std::string &out_err) {
    ProError err = resolve_constraint_selection(session, asm_solid, target_mdl, comp_path,
                                                ref_spec, out_sel, out_side, out_err);
    if (err != PRO_TK_NO_ERROR && ref_spec.is_object() && ref_spec.contains("select") &&
        !ref_spec.contains("expected_count")) {
        J relaxed = ref_spec;
        relaxed["cardinality"] = "many";
        std::string r_err;
        ProSelection r_sel = nullptr;
        ProDatumside r_side = PRO_DATUM_SIDE_NONE;
        if (resolve_constraint_selection(session, asm_solid, target_mdl, comp_path, relaxed, r_sel,
                                         r_side, r_err) == PRO_TK_NO_ERROR &&
            r_sel) {
            // Accept relaxed match if it resolved to a cylinder/cone surface (Creo 2x 180-deg half-cylinders)
            ProModelitem mi = {};
            if (ProSelectionModelitemGet(r_sel, &mi) == PRO_TK_NO_ERROR &&
                mi.type == PRO_SURFACE && mi.owner) {
                ProSurface srf = nullptr;
                ProGeomitemdata *gd = nullptr;
                bool is_axis_srf = false;
                if (ProSurfaceInit(static_cast<ProSolid>(mi.owner), mi.id, &srf) ==
                        PRO_TK_NO_ERROR &&
                    srf && ProSurfaceDataGet(srf, &gd) == PRO_TK_NO_ERROR && gd) {
                    is_axis_srf = (gd->data.p_surface_data &&
                                   (gd->data.p_surface_data->type == PRO_SRF_CYL ||
                                    gd->data.p_surface_data->type == PRO_SRF_CONE));
                    ProGeomitemdataFree(&gd);
                }
                if (is_axis_srf) {
                    out_sel = r_sel;
                    out_side = r_side;
                    out_err.clear();
                    return PRO_TK_NO_ERROR;
                }
            }
            ProSelectionFree(&r_sel);
        }
    }
    return err;
}

// Direct child/descendant lookup by explicit elem-id path (safe ProElemtreeElementGet).
ProElement find_elem_by_ids(ProElement root, std::initializer_list<ProElemId> ids) {
    if (!root || ids.size() == 0)
        return nullptr;
    std::vector<ProElempathItem> items;
    items.reserve(ids.size());
    for (ProElemId id : ids) {
        ProElempathItem it = {};
        it.type = PRO_ELEM_PATH_ITEM_TYPE_ID;
        it.path_item.elem_id = id;
        items.push_back(it);
    }
    ProElempath path = nullptr;
    if (ProElempathAlloc(&path) != PRO_TK_NO_ERROR)
        return nullptr;
    ProElempathDataSet(path, items.data(), static_cast<int>(items.size()));
    ProElement out = nullptr;
    ProError err = ProElemtreeElementGet(root, path, &out);
    ProElempathFree(&path);
    return (err == PRO_TK_NO_ERROR) ? out : nullptr;
}

// Recursively find first descendant element matching `want_id` (properly preallocates ProArray!).
ProElement find_elem_recursive(ProElement root, ProElemId want_id) {
    if (!root)
        return nullptr;
    ProElemId id = PRO_E_FEATURE_TREE;
    if (ProElementIdGet(root, &id) == PRO_TK_NO_ERROR && id == want_id)
        return root;

    ProBoolean is_arr = PRO_B_FALSE;
    ProBoolean is_cmp = PRO_B_FALSE;
    ProElementIsArray(root, nullptr, &is_arr);
    ProElementIsCompound(root, nullptr, &is_cmp);
    if (is_arr != PRO_B_TRUE && is_cmp != PRO_B_TRUE)
        return nullptr;

    ProElement *children = nullptr;
    if (ProArrayAlloc(0, sizeof(ProElement), 1, reinterpret_cast<ProArray *>(&children)) !=
        PRO_TK_NO_ERROR)
        return nullptr;

    ProError cerr = PRO_TK_E_NOT_FOUND;
    if (is_arr == PRO_B_TRUE) {
        cerr = ProElementArrayGet(root, nullptr, &children);
    } else {
        cerr = ProElementChildrenGet(root, nullptr, &children);
    }
    ProElement found = nullptr;
    if (cerr == PRO_TK_NO_ERROR && children) {
        int n = 0;
        ProArraySizeGet(reinterpret_cast<ProArray>(children), &n);
        for (int i = 0; i < n && !found; ++i)
            found = find_elem_recursive(children[i], want_id);
    }
    if (children)
        ProArrayFree(reinterpret_cast<ProArray *>(&children));
    return found;
}

constexpr double kKinPi = 3.14159265358979323846;
constexpr double kKinDegToRad = kKinPi / 180.0;

void mul_mat4_row(const ProMatrix a, const ProMatrix b, ProMatrix out) {
    ProMatrix r = {};
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
            r[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j] + a[i][3] * b[3][j];
    memcpy(out, r, sizeof(ProMatrix));
}

bool get_comp_solved_trf(ProSolid owner_solid, int comp_id, ProMatrix out_trf) {
    set_identity_matrix(out_trf);
    ProIdTable id_tab = {};
    id_tab[0] = comp_id;
    ProAsmcomppath cpath = {};
    if (ProAsmcomppathInit(owner_solid, id_tab, 1, &cpath) == PRO_TK_NO_ERROR &&
        ProAsmcomppathTrfGet(&cpath, PRO_B_TRUE, out_trf) == PRO_TK_NO_ERROR) {
        return true;
    }
    ProAsmcomp comp = {};
    if (ProFeatureInit(owner_solid, comp_id, &comp) == PRO_TK_NO_ERROR &&
        ProAsmcompPositionGet(&comp, out_trf) == PRO_TK_NO_ERROR) {
        return true;
    }
    return false;
}

double matrix_pose_diff(const ProMatrix a, const ProMatrix b, double mm_scale) {
    double rot_err = 0.0;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) {
            double d = a[i][j] - b[i][j];
            rot_err += d * d;
        }
    double trans_err = 0.0;
    for (int j = 0; j < 3; ++j) {
        double d = (a[3][j] - b[3][j]) * mm_scale;
        trans_err += d * d;
    }
    return std::sqrt(rot_err) + std::sqrt(trans_err) * 0.05;
}

// Compute actual rotation angle (deg) between two 3x3 rotation matrices: acos(clamp((trace(A*B^T)-1)/2))
double matrix_rot_delta_deg(const ProMatrix a, const ProMatrix b) {
    double tr = 0.0;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            tr += a[i][j] * b[i][j];
    double c = std::max(-1.0, std::min(1.0, 0.5 * (tr - 1.0)));
    return std::acos(c) * (180.0 / kKinPi);
}

// Build rigid-body transform around spatial axis (origin O, unit dir u) in Creo row-vector convention.
void build_joint_target_trf(const ProMatrix orig_trf, const std::string &joint_type,
                            const double axis_origin[3], const double axis_dir[3],
                            double delta_user, double mm_scale, ProMatrix out_trf) {
    if (std::fabs(delta_user) < 1e-9) {
        memcpy(out_trf, orig_trf, sizeof(ProMatrix));
        return;
    }
    if (joint_type == "slider") {
        memcpy(out_trf, orig_trf, sizeof(ProMatrix));
        const double d_native = delta_user / mm_scale;
        out_trf[3][0] += axis_dir[0] * d_native;
        out_trf[3][1] += axis_dir[1] * d_native;
        out_trf[3][2] += axis_dir[2] * d_native;
        return;
    }
    // Pin rotation by Rodrigues formula in row-vector convention: p' = (p - O) * R_row + O
    const double th = delta_user * kKinDegToRad;
    const double c = std::cos(th);
    const double s = std::sin(th);
    const double omc = 1.0 - c;
    const double ux = axis_dir[0], uy = axis_dir[1], uz = axis_dir[2];

    ProMatrix trot = {};
    set_identity_matrix(trot);
    trot[0][0] = c + ux * ux * omc;
    trot[0][1] = ux * uy * omc + uz * s;
    trot[0][2] = ux * uz * omc - uy * s;

    trot[1][0] = uy * ux * omc - uz * s;
    trot[1][1] = c + uy * uy * omc;
    trot[1][2] = uy * uz * omc + ux * s;

    trot[2][0] = uz * ux * omc + uy * s;
    trot[2][1] = uz * uy * omc - ux * s;
    trot[2][2] = c + uz * uz * omc;

    for (int j = 0; j < 3; ++j) {
        double o_rot = axis_origin[0] * trot[0][j] + axis_origin[1] * trot[1][j] +
                       axis_origin[2] * trot[2][j];
        trot[3][j] = axis_origin[j] - o_rot;
    }
    mul_mat4_row(orig_trf, trot, out_trf);
}

// Extract spatial axis (origin, unit dir) in owner_solid frame from a joint's axis constraint reference.
bool extract_joint_axis_in_owner(ProSolid owner_solid, ProElement comp_tree,
                                 const ProMatrix fallback_trf, double out_origin[3],
                                 double out_dir[3]) {
    out_origin[0] = fallback_trf[3][0];
    out_origin[1] = fallback_trf[3][1];
    out_origin[2] = fallback_trf[3][2];
    out_dir[0] = 0.0;
    out_dir[1] = 0.0;
    out_dir[2] = 1.0;

    auto canonicalize_dir = [](double d[3]) -> bool {
        double n = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
        if (n < 1e-9)
            return false;
        d[0] /= n;
        d[1] /= n;
        d[2] /= n;
        // Enforce positive dominant principal sign so standard X/Y/Z axes obey right-hand +X/+Y/+Z
        int dom = 0;
        if (std::fabs(d[1]) > std::fabs(d[dom]))
            dom = 1;
        if (std::fabs(d[2]) > std::fabs(d[dom]))
            dom = 2;
        if (d[dom] < 0.0) {
            d[0] = -d[0];
            d[1] = -d[1];
            d[2] = -d[2];
        }
        return true;
    };

    ProElement constrs = find_elem_recursive(comp_tree, PRO_E_COMPONENT_CONSTRAINTS);
    if (!constrs)
        return false;
    ProElement *items = nullptr;
    if (ProArrayAlloc(0, sizeof(ProElement), 1, reinterpret_cast<ProArray *>(&items)) !=
        PRO_TK_NO_ERROR)
        return false;
    bool found = false;
    if (ProElementArrayGet(constrs, nullptr, &items) == PRO_TK_NO_ERROR && items) {
        int n = 0;
        ProArraySizeGet(reinterpret_cast<ProArray>(items), &n);
        for (int i = 0; i < n && !found; ++i) {
            ProElement ref_el = find_elem_recursive(items[i], PRO_E_COMPONENT_ASSEM_CONSTR_REF);
            if (!ref_el)
                continue;
            ProReference r = nullptr;
            if (ProElementReferenceGet(ref_el, nullptr, &r) != PRO_TK_NO_ERROR || !r)
                continue;
            ProType rtype = PRO_TYPE_UNUSED;
            int rid = -1;
            ProMdl rowner = nullptr;
            ProAsmcomppath rcpath = {};
            ProReferenceTypeGet(r, &rtype);
            ProReferenceIdGet(r, &rid);
            ProReferenceOwnerGet(r, &rowner);
            ProError cperr = ProReferenceAsmcomppathGet(r, &rcpath);
            ProReferenceFree(r);

            if (!rowner || rid < 0)
                continue;
            double lo[3] = {0, 0, 0};
            double ld[3] = {0, 0, 1};
            bool got_geom = false;

            if (rtype == PRO_AXIS) {
                ProAxis ax = nullptr;
                if (ProAxisInit(static_cast<ProSolid>(rowner), rid, &ax) == PRO_TK_NO_ERROR && ax) {
                    ProGeomitemdata *gd = nullptr;
                    if (ProAxisDataGet(ax, &gd) == PRO_TK_NO_ERROR && gd &&
                        gd->data.p_curve_data) {
                        const auto &ln = gd->data.p_curve_data->line;
                        for (int k = 0; k < 3; ++k) {
                            lo[k] = ln.end1[k];
                            ld[k] = ln.end2[k] - ln.end1[k];
                        }
                        got_geom = true;
                    }
                    if (gd)
                        ProGeomitemdataFree(&gd);
                }
            } else if (rtype == PRO_SURFACE) {
                ProSurface srf = nullptr;
                if (ProSurfaceInit(static_cast<ProSolid>(rowner), rid, &srf) == PRO_TK_NO_ERROR &&
                    srf) {
                    ProGeomitemdata *gd = nullptr;
                    if (ProSurfaceDataGet(srf, &gd) == PRO_TK_NO_ERROR && gd &&
                        gd->data.p_surface_data) {
                        if (gd->data.p_surface_data->type == PRO_SRF_CYL) {
                            const auto &cy = gd->data.p_surface_data->srf_shape.cylinder;
                            for (int k = 0; k < 3; ++k) {
                                lo[k] = cy.origin[k];
                                ld[k] = cy.e3[k];
                            }
                            got_geom = true;
                        } else if (gd->data.p_surface_data->type == PRO_SRF_CONE) {
                            const auto &co = gd->data.p_surface_data->srf_shape.cone;
                            for (int k = 0; k < 3; ++k) {
                                lo[k] = co.origin[k];
                                ld[k] = co.e3[k];
                            }
                            got_geom = true;
                        }
                    }
                    if (gd)
                        ProGeomitemdataFree(&gd);
                }
            }

            if (got_geom) {
                ProMatrix ref_trf = {};
                set_identity_matrix(ref_trf);
                if (cperr == PRO_TK_NO_ERROR && rcpath.table_num > 0) {
                    ProAsmcomppathTrfGet(&rcpath, PRO_B_TRUE, ref_trf);
                }
                ProVector wo = {};
                ProPntTrfEval(lo, ref_trf, wo);
                double wd[3] = {
                    ld[0] * ref_trf[0][0] + ld[1] * ref_trf[1][0] + ld[2] * ref_trf[2][0],
                    ld[0] * ref_trf[0][1] + ld[1] * ref_trf[1][1] + ld[2] * ref_trf[2][1],
                    ld[0] * ref_trf[0][2] + ld[1] * ref_trf[1][2] + ld[2] * ref_trf[2][2],
                };
                if (canonicalize_dir(wd)) {
                    for (int k = 0; k < 3; ++k) {
                        out_origin[k] = wo[k];
                        out_dir[k] = wd[k];
                    }
                    found = true;
                }
            }
        }
    }
    if (items)
        ProArrayFree(reinterpret_cast<ProArray *>(&items));
    (void)owner_solid;
    return found;
}

struct JointSavedLimits {
    bool has_min = false;
    ProBoolean min_flag = PRO_B_FALSE;
    double min_val_native = 0.0;
    bool has_max = false;
    ProBoolean max_flag = PRO_B_FALSE;
    double max_val_native = 0.0;
    bool has_regen_flag = false;
    ProBoolean regen_flag = PRO_B_TRUE;
    bool has_axis = false;
    double axis_origin[3] = {0.0, 0.0, 0.0};
    double axis_dir[3] = {0.0, 0.0, 1.0};
    double orig_val_user = 0.0;
    ProMatrix orig_trf = {};
    bool has_orig_trf = false;
};

// Find a JAS_SET inside `tree` matching rotation vs translation (critical for 2-DOF CYLINDRICAL joints!).
ProElement find_jas_set_for_dof(ProElement tree, bool want_translate) {
    ProElement jas_sets = find_elem_recursive(tree, PRO_E_COMPONENT_JAS_SETS);
    if (!jas_sets)
        return find_elem_recursive(tree, PRO_E_COMPONENT_JAS_SET);
    ProElement *items = nullptr;
    if (ProArrayAlloc(0, sizeof(ProElement), 1, reinterpret_cast<ProArray *>(&items)) !=
        PRO_TK_NO_ERROR)
        return find_elem_recursive(tree, PRO_E_COMPONENT_JAS_SET);
    ProElement first = nullptr;
    ProElement matched = nullptr;
    if (ProElementArrayGet(jas_sets, nullptr, &items) == PRO_TK_NO_ERROR && items) {
        int n = 0;
        ProArraySizeGet(reinterpret_cast<ProArray>(items), &n);
        for (int i = 0; i < n; ++i) {
            if (!first)
                first = items[i];
            ProElement zt_el = find_elem_recursive(items[i], PRO_E_COMPONENT_JAS_ZERO_TYPE);
            int zt = PRO_AXIS_ZERO_UNDEF_TYPE;
            if (zt_el && ProElementIntegerGet(zt_el, nullptr, &zt) == PRO_TK_NO_ERROR) {
                bool is_tr = (zt == PRO_AXIS_ZERO_TRANSLATE1 || zt == PRO_AXIS_ZERO_TRANSLATE2 ||
                              zt == PRO_AXIS_ZERO_TRANSLATE3);
                bool is_rot = (zt == PRO_AXIS_ZERO_ROTATION1 || zt == PRO_AXIS_ZERO_ROTATION2 ||
                               zt == PRO_AXIS_ZERO_ROTATION3);
                if ((want_translate && is_tr) || (!want_translate && is_rot)) {
                    matched = items[i];
                    break;
                }
            }
        }
    }
    if (items)
        ProArrayFree(reinterpret_cast<ProArray *>(&items));
    return matched ? matched : first;
}

// Read current JAS joint type ("pin"|"slider"|"cylinder"|"ball"|"planar"), regen value, limits & axis.
bool read_joint_state(ProSolid owner_solid, ProAsmcomp &comp, double mm_scale,
                      std::string &out_joint_type, double &out_value, bool &out_has_val,
                      std::string &out_err, JointSavedLimits *out_limits = nullptr,
                      const std::string &dof_hint = "auto") {
    out_joint_type = "pin";
    out_value = 0.0;
    out_has_val = false;
    if (out_limits)
        *out_limits = JointSavedLimits{};
    ProElement tree = nullptr;
    ProError err = ProFeatureElemtreeExtract(&comp, nullptr, PRO_FEAT_EXTRACT_NO_OPTS, &tree);
    if (err != PRO_TK_NO_ERROR || !tree) {
        out_err = "ProFeatureElemtreeExtract failed on joint component (" +
                  std::to_string(static_cast<int>(err)) + ").";
        return false;
    }

    int set_type = PRO_ASM_SET_TYPE_PIN;
    ProElement set_type_el = find_elem_recursive(tree, PRO_E_COMPONENT_SET_TYPE);
    if (set_type_el && ProElementIntegerGet(set_type_el, nullptr, &set_type) == PRO_TK_NO_ERROR) {
        if (set_type == PRO_ASM_SET_TYPE_SLIDER)
            out_joint_type = "slider";
        else if (set_type == PRO_ASM_SET_TYPE_PIN)
            out_joint_type = "pin";
        else if (set_type == PRO_ASM_SET_TYPE_CYLINDRICAL)
            out_joint_type = "cylinder";
        else if (set_type == PRO_ASM_SET_TYPE_BALL)
            out_joint_type = "ball";
        else if (set_type == PRO_ASM_SET_TYPE_PLANAR)
            out_joint_type = "planar";
    }

    std::string dh = to_upper_ascii(dof_hint);
    bool want_translate = (out_joint_type == "slider") ||
                          (dh == "TRANSLATE" || dh == "SLIDE" || dh == "TRANS_X" ||
                           dh == "TRANS_Y" || dh == "TRANS_Z");

    ProElement jas_set = find_jas_set_for_dof(tree, want_translate);
    if (jas_set) {
        ProElement zt_el = find_elem_recursive(jas_set, PRO_E_COMPONENT_JAS_ZERO_TYPE);
        if (zt_el) {
            int zt = PRO_AXIS_ZERO_ROTATION1;
            if (ProElementIntegerGet(zt_el, nullptr, &zt) == PRO_TK_NO_ERROR) {
                if (out_joint_type == "pin" &&
                    (zt == PRO_AXIS_ZERO_TRANSLATE1 || zt == PRO_AXIS_ZERO_TRANSLATE2 ||
                     zt == PRO_AXIS_ZERO_TRANSLATE3)) {
                    out_joint_type = "slider";
                    want_translate = true;
                }
            }
        }
        ProElement reg_el = find_elem_recursive(jas_set, PRO_E_COMPONENT_JAS_REGEN_VALUE);
        if (reg_el) {
            double v = 0.0;
            if (ProElementDoubleGet(reg_el, nullptr, &v) == PRO_TK_NO_ERROR) {
                out_value = want_translate ? (v * mm_scale) : v;
                out_has_val = true;
            }
        }
    }

    if (out_limits) {
        out_limits->orig_val_user = out_value;
        out_limits->has_orig_trf = get_comp_solved_trf(owner_solid, comp.id, out_limits->orig_trf);
        if (!out_limits->has_orig_trf)
            set_identity_matrix(out_limits->orig_trf);
        out_limits->has_axis = extract_joint_axis_in_owner(
            owner_solid, tree, out_limits->orig_trf, out_limits->axis_origin, out_limits->axis_dir);

        if (jas_set) {
            ProElement rf_el = find_elem_recursive(jas_set, PRO_E_COMPONENT_JAS_REGEN_VALUE_FLAG);
            if (rf_el &&
                ProElementBooleanGet(rf_el, nullptr, &out_limits->regen_flag) == PRO_TK_NO_ERROR) {
                out_limits->has_regen_flag = true;
            }
            ProElement min_flag = find_elem_recursive(jas_set, PRO_E_COMPONENT_JAS_MIN_LIMIT_FLAG);
            ProElement min_val = find_elem_recursive(jas_set, PRO_E_COMPONENT_JAS_MIN_LIMIT_VAL);
            if (min_flag && min_val &&
                ProElementBooleanGet(min_flag, nullptr, &out_limits->min_flag) == PRO_TK_NO_ERROR &&
                ProElementDoubleGet(min_val, nullptr, &out_limits->min_val_native) ==
                    PRO_TK_NO_ERROR) {
                out_limits->has_min = true;
            }
            ProElement max_flag = find_elem_recursive(jas_set, PRO_E_COMPONENT_JAS_MAX_LIMIT_FLAG);
            ProElement max_val = find_elem_recursive(jas_set, PRO_E_COMPONENT_JAS_MAX_LIMIT_VAL);
            if (max_flag && max_val &&
                ProElementBooleanGet(max_flag, nullptr, &out_limits->max_flag) == PRO_TK_NO_ERROR &&
                ProElementDoubleGet(max_val, nullptr, &out_limits->max_val_native) ==
                    PRO_TK_NO_ERROR) {
                out_limits->has_max = true;
            }
        }
    }

    ProFeatureElemtreeFree(&comp, tree);
    return true;
}

// Drive a Pin/Slider/Cylinder/Ball/Planar component physically to `value_user` (synchronizing
// JAS_REGEN_VALUE + PRO_E_COMPONENT_INIT_POS + ProAsmcompPositionSet) and verify actual solved movement!
bool set_joint_regen_value(ProSolid root_asm_solid, ProSolid owner_solid, ProAsmcomp &comp,
                           double value_user, const std::string &joint_type, double mm_scale,
                           std::string &out_err, const JointSavedLimits *baseline = nullptr,
                           bool is_restore = false, double *out_actual_delta_deg = nullptr,
                           const std::string &dof_type = "auto", bool skip_root_regen = false) {
    const std::string dh = to_upper_ascii(dof_type);
    const bool is_translate_dof =
        (joint_type == "slider") || dh == "TRANSLATE" || dh == "SLIDE" || dh == "TRANS_X" ||
        dh == "TRANS_Y" || dh == "TRANS_Z";
    const std::string motion_mode = is_translate_dof ? "slider" : "pin";

    // Determine effective spatial axis (respects explicit rot_x/y/z or trans_x/y/z overrides for Ball/Planar)
    double eff_origin[3] = {0.0, 0.0, 0.0};
    double eff_dir[3] = {0.0, 0.0, 1.0};
    if (baseline) {
        for (int k = 0; k < 3; ++k) {
            eff_origin[k] = baseline->axis_origin[k];
            eff_dir[k] = baseline->axis_dir[k];
        }
    }
    if (dh == "ROT_X" || dh == "TRANS_X") {
        eff_dir[0] = 1.0; eff_dir[1] = 0.0; eff_dir[2] = 0.0;
    } else if (dh == "ROT_Y" || dh == "TRANS_Y") {
        eff_dir[0] = 0.0; eff_dir[1] = 1.0; eff_dir[2] = 0.0;
    } else if (dh == "ROT_Z" || dh == "TRANS_Z") {
        eff_dir[0] = 0.0; eff_dir[1] = 0.0; eff_dir[2] = 1.0;
    }

    // Compute exact target 4x4 matrix in owner_solid coordinates from baseline pose & joint axis
    ProMatrix target_trf = {};
    bool have_target_trf = false;
    if (baseline && baseline->has_orig_trf) {
        if (is_restore) {
            memcpy(target_trf, baseline->orig_trf, sizeof(ProMatrix));
        } else {
            double delta_u = value_user - baseline->orig_val_user;
            build_joint_target_trf(baseline->orig_trf, motion_mode, eff_origin, eff_dir, delta_u,
                                   mm_scale, target_trf);
        }
        have_target_trf = true;
    }

    auto apply_tree_and_regen = [&](bool enable_jas_regen_flag, bool use_force_regen) -> bool {
        ProElement tree = nullptr;
        ProError err = ProFeatureElemtreeExtract(&comp, nullptr, PRO_FEAT_EXTRACT_NO_OPTS, &tree);
        if (err != PRO_TK_NO_ERROR || !tree) {
            out_err = "ProFeatureElemtreeExtract failed when driving joint (" +
                      std::to_string(static_cast<int>(err)) + ").";
            return false;
        }

        const double native_val = is_translate_dof ? (value_user / mm_scale) : value_user;
        ProElement jas_set = find_jas_set_for_dof(tree, is_translate_dof);
        const bool requires_jas = (joint_type == "pin" || joint_type == "slider");
        if (!jas_set && requires_jas) {
            ProFeatureElemtreeFree(&comp, tree);
            out_err =
                "Component has no PRO_E_COMPONENT_JAS_SET (not a Pin/Slider joint with zero refs).";
            return false;
        }

        if (jas_set) {
            ProElement min_flag = find_elem_recursive(jas_set, PRO_E_COMPONENT_JAS_MIN_LIMIT_FLAG);
            ProElement min_val = find_elem_recursive(jas_set, PRO_E_COMPONENT_JAS_MIN_LIMIT_VAL);
            ProElement max_flag = find_elem_recursive(jas_set, PRO_E_COMPONENT_JAS_MAX_LIMIT_FLAG);
            ProElement max_val = find_elem_recursive(jas_set, PRO_E_COMPONENT_JAS_MAX_LIMIT_VAL);

            if (is_restore && baseline) {
                if (baseline->has_min && min_flag && min_val) {
                    ProElementBooleanSet(min_flag, baseline->min_flag);
                    ProElementDoubleSet(min_val, baseline->min_val_native);
                }
                if (baseline->has_max && max_flag && max_val) {
                    ProElementBooleanSet(max_flag, baseline->max_flag);
                    ProElementDoubleSet(max_val, baseline->max_val_native);
                }
            } else {
                if (min_flag && min_val) {
                    ProBoolean mf = PRO_B_FALSE;
                    double mv = 0.0;
                    if (ProElementBooleanGet(min_flag, nullptr, &mf) == PRO_TK_NO_ERROR &&
                        mf == PRO_B_TRUE &&
                        ProElementDoubleGet(min_val, nullptr, &mv) == PRO_TK_NO_ERROR &&
                        native_val < mv - 1e-6) {
                        ProElementDoubleSet(min_val, native_val);
                    }
                }
                if (max_flag && max_val) {
                    ProBoolean xf = PRO_B_FALSE;
                    double xv = 0.0;
                    if (ProElementBooleanGet(max_flag, nullptr, &xf) == PRO_TK_NO_ERROR &&
                        xf == PRO_B_TRUE &&
                        ProElementDoubleGet(max_val, nullptr, &xv) == PRO_TK_NO_ERROR &&
                        native_val > xv + 1e-6) {
                        ProElementDoubleSet(max_val, native_val);
                    }
                }
            }

            ProElement rgroup = find_elem_recursive(jas_set, PRO_E_COMPONENT_JAS_REGEN_VALUE_GROUP);
            if (!rgroup)
                rgroup = k_elem(jas_set, PRO_E_COMPONENT_JAS_REGEN_VALUE_GROUP);
            ProElement rflag = find_elem_recursive(rgroup, PRO_E_COMPONENT_JAS_REGEN_VALUE_FLAG);
            if (!rflag)
                rflag = k_elem(rgroup, PRO_E_COMPONENT_JAS_REGEN_VALUE_FLAG);
            ProElement rval = find_elem_recursive(rgroup, PRO_E_COMPONENT_JAS_REGEN_VALUE);
            if (!rval)
                rval = k_elem(rgroup, PRO_E_COMPONENT_JAS_REGEN_VALUE);

            ProBoolean target_flag = enable_jas_regen_flag ? PRO_B_TRUE : PRO_B_FALSE;
            if (is_restore && baseline && baseline->has_regen_flag)
                target_flag = baseline->regen_flag;
            ProElementBooleanSet(rflag, target_flag);
            ProElementDoubleSet(rval, native_val);
        }

        // Synchronize PRO_E_COMPONENT_INIT_POS to the exact target rigid-body matrix!
        if (have_target_trf) {
            ProElement init_pos = find_elem_recursive(tree, PRO_E_COMPONENT_INIT_POS);
            if (!init_pos)
                init_pos = k_elem(tree, PRO_E_COMPONENT_INIT_POS);
            if (init_pos)
                ProElementTransformSet(init_pos, target_trf);
        }

        ProFeatureCreateOptions *opts = nullptr;
        ProArrayAlloc(1, sizeof(ProFeatureCreateOptions), 1, reinterpret_cast<ProArray *>(&opts));
        opts[0] = PRO_FEAT_CR_NO_OPTS;
        ProErrorlist errs = {};
        const int rflags =
            use_force_regen ? PRO_REGEN_FORCE_REGEN : PRO_REGEN_UPDATE_ASSEMBLY_ONLY;
        ProError rerr =
            ProFeatureWithoptionsRedefine(nullptr, &comp, tree, opts, rflags, &errs);
        if (rerr != PRO_TK_NO_ERROR && rflags != PRO_REGEN_NO_FLAGS) {
            rerr = ProFeatureWithoptionsRedefine(nullptr, &comp, tree, opts, PRO_REGEN_NO_FLAGS,
                                                 &errs);
        }
        ProArrayFree(reinterpret_cast<ProArray *>(&opts));
        ProFeatureElemtreeFree(&comp, tree);

        if (rerr != PRO_TK_NO_ERROR) {
            out_err = "ProFeatureWithoptionsRedefine failed setting joint value " +
                      std::to_string(value_user) + " (ProError=" +
                      std::to_string(static_cast<int>(rerr)) + ").";
            return false;
        }

        if (have_target_trf) {
            ProAsmcompPositionSet(nullptr, &comp, target_trf);
            ProAsmcompRegenerate(&comp, PRO_B_FALSE);
        }

        const int solid_flags =
            use_force_regen ? PRO_REGEN_FORCE_REGEN : PRO_REGEN_UPDATE_ASSEMBLY_ONLY;
        if (owner_solid && owner_solid != root_asm_solid) {
            ProError sub_reg = ProSolidRegenerate(owner_solid, solid_flags);
            if (sub_reg != PRO_TK_NO_ERROR)
                sub_reg = ProSolidRegenerate(owner_solid, PRO_REGEN_NO_FLAGS);
            if (sub_reg != PRO_TK_NO_ERROR) {
                out_err = "Sub-assembly ProSolidRegenerate failed at joint value " +
                          std::to_string(value_user) + " (ProError=" +
                          std::to_string(static_cast<int>(sub_reg)) + ").";
                return false;
            }
        }
        if (!skip_root_regen) {
            ProError reg = ProSolidRegenerate(root_asm_solid, solid_flags);
            if (reg != PRO_TK_NO_ERROR)
                reg = ProSolidRegenerate(root_asm_solid, PRO_REGEN_NO_FLAGS);
            if (reg != PRO_TK_NO_ERROR) {
                out_err = "ProSolidRegenerate failed at joint value " + std::to_string(value_user) +
                          " (ProError=" + std::to_string(static_cast<int>(reg)) + ").";
                return false;
            }
        }
        return true;
    };

    if (!apply_tree_and_regen(true, false))
        return false;

    if (have_target_trf) {
        ProMatrix actual = {};
        if (get_comp_solved_trf(owner_solid, comp.id, actual)) {
            double err_to_target = matrix_pose_diff(actual, target_trf, mm_scale);
            if (err_to_target > 0.05) {
                if (!is_restore) {
                    apply_tree_and_regen(false, false);
                    get_comp_solved_trf(owner_solid, comp.id, actual);
                    err_to_target = matrix_pose_diff(actual, target_trf, mm_scale);
                    if (err_to_target > 0.05) {
                        ProAsmcompPositionSet(nullptr, &comp, target_trf);
                        ProAsmcompRegenerate(&comp, PRO_B_FALSE);
                        if (!skip_root_regen)
                            ProSolidRegenerate(root_asm_solid, PRO_REGEN_UPDATE_ASSEMBLY_ONLY);
                        get_comp_solved_trf(owner_solid, comp.id, actual);
                    }
                } else {
                    apply_tree_and_regen(true, true);
                    get_comp_solved_trf(owner_solid, comp.id, actual);
                }
            }
            if (out_actual_delta_deg && baseline && baseline->has_orig_trf) {
                *out_actual_delta_deg = matrix_rot_delta_deg(baseline->orig_trf, actual);
            }
        }
    }
    return true;
}

// Resolve a top-level OR nested sub-assembly joint component via comp_path, qualified name, or comp_id.
bool resolve_joint_comp(ProSolid root_asm_solid, const J &spec,
                        const std::map<std::string, std::vector<int>> &alias_paths,
                        ProSolid &out_owner_solid, ProAsmcomp &out_comp, std::string &out_inst_name,
                        std::string &out_err) {
    out_owner_solid = root_asm_solid;
    std::vector<int> path;
    std::string inst =
        spec.value("instance_name", spec.value("joint_component", spec.value("component", "")));

    if (spec.contains("comp_path") && spec["comp_path"].is_array() && !spec["comp_path"].empty()) {
        for (const auto &v : spec["comp_path"]) {
            if (v.is_number_integer())
                path.push_back(v.get<int>());
        }
    } else if (spec.contains("comp_id") && spec["comp_id"].is_number_integer() &&
               spec["comp_id"].get<int>() >= 0) {
        path.push_back(spec["comp_id"].get<int>());
    } else if (!inst.empty()) {
        std::string up = to_upper_ascii(inst);
        auto it = alias_paths.find(up);
        if (it != alias_paths.end() && !it->second.empty())
            path = it->second;
    }

    if (path.empty()) {
        out_err = "Joint component not found in assembly: " + inst;
        return false;
    }

    int leaf_comp_id = path.back();
    if (path.size() > 1) {
        int parent_depth = static_cast<int>(std::min<size_t>(path.size() - 1, PRO_MAX_ASSEM_LEVEL));
        ProIdTable id_tab = {};
        for (int i = 0; i < parent_depth; ++i)
            id_tab[i] = path[static_cast<size_t>(i)];
        ProAsmcomppath cpath = {};
        ProMdl parent_mdl = nullptr;
        if (ProAsmcomppathInit(root_asm_solid, id_tab, parent_depth, &cpath) != PRO_TK_NO_ERROR ||
            ProAsmcomppathMdlGet(&cpath, &parent_mdl) != PRO_TK_NO_ERROR || !parent_mdl) {
            out_err = "Failed to resolve nested sub-assembly comp_path for joint component: " + inst;
            return false;
        }
        out_owner_solid = static_cast<ProSolid>(parent_mdl);
    }

    if (ProFeatureInit(out_owner_solid, leaf_comp_id, &out_comp) != PRO_TK_NO_ERROR) {
        out_err = "ProFeatureInit failed for joint component id " + std::to_string(leaf_comp_id);
        return false;
    }
    ProName fn = {};
    if (ProModelitemNameGet(&out_comp, fn) == PRO_TK_NO_ERROR && fn[0])
        out_inst_name = inst.find('/') != std::string::npos ? inst : utf8(fn);
    else
        out_inst_name = inst.empty() ? ("COMP#" + std::to_string(leaf_comp_id)) : inst;
    return true;
}

// RAII guard for Creo ProKinDragStart / ProKinDragStop + temporary window lifecycle.
struct ScopedKinDrag {
    int win_id = -1;
    int prev_win = -1;
    bool created_win = false;
    bool started = false;

    bool begin(ProMdl asm_mdl, std::string &out_err) {
        ProWindowCurrentGet(&prev_win);
        prev_win = asm_detail::find_non_drawing_window(prev_win);
        bool used_bare = false;
        if (ProMdlWindowGet(asm_mdl, &win_id) != PRO_TK_NO_ERROR || win_id < 0) {
            asm_detail::prune_excess_windows_before_create(prev_win);
            ProMdlName mn = {};
            ProMdlType mt = PRO_MDL_ASSEMBLY;
            ProMdlMdlnameGet(asm_mdl, mn);
            ProMdlTypeGet(asm_mdl, &mt);
            ProError werr = ProBarewindowMdlnameCreate(mn, static_cast<ProType>(mt), &win_id);
            if (werr == PRO_TK_NO_ERROR && win_id >= 0) {
                used_bare = true;
            } else {
                win_id = -1;
                werr = ProObjectwindowMdlnameCreate(mn, static_cast<ProType>(mt), &win_id);
            }
            if (werr != PRO_TK_NO_ERROR || win_id < 0) {
                out_err = "Snapshot requires a GUI session window (ProBarewindow/ProObjectwindow=" +
                          std::to_string(static_cast<int>(werr)) + ").";
                return false;
            }
            created_win = (win_id != prev_win);
            ProWindowCurrentSet(win_id);
            ProMdlDisplay(asm_mdl);
        } else {
            created_win = false;
            ProWindowCurrentSet(win_id);
        }

        ProError derr = ProKinDragStart();
        if (derr != PRO_TK_NO_ERROR && derr != PRO_TK_CHECKOUT_CONFLICT && used_bare && created_win) {
            // Automatic fallback if ProKinDragStart requires a full object window (still no async ProWindowActivate).
            const int bare_id = win_id;
            if (prev_win >= 0 && prev_win != bare_id)
                ProWindowCurrentSet(prev_win);
            asm_detail::safe_delete_window(bare_id, prev_win);
            win_id = -1;
            created_win = false;

            ProMdlName mn = {};
            ProMdlType mt = PRO_MDL_ASSEMBLY;
            ProMdlMdlnameGet(asm_mdl, mn);
            ProMdlTypeGet(asm_mdl, &mt);
            ProError werr = ProObjectwindowMdlnameCreate(mn, static_cast<ProType>(mt), &win_id);
            if (werr == PRO_TK_NO_ERROR && win_id >= 0) {
                created_win = (win_id != prev_win);
                ProWindowCurrentSet(win_id);
                ProMdlDisplay(asm_mdl);
                derr = ProKinDragStart();
            }
        }
        if (derr != PRO_TK_NO_ERROR && derr != PRO_TK_CHECKOUT_CONFLICT) {
            out_err = "ProKinDragStart failed (ProError=" + std::to_string(static_cast<int>(derr)) +
                      ").";
            cleanup();
            return false;
        }
        started = true;
        return true;
    }

    void cleanup() {
        if (started) {
            ProKinDragStop();
            started = false;
        }
        const int closed_id = win_id;
        const int restore_win = prev_win;
        const bool should_del = (created_win && closed_id >= 0 && closed_id != restore_win);
        if (restore_win >= 0 && restore_win != closed_id) {
            ProWindowCurrentSet(restore_win);
        }
        if (should_del) {
            asm_detail::safe_delete_window(closed_id, restore_win);
        }
        win_id = -1;
        prev_win = -1;
        created_win = false;
    }

    ~ScopedKinDrag() {
        cleanup();
    }
};

J list_snapshots_in_drag() {
    J out = J::array();
    ProName *names = nullptr;
    ProAsmcomppath *paths = nullptr;
    if (ProKinDragSnapshotsNamesGet(&names, &paths) == PRO_TK_NO_ERROR && names) {
        int n = 0;
        ProArraySizeGet(reinterpret_cast<ProArray>(names), &n);
        for (int i = 0; i < n; ++i)
            out.push_back(utf8(names[i]));
        ProArrayFree(reinterpret_cast<ProArray *>(&names));
        if (paths)
            ProArrayFree(reinterpret_cast<ProArray *>(&paths));
    }
    return out;
}

} // namespace

// ============================================================================
// Apply Pin / Slider / Cylinder / Ball / Planar Kinematic Joint via PRO_E_COMPONENT_SETS + JAS
// ============================================================================
ProError apply_kinematic_joint(DaemonSessionState &session, ProSolid asm_solid, ProMdl child_mdl,
                               ProAsmcomp &comp, const J &joint_spec, double mm_scale,
                               const std::map<std::string, std::vector<int>> &alias_paths,
                               std::string &out_err) {
    const std::string jtype = to_upper_ascii(joint_spec.value("type", "pin"));
    const bool is_pin = (jtype == "PIN");
    const bool is_slider = (jtype == "SLIDER");
    const bool is_cylinder = (jtype == "CYLINDER" || jtype == "CYLINDRICAL");
    const bool is_ball = (jtype == "BALL");
    const bool is_planar = (jtype == "PLANAR");
    if (!is_pin && !is_slider && !is_cylinder && !is_ball && !is_planar) {
        out_err = "Unsupported kinematic joint type: " + jtype +
                  " (expected 'pin', 'slider', 'cylinder', 'ball', or 'planar').";
        return PRO_TK_BAD_INPUTS;
    }

    std::vector<int> comp_path = {comp.id};

    // Helper: emit a single JAS_SET entry under `jas_sets`
    auto emit_jas_set = [&](ProElement jas_sets, ProAxiszerotype ztype, ProSelection z_asm,
                            ProSelection z_comp, double val_scale, double zero_off, double init_v,
                            const J &min_j, const J &max_j) {
        if (!z_asm || !z_comp)
            return;
        ProElement jas = k_elem(jas_sets, PRO_E_COMPONENT_JAS_SET);
        k_int(jas, PRO_E_COMPONENT_JAS_ZERO_TYPE, ztype);
        ProElement jrefs = k_elem(jas, PRO_E_COMPONENT_JAS_REFS);
        k_sel(jrefs, PRO_E_COMPONENT_JAS_ORANGE_REF, z_comp);
        k_sel(jrefs, PRO_E_COMPONENT_JAS_GREEN_REF, z_asm);
        k_double(jrefs, PRO_E_COMPONENT_JAS_0_OFFSET_VAL, zero_off * val_scale);
        ProElement rgrp = k_elem(jas, PRO_E_COMPONENT_JAS_REGEN_VALUE_GROUP);
        k_bool(rgrp, PRO_E_COMPONENT_JAS_REGEN_VALUE_FLAG, true);
        k_double(rgrp, PRO_E_COMPONENT_JAS_REGEN_VALUE, init_v * val_scale);
        if (min_j.is_number()) {
            ProElement min_l = k_elem(jas, PRO_E_COMPONENT_JAS_MIN_LIMIT);
            k_bool(min_l, PRO_E_COMPONENT_JAS_MIN_LIMIT_FLAG, true);
            k_double(min_l, PRO_E_COMPONENT_JAS_MIN_LIMIT_VAL, min_j.get<double>() * val_scale);
        }
        if (max_j.is_number()) {
            ProElement max_l = k_elem(jas, PRO_E_COMPONENT_JAS_MAX_LIMIT);
            k_bool(max_l, PRO_E_COMPONENT_JAS_MAX_LIMIT_FLAG, true);
            k_double(max_l, PRO_E_COMPONENT_JAS_MAX_LIMIT_VAL, max_j.get<double>() * val_scale);
        }
    };

    // Helper: redefine component tree cleanly
    auto finalize_joint_tree = [&](ProElement tree) -> ProError {
        ProFeatureCreateOptions *opts = nullptr;
        ProArrayAlloc(1, sizeof(ProFeatureCreateOptions), 1, reinterpret_cast<ProArray *>(&opts));
        opts[0] = PRO_FEAT_CR_NO_OPTS;
        ProErrorlist elist = {};
        ProError rerr =
            ProFeatureWithoptionsRedefine(nullptr, &comp, tree, opts, PRO_REGEN_NO_FLAGS, &elist);
        ProArrayFree(reinterpret_cast<ProArray *>(&opts));
        ProFeatureElemtreeFree(&comp, tree);
        if (rerr != PRO_TK_NO_ERROR) {
            out_err = "Failed to redefine component as " + jtype + " joint (ProError=" +
                      std::to_string(static_cast<int>(rerr)) + ").";
            return rerr;
        }
        ProAsmcompRegenerate(&comp, PRO_B_FALSE);
        return PRO_TK_NO_ERROR;
    };

    // ------------------------------------------------------------------------
    // Branch A: BALL joint (PRO_ASM_SET_TYPE_BALL: 1 point/csys-origin alignment)
    // ------------------------------------------------------------------------
    if (is_ball) {
        J p_aref = joint_spec.contains("point_asm_ref") ? joint_spec["point_asm_ref"]
                   : joint_spec.contains("axis_asm_ref") ? joint_spec["axis_asm_ref"]
                                                         : J{{"kind", "csys"}};
        J p_cref = joint_spec.contains("point_comp_ref") ? joint_spec["point_comp_ref"]
                   : joint_spec.contains("axis_comp_ref") ? joint_spec["axis_comp_ref"]
                                                          : J{{"kind", "csys"}};
        ProMdl p_asm_mdl = asm_solid;
        std::vector<int> p_asm_path;
        const char *ac_key = joint_spec.contains("point_asm_comp") ? "point_asm_comp"
                             : joint_spec.contains("axis_asm_comp") ? "axis_asm_comp"
                                                                    : nullptr;
        if (ac_key && !joint_spec[ac_key].is_null()) {
            J wrap = {{"asm_comp", joint_spec[ac_key]}};
            if (!resolve_asm_component_target(asm_solid, wrap, alias_paths, p_asm_mdl, p_asm_path,
                                              out_err))
                return PRO_TK_E_NOT_FOUND;
        }
        ProSelection p_asm_sel = nullptr, p_comp_sel = nullptr;
        ProDatumside s1 = PRO_DATUM_SIDE_NONE, s2 = PRO_DATUM_SIDE_NONE;
        ProError err = resolve_joint_ref(session, asm_solid, p_asm_mdl, p_asm_path, p_aref,
                                         p_asm_sel, s1, out_err);
        if (err == PRO_TK_NO_ERROR)
            err = resolve_joint_ref(session, asm_solid, child_mdl, comp_path, p_cref, p_comp_sel,
                                    s2, out_err);
        if (err != PRO_TK_NO_ERROR) {
            if (p_asm_sel) ProSelectionFree(&p_asm_sel);
            if (p_comp_sel) ProSelectionFree(&p_comp_sel);
            return err;
        }

        ProElement tree = nullptr;
        err = ProFeatureElemtreeExtract(&comp, nullptr, PRO_FEAT_EXTRACT_NO_OPTS, &tree);
        if (err != PRO_TK_NO_ERROR || !tree) {
            ProSelectionFree(&p_asm_sel);
            ProSelectionFree(&p_comp_sel);
            out_err = "ProFeatureElemtreeExtract failed for BALL joint.";
            return err == PRO_TK_NO_ERROR ? PRO_TK_GENERAL_ERROR : err;
        }
        ProElement sets = find_elem_recursive(tree, PRO_E_COMPONENT_SETS);
        if (!sets)
            sets = k_elem(tree, PRO_E_COMPONENT_SETS);
        const int set_id = 0;
        ProElement set = k_elem(sets, PRO_E_COMPONENT_SET);
        k_int(set, PRO_E_COMPONENT_SET_ID, set_id);
        k_int(set, PRO_E_COMPONENT_SET_TYPE, PRO_ASM_SET_TYPE_BALL);
        k_wstring(set, PRO_E_COMPONENT_SET_NAME, L"BALL_SET_1");
        k_int(set, PRO_E_COMPONENT_SET_MISC_ATTR, PRO_ASM_ENABLE_COMP_SET);

        ProElement constrs = find_elem_recursive(tree, PRO_E_COMPONENT_CONSTRAINTS);
        if (!constrs)
            constrs = k_elem(tree, PRO_E_COMPONENT_CONSTRAINTS);
        ProModelitem ami = {}, cmi = {};
        ProSelectionModelitemGet(p_asm_sel, &ami);
        ProSelectionModelitemGet(p_comp_sel, &cmi);
        const ProAsmcompConstrType ctype =
            (ami.type == PRO_CSYS && cmi.type == PRO_CSYS) ? PRO_ASM_CSYS_PNT : PRO_ASM_ALIGN;
        ProElement c0 = k_elem(constrs, PRO_E_COMPONENT_CONSTRAINT);
        k_int(c0, PRO_E_COMPONENT_CONSTR_TYPE, ctype);
        k_sel(c0, PRO_E_COMPONENT_COMP_CONSTR_REF, p_comp_sel);
        k_sel(c0, PRO_E_COMPONENT_ASSEM_CONSTR_REF, p_asm_sel);
        k_int(c0, PRO_E_COMPONENT_CONSTR_SET_ID, set_id);

        ProSelectionFree(&p_asm_sel);
        ProSelectionFree(&p_comp_sel);
        return finalize_joint_tree(tree);
    }

    // ------------------------------------------------------------------------
    // Branch B: PLANAR joint (PRO_ASM_SET_TYPE_PLANAR: 1 plane mate/align)
    // ------------------------------------------------------------------------
    if (is_planar) {
        J pl_aref = joint_spec.contains("plane_asm_ref") ? joint_spec["plane_asm_ref"]
                    : joint_spec.contains("trans_asm_ref") ? joint_spec["trans_asm_ref"]
                                                           : J{{"kind", "datum_plane"}, {"axis", "z"}};
        J pl_cref = joint_spec.contains("plane_comp_ref") ? joint_spec["plane_comp_ref"]
                    : joint_spec.contains("trans_comp_ref") ? joint_spec["trans_comp_ref"]
                                                            : J{{"kind", "datum_plane"}, {"axis", "z"}};
        ProMdl pl_asm_mdl = asm_solid;
        std::vector<int> pl_asm_path;
        const char *ac_key = joint_spec.contains("plane_asm_comp") ? "plane_asm_comp"
                             : joint_spec.contains("trans_asm_comp") ? "trans_asm_comp"
                                                                     : nullptr;
        if (ac_key && !joint_spec[ac_key].is_null()) {
            J wrap = {{"asm_comp", joint_spec[ac_key]}};
            if (!resolve_asm_component_target(asm_solid, wrap, alias_paths, pl_asm_mdl, pl_asm_path,
                                              out_err))
                return PRO_TK_E_NOT_FOUND;
        }
        ProSelection pl_asm_sel = nullptr, pl_comp_sel = nullptr;
        ProDatumside s1 = PRO_DATUM_SIDE_YELLOW, s2 = PRO_DATUM_SIDE_YELLOW;
        ProError err = resolve_joint_ref(session, asm_solid, pl_asm_mdl, pl_asm_path, pl_aref,
                                         pl_asm_sel, s1, out_err);
        if (err == PRO_TK_NO_ERROR)
            err = resolve_joint_ref(session, asm_solid, child_mdl, comp_path, pl_cref, pl_comp_sel,
                                    s2, out_err);
        if (err != PRO_TK_NO_ERROR) {
            if (pl_asm_sel) ProSelectionFree(&pl_asm_sel);
            if (pl_comp_sel) ProSelectionFree(&pl_comp_sel);
            return err;
        }

        ProElement tree = nullptr;
        err = ProFeatureElemtreeExtract(&comp, nullptr, PRO_FEAT_EXTRACT_NO_OPTS, &tree);
        if (err != PRO_TK_NO_ERROR || !tree) {
            ProSelectionFree(&pl_asm_sel);
            ProSelectionFree(&pl_comp_sel);
            out_err = "ProFeatureElemtreeExtract failed for PLANAR joint.";
            return err == PRO_TK_NO_ERROR ? PRO_TK_GENERAL_ERROR : err;
        }
        ProElement sets = find_elem_recursive(tree, PRO_E_COMPONENT_SETS);
        if (!sets)
            sets = k_elem(tree, PRO_E_COMPONENT_SETS);
        const int set_id = 0;
        ProElement set = k_elem(sets, PRO_E_COMPONENT_SET);
        k_int(set, PRO_E_COMPONENT_SET_ID, set_id);
        k_int(set, PRO_E_COMPONENT_SET_TYPE, PRO_ASM_SET_TYPE_PLANAR);
        k_wstring(set, PRO_E_COMPONENT_SET_NAME, L"PLANAR_SET_1");
        k_int(set, PRO_E_COMPONENT_SET_MISC_ATTR, PRO_ASM_ENABLE_COMP_SET);

        ProElement constrs = find_elem_recursive(tree, PRO_E_COMPONENT_CONSTRAINTS);
        if (!constrs)
            constrs = k_elem(tree, PRO_E_COMPONENT_CONSTRAINTS);
        const double off_mm = joint_spec.value("offset_mm", joint_spec.value("trans_offset_mm", 0.0));
        const bool has_off = std::fabs(off_mm) > 1e-6;
        std::string pmode = to_upper_ascii(joint_spec.value("plane_mode", "mate"));
        ProAsmcompConstrType ctype =
            (pmode == "ALIGN") ? (has_off ? PRO_ASM_ALIGN_OFF : PRO_ASM_ALIGN)
                               : (has_off ? PRO_ASM_MATE_OFF : PRO_ASM_MATE);
        ProElement c0 = k_elem(constrs, PRO_E_COMPONENT_CONSTRAINT);
        k_int(c0, PRO_E_COMPONENT_CONSTR_TYPE, ctype);
        k_sel(c0, PRO_E_COMPONENT_COMP_CONSTR_REF, pl_comp_sel);
        k_sel(c0, PRO_E_COMPONENT_ASSEM_CONSTR_REF, pl_asm_sel);
        if (has_off)
            k_double(c0, PRO_E_COMPONENT_CONSTR_REF_OFFSET, off_mm / mm_scale);
        k_int(c0, PRO_E_COMPONENT_ASSM_ORIENT,
              s1 == PRO_DATUM_SIDE_RED ? PRO_ASM_FLIPPED : PRO_ASM_NOT_FLIPPED);
        k_int(c0, PRO_E_COMPONENT_COMP_ORIENT,
              s2 == PRO_DATUM_SIDE_RED ? PRO_ASM_FLIPPED : PRO_ASM_NOT_FLIPPED);
        k_int(c0, PRO_E_COMPONENT_CONSTR_SET_ID, set_id);

        ProSelectionFree(&pl_asm_sel);
        ProSelectionFree(&pl_comp_sel);
        return finalize_joint_tree(tree);
    }

    // ------------------------------------------------------------------------
    // Branch C: PIN / SLIDER / CYLINDER (all require axis alignment; PIN & SLIDER also require trans)
    // ------------------------------------------------------------------------
    if (!joint_spec.contains("axis_asm_ref") || !joint_spec.contains("axis_comp_ref")) {
        out_err = "Kinematic joint requires both 'axis_asm_ref' and 'axis_comp_ref'.";
        return PRO_TK_BAD_INPUTS;
    }
    if ((is_pin || is_slider) &&
        (!joint_spec.contains("trans_asm_ref") || !joint_spec.contains("trans_comp_ref"))) {
        out_err = "Pin/Slider kinematic joint requires both 'trans_asm_ref' and 'trans_comp_ref'.";
        return PRO_TK_BAD_INPUTS;
    }

    // 1. Resolve axis alignment pair (constraint 0)
    ProMdl axis_asm_mdl = asm_solid;
    std::vector<int> axis_asm_path;
    if (joint_spec.contains("axis_asm_comp") && !joint_spec["axis_asm_comp"].is_null()) {
        J wrap = {{"asm_comp", joint_spec["axis_asm_comp"]}};
        if (!resolve_asm_component_target(asm_solid, wrap, alias_paths, axis_asm_mdl,
                                          axis_asm_path, out_err))
            return PRO_TK_E_NOT_FOUND;
    }
    ProSelection axis_asm_sel = nullptr, axis_comp_sel = nullptr;
    ProDatumside axis_asm_side = PRO_DATUM_SIDE_NONE, axis_comp_side = PRO_DATUM_SIDE_NONE;

    ProError err = resolve_joint_ref(session, asm_solid, axis_asm_mdl, axis_asm_path,
                                     joint_spec["axis_asm_ref"], axis_asm_sel, axis_asm_side,
                                     out_err);
    if (err == PRO_TK_NO_ERROR) {
        err = resolve_joint_ref(session, asm_solid, child_mdl, comp_path,
                                joint_spec["axis_comp_ref"], axis_comp_sel, axis_comp_side,
                                out_err);
    }

    // 2. Resolve translation/orientation pair (constraint 1, PIN & SLIDER only)
    ProSelection trans_asm_sel = nullptr, trans_comp_sel = nullptr;
    ProDatumside trans_asm_side = PRO_DATUM_SIDE_YELLOW, trans_comp_side = PRO_DATUM_SIDE_YELLOW;
    if (err == PRO_TK_NO_ERROR && (is_pin || is_slider)) {
        ProMdl trans_asm_mdl = asm_solid;
        std::vector<int> trans_asm_path;
        if (joint_spec.contains("trans_asm_comp") && !joint_spec["trans_asm_comp"].is_null()) {
            J wrap = {{"asm_comp", joint_spec["trans_asm_comp"]}};
            if (!resolve_asm_component_target(asm_solid, wrap, alias_paths, trans_asm_mdl,
                                              trans_asm_path, out_err))
                err = PRO_TK_E_NOT_FOUND;
        } else if (!axis_asm_path.empty()) {
            trans_asm_mdl = axis_asm_mdl;
            trans_asm_path = axis_asm_path;
        }
        if (err == PRO_TK_NO_ERROR)
            err = resolve_joint_ref(session, asm_solid, trans_asm_mdl, trans_asm_path,
                                    joint_spec["trans_asm_ref"], trans_asm_sel, trans_asm_side,
                                    out_err);
        if (err == PRO_TK_NO_ERROR)
            err = resolve_joint_ref(session, asm_solid, child_mdl, comp_path,
                                    joint_spec["trans_comp_ref"], trans_comp_sel, trans_comp_side,
                                    out_err);
    }

    // 3. Resolve JAS zero-reference planes (rot & trans for cylinder; single for pin/slider)
    ProSelection z_rot_asm = nullptr, z_rot_comp = nullptr;
    ProSelection z_tr_asm = nullptr, z_tr_comp = nullptr;
    if (err == PRO_TK_NO_ERROR) {
        double adir[3] = {0.0, 0.0, 1.0};
        if (!get_axis_direction(axis_asm_sel, adir))
            get_axis_direction(axis_comp_sel, adir);

        auto resolve_zero_pair = [&](const char *ak, const char *ck, bool for_rot,
                                     ProSelection &out_a, ProSelection &out_c) {
            std::string def_ax = pick_default_zero_plane_axis(adir, for_rot);
            bool has_a = joint_spec.contains(ak) && !joint_spec[ak].is_null();
            bool has_c = joint_spec.contains(ck) && !joint_spec[ck].is_null();
            if (!has_a && joint_spec.contains("zero_asm_ref") && !joint_spec["zero_asm_ref"].is_null() &&
                !is_cylinder) {
                has_a = true;
                ak = "zero_asm_ref";
            }
            if (!has_c && joint_spec.contains("zero_comp_ref") && !joint_spec["zero_comp_ref"].is_null() &&
                !is_cylinder) {
                has_c = true;
                ck = "zero_comp_ref";
            }
            J za = has_a ? joint_spec[ak] : J{{"kind", "datum_plane"}, {"axis", def_ax}};
            J zc = has_c ? joint_spec[ck] : J{{"kind", "datum_plane"}, {"axis", def_ax}};
            ProMdl z_mdl = asm_solid;
            std::vector<int> z_path;
            if (joint_spec.contains("zero_asm_comp") && !joint_spec["zero_asm_comp"].is_null()) {
                J wrap = {{"asm_comp", joint_spec["zero_asm_comp"]}};
                resolve_asm_component_target(asm_solid, wrap, alias_paths, z_mdl, z_path, out_err);
            } else if (!axis_asm_path.empty() && has_a) {
                z_mdl = axis_asm_mdl;
                z_path = axis_asm_path;
            }
            ProDatumside s1 = PRO_DATUM_SIDE_NONE, s2 = PRO_DATUM_SIDE_NONE;
            std::string tmp_e;
            resolve_joint_ref(session, asm_solid, z_mdl, z_path, za, out_a, s1, tmp_e);
            resolve_joint_ref(session, asm_solid, child_mdl, comp_path, zc, out_c, s2, tmp_e);
        };

        if (is_pin || is_cylinder)
            resolve_zero_pair("zero_rot_asm_ref", "zero_rot_comp_ref", true, z_rot_asm, z_rot_comp);
        if (is_slider || is_cylinder)
            resolve_zero_pair("zero_trans_asm_ref", "zero_trans_comp_ref", false, z_tr_asm, z_tr_comp);
    }

    auto free_all_sels = [&]() {
        if (axis_asm_sel) ProSelectionFree(&axis_asm_sel);
        if (axis_comp_sel) ProSelectionFree(&axis_comp_sel);
        if (trans_asm_sel) ProSelectionFree(&trans_asm_sel);
        if (trans_comp_sel) ProSelectionFree(&trans_comp_sel);
        if (z_rot_asm) ProSelectionFree(&z_rot_asm);
        if (z_rot_comp) ProSelectionFree(&z_rot_comp);
        if (z_tr_asm) ProSelectionFree(&z_tr_asm);
        if (z_tr_comp) ProSelectionFree(&z_tr_comp);
    };

    if (err != PRO_TK_NO_ERROR) {
        free_all_sels();
        return err;
    }

    ProElement tree = nullptr;
    err = ProFeatureElemtreeExtract(&comp, nullptr, PRO_FEAT_EXTRACT_NO_OPTS, &tree);
    if (err != PRO_TK_NO_ERROR || !tree) {
        free_all_sels();
        out_err = "ProFeatureElemtreeExtract failed for kinematic joint setup.";
        return err == PRO_TK_NO_ERROR ? PRO_TK_GENERAL_ERROR : err;
    }

    ProElement sets = find_elem_recursive(tree, PRO_E_COMPONENT_SETS);
    if (!sets)
        sets = k_elem(tree, PRO_E_COMPONENT_SETS);
    const int set_id = 0;
    ProElement set = k_elem(sets, PRO_E_COMPONENT_SET);
    k_int(set, PRO_E_COMPONENT_SET_ID, set_id);
    k_int(set, PRO_E_COMPONENT_SET_TYPE,
          is_cylinder ? PRO_ASM_SET_TYPE_CYLINDRICAL
                      : (is_pin ? PRO_ASM_SET_TYPE_PIN : PRO_ASM_SET_TYPE_SLIDER));
    k_wstring(set, PRO_E_COMPONENT_SET_NAME,
              is_cylinder ? L"CYLINDER_SET_1" : (is_pin ? L"PIN_SET_1" : L"SLIDER_SET_1"));
    k_int(set, PRO_E_COMPONENT_SET_MISC_ATTR, PRO_ASM_ENABLE_COMP_SET);

    if ((z_rot_asm && z_rot_comp) || (z_tr_asm && z_tr_comp)) {
        ProElement jas_sets = k_elem(set, PRO_E_COMPONENT_JAS_SETS);
        if ((is_pin || is_cylinder) && z_rot_asm && z_rot_comp) {
            double init_a = joint_spec.value("initial_angle", joint_spec.value("initial_value", 0.0));
            J min_a = joint_spec.contains("min_angle") ? joint_spec["min_angle"]
                      : (is_pin && joint_spec.contains("min_limit") ? joint_spec["min_limit"] : J(nullptr));
            J max_a = joint_spec.contains("max_angle") ? joint_spec["max_angle"]
                      : (is_pin && joint_spec.contains("max_limit") ? joint_spec["max_limit"] : J(nullptr));
            emit_jas_set(jas_sets, PRO_AXIS_ZERO_ROTATION1, z_rot_asm, z_rot_comp, 1.0,
                         joint_spec.value("zero_offset", 0.0), init_a, min_a, max_a);
        }
        if ((is_slider || is_cylinder) && z_tr_asm && z_tr_comp) {
            double init_t = joint_spec.value("initial_translation",
                                             is_slider ? joint_spec.value("initial_value", 0.0) : 0.0);
            J min_t = joint_spec.contains("min_translation") ? joint_spec["min_translation"]
                      : (is_slider && joint_spec.contains("min_limit") ? joint_spec["min_limit"] : J(nullptr));
            J max_t = joint_spec.contains("max_translation") ? joint_spec["max_translation"]
                      : (is_slider && joint_spec.contains("max_limit") ? joint_spec["max_limit"] : J(nullptr));
            emit_jas_set(jas_sets, PRO_AXIS_ZERO_TRANSLATE1, z_tr_asm, z_tr_comp, 1.0 / mm_scale,
                         joint_spec.value("zero_trans_offset", is_slider ? joint_spec.value("zero_offset", 0.0) : 0.0),
                         init_t, min_t, max_t);
        }
    }

    ProElement constrs = find_elem_recursive(tree, PRO_E_COMPONENT_CONSTRAINTS);
    if (!constrs)
        constrs = k_elem(tree, PRO_E_COMPONENT_CONSTRAINTS);

    // Constraint 0: Axis alignment
    {
        ProModelitem ami = {}, cmi = {};
        ProSelectionModelitemGet(axis_asm_sel, &ami);
        ProSelectionModelitemGet(axis_comp_sel, &cmi);
        const bool both_srf = (ami.type == PRO_SURFACE && cmi.type == PRO_SURFACE);
        ProElement c0 = k_elem(constrs, PRO_E_COMPONENT_CONSTRAINT);
        k_int(c0, PRO_E_COMPONENT_CONSTR_TYPE, both_srf ? PRO_ASM_INSERT : PRO_ASM_ALIGN);
        k_sel(c0, PRO_E_COMPONENT_COMP_CONSTR_REF, axis_comp_sel);
        k_sel(c0, PRO_E_COMPONENT_ASSEM_CONSTR_REF, axis_asm_sel);
        k_int(c0, PRO_E_COMPONENT_CONSTR_SET_ID, set_id);
    }

    // Constraint 1: Pin axial translation OR Slider anti-rotation (Cylinder stays 2-DOF free!)
    if (is_pin || is_slider) {
        const double trans_off_mm = joint_spec.value("trans_offset_mm", 0.0);
        const bool has_off = std::fabs(trans_off_mm) > 1e-6;
        std::string tmode = to_upper_ascii(joint_spec.value("trans_mode", "align"));
        ProAsmcompConstrType ctype = PRO_ASM_ALIGN;
        if (is_slider && tmode == "ORIENT") {
            ctype = PRO_ASM_ORIENT;
        } else if (tmode == "MATE") {
            ctype = has_off ? PRO_ASM_MATE_OFF : PRO_ASM_MATE;
        } else {
            ctype = has_off ? PRO_ASM_ALIGN_OFF : PRO_ASM_ALIGN;
        }
        ProElement c1 = k_elem(constrs, PRO_E_COMPONENT_CONSTRAINT);
        k_int(c1, PRO_E_COMPONENT_CONSTR_TYPE, ctype);
        k_sel(c1, PRO_E_COMPONENT_COMP_CONSTR_REF, trans_comp_sel);
        k_sel(c1, PRO_E_COMPONENT_ASSEM_CONSTR_REF, trans_asm_sel);
        if (has_off && ctype != PRO_ASM_ORIENT)
            k_double(c1, PRO_E_COMPONENT_CONSTR_REF_OFFSET, trans_off_mm / mm_scale);
        k_int(c1, PRO_E_COMPONENT_ASSM_ORIENT,
              trans_asm_side == PRO_DATUM_SIDE_RED ? PRO_ASM_FLIPPED : PRO_ASM_NOT_FLIPPED);
        k_int(c1, PRO_E_COMPONENT_COMP_ORIENT,
              trans_comp_side == PRO_DATUM_SIDE_RED ? PRO_ASM_FLIPPED : PRO_ASM_NOT_FLIPPED);
        k_int(c1, PRO_E_COMPONENT_CONSTR_SET_ID, set_id);
    }

    free_all_sels();
    return finalize_joint_tree(tree);
}

// ============================================================================
// Snapshot Action (create / update / apply / delete / list) via ProKinDrag.h
// ============================================================================
bool execute_snapshot_action(ProMdl asm_mdl, const J &act, double mm_scale,
                             const std::map<std::string, std::vector<int>> &alias_paths,
                             J &out_snapshot_names, std::string &out_err) {
    const ProSolid asm_solid = static_cast<ProSolid>(asm_mdl);
    const std::string sop = to_upper_ascii(act.value("op", "create"));
    const std::string sname = act.value("name", "");

    // Optional joint_values applied BEFORE taking a snapshot (dual-mode positioning!)
    if ((sop == "CREATE" || sop == "UPDATE") && act.contains("joint_values") &&
        act["joint_values"].is_array()) {
        for (const auto &jv : act["joint_values"]) {
            if (!jv.is_object() || !jv.contains("value") || !jv["value"].is_number())
                continue;
            ProSolid owner_solid = asm_solid;
            ProAsmcomp jcomp = {};
            std::string jname;
            if (!resolve_joint_comp(asm_solid, jv, alias_paths, owner_solid, jcomp, jname, out_err))
                return false;
            std::string jtype = "pin";
            double cur_v = 0.0;
            bool has_v = false;
            JointSavedLimits jbase;
            if (!read_joint_state(owner_solid, jcomp, mm_scale, jtype, cur_v, has_v, out_err,
                                  &jbase))
                return false;
            if (!set_joint_regen_value(asm_solid, owner_solid, jcomp, jv["value"].get<double>(),
                                       jtype, mm_scale, out_err, &jbase, false))
                return false;
        }
    }

    ScopedKinDrag kd;
    if (!kd.begin(asm_mdl, out_err))
        return false;

    if (sop == "LIST") {
        out_snapshot_names = list_snapshots_in_drag();
        return true;
    }
    if (sname.empty()) {
        out_err = "Snapshot action '" + sop + "' requires non-empty 'name'.";
        return false;
    }
    std::wstring wn = wide(sname);
    if (wn.size() >= PRO_NAME_SIZE)
        wn = wn.substr(0, PRO_NAME_SIZE - 1);
    ProName pn = {};
    wcscpy_s(pn, PRO_NAME_SIZE, wn.c_str());

    if (sop == "CREATE" || sop == "UPDATE") {
        ProError err = (sop == "CREATE") ? ProSnapshotCreate(pn) : ProSnapshotUpdate(pn);
        if (sop == "CREATE" && err == PRO_TK_INVALID_NAME)
            err = ProSnapshotUpdate(pn);
        if (err != PRO_TK_NO_ERROR && err != PRO_TK_INVALID_ITEM) {
            out_err = "ProSnapshot" + std::string(sop == "CREATE" ? "Create" : "Update") +
                      " failed for '" + sname + "' (ProError=" +
                      std::to_string(static_cast<int>(err)) + ").";
            return false;
        }
    } else if (sop == "APPLY") {
        ProError e1 = ProKinDragEnvironmentSet(pn, nullptr, PRO_KIN_BODY_DRAG, nullptr);
        if (e1 != PRO_TK_NO_ERROR && e1 != PRO_TK_OUTDATED && e1 != PRO_TK_INCOMPLETE &&
            e1 != PRO_TK_CHECK_OMITTED) {
            out_err = "ProKinDragEnvironmentSet failed for snapshot '" + sname + "' (ProError=" +
                      std::to_string(static_cast<int>(e1)) + ").";
            return false;
        }
        ProError e2 = ProSnapshotApply();
        if (e2 != PRO_TK_NO_ERROR && e2 != PRO_TK_OUTDATED && e2 != PRO_TK_INCOMPLETE) {
            out_err = "ProSnapshotApply failed for '" + sname + "' (ProError=" +
                      std::to_string(static_cast<int>(e2)) + ").";
            return false;
        }
        ProKinDragReconnect();
    } else if (sop == "DELETE") {
        ProError err = ProSnapshotDelete(pn, nullptr);
        if (err != PRO_TK_NO_ERROR && err != PRO_TK_E_NOT_FOUND) {
            out_err = "ProSnapshotDelete failed for '" + sname + "' (ProError=" +
                      std::to_string(static_cast<int>(err)) + ").";
            return false;
        }
    } else {
        out_err = "Unsupported snapshot op: " + sop;
        return false;
    }

    out_snapshot_names = list_snapshots_in_drag();
    return true;
}

// ============================================================================
// Discrete Kinematic Envelope Sweep (Pin / Slider JAS_REGEN_VALUE loop)
// ============================================================================
bool execute_kinematic_sweep(DaemonSessionState &session, ProMdl asm_mdl, double mm_scale,
                             const J &sweep_spec, const std::vector<AllowlistRule> &allow_rules,
                             const std::map<std::string, std::vector<int>> &alias_paths,
                             J &out_sweep_report, J &out_snapshots_created, std::string &out_err) {
    (void)session;
    const auto t0 = std::chrono::steady_clock::now();
    const ProSolid asm_solid = static_cast<ProSolid>(asm_mdl);

    ProSolid owner_solid = asm_solid;
    ProAsmcomp jcomp = {};
    std::string inst_name;
    if (!resolve_joint_comp(asm_solid, sweep_spec, alias_paths, owner_solid, jcomp, inst_name,
                            out_err))
        return false;

    std::string jtype = "pin";
    double orig_val = 0.0;
    bool has_orig = false;
    JointSavedLimits saved_limits;
    if (!read_joint_state(owner_solid, jcomp, mm_scale, jtype, orig_val, has_orig, out_err,
                          &saved_limits))
        return false;

    const double start_v = sweep_spec.value("start", 0.0);
    const double end_v = sweep_spec.value("end", jtype == "pin" ? 180.0 : 20.0);
    const double step_v = std::fabs(sweep_spec.value("step", jtype == "pin" ? 15.0 : 2.0));
    const bool restore_init = sweep_spec.value("restore_initial", true);
    const bool stop_on_first = sweep_spec.value("stop_on_first_collision", false);
    const bool do_clearance = sweep_spec.value("compute_clearance", true);

    if (step_v < 1e-4) {
        out_err = "kinematic_sweep.step must be > 0.";
        return false;
    }

    // Build deterministic sweep schedule (always includes end_v)
    std::vector<double> schedule;
    const double dir = (end_v >= start_v) ? 1.0 : -1.0;
    const int max_steps = 361;
    for (int i = 0; i < max_steps; ++i) {
        double v = start_v + dir * step_v * i;
        if ((dir > 0.0 && v >= end_v - 1e-6) || (dir < 0.0 && v <= end_v + 1e-6)) {
            schedule.push_back(end_v);
            break;
        }
        schedule.push_back(v);
    }
    if (schedule.empty())
        schedule.push_back(start_v);

    // Optional snapshot map: { "<value_str>": "<SNAPSHOT_NAME>" }
    std::vector<std::pair<double, std::string>> snap_targets;
    if (sweep_spec.contains("save_snapshots") && sweep_spec["save_snapshots"].is_object()) {
        for (auto it = sweep_spec["save_snapshots"].begin();
             it != sweep_spec["save_snapshots"].end(); ++it) {
            if (it.value().is_string()) {
                try {
                    snap_targets.push_back({std::stod(it.key()), it.value().get<std::string>()});
                } catch (...) {
                }
            }
        }
    }

    // Pre-collect leaves & immutable local part bounding boxes once before sweep loop (saves N*steps outline RPCs!)
    std::vector<LeafInstance> base_leaves;
    {
        std::map<std::string, int> bom_c;
        std::map<std::string, std::string> bom_t;
        std::map<std::string, std::vector<int>> tmp_alias;
        WalkCtx wctx{asm_solid, mm_scale, {}, &base_leaves, &bom_c, &bom_t, &tmp_alias};
        walk_assembly_recursive(wctx, asm_mdl, "");
    }
    struct LocalBox {
        Pro3dPnt box[2] = {};
        bool valid = false;
    };
    std::unordered_map<ProMdl, LocalBox> local_boxes;
    for (const auto &lf : base_leaves) {
        if (lf.mdl && local_boxes.find(lf.mdl) == local_boxes.end()) {
            LocalBox lb;
            lb.valid = compute_solid_geom_outline(lf.mdl, lb.box);
            local_boxes[lf.mdl] = lb;
        }
    }

    auto refresh_leaf_world_poses = [&](std::vector<LeafInstance> &leaves) {
        for (auto &lf : leaves) {
            ProIdTable id_tab = {};
            int depth = static_cast<int>(
                std::min<size_t>(lf.comp_id_path.size(), PRO_MAX_ASSEM_LEVEL));
            for (int k = 0; k < depth; ++k)
                id_tab[k] = lf.comp_id_path[static_cast<size_t>(k)];
            ProAsmcomppath cpath = {};
            set_identity_matrix(lf.world_trf);
            if (ProAsmcomppathInit(asm_solid, id_tab, depth, &cpath) == PRO_TK_NO_ERROR)
                ProAsmcomppathTrfGet(&cpath, PRO_B_TRUE, lf.world_trf);
            auto it = local_boxes.find(lf.mdl);
            if (it != local_boxes.end() && it->second.valid) {
                Aabb3 wb;
                for (int ix = 0; ix < 2; ++ix) {
                    for (int iy = 0; iy < 2; ++iy) {
                        for (int iz = 0; iz < 2; ++iz) {
                            ProVector lp = {it->second.box[ix][0], it->second.box[iy][1],
                                            it->second.box[iz][2]};
                            ProVector wp = {};
                            ProPntTrfEval(lp, lf.world_trf, wp);
                            wb.expand(wp[0] * mm_scale, wp[1] * mm_scale, wp[2] * mm_scale);
                        }
                    }
                }
                if (wb.valid()) {
                    for (int k = 0; k < 3; ++k) {
                        lf.world_bbox_min[k] = wb.lo[k];
                        lf.world_bbox_max[k] = wb.hi[k];
                    }
                    lf.bbox_valid = true;
                }
            }
        }
    };

    J steps_json = J::array();
    std::string overall_verdict = "PASS";
    double global_min_clr = 1e18;
    double global_min_clr_at = start_v;
    bool has_min_clr = false;
    bool has_first_coll = false;
    double first_coll_val = 0.0;
    J first_coll_pair = nullptr;
    double first_coll_vol = 0.0;

    // Bind assembly window ONCE outside the sweep loop so ProFitGlobalinterferenceCompute never
    // suffers window-context pollution after a prior v2_render call (zero per-step open/close churn!).
    ScopedAsmFitWindow sweep_fit_win;
    sweep_fit_win.ensure(asm_mdl);

    for (double val : schedule) {
        double actual_delta_deg = 0.0;
        if (!set_joint_regen_value(asm_solid, owner_solid, jcomp, val, jtype, mm_scale, out_err,
                                   &saved_limits, false, &actual_delta_deg)) {
            std::string dummy;
            double target_restore = (restore_init && has_orig) ? orig_val : val;
            set_joint_regen_value(asm_solid, owner_solid, jcomp, target_restore, jtype, mm_scale,
                                  dummy, &saved_limits, true);
            return false;
        }

        // Capture optional snapshot at this pose
        for (const auto &st : snap_targets) {
            if (std::fabs(st.first - val) <= std::max(1e-3, step_v * 0.05)) {
                J snap_act = {{"op", "create"}, {"name", st.second}};
                J snames;
                std::string serr;
                if (execute_snapshot_action(asm_mdl, snap_act, mm_scale, alias_paths, snames, serr))
                    out_snapshots_created.push_back(st.second);
            }
        }

        // Fast O(N) leaf world-transform & AABB refresh (zero per-step outline RPCs!)
        refresh_leaf_world_poses(base_leaves);

        J interf = J::object();
        J clrs = J::array();
        double step_min_clr = -1.0;
        evaluate_interference_and_clearance(asm_mdl, mm_scale, base_leaves, allow_rules, true,
                                            do_clearance, interf, clrs, step_min_clr);

        const std::string sv = interf.value("verdict", "PASS");
        const int failed_p = interf.value("failed_pairs", 0);
        const int allowed_p = interf.value("allowed_pairs", 0);
        double max_vol = 0.0;
        if (interf.contains("items") && interf["items"].is_array()) {
            for (const auto &it : interf["items"]) {
                double vmm = it.value("volume_mm3", 0.0);
                if (vmm > max_vol)
                    max_vol = vmm;
                if (!has_first_coll && it.value("status", "") == "FAIL") {
                    has_first_coll = true;
                    first_coll_val = val;
                    first_coll_pair =
                        J::array({it.value("instance_1", ""), it.value("instance_2", "")});
                    first_coll_vol = vmm;
                }
            }
        }

        if (sv == "FAIL") {
            overall_verdict = "FAIL";
        } else if (sv == "PASS_WITH_INTENT" && overall_verdict == "PASS") {
            overall_verdict = "PASS_WITH_INTENT";
        }

        if (step_min_clr >= 0.0 && step_min_clr < global_min_clr) {
            global_min_clr = step_min_clr;
            global_min_clr_at = val;
            has_min_clr = true;
        }

        J step_rec = {
            {"value", std::round(val * 1000.0) / 1000.0},
            {"actual_delta_deg", std::round(actual_delta_deg * 100.0) / 100.0},
            {"verdict", sv},
            {"failed_pairs", failed_p},
            {"allowed_pairs", allowed_p},
            {"max_interference_mm3", std::round(max_vol * 10000.0) / 10000.0},
            {"min_clearance_mm",
             step_min_clr >= 0.0 ? J(std::round(step_min_clr * 10000.0) / 10000.0) : J(nullptr)},
            {"collision_pairs", interf.contains("items") ? interf["items"] : J::array()},
        };
        steps_json.push_back(std::move(step_rec));

        if (stop_on_first && failed_p > 0)
            break;
    }

    double restored_val = schedule.back();
    {
        std::string rerr;
        double target_restore = (restore_init && has_orig) ? orig_val : schedule.back();
        if (set_joint_regen_value(asm_solid, owner_solid, jcomp, target_restore, jtype, mm_scale,
                                  rerr, &saved_limits, true)) {
            restored_val = target_restore;
        }
    }

    const long long elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                                  std::chrono::steady_clock::now() - t0)
                                  .count();

    out_sweep_report = {
        {"instance_name", inst_name},
        {"joint_type", jtype},
        {"unit", jtype == "slider" ? "mm" : "deg"},
        {"steps_evaluated", steps_json.size()},
        {"verdict", overall_verdict},
        {"min_clearance_mm",
         has_min_clr ? J(std::round(global_min_clr * 10000.0) / 10000.0) : J(nullptr)},
        {"min_clearance_at",
         has_min_clr ? J(std::round(global_min_clr_at * 1000.0) / 1000.0) : J(nullptr)},
        {"first_collision_value",
         has_first_coll ? J(std::round(first_coll_val * 1000.0) / 1000.0) : J(nullptr)},
        {"first_collision_pair", first_coll_pair},
        {"first_collision_volume_mm3",
         has_first_coll ? J(std::round(first_coll_vol * 10000.0) / 10000.0) : J(nullptr)},
        {"steps", std::move(steps_json)},
        {"restored_value", std::round(restored_val * 1000.0) / 1000.0},
        {"elapsed_ms", elapsed},
    };
    return true;
}

// ============================================================================
// Phase 3 Multi-Joint Coordinated Transform Sequence & Swept Envelope STL
// ============================================================================
namespace {

#pragma pack(push, 1)
struct EnvStlTri {
    float n[3];
    float v0[3];
    float v1[3];
    float v2[3];
    uint16_t attr;
};
#pragma pack(pop)
static_assert(sizeof(EnvStlTri) == 50, "Binary STL triangle must be 50 bytes");

struct CachedLocalTri {
    double v[3][3];
    double n[3];
};

std::vector<CachedLocalTri> tessellate_part_local_mm(DaemonSessionState &session, ProMdl part_mdl,
                                                     double chord_mm, double angle_ctrl) {
    std::vector<CachedLocalTri> out;
    if (!part_mdl)
        return out;
    const double s = get_asm_mm_scale(session, part_mdl);
    const double chord_native = std::max(1e-4, chord_mm / s);
    ProSurfaceTessellationData *tess = nullptr;
    ProError terr = ProPartTessellate(static_cast<ProPart>(part_mdl), chord_native, angle_ctrl,
                                      PRO_B_FALSE, &tess);
    if ((terr != PRO_TK_NO_ERROR && terr != PRO_TK_INCOMPLETE_TESS) || !tess)
        return out;
    int nsurf = 0;
    ProArraySizeGet(reinterpret_cast<ProArray>(tess), &nsurf);
    for (int i = 0; i < nsurf; ++i) {
        const int nf = tess[i].n_facets;
        const int nv = tess[i].n_vertices;
        if (!tess[i].facets || !tess[i].vertices || nf <= 0 || nv <= 0)
            continue;
        for (int f = 0; f < nf; ++f) {
            int idx[3] = {tess[i].facets[f][0], tess[i].facets[f][1], tess[i].facets[f][2]};
            if (idx[0] < 0 || idx[0] >= nv || idx[1] < 0 || idx[1] >= nv || idx[2] < 0 ||
                idx[2] >= nv)
                continue;
            CachedLocalTri tri{};
            for (int c = 0; c < 3; ++c) {
                tri.v[c][0] = tess[i].vertices[idx[c]][0] * s;
                tri.v[c][1] = tess[i].vertices[idx[c]][1] * s;
                tri.v[c][2] = tess[i].vertices[idx[c]][2] * s;
            }
            double e1[3] = {tri.v[1][0] - tri.v[0][0], tri.v[1][1] - tri.v[0][1],
                            tri.v[1][2] - tri.v[0][2]};
            double e2[3] = {tri.v[2][0] - tri.v[0][0], tri.v[2][1] - tri.v[0][1],
                            tri.v[2][2] - tri.v[0][2]};
            double cr[3] = {e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2],
                            e1[0] * e2[1] - e1[1] * e2[0]};
            double len = std::sqrt(cr[0] * cr[0] + cr[1] * cr[1] + cr[2] * cr[2]);
            if (!std::isfinite(len) || len <= 1e-12)
                continue;
            tri.n[0] = cr[0] / len;
            tri.n[1] = cr[1] / len;
            tri.n[2] = cr[2] / len;
            if (tess[i].normals) {
                double anx = tess[i].normals[idx[0]][0] + tess[i].normals[idx[1]][0] +
                             tess[i].normals[idx[2]][0];
                double any = tess[i].normals[idx[0]][1] + tess[i].normals[idx[1]][1] +
                             tess[i].normals[idx[2]][1];
                double anz = tess[i].normals[idx[0]][2] + tess[i].normals[idx[1]][2] +
                             tess[i].normals[idx[2]][2];
                if (tri.n[0] * anx + tri.n[1] * any + tri.n[2] * anz < 0.0) {
                    std::swap(tri.v[1][0], tri.v[2][0]);
                    std::swap(tri.v[1][1], tri.v[2][1]);
                    std::swap(tri.v[1][2], tri.v[2][2]);
                    tri.n[0] = -tri.n[0];
                    tri.n[1] = -tri.n[1];
                    tri.n[2] = -tri.n[2];
                }
            }
            out.push_back(tri);
        }
    }
    ProPartTessellationFree(&tess);
    return out;
}

void append_transformed_local_tris(const std::vector<CachedLocalTri> &local_tris,
                                   const ProMatrix world_trf, double mm_scale,
                                   std::vector<EnvStlTri> &out_env) {
    out_env.reserve(out_env.size() + local_tris.size());
    const double tx = world_trf[3][0] * mm_scale;
    const double ty = world_trf[3][1] * mm_scale;
    const double tz = world_trf[3][2] * mm_scale;
    for (const auto &lt : local_tris) {
        EnvStlTri t{};
        double nx = lt.n[0] * world_trf[0][0] + lt.n[1] * world_trf[1][0] + lt.n[2] * world_trf[2][0];
        double ny = lt.n[0] * world_trf[0][1] + lt.n[1] * world_trf[1][1] + lt.n[2] * world_trf[2][1];
        double nz = lt.n[0] * world_trf[0][2] + lt.n[1] * world_trf[1][2] + lt.n[2] * world_trf[2][2];
        double nlen = std::sqrt(nx * nx + ny * ny + nz * nz);
        if (nlen > 1e-12) {
            nx /= nlen;
            ny /= nlen;
            nz /= nlen;
        }
        t.n[0] = static_cast<float>(nx);
        t.n[1] = static_cast<float>(ny);
        t.n[2] = static_cast<float>(nz);
        auto xform = [&](const double p[3], float dst[3]) {
            dst[0] = static_cast<float>(p[0] * world_trf[0][0] + p[1] * world_trf[1][0] +
                                        p[2] * world_trf[2][0] + tx);
            dst[1] = static_cast<float>(p[0] * world_trf[0][1] + p[1] * world_trf[1][1] +
                                        p[2] * world_trf[2][1] + ty);
            dst[2] = static_cast<float>(p[0] * world_trf[0][2] + p[1] * world_trf[1][2] +
                                        p[2] * world_trf[2][2] + tz);
        };
        xform(lt.v[0], t.v0);
        xform(lt.v[1], t.v1);
        xform(lt.v[2], t.v2);
        t.attr = 0;
        out_env.push_back(t);
    }
}

void compute_overlap_centroid_mm(const std::vector<LeafInstance> &leaves,
                                 const std::vector<int> &path1, const std::vector<int> &path2,
                                 double out_c[3]) {
    out_c[0] = out_c[1] = out_c[2] = 0.0;
    const LeafInstance *l1 = nullptr;
    const LeafInstance *l2 = nullptr;
    for (const auto &lf : leaves) {
        if (!l1 && lf.comp_id_path == path1)
            l1 = &lf;
        if (!l2 && lf.comp_id_path == path2)
            l2 = &lf;
    }
    if (!l1 || !l2 || !l1->bbox_valid || !l2->bbox_valid)
        return;
    for (int k = 0; k < 3; ++k) {
        double lo = std::max(l1->world_bbox_min[k], l2->world_bbox_min[k]);
        double hi = std::min(l1->world_bbox_max[k], l2->world_bbox_max[k]);
        if (lo <= hi) {
            out_c[k] = 0.5 * (lo + hi);
        } else {
            double c1 = 0.5 * (l1->world_bbox_min[k] + l1->world_bbox_max[k]);
            double c2 = 0.5 * (l2->world_bbox_min[k] + l2->world_bbox_max[k]);
            out_c[k] = 0.5 * (c1 + c2);
        }
    }
}

} // namespace

bool execute_transform_sequence(DaemonSessionState &session, ProMdl asm_mdl, double mm_scale,
                                const J &seq_spec, const std::vector<AllowlistRule> &allow_rules,
                                const std::map<std::string, std::vector<int>> &alias_paths,
                                J &out_report, std::string &out_err) {
    namespace fs = std::filesystem;
    const auto t0 = std::chrono::steady_clock::now();
    const ProSolid asm_solid = static_cast<ProSolid>(asm_mdl);

    if (!seq_spec.contains("stages") || !seq_spec["stages"].is_array() ||
        seq_spec["stages"].empty()) {
        out_err = "transform_sequence requires non-empty 'stages' array.";
        return false;
    }

    const bool restore_init = seq_spec.value("restore_initial", true);
    const bool stop_on_first = seq_spec.value("stop_on_first_collision", false);
    const bool do_clearance = seq_spec.value("compute_clearance", true);

    // 1. Pre-collect all leaf instances & immutable local part bounding boxes once
    std::vector<LeafInstance> base_leaves;
    {
        std::map<std::string, int> bom_c;
        std::map<std::string, std::string> bom_t;
        std::map<std::string, std::vector<int>> tmp_alias;
        WalkCtx wctx{asm_solid, mm_scale, {}, &base_leaves, &bom_c, &bom_t, &tmp_alias};
        walk_assembly_recursive(wctx, asm_mdl, "");
    }
    struct LocalBox {
        Pro3dPnt box[2] = {};
        bool valid = false;
    };
    std::unordered_map<ProMdl, LocalBox> local_boxes;
    for (const auto &lf : base_leaves) {
        if (lf.mdl && local_boxes.find(lf.mdl) == local_boxes.end()) {
            LocalBox lb;
            lb.valid = compute_solid_geom_outline(lf.mdl, lb.box);
            local_boxes[lf.mdl] = lb;
        }
    }

    auto refresh_leaf_poses = [&]() {
        for (auto &lf : base_leaves) {
            ProIdTable id_tab = {};
            int depth = static_cast<int>(
                std::min<size_t>(lf.comp_id_path.size(), PRO_MAX_ASSEM_LEVEL));
            for (int k = 0; k < depth; ++k)
                id_tab[k] = lf.comp_id_path[static_cast<size_t>(k)];
            ProAsmcomppath cpath = {};
            set_identity_matrix(lf.world_trf);
            if (ProAsmcomppathInit(asm_solid, id_tab, depth, &cpath) == PRO_TK_NO_ERROR)
                ProAsmcomppathTrfGet(&cpath, PRO_B_TRUE, lf.world_trf);
            auto it = local_boxes.find(lf.mdl);
            if (it != local_boxes.end() && it->second.valid) {
                Aabb3 wb;
                for (int ix = 0; ix < 2; ++ix)
                    for (int iy = 0; iy < 2; ++iy)
                        for (int iz = 0; iz < 2; ++iz) {
                            ProVector lp = {it->second.box[ix][0], it->second.box[iy][1],
                                            it->second.box[iz][2]};
                            ProVector wp = {};
                            ProPntTrfEval(lp, lf.world_trf, wp);
                            wb.expand(wp[0] * mm_scale, wp[1] * mm_scale, wp[2] * mm_scale);
                        }
                if (wb.valid()) {
                    for (int k = 0; k < 3; ++k) {
                        lf.world_bbox_min[k] = wb.lo[k];
                        lf.world_bbox_max[k] = wb.hi[k];
                    }
                    lf.bbox_valid = true;
                }
            }
        }
    };

    // 2. Resolve & snapshot initial state of EVERY unique joint across all stages before moving!
    struct JointKey {
        ProSolid owner;
        int comp_id;
        bool operator<(const JointKey &o) const {
            return (owner != o.owner) ? (owner < o.owner) : (comp_id < o.comp_id);
        }
    };
    struct JointStateRec {
        ProSolid owner = nullptr;
        ProAsmcomp comp = {};
        std::string inst_name;
        std::string joint_type;
        std::string primary_dof = "auto";
        double orig_val = 0.0;
        bool has_orig = false;
        JointSavedLimits baseline;
    };
    std::map<JointKey, JointStateRec> joint_bank;
    std::set<std::string> driven_names_upper;

    for (const auto &stg : seq_spec["stages"]) {
        if (!stg.is_object() || !stg.contains("joints") || !stg["joints"].is_array())
            continue;
        for (const auto &js : stg["joints"]) {
            if (!js.is_object())
                continue;
            ProSolid owner = asm_solid;
            ProAsmcomp jcomp = {};
            std::string iname;
            if (!resolve_joint_comp(asm_solid, js, alias_paths, owner, jcomp, iname, out_err))
                return false;
            JointKey jk{owner, jcomp.id};
            if (joint_bank.find(jk) == joint_bank.end()) {
                JointStateRec rec;
                rec.owner = owner;
                rec.comp = jcomp;
                rec.inst_name = iname;
                rec.primary_dof = js.value("dof_type", "auto");
                if (!read_joint_state(owner, jcomp, mm_scale, rec.joint_type, rec.orig_val,
                                      rec.has_orig, out_err, &rec.baseline, rec.primary_dof))
                    return false;
                joint_bank[jk] = rec;
            }
            driven_names_upper.insert(to_upper_ascii(iname));
        }
    }

    if (joint_bank.empty()) {
        out_err = "transform_sequence stages contain no valid joints.";
        return false;
    }

    // 3. Optional swept_envelope_stl setup: pre-tessellate target parts ONCE before sweep!
    bool want_env_stl = false;
    std::string env_stl_path;
    double env_chord_mm = 0.08;
    double env_angle = 0.5;
    std::set<std::string> env_target_filter;
    if (seq_spec.contains("swept_envelope_stl") && !seq_spec["swept_envelope_stl"].is_null()) {
        const J &es = seq_spec["swept_envelope_stl"];
        if (es.is_string() && !es.get<std::string>().empty()) {
            want_env_stl = true;
            env_stl_path = es.get<std::string>();
        } else if (es.is_object()) {
            env_stl_path = es.value("output_path", es.value("path", ""));
            want_env_stl = !env_stl_path.empty();
            env_chord_mm = std::max(0.01, es.value("chord_height_mm", 0.08));
            env_angle = std::clamp(es.value("angle_control", 0.5), 0.1, 1.0);
            if (es.contains("target_components") && es["target_components"].is_array()) {
                for (const auto &tc : es["target_components"]) {
                    if (tc.is_string() && !tc.get<std::string>().empty())
                        env_target_filter.insert(to_upper_ascii(tc.get<std::string>()));
                }
            }
        }
    }
    if (want_env_stl && env_target_filter.empty())
        env_target_filter = driven_names_upper;

    std::vector<size_t> env_leaf_indices;
    std::unordered_map<ProMdl, std::vector<CachedLocalTri>> env_part_tris;
    std::vector<EnvStlTri> envelope_tris;
    int envelope_poses_merged = 0;
    J env_target_names = J::array();

    if (want_env_stl) {
        std::set<std::string> added_names;
        for (size_t i = 0; i < base_leaves.size(); ++i) {
            std::string iu = to_upper_ascii(base_leaves[i].instance_name);
            std::string mu = to_upper_ascii(base_leaves[i].model_name);
            bool hit = env_target_filter.count(iu) > 0 || env_target_filter.count(mu) > 0;
            if (!hit) {
                for (const auto &flt : env_target_filter) {
                    if (iu.rfind(flt + "/", 0) == 0) {
                        hit = true;
                        break;
                    }
                }
            }
            if (hit && base_leaves[i].mdl) {
                env_leaf_indices.push_back(i);
                if (added_names.insert(base_leaves[i].instance_name).second)
                    env_target_names.push_back(base_leaves[i].instance_name);
                if (env_part_tris.find(base_leaves[i].mdl) == env_part_tris.end()) {
                    env_part_tris[base_leaves[i].mdl] = tessellate_part_local_mm(
                        session, base_leaves[i].mdl, env_chord_mm, env_angle);
                }
            }
        }
    }

    // RAII restorer guarantees 100% initial pose & limit restoration even on early failure!
    bool restored_ok = false;
    auto restore_all_joints = [&]() {
        if (!restore_init) {
            restored_ok = false;
            return;
        }
        bool all_ok = true;
        for (auto &kv : joint_bank) {
            auto &rec = kv.second;
            std::string dummy;
            if (!set_joint_regen_value(asm_solid, rec.owner, rec.comp, rec.orig_val, rec.joint_type,
                                       mm_scale, dummy, &rec.baseline, true, nullptr,
                                       rec.primary_dof, true)) {
                all_ok = false;
            }
        }
        ProSolidRegenerate(asm_solid, PRO_REGEN_FORCE_REGEN);
        restored_ok = all_ok;
    };

    // 4. Bind ScopedAsmFitWindow ONCE outside the multi-stage sweep loop!
    ScopedAsmFitWindow fit_win;
    fit_win.ensure(asm_mdl);

    J stages_out = J::array();
    J collisions_out = J::array();
    std::string overall_verdict = "PASS";
    double global_min_clr = 1e18;
    std::string global_min_clr_stage;
    int global_min_clr_frame = -1;
    bool has_min_clr = false;
    int total_frames = 0;
    bool aborted_collision = false;

    auto evaluate_frame = [&](const std::string &stage_name, int frame_idx,
                              const J &joint_vals_obj, J &out_frame_json) -> bool {
        total_frames++;
        refresh_leaf_poses();

        if (want_env_stl && !env_leaf_indices.empty()) {
            for (size_t li : env_leaf_indices) {
                auto it = env_part_tris.find(base_leaves[li].mdl);
                if (it != env_part_tris.end() && !it->second.empty()) {
                    append_transformed_local_tris(it->second, base_leaves[li].world_trf, mm_scale,
                                                  envelope_tris);
                }
            }
            envelope_poses_merged++;
        }

        J interf = J::object();
        J clrs = J::array();
        double frame_min_clr = -1.0;
        evaluate_interference_and_clearance(asm_mdl, mm_scale, base_leaves, allow_rules, true,
                                            do_clearance, interf, clrs, frame_min_clr);

        const std::string fv = interf.value("verdict", "PASS");
        const int failed_p = interf.value("failed_pairs", 0);
        const int allowed_p = interf.value("allowed_pairs", 0);
        if (fv == "FAIL")
            overall_verdict = "FAIL";
        else if (fv == "PASS_WITH_INTENT" && overall_verdict == "PASS")
            overall_verdict = "PASS_WITH_INTENT";

        if (frame_min_clr >= 0.0 && frame_min_clr < global_min_clr) {
            global_min_clr = frame_min_clr;
            global_min_clr_stage = stage_name;
            global_min_clr_frame = frame_idx;
            has_min_clr = true;
        }

        double max_vol = 0.0;
        if (interf.contains("items") && interf["items"].is_array()) {
            for (const auto &it : interf["items"]) {
                double vmm = it.value("volume_mm3", 0.0);
                if (vmm > max_vol)
                    max_vol = vmm;
                std::vector<int> p1, p2;
                if (it.contains("comp_path_1") && it["comp_path_1"].is_array())
                    p1 = it["comp_path_1"].get<std::vector<int>>();
                if (it.contains("comp_path_2") && it["comp_path_2"].is_array())
                    p2 = it["comp_path_2"].get<std::vector<int>>();
                double cen[3] = {0, 0, 0};
                compute_overlap_centroid_mm(base_leaves, p1, p2, cen);

                collisions_out.push_back({
                    {"stage", stage_name},
                    {"frame", frame_idx},
                    {"joint_values", joint_vals_obj},
                    {"part_1", it.value("part_1", "")},
                    {"instance_1", it.value("instance_1", "")},
                    {"part_2", it.value("part_2", "")},
                    {"instance_2", it.value("instance_2", "")},
                    {"volume_mm3", vmm},
                    {"status", it.value("status", "FAIL")},
                    {"centroid_mm",
                     {std::round(cen[0] * 1000.0) / 1000.0, std::round(cen[1] * 1000.0) / 1000.0,
                      std::round(cen[2] * 1000.0) / 1000.0}},
                });
            }
        }

        out_frame_json = {
            {"frame", frame_idx},
            {"joint_values", joint_vals_obj},
            {"verdict", fv},
            {"failed_pairs", failed_p},
            {"allowed_pairs", allowed_p},
            {"max_interference_mm3", std::round(max_vol * 10000.0) / 10000.0},
            {"min_clearance_mm",
             frame_min_clr >= 0.0 ? J(std::round(frame_min_clr * 10000.0) / 10000.0) : J(nullptr)},
        };
        if (stop_on_first && failed_p > 0) {
            aborted_collision = true;
            return false;
        }
        return true;
    };

    // 5. Execute each stage (simultaneous coordinated motion OR sequential per-joint motion)
    for (size_t si = 0; si < seq_spec["stages"].size() && !aborted_collision; ++si) {
        const J &stg = seq_spec["stages"][si];
        if (!stg.is_object() || !stg.contains("joints") || !stg["joints"].is_array() ||
            stg["joints"].empty())
            continue;
        std::string stg_name = stg.value("name", "stage_" + std::to_string(si + 1));
        std::string stg_mode = to_upper_ascii(stg.value("mode", "simultaneous"));

        struct StageJointPlan {
            JointKey key;
            std::string inst_name;
            std::string dof_type;
            double start_v = 0.0;
            double end_v = 0.0;
            double step_v = 15.0;
            int n_intervals = 1;
        };
        std::vector<StageJointPlan> plans;
        int max_intervals = std::max(1, stg.value("steps", 0));

        for (const auto &js : stg["joints"]) {
            if (!js.is_object())
                continue;
            ProSolid owner = asm_solid;
            ProAsmcomp jcomp = {};
            std::string iname;
            if (!resolve_joint_comp(asm_solid, js, alias_paths, owner, jcomp, iname, out_err)) {
                restore_all_joints();
                return false;
            }
            JointKey jk{owner, jcomp.id};
            const auto &rec = joint_bank.at(jk);
            StageJointPlan p;
            p.key = jk;
            p.inst_name = rec.inst_name;
            p.dof_type = js.value("dof_type", rec.primary_dof);
            p.start_v = js.value("start", rec.orig_val);
            p.end_v = js.value("end", p.start_v);
            double def_step = (rec.joint_type == "slider") ? 2.0 : 15.0;
            p.step_v = std::max(1e-4, std::fabs(js.value("step", def_step)));
            double span = std::fabs(p.end_v - p.start_v);
            p.n_intervals = std::clamp(
                static_cast<int>(std::ceil(span / p.step_v - 1e-9)), 1, 180);
            if (p.n_intervals > max_intervals)
                max_intervals = p.n_intervals;
            plans.push_back(std::move(p));
        }

        J stage_frames = J::array();
        std::string stage_verdict = "PASS";
        int frame_idx = 0;

        if (stg_mode == "SEQUENTIAL") {
            for (const auto &p : plans) {
                if (aborted_collision)
                    break;
                auto &rec = joint_bank.at(p.key);
                for (int k = 0; k <= p.n_intervals; ++k) {
                    double frac = static_cast<double>(k) / static_cast<double>(p.n_intervals);
                    double val = p.start_v + (p.end_v - p.start_v) * frac;
                    if (!set_joint_regen_value(asm_solid, rec.owner, rec.comp, val, rec.joint_type,
                                               mm_scale, out_err, &rec.baseline, false, nullptr,
                                               p.dof_type, false)) {
                        restore_all_joints();
                        return false;
                    }
                    J jvals = J::object();
                    jvals[p.inst_name] = std::round(val * 1000.0) / 1000.0;
                    J fj;
                    bool cont = evaluate_frame(stg_name, frame_idx++, jvals, fj);
                    if (fj.value("verdict", "PASS") == "FAIL")
                        stage_verdict = "FAIL";
                    else if (fj.value("verdict", "PASS") == "PASS_WITH_INTENT" &&
                             stage_verdict == "PASS")
                        stage_verdict = "PASS_WITH_INTENT";
                    stage_frames.push_back(std::move(fj));
                    if (!cont)
                        break;
                }
            }
        } else {
            // Coordinated simultaneous interpolation of all stage joints across [0..max_intervals]
            for (int k = 0; k <= max_intervals; ++k) {
                double frac = static_cast<double>(k) / static_cast<double>(max_intervals);
                J jvals = J::object();
                for (size_t pi = 0; pi < plans.size(); ++pi) {
                    const auto &p = plans[pi];
                    auto &rec = joint_bank.at(p.key);
                    double val = p.start_v + (p.end_v - p.start_v) * frac;
                    bool is_last = (pi + 1 == plans.size());
                    if (!set_joint_regen_value(asm_solid, rec.owner, rec.comp, val, rec.joint_type,
                                               mm_scale, out_err, &rec.baseline, false, nullptr,
                                               p.dof_type, !is_last)) {
                        restore_all_joints();
                        return false;
                    }
                    jvals[p.inst_name] = std::round(val * 1000.0) / 1000.0;
                }
                J fj;
                bool cont = evaluate_frame(stg_name, frame_idx++, jvals, fj);
                if (fj.value("verdict", "PASS") == "FAIL")
                    stage_verdict = "FAIL";
                else if (fj.value("verdict", "PASS") == "PASS_WITH_INTENT" &&
                         stage_verdict == "PASS")
                    stage_verdict = "PASS_WITH_INTENT";
                stage_frames.push_back(std::move(fj));
                if (!cont)
                    break;
            }
        }

        stages_out.push_back({
            {"name", stg_name},
            {"mode", stg_mode == "SEQUENTIAL" ? "sequential" : "simultaneous"},
            {"frames_evaluated", stage_frames.size()},
            {"verdict", stage_verdict},
            {"frames", std::move(stage_frames)},
        });
    }

    // 6. Always restore every driven joint to its exact initial pose & limits!
    restore_all_joints();

    // 7. Write merged continuous swept envelope Binary STL if requested
    J env_stl_json = nullptr;
    if (want_env_stl) {
        if (envelope_tris.empty()) {
            out_err = "swept_envelope_stl produced 0 triangles (check target_components match).";
            return false;
        }
        fs::path out_p(wide(env_stl_path));
        std::error_code ec;
        if (out_p.has_parent_path())
            fs::create_directories(out_p.parent_path(), ec);
        std::ofstream ofs(out_p, std::ios::binary | std::ios::trunc);
        if (!ofs) {
            out_err = "Cannot open swept_envelope_stl for write: " + env_stl_path;
            return false;
        }
        char hdr[80] = {};
        std::snprintf(hdr, sizeof(hdr),
                      "Creo MCP v2 Swept Envelope STL (mm) poses=%d chord=%.3f",
                      envelope_poses_merged, env_chord_mm);
        uint32_t tri_cnt = static_cast<uint32_t>(envelope_tris.size());
        ofs.write(hdr, 80);
        ofs.write(reinterpret_cast<const char *>(&tri_cnt), sizeof(tri_cnt));
        ofs.write(reinterpret_cast<const char *>(envelope_tris.data()),
                  static_cast<std::streamsize>(envelope_tris.size() * sizeof(EnvStlTri)));
        ofs.flush();
        if (!ofs.good()) {
            out_err = "Failed writing swept_envelope_stl bytes to disk.";
            return false;
        }
        long long total_bytes = 84LL + static_cast<long long>(tri_cnt) * 50LL;
        env_stl_json = {
            {"path", utf8(fs::absolute(out_p, ec).wstring())},
            {"triangles", tri_cnt},
            {"bytes", total_bytes},
            {"poses_merged", envelope_poses_merged},
            {"target_components", std::move(env_target_names)},
        };
    }

    const long long elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                                  std::chrono::steady_clock::now() - t0)
                                  .count();

    out_report = {
        {"verdict", overall_verdict},
        {"total_stages", stages_out.size()},
        {"total_frames", total_frames},
        {"min_clearance_mm",
         has_min_clr ? J(std::round(global_min_clr * 10000.0) / 10000.0) : J(nullptr)},
        {"min_clearance_stage", has_min_clr ? J(global_min_clr_stage) : J(nullptr)},
        {"min_clearance_frame", has_min_clr ? J(global_min_clr_frame) : J(nullptr)},
        {"collisions_count", collisions_out.size()},
        {"collisions", std::move(collisions_out)},
        {"stages", std::move(stages_out)},
        {"swept_envelope_stl", std::move(env_stl_json)},
        {"restored", restored_ok},
        {"elapsed_ms", elapsed},
    };
    return true;
}

} // namespace asm_detail

// ============================================================================
// Standalone Command: v2_transform_sequence
// ============================================================================
J handle_v2_transform_sequence(JobContext &ctx, const J &req) {
    using namespace asm_detail;
    ctx.set_stage("transform_seq_load");
    const std::string target = req.value("target", req.value("assembly", ""));
    const std::string work_dir = req.value("work_dir", "");
    if (target.empty())
        return ctx.err("VALIDATION_ERROR", "target (or assembly) is required for v2_transform_sequence");

    ProMdl asm_mdl = nullptr;
    bool loaded = false;
    std::string lmsg;
    ProError lerr = ctx.session.resolve_or_load_model(target, asm_mdl, loaded, lmsg);
    if ((lerr != PRO_TK_NO_ERROR || !asm_mdl) && !work_dir.empty()) {
        std::filesystem::path wp(wide(work_dir));
        std::filesystem::path tp(wide(target));
        if (!tp.is_absolute()) {
            std::wstring cand = DaemonSessionState::resolve_disk_file((wp / tp).wstring());
            if (cand.empty() && !tp.has_extension())
                cand = DaemonSessionState::resolve_disk_file((wp / (tp.wstring() + L".asm")).wstring());
            if (!cand.empty()) {
                ScopedWorkDir wd(std::filesystem::path(cand).parent_path().wstring());
                lerr = ctx.session.resolve_or_load_model(utf8(cand), asm_mdl, loaded, lmsg);
            }
        }
    }
    if (lerr != PRO_TK_NO_ERROR || !asm_mdl)
        return ctx.err("VALIDATION_ERROR", lmsg, "transform_seq_load", static_cast<int>(lerr));

    ProMdlType mt = PRO_MDL_PART;
    ProMdlTypeGet(asm_mdl, &mt);
    if (mt != PRO_MDL_ASSEMBLY)
        return ctx.err("VALIDATION_ERROR", "v2_transform_sequence requires an assembly (.asm) model.");

    FastSummaryResult before_s = compute_fast_summary(asm_mdl, &ctx.session, false, false);
    const double mm_scale = get_asm_mm_scale(ctx.session, asm_mdl);

    std::map<std::string, std::vector<int>> alias_paths;
    {
        WalkCtx w{static_cast<ProSolid>(asm_mdl), mm_scale, {}, nullptr, nullptr, nullptr,
                  &alias_paths, "", false};
        walk_assembly_recursive(w, asm_mdl, "");
    }

    ctx.set_stage("transform_seq_run");
    const std::vector<AllowlistRule> allow_rules = parse_allowlist(req);
    J report = J::object();
    std::string serr;
    if (!execute_transform_sequence(ctx.session, asm_mdl, mm_scale, req, allow_rules, alias_paths,
                                    report, serr)) {
        return ctx.err("REGEN_FAILED", serr, "transform_seq_run");
    }

    FastSummaryResult after_s = compute_fast_summary(asm_mdl, &ctx.session, false, false);
    report["target"] = before_s.model_name;
    report["state_hash_before"] = before_s.state_hash;
    report["state_hash_after"] = after_s.state_hash;
    return ctx.ok(std::move(report));
}

} // namespace creov2
