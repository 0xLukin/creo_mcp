// generic_internal.h - the interface shared by the generic job's domain TUs.
//
// DEV-004 P3: generic.cpp used to be one ~13k-line translation unit. Its
// domains now compile separately; every helper, type and job-state variable
// that more than one of them uses is declared here by the split step.
#pragma once

#include "worker_core.h"
#include "generic_api.h"
#include "worker_result_delivery.h"
#include "callback_identity.h"
#include "recovery_deadline.h"
#include "adoption_source.h"
#include "inspection_units.h"
#include "mass_properties.h"
#include "axis_geometry.h"
#include "assembly_units.h"
#include "assembly_walk.h"
#include "solid_bounds.h"
#include "assembly_pose.h"
#include "constraint_placement.h"
#include "constraint_names.h"
#include "constraint_compare.h"
#include "preview.h"
#include "inspection_sidecar.h"
#include "stl_export.h"
#include "component_transform.h"
#include <ProSelbuffer.h>
#include <ProMenu.h>
#include <ProCurve.h>
#include <ProDtmPnt.h>

// --- shared types ----------------------------------------------------------
// Set by ScopedSelectorInspectionCache while a batch of selectors resolves.
extern const J *selector_inspection_cache;

struct DimensionTarget {
    ProDimension dim;
    int id;
    double current;
    double requested;
    bool relation_driven;
    bool symbol_known;
    std::string symbol;
    bool owner_known;
    int owner_id;
    std::string owner_name;
};

struct ScopedSelectorInspectionCache {
    const J *prev;
    J owned;
    bool active = false;
    ScopedSelectorInspectionCache() : prev(selector_inspection_cache) {
    }
    void prime() {
        if (!active) {
            owned = inspection(false);
            selector_inspection_cache = &owned;
            active = true;
        }
    }
    void clear() {
        selector_inspection_cache = prev;
        active = false;
    }
    ~ScopedSelectorInspectionCache() {
        selector_inspection_cache = prev;
    }
};

struct Frame {
    V origin, u, v, n;
    int surface, orientation;
    bool orientation_exact = false;
};

struct VolumeProbe {
    bool ran = false;
    ProError code = PRO_TK_NO_ERROR;
    double native_volume = 0.0;
    bool finite = false;
};

struct NewModelEvidence {
    bool created = false; // this run performed ProMdlnameCopy
    int id = -1;          // ProMdlIdGet captured at creation
    bool id_known = false;
    bool baseline_known = false; // modification probe captured at creation
    bool baseline_modified = false;
    bool ops_mutated = false; // a plan operation mutated the model
};

extern NewModelEvidence new_model_evidence;

// --- shared job state ------------------------------------------------------
extern J aliases;
extern J gfeatures;
extern J gsurfaces;
extern J gedges;
extern std::set<int> visited_edges;
static constexpr int WALL_CONTOUR_EDGE_BUDGET = 256;
extern bool wall_contour_query_enabled;
extern int wall_contour_checked;
extern bool wall_contour_bounded;
extern J wall_contour_edges;
extern std::wstring generic_job;
extern bool pre_solved_with_autodim;
extern int temporarily_suppressed_loft;
extern J operation_results;
extern J staged_operation_result;
extern bool has_staged_operation_result;
extern int operation_position;
extern J datum_axes;
extern J feature_tombstones;
extern J suppressed_features;
extern std::set<int> recorded_suppressed;
extern J feature_state_effects;
extern bool feature_state_touched;
extern J failed_features;
extern std::string generic_phase;
extern J verify_stages;
extern double inspect_mm_scale;
extern std::map<int, bool> arc_endpoint_swapped;
extern std::map<std::string, bool> arc_logical_swapped;
extern J last_feature_error_report;
extern VolumeProbe material_probe_before;
extern bool material_probe_active;

// --- shared helper functions -----------------------------------------------
J cleanup_receipt(bool attempted, const std::string &status, const std::string &reason,
                  J erase_code, bool absence_verified);
J failed_model_cleanup_receipt(const J &request, bool connected);
J transform_failure_report(const J &op);
J rollback_difference_report(const J &baseline, const J &restored, const std::string &reason);
J failed_operation_context(const J &operation, int index, bool executing, const std::string &stage,
                           const J &pro_error, const std::string &pro_error_source,
                           const std::string &toolkit_call, const std::string &message);
void reconcile_native(const J &request, const std::wstring &checkpoint, J &report);
void session_models_native(J &report);
void session_assembly_native(const J &request, J &report);
void open_file_native(const J &request, J &report);
void session_erase_native(const J &request, J &report);
void adopt_native(const J &request, J &report);
int active_body_count();
V add(const V &a, const V &b);
const J *alias_entry(const std::string &label);
void append_operation_result(J result);
int arc_direction(const J &e);
ArcRepresentation arc_representation(double logical_start, double logical_end, int dir,
                                     bool mirrored);
bool assembly_model();
J body_fingerprints();
void body_options(ProElement root, const J &op);
void check_dimension_targets(const std::vector<DimensionTarget> &targets, const J &values);
void check_model_health();
J choice_inspection(const J &holder, const char *key);
bool cleanup_clears_managed_effect(const J &report);
void collect_datum_planes_quiet();
ProError collect_geom_ids(ProGeomitem *item, ProError status, ProAppData data);
int constant(const J &value);
V cross(const V &a, const V &b);
void curve_collection(ProElement element, const J &refs);
void curve_collection_with_propagation(ProElement element, const J &refs, bool propagate_chain);
void delete_feature_quiet(int feat_id);
J diagnose_round_edges(const J &refs, double mm_scale);
double dot(const V &a, const V &b);
void execute_operation(const J &op);
J extrude_or_revolve(const J &op, bool revolve);
ProFeature feature(const J &ref);
J feature_axes(ProFeature *feature);
int feature_id(const J &ref);
void finalize_operation_results(const J &request, bool succeeded, bool rolled_back, bool readonly,
                                bool cleanup_confirmed);
int generated_identity_index();
J generic_hole(const J &op);
J generic_cosmetic_thread(const J &op);
J generic_set_material(const J &op);
J generic_check_interference(const J &op);
void generic_pattern(const J &op);
void generic_progress(int index, int total, const J &op, const char *state);
J generic_redefine_solidify_body(const J &op);
J generic_round(const J &op, bool chamfer);
J generic_shell(const J &op);
void generic_stage(const std::string &phase);
void generic_substage(const std::string &name);
J inspection(bool require_healthy);
ProSectionPointType logical_point(int entity, ProSectionPointType type);
void mark_sketch_geometry_stale();
J mass_properties_json(const J &op);
J material_observation_json(const VolumeProbe &before, bool after_ran, const VolumeProbe &after,
                            bool no_solid_confirmed);
long long milliseconds_between(const std::chrono::steady_clock::time_point &from);
bool model_has_solid();
std::string native_exception_text(const std::exception_ptr &error);
J non_target_bodies_unchanged(const J &before, const J &after, const J &requested);
V normalized(const V &a);
ProFeature offset_plane(const J &reference, double offset, const std::wstring &name,
                        double *angle = nullptr, const J *axis = nullptr, bool flip = false,
                        bool *effective_flip_out = nullptr, bool *canonical_aligned_out = nullptr);
void parameters(const J &op);
ProSectionPointType point_type(const std::string &s);
VolumeProbe probe_volume();
DimensionTarget read_dimension_target(ProMdl board, const J &value);
J read_inspection_ref(const J &ref);
std::string recovery_session_fingerprint();
void redefine(ProFeature *f, ProElement root);
void refresh_recorded_suppressed();
void reload_managed_checkpoint(const std::wstring &checkpoint_file, ProMdlType type,
                               bool report_substages = false);
void remember(const J &op, ProFeature f, J extra);
void require_scopable_body(int id);
ProSelection resolve(const J &r);
std::string revolve_axis_plane_relation_text(const J &relation);
int run_generic(const std::wstring &job);
int run_generic_with_session(const std::wstring &job, ProProcessHandle *shared_process);
void reset_generic_job_state();
std::wstring save_managed_checkpoint(const std::wstring &checkpoint, const char *stage, J &report);
V scale(const V &a, double s);
std::string section_create_failure(const J &op, bool revolve, ProError error, const J &section);
J section_profile_summary(ProSection section, const char *phase);
ProSelection selected(ProSection section, int id, ProSectionPointType type);
void set_refs(ProElement e, const J &refs);
J sketch(J op);
void split_report_inspections(const J &request, J &report);
void stage_operation_result(const J &detail);
J through_points_plane(const J &op);
ProElement tree_from_json(const J &spec, ProElement parent = nullptr, int depth = 0);
std::string type_name(int t);
V vec(const J &j);
void verify_add_volume(J &result, bool had_solid, bool has_solid);
void verify_assertions(const J &state, const J &a);
void verify_saved(const J &before, const J &after, bool feature_state_commit);
J verify_seed_solid(const J &binding, const J &state);
J write_stl(ProMdl model, const std::wstring &destination, const StlExportOptions &options);
J xyz(const double *a);

// --- shared templates -------------------------------------------------------
template <typename Project>
static int add_section_bspline(ProSection section, const J &entity, const Project &project) {
    const J &control_points = entity.at("control_points");
    const int degree = entity.at("degree");
    const int count = (int)control_points.size();
    if (degree < 1 || degree >= count)
        throw std::runtime_error("b_spline degree must be between 1 and control_points - 1");

    std::vector<double> knots;
    if (entity.contains("knots") && !entity["knots"].is_null()) {
        knots = entity["knots"].get<std::vector<double>>();
    } else {
        const int spans = count - degree;
        knots.assign((size_t)degree + 1, 0.0);
        for (int i = 1; i < spans; i++)
            knots.push_back((double)i / spans);
        knots.insert(knots.end(), (size_t)degree + 1, 1.0);
    }
    if ((int)knots.size() != count + degree + 1)
        throw std::runtime_error("b_spline knot count must be len(control_points) + degree + 1");
    const J weights = entity.value("weights", J(nullptr));
    if (!weights.is_null() && (int)weights.size() != count)
        throw std::runtime_error("b_spline weights need one value per control point");

    // The SDK's Pro2dBSplinedef arrays carry Toolkit allocation metadata.
    // SectionEntityAdd takes these as inputs, so keep them through the call.
    struct SplineInput {
        Pro2dBSplinedef value{};
        ~SplineInput() {
            if (value.params)
                ProArrayFree((ProArray *)&value.params);
            if (value.c_pnts)
                ProArrayFree((ProArray *)&value.c_pnts);
            if (value.weights)
                ProArrayFree((ProArray *)&value.weights);
        }
    } input;
    auto &spline = input.value;
    spline.type = PRO_2D_B_SPLINE;
    spline.degree = degree;
    spline.num_knots = (int)knots.size();
    spline.num_c_points = count;
    CK(ProArrayAlloc(spline.num_knots, sizeof(double), 1, (ProArray *)&spline.params));
    std::copy(knots.begin(), knots.end(), spline.params);
    CK(ProArrayAlloc(count, sizeof(Pro2dPnt), 1, (ProArray *)&spline.c_pnts));
    for (int i = 0; i < count; i++)
        project(control_points[i], spline.c_pnts[i]);
    if (!weights.is_null()) {
        CK(ProArrayAlloc(count, sizeof(double), 1, (ProArray *)&spline.weights));
        for (int i = 0; i < count; i++)
            spline.weights[i] = weights[i].get<double>();
    }
    int id = 0;
    CK(ProSectionEntityAdd(section, (Pro2dEntdef *)&spline, &id));
    return id;
}

// --- shared symbols promoted by the generic_refs.cpp split --
extern ProMatrix occurrence_placement;
extern bool occurrence_placement_available;
extern const J *selector_inspection_cache;
int find_default_csys_id();
int find_default_datum_plane_surface_id(const std::string &label);

// --- shared symbols promoted by the generic_hole.cpp split --
J extrude_depth_report(ProFeature &f, const J &op);

// --- shared symbols promoted by the generic_session.cpp split --
bool dependency_free(ProMdl mdl, bool cleanup = true);
std::wstring latest_model_file(bool required = true);
bool millimeter_units(ProMdl mdl);
void verify_recovery(const J &before, const J &after);

struct SessionInventory {
    J models = J::array();
    J type_errors = J::array();
    bool truncated = false;
    int current_code = 0;
};

void collect_session_models(SessionInventory &inventory);
J observe_session_model(ProMdl mdl, const char *model_type, ProMdl current, int current_code);
ProError assembly_feature_callback(ProFeature *feature, ProError status, ProAppData data);
void display_adopted_model();
void confirm_adoption_snapshot(const J &choice, J &report);
J save_failure_report(ProError code, const char *stage, const std::wstring &checkpoint,
                      const std::wstring &directory, const std::wstring &model_name, bool assembly,
                      const char *call);

// BUG-080: the walk carries both the raw member-to-root chain (member length
// unit -> root length unit) and the millimeter-normalized chain. Either chain
// stops being trustworthy once an ancestor transform or unit query failed, so
// descendants report an unknown root transform instead of inheriting a
// grandparent matrix as if it were their own.
struct WalkContext {
    ProSolid owner = nullptr;
    std::vector<int> path; // component feature ids from the root assembly
    // BUG-080 follow-up: both member-to-root chains with independent
    // validity; WalkChain defaults to the real identity instead of the old
    // zero-initialized raw root.
    WalkChain chain;
    AssemblyWalkState *walk = nullptr;
    ProMdl current = nullptr;
    int current_code = -1;
    int depth = 0;
};

// --- shared symbols promoted by the advanced.cpp split --
extern std::map<int, J> component_aliases_in_flight;
bool part_thickness_read(double *mm);
J bend_line_curves(ProFeature sketch_f);
int bend_relief_type_code(const std::string &name);
bool bend_relief_uses_dimensions(int type_code);
J flange_relief_side_echo(ProElement relief, int side);
J sheetmetal_bend_envelope(ProSolid part);
J flange_adjacent_material_block(const J &before, const J &after, double radius);
J sheetmetal_bend_math_receipt(double angle_deg, double radius, double y_factor);
J sheetmetal_envelope_delta(const J &before_envelope, const J &after_envelope);
int flange_geometry_edge_id(const J &edge_ref);
void flange_relief_side(ProElement relief, int side, int type_code, double width, double depth);
bool bend_line_edge_geometry(const J &curve_ref, double tolerance, J &edge_geometry,
                             std::string &problem);
void bend_height_route_to_flange(const J &op, const J &bend_curves, double angle, double radius);
