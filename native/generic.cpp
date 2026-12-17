// Composable Creo feature operations, using the installed Creo 10 Toolkit.
#include "pch.h"
#include "worker_core.h"
#include "generic_api.h"
#include "generic_internal.h"
#include <ProSelbuffer.h>
#include <ProMenu.h>
#include "worker_result_delivery.h"
#include "third_party/json.hpp"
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
#include "feat_types_generated.inc"
#include "inspection_sidecar.h"
#include "stl_export.h"
#include <algorithm>
#include <cctype>
#include <chrono>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <fstream>
#include <limits>
#include <memory>
#include <map>
#include <set>
#include <array>
#include <ProDtmCrv.h>
#include <ProDtmPln.h>
#include <ProDtmAxis.h>
#include <ProAxis.h>
#include <ProRevolve.h>
#include <ProChamfer.h>
#include <ProShell.h>
#include <ProPattern.h>
#include <ProDimension.h>
#include <ProSecconstr.h>
#include <ProParameter.h>
#include <ProParamval.h>
#include <ProRelSet.h>
#include <ProContour.h>
#include <ProEdge.h>
#include <ProCurvedata.h>
#include <ProIntf3dExport.h>
#include <ProPart.h>
#include <ProFeature.h>
#include <ProCollect.h>
#include <ProCrvcollection.h>
#include <ProMirror.h>
#include <ProSweep.h>
#include <ProDraft.h>
#include <ProSrfcollection.h>
#include <ProSmtFlangeWall.h>
#include <ProSmtFlatWall.h>
#include <ProSmtBend.h>
#include <ProSmtRegularRip.h>
#include <ProSmtSplitArea.h>
#include <ProRegularUnbend.h>
#include <ProSmtBendBack.h>
#include <ProAsmcomp.h>
#include <ProAsmcomppath.h>
#include <ProSheetmetal.h>
#include <ProSmtDrvSurf.h>
#include <ProFlatSrf.h>
J aliases = J::object();
J gfeatures = J::array();
J gsurfaces = J::array(), gedges = J::array();
std::set<int> visited_edges;
// P08/FEAT-014: bounded wall-contour (candidate edge) discovery. The per-edge
// ProSmtedgeContourGet query runs only while inspecting a sheetmetal part (a
// sheetmetal-related check), never creates a flange and never modifies the
// model. It is capped at WALL_CONTOUR_EDGE_BUDGET edges per inspection and
// lands in the top-level wall_contour_check block keyed by edge id; the
// compared `edges` records keep their exact shape so snapshots taken before
// this block existed still reconcile.

bool wall_contour_query_enabled = false;
int wall_contour_checked = 0;
bool wall_contour_bounded = false;
J wall_contour_edges = J::array();
std::wstring generic_job;
// BUG-242: coordinates mode solved the authored geometry rigidly and dimensioned
// it with AutodimensionSketch, so solve_profile must not re-solve the section.
bool pre_solved_with_autodim = false;
int temporarily_suppressed_loft = -1;
J operation_results = J::array();
// T02: every requested operation publishes exactly one terminal result. The
// dispatch branches stage their detail here and the shared tail appends it
// once; appending from both the branch and the tail duplicated operations.
J staged_operation_result = J::object();
bool has_staged_operation_result = false;
// Zero-based position of the operation being executed. Generated model names
// derive from this stable position instead of the result count so deduplicating
// the results cannot rename or collide previously created objects (T02).
int operation_position = -1;
void stage_operation_result(const J &detail) {
    staged_operation_result = detail;
    has_staged_operation_result = true;
}
int generated_identity_index() {
    return operation_position < 0 ? 0 : operation_position;
}
void append_operation_result(J result) {
    operation_results.push_back(std::move(result));
}
J datum_axes = J::array();
J length_unit_json(const InspectionLengthUnits &units, const MillimeterScale &scale);
// T08: deleted-label tombstones and the intentional suppression registry. Both
// are persisted per model; only recorded suppression counts as healthy, and the
// save/reload and rollback comparisons must match the recorded set exactly.
J feature_tombstones = J::object();
J suppressed_features = J::object();
std::set<int> recorded_suppressed;
// Plan-level effects of the feature_state inputs actually executed, used only
// for the committed save/reload comparison (never for rollback evidence).
J feature_state_effects = J::object();
bool feature_state_touched = false;
// Rebuild the accepted-suppression set from the model's recorded registry.
// Entries without a real feature ID are ignored here and reported by the
// comparison that needs them (they never grant permission).
void refresh_recorded_suppressed() {
    recorded_suppressed.clear();
    for (auto &entry : suppressed_features) {
        if (!entry.is_object())
            continue;
        auto id = entry.find("feature_id");
        if (id != entry.end() && id->is_number_integer())
            recorded_suppressed.insert(id->get<int>());
    }
}
// Snapshot of unhealthy features captured by inspection() right before it
// throws, so the failure response can carry feature-level diagnostics
// (BUG-082 H4) instead of only the generic regeneration message.
J failed_features = J::array();
std::string generic_phase = "loading_request";
void generic_stage(const std::string &phase) {
    generic_phase = phase;
    log("PHASE=%s\n", phase.c_str());
}
// BUG-109: verify_model used to be a single phase name covering regeneration,
// inspection, assertions, backup save, erase, reload, comparison and preview, so
// a stalled first build logged nothing new until the whole job budget expired.
// Each step now publishes one bounded STAGE line carrying its own and cumulative
// elapsed time plus the worker's wall clock; nothing here changes the job budget,
// interrupts a Toolkit call or retries anything.
static const auto generic_started_at = std::chrono::steady_clock::now();
static auto generic_step_started_at = generic_started_at;
J verify_stages = J::array();
static constexpr std::size_t VERIFY_STAGE_LIMIT = 32;
long long milliseconds_between(const std::chrono::steady_clock::time_point &from) {
    return static_cast<long long>(std::chrono::duration_cast<std::chrono::milliseconds>(
                                      std::chrono::steady_clock::now() - from)
                                      .count());
}
void generic_substage(const std::string &name) {
    const auto step_point = std::chrono::steady_clock::now();
    const long long elapsed = static_cast<long long>(
        std::chrono::duration_cast<std::chrono::milliseconds>(step_point - generic_step_started_at)
            .count());
    generic_step_started_at = step_point;
    const long long since_start = milliseconds_between(generic_started_at);
    const long long wall =
        static_cast<long long>(std::chrono::duration_cast<std::chrono::milliseconds>(
                                   std::chrono::system_clock::now().time_since_epoch())
                                   .count());
    log("STAGE name=%s elapsed_ms=%lld since_start_ms=%lld ts=%lld\n", name.c_str(), elapsed,
        since_start, wall);
    if (verify_stages.size() < VERIFY_STAGE_LIMIT)
        verify_stages.push_back(
            {{"name", name}, {"elapsed_ms", elapsed}, {"since_start_ms", since_start}});
}
// B3/F06: one bounded line at the start and end of each requested operation is
// the "per-feature log summary" the 0.19.0 report asked for. A polling client
// reads index/total/label/elapsed from the 8192 B tail even when the log grows
// to 3-7.7 MB; this does not make the log itself smaller. It never changes the
// job budget, the operation order, the PHASE lines or the terminal result, and
// it keeps its own clock so STAGE timings stay untouched. Terminal
// BUILD_FAILED/BUILD_SUCCESS lines are never suppressed. Operations without a
// label keep an explicit "-" placeholder instead of an empty field.
static auto generic_progress_last_at = generic_started_at;
void generic_progress(int index, int total, const J &op, const char *state) {
    const auto point = std::chrono::steady_clock::now();
    const long long elapsed = static_cast<long long>(
        std::chrono::duration_cast<std::chrono::milliseconds>(point - generic_progress_last_at)
            .count());
    generic_progress_last_at = point;
    const long long since_start = milliseconds_between(generic_started_at);
    const long long wall =
        static_cast<long long>(std::chrono::duration_cast<std::chrono::milliseconds>(
                                   std::chrono::system_clock::now().time_since_epoch())
                                   .count());
    const std::string kind = op.value("op", std::string()),
                      label = op.value("label", std::string());
    const char *kind_text = kind.empty() ? "-" : kind.c_str();
    const char *label_text = label.empty() ? "-" : label.c_str();
    log("PROGRESS index=%d total=%d op=%s label=%s state=%s elapsed_ms=%lld "
        "since_start_ms=%lld ts=%lld\n",
        index, total, kind_text, label_text, state, elapsed, since_start, wall);
}
V vec(const J &j) {
    return {j.at(0).get<double>(), j.at(1).get<double>(), j.at(2).get<double>()};
}
double dot(const V &a, const V &b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
V cross(const V &a, const V &b) {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
V scale(const V &a, double s) {
    return {a[0] * s, a[1] * s, a[2] * s};
}
V add(const V &a, const V &b) {
    return {a[0] + b[0], a[1] + b[1], a[2] + b[2]};
}
V normalized(const V &a) {
    double n = sqrt(dot(a, a));
    if (n < 1e-9)
        throw std::runtime_error("Zero direction vector");
    return scale(a, 1 / n);
}
J xyz(const double *a) {
    return J::array({a[0], a[1], a[2]});
}
int constant(const J &value) {
    if (value.is_number_integer())
        return value.get<int>();
    const auto &constants = creo_mcp_toolkit_constants();
    auto it = constants.find(value.get<std::string>());
    if (it == constants.end())
        throw std::runtime_error("Unknown Toolkit constant: " + value.get<std::string>());
    return it->second;
}
// Resolve a user-supplied label to its registered alias entry. Creo
// uppercases PRO_E_STD_FEATURE_NAME, so inspect_model(features).name differs
// in case from the registered alias; both spellings must resolve to the same
// entry, and callers reading alias metadata must use this canonical lookup
// instead of indexing aliases[] with the raw string (which yields null).
const J *alias_entry(const std::string &label) {
    auto it = aliases.find(label);
    if (it == aliases.end()) {
        std::string lower(label);
        std::transform(lower.begin(), lower.end(), lower.begin(),
                       [](unsigned char c) { return (char)std::tolower(c); });
        if (lower != label)
            it = aliases.find(lower);
    }
    return it == aliases.end() ? nullptr : &it.value();
}
int feature_id(const J &ref) {
    if (ref.is_number_integer())
        return ref.get<int>();
    std::string label = ref.get<std::string>();
    if (!label.empty() && label[0] == '@')
        label = label.substr(1);
    // Some public clients stringify the integer branch of str|int anyOf
    // (BUG-073); digit-only strings cannot be feature labels, so normalize
    // them to feature IDs like the Python-side LoftOp contract does.
    if (!label.empty() && label.find_first_not_of("0123456789") == std::string::npos) {
        errno = 0;
        char *end = nullptr;
        long long id = std::strtoll(label.c_str(), &end, 10);
        if (!errno && end && !*end && id >= 0 && id <= 2147483647LL)
            return (int)id;
        throw std::runtime_error("Sketch feature ID is not a nonnegative 32-bit integer: " + label);
    }
    if (const J *entry = alias_entry(label))
        return entry->at("feature_id").get<int>();
    // A deleted label is a tombstone: it must never resolve to another
    // feature through a later reference (FEAT-027).
    if (feature_tombstones.contains(label))
        throw std::runtime_error("Feature label '" + label +
                                 "' is a tombstone of a deleted feature and cannot be referenced");
    // Cross-transaction lookup: resolve live Creo feature name directly on active `board`
    if (board) {
        struct LiveFeatNameScan {
            std::string want_up;
            int found_id = -1;
        } scan;
        scan.want_up = label;
        std::transform(scan.want_up.begin(), scan.want_up.end(), scan.want_up.begin(),
                       [](unsigned char c) { return (char)std::toupper(c); });
        auto cb = [](ProFeature *f, ProError st, ProAppData d) -> ProError {
            if (st != PRO_TK_NO_ERROR)
                return PRO_TK_NO_ERROR;
            auto *p = static_cast<LiveFeatNameScan *>(d);
            ProName pn = {};
            if (ProModelitemNameGet(f, pn) == PRO_TK_NO_ERROR && pn[0]) {
                std::string s = utf8(pn);
                std::transform(s.begin(), s.end(), s.begin(),
                               [](unsigned char c) { return (char)std::toupper(c); });
                if (s == p->want_up) {
                    p->found_id = f->id;
                    return PRO_TK_USER_ABORT;
                }
            }
            return PRO_TK_NO_ERROR;
        };
        ProSolidFeatVisit((ProSolid)board, cb, nullptr, &scan);
        if (scan.found_id >= 0)
            return scan.found_id;
    }
    std::string known;
    int count = 0;
    for (auto it = aliases.begin(); it != aliases.end() && count < 10; ++it, ++count)
        known += (count ? ", " : "") + it.key();
    throw std::runtime_error(
        "Unknown feature label: " + label +
        (known.empty() ? "; this model has no registered aliases; reference features by "
                         "numeric ID or exact Creo feature name from inspect_model(tree)"
                       : "; available labels: " + known + (aliases.size() > 10 ? ", ..." : "")));
}
ProFeature feature(const J &ref) {
    ProFeature f;
    CK(ProModelitemInit(board, feature_id(ref), PRO_FEATURE, &f));
    return f;
}
std::string type_name(int t) {
    return creov2::feat_type_name(t);
}
