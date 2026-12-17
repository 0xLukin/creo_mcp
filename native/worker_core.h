// worker_core.h - shared execution context for the native worker translation units.
//
// DEV-003/DEV-004: worker.cpp, geometry.cpp, generic.cpp and drawing.cpp were one
// translation unit produced by textual #include. This header carries the small set
// of declarations they genuinely share so each can compile on its own. Definitions
// stay with their owning translation unit; TU-private helpers keep internal linkage.
#pragma once

#ifndef NOMINMAX
#define NOMINMAX
#endif

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <initializer_list>
#include <map>
#include <share.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include <windows.h>
#include <ProToolkit.h>
#include <ProCore.h>
#include <ProView.h>
#include <ProSecdim.h>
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
#include <ProExtrude.h>
#include <ProStdSection.h>
#include <ProSection.h>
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
#include "third_party/json.hpp"

using J = nlohmann::json;
using V = std::array<double, 3>;

struct Plane {
    int id;
    int feature_id = 0;
    std::string name;
    double n[3], o[3];
};
struct FeatureErrorEntry {
    int element, type, error;
};
struct DatumPlaneMeta {
    int feature_id = 0;
    std::string name;
};

inline constexpr int FEATURE_ERROR_SAMPLE_LIMIT = 20;

// --- geometry.cpp: plate state, element-tree helpers and measurements ---
extern FILE *board_log;
extern ProMdl board;
extern int win;
extern std::wstring folder, model_name, template_file;
extern std::string last_toolkit_error;
extern std::string last_feature_errors;
extern std::vector<FeatureErrorEntry> feature_error_entries;
extern int feature_error_total;
extern std::vector<std::string> section_error_messages;
extern int section_error_total;
extern bool section_error_captured;
extern std::vector<Plane> planes;

void log(const char *fmt, ...);
void check(ProError e, const char *op);
#define CK(x) check((x), #x)
ProElement node(ProElement parent, int id);
void integer(ProElement p, int id, int v);
void real(ProElement p, int id, double v);
void text(ProElement p, int id, const wchar_t *v);
ProSelection selection(int id, ProType t);
void ref(ProElement p, int id, ProSelection s);
ProElement get(ProElement root, std::initializer_list<int> ids);
void errors(const ProErrorlist &es);
ProFeature create(ProElement root, ProFeatureCreateOptions opt = PRO_FEAT_CR_NO_OPTS);
void reset_section_error_capture();
void capture_section_error(const char *phase, const char *message);
ProSolidBody active_body();
ProError outline(Pro3dPnt bounds[2]);
nlohmann::json remove_empty_body();
double volume();
ProError geom_cb(ProGeomitem *gi, ProError status, ProAppData data);

// Generated Toolkit constant table (native/constants.inc) stays private to the
// geometry TU; readers ask for the map instead of seeing the include.
const std::map<std::string, int> &creo_mcp_toolkit_constants();

// --- worker.cpp: string/utf-8 helpers and the Creo session attach ---
std::string utf8(const std::wstring &s);
std::wstring wide(const std::string &s);
std::string json_string(const std::wstring &s);
void path(ProPath dest, const std::wstring &value);
ProError connect_creo(ProProcessHandle *process, unsigned int timeout_seconds = 30);

// --- generic.cpp / drawing.cpp job entry points and shared job state ---
int run_generic(const std::wstring &job);
int run_generic_with_session(const std::wstring &job, ProProcessHandle *shared_process);
void reset_generic_job_state();
int run_drawing(const std::wstring &job);

extern J aliases;
extern std::wstring generic_job;
extern J component_sources;
extern J operation_results;
extern int operation_position;
extern J staged_operation_result;
extern bool has_staged_operation_result;

void stage_operation_result(const J &detail);
void append_operation_result(J result);
int generated_identity_index();
V cross(const V &a, const V &b);

J inspection(bool require_healthy = true);
J read_inspection_ref(const J &ref);
void verify_saved(const J &before, const J &after, bool feature_state_commit = false);
void finalize_operation_results(const J &request, bool succeeded, bool rolled_back, bool readonly,
                                bool cleanup_confirmed);

// --- surface_loft.cpp: build identity flags read by wmain's build-info probe ---
const char *creo_mcp_surface_loft_sdk_state();
