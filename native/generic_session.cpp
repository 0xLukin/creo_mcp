// generic_session.cpp - DEV-004 P3: the second half of generic_verify.cpp.
// Shared symbols live in generic_internal.h.
#include "pch.h"
#include "generic_api.h"
#include "generic_internal.h"

void session_assembly_native(const J &request, J &report) {
    const J &choice = request.at("session_assembly");
    std::wstring requested = wide(choice.at("name").get<std::string>());
    if (requested.empty())
        throw std::runtime_error("SESSION_ASSEMBLY_NAME_REQUIRED: pass the resident "
                                 "assembly name from creo_list_session_models");
    ProName name = {};
    wcscpy_s(name, requested.c_str());
    ProMdl mdl = nullptr;
    ProError found = ProMdlInit(name, PRO_MDL_ASSEMBLY, &mdl);
    if (found == PRO_TK_E_NOT_FOUND)
        throw std::runtime_error("SESSION_ASSEMBLY_NOT_FOUND: no resident assembly with that name; "
                                 "select one from creo_list_session_models");
    check(found, "ProMdlInit");
    ProMdlType kind = PRO_MDL_ASSEMBLY;
    check(ProMdlTypeGet(mdl, &kind), "ProMdlTypeGet");
    if (kind != PRO_MDL_ASSEMBLY)
        throw std::runtime_error("SESSION_ASSEMBLY_TYPE_MISMATCH: the resident model "
                                 "with that name is not an assembly");
    ProMdl current = nullptr;
    int current_code = ProMdlCurrentGet(&current);
    AssemblyWalkState walk;
    walk.budget = 4096;
    // Query the root length unit before the walk: it decides whether the
    // normalized root chain is interpretable at all. The shared root
    // initialization ties the root chain validity to the real root unit and
    // marks an unknown root unit incomplete up front, so even an empty tree
    // is globally incomplete then.
    InspectionLengthUnits root_units = inspect_length_units(mdl);
    MillimeterScale root_scale = length_scale_to_mm(mdl, root_units);
    WalkContext context;
    context.owner = (ProSolid)mdl;
    context.walk = &walk;
    context.current = current;
    context.current_code = current_code;
    walk.init_root_chain(context.chain, root_scale);
    // A failed root visit makes the report incomplete (root_visit_code)
    // instead of throwing away the whole inspection.
    int root_visit_code =
        ProSolidFeatVisit(context.owner, assembly_feature_callback, nullptr, (ProAppData)&context);
    if (root_visit_code)
        walk.record_root_visit_failure();
    J root = observe_session_model(mdl, "assembly", current, current_code);
    root["length_unit"] = length_unit_json(root_units, root_scale);
    report.update(
        {{"success", true},
         {"assembly", root},
         {"components", walk.components},
         {"component_count", walk.components.size()},
         {"truncated", walk.truncated},
         {"depth_limited", walk.depth_limited},
         {"root_visit_code", root_visit_code},
         {"incomplete", walk.incomplete},
         {"complete", walk.complete(root_scale.known)},
         {"transform_convention",
          "row-vector 4x4 matrices in Creo ProMatrix order (p' = p * M); translation occupies "
          "the last row; transform_to_parent and transform_to_root are normalized full "
          "coordinate maps with input and output coordinates in millimeters; "
          "transform_to_parent_raw and transform_to_root_raw keep the raw Creo matrices "
          "mapping member-solid coordinates (member length unit) into owner/root-solid "
          "coordinates (owner/root length unit); per-node units.component/units.parent and "
          "assembly.length_unit carry the real unit names, query codes and millimeter scales "
          "and are null when unknown - normalized transforms are then null too instead of "
          "pretending millimeters; constraint offsets stay in the owning assembly length "
          "unit; raw cross-unit matrix semantics follow the local SDK member-transform "
          "documentation and remain pending real mixed-unit machine verification"},
         {"readonly_note", "inspection only: no component loading, activation, "
                           "regeneration, save, adoption or managed revision"}});
}

// FEAT-046: explicit, evidence-bound erasure of selected session models.
// No saves and no disk deletion; assemblies erase before their components;
// every item re-verifies identity, modification state and references, and
// each erasure is confirmed absent through two independent queries before
// success is reported. The whole job runs under one Toolkit channel lock.
struct EraseModel {
    std::wstring name;
    std::string model_type;
    std::string key; // lowercase name + "|" + family (part|assembly)
    ProMdl mdl = nullptr;
    ProPath origin = {};
    bool modified = false;
    bool has_origin = false;
};

static std::string erase_family(const std::string &model_type) {
    return model_type == "assembly" ? "assembly" : "part";
}

static std::string erase_key(const std::wstring &name, const std::string &model_type) {
    std::string lowered;
    for (wchar_t c : name)
        lowered += static_cast<char>(towlower(c));
    return lowered + "|" + erase_family(model_type);
}

// BUG-240 / gap 5.7: a failed first wall leaves a never-saved model created
// from this service's template in the session; it then blocks the same name on
// retry ("New model name already exists in the Creo session"). This profile
// proves "no geometry": only datum/reference features exist. An explicit
// allow_empty_managed inspect/apply may erase such a model, and nothing else is
// widened: a managed model with any non-reference feature stays blocked.
struct EraseFeatureProfile {
    int geometry = 0;
    bool query_ok = true;
};

static ProError erase_geometry_feat_cb(ProFeature *feature, ProError status, ProAppData data) {
    auto *profile = static_cast<EraseFeatureProfile *>(data);
    if (status || !feature) {
        profile->query_ok = false;
        return PRO_TK_NO_ERROR;
    }
    ProFeattype type;
    if (ProFeatureTypeGet(feature, &type) != PRO_TK_NO_ERROR) {
        profile->query_ok = false;
        return PRO_TK_NO_ERROR;
    }
    switch (type) {
    case PRO_FEAT_DATUM:
    case PRO_FEAT_DATUM_AXIS:
    case PRO_FEAT_DATUM_POINT:
    case PRO_FEAT_CSYS:
    case PRO_FEAT_ANNOTATION:
        break;
    default:
        ++profile->geometry;
        break;
    }
    return PRO_TK_NO_ERROR;
}

// A model's own saved file carries its name plus the type and numeric version
// (``name.prt.2``). Only that name counts as saved since creation; a template
// copy inherits the template's origin and must not be read as this model's file.
static bool erase_never_saved(const EraseModel &model) {
    if (!model.has_origin)
        return true;
    std::wstring stem = std::filesystem::path(model.origin).stem().wstring();
    std::filesystem::path inner(stem);
    std::wstring extension = inner.extension().wstring();
    if (_wcsicmp(extension.c_str(), L".prt") == 0 || _wcsicmp(extension.c_str(), L".asm") == 0)
        stem = inner.stem().wstring();
    return _wcsicmp(stem.c_str(), model.name.c_str()) != 0;
}

static bool erase_empty_profile(const EraseModel &model, EraseFeatureProfile &profile) {
    profile = EraseFeatureProfile();
    if (model.model_type == "assembly")
        return false;
    ProError code =
        ProSolidFeatVisit((ProSolid)model.mdl, erase_geometry_feat_cb, nullptr, &profile);
    if (!profile.query_ok)
        return false;
    return (code == PRO_TK_NO_ERROR || code == PRO_TK_E_NOT_FOUND) && profile.geometry == 0;
}

// One dependency enumeration over every session part/assembly: each entry maps
// a session key to the set of session keys it depends on.
static std::map<std::string, std::vector<std::string>> session_dependency_graph(
    const std::vector<EraseModel> &models, J &query_errors) {
    std::map<std::string, std::vector<std::string>> graph;
    for (const auto &model : models) {
        ProMdlnameShortdata *names = nullptr;
        ProMdlfileType *types = nullptr;
        int count = 0;
        ProError code = ProMdlDependenciesDataList(model.mdl, &names, &types, &count);
        if (code == PRO_TK_E_NOT_FOUND) {
            graph[model.key] = {};
            continue;
        }
        if (code != PRO_TK_NO_ERROR) {
            query_errors.push_back({{"key", model.key}, {"code", code}});
            graph[model.key] = {};
            continue;
        }
        try {
            std::vector<std::string> dependencies;
            for (int i = 0; i < count; ++i) {
                std::string family = types[i] == PRO_MDLFILE_ASSEMBLY ? "assembly" : "part";
                dependencies.push_back(erase_key(std::wstring(names[i].name), family));
            }
            graph[model.key] = dependencies;
        } catch (...) {
            ProArrayFree((ProArray *)&names);
            ProArrayFree((ProArray *)&types);
            throw;
        }
        ProArrayFree((ProArray *)&names);
        ProArrayFree((ProArray *)&types);
    }
    return graph;
}

void session_erase_native(const J &request, J &report) {
    const J &choice = request.at("session_erase");
    const std::string action = choice.at("action");
    if (action != "inspect" && action != "apply")
        throw std::runtime_error("Unknown session-erase action");
    generic_stage("session_erase_inventory");
    SessionInventory inventory;
    collect_session_models(inventory);
    if (!inventory.type_errors.empty() || inventory.truncated)
        throw std::runtime_error(
            "SESSION_ENUMERATION_INCOMPLETE: the session inventory could not be "
            "completed, so erase preconditions cannot be proven; nothing was erased");
    // Fresh handles for every session part/assembly (the inventory above only
    // keeps names).
    ProMdl current = nullptr;
    int current_code = ProMdlCurrentGet(&current);
    std::vector<EraseModel> session;
    std::vector<std::wstring> managed_roots;
    if (choice.contains("managed_roots"))
        for (const auto &root : choice.at("managed_roots"))
            managed_roots.push_back(wide(root.get<std::string>()));
    for (const auto &pair : std::initializer_list<std::pair<ProMdlType, const char *>>{
             {PRO_MDL_PART, "part"}, {PRO_MDL_ASSEMBLY, "assembly"}}) {
        ProMdl *list = nullptr;
        int count = 0;
        ProError listed = ProSessionMdlList(pair.first, &list, &count);
        if (listed == PRO_TK_E_NOT_FOUND)
            continue;
        check(listed, "ProSessionMdlList(erase)");
        try {
            for (int i = 0; i < count; ++i) {
                EraseModel model;
                model.model_type = pair.second;
                if (pair.first == PRO_MDL_PART) {
                    ProMdlsubtype subtype;
                    if (!ProMdlSubtypeGet(list[i], &subtype) &&
                        subtype == PROMDLSTYPE_PART_SHEETMETAL)
                        model.model_type = "sheetmetal";
                }
                ProMdlName name = {};
                if (!ProMdlMdlnameGet(list[i], name))
                    model.name = name;
                ProError oc = ProMdlOriginGet(list[i], model.origin);
                model.has_origin = !oc && model.origin[0] != 0;
                ProBoolean modified = PRO_B_FALSE;
                model.modified =
                    !ProMdlModificationVerify(list[i], &modified) && modified == PRO_B_TRUE;
                model.mdl = list[i];
                model.key = erase_key(model.name, model.model_type);
                session.push_back(model);
            }
        } catch (...) {
            if (list)
                ProArrayFree((ProArray *)&list);
            throw;
        }
        if (list)
            CK(ProArrayFree((ProArray *)&list));
    }
    auto find = [&](const std::wstring &name, const std::string &model_type) {
        std::string wanted = erase_key(name, model_type);
        const EraseModel *found = nullptr;
        for (const auto &model : session)
            if (model.key == wanted) {
                if (found)
                    throw std::runtime_error(
                        "SESSION_ERASE_AMBIGUOUS: more than one session model matches a "
                        "target; refuse instead of picking one");
                found = &model;
            }
        return found;
    };
    auto is_managed = [&](const EraseModel &model) {
        for (const auto &root : managed_roots) {
            std::wstring prefix = root;
            if (!prefix.empty() && prefix.back() != L'\\')
                prefix += L"\\";
            if (!_wcsnicmp(model.origin, prefix.c_str(), prefix.size()))
                return true;
        }
        return false;
    };

    J targets = J::array();
    std::vector<const EraseModel *> manifest;
    const bool allow_empty_managed = choice.value("allow_empty_managed", false);
    for (const auto &target : choice.at("targets")) {
        std::wstring name = wide(target.at("name").get<std::string>());
        std::string model_type = target.value("model_type", "part");
        const EraseModel *model = find(name, model_type);
        J entry = {{"name", utf8(name)}, {"model_type", model_type}};
        if (!model) {
            entry["blocked"] = {{"reason", "not_in_session"},
                                {"message", "No session model matches this name and type"}};
        } else {
            int id = -1;
            ProMdlIdGet(model->mdl, &id);
            EraseFeatureProfile profile;
            const bool empty_profile = erase_empty_profile(*model, profile);
            const bool never_saved = erase_never_saved(*model);
            const bool empty_managed =
                allow_empty_managed && is_managed(*model) && !model->modified && empty_profile;
            entry.update({
                {"session_model_id", id},
                {"origin", model->has_origin ? J(utf8(model->origin)) : J(nullptr)},
                {"modified", model->modified},
                {"is_current", current_code ? J(nullptr) : J(model->mdl == current)},
                {"geometry_feature_count", profile.geometry},
                {"geometry_feature_count_known", profile.query_ok},
                {"saved_since_creation", !never_saved},
                {"empty_managed", empty_managed},
            });
            if (!model->has_origin)
                entry["blocked"] = {{"reason", "never_saved"},
                                    {"message",
                                     "The model has no saved origin; explicit erase covers "
                                     "saved session objects only"}};
            else if (empty_managed)
                manifest.push_back(model);
            else if (model->modified)
                // BUG-106: the refusal is only half the story. Saving in the
                // GUI clears the dirty flag, but the inspect/apply cycle then
                // has to be repeated, or the same block comes back.
                entry["blocked"] = {
                    {"reason", "modified"},
                    {"message",
                     "The model has unsaved changes; save it in Creo (File > Save) or "
                     "discard the changes there, then call "
                     "creo_erase_session_models(action='inspect') again and apply the same "
                     "targets. Erasing does not save or discard for you. A managed leftover "
                     "with no geometry features and no unsaved changes can be erased with "
                     "allow_empty_managed=true"}};
            else if (is_managed(*model))
                entry["blocked"] = {
                    {"reason", allow_empty_managed ? "managed_not_empty" : "managed"},
                    {"message",
                     allow_empty_managed
                         ? "The model belongs to this service's managed output and contains "
                           "geometry; allow_empty_managed only covers an unmodified managed "
                           "model with no geometry features. Use creo_reconcile_model for a "
                           "managed model with geometry"
                         : "The model belongs to this service's managed output; use "
                           "creo_reconcile_model instead of erasing it here. If it is an empty "
                           "leftover with no geometry features and no unsaved changes, inspect "
                           "again with allow_empty_managed=true"}};
            else
                manifest.push_back(model);
        }
        targets.push_back(entry);
    }
    // Bind a reference: json value semantics would detach every later update
    // of the summary from the report.
    report["session_erase"] = {{"targets", targets}, {"action", action}};
    J &summary = report["session_erase"];
    if (action == "inspect") {
        // Reference graph over the whole session: an outside model referencing
        // a manifest target, or a cycle inside the manifest, blocks erasure.
        generic_stage("session_erase_reference_check");
        J query_errors = J::array();
        auto graph = session_dependency_graph(session, query_errors);
        if (!query_errors.empty())
            throw std::runtime_error(
                "SESSION_ERASE_DEPENDENCY_QUERY_FAILED: dependency enumeration "
                "failed for at least one session model; preconditions cannot be "
                "proven; nothing was erased");
        std::set<std::string> manifest_keys;
        for (const EraseModel *model : manifest)
            manifest_keys.insert(model->key);
        bool blocked = false;
        for (auto &entry : targets)
            if (!entry.contains("blocked")) {
                std::string key = erase_key(wide(entry["name"].get<std::string>()),
                                            entry["model_type"].get<std::string>());
                for (const auto &[holder, dependencies] : graph) {
                    if (manifest_keys.count(holder))
                        continue;
                    for (const auto &dependency : dependencies)
                        if (dependency == key) {
                            blocked = true;
                            entry["blocked"] = {
                                {"reason", "referenced_outside_manifest"},
                                {"message",
                                 "A session model outside the erase manifest references "
                                 "this target; add it to the manifest or erase it in Creo"}};
                        }
                }
            }
        // Topological erase order: a model no in-manifest model depends on
        // goes first; dependents always erase before their dependencies.
        std::map<std::string, int> dependents;
        for (const auto &key : manifest_keys)
            dependents[key] = 0;
        for (const auto &key : manifest_keys)
            for (const auto &dependency : graph[key])
                if (dependents.count(dependency))
                    dependents[dependency] += 1;
        std::vector<std::string> order;
        std::set<std::string> placed;
        while (order.size() < manifest_keys.size()) {
            bool progressed = false;
            for (const auto &key : manifest_keys) {
                if (placed.count(key) || dependents[key] > 0)
                    continue;
                placed.insert(key);
                order.push_back(key);
                for (const auto &dependency : graph[key])
                    if (dependents.count(dependency))
                        dependents[dependency] -= 1;
                progressed = true;
            }
            if (!progressed) {
                summary.update({
                    {"available", false},
                    {"reason_code", "dependency_cycle"},
                    {"message", "The manifest contains a dependency cycle; no erase order "
                                "exists; nothing was erased"},
                });
                return;
            }
        }
        J erase_order = J::array();
        for (const auto &key : order) {
            for (const auto &entry : targets)
                if (!entry.contains("blocked") &&
                    erase_key(wide(entry["name"].get<std::string>()),
                              entry["model_type"].get<std::string>()) == key)
                    erase_order.push_back({{"name", entry["name"]},
                                           {"model_type", entry["model_type"]},
                                           {"origin", entry["origin"]},
                                           {"modified", entry["modified"]},
                                           {"empty_managed", entry["empty_managed"]}});
        }
        J remaining = J::array();
        for (const auto &model : session) {
            if (!manifest_keys.count(model.key))
                remaining.push_back({{"name", utf8(model.name)},
                                     {"model_type", model.model_type},
                                     {"modified", model.modified}});
        }
        bool any_blocked = false;
        for (const auto &entry : targets)
            if (entry.contains("blocked"))
                any_blocked = true;
        summary.update({
            {"available", !any_blocked},
            {"allow_empty_managed", allow_empty_managed},
            {"reason_code", any_blocked ? J("blocked_targets") : J(nullptr)},
            {"erase_order", erase_order},
            {"remaining_after", remaining},
            {"message", any_blocked ? "One or more targets are blocked; nothing was erased; "
                                      "resolve the blocking reasons and inspect again"
                                    : "Erase plan verified; apply with the evidence token to "
                                      "execute exactly this manifest"},
        });
        report["success"] = true;
        return;
    }

    // apply: execute exactly the manifest from the token, one item at a time.
    generic_stage("session_erase_apply");
    J erased = J::array();
    J unconfirmed = nullptr;
    std::set<std::string> done;
    for (const auto &item : choice.at("erase_order")) {
        std::wstring name = wide(item.at("name").get<std::string>());
        std::string model_type = item.at("model_type");
        std::string key = erase_key(name, model_type);
        const EraseModel *model = find(name, model_type);
        if (!model) {
            if (done.empty())
                throw std::runtime_error(
                    "SESSION_ERASE_IDENTITY_CHANGED: the first manifest item is no "
                    "longer in the session; refuse instead of erasing a changed "
                    "session; nothing was erased");
            unconfirmed = {{"name", item.at("name")},
                           {"stage", "relocate"},
                           {"message", "The item disappeared from the session before its "
                                       "turn; earlier items stay erased"}};
            break;
        }
        EraseFeatureProfile profile;
        const bool empty_managed_now = allow_empty_managed && item.value("empty_managed", false) &&
                                       is_managed(*model) && !model->modified &&
                                       erase_empty_profile(*model, profile);
        if (allow_empty_managed && item.value("empty_managed", false) && !empty_managed_now) {
            unconfirmed = {{"name", item.at("name")},
                           {"stage", "empty_managed_recheck"},
                           {"message", "The item no longer proves an empty, never-saved managed "
                                       "model (it now has geometry, was saved, or left the managed "
                                       "output); it was not erased; earlier items stay erased"}};
            break;
        }
        if (model->modified && !empty_managed_now) {
            unconfirmed = {{"name", item.at("name")},
                           {"stage", "modification_recheck"},
                           {"message", "The item reports unsaved changes now; it was not "
                                       "erased; earlier items stay erased"}};
            break;
        }
        std::wstring expected = wide(item.at("origin").get<std::string>());
        if (model->has_origin && _wcsicmp(model->origin, expected.c_str())) {
            unconfirmed = {{"name", item.at("name")},
                           {"stage", "origin_recheck"},
                           {"message", "The item's origin changed since the token was "
                                       "issued; it was not erased; earlier items stay "
                                       "erased"}};
            break;
        }
        if (is_managed(*model) && !empty_managed_now) {
            unconfirmed = {{"name", item.at("name")},
                           {"stage", "managed_recheck"},
                           {"message", "The item now looks managed by this service; it "
                                       "was not erased; earlier items stay erased"}};
            break;
        }
        CK(ProMdlErase(model->mdl));
        // Confirm absence through two independent queries; a zero return from
        // ProMdlErase alone never reports success.
        ProMdl probe = nullptr;
        ProName locate = {};
        wcsncpy_s(locate, model->name.c_str(), _TRUNCATE);
        ProError first =
            ProMdlInit(locate, model_type == "assembly" ? PRO_MDL_ASSEMBLY : PRO_MDL_PART, &probe);
        ProMdl *residue = nullptr;
        int residue_count = 0;
        ProError listed = ProSessionMdlList(
            model_type == "assembly" ? PRO_MDL_ASSEMBLY : PRO_MDL_PART, &residue, &residue_count);
        bool absent = first == PRO_TK_E_NOT_FOUND;
        if (listed == PRO_TK_NO_ERROR) {
            for (int i = 0; i < residue_count && absent; ++i) {
                ProMdlName other = {};
                if (!ProMdlMdlnameGet(residue[i], other) && !_wcsicmp(other, model->name.c_str()))
                    absent = false;
            }
            ProArrayFree((ProArray *)&residue);
        } else if (listed != PRO_TK_E_NOT_FOUND) {
            check(listed, "ProSessionMdlList(erase-confirm)");
        }
        if (!absent) {
            unconfirmed = {{"name", item.at("name")},
                           {"stage", "absence_confirmation"},
                           {"message", "ProMdlErase returned success but the model is "
                                       "still observable in the session; it stays listed "
                                       "as not confirmed erased"}};
            break;
        }
        done.insert(key);
        erased.push_back({{"name", item.at("name")},
                          {"model_type", model_type},
                          {"empty_managed", item.value("empty_managed", false)}});
    }
    SessionInventory after;
    collect_session_models(after);
    J remaining_after = J::array();
    for (const auto &item2 : after.models)
        remaining_after.push_back(item2);
    summary.update({
        {"erased", erased},
        {"unconfirmed", unconfirmed},
        {"remaining_after", remaining_after},
        {"stopped_early", !unconfirmed.is_null()},
        {"message", unconfirmed.is_null()
                        ? "Manifest erased and confirmed absent; nothing was saved and "
                          "no disk file was deleted"
                        : "Erasure stopped at an item; erased items stay erased; "
                          "unconfirmed and remaining items are listed explicitly"},
    });
    report["success"] = unconfirmed.is_null();
    if (!unconfirmed.is_null())
        report["message"] = summary["message"];
}

// BUG-096 (Q03/E): failed new-model orphan cleanup. A failed "new" job leaves
// an unsaved session object that blocks the next same-name model ("New model
// name already exists in the Creo session"). Cleanup erases at most the single
// object proven to be the one this job created (ProMdlnameCopy handle + id),
// after re-checking identity and dependencies, inside the same Toolkit lock.
// Vetoes keep the object and the receipt says why; nothing is erased without
// proof. Reasons mirror src/creo_v2/failed_model_cleanup.py and
// tests/unit/test_failed_model_cleanup.py. This is NOT the restore-checkpoint
// rollback (rollback_* keeps its old meaning) and never touches
// unknown/recovery protection: no erase_all, no adoption, no retries.
// NewModelEvidence is declared in generic_internal.h (run_generic reads it).
NewModelEvidence new_model_evidence;

J cleanup_receipt(bool attempted, const std::string &status, const std::string &reason,
                  J erase_code, bool absence_verified) {
    return {{"attempted", attempted},
            {"status", status},
            {"reason", reason},
            {"erase_code", erase_code},
            {"absence_verified", absence_verified}};
}

// Two independent absence queries (the session_erase_native apply pattern):
// a name lookup plus a session-list scan. Returns true only when both run and
// agree the name is gone; query_ok reports whether both queries returned.
static bool confirm_name_absent(const std::wstring &name, ProMdlType mdltype, bool &query_ok) {
    query_ok = true;
    ProMdl probe = nullptr;
    ProName locate = {};
    wcsncpy_s(locate, name.c_str(), _TRUNCATE);
    ProError first = ProMdlInit(locate, mdltype, &probe);
    if (first == PRO_TK_NO_ERROR)
        return false;
    if (first != PRO_TK_E_NOT_FOUND) {
        query_ok = false;
        return false;
    }
    ProMdl *residue = nullptr;
    int residue_count = 0;
    ProError listed = ProSessionMdlList(mdltype, &residue, &residue_count);
    if (listed == PRO_TK_E_NOT_FOUND)
        return true;
    if (listed != PRO_TK_NO_ERROR) {
        query_ok = false;
        return false;
    }
    bool absent = true;
    for (int i = 0; i < residue_count; ++i) {
        ProMdlName other = {};
        if (!ProMdlMdlnameGet(residue[i], other) && !_wcsicmp(other, name.c_str()))
            absent = false;
    }
    ProArrayFree((ProArray *)&residue);
    return absent;
}

// Inbound references from other session models. query_ok reports whether every
// dependency enumeration returned; an error means safety cannot be proven.
static bool referenced_by_other_model(const std::wstring &name, ProMdlType mdltype, ProMdl self,
                                      bool &query_ok) {
    query_ok = true;
    std::string family = mdltype == PRO_MDL_ASSEMBLY ? "assembly" : "part";
    std::string key = erase_key(name, family);
    bool referenced = false;
    for (ProMdlType type : {PRO_MDL_PART, PRO_MDL_ASSEMBLY}) {
        ProMdl *list = nullptr;
        int count = 0;
        ProError listed = ProSessionMdlList(type, &list, &count);
        if (listed == PRO_TK_E_NOT_FOUND)
            continue;
        if (listed != PRO_TK_NO_ERROR) {
            query_ok = false;
            return referenced;
        }
        for (int i = 0; i < count; ++i) {
            if (list[i] == self)
                continue;
            ProMdlnameShortdata *names = nullptr;
            ProMdlfileType *types = nullptr;
            int dep_count = 0;
            ProError code = ProMdlDependenciesDataList(list[i], &names, &types, &dep_count);
            if (code == PRO_TK_E_NOT_FOUND)
                continue;
            if (code != PRO_TK_NO_ERROR) {
                query_ok = false;
                ProArrayFree((ProArray *)&list);
                return referenced;
            }
            for (int j = 0; j < dep_count; ++j) {
                std::string dep_family = types[j] == PRO_MDLFILE_ASSEMBLY ? "assembly" : "part";
                if (erase_key(std::wstring(names[j].name), dep_family) == key)
                    referenced = true;
            }
            ProArrayFree((ProArray *)&names);
            ProArrayFree((ProArray *)&types);
        }
        ProArrayFree((ProArray *)&list);
    }
    return referenced;
}

J failed_model_cleanup_receipt(const J &request, bool connected) {
    if (!request.is_object() || !request.value("new", false))
        return cleanup_receipt(false, "skipped", "not_new_model_job", nullptr, false);
    if (!connected)
        return cleanup_receipt(false, "skipped", "no_session_lookup", nullptr, false);
    std::string model_type = "part";
    if (request.contains("model") && request["model"].is_object())
        model_type = request["model"].value("model_type", "part");
    ProMdlType mdltype = model_type == "assembly" ? PRO_MDL_ASSEMBLY : PRO_MDL_PART;
    ProName locate = {};
    wcsncpy_s(locate, model_name.c_str(), _TRUNCATE);
    ProMdl found = nullptr;
    ProError code = ProMdlInit(locate, mdltype, &found);
    if (code == PRO_TK_E_NOT_FOUND) {
        // Nothing holds the name; the absence queries must run and agree
        // before the receipt may claim absence_verified.
        bool query_ok = false;
        bool absent = confirm_name_absent(model_name, mdltype, query_ok);
        if (!query_ok || !absent)
            return cleanup_receipt(true, "skipped", "safety_query_failed", nullptr, false);
        return cleanup_receipt(true, "skipped",
                               new_model_evidence.created ? "orphan_already_absent"
                                                          : "no_orphan_created",
                               nullptr, true);
    }
    if (code != PRO_TK_NO_ERROR)
        return cleanup_receipt(true, "skipped", "safety_query_failed", nullptr, false);
    // Collect every probe before the veto chain so a failed query is always
    // reported as safety_query_failed and never as a specific veto it could
    // not prove (mirrors evaluate_candidate's precedence).
    bool safety_query_failed = false;
    bool identity_matches = false;
    int found_id = -1;
    if (ProMdlIdGet(found, &found_id) == PRO_TK_NO_ERROR)
        identity_matches = new_model_evidence.id_known && found_id == new_model_evidence.id;
    else
        safety_query_failed = true;
    bool never_saved = false;
    ProPath origin = {};
    ProError origin_code = ProMdlOriginGet(found, origin);
    if (origin_code == PRO_TK_NO_ERROR) {
        // A model created by ProMdlnameCopy inherits the template's origin
        // path. That is not a save of this model: only an origin whose file
        // stem is this model's own name counts as saved_since_creation.
        std::wstring origin_stem = std::filesystem::path(origin).stem().wstring();
        never_saved = origin[0] == 0 || _wcsicmp(origin_stem.c_str(), model_name.c_str()) != 0;
    } else if (origin_code != PRO_TK_E_NOT_FOUND)
        safety_query_failed = true;
    bool window_open = false;
    int window_id = -1;
    ProError window_code = ProMdlWindowGet(found, &window_id);
    if (window_code == PRO_TK_NO_ERROR)
        window_open = true;
    else if (window_code != PRO_TK_E_NOT_FOUND)
        safety_query_failed = true;
    bool user_modified = false;
    ProBoolean modified = PRO_B_FALSE;
    if (ProMdlModificationVerify(found, &modified) == PRO_TK_NO_ERROR) {
        // The job's own writes (creation copy, plan operations) are not user
        // edits. Without that attribution a flagged model is kept.
        if (modified == PRO_B_TRUE && !new_model_evidence.ops_mutated)
            user_modified =
                !(new_model_evidence.baseline_known && new_model_evidence.baseline_modified);
    } else
        safety_query_failed = true;
    bool refer_ok = true;
    bool referenced = referenced_by_other_model(model_name, mdltype, found, refer_ok);
    if (!refer_ok)
        safety_query_failed = true;
    if (!new_model_evidence.created)
        return cleanup_receipt(true, "skipped", "preexisting_same_name", nullptr, false);
    if (safety_query_failed)
        return cleanup_receipt(true, "skipped", "safety_query_failed", nullptr, false);
    if (!identity_matches)
        return cleanup_receipt(true, "skipped", "identity_changed", nullptr, false);
    if (!never_saved)
        return cleanup_receipt(true, "skipped", "saved_since_creation", nullptr, false);
    if (window_open)
        return cleanup_receipt(true, "skipped", "window_open", nullptr, false);
    if (user_modified)
        return cleanup_receipt(true, "skipped", "user_modified", nullptr, false);
    if (referenced)
        return cleanup_receipt(true, "skipped", "referenced_by_other", nullptr, false);
    ProError erase_code = ProMdlErase(found);
    if (erase_code != PRO_TK_NO_ERROR)
        return cleanup_receipt(true, "failed", "erase_failed", J(erase_code), false);
    // Identity matched the recorded creation handle: the erased object was
    // this run's own model; nothing later in the tail reads board.
    board = nullptr;
    bool query_ok = false;
    bool absent = confirm_name_absent(model_name, mdltype, query_ok);
    if (!query_ok || !absent)
        return cleanup_receipt(true, "unknown", "erase_unconfirmed", J(0), false);
    return cleanup_receipt(true, "erased", "cleaned", J(0), true);
}

static int components_total = 0;
static int components_missing = 0;
static ProError component_probe(ProFeature *feature, ProError status, ProAppData) {
    if (status)
        return status;
    ProFeattype type;
    if (ProFeatureTypeGet(feature, &type))
        return PRO_TK_NO_ERROR;
    if (type != PRO_FEAT_COMPONENT)
        return PRO_TK_NO_ERROR;
    components_total++;
    ProMdl component = nullptr;
    if (ProAsmcompMdlGet((ProAsmcomp *)feature, &component) != PRO_TK_NO_ERROR)
        components_missing++;
    return PRO_TK_NO_ERROR;
}

// Read-only retrieval and display of an existing on-disk native model. The file
// is never saved, erased, renamed or adopted; success creates no managed model.
void open_file_native(const J &request, J &report) {
    const J &choice = request.at("open_file");
    std::wstring requested = wide(choice.at("requested_path").get<std::string>());
    std::wstring selected = wide(choice.at("selected_file").get<std::string>());
    bool assembly = choice.at("model_kind").get<std::string>() == "assembly";
    std::filesystem::path file_path(selected);
    std::wstring base = file_path.filename().wstring();
    if (size_t dot = base.rfind(L'.'); dot != std::wstring::npos) {
        std::wstring tail = base.substr(dot + 1);
        if (!tail.empty() && tail.find_first_not_of(L"0123456789") == std::wstring::npos)
            base = base.substr(0, dot);
        if (dot = base.rfind(L'.'); dot != std::wstring::npos) {
            std::wstring ext = base.substr(dot + 1);
            if (!_wcsicmp(ext.c_str(), L"prt") || !_wcsicmp(ext.c_str(), L"asm"))
                base = base.substr(0, dot);
        }
    }
    if (base.empty() || base.find_first_of(L".") != std::wstring::npos)
        throw std::runtime_error("Cannot derive a model name from the selected file path");
    J summary = {{"requested_path", utf8(requested)},
                 {"selected_file", utf8(selected)},
                 {"model_kind", assembly ? "assembly" : "part"},
                 {"model_name", utf8(base)}};
    report["open_file"] = summary;
    // Pre-checks and retrieval share one Toolkit channel: the session state the
    // checks observed is the state retrieval starts from.
    generic_stage("open_file_session_check");
    SessionInventory inventory;
    collect_session_models(inventory);
    if (!inventory.type_errors.empty() || inventory.truncated) {
        report["session_inventory"] = {{"type_errors", inventory.type_errors},
                                       {"truncated", inventory.truncated}};
        throw std::runtime_error(
            "SESSION_ENUMERATION_INCOMPLETE: the session inventory could not be "
            "completed, so open-file preconditions cannot be proven; no file was "
            "retrieved");
    }
    for (const auto &item : inventory.models) {
        if (item["name"].is_null())
            continue;
        bool same_name = !_wcsicmp(wide(item["name"].get<std::string>()).c_str(), base.c_str());
        std::string kind = item["model_type"];
        bool same_family = assembly ? kind == "assembly" : (kind == "part" || kind == "sheetmetal");
        if (same_name && same_family) {
            report["open_file"]["conflicting_session_model"] = item;
            throw std::runtime_error(
                "SESSION_NAME_CONFLICT: a " + kind +
                " model with this name is already in the Creo session; the file was "
                "not retrieved. Close or erase it in Creo first, or switch to it "
                "directly. A previously retrieved assembly may have loaded this "
                "name as a dependency (check creo_list_session_models; assembly "
                "components stay in the session even after their window closes)");
        }
    }
    if (assembly) {
        for (const auto &item : inventory.models) {
            std::string kind = item["model_type"];
            if (kind == "part" || kind == "sheetmetal" || kind == "assembly")
                throw std::runtime_error(
                    "ASSEMBLY_REQUIRES_EMPTY_SESSION: the session already holds a "
                    "part or assembly; assembly retrieval needs a session without "
                    "parts/assemblies so partial loading stays observable. No file "
                    "was retrieved");
        }
    }
    generic_stage("open_file_retrieve");
    ProMdl opened = nullptr;
    ProPath file;
    path(file, selected);
    ProError load_code = ProMdlFiletypeLoad(file, PRO_MDLFILE_UNUSED, PRO_B_FALSE, &opened);
    if (load_code != PRO_TK_NO_ERROR) {
        // Retrieval of an incomplete assembly can leave components in the session.
        // Report them explicitly; the missing-component list is unknown to Toolkit.
        SessionInventory after;
        collect_session_models(after);
        J remaining = J::array();
        for (const auto &item : after.models) {
            std::string kind = item["model_type"];
            if (kind == "part" || kind == "sheetmetal" || kind == "assembly")
                remaining.push_back(item);
        }
        report["loaded"] = false;
        report["open_file"]["loaded"] = false;
        report["open_file"]["missing_components"] = "unknown";
        report["open_file"]["remaining_session_models"] = remaining;
        report["open_file"]["remaining_models_note"] =
            "retrieval failed; listed part/assembly objects may be partial residues of "
            "this attempt and are not erased automatically";
        throw std::runtime_error(
            "RETRIEVE_FAILED: ProMdlFiletypeLoad returned " + std::to_string(load_code) +
            " for the selected file; assemblies failing here usually miss components "
            "(list unavailable, marked unknown). Inspect remaining_session_models; "
            "nothing was saved or erased");
    }
    report["loaded"] = true;
    report["open_file"]["loaded"] = true;
    ProMdlType kind = PRO_MDL_PART;
    check(ProMdlTypeGet(opened, &kind), "ProMdlTypeGet");
    if (kind != (assembly ? PRO_MDL_ASSEMBLY : PRO_MDL_PART)) {
        report["open_file"]["actual_model_type_code"] = kind;
        throw std::runtime_error(
            "MODEL_TYPE_MISMATCH: the retrieved file is not the requested model kind; "
            "the loaded object stays in the session, nothing was saved or erased");
    }
    if (assembly) {
        // Toolkit retrieves an incomplete assembly without error; the component
        // features exist but their models stay unresolved. Refuse to report a
        // complete open in that case and leave the residues observable.
        generic_stage("open_file_component_check");
        components_total = 0;
        components_missing = 0;
        check(ProSolidFeatVisit((ProSolid)opened, component_probe, nullptr, nullptr),
              "ProSolidFeatVisit");
        report["open_file"]["component_count"] = components_total;
        if (components_missing > 0) {
            SessionInventory after;
            collect_session_models(after);
            J remaining = J::array();
            for (const auto &item : after.models) {
                std::string item_kind = item["model_type"];
                if (item_kind == "part" || item_kind == "sheetmetal" || item_kind == "assembly")
                    remaining.push_back(item);
            }
            report["open_file"].update(
                {{"displayed", false},
                 {"missing_component_count", components_missing},
                 {"missing_components",
                  {{"count", components_missing},
                   {"total", components_total},
                   {"names", "unknown"}}},
                 {"remaining_session_models", remaining},
                 {"remaining_models_note",
                  "retrieval incomplete; the assembly object stays in the session "
                  "(not displayed, not erased); listed part/assembly objects may be "
                  "partial residues"}});
            throw std::runtime_error(
                "RETRIEVE_INCOMPLETE: the assembly was retrieved but " +
                std::to_string(components_missing) + " of " + std::to_string(components_total) +
                " components did not resolve (names unavailable, marked unknown). The "
                "assembly is not displayed; inspect remaining_session_models; nothing "
                "was saved or erased");
        }
    }
    std::string model_type = assembly ? "assembly" : "part";
    if (kind == PRO_MDL_PART) {
        ProMdlsubtype subtype;
        ProError sc = ProMdlSubtypeGet(opened, &subtype);
        if (!sc && subtype == PROMDLSTYPE_PART_SHEETMETAL)
            model_type = "sheetmetal";
    }
    ProPath origin = {};
    check(ProMdlOriginGet(opened, origin), "ProMdlOriginGet");
    ProMdlName display = {};
    ProError name_code = ProMdlMdlnameGet(opened, display);
    report["open_file"].update(
        {{"model_type", model_type},
         {"origin", utf8(origin)},
         {"origin_matches_selected_file", !_wcsicmp(origin, selected.c_str())},
         {"display_name", name_code ? J(nullptr) : J(utf8(display))}});
    generic_stage("open_file_display");
    bool displayed = false;
    std::string display_message;
    try {
        CK(ProMdlDisplay(opened));
        int window = -1;
        CK(ProMdlWindowGet(opened, &window));
        CK(ProWindowCurrentSet(window));
        CK(ProWindowRefit(window));
        CK(ProWindowRepaint(window));
        CK(ProWindowActivate(window));
        displayed = true;
    } catch (ProError error) {
        display_message = "Toolkit call " + last_toolkit_error + " failed with code " +
                          std::to_string(error) + " during open_file_display";
    } catch (const std::exception &error) {
        display_message = error.what();
    }
    report["open_file"]["displayed"] = displayed;
    if (!displayed) {
        report["open_file"]["display_message"] = display_message;
        report["message"] =
            "Loaded the model into the session but could not display it: " + display_message +
            "; the object remains in the session (query creo_list_session_models); "
            "nothing was saved or erased";
        return;
    }
    // Single-handle observation of the just-opened model: the same fields as a
    // session-inventory entry, read directly from the opened handle without a
    // fresh full enumeration. The Python closeout stamps observed_at.
    ProMdl window_model = nullptr;
    int window_code = ProMdlCurrentGet(&window_model);
    report["open_file"]["opened_session_model"] =
        observe_session_model(opened, model_type.c_str(), window_model, window_code);
    // Bounded post-open session summary (FEAT-044): one full enumeration
    // distinguishes session model objects from the component instances an
    // assembly retrieval brings in. The bounded page is a summary; the
    // complete, refreshable inventory is creo_list_session_models.
    {
        SessionInventory after;
        collect_session_models(after);
        J page = J::array();
        constexpr size_t page_limit = 20;
        for (const auto &item : after.models) {
            if (page.size() >= page_limit)
                break;
            page.push_back(item);
        }
        report["open_file"]["loaded_session_models"] = {
            {"session_model_count", after.models.size()},
            {"component_instance_count", assembly ? J(components_total) : J(nullptr)},
            {"component_instance_scope",
             assembly ? "component features of the assembly opened by this job"
                      : "not an assembly open"},
            {"models", page},
            {"page_limit", page_limit},
            {"complete", after.models.size() <= page_limit},
            {"has_more", after.models.size() > page_limit},
            {"detail", "creo_list_session_models without cursor re-collects the live "
                       "inventory; its cursor pages read a frozen snapshot"}};
    }
    report["success"] = true;
}

// Raw ProFeatureStatusGet codes are the queryable truth; the label is only a
// readability hint and stays "unknown_status_code" outside the SDK enum.
static const char *feat_status_name(int status) {
    switch (status) {
    case PRO_FEAT_INVALID:
        return "invalid";
    case PRO_FEAT_ACTIVE:
        return "active";
    case PRO_FEAT_INACTIVE:
        return "inactive";
    case PRO_FEAT_FAMTAB_SUPPRESSED:
        return "famtab_suppressed";
    case PRO_FEAT_SIMP_REP_SUPPRESSED:
        return "simplified_rep_suppressed";
    case PRO_FEAT_PROG_SUPPRESSED:
        return "program_suppressed";
    case PRO_FEAT_SUPPRESSED:
        return "suppressed";
    case PRO_FEAT_UNREGENERATED:
        return "unregenerated";
    default:
        return "unknown_status_code";
    }
}

// Bounded per-feature diagnosis for the unhealthy_features refusal (FEAT-006):
// every failed, suppressed or incomplete feature keeps its id, name, type and
// raw status code, but only the first item_limit entries travel in control
// metadata; unhealthy_total and truncated keep the omitted remainder countable.
// The health admission rule itself does not change.
static J health_details(const J &features) {
    constexpr size_t item_limit = 20;
    J items = J::array();
    size_t total = 0;
    for (const auto &f : features) {
        bool incomplete = f.value("incomplete", false);
        int status = f.value("status", PRO_FEAT_ACTIVE);
        if (!incomplete && status == PRO_FEAT_ACTIVE)
            continue;
        total++;
        if (items.size() >= item_limit)
            continue;
        items.push_back({{"id", f.value("id", 0)},
                         {"name", f.value("name", "")},
                         {"type_name", f.value("type_name", "")},
                         {"status_code", status},
                         {"status", feat_status_name(status)},
                         {"incomplete", incomplete}});
    }
    return {{"unhealthy_total", total},
            {"returned", items.size()},
            {"item_limit", item_limit},
            {"truncated", total > items.size()},
            {"items", items}};
}

// FEAT-048: this selector never depends on the current window. Resident origin
// plus modification state proves session provenance, not a historical byte
// comparison with disk. That distinction is explicit in source_state.
static J path_source_state(ProMdl source, const J &choice, const std::string &provenance) {
    ProPath origin = {};
    CK(ProMdlOriginGet(source, origin));
    std::wstring selected = wide(choice.at("origin").get<std::string>());
    if (_wcsicmp(origin, selected.c_str()))
        throw std::runtime_error(
            "source_origin_mismatch: resident origin is not the selected file");
    ProBoolean modified = PRO_B_TRUE;
    CK(ProMdlModificationVerify(source, &modified));
    if (modified != PRO_B_FALSE)
        throw std::runtime_error("modified_source: source has unsaved session changes");
    const std::string sha = creo_mcp_callback::sha256(selected);
    if (sha.empty() || sha != choice.at("origin_sha256").get<std::string>())
        throw std::runtime_error("source_changed: selected file bytes changed");
    int id = -1;
    CK(ProMdlIdGet(source, &id));
    ProWVerstamp stamp = nullptr;
    CK(ProMdlVerstampGet(source, &stamp));
    char *text = nullptr;
    ProError code = ProVerstampStringGet(stamp, &text);
    std::string version = !code && text ? text : "";
    if (text)
        ProVerstampStringFree(&text);
    ProVerstampFree(&stamp);
    check(code, "ProVerstampStringGet");
    if (version.empty())
        throw std::runtime_error("source_identity_unknown: source version stamp is empty");
    return {{"origin", choice.at("origin")},
            {"sha256", sha},
            {"modified", false},
            {"session_model_id", id},
            {"version_stamp", version},
            {"provenance", provenance},
            {"disk_resident_content_equality",
             provenance == "fresh_retrieval" ? "retrieved_from_selected_file" : "unknown"}};
}

static ProMdl select_adoption_path(const J &choice, J &report) {
    report["path_source_checked"] = true;
    report["path_copy_started"] = false;
    report["resident_set_changed"] = false;
    std::filesystem::path file(wide(choice.at("origin").get<std::string>()));
    std::wstring base = file.filename().wstring();
    size_t dot = base.rfind(L'.');
    if (dot != std::wstring::npos) {
        std::wstring tail = base.substr(dot + 1);
        if (!tail.empty() && tail.find_first_not_of(L"0123456789") == std::wstring::npos)
            base = base.substr(0, dot);
    }
    dot = base.rfind(L'.');
    if (dot == std::wstring::npos || _wcsicmp(base.substr(dot + 1).c_str(), L"prt"))
        throw std::runtime_error("unsupported_model_type: path adoption requires a native part");
    base = base.substr(0, dot);
    if (base.empty() || base.size() >= PRO_NAME_SIZE || base.find(L'.') != std::wstring::npos)
        throw std::runtime_error("invalid_source_name: cannot identify selected native part");
    ProName name = {};
    wcscpy_s(name, base.c_str());
    ProMdl source = nullptr;
    ProError found = ProMdlInit(name, PRO_MDL_PART, &source);
    std::string provenance = "existing_resident";
    if (found == PRO_TK_E_NOT_FOUND) {
        if (choice.contains("source_state"))
            throw std::runtime_error("source_changed: inspected resident is no longer present");
        // Check the exact selected bytes before retrieval as well as afterwards.
        if (creo_mcp_callback::sha256(file.wstring()) !=
            choice.at("origin_sha256").get<std::string>())
            throw std::runtime_error("source_changed: selected file changed before retrieval");
        ProPath selected = {};
        path(selected, file.wstring());
        // Even a failed retrieval may add residents; report this conservatively.
        report["resident_set_changed"] = "possible";
        CK(ProMdlFiletypeLoad(selected, PRO_MDLFILE_UNUSED, PRO_B_FALSE, &source));
        report["resident_set_changed"] = true;
        provenance = "fresh_retrieval";
    } else
        check(found, "ProMdlInit(path source)");
    ProMdlType type = PRO_MDL_UNUSED;
    CK(ProMdlTypeGet(source, &type));
    if (type != PRO_MDL_PART)
        throw std::runtime_error("unsupported_model_type: selected source is not a part");
    J state = path_source_state(source, choice, provenance);
    if (choice.contains("source_state")) {
        creo_mcp_adoption::require_source_state(state, choice.at("source_state"));
        // A later call sees a resident; preserve original inspect provenance.
        state["inspection_provenance"] = choice["source_state"].at("provenance");
    }
    report["path_source_state"] = state;
    return source;
}

static int adoption_window() {
    int window = -1;
    CK(ProWindowCurrentGet(&window));
    return window;
}

static void verify_path_source(ProMdl source, const J &choice, J &report, int window) {
    J current = path_source_state(source, choice, "existing_resident");
    creo_mcp_adoption::require_source_state(current, report.at("path_source_state"));
    if (recovery_session_fingerprint() != report.at("live").at("session_fingerprint"))
        throw std::runtime_error("source_changed: Creo session changed before copying");
    if (adoption_window() != window)
        throw std::runtime_error("window_changed: active window changed during path adoption");
    report["source_unchanged"] = true;
    report["window_unchanged"] = true;
}

void adopt_native(const J &request, J &report) {
    const J &choice = request.at("adoption");
    const std::string action = choice.at("action");
    if (action == "confirm_snapshot") {
        confirm_adoption_snapshot(choice, report);
        return;
    }
    bool preparing = action == "prepare";
    const bool from_path = choice.value("path_source", false);
    if (from_path) {
        report["path_source_checked"] = true;
        report["path_copy_started"] = false;
    }
    const int path_window = from_path ? adoption_window() : -1;
    const std::string session = recovery_session_fingerprint();
    if (choice.contains("session_fingerprint") && choice["session_fingerprint"] != session)
        throw std::runtime_error("Adoption refused: Creo session changed since recorded evidence");
    ProMdl current = nullptr;
    ProError current_code = PRO_TK_NO_ERROR;
    if (from_path)
        current = select_adoption_path(choice, report);
    else
        current_code = ProMdlCurrentGet(&current);
    if (current_code == PRO_TK_BAD_CONTEXT)
        // -8 is "no current model", not a connection failure; keep the call name
        // and raw code so the original evidence stays machine-checkable.
        throw std::runtime_error(
            "NO_CURRENT_MODEL: the Creo window has no current model "
            "(ProMdlCurrentGet(&current) returned -8 PRO_TK_BAD_CONTEXT during " +
            generic_phase +
            "); switch to a model in Creo first; creo_list_session_models shows the "
            "session inventory");
    check(current_code, "ProMdlCurrentGet(&current)");
    ProMdlType kind = PRO_MDL_PART;
    CK(ProMdlTypeGet(current, &kind));
    if (kind != PRO_MDL_PART)
        throw std::runtime_error(
            "unsupported_model_type: only part or sheetmetal models can be adopted; "
            "assemblies and drawings keep their own ownership (adoption refused)");
    ProPath origin = {};
    CK(ProMdlOriginGet(current, origin));
    std::wstring origin_text = origin;
    if (choice.contains("origin") &&
        _wcsicmp(wide(choice.at("origin").get<std::string>()).c_str(), origin_text.c_str()))
        throw std::runtime_error(
            "Adoption refused: the current model is not the inspected model; inspect again");
    board = current; // Borrow the handle read-only, exactly like reconciliation inspect.
    J live = inspection(false);
    bool millimeters = live["units"] == "mm";
    bool dependency_clean = dependency_free(board);
    std::string model_type = live.value("model_type", "part");
    bool supported = model_type == "part" || model_type == "sheetmetal";
    ProMdlName display = {};
    ProError name_code = ProMdlMdlnameGet(current, display);
    J diagnosis = health_details(live["features"]);
    report["live"] = {{"origin", utf8(origin_text)},
                      {"model_type", model_type},
                      {"healthy", live.at("healthy")},
                      {"feature_count", live.at("features").size()},
                      {"volume_mm3", live.contains("volume_mm3") ? live["volume_mm3"] : J(nullptr)},
                      {"millimeter_units", millimeters},
                      {"dependency_free", dependency_clean},
                      {"session_fingerprint", session},
                      {"health_details", diagnosis},
                      {"inspection", live}};
    if (name_code == PRO_TK_NO_ERROR)
        report["live"]["display_name"] = utf8(display);
    if (from_path) {
        report["live"]["source_state"] = report.at("path_source_state");
        report["live"]["resident_set_changed"] = report.at("resident_set_changed");
        verify_path_source(current, choice, report, path_window);
    }
    if (action == "inspect") {
        board = nullptr;
        report["success"] = true;
        return;
    }
    if (action != "apply" && !preparing)
        throw std::runtime_error("Unknown adoption action");
    if (choice.contains("live_inspection") || choice.contains("live_inspection_ref"))
        verify_recovery(choice_inspection(choice, "live_inspection"), live);
    board = nullptr; // The user's model is never the managed target again past this point.
    if (preparing && !origin_text.empty())
        throw std::runtime_error(
            "prepare requires a never-saved model; use inspect/apply for a file source");
    if (!preparing && origin_text.empty())
        throw std::runtime_error(
            "Never-saved model requires explicit prepare, then confirm its frozen snapshot");
    if (!live.value("healthy", false))
        throw std::runtime_error(
            "unhealthy_features: source has failed, suppressed or incomplete features (" +
            std::to_string(diagnosis["unhealthy_total"].get<size_t>()) + " unhealthy; first " +
            std::to_string(diagnosis["returned"].get<size_t>()) +
            " listed in live.health_details) (adoption refused)");
    if (!supported)
        throw std::runtime_error("unsupported_model_type: only independent part or sheetmetal "
                                 "models are supported (adoption refused)");
    if (!millimeters)
        throw std::runtime_error(
            "non_millimeter_units: millimeter model units are required (adoption refused)");
    if (!dependency_clean)
        throw std::runtime_error("external_dependencies: external dependencies require separate "
                                 "ownership verification (adoption refused)");
    struct WindowRestore {
        int window = -1;
        ~WindowRestore() {
            if (window >= 0) {
                ProError selected = ProWindowCurrentSet(window);
                ProError activated = ProWindowActivate(window);
                log("ADOPTION_WINDOW_RESTORE=%d,%d\n", selected, activated);
            }
        }
    } window_restore;
    int original_window = -1;
    if (preparing) {
        CK(ProWindowCurrentGet(&original_window));
        if (original_window < 0)
            throw std::runtime_error("Snapshot preparation requires a current model window");
        window_restore.window = original_window;
    }
    ProName adopted;
    wcscpy_s(adopted, model_name.c_str());
    ProMdl clash = nullptr;
    ProError found = ProMdlInit(adopted, PRO_MDL_PART, &clash);
    if (found == PRO_TK_NO_ERROR)
        throw std::runtime_error("session_name_conflict: the managed model name already exists in "
                                 "this Creo session (adoption refused)");
    if (found != PRO_TK_E_NOT_FOUND)
        check(found, "CheckAdoptedName");
    if (from_path) {
        verify_path_source(current, choice, report, path_window);
        report["path_copy_started"] = true;
    }
    CK(ProMdlnameCopy(current, adopted, &board));
    if (!millimeter_units(board))
        throw std::runtime_error(
            "non_millimeter_units: copied model units are not millimeter (adoption refused)");
    if (!dependency_free(board))
        throw std::runtime_error("external_dependencies: the copied model carries external "
                                 "dependencies (adoption refused)");
    CK(ProSolidRegenerate((ProSolid)board, PRO_REGEN_NO_FLAGS));
    J before = inspection();
    verify_recovery(live, before); // Prove the copy includes the live source state.
    generic_stage("adoption_save_and_reload");
    ProPath destination;
    path(destination, folder);
    CK(ProMdlnameBackup(board, destination));
    std::wstring saved = latest_model_file(); // Only select the output of this adoption save.
    CK(ProMdlErase(board));
    board = nullptr;
    ProPath file;
    path(file, saved);
    CK(ProMdlFiletypeLoad(file, PRO_MDLFILE_UNUSED, PRO_B_FALSE, &board));
    CK(ProSolidRegenerate((ProSolid)board, PRO_REGEN_NO_FLAGS));
    J after = inspection();
    verify_recovery(before, after);
    after["inspection_source"] = "adoption_verified";
    after["inspection_available"] = true;
    if (preparing) {
        CK(ProWindowCurrentSet(original_window));
        CK(ProWindowActivate(original_window));
        window_restore.window = -1;
    } else if (!from_path)
        display_adopted_model();
    if (from_path)
        verify_path_source(current, choice, report, path_window);
    report.update({{"success", true},
                   {"saved_file_reloaded_and_verified", true},
                   {"inspection", after},
                   {"aliases", J::object()},
                   {"part_file", utf8(saved)},
                   {"adopted", !preparing}});
}

// BUG-111: a transform failure used to arrive as a bare Toolkit code plus the
// phase name. Publish the operation's own shape instead: which backend ran, the
// rotation as requested and as normalized, how many references and whether the
// original geometry was kept. Bounded by construction (no per-face lists); the
// flex_move path also publishes what the copy actually selected (BUG-111 T2:
// requested body ids, selected surface count and the model counts at op start)
// because keep_original copies accumulate inside the single body.
J transform_failure_report(const J &op) {
    J rotation = op.value("rotation", J::array({0.0, 0.0, 0.0}));
    J normalized = J::array();
    for (auto value : rotation)
        normalized.push_back(normalized_rotation_deg(value.get<double>()));
    J kinds = J::array();
    for (auto reference : op["references"]) {
        std::string kind = reference.value("kind", "");
        if (kind.empty() || std::find(kinds.begin(), kinds.end(), kind) != kinds.end())
            continue;
        if (kinds.size() < 6)
            kinds.push_back(kind);
    }
    const bool body = !op["references"].empty() && op["references"][0]["kind"] == "body";
    J report = {{"label", op.value("label", "")},
                {"backend", body ? "flex_move" : "geometry_move"},
                {"rotation_deg", rotation},
                {"rotation_normalized_deg", normalized},
                {"translation_mm", op.value("translation", J::array({0.0, 0.0, 0.0}))},
                {"keep_original", op.value("keep_original", false)},
                {"reference_count", (int)op["references"].size()},
                {"reference_kinds", kinds},
                {"note", "the kernel is usable inside -180..180 deg; equivalent angles map to the "
                         "same rotation, and a failed copy leaves the plan rolled back"}};
    if (transform_selection.is_object())
        report["selection"] = transform_selection;
    return report;
}

// FEAT-012/FEAT-008 (0.12.0 P-2/P-3, F04 P5): a failed job publishes one
// bounded failure context beside failed_operation_index. Only reported facts
// appear here: an unavailable field stays null instead of being guessed, the
// raw message is cut at a fixed bound, and a placement failure echoes the
// caller's own 4x4 row-vector matrix without orthonormalizing, normalizing or
// transposing it (the batch rollback stays atomic).
static const int FAILED_OPERATION_MESSAGE_LIMIT = 512;

static std::string bounded_failure_message(const std::string &text) {
    if ((int)text.size() <= FAILED_OPERATION_MESSAGE_LIMIT)
        return text;
    int cut = FAILED_OPERATION_MESSAGE_LIMIT;
    // Keep the cut on a UTF-8 code point boundary so the receipt stays valid text.
    while (cut > 0 && (static_cast<unsigned char>(text[cut]) & 0xC0) == 0x80)
        --cut;
    return text.substr(0, cut);
}

// BUG-113: a failed save and a failed rollback verification are separate facts
// and must be readable from the receipt alone. Both blocks below only report
// what this process observed, stay bounded (20 entries plus total/truncated)
// and never publish absolute paths or license data.
static const int RECOVERY_SAMPLE_LIMIT = 20;

static J bounded_directory_names(const std::wstring &directory) {
    J sample = J::array();
    int total = 0;
    bool truncated = false;
    std::error_code error;
    std::filesystem::directory_iterator entry(std::filesystem::path(directory), error);
    const std::filesystem::directory_iterator end;
    while (!error && entry != end) {
        std::error_code type_error;
        if (std::filesystem::is_regular_file(entry->path(), type_error) && !type_error) {
            ++total;
            if ((int)sample.size() < RECOVERY_SAMPLE_LIMIT)
                sample.push_back(utf8(entry->path().filename()));
            else
                truncated = true;
        }
        entry.increment(error);
    }
    if (error)
        return {{"available", false},
                {"total", nullptr},
                {"truncated", nullptr},
                {"sample", J::array()},
                {"reason", "the destination directory could not be listed"}};
    return {{"available", true},
            {"total", total},
            {"truncated", truncated},
            {"sample", sample},
            {"reason", nullptr}};
}

// BUG-113: a Backup failure leaves the managed files behind unchecked. Probe
// readability at the failure instant (bounded to the published sample) so a
// transient exclusive handle is distinguishable from a pure Toolkit error.
static bool readable_file(const std::wstring &path) {
    if (path.empty())
        return false;
    std::ifstream stream(std::filesystem::path(path), std::ios::binary);
    return stream.good();
}

static J candidate_readability(const std::wstring &directory, const J &sample) {
    J items = J::array();
    for (auto &name : sample) {
        std::filesystem::path path =
            std::filesystem::path(directory) / std::filesystem::path(wide(name.get<std::string>()));
        items.push_back({{"name", name}, {"readable", readable_file(path.wstring())}});
    }
    return items;
}

// Only a name inside the managed output directory may be published; anything
// outside it (or any absolute path) stays null instead of leaking a host path.
static J managed_relative_name(const std::wstring &value, const std::wstring &directory) {
    if (value.empty())
        return nullptr;
    std::error_code error;
    const std::filesystem::path relative = std::filesystem::relative(
        std::filesystem::path(value), std::filesystem::path(directory), error);
    if (error || relative.empty() || relative.is_absolute())
        return nullptr;
    if (*relative.begin() == std::filesystem::path(L".."))
        return nullptr;
    return J(utf8(relative.generic_wstring()));
}

J save_failure_report(ProError code, const char *stage, const std::wstring &checkpoint,
                      const std::wstring &directory, const std::wstring &model_name, bool assembly,
                      const char *call) {
    const std::wstring extension = assembly ? L".asm" : L".prt";
    J candidates = bounded_directory_names(directory);
    J readability = J::array();
    if (candidates.value("available", false) && candidates.contains("sample") &&
        candidates["sample"].is_array())
        readability = candidate_readability(directory, candidates["sample"]);
    return {{"call", call},
            {"code", code},
            {"stage", stage},
            {"destination", utf8(model_name + extension)},
            {"source_checkpoint", managed_relative_name(checkpoint, directory)},
            {"source_checkpoint_readable",
             checkpoint.empty() ? J(nullptr) : J(readable_file(checkpoint))},
            {"candidate_files", candidates},
            {"candidate_readability", readability}};
}

static bool collect_ids(const J &state, const char *key, std::set<int> &ids) {
    if (!state.is_object() || !state.contains(key) || !state[key].is_array())
        return false;
    for (const auto &item : state[key]) {
        if (!item.is_object() || !item.contains("id") || !item["id"].is_number_integer())
            return false;
        ids.insert(item["id"].get<int>());
    }
    return true;
}

static J bounded_ids(const std::set<int> &ids) {
    J sample = J::array();
    for (auto it = ids.begin(); it != ids.end() && (int)sample.size() < RECOVERY_SAMPLE_LIMIT; ++it)
        sample.push_back(*it);
    return {{"total", (int)ids.size()},
            {"truncated", (int)ids.size() > RECOVERY_SAMPLE_LIMIT},
            {"sample", sample}};
}

static J rollback_collection_difference(const J &before, const J &after, const char *key) {
    std::set<int> before_ids, after_ids;
    const bool before_ids_ok = collect_ids(before, key, before_ids);
    const bool after_ids_ok = collect_ids(after, key, after_ids);
    const bool before_listed = before.is_object() && before.contains(key) && before[key].is_array();
    const bool after_listed = after.is_object() && after.contains(key) && after[key].is_array();
    J block = {{"available", false},
               {"before", before_listed ? J((int)before[key].size()) : J(nullptr)},
               {"after", after_listed ? J((int)after[key].size()) : J(nullptr)},
               {"missing_ids", nullptr},
               {"added_ids", nullptr},
               {"reason", nullptr}};
    if (!before_listed || !after_listed) {
        block["reason"] =
            std::string(!before_listed ? "baseline" : "restored") + " inspection carries no " + key;
        return block;
    }
    if (!before_ids_ok || !after_ids_ok) {
        block["reason"] = std::string("one or more ") + key + " records carry no integer id";
        return block;
    }
    std::set<int> missing, added;
    for (int id : before_ids)
        if (!after_ids.count(id))
            missing.insert(id);
    for (int id : after_ids)
        if (!before_ids.count(id))
            added.insert(id);
    block["available"] = true;
    block["missing_ids"] = bounded_ids(missing);
    block["added_ids"] = bounded_ids(added);
    return block;
}

static J rollback_volume_difference(const J &before, const J &after) {
    auto read = [](const J &state) {
        if (!state.is_object() || !state.contains("volume_mm3") || !state["volume_mm3"].is_number())
            return J(nullptr);
        const double value = state["volume_mm3"].get<double>();
        return std::isfinite(value) ? J(value) : J(nullptr);
    };
    const J before_value = read(before), after_value = read(after);
    J block = {{"available", !before_value.is_null() && !after_value.is_null()},
               {"before", before_value},
               {"after", after_value},
               {"reason", nullptr}};
    if (!block["available"].get<bool>())
        block["reason"] = "volume was not measured on both sides, so geometry cannot be compared";
    return block;
}

// The difference is diagnostic only: it never changes rollback_succeeded, the
// operation effect status or the model status. A matched block simply means the
// bounded evidence found no feature/body/volume difference; the comparison that
// rejected the rollback stays the authority and its message stays in reason.
J rollback_difference_report(const J &baseline, const J &restored, const std::string &reason) {
    J features = rollback_collection_difference(baseline, restored, "features");
    J bodies = rollback_collection_difference(baseline, restored, "bodies");
    J volume = rollback_volume_difference(baseline, restored);
    const bool available = features["available"].get<bool>() && bodies["available"].get<bool>();
    bool counts_match = true;
    for (const J *block : {&features, &bodies})
        if (!((*block)["before"].is_number_integer() && (*block)["after"].is_number_integer() &&
              (*block)["before"].get<int>() == (*block)["after"].get<int>()))
            counts_match = false;
    auto lists_ids = [](const J &block) {
        return (!block["missing_ids"].is_null() && block["missing_ids"]["total"].get<int>() > 0) ||
               (!block["added_ids"].is_null() && block["added_ids"]["total"].get<int>() > 0);
    };
    const bool volume_changed =
        volume["available"].get<bool>() &&
        fabs(volume["before"].get<double>() - volume["after"].get<double>()) > 0.01;
    const bool mismatch =
        !counts_match || lists_ids(features) || lists_ids(bodies) || volume_changed;
    return {{"available", available},
            {"status", !available ? "unavailable" : (mismatch ? "mismatch" : "matched")},
            {"reason", reason.empty() ? J(nullptr) : J(bounded_failure_message(reason))},
            {"features", features},
            {"bodies", bodies},
            {"volume_mm3", volume}};
}

static void failed_placement_matrix(const J &operation, J &block) {
    // BUG-133/FEAT-012: the admission gate may have rejected this pose before
    // the kernel saw it. Echo the caller's own rotation_matrix (never repaired)
    // and measure it with the same effective tolerance and the same canonical
    // row form the entry would have used, so the reported numbers explain the
    // refusal instead of contradicting it.
    if (!operation.contains("rotation_matrix") || operation.at("rotation_matrix").is_null())
        return; // Euler input only ever reaches the kernel, so no matrix echo exists
    const J &input = operation.at("rotation_matrix");
    if (!input.is_array() || input.size() != 3)
        return;
    double rotation[3][3];
    for (int i = 0; i < 3; ++i) {
        if (!input[i].is_array() || input[i].size() != 3)
            return;
        for (int j = 0; j < 3; ++j) {
            if (!input[i][j].is_number() || !std::isfinite(input[i][j].get<double>()))
                return;
            rotation[i][j] = input[i][j].get<double>();
        }
    }
    const J zero = J::array({0, 0, 0});
    const J &translation = operation.contains("translation") ? operation.at("translation") : zero;
    if (!translation.is_array() || translation.size() != 3)
        return;
    for (int j = 0; j < 3; ++j)
        if (!translation[j].is_number() || !std::isfinite(translation[j].get<double>()))
            return;
    J echo = J::array();
    for (int i = 0; i < 4; ++i) {
        J row = J::array();
        for (int j = 0; j < 4; ++j) {
            const double number = i < 3 ? (j < 3 ? rotation[i][j] : 0.0)
                                        : (j < 3 ? translation[j].get<double>() : 1.0);
            row.push_back(number);
        }
        echo.push_back(std::move(row));
    }
    std::string convention = "row";
    J tolerance = J(nullptr);
    try {
        convention = assembly_input_convention(operation);
        tolerance = J(assembly_effective_tolerance(operation));
    } catch (const std::exception &) {
        // An invalid convention or tolerance is itself the failure; the numbers
        // stay reported without inventing which gate applied.
    }
    if (convention == "column")
        for (int i = 0; i < 3; ++i)
            for (int j = i + 1; j < 3; ++j) {
                const double swap = rotation[i][j];
                rotation[i][j] = rotation[j][i];
                rotation[j][i] = swap;
            }
    const double det =
        rotation[0][0] * (rotation[1][1] * rotation[2][2] - rotation[1][2] * rotation[2][1]) -
        rotation[0][1] * (rotation[1][0] * rotation[2][2] - rotation[1][2] * rotation[2][0]) +
        rotation[0][2] * (rotation[1][0] * rotation[2][1] - rotation[1][1] * rotation[2][0]);
    double residual = 0;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) {
            double dot = 0;
            for (int k = 0; k < 3; ++k)
                dot += rotation[i][k] * rotation[j][k];
            residual = std::max(residual, std::abs(dot - (i == j ? 1.0 : 0.0)));
        }
    if (!std::isfinite(det) || !std::isfinite(residual))
        return;
    block["input_matrix"] = echo;
    block["matrix_source"] = J("rotation_matrix");
    block["matrix_convention"] = convention;
    block["admission_tolerance"] = tolerance;
    block["determinant"] = det;
    block["orthogonality_residual"] = residual;
}

J failed_operation_context(const J &operation, int index, bool executing, const std::string &stage,
                           const J &pro_error, const std::string &pro_error_source,
                           const std::string &toolkit_call, const std::string &message) {
    const bool in_flight = executing && operation.is_object();
    const std::string kind = in_flight ? operation.value("op", "") : "";
    J block = {{"index", in_flight ? J(index) : J(nullptr)},
               {"operation", kind.empty() ? J(nullptr) : J(kind)},
               {"stage", stage.empty() ? J(nullptr) : J(stage)},
               {"feature_label", nullptr},
               {"sketch_name", nullptr},
               {"toolkit_call", toolkit_call.empty() ? J(nullptr) : J(toolkit_call)},
               {"pro_error", pro_error},
               {"pro_error_source", pro_error_source},
               {"message", nullptr},
               {"message_truncated", false},
               {"input_matrix", nullptr},
               {"matrix_source", nullptr},
               {"matrix_convention", nullptr},
               {"admission_tolerance", nullptr},
               {"determinant", nullptr},
               {"orthogonality_residual", nullptr},
               {"failed_constraint_index", nullptr},
               {"failed_constraint_type", nullptr},
               {"constraint_stage", nullptr},
               {"constraint_reason", nullptr}};
    if (in_flight) {
        if (!last_sketch_solver_info.is_null() &&
            (kind == "sketch" || kind == "update_sketch_geometry" || kind == "update_airfoil"))
            block["solver"] = sketch_solver_receipt(last_sketch_solver_info);
        // Only a string label/reference is a name; an integer sketch id stays
        // unnamed rather than being turned into a label.
        if (operation.contains("label") && operation.at("label").is_string()) {
            std::string label = operation.at("label").get<std::string>();
            if (!label.empty())
                block["feature_label"] = label;
        }
        if (operation.contains("sketch") && operation.at("sketch").is_string()) {
            std::string sketch_name = operation.at("sketch").get<std::string>();
            if (!sketch_name.empty())
                block["sketch_name"] = sketch_name;
        }
        if (kind == "assemble_component" || kind == "component_placement")
            failed_placement_matrix(operation, block);
        // DEV-092/T4: the constraint slot that failed. A pre-parse error names
        // its index/type/stage; a whole-group solve failure reports no index and
        // reason "solver_failed" with the raw Toolkit code kept elsewhere.
        if (last_constraint_failure.active &&
            (kind == "assemble_component" || kind == "component_constraints")) {
            block["failed_constraint_index"] =
                last_constraint_failure.index >= 0 ? J(last_constraint_failure.index) : J(nullptr);
            block["failed_constraint_type"] =
                last_constraint_failure.type.empty() ? J(nullptr) : J(last_constraint_failure.type);
            block["constraint_stage"] = J(last_constraint_failure.stage);
            block["constraint_reason"] = J(last_constraint_failure.reason);
            if (constraint_placement_failure.is_object()) {
                for (const char *field :
                     {"placement_matches_constraints", "max_distance_error_mm",
                      "max_angle_error_deg", "distance_tolerance_mm", "angle_tolerance_deg"})
                    block[field] = constraint_placement_failure.value(field, J(nullptr));
            }
        }
    }
    if (!message.empty()) {
        const std::string bounded = bounded_failure_message(message);
        block["message"] = bounded;
        block["message_truncated"] = bounded.size() < message.size();
    }
    return block;
}
