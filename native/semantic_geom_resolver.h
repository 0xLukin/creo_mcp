// semantic_geom_resolver.h - Semantic ProGeomitem resolver for Creo surfaces, edges, and curves.
//
// Resolves {kind: "semantic_ref", target: "surface"|"edge"|"curve", ...} by
// geometric properties (bounding box, surface/adjacent normals, curve/edge length,
// area range) instead of fragile internal geometry IDs.
// Always returns a tri-state verdict: RESOLVED / AMBIGUOUS / UNRESOLVED;
// never guesses the first candidate on ties.
#pragma once

#include "worker_core.h"

namespace creo_mcp::semantic {

struct SemanticResolveOutcome {
    std::string status = "UNRESOLVED"; // "RESOLVED" | "AMBIGUOUS" | "UNRESOLVED"
    std::string target;                // "surface" | "edge" | "curve"
    int matched_id = -1;
    ProType geom_type = PRO_TYPE_UNUSED;
    std::string error;
    J diagnostic = J::object();
};

// Resolve a semantic_ref JSON object against the current model inspection snapshot
// and live ProSolid handle (used for curve evaluation / ProEdgeLengthEval fallback).
SemanticResolveOutcome resolve_semantic_geomitem(const J &selector, const J &inspection_state,
                                                 ProSolid solid, double mm_scale);

} // namespace creo_mcp::semantic
