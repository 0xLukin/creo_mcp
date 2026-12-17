// trim_keep_point.h — FEAT-102 steps 1+2: the keep-near-point side decision and
// its post-trim check, shared by surface_trim (plane and quilt tools) and by
// the intersect variant of quilt_merge (step 3b).
//
// The caller names the region to keep with a reference point P instead of a
// one/two flag. The flag's physical direction is only readable afterwards from
// kept_side_basis, so a flipped flag produced the opposite region without any
// receipt exposing it. This header turns the point into a flag and verifies
// the result:
//
//   1. P is projected onto the target quilt (closest point Q on its faces).
//   2. The signed distance of Q to the trimming tool decides the side. For a
//      datum plane it is (Q - o) . n with the unit normal n; for a quilt tool
//      it is (Q - R) . N with R the closest point over every face of the tool
//      quilt (a 360 deg revolved surface is split at its seam) and N the face
//      normal at R. A magnitude at or below the side tolerance means
//      Q lies on the cut line: the side is undecided and the feature is refused
//      before anything is built (no model change).
//   3. After the trim the projection Q must still lie on the retained quilt
//      (closest distance within tolerance and UV inside the face contour);
//      otherwise the side flag was written backwards and the operation fails so
//      the job-level checkpoint rollback restores the model.
//
// Pure C++: the caller feeds the measured vectors and distances; nothing here
// calls Toolkit. The sign-to-flag mapping (positive -> "one") is the one
// anchored live on 2026-11-04 for the datum-plane tool normal and re-anchored
// by tools/test_feat102_trim_keep_point.py for each new tool kind.
#ifndef CREO_MCP_TRIM_KEEP_POINT_H
#define CREO_MCP_TRIM_KEEP_POINT_H

#include <cmath>
#include <string>

namespace creo_mcp {

// Side tolerance in millimetres. A reference point whose projection sits this
// close to the trimming tool cannot name a side: a flag would be decided by
// tessellation noise instead of geometry.
constexpr double kTrimSideToleranceMm = 1e-3;

enum class KeepPointSide {
    Undecided, // |signed distance| <= tolerance
    Positive,  // projection on the tool normal's positive side
    Negative,  // projection on the tool normal's negative side
};

// The side decision for one reference point. Distances are in millimetres.
struct KeepPointDecision {
    KeepPointSide side = KeepPointSide::Undecided;
    double signed_distance_mm = 0.0; // (Q - tool point) . tool normal
    double tolerance_mm = kTrimSideToleranceMm;
    bool decided() const {
        return side != KeepPointSide::Undecided;
    }
};

inline KeepPointSide classify_keep_point(double signed_distance_mm,
                                         double tolerance_mm = kTrimSideToleranceMm) {
    if (!std::isfinite(signed_distance_mm) || tolerance_mm < 0.0)
        return KeepPointSide::Undecided;
    if (std::fabs(signed_distance_mm) <= tolerance_mm)
        return KeepPointSide::Undecided;
    return signed_distance_mm > 0.0 ? KeepPointSide::Positive : KeepPointSide::Negative;
}

inline KeepPointDecision decide_keep_point(double signed_distance_mm,
                                           double tolerance_mm = kTrimSideToleranceMm) {
    KeepPointDecision decision;
    decision.signed_distance_mm = signed_distance_mm;
    decision.tolerance_mm = tolerance_mm;
    decision.side = classify_keep_point(signed_distance_mm, tolerance_mm);
    return decision;
}

// Sign -> keep_side flag. Contract §4.5: "one" is the tool normal's positive
// side (anchored live 2026-11-04). An undecided decision returns "".
inline std::string keep_side_for(KeepPointSide side) {
    switch (side) {
    case KeepPointSide::Positive:
        return "one";
    case KeepPointSide::Negative:
        return "two";
    default:
        return "";
    }
}

// The side flag that keeps the region nearest to a reference point, given the
// point's signed distance to the tool. Empty string when undecided.
inline std::string keep_side_near_point(double signed_distance_mm,
                                        double tolerance_mm = kTrimSideToleranceMm) {
    return keep_side_for(classify_keep_point(signed_distance_mm, tolerance_mm));
}

// Reversing the tool normal must not change the retained region for the same
// point: the signed distance flips sign, so the flag flips with it and both
// still name the same physical side. This predicate is what the post-trim
// check relies on and what the live acceptance exercises with a flipped plane.
inline bool flip_preserves_region(double signed_distance_mm,
                                  double tolerance_mm = kTrimSideToleranceMm) {
    const std::string a = keep_side_near_point(signed_distance_mm, tolerance_mm);
    const std::string b = keep_side_near_point(-signed_distance_mm, tolerance_mm);
    return !a.empty() && !b.empty() && a != b;
}

// Post-trim verification input: the projection Q of P on the target quilt and
// its relation to the retained quilt after the trim. Distances in mm.
struct KeepPointCheck {
    double distance_to_result_mm = 0.0; // closest distance from Q to the retained quilt
    bool projection_on_face = false;    // Q's UV lies inside a retained face contour
    double tolerance_mm = kTrimSideToleranceMm;
};

// Q must lie on the retained region: within tolerance of one of its faces and
// inside that face's contour. A point on the cut line itself (distance 0 to the
// retained quilt but UV on the contour boundary) is accepted as kept - the
// pre-check already refused such points before the feature was built.
inline bool projection_is_kept(const KeepPointCheck &check) {
    return std::isfinite(check.distance_to_result_mm) &&
           check.distance_to_result_mm <= check.tolerance_mm && check.projection_on_face;
}

} // namespace creo_mcp

#endif // CREO_MCP_TRIM_KEEP_POINT_H
