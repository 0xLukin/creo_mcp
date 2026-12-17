#pragma once
// v2_phase3_api.h - Phase 2 & 3 C++ handler declarations for:
//   - Top-Down Skeleton / Publish Geometry / Copy Geometry DAG (v2_skeleton.cpp)
//   - Multi-DOF Joints & Multi-Joint Transform Sequence Sweep (v2_kinematics.cpp)
//   - Large-Assembly Simplified Reps & Family Tables (v2_assemble.cpp)
//   - Exploded View State & Color Exploded Rendering (v2_render.cpp)
//   - Real Part & Assembly 2D Engineering Drawings (.drw/.pdf/.dxf) (v2_drawing.cpp)

#include "v2_context.h"

namespace creov2 {

// Implemented in v2_skeleton.cpp
J handle_v2_skeleton_create(JobContext &ctx, const J &req);
J handle_v2_publish_geom(JobContext &ctx, const J &req);
J handle_v2_copy_geom(JobContext &ctx, const J &req);

// Implemented in v2_kinematics.cpp
J handle_v2_transform_sequence(JobContext &ctx, const J &req);

// Implemented in v2_assemble.cpp
J handle_v2_simprep(JobContext &ctx, const J &req);
J handle_v2_famtable(JobContext &ctx, const J &req);

// Implemented in v2_render.cpp
J handle_v2_exploded_view(JobContext &ctx, const J &req);

// Implemented in v2_drawing.cpp
J handle_v2_drawing(JobContext &ctx, const J &req);

} // namespace creov2
