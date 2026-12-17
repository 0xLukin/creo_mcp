"""Engineering topology models for reverse-engineered plastic/transforming toy assemblies and Top-Down DAGs."""

from __future__ import annotations

from collections import deque
from typing import Any, Literal

from pydantic import BaseModel, ConfigDict, Field, model_validator

from creo_v2.domain.errors import CreoV2Error, ErrorCode
from creo_v2.domain.models import MaterialProfile

JointDofType = Literal["pin", "slider", "cylinder", "ball", "planar"]
BomLevel = Literal["L0_MASTER", "L1_MODULE", "L2_PART"]
SkeletonLevel = Literal["L0", "L1", "L2"]

_SKELETON_LEVEL_RANK: dict[SkeletonLevel, int] = {"L0": 0, "L1": 1, "L2": 2}


class TransformNode(BaseModel):
    """Rigid sub-assembly or functional body in a transforming toy kinematic graph."""

    model_config = ConfigDict(extra="forbid")

    node_id: str = Field(min_length=1)
    name: str = Field(min_length=1)
    module_id: str = Field(min_length=1)
    part_ids: list[str] = Field(default_factory=list)
    fixed_base: bool = False


class TransformJoint(BaseModel):
    """Kinematic joint connecting parent and child transform nodes across product forms."""

    model_config = ConfigDict(extra="forbid")

    joint_id: str = Field(min_length=1)
    parent_node: str = Field(min_length=1)
    child_node: str = Field(min_length=1)
    dof_type: JointDofType = "pin"
    axis: tuple[float, float, float] = (0.0, 0.0, 1.0)
    min_limit: float = 0.0
    max_limit: float = 180.0
    form_targets: dict[str, float] = Field(default_factory=dict)

    @model_validator(mode="after")
    def _validate_joint(self) -> TransformJoint:
        if self.parent_node == self.child_node:
            raise ValueError(f"Joint '{self.joint_id}' cannot connect node '{self.parent_node}' to itself")
        if self.min_limit > self.max_limit:
            raise ValueError(f"Joint '{self.joint_id}' min_limit ({self.min_limit}) > max_limit ({self.max_limit})")
        if sum(c * c for c in self.axis) <= 1e-9:
            raise ValueError(f"Joint '{self.joint_id}' axis vector cannot be zero")
        for form_name, val in self.form_targets.items():
            if not (self.min_limit - 1e-6 <= val <= self.max_limit + 1e-6):
                raise ValueError(
                    f"Joint '{self.joint_id}' target {val} for form '{form_name}' "
                    f"out of [{self.min_limit}, {self.max_limit}]"
                )
        return self


class TransformStageSpec(BaseModel):
    """Ordered transformation stage specifying coordinated joint motions."""

    model_config = ConfigDict(extra="forbid")

    stage_name: str = Field(min_length=1)
    joint_moves: list[dict[str, Any]] = Field(default_factory=list)


class TransformGraph(BaseModel):
    """Multi-form transformation kinematic topology with DOF and cycle consistency validation."""

    model_config = ConfigDict(extra="forbid")

    forms: list[str] = Field(min_length=1)
    nodes: list[TransformNode] = Field(min_length=1)
    joints: list[TransformJoint] = Field(default_factory=list)
    stages: list[TransformStageSpec] = Field(default_factory=list)

    @model_validator(mode="after")
    def _validate_topology(self) -> TransformGraph:
        node_ids: set[str] = set()
        for node in self.nodes:
            if node.node_id in node_ids:
                raise CreoV2Error(
                    ErrorCode.VALIDATION_ERROR,
                    f"Duplicate TransformNode '{node.node_id}'.",
                    stage="transform_graph",
                )
            node_ids.add(node.node_id)

        joint_ids: set[str] = set()
        children_parents: dict[str, list[str]] = {}
        adj: dict[str, list[str]] = {nid: [] for nid in node_ids}
        for jt in self.joints:
            if jt.joint_id in joint_ids:
                raise CreoV2Error(
                    ErrorCode.VALIDATION_ERROR,
                    f"Duplicate TransformJoint '{jt.joint_id}'.",
                    stage="transform_graph",
                )
            joint_ids.add(jt.joint_id)
            if jt.parent_node not in node_ids or jt.child_node not in node_ids:
                raise CreoV2Error(
                    ErrorCode.VALIDATION_ERROR,
                    f"Joint '{jt.joint_id}' references unknown node ({jt.parent_node} -> {jt.child_node}).",
                    stage="transform_graph",
                )
            children_parents.setdefault(jt.child_node, []).append(jt.parent_node)
            adj[jt.parent_node].append(jt.child_node)

        state: dict[str, int] = {nid: 0 for nid in node_ids}

        def _dfs(cur: str) -> None:
            state[cur] = 1
            for nxt in adj[cur]:
                if state[nxt] == 1:
                    raise CreoV2Error(
                        ErrorCode.VALIDATION_ERROR,
                        f"Cyclic kinematic loop detected involving '{cur}' -> '{nxt}'.",
                        stage="transform_graph",
                        fix_hint="Keep the transformation kinematic graph acyclic (tree/DAG) or split into independent sub-chains.",
                    )
                if state[nxt] == 0:
                    _dfs(nxt)
            state[cur] = 2

        for nid in sorted(node_ids):
            if state[nid] == 0:
                _dfs(nid)

        for child, parents in children_parents.items():
            if len(parents) > 1:
                raise CreoV2Error(
                    ErrorCode.VALIDATION_ERROR,
                    f"Over-constrained DOF conflict: node '{child}' driven by multiple parent joints {parents}.",
                    stage="transform_graph",
                    fix_hint="Assign each moving sub-assembly a single driving parent joint in the kinematic tree.",
                )
        return self


class ModularBomNode(BaseModel):
    """3-level modular BOM tree for 16 to 500+ reverse-engineered transforming toy parts."""

    model_config = ConfigDict(extra="forbid")

    node_id: str = Field(min_length=1)
    name: str = Field(min_length=1)
    level: BomLevel
    parent_id: str | None = None
    quantity: int = Field(default=1, ge=1, le=500)
    material: MaterialProfile = "ABS"
    mirrored_from: str | None = None
    reused_standard: str | None = None
    estimated_volume_cm3: float = Field(default=2.5, ge=0.01, le=5000.0)
    children: list[ModularBomNode] = Field(default_factory=list)

    def iter_parts(self) -> list[ModularBomNode]:
        """Flatten all L2_PART leaves under this node."""
        out: list[ModularBomNode] = []
        if self.level == "L2_PART":
            out.append(self)
        for ch in self.children:
            out.extend(ch.iter_parts())
        return out

    def total_part_instances(self) -> int:
        """Total physical part count across all leaves considering quantity multipliers."""
        return sum(p.quantity for p in self.iter_parts())

    def unique_mold_parts(self) -> int:
        """Count distinct injection-molded parts (excluding off-the-shelf reused hardware)."""
        seen: set[str] = set()
        for p in self.iter_parts():
            if p.reused_standard:
                continue
            seen.add(p.node_id)
        return len(seen)


class SkeletonEdge(BaseModel):
    """Single directional Publish->Copy Geometry dependency between skeleton/part nodes."""

    model_config = ConfigDict(extra="forbid")

    source_id: str = Field(min_length=1)
    target_id: str = Field(min_length=1)
    published_refs: list[str] = Field(default_factory=list)


class SkeletonDagPlan(BaseModel):
    """Top-Down L0->L1->L2 skeleton reference DAG strictly blocking cycles and sibling cross-refs."""

    model_config = ConfigDict(extra="forbid")

    master_skeleton_id: str = Field(default="L0_MASTER_SKEL", min_length=1)
    node_levels: dict[str, SkeletonLevel] = Field(default_factory=dict)
    edges: list[SkeletonEdge] = Field(default_factory=list)

    @model_validator(mode="after")
    def _validate_strict_top_down_dag(self) -> SkeletonDagPlan:
        if self.master_skeleton_id not in self.node_levels:
            self.node_levels[self.master_skeleton_id] = "L0"
        elif self.node_levels[self.master_skeleton_id] != "L0":
            raise CreoV2Error(
                ErrorCode.VALIDATION_ERROR,
                f"Master skeleton '{self.master_skeleton_id}' must have level 'L0'.",
                stage="skeleton_dag",
            )

        for edge in self.edges:
            if edge.source_id not in self.node_levels or edge.target_id not in self.node_levels:
                raise CreoV2Error(
                    ErrorCode.VALIDATION_ERROR,
                    f"SkeletonEdge {edge.source_id} -> {edge.target_id} references undeclared node.",
                    stage="skeleton_dag",
                )
            src_lvl = self.node_levels[edge.source_id]
            dst_lvl = self.node_levels[edge.target_id]
            if edge.source_id == edge.target_id:
                raise CreoV2Error(
                    ErrorCode.VALIDATION_ERROR,
                    f"Self-referencing Copy Geometry detected on '{edge.source_id}'.",
                    stage="skeleton_dag",
                )
            if _SKELETON_LEVEL_RANK[src_lvl] >= _SKELETON_LEVEL_RANK[dst_lvl]:
                raise CreoV2Error(
                    ErrorCode.VALIDATION_ERROR,
                    f"Forbidden sibling or upward reference '{edge.source_id}' ({src_lvl}) -> "
                    f"'{edge.target_id}' ({dst_lvl}). Only strict Top-Down L0->L1/L2 or L1->L2 allowed.",
                    stage="skeleton_dag",
                    fix_hint="Publish shared interfaces from an L0/L1 skeleton instead of referencing sibling parts.",
                )

        _ = self.topological_order()
        return self

    def topological_order(self) -> list[str]:
        """Compute deterministic build order from L0 master skeleton down to L2 parts."""
        indeg: dict[str, int] = {nid: 0 for nid in self.node_levels}
        adj: dict[str, list[str]] = {nid: [] for nid in self.node_levels}
        for edge in self.edges:
            adj[edge.source_id].append(edge.target_id)
            indeg[edge.target_id] += 1
        q: deque[str] = deque(
            sorted(
                (nid for nid, deg in indeg.items() if deg == 0),
                key=lambda n: (_SKELETON_LEVEL_RANK[self.node_levels[n]], n),
            )
        )
        order: list[str] = []
        while q:
            cur = q.popleft()
            order.append(cur)
            for nxt in sorted(adj[cur]):
                indeg[nxt] -= 1
                if indeg[nxt] == 0:
                    q.append(nxt)
        if len(order) != len(self.node_levels):
            raise CreoV2Error(
                ErrorCode.VALIDATION_ERROR,
                "Circular reference cycle detected in Top-Down skeleton DAG.",
                stage="skeleton_dag",
                fix_hint="Break the circular dependency so all Copy Geometry flows strictly L0 -> L1 -> L2.",
            )
        return order
