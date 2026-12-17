"""Injection-molding DFM rule constants and result models (zero I/O)."""

from __future__ import annotations

import math
from enum import Enum
from typing import Any

from pydantic import BaseModel, ConfigDict, Field

from creo_v2.domain.models import MaterialProfile, SurfaceFinish

SURFACE_FINISH_MIN_DRAFT_DEG: dict[SurfaceFinish, float] = {
    "polish": 0.5,
    "spark_erode": 1.0,
    "texture_fine": 1.5,
    "texture_heavy": 2.5,
}

SHUTOFF_MIN_DRAFT_DEG: float = 3.0
SHUTOFF_RECOMMENDED_DRAFT_DEG: float = 5.0

MIN_WALL_MM: float = 0.8
MAX_WALL_RATIO_HOTSPOT: float = 1.5
MIN_STEEL_GAP_MM: float = 0.8
MAX_SLOT_ASPECT_RATIO: float = 5.0
OUTER_FILLET_CLEARANCE_MM: float = 0.3

RIB_THICKNESS_RATIO_MIN: float = 0.5
RIB_THICKNESS_RATIO_MAX: float = 0.6
RIB_TOP_MIN_MM: float = 0.4
MAX_RIB_HEIGHT_RATIO: float = 3.0

BOSS_WALL_RATIO_MAX: float = 0.7
SNAP_FIT_MAX_STRAIN_ABS: float = 0.035

INTENT_INTERFERENCE_MAX_MM3: float = 0.15
MOVING_JOINT_MIN_CLEARANCE_MM: float = 0.08
ABSOLUTE_ACCURACY_MM: float = 0.001

SLA_MAX_CHORD_HEIGHT_MM: float = 0.015
SLA_MAX_ANGLE_CONTROL_DEG: float = 0.5
ROUNDTRIP_MAX_VOLUME_ERROR_PCT: float = 0.1


class DfmSeverity(str, Enum):
    PASS = "PASS"
    WARNING = "WARNING"
    FAIL = "FAIL"


class InterferenceVerdict(str, Enum):
    PASS = "PASS"
    PASS_WITH_INTENT = "PASS_WITH_INTENT"
    FAIL = "FAIL"


class MoldComplexityEstimate(BaseModel):
    """Structured mold complexity counters emitted by DFM checks."""

    model_config = ConfigDict(extra="forbid")

    sliders: int = 0
    lifters: int = 0
    dead_undercut_faces: int = 0
    thin_wall_zones: int = 0
    hotspot_zones: int = 0
    thin_steel_zones: int = 0
    shutoff_violations: int = 0


class DfmFinding(BaseModel):
    """Single actionable DFM finding with an optional Selector v2 anchor."""

    model_config = ConfigDict(extra="forbid")

    category: str
    severity: DfmSeverity
    message: str
    measured_value: float | None = None
    limit_value: float | None = None
    anchor_point: tuple[float, float, float] | None = None
    selector_hint: dict[str, object] = Field(default_factory=dict)


MATERIAL_MAX_SNAP_STRAIN: dict[MaterialProfile, float] = {
    "ABS": 0.035,
    "POM": 0.050,
    "PP": 0.060,
    "PC": 0.025,
    "PVC": 0.030,
}

# Conservative allowable shear stress (MPa) for plastic pins/shafts with dynamic play margin
MATERIAL_ALLOWABLE_SHEAR_MPA: dict[MaterialProfile, float] = {
    "ABS": 18.0,
    "POM": 28.0,
    "PP": 14.0,
    "PC": 26.0,
    "PVC": 16.0,
}

MATERIAL_COST_CNY_PER_KG: dict[MaterialProfile, float] = {
    "ABS": 16.0,
    "POM": 22.0,
    "PP": 12.0,
    "PC": 25.0,
    "PVC": 14.0,
}

MATERIAL_DENSITY_G_CM3_DFM: dict[MaterialProfile, float] = {
    "ABS": 1.05,
    "POM": 1.41,
    "PP": 0.91,
    "PVC": 1.38,
    "PC": 1.20,
}

EN71_CYLINDER_DIA_MM: float = 31.7
EN71_CYLINDER_MIN_DEPTH_MM: float = 25.4
EN71_CYLINDER_MAX_DEPTH_MM: float = 57.1
EN71_PINCH_GAP_MIN_MM: float = 5.0
EN71_PINCH_GAP_MAX_MM: float = 12.0


class StrengthCheckResult(BaseModel):
    """Fast analytical mechanical strength check for cantilever snaps and toy pivot shafts."""

    model_config = ConfigDict(extra="forbid")

    check_type: str
    passed: bool
    measured: float
    limit: float
    safety_factor: float
    unit: str
    message: str
    recommendation: str = ""


def check_snap_beam_strength(
    beam_t_mm: float,
    beam_len_mm: float,
    engagement_mm: float,
    *,
    material: MaterialProfile = "ABS",
    tapered: bool = False,
) -> StrengthCheckResult:
    """Verify cantilever snap-fit bending strain against plastic yield/whitening limits."""
    if beam_t_mm <= 0.0 or beam_len_mm <= 0.0 or engagement_mm <= 0.0:
        raise ValueError("beam_t_mm, beam_len_mm, and engagement_mm must be positive")
    coeff = 1.09 if tapered else 1.5
    strain = (coeff * beam_t_mm * engagement_mm) / (beam_len_mm * beam_len_mm)
    limit = MATERIAL_MAX_SNAP_STRAIN[material]
    sf = limit / strain if strain > 1e-12 else 99.0
    passed = strain <= limit + 1e-9
    min_len = math.sqrt((coeff * beam_t_mm * engagement_mm) / limit)
    rec = "" if passed else f"将悬臂长增至 >= {min_len:.2f}mm、改用锥形悬臂 (tapered=true) 或换用 POM 材质。"
    return StrengthCheckResult(
        check_type="snap_beam_strain",
        passed=passed,
        measured=round(strain * 100.0, 3),
        limit=round(limit * 100.0, 3),
        safety_factor=round(sf, 3),
        unit="%",
        message=(
            f"{material} 悬臂卡扣弯曲应变 {strain * 100:.2f}% "
            f"{'<=' if passed else '>'} 许用上限 {limit * 100:.2f}% (安全系数 {sf:.2f})。"
        ),
        recommendation=rec,
    )


def check_shaft_shear_strength(
    shaft_dia_mm: float,
    applied_force_n: float = 15.0,
    *,
    material: MaterialProfile = "ABS",
    double_shear: bool = False,
) -> StrengthCheckResult:
    """Check plastic hinge/pivot shaft shear stress under child-play load (default 15N)."""
    if shaft_dia_mm <= 0.0 or applied_force_n < 0.0:
        raise ValueError("shaft_dia_mm must be positive and applied_force_n non-negative")
    area_mm2 = math.pi * (shaft_dia_mm * 0.5) ** 2 * (2.0 if double_shear else 1.0)
    shear_mpa = applied_force_n / area_mm2
    limit = MATERIAL_ALLOWABLE_SHEAR_MPA[material]
    sf = limit / shear_mpa if shear_mpa > 1e-12 else 99.0
    passed = sf >= 1.5
    min_dia = math.sqrt((4.0 * applied_force_n * 1.5) / (math.pi * limit * (2.0 if double_shear else 1.0)))
    rec = "" if passed else f"将转轴直径增至 >= {min_dia:.2f}mm、改为双剪支承或改用 POM / 钢销。"
    return StrengthCheckResult(
        check_type="shaft_shear",
        passed=passed,
        measured=round(shear_mpa, 3),
        limit=round(limit / 1.5, 3),
        safety_factor=round(sf, 3),
        unit="MPa",
        message=(
            f"{material} Ø{shaft_dia_mm:.2f}mm 转轴剪应力 {shear_mpa:.2f} MPa "
            f"({'双剪' if double_shear else '单剪'}, 安全系数 {sf:.2f}, 要求 >= 1.50)。"
        ),
        recommendation=rec,
    )


class En71SafetyReport(BaseModel):
    """EN71-1 / ASTM F963 child toy safety compliance report."""

    model_config = ConfigDict(extra="forbid")

    passed: bool
    age_grade: str
    small_part_violations: list[dict[str, Any]] = Field(default_factory=list)
    pinch_gap_violations: list[dict[str, Any]] = Field(default_factory=list)
    sharp_edge_warnings: list[str] = Field(default_factory=list)
    summary: str


def check_en71_safety(
    *,
    age_grade: str = "6+",
    part_bboxes_mm: list[dict[str, Any]] | None = None,
    moving_gaps_mm: list[dict[str, Any]] | None = None,
    min_external_fillet_mm: float | None = None,
) -> En71SafetyReport:
    """Validate EN71-1 small-parts cylinder (Ø31.7x25.4~57.1mm) and 5~12mm finger-pinch rules."""
    small_violations: list[dict[str, Any]] = []
    pinch_violations: list[dict[str, Any]] = []
    sharp_warnings: list[str] = []

    strict_small_parts = age_grade.strip() in ("3+", "0+", "0-3", "under_3")
    for item in part_bboxes_mm or []:
        part_id = str(item.get("part_id") or item.get("name") or "unknown")
        dims = item.get("size_mm") or item.get("bbox_size_mm")
        if not isinstance(dims, (list, tuple)) or len(dims) != 3:
            continue
        s0, s1, s2 = sorted(abs(float(v)) for v in dims)
        # Fits completely inside truncated EN71-1 small-parts cylinder (Ø31.7mm, slope 25.4~57.1mm)
        cross_diag = math.hypot(s0, s1)
        fits_cylinder = cross_diag <= EN71_CYLINDER_DIA_MM + 1e-6 and s2 <= EN71_CYLINDER_MAX_DEPTH_MM + 1e-6
        detachable = bool(item.get("detachable", True))
        if fits_cylinder and detachable:
            entry = {
                "part_id": part_id,
                "size_mm": [round(s0, 2), round(s1, 2), round(s2, 2)],
                "cross_diag_mm": round(cross_diag, 2),
                "severity": "FAIL" if strict_small_parts else "WARNING",
                "reason": (
                    f"零件外包络 {s0:.1f}x{s1:.1f}x{s2:.1f}mm 可完整落入 EN71-1 小零件圆筒 "
                    f"(Ø{EN71_CYLINDER_DIA_MM}x{EN71_CYLINDER_MAX_DEPTH_MM}mm)，存在误吞风险。"
                ),
            }
            if strict_small_parts:
                small_violations.append(entry)
            else:
                sharp_warnings.append(f"{part_id} ({age_grade}): 属于小零件，包装须印制 '3岁以下儿童警告' 标识。")

    for gap_item in moving_gaps_mm or []:
        name = str(gap_item.get("name") or gap_item.get("joint_id") or "gap")
        gap = float(gap_item.get("gap_mm", 0.0))
        if EN71_PINCH_GAP_MIN_MM <= gap <= EN71_PINCH_GAP_MAX_MM:
            pinch_violations.append(
                {
                    "name": name,
                    "gap_mm": round(gap, 2),
                    "reason": (
                        f"活动机构 '{name}' 缝隙 {gap:.2f}mm 落入 EN71-1 儿童夹手红线区间 "
                        f"[{EN71_PINCH_GAP_MIN_MM}, {EN71_PINCH_GAP_MAX_MM}]mm；请收紧至 <5mm 或放大至 >12mm。"
                    ),
                }
            )

    if min_external_fillet_mm is not None and min_external_fillet_mm < OUTER_FILLET_CLEARANCE_MM:
        sharp_warnings.append(
            f"外露边最小圆角 R{min_external_fillet_mm:.2f}mm < 安全倒圆要求 R{OUTER_FILLET_CLEARANCE_MM:.1f}mm（划伤风险）。"
        )

    passed = (len(small_violations) == 0) and (len(pinch_violations) == 0)
    summary = (
        f"EN71/ASTM ({age_grade}) 安全合规检查{'通过' if passed else '拦截'}: "
        f"小零件违规 {len(small_violations)} 项, 夹手缝隙违规 {len(pinch_violations)} 项, 提示 {len(sharp_warnings)} 项。"
    )
    return En71SafetyReport(
        passed=passed,
        age_grade=age_grade,
        small_part_violations=small_violations,
        pinch_gap_violations=pinch_violations,
        sharp_edge_warnings=sharp_warnings,
        summary=summary,
    )


class MoldCostEstimate(BaseModel):
    """Injection tooling and unit molding cost estimator for toy mass production."""

    model_config = ConfigDict(extra="forbid")

    unique_parts: int
    mold_sets_recommended: int
    cavities_per_mold: int
    family_mold_feasible: bool
    material: MaterialProfile
    est_part_weight_g: float
    est_tooling_cost_cny: float
    est_unit_molding_cost_cny: float
    est_unit_material_cost_cny: float
    est_unit_total_cny: float
    breakdown: dict[str, Any] = Field(default_factory=dict)


def estimate_mold_cost(
    *,
    unique_parts: int,
    total_volume_cm3: float,
    material: MaterialProfile = "ABS",
    total_sliders: int = 0,
    total_lifters: int = 0,
    annual_volume: int = 10_000,
    bbox_max_mm: float = 120.0,
) -> MoldCostEstimate:
    """Estimate recommended family-mold sets, cavity count, tooling CNY, and unit production cost."""
    n_parts = max(1, unique_parts)
    vol_cm3 = max(0.2, total_volume_cm3)
    density = MATERIAL_DENSITY_G_CM3_DFM[material]
    total_weight_g = vol_cm3 * density

    # Family mold grouping: typically 4~8 small toy parts share 1 mold base when same material
    parts_per_family_mold = 4 if bbox_max_mm >= 140.0 else 6
    family_feasible = n_parts >= 2 and bbox_max_mm <= 220.0
    mold_sets = max(1, math.ceil(n_parts / parts_per_family_mold)) if family_feasible else n_parts
    cavities = 2 if annual_volume >= 50_000 else 1

    # Base mold cost (P20/NAK80 Chinese toy tooling benchmark, CNY)
    size_factor = 1.0 + max(0.0, (bbox_max_mm - 80.0) / 160.0) * 0.6
    base_per_mold = 28_000.0 * size_factor * (1.35 if cavities > 1 else 1.0)
    mechanism_cost = total_sliders * 4_500.0 + total_lifters * 2_800.0
    tooling_cny = mold_sets * base_per_mold + mechanism_cost

    # Unit cost: resin (with 12% runner/scrap) + injection press cycle amortization
    resin_price = MATERIAL_COST_CNY_PER_KG[material]
    unit_material = (total_weight_g * 1.12 / 1000.0) * resin_price
    cycle_s = max(18.0, min(45.0, 16.0 + total_weight_g * 0.15))
    press_cny_per_hr = 95.0 if bbox_max_mm <= 150.0 else 140.0
    unit_molding = (mold_sets * cycle_s / 3600.0) * press_cny_per_hr / cavities
    unit_total = unit_material + unit_molding

    return MoldCostEstimate(
        unique_parts=n_parts,
        mold_sets_recommended=mold_sets,
        cavities_per_mold=cavities,
        family_mold_feasible=family_feasible,
        material=material,
        est_part_weight_g=round(total_weight_g, 2),
        est_tooling_cost_cny=round(tooling_cny, 0),
        est_unit_molding_cost_cny=round(unit_molding, 3),
        est_unit_material_cost_cny=round(unit_material, 3),
        est_unit_total_cny=round(unit_total, 3),
        breakdown={
            "base_per_mold_cny": round(base_per_mold, 0),
            "sliders": total_sliders,
            "lifters": total_lifters,
            "mechanism_cost_cny": round(mechanism_cost, 0),
            "cycle_time_s": round(cycle_s, 1),
            "annual_volume": annual_volume,
            "amortized_tooling_per_unit_cny": round(tooling_cny / max(1, annual_volume), 3),
        },
    )
