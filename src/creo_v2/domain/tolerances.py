"""Plastic toy mating tolerance table, shrinkage constants, screw boss standards, and nominal snapping."""

from __future__ import annotations

import math
import random
from enum import Enum
from typing import Any, Literal

from pydantic import BaseModel, ConfigDict, Field

from creo_v2.domain.models import MaterialProfile


class FitCategory(str, Enum):
    """Four standard plastic toy mechanical fit categories."""

    LOCATING_PIN = "locating_pin"
    PRESS_FIT_PIN = "press_fit_pin"
    MOVING_JOINT = "moving_joint"
    SHELL_LIP_GROOVE = "shell_lip_groove"


class ToleranceSpec(BaseModel):
    """Single-sided clearance/interference and anti-error design rules."""

    model_config = ConfigDict(extra="forbid", frozen=True)

    category: FitCategory
    label: str
    radial_clearance_mm: tuple[float, float]
    default_radial_mm: float
    axial_clearance_mm: tuple[float, float]
    default_axial_mm: float
    chamfer_mm: tuple[float, float]
    design_notes: str


PLASTIC_TOLERANCE_TABLE: dict[FitCategory, ToleranceSpec] = {
    FitCategory.LOCATING_PIN: ToleranceSpec(
        category=FitCategory.LOCATING_PIN,
        label="普通定位插销 / 孔",
        radial_clearance_mm=(0.05, 0.08),
        default_radial_mm=0.06,
        axial_clearance_mm=(0.30, 0.50),
        default_axial_mm=0.40,
        chamfer_mm=(0.30, 0.50),
        design_notes="盲孔底轴向避空 0.3~0.5mm，销顶与孔口倒角 C0.3~C0.5。",
    ),
    FitCategory.PRESS_FIT_PIN: ToleranceSpec(
        category=FitCategory.PRESS_FIT_PIN,
        label="紧配 / 免螺丝插销",
        radial_clearance_mm=(-0.05, -0.02),
        default_radial_mm=-0.03,
        axial_clearance_mm=(0.30, 0.50),
        default_axial_mm=0.40,
        chamfer_mm=(0.30, 0.50),
        design_notes="优先采用 3~4 条 0.10~0.15mm 压筋 (Crush Ribs)，严禁全周死过盈撑裂薄壁。",
    ),
    FitCategory.MOVING_JOINT: ToleranceSpec(
        category=FitCategory.MOVING_JOINT,
        label="活动旋转关节 / 铰链",
        radial_clearance_mm=(0.08, 0.12),
        default_radial_mm=0.10,
        axial_clearance_mm=(0.10, 0.15),
        default_axial_mm=0.12,
        chamfer_mm=(0.20, 0.40),
        design_notes="轴向单边间隙 +0.10~+0.15mm，止位处需设物理限位挡块 (Hard Stop)。",
    ),
    FitCategory.SHELL_LIP_GROOVE: ToleranceSpec(
        category=FitCategory.SHELL_LIP_GROOVE,
        label="上下 / 左右壳止口",
        radial_clearance_mm=(0.05, 0.10),
        default_radial_mm=0.08,
        axial_clearance_mm=(0.15, 0.25),
        default_axial_mm=0.20,
        chamfer_mm=(0.20, 0.30),
        design_notes="止口轴向避空 0.15~0.25mm（外缘贴合不顶死），外观分型线加 0.2x0.2~0.3x0.3mm 美工线。",
    ),
}

MATERIAL_SHRINKAGE_PCT: dict[MaterialProfile, float] = {
    "ABS": 0.5,
    "POM": 2.0,
    "PP": 1.5,
    "PVC": 1.2,
    "PC": 0.6,
}

MATERIAL_DENSITY_G_CM3: dict[MaterialProfile, float] = {
    "ABS": 1.05,
    "POM": 1.41,
    "PP": 0.91,
    "PVC": 1.38,
    "PC": 1.20,
}


class ScrewBossStandard(BaseModel):
    """Self-tapping plastic screw boss nominal dimensions."""

    model_config = ConfigDict(extra="forbid", frozen=True)

    screw_size: str
    pilot_hole_dia_mm: float
    outer_dia_mm: float
    min_engagement_mm: float


M_SCREW_BOSS_TABLE: dict[str, ScrewBossStandard] = {
    "M1.6": ScrewBossStandard(
        screw_size="M1.6", pilot_hole_dia_mm=1.25, outer_dia_mm=3.2, min_engagement_mm=3.5
    ),
    "M2.0": ScrewBossStandard(
        screw_size="M2.0", pilot_hole_dia_mm=1.60, outer_dia_mm=4.0, min_engagement_mm=4.5
    ),
    "M2.3": ScrewBossStandard(
        screw_size="M2.3", pilot_hole_dia_mm=1.85, outer_dia_mm=4.6, min_engagement_mm=5.0
    ),
    "M2.6": ScrewBossStandard(
        screw_size="M2.6", pilot_hole_dia_mm=2.10, outer_dia_mm=5.2, min_engagement_mm=5.5
    ),
    "M3.0": ScrewBossStandard(
        screw_size="M3.0", pilot_hole_dia_mm=2.45, outer_dia_mm=6.0, min_engagement_mm=6.5
    ),
}


def snap_to_nominal_mm(
    measured_mm: float,
    *,
    step_mm: float = 0.1,
    is_molded_sample: bool = True,
    snap_window_mm: float = 0.06,
) -> float:
    """Normalize a physical caliper reading from a molded sample to a 1:1 finished nominal dimension.

    Never applies mold shrinkage scaling (shrinkage belongs solely in the mold BOM).
    """
    if step_mm <= 0:
        raise ValueError("step_mm must be positive")
    if not is_molded_sample:
        return round(measured_mm, 3)
    nearest_half = round(measured_mm * 2.0) / 2.0
    if abs(measured_mm - nearest_half) <= snap_window_mm:
        return round(nearest_half, 3)
    snapped = round(measured_mm / step_mm) * step_mm
    return round(snapped, 3)


PrintProcess = Literal["SLA", "SLS", "FDM"]


class ToleranceLink(BaseModel):
    """Single 3D dimensional contributor in an assembly tolerance loop."""

    model_config = ConfigDict(extra="forbid")

    name: str = Field(min_length=1)
    nominal_mm: float
    tol_plus_mm: float = Field(ge=0.0)
    tol_minus_mm: float = Field(ge=0.0)
    sign: Literal[1, -1] = 1
    direction: tuple[float, float, float] = (1.0, 0.0, 0.0)
    cpk: float = Field(default=1.33, gt=0.0, le=5.0)
    mold_steel_safe: bool = True


class ToleranceStackupResult(BaseModel):
    """Complete 3D tolerance stackup report (Worst-Case + RSS + Monte-Carlo)."""

    model_config = ConfigDict(extra="forbid")

    chain_name: str
    axis: tuple[float, float, float]
    nominal_gap_mm: float
    target_min_mm: float
    target_max_mm: float
    wc_min_mm: float
    wc_max_mm: float
    wc_pass: bool
    rss_min_mm: float
    rss_max_mm: float
    rss_sigma_mm: float
    rss_pass: bool
    mc_samples: int
    mc_seed: int
    mc_mean_mm: float
    mc_std_mm: float
    mc_p015_mm: float
    mc_p9985_mm: float
    mc_yield_pct: float
    mc_ppk: float
    mc_pass: bool
    contributions: list[dict[str, Any]] = Field(default_factory=list)
    safe_steel_recommendations: list[str] = Field(default_factory=list)


def _unit_vec3(v: tuple[float, float, float]) -> tuple[float, float, float]:
    mag = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    if mag <= 1e-12:
        raise ValueError("Axis / direction vector must be non-zero")
    return (v[0] / mag, v[1] / mag, v[2] / mag)


def analyze_tolerance_stackup(
    links: list[ToleranceLink | dict[str, Any]],
    *,
    target_min_mm: float,
    target_max_mm: float,
    chain_name: str = "mating_loop",
    axis: tuple[float, float, float] = (1.0, 0.0, 0.0),
    mc_samples: int = 10_000,
    seed: int = 42,
) -> ToleranceStackupResult:
    """Run Worst-Case, RSS, and reproducible Monte-Carlo 3D tolerance stackup analysis."""
    if not links:
        raise ValueError("Tolerance chain requires at least one link")
    if target_min_mm > target_max_mm:
        raise ValueError(f"target_min_mm ({target_min_mm}) > target_max_mm ({target_max_mm})")
    if mc_samples < 100 or mc_samples > 200_000:
        raise ValueError("mc_samples must be in [100, 200000]")

    ax = _unit_vec3(axis)
    parsed: list[ToleranceLink] = [
        item if isinstance(item, ToleranceLink) else ToleranceLink.model_validate(item)
        for item in links
    ]

    nom_total = 0.0
    mean_total = 0.0
    wc_plus = 0.0
    wc_minus = 0.0
    rss_var_total = 0.0
    link_stats: list[tuple[ToleranceLink, float, float, float, float]] = []

    for lk in parsed:
        d_unit = _unit_vec3(lk.direction)
        proj = ax[0] * d_unit[0] + ax[1] * d_unit[1] + ax[2] * d_unit[2]
        sens = float(lk.sign) * proj
        mid_shift = 0.5 * (lk.tol_plus_mm - lk.tol_minus_mm)
        half_tol = 0.5 * (lk.tol_plus_mm + lk.tol_minus_mm)
        sigma = (half_tol / (3.0 * lk.cpk)) if half_tol > 0.0 else 0.0

        nom_total += sens * lk.nominal_mm
        mean_total += sens * (lk.nominal_mm + mid_shift)
        if sens >= 0.0:
            wc_plus += sens * lk.tol_plus_mm
            wc_minus += sens * lk.tol_minus_mm
        else:
            wc_plus += abs(sens) * lk.tol_minus_mm
            wc_minus += abs(sens) * lk.tol_plus_mm

        eff_sigma = abs(sens) * sigma
        rss_var_total += eff_sigma * eff_sigma
        link_stats.append((lk, sens, half_tol, eff_sigma, mid_shift))

    wc_min = nom_total - wc_minus
    wc_max = nom_total + wc_plus
    rss_sigma = math.sqrt(rss_var_total)
    rss_min = mean_total - 3.0 * rss_sigma
    rss_max = mean_total + 3.0 * rss_sigma

    # Reproducible Monte-Carlo simulation
    rng = random.Random(seed)
    draws: list[float] = []
    in_spec = 0
    for _ in range(mc_samples):
        val = mean_total
        for _lk, _sens, _ht, eff_sigma, _ms in link_stats:
            if eff_sigma > 0.0:
                val += rng.gauss(0.0, eff_sigma)
        draws.append(val)
        if target_min_mm <= val <= target_max_mm:
            in_spec += 1

    draws.sort()
    mc_mean = sum(draws) / mc_samples
    mc_var = sum((x - mc_mean) ** 2 for x in draws) / max(1, mc_samples - 1)
    mc_std = math.sqrt(mc_var)
    p015 = draws[max(0, int(0.0015 * mc_samples))]
    p9985 = draws[min(mc_samples - 1, int(0.9985 * mc_samples))]
    yield_pct = 100.0 * in_spec / mc_samples
    if mc_std > 1e-12:
        ppk = min((target_max_mm - mc_mean) / (3.0 * mc_std), (mc_mean - target_min_mm) / (3.0 * mc_std))
    else:
        ppk = 9.99 if (target_min_mm <= mc_mean <= target_max_mm) else 0.0

    contributions: list[dict[str, Any]] = []
    for lk, sens, half_tol, eff_sigma, _ms in link_stats:
        var_pct = (100.0 * (eff_sigma * eff_sigma) / rss_var_total) if rss_var_total > 1e-18 else 0.0
        contributions.append(
            {
                "name": lk.name,
                "sensitivity": round(sens, 4),
                "half_tol_mm": round(half_tol, 4),
                "variance_pct": round(var_pct, 2),
                "cpk": lk.cpk,
            }
        )
    contributions.sort(key=lambda c: float(c["variance_pct"]), reverse=True)

    recs: list[str] = []
    if wc_min < target_min_mm:
        recs.append(
            f"极值下限 {wc_min:.3f}mm 低于目标最小间隙 {target_min_mm:.3f}mm（干涉风险）："
            "遵循模具 Safe-Steel 原则（减胶易、加胶难），T1 试模对公端/凸台先偏下差 0.03~0.05mm 或留烧焊余量。"
        )
    if wc_max > target_max_mm:
        recs.append(
            f"极值上限 {wc_max:.3f}mm 高于目标最大间隙 {target_max_mm:.3f}mm（松旷风险）："
            "T1 试模优先把孔/槽位钢料做小（胶位偏厚），试装偏紧再省模抛光放间隙。"
        )
    if contributions:
        top = contributions[0]
        recs.append(
            f"首要波动源 '{top['name']}' 贡献了 {top['variance_pct']}% 方差；优先将其公差收紧或提升模具加工 Cpk >= 1.67。"
        )

    return ToleranceStackupResult(
        chain_name=chain_name,
        axis=ax,
        nominal_gap_mm=round(nom_total, 4),
        target_min_mm=round(target_min_mm, 4),
        target_max_mm=round(target_max_mm, 4),
        wc_min_mm=round(wc_min, 4),
        wc_max_mm=round(wc_max, 4),
        wc_pass=(wc_min >= target_min_mm - 1e-9 and wc_max <= target_max_mm + 1e-9),
        rss_min_mm=round(rss_min, 4),
        rss_max_mm=round(rss_max, 4),
        rss_sigma_mm=round(rss_sigma, 5),
        rss_pass=(rss_min >= target_min_mm - 1e-9 and rss_max <= target_max_mm + 1e-9),
        mc_samples=mc_samples,
        mc_seed=seed,
        mc_mean_mm=round(mc_mean, 4),
        mc_std_mm=round(mc_std, 5),
        mc_p015_mm=round(p015, 4),
        mc_p9985_mm=round(p9985, 4),
        mc_yield_pct=round(yield_pct, 2),
        mc_ppk=round(ppk, 3),
        mc_pass=(yield_pct >= 99.0 and ppk >= 1.0),
        contributions=contributions,
        safe_steel_recommendations=recs,
    )


class PrintCompensationGuide(BaseModel):
    """Non-destructive 3D-printing process compensation guide (never mutates 1:1 mold CAD)."""

    model_config = ConfigDict(extra="forbid")

    process: PrintProcess
    hole_diameter_offset_mm: float
    shaft_diameter_offset_mm: float
    min_wall_mm: float
    recommended_clearance_mm: float
    recommended_orientation_deg: tuple[float, float, float]
    layer_height_mm: float
    notes: list[str] = Field(default_factory=list)
    source_cad_untouched: bool = True


def compute_3d_print_compensation(
    process: PrintProcess = "SLA",
    *,
    nominal_wall_mm: float = 1.4,
    feature_diameters_mm: list[float] | None = None,
) -> PrintCompensationGuide:
    """Compute process-specific prototyping offsets without altering 1:1 production CAD files."""
    if process == "SLA":
        hole_off, shaft_off, min_w, clr, layer = 0.08, -0.04, 0.8, 0.12, 0.05
        orient = (35.0, 15.0, 0.0)
        notes = [
            "SLA 光敏树脂固化轻微收缩且内孔过曝光偏小，导出手板专用 STL 副本时内孔扩 +0.08mm、外轴缩 -0.04mm。",
            "外壳外观面朝上倾斜 30°~45° 摆放，支撑全部落在内腔面，严禁支撑打在外观分型线与止口上。",
        ]
    elif process == "SLS":
        hole_off, shaft_off, min_w, clr, layer = 0.15, -0.05, 1.0, 0.20, 0.10
        orient = (15.0, 0.0, 0.0)
        notes = [
            "SLS 尼龙 PA12 无需支撑，卡扣与活动关节手板韧性最接近注塑件，但烧结热扩散使小孔偏小约 0.15mm。",
            "活动铰链一体打印间隙需 >= 0.30mm 便于清粉；分件组装单边间隙建议 0.20mm。",
        ]
    else:  # FDM
        hole_off, shaft_off, min_w, clr, layer = 0.25, -0.10, 1.2, 0.25, 0.12
        orient = (0.0, 0.0, 0.0)
        notes = [
            "FDM 熔融挤出（0.4mm 喷嘴）存在层间椭圆收缩与象脚效应，小孔需在切片软件开启 Horizontal Expansion 或孔径补 +0.25mm。",
            "悬臂卡扣与销轴严禁沿 Z 轴直立打印（层间结合力弱易脆断），须平躺打印保证纤维沿受力方向。",
        ]

    if nominal_wall_mm < min_w:
        notes.append(f"警告：当前设计壁厚 {nominal_wall_mm:.2f}mm 低于 {process} 工艺安全壁厚 {min_w:.2f}mm，手板打印可能翘曲/缺料。")
    if feature_diameters_mm:
        tiny = [d for d in feature_diameters_mm if d < (1.2 if process == "SLA" else 2.0)]
        if tiny:
            notes.append(f"检测到 {len(tiny)} 处小孔径（最小 Ø{min(tiny):.2f}mm），手板试装前建议用对应规格钻头轻铰清孔。")
    notes.append("铁律：1:1 开模 Creo 源档 (.prt/.asm) 绝对保持零修改，公差补偿仅用于手板切片或临时副本。")

    return PrintCompensationGuide(
        process=process,
        hole_diameter_offset_mm=hole_off,
        shaft_diameter_offset_mm=shaft_off,
        min_wall_mm=min_w,
        recommended_clearance_mm=clr,
        recommended_orientation_deg=orient,
        layer_height_mm=layer,
        notes=notes,
        source_cad_untouched=True,
    )


def compute_all_print_compensations(nominal_wall_mm: float = 1.4) -> dict[PrintProcess, PrintCompensationGuide]:
    """Build SLA, SLS, and FDM prototyping compensation guides for the 8-in-1 factory package."""
    return {
        "SLA": compute_3d_print_compensation("SLA", nominal_wall_mm=nominal_wall_mm),
        "SLS": compute_3d_print_compensation("SLS", nominal_wall_mm=nominal_wall_mm),
        "FDM": compute_3d_print_compensation("FDM", nominal_wall_mm=nominal_wall_mm),
    }
