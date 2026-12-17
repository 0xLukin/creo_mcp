"""Phase 4 unit tests: 5-in-1 factory_package pipeline, dual-mode BOM guard, roundtrip gate & wire protocol."""

from __future__ import annotations

import asyncio
import csv
import json
from pathlib import Path
from typing import Any

import pytest

from creo_v2.adapters.native_pipe.daemon_client import NativePipeCreoEngine
from creo_v2.adapters.workspace import LocalWorkspaceStore
from creo_v2.domain.errors import CreoV2Error, ErrorCode
from creo_v2.domain.models import ModelRef
from creo_v2.domain.reverse import (
    ConfidenceTier,
    DimensionCriticality,
    DimensionProvenance,
    DimensionSource,
    MatingPairSpec,
    PartInventoryEntry,
    SkeletonDocument,
)
from creo_v2.domain.tolerances import FitCategory
from creo_v2.mcp.bootstrap import build_container
from creo_v2.mcp.server import create_mcp_server
from creo_v2.ports import BomPartInfo
from tests.v2.fakes import FakeCreoEngine, FakeDfmHeatmapRenderer, FakeReverseEngine


def _verified_skeleton() -> SkeletonDocument:
    return SkeletonDocument(
        product_name="Q_Tank_D_Test",
        parts={
            "shell_left": PartInventoryEntry(
                part_id="shell_left", display_name="Left Main Shell", quantity=1,
                material="ABS", surface_finish="spark_erode", nominal_wall_mm=1.4,
            ),
            "shell_right": PartInventoryEntry(
                part_id="shell_right", display_name="Right Main Shell", quantity=1,
                material="POM", surface_finish="polish", nominal_wall_mm=1.4,
            ),
        },
        dimensions={
            "shell_wall_mm": DimensionProvenance(
                value_mm=1.4, source=DimensionSource.CALIPER,
                tier=ConfidenceTier.L1_HARD, criticality=DimensionCriticality.WALL_DRAFT,
                verified=True,
            ),
            "pin_dia_mm": DimensionProvenance(
                value_mm=2.5, source=DimensionSource.CALIPER,
                tier=ConfidenceTier.L1_HARD, criticality=DimensionCriticality.CRITICAL_MATING,
                verified=True,
            ),
        },
        mating_pairs={
            "pin_front": MatingPairSpec(
                pair_id="pin_front", fit_category=FitCategory.PRESS_FIT_PIN,
                male_part="shell_left", female_part="shell_right",
                nominal_diameter_mm=2.5, center_xyz_mm=(10.0, 5.0, 0.0), verified=True,
            )
        },
    )


def _setup_app(tmp_path: Path, engine: FakeCreoEngine | None = None) -> tuple[Any, FakeCreoEngine, LocalWorkspaceStore]:
    eng = engine or FakeCreoEngine()
    store = LocalWorkspaceStore(tmp_path)
    app = build_container(
        tmp_path, engine=eng, store=store,
        reverse_engine=FakeReverseEngine(), heatmap_renderer=FakeDfmHeatmapRenderer(),
        load_reverse_ext=False,
    )
    return app, eng, store


def test_factory_package_hard_blocked_when_unverified(tmp_path: Path) -> None:
    app, _eng, store = _setup_app(tmp_path)
    sk = _verified_skeleton()
    sk.dimensions["pin_dia_mm"] = DimensionProvenance(
        value_mm=2.5, source=DimensionSource.ASTRA_VISION,
        tier=ConfidenceTier.L3_DRAFT, criticality=DimensionCriticality.CRITICAL_MATING,
        verified=False,
    )
    store.save_skeleton(sk)

    with pytest.raises(CreoV2Error) as exc_info:
        app.export_svc.export(
            target="000s.asm", output_dir=str(tmp_path / "pkg"), mode="factory_package",
            sla_preset={"allow_draft_sla": True},  # must NEVER bypass factory_package
        )
    assert exc_info.value.error.code == ErrorCode.VALIDATION_ERROR
    assert "HARD BLOCKED" in exc_info.value.error.message


def test_factory_package_5_in_1_and_dual_mode_bom_guard(tmp_path: Path) -> None:
    eng = FakeCreoEngine()
    # Dual-mode top assembly has 4 instances if naively counted; single main mode car_mode.asm has 2!
    eng.bom_items_by_source["000s.asm"] = [
        BomPartInfo(part_id="shell_left", model_name="SHELL_LEFT", ref="shell_left.prt", qty_per_set=2, volume_mm3=3500.0, area_mm2=2200.0, bbox_mm=(26.8, 31.1, 14.0)),
        BomPartInfo(part_id="shell_right", model_name="SHELL_RIGHT", ref="shell_right.prt", qty_per_set=2, volume_mm3=3500.0, area_mm2=2200.0, bbox_mm=(26.8, 31.1, 14.0)),
    ]
    eng.bom_items_by_source["car_mode.asm"] = [
        BomPartInfo(part_id="shell_left", model_name="SHELL_LEFT", ref="shell_left.prt", qty_per_set=1, volume_mm3=3500.0, area_mm2=2200.0, bbox_mm=(26.8, 31.1, 14.0)),
        BomPartInfo(part_id="shell_right", model_name="SHELL_RIGHT", ref="shell_right.prt", qty_per_set=1, volume_mm3=3500.0, area_mm2=2200.0, bbox_mm=(26.8, 31.1, 14.0)),
    ]
    app, eng, store = _setup_app(tmp_path, eng)
    store.save_skeleton(_verified_skeleton())

    out_dir = tmp_path / "delivery_pkg"
    res = app.export_svc.export(
        target="000s.asm", output_dir=str(out_dir), mode="factory_package",
        bom_source_assembly="car_mode.asm",
        sla_preset={"chord_height": 0.25, "angle_control": 3.0},  # must be clamped <= 0.015 / 0.5
        bom_metadata={"color_code": "PANTONE 485C", "parts": {"shell_right": {"color_code": "BLACK"}}},
    )

    # Compact response envelope <= 1,536 bytes
    raw_bytes = len(json.dumps(res, ensure_ascii=False, separators=(",", ":")).encode("utf-8"))
    assert raw_bytes <= 1536, f"factory_package envelope too large: {raw_bytes}B"
    assert res["ok"] is True
    assert res["bom_source_assembly"] == "car_mode.asm"
    assert res["unique_parts"] == 2
    assert res["total_qty_per_set"] == 2  # NOT doubled to 4!
    assert res["roundtrip_verified"] is True
    assert res["parasolid_available"] is True
    assert res["native_audit_passed"] is True
    assert res["dfm_audited"] == 2
    assert res["has_section_render"] is True

    # SLA parameters strictly clamped
    assert eng.last_factory_archive_kwargs["chord_height"] == 0.015
    assert eng.last_factory_archive_kwargs["angle_control"] == 0.5
    assert eng.last_factory_archive_kwargs["bom_source_assembly"] == "car_mode.asm"

    # 01_Creo_Native
    nat_audit = json.loads((out_dir / "01_Creo_Native/native_audit.json").read_text(encoding="utf-8"))
    assert nat_audit["passed"] is True
    assert nat_audit["purged_versions_removed"] == 2
    assert (out_dir / "01_Creo_Native/000s.asm.1").is_file()

    # 02_Mold_CAD_Universal
    rt = json.loads((out_dir / "02_Mold_CAD_Universal/roundtrip_verification.json").read_text(encoding="utf-8"))
    assert rt["all_roundtrip_verified"] is True
    assert len(rt["step_files"]) >= 1
    assert len(rt["parasolid_files"]) >= 1
    assert all(r["open_quilts"] == 0 and r["volume_error_pct"] < 0.1 for r in rt["roundtrip_results"])

    # 03_SLA_Prototype_STL
    assert (out_dir / "03_SLA_Prototype_STL/shell_left.stl").is_file()
    assert (out_dir / "03_SLA_Prototype_STL/SLA_PROTOTYPE_NOTES.md").is_file()

    # 04_DFM_And_Interference
    assert (out_dir / "04_DFM_And_Interference/dfm_shell_left_heatmap.jpg").is_file()
    assert (out_dir / "04_DFM_And_Interference/000s_section_3axis.jpg").is_file()
    assert (out_dir / "04_DFM_And_Interference/dfm_and_interference_report.md").is_file()
    assert not (out_dir / "04_DFM_And_Interference/_sec_tmp").exists()

    # 05_Mold_BOM.csv & .md (ABS 0.5%, POM 2.0%, 1:1 nominal statement)
    with (out_dir / "05_Mold_BOM.csv").open("r", encoding="utf-8") as fh:
        rows = list(csv.DictReader(fh))
    assert len(rows) == 2
    by_id = {r["part_id"]: r for r in rows}
    assert by_id["shell_left"]["qty_per_set"] == "1"
    assert by_id["shell_left"]["material"] == "ABS"
    assert by_id["shell_left"]["shrinkage_pct"] == "0.5"
    assert by_id["shell_left"]["color_code"] == "PANTONE 485C"
    assert by_id["shell_right"]["material"] == "POM"
    assert by_id["shell_right"]["shrinkage_pct"] == "2.0"
    assert by_id["shell_right"]["color_code"] == "BLACK"
    bom_md = (out_dir / "05_Mold_BOM.md").read_text(encoding="utf-8")
    assert "car_mode.asm" in bom_md
    assert "1:1 成品名义尺寸" in bom_md


def test_factory_package_parasolid_no_license_soft_degrade(tmp_path: Path) -> None:
    eng = FakeCreoEngine()
    eng.fail_parasolid_license = True
    app, _eng, store = _setup_app(tmp_path, eng)
    store.save_skeleton(_verified_skeleton())

    out_dir = tmp_path / "pkg_no_xt"
    res = app.export_svc.export(target="000s.asm", output_dir=str(out_dir), mode="factory_package")
    assert res["ok"] is True
    assert res["roundtrip_verified"] is True
    assert res["parasolid_available"] is False
    assert any("Parasolid" in w for w in res["warnings"])
    rt = json.loads((out_dir / "02_Mold_CAD_Universal/roundtrip_verification.json").read_text(encoding="utf-8"))
    assert rt["parasolid_available"] is False
    assert rt["parasolid_files"] == []
    assert len(rt["step_files"]) >= 1


def test_factory_package_blocks_on_roundtrip_broken_solid(tmp_path: Path) -> None:
    eng = FakeCreoEngine()
    eng.force_roundtrip_fail = True
    app, _eng, store = _setup_app(tmp_path, eng)
    store.save_skeleton(_verified_skeleton())

    out_dir = tmp_path / "pkg_broken"
    with pytest.raises(CreoV2Error) as exc_info:
        app.export_svc.export(target="000s.asm", output_dir=str(out_dir), mode="factory_package")
    assert exc_info.value.error.code == ErrorCode.ASSERTION_FAILED
    assert "roundtrip verification FAILED" in exc_info.value.error.message
    rt = json.loads((out_dir / "02_Mold_CAD_Universal/roundtrip_verification.json").read_text(encoding="utf-8"))
    assert rt["all_roundtrip_verified"] is False
    assert len(rt["failed"]) >= 1


def test_factory_package_flags_accuracy_and_naming_issues(tmp_path: Path) -> None:
    eng = FakeCreoEngine()
    eng.force_accuracy_issue = True
    eng.force_naming_issue = True
    app, _eng, store = _setup_app(tmp_path, eng)
    store.save_skeleton(_verified_skeleton())

    out_dir = tmp_path / "pkg_audit_warn"
    with pytest.raises(CreoV2Error) as exc_info:
        app.export_svc.export(target="000s.asm", output_dir=str(out_dir), mode="factory_package")
    assert exc_info.value.error.code == ErrorCode.VALIDATION_ERROR
    nat = json.loads((out_dir / "01_Creo_Native/native_audit.json").read_text(encoding="utf-8"))
    assert nat["passed"] is False
    assert nat["accuracy_ok"] is False
    assert nat["naming_ok"] is False


def test_daemon_client_factory_archive_wire_protocol(tmp_path: Path) -> None:
    captured: list[dict[str, object]] = []

    def stub_transport(_pipe: str, payload: dict[str, object], _ct: int, _io: float) -> dict[str, object]:
        captured.append(payload)
        return {
            "ok": True,
            "data": {
                "target": "000s.asm",
                "target_model_name": "000S",
                "target_model_type": "assembly",
                "output_dir": str(tmp_path / "pkg"),
                "native_archive": {
                    "dir": str(tmp_path / "pkg/01_Creo_Native"),
                    "files": [str(tmp_path / "pkg/01_Creo_Native/000s.asm.1")],
                    "purged_versions_removed": 3,
                    "unique_models_count": 3,
                    "missing_components": [],
                    "accuracy_target_mm": 0.001,
                    "accuracy_auto_fixed": [],
                    "accuracy_ok": True,
                    "accuracy_issues": [],
                    "naming_ok": True,
                    "naming_issues": [],
                    "passed": True,
                },
                "universal_cad": {
                    "dir": str(tmp_path / "pkg/02_Mold_CAD_Universal"),
                    "step_files": [str(tmp_path / "pkg/02_Mold_CAD_Universal/000s.stp")],
                    "parasolid_files": [],
                    "parasolid_available": False,
                    "roundtrip_results": [
                        {
                            "format": "step", "model_name": "000S",
                            "file": str(tmp_path / "pkg/02_Mold_CAD_Universal/000s.stp"),
                            "bytes": 4096, "verified": True, "closed_solid": True,
                            "solid_bodies": 2, "open_quilts": 0, "volume_error_pct": 0.003,
                            "leaf_parts_checked": 2,
                        }
                    ],
                    "all_roundtrip_verified": True,
                },
                "sla_stl": {
                    "dir": str(tmp_path / "pkg/03_SLA_Prototype_STL"),
                    "files": [str(tmp_path / "pkg/03_SLA_Prototype_STL/p_left.stl")],
                    "chord_height_mm": 0.015,
                    "angle_control_deg": 0.5,
                },
                "bom": {
                    "source_assembly": "CAR_MODE",
                    "source_ref": "car_mode.asm",
                    "total_unique_parts": 1,
                    "total_instances": 2,
                    "total_volume_mm3": 9135.78,
                    "items": [
                        {
                            "part_id": "p_left", "model_name": "P_LEFT", "model_type": "part",
                            "qty_per_set": 2, "volume_mm3": 4567.89, "area_mm2": 2345.67,
                            "bbox_mm": [40.0, 20.0, 12.0], "accuracy_type": "absolute",
                            "accuracy_mm": 0.001, "accuracy_ok": True,
                            "external_refs_count": 0, "naming_ok": True,
                            "disk_file": "01_Creo_Native/p_left.prt.1",
                        }
                    ],
                },
                "exported_files": ["a", "b", "c"],
                "roundtrip_verified": True,
                "warnings": ["parasolid_no_license"],
                "elapsed_ms": 880,
            },
        }

    client = NativePipeCreoEngine(tmp_path, transport=stub_transport, auto_spawn=False)
    res = client.factory_archive(
        ModelRef.parse("000s.asm"),
        output_dir=str(tmp_path / "pkg"),
        bom_source_assembly=ModelRef.parse("car_mode.asm"),
        work_dir=str(tmp_path),
    )

    assert len(captured) == 1
    req = captured[0]
    assert req["cmd"] == "v2_factory_archive"
    assert req["bom_source_assembly"] == "car_mode.asm"
    assert req["chord_height"] == 0.015
    assert req["angle_control"] == 0.5
    assert req["enforce_accuracy_mm"] == 0.001

    assert res.purged_versions_removed == 3
    assert res.parasolid_available is False
    assert res.all_roundtrip_verified is True
    assert res.roundtrip_results[0].leaf_parts_checked == 2
    assert res.bom_source_ref == "car_mode.asm"
    assert len(res.bom_items) == 1
    assert res.bom_items[0].qty_per_set == 2
    assert res.bom_items[0].area_mm2 == 2345.67


def test_mcp_creo_export_factory_package_envelope_budget(tmp_path: Path) -> None:
    app, _eng, store = _setup_app(tmp_path)
    store.save_skeleton(_verified_skeleton())
    server = create_mcp_server(app)

    async def _run() -> Any:
        return await server.call_tool(
            "creo_export",
            {
                "target": "000s.asm",
                "output_dir": str(tmp_path / "mcp_pkg"),
                "mode": "factory_package",
                "bom_source_assembly": "car_mode.asm",
            },
        )

    result = asyncio.run(_run())
    assert result.is_error is False
    text = result.content[0].text
    assert len(text.encode("utf-8")) <= 1536
    parsed = json.loads(text)
    assert parsed["ok"] is True
    assert parsed["mode"] == "factory_package"
    assert parsed["roundtrip_verified"] is True
