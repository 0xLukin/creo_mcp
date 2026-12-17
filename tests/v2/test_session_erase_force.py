"""Regression: InspectService.session('erase') must force-erase and fail loud.

Native v2_session soft-skips modified models when force_erase is false and still
returns ok with erased=false. create=true batch then fails at preflight_create with
'already exists in the Creo session'. Rebuild callers use InspectService.erase and
must force-clear, and must not treat an unconfirmed erase as success.
"""

from __future__ import annotations

from pathlib import Path

import pytest

from creo_v2.application.inspect_service import InspectService
from creo_v2.adapters.workspace.store import LocalWorkspaceStore
from creo_v2.domain.errors import CreoV2Error, ErrorCode

from tests.v2.fakes import FakeCreoEngine


def test_inspect_session_erase_passes_force_erase(tmp_path: Path) -> None:
    engine = FakeCreoEngine()
    engine.session_models.add("qt_chest_core")
    store = LocalWorkspaceStore(tmp_path)
    svc = InspectService(engine, store)

    res = svc.session("erase", target=str(tmp_path / "models" / "QT_CHEST_CORE.prt"))

    assert res["ok"] is True
    assert res["action"] == "erase"
    assert engine.last_force_erase is True
    assert engine.last_session_action == "erase"
    assert "qt_chest_core" not in engine.session_models
    assert res.get("erased") is True
    assert res.get("force_erase") is True


def test_inspect_session_list_does_not_force_erase(tmp_path: Path) -> None:
    engine = FakeCreoEngine()
    store = LocalWorkspaceStore(tmp_path)
    svc = InspectService(engine, store)

    res = svc.session("list")

    assert res["ok"] is True
    assert engine.last_force_erase is False
    assert engine.last_session_action == "list"


def test_inspect_session_erase_raises_when_native_leaves_model(tmp_path: Path) -> None:
    engine = FakeCreoEngine()

    def sticky_erase(action, *, target=None, work_dir=None, force_erase=False):
        engine.last_force_erase = force_erase
        engine.last_session_action = action
        if action == "erase":
            return {
                "action": action,
                "erased": False,
                "absence_verified": False,
                "reason": "erase_unconfirmed",
                "name": target.model_name if target else "",
                "work_dir": work_dir,
            }
        return {"action": action, "open_models": [], "work_dir": work_dir}

    engine.session_action = sticky_erase  # type: ignore[method-assign]
    store = LocalWorkspaceStore(tmp_path)
    svc = InspectService(engine, store)

    with pytest.raises(CreoV2Error) as ei:
        svc.session("erase", target="models/QT_WHEEL_HUB.prt")
    assert ei.value.error.code == ErrorCode.ASSERTION_FAILED
    assert ei.value.error.stage == "session_erase"


def test_inspect_session_erase_raises_on_window_occupied(tmp_path: Path) -> None:
    engine = FakeCreoEngine()

    def sticky_erase(action, *, target=None, work_dir=None, force_erase=False):
        engine.last_force_erase = force_erase
        engine.last_session_action = action
        if action == "erase":
            return {
                "action": action,
                "erased": False,
                "absence_verified": False,
                "reason": "window_occupied",
                "in_window": True,
                "open_assemblies": [],
                "name": "QT_WHEEL_HUB",
                "work_dir": work_dir,
            }
        return {"action": action, "open_models": [], "work_dir": work_dir}

    engine.session_action = sticky_erase  # type: ignore[method-assign]
    store = LocalWorkspaceStore(tmp_path)
    svc = InspectService(engine, store)

    with pytest.raises(CreoV2Error) as ei:
        svc.session("erase", target="models/QT_WHEEL_HUB.prt")
    assert ei.value.error.code == ErrorCode.ASSERTION_FAILED
    assert ei.value.error.stage == "session_erase"
    assert ei.value.error.details.get("reason") == "window_occupied"


def test_inspect_session_erase_raises_on_assembly_referenced(tmp_path: Path) -> None:
    engine = FakeCreoEngine()

    def sticky_erase(action, *, target=None, work_dir=None, force_erase=False):
        engine.last_force_erase = force_erase
        engine.last_session_action = action
        if action == "erase":
            return {
                "action": action,
                "erased": False,
                "absence_verified": False,
                "reason": "assembly_referenced",
                "in_window": False,
                "open_assemblies": ["QT_ASM_MAIN"],
                "name": "QT_WHEEL_HUB",
                "work_dir": work_dir,
            }
        return {"action": action, "open_models": [], "work_dir": work_dir}

    engine.session_action = sticky_erase  # type: ignore[method-assign]
    store = LocalWorkspaceStore(tmp_path)
    svc = InspectService(engine, store)

    with pytest.raises(CreoV2Error) as ei:
        svc.session("erase", target="models/QT_WHEEL_HUB.prt")
    assert ei.value.error.code == ErrorCode.ASSERTION_FAILED
    assert ei.value.error.stage == "session_erase"
    assert ei.value.error.details.get("reason") == "assembly_referenced"
    assert ei.value.error.details.get("open_assemblies") == ["QT_ASM_MAIN"]
