"""Read-only inspection and session services (strictly 0 KB disk write)."""

from __future__ import annotations

import json
from typing import Any

from creo_v2.domain.errors import CreoV2Error, ErrorCode
from creo_v2.domain.models import ModelRef
from creo_v2.ports.creo_engine import CreoEnginePort, EngineBatchInspectResult, SessionSnapshot
from creo_v2.ports.workspace_store import WorkspaceStorePort

VALID_SESSION_ACTIONS = frozenset(
    {"status", "list", "open", "close", "erase", "purge", "restart_daemon"}
)
VALID_INSPECT_LEVELS = frozenset({"summary", "tree", "topology", "mass", "interference"})
MAX_SUMMARY_ENVELOPE_BYTES = 1_536


def _json_bytes(obj: dict[str, Any]) -> int:
    return len(json.dumps(obj, ensure_ascii=False, separators=(",", ":")).encode("utf-8"))


class InspectService:
    """Zero-disk-write model inspection and session orchestration."""

    def __init__(self, engine: CreoEnginePort, store: WorkspaceStorePort) -> None:
        self._engine = engine
        self._store = store

    def session(
        self,
        action: str,
        *,
        target: str | dict[str, Any] | ModelRef | None = None,
        work_dir: str | None = None,
    ) -> dict[str, Any]:
        if action not in VALID_SESSION_ACTIONS:
            raise CreoV2Error(
                ErrorCode.VALIDATION_ERROR,
                f"Invalid session action '{action}'. Allowed: {', '.join(sorted(VALID_SESSION_ACTIONS))}.",
                stage="session",
            )
        ref = ModelRef.parse(target) if target is not None else None
        if action == "status":
            snap = self._engine.session_snapshot()
            locks = self._store.list_locks()
            return {
                "ok": True,
                "connected": snap.connected,
                "daemon_state": snap.daemon_state,
                "daemon_pid": snap.daemon_pid,
                "creo_alive": snap.creo_alive,
                "gui_available": snap.gui_available,
                "active_model": snap.active_model,
                "open_models": snap.open_models[:12],
                "work_dir": snap.work_dir,
                "locked_models": [e.ref for e in locks[:8]],
            }
        # erase must force-clear modified/unsaved session models; native soft-skips
        # when force_erase is false and still returns ok (erased=false), which lets
        # create=true batch jobs fail at preflight_create with "already exists".
        force_erase = action == "erase"
        result = self._engine.session_action(
            action, target=ref, work_dir=work_dir, force_erase=force_erase
        )
        if action == "erase":
            reason = result.get("reason")
            erased = result.get("erased")
            # Idempotent success: already absent. Soft-skip without force is not success.
            if erased is False and reason not in (None, "not_in_session"):
                raise CreoV2Error(
                    ErrorCode.ASSERTION_FAILED,
                    f"Session erase did not remove model (reason={reason!r}).",
                    stage="session_erase",
                    details=dict(result),
                    fix_hint="Close the model window in Creo or retry erase; create=true cannot proceed while the name remains.",
                )
            if result.get("absence_verified") is False and reason not in (
                None,
                "not_in_session",
                "model_has_unsaved_modifications",
            ):
                raise CreoV2Error(
                    ErrorCode.ASSERTION_FAILED,
                    f"Session erase was not absence-verified (reason={reason!r}).",
                    stage="session_erase",
                    details=dict(result),
                    fix_hint="Retry erase; do not create=true until the session name is gone.",
                )
        return {"ok": True, "action": action, **result}

    def session_snapshot(self) -> SessionSnapshot:
        return self._engine.session_snapshot()

    def inspect(
        self,
        *,
        target: str | dict[str, Any] | ModelRef = "",
        level: str = "summary",
        filter_spec: dict[str, Any] | None = None,
        near: dict[str, Any] | None = None,
        page: int = 1,
        limit: int = 50,
        batch_targets: list[str | dict[str, Any]] | None = None,
    ) -> dict[str, Any]:
        if batch_targets is not None:
            return self.batch_inspect(targets=batch_targets, level=level)
        if not target:
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "Either 'target' or 'batch_targets' is required for creo_inspect.", stage="inspect")
        if level not in VALID_INSPECT_LEVELS:
            raise CreoV2Error(
                ErrorCode.VALIDATION_ERROR,
                f"Invalid inspect level '{level}'. Allowed: {', '.join(sorted(VALID_INSPECT_LEVELS))}.",
                stage="inspect",
            )
        ref = ModelRef.parse(target)
        # Strictly read-only: never persists index or creates .creo_v2/
        stored = self._store.get_model_entry(ref)
        eff_limit = max(1, min(limit, 200))
        res = self._engine.inspect(
            ref,
            level=level,
            filter_spec=filter_spec,
            near=near,
            page=max(1, page),
            limit=eff_limit,
        )
        summary_dict = res.summary.to_compact_dict()
        if res.summary.area_mm2 > 0.0:
            summary_dict["surface_area_mm2"] = round(res.summary.area_mm2, 3)
        if res.summary.mass_g is not None:
            summary_dict["mass_g"] = round(res.summary.mass_g, 4)
        if res.bbox_min is not None:
            summary_dict["bbox_min"] = [round(v, 3) for v in res.bbox_min]
        if res.bbox_max is not None:
            summary_dict["bbox_max"] = [round(v, 3) for v in res.bbox_max]
        if res.suppressed_features > 0:
            summary_dict["features_suppressed"] = res.suppressed_features

        payload: dict[str, Any] = {
            "ok": True,
            "model": {
                "ref": ref.ref,
                "revision": stored.revision,
                "state_hash": res.model.state_hash or stored.state_hash,
            },
            "level": level,
            "summary": summary_dict,
            "elapsed_ms": res.elapsed_ms,
        }
        if stored.lock.status != "unlocked":
            payload["lock_status"] = stored.lock.status

        if level == "summary":
            if res.feature_type_counts:
                ordered = sorted(res.feature_type_counts.items(), key=lambda kv: (-kv[1], kv[0]))
                ftc: dict[str, int] = {}
                for k, v in ordered:
                    ftc[k] = v
                    summary_dict["feature_type_counts"] = ftc
                    if _json_bytes(payload) > MAX_SUMMARY_ENVELOPE_BYTES - 96:
                        ftc.pop(k, None)
                        break
                if ftc:
                    summary_dict["feature_type_counts"] = ftc
                else:
                    summary_dict.pop("feature_type_counts", None)
            if res.external_refs_targets:
                ext_list: list[str] = []
                for tgt_name in res.external_refs_targets[:16]:
                    payload["external_refs_targets"] = [*ext_list, tgt_name]
                    if _json_bytes(payload) <= MAX_SUMMARY_ENVELOPE_BYTES - 32:
                        ext_list.append(tgt_name)
                    else:
                        break
                if ext_list:
                    payload["external_refs_targets"] = ext_list
                else:
                    payload.pop("external_refs_targets", None)
        elif level == "mass":
            if res.mass_properties is not None:
                payload["mass_properties"] = res.mass_properties
            if res.items:
                payload["items"] = res.items[:eff_limit]
        else:
            payload["page"] = res.page
            payload["total_items"] = res.total_items
            payload["items"] = res.items[:eff_limit]
            if level == "tree" and res.components:
                payload["components_count"] = len(res.components)
                payload["components"] = res.components

        if res.selector_anchors:
            anchors_cap = res.selector_anchors[:8]
            if level == "summary":
                kept: list[dict[str, Any]] = []
                for anc in anchors_cap:
                    payload["selector_anchors"] = [*kept, anc]
                    if _json_bytes(payload) <= MAX_SUMMARY_ENVELOPE_BYTES:
                        kept.append(anc)
                    else:
                        break
                if kept:
                    payload["selector_anchors"] = kept
                else:
                    payload.pop("selector_anchors", None)
            else:
                payload["selector_anchors"] = anchors_cap
        return payload

    def batch_inspect(
        self,
        *,
        targets: list[str | dict[str, Any]],
        level: str = "summary",
        stop_on_error: bool = False,
    ) -> dict[str, Any]:
        """Single-IPC zero-disk-write CT scan across multiple parts/assemblies (auto-fallback for fakes)."""
        if not targets:
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "'batch_targets' must be a non-empty list.", stage="inspect")
        if level not in VALID_INSPECT_LEVELS:
            raise CreoV2Error(
                ErrorCode.VALIDATION_ERROR,
                f"Invalid inspect level '{level}'. Allowed: {', '.join(sorted(VALID_INSPECT_LEVELS))}.",
                stage="inspect",
            )
        items: list[dict[str, Any]] = []
        refs: list[ModelRef] = []
        for idx, entry in enumerate(targets):
            if isinstance(entry, dict):
                raw_t = entry.get("target") or entry.get("ref")
                if not isinstance(raw_t, str) or not raw_t.strip():
                    raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"batch_targets[{idx}] requires 'target'.", stage="inspect")
                it_lvl = str(entry.get("level") or level)
                if it_lvl not in VALID_INSPECT_LEVELS:
                    raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"Invalid level '{it_lvl}' at batch_targets[{idx}].", stage="inspect")
                ref = ModelRef.parse(raw_t)
                refs.append(ref)
                item_d = dict(entry)
                item_d["target"] = ref.ref
                item_d["level"] = it_lvl
                items.append(item_d)
            else:
                ref = ModelRef.parse(str(entry))
                refs.append(ref)
                items.append({"target": ref.ref, "level": level})

        wdir = str(self._store.root_dir())
        native_batch = self._engine.batch_inspect(items, level=level, work_dir=wdir, stop_on_error=stop_on_error)
        out_items: list[dict[str, Any]] = []
        if isinstance(native_batch, EngineBatchInspectResult):
            for idx, r in enumerate(native_batch.results):
                ref_i = refs[idx] if idx < len(refs) else ModelRef.parse(r.target or f"item_{idx}")
                stored = self._store.get_model_entry(ref_i)
                if r.ok and r.result is not None:
                    sd = r.result.summary.to_compact_dict()
                    if r.result.summary.area_mm2 > 0.0:
                        sd["surface_area_mm2"] = round(r.result.summary.area_mm2, 3)
                    row: dict[str, Any] = {
                        "ref": ref_i.ref, "ok": True, "level": r.level,
                        "revision": stored.revision, "state_hash": r.result.model.state_hash or stored.state_hash,
                        "summary": sd,
                    }
                    if r.level == "interference":
                        row["interference_count"] = r.result.total_items
                        row["items"] = r.result.items[:20]
                    elif r.level == "mass" and r.result.mass_properties:
                        row["mass_properties"] = r.result.mass_properties
                    elif r.level == "tree" and r.result.components:
                        row["components_count"] = len(r.result.components)
                    out_items.append(row)
                else:
                    out_items.append({"ref": ref_i.ref, "ok": False, "level": r.level, "error": r.error})
            return {
                "ok": native_batch.failed == 0, "batch": True, "level": level,
                "total": native_batch.total, "succeeded": native_batch.succeeded,
                "failed": native_batch.failed, "elapsed_ms": native_batch.elapsed_ms,
                "items": out_items,
            }

        # Graceful fallback for engines/fakes without native v2_batch_inspect
        ok_cnt, fail_cnt = 0, 0
        for item_d in items:
            try:
                single = self.inspect(target=str(item_d["target"]), level=str(item_d["level"]))
                ok_cnt += 1
                out_items.append({
                    "ref": single["model"]["ref"], "ok": True, "level": single["level"],
                    "revision": single["model"]["revision"], "state_hash": single["model"]["state_hash"],
                    "summary": single["summary"],
                })
            except CreoV2Error as exc:
                fail_cnt += 1
                out_items.append({"ref": str(item_d["target"]), "ok": False, "level": str(item_d["level"]), "error": {"code": exc.error.code.value, "message": exc.error.message}})
                if stop_on_error:
                    break
        return {
            "ok": fail_cnt == 0, "batch": True, "level": level,
            "total": len(items), "succeeded": ok_cnt, "failed": fail_cnt,
            "elapsed_ms": 0, "items": out_items,
        }
