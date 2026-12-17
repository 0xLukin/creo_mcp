"""ModelTxService: atomic part write transaction state machine (locks, idempotency, checkpoint, rollback, mirror/split)."""

from __future__ import annotations

import inspect
import tempfile
import threading
import time
import uuid
from pathlib import Path
from typing import Any, Literal

from creo_v2.application.job_manager import (
    DEFAULT_BACKGROUND_TIMEOUT_SECONDS,
    DEFAULT_SYNC_BUDGET_SECONDS,
    JobManager,
)
from creo_v2.application.tx_common import (
    acquire_write_lock_and_checkpoint,
    check_create_or_revision,
    check_idempotency_lock_and_baseline,
    check_idempotency_only,
    commit_entry,
    escalate_unknown_outcome,
    request_digest,
    rollback_or_escalate,
)
from creo_v2.compiler import compile_model_plan
from creo_v2.compiler.healing_compiler import plan_surgical_heal
from creo_v2.domain.errors import CreoV2Error, ErrorCode, RollbackStatus
from creo_v2.domain.models import (
    LockState,
    MaterialProfile,
    ModelIdentity,
    ModelReceipt,
    ModelRef,
    ModelSummary,
    ModelType,
    PartProfile,
    SurfaceFinish,
    VerificationSummary,
    strip_creo_version_suffix,
)
from creo_v2.ports.creo_engine import CreoEnginePort, EngineBatchExecResult, EngineExecResult
from creo_v2.ports.media import ProgressCallback
from creo_v2.ports.workspace_store import ModelIndexEntry, WorkspaceStorePort


def _to_float3(val: Any) -> tuple[float, float, float]:
    if isinstance(val, (list, tuple)) and len(val) == 3:
        return (float(val[0]), float(val[1]), float(val[2]))
    return (0.0, 0.0, 0.0)


def _supports_kwarg(fn: Any, kwarg: str) -> bool:
    try:
        sig = inspect.signature(fn)
    except (TypeError, ValueError):
        return False
    for param in sig.parameters.values():
        if param.name == kwarg or param.kind == inspect.Parameter.VAR_KEYWORD:
            return True
    return False


def _canonical_child_ref(raw_ref: str, store: WorkspaceStorePort) -> ModelRef:
    """Normalize workspace-local absolute/versioned child path into clean workspace-relative ref."""
    parsed = ModelRef.parse(raw_ref)
    stripped = Path(strip_creo_version_suffix(str(store.resolve_model_path(parsed))))
    try:
        rel = stripped.relative_to(store.root_dir()).as_posix()
        return ModelRef.parse(rel, default_type=parsed.model_type)
    except ValueError:
        return ModelRef.parse(strip_creo_version_suffix(parsed.ref), default_type=parsed.model_type)


def _normalize_produced_receipt(raw: dict[str, Any], store: WorkspaceStorePort) -> ModelReceipt | None:
    """Normalize either a nested ModelReceipt dict or C++ v2 flat {ref,name,state_hash,summary} and index it."""
    if isinstance(raw.get("model"), dict):
        try:
            rec = ModelReceipt.model_validate(raw)
        except Exception:
            return None
        child_ref = _canonical_child_ref(rec.model.ref, store)
        next_rev = max(1, rec.model.revision or (store.get_model_entry(child_ref).revision + 1))
        store.save_model_entry(child_ref, ModelIndexEntry(ref=child_ref.ref, revision=next_rev, state_hash=rec.model.state_hash, lock=LockState(status="unlocked")))
        return rec.model_copy(update={"model": rec.model.model_copy(update={"ref": child_ref.ref, "revision": next_rev})})

    ref_str = raw.get("ref") or raw.get("path") or raw.get("name")
    if not isinstance(ref_str, str) or not ref_str.strip():
        return None
    child_ref = _canonical_child_ref(ref_str, store)
    next_rev = max(1, store.get_model_entry(child_ref).revision + 1)
    sh = str(raw.get("state_hash") or "")
    raw_sum = raw.get("summary")
    sum_raw: dict[str, Any] = raw_sum if isinstance(raw_sum, dict) else {}
    summary = ModelSummary(
        solid=bool(sum_raw.get("solid", True)), volume_mm3=float(sum_raw.get("volume_mm3", 0.0)),
        area_mm2=float(sum_raw.get("area_mm2", 0.0)), bbox_mm=_to_float3(sum_raw.get("bbox_mm")),
        features=int(sum_raw.get("features", 0)), bodies=int(sum_raw.get("bodies", 1)),
        accuracy_mm=float(sum_raw.get("accuracy_mm", 0.001)),
    )
    store.save_model_entry(child_ref, ModelIndexEntry(ref=child_ref.ref, revision=next_rev, state_hash=sh, lock=LockState(status="unlocked")))
    return ModelReceipt(
        ok=True, model=ModelIdentity(ref=child_ref.ref, revision=next_rev, state_hash=sh),
        summary=summary, verified=VerificationSummary(saved_reloaded=True, assertions_passed=True),
    )


class ModelTxService:
    """Orchestrates atomic Creo part creation, macro execution, mirror/split/import, and edits."""

    def __init__(
        self,
        engine: CreoEnginePort,
        store: WorkspaceStorePort,
        jobs: JobManager,
        *,
        sync_budget_s: float = DEFAULT_SYNC_BUDGET_SECONDS,
        native_timeout_s: float = DEFAULT_BACKGROUND_TIMEOUT_SECONDS,
    ) -> None:
        self._engine = engine
        self._store = store
        self._jobs = jobs
        self._sync_budget_s = sync_budget_s
        self._native_timeout_s = max(native_timeout_s, sync_budget_s + 30.0)

    def _fetch_existing_feature_history(
        self, ref: ModelRef, *, create: bool, part_profile: PartProfile
    ) -> tuple[set[str], list[dict[str, Any]]]:
        """Lightweight tree query on edits so cross-tx thin_shell pre-checks see prior draft/round/split."""
        if create or part_profile == "raw":
            return set(), []
        try:
            tree = self._engine.inspect(ref, level="tree", page=1, limit=200)
        except Exception:
            return set(), []
        items = [item for item in tree.items if isinstance(item, dict)]
        names = {
            str(n).strip()
            for item in items
            if isinstance((n := item.get("name") or item.get("label")), str) and n.strip()
        }
        return names, items

    def execute_model_tx(
        self, *, target: str | dict[str, Any] | ModelRef | None = None, ops: list[dict[str, Any]] | str | None = None,
        create: bool = False, model_type: ModelType | None = None, part_profile: PartProfile = "thin_shell",
        material_profile: MaterialProfile = "ABS", surface_finish: SurfaceFinish = "spark_erode",
        expected_revision: int | None = None, idempotency_key: str | None = None,
        dry_run: bool = False, verify: dict[str, Any] | None = None,
        auto_heal: bool = True,
        batch: list[dict[str, Any]] | None = None,
        verify_mode: str = "reload",
        auto_harden: bool = False,
        progress_cb: ProgressCallback | None = None,
    ) -> dict[str, Any]:
        if batch is not None:
            return self.execute_batch_model_tx(
                items=batch,
                default_part_profile=part_profile,
                default_material_profile=material_profile,
                default_surface_finish=surface_finish,
                verify_mode="memory_fast" if verify_mode == "memory_fast" else "reload",
                auto_harden=auto_harden,
                dry_run=dry_run,
                verify=verify,
                progress_cb=progress_cb,
            )
        if target is None or ops is None:
            raise CreoV2Error(
                ErrorCode.VALIDATION_ERROR,
                "Either ('target' and 'ops') or 'batch' must be provided to creo_model.",
                stage="validate_input",
            )
        started = time.monotonic()

        def _notify(stage: str, prog: float) -> None:
            if progress_cb is not None:
                try:
                    progress_cb(stage, prog)
                except Exception:
                    pass

        _notify("compiling", 0.1)
        ref = ModelRef.parse(target, default_type=model_type or "part")
        effective_type: ModelType = model_type or ref.model_type
        verify_opts = dict(verify) if verify else {}
        eff_verify_mode: Literal["reload", "memory_fast"] = (
            "memory_fast"
            if str(verify_opts.get("verify_mode", verify_mode)).lower() == "memory_fast"
            else "reload"
        )
        eff_auto_harden = bool(auto_harden or verify_opts.get("auto_harden", False))
        skeleton = self._store.load_skeleton()
        entry = self._store.get_model_entry(ref)

        existing_names, existing_history = self._fetch_existing_feature_history(
            ref, create=create, part_profile=part_profile
        )
        compile_kwargs: dict[str, Any] = {
            "part_profile": part_profile,
            "material_profile": material_profile,
            "surface_finish": surface_finish,
            "create": create,
            "current_revision": 0 if create else expected_revision,
            "existing_features": existing_names or None,
            "skeleton": skeleton,
        }
        if existing_history and _supports_kwarg(compile_model_plan, "existing_feature_history"):
            compile_kwargs["existing_feature_history"] = existing_history
        if eff_auto_harden and _supports_kwarg(compile_model_plan, "auto_harden"):
            compile_kwargs["auto_harden"] = True
            if isinstance(verify_opts.get("nominal_wall_mm"), (int, float)):
                compile_kwargs["nominal_wall_mm"] = float(verify_opts["nominal_wall_mm"])
            mpd = verify_opts.get("main_pull_dir")
            if isinstance(mpd, (list, tuple)) and len(mpd) == 3:
                compile_kwargs["main_pull_dir"] = (float(mpd[0]), float(mpd[1]), float(mpd[2]))
        compiled = compile_model_plan(ops, **compile_kwargs)
        native_ops = compiled.to_native_ops()

        req_sha = request_digest({
            "ref": ref.normalized_key, "create": create, "model_type": effective_type,
            "part_profile": part_profile, "material_profile": material_profile,
            "expected_revision": expected_revision, "ops": native_ops, "verify": verify_opts,
            "verify_mode": eff_verify_mode,
        })
        if not dry_run and (cached := check_idempotency_only(entry=entry, idempotency_key=idempotency_key, req_sha=req_sha)) is not None:
            _notify("done", 1.0)
            return cached

        _notify("guard_check", 0.25)
        check_create_or_revision(ref=ref, create=create, expected_revision=expected_revision, engine=self._engine, store=self._store)
        unverified_count = self._check_draft_dim_gate(ref=ref, skeleton_dims=skeleton.dimensions, allow_draft_dims=bool(verify_opts.get("allow_draft_dims", False)))

        hardening_actions = list(getattr(compiled, "hardening_actions", []) or [])
        if dry_run:
            _notify("done", 1.0)
            dry_out: dict[str, Any] = {
                "ok": True, "dry_run": True,
                "model": {"ref": ref.ref, "revision": entry.revision, "state_hash": entry.state_hash},
                "ops_count": len(native_ops), "macros_lowered": compiled.macros_lowered,
                "detected_route": compiled.process_report.detected_route,
                "warnings": compiled.warnings[:5], "unverified_critical_dims_count": unverified_count,
                "elapsed_ms": int((time.monotonic() - started) * 1000),
            }
            if hardening_actions:
                dry_out["hardened_count"] = len(hardening_actions)
            return dry_out

        check_idempotency_lock_and_baseline(
            ref=ref, entry=entry, create=create, expected_revision=expected_revision,
            idempotency_key=idempotency_key, req_sha=req_sha, engine=self._engine,
        )

        return self._jobs.run_with_progress(
            "creo_model",
            lambda report, cancel_ev: self._execute_locked_tx(
                ref=ref, entry=entry, create=create, model_type=effective_type, native_ops=native_ops,
                verify_opts=verify_opts, idempotency_key=idempotency_key, request_sha256=req_sha,
                warnings=compiled.warnings, unverified_critical_count=unverified_count, started=started,
                auto_heal=auto_heal, verify_mode=eff_verify_mode, existing_history=existing_history,
                report=report, cancel_event=cancel_ev,
            ),
            sync_budget_s=self._sync_budget_s,
            progress_cb=progress_cb,
        )

    def execute_batch_model_tx(
        self,
        *,
        items: list[dict[str, Any]],
        default_part_profile: PartProfile = "thin_shell",
        default_material_profile: MaterialProfile = "ABS",
        default_surface_finish: SurfaceFinish = "spark_erode",
        verify_mode: Literal["reload", "memory_fast"] = "memory_fast",
        auto_harden: bool = False,
        dry_run: bool = False,
        verify: dict[str, Any] | None = None,
        stop_on_error: bool = False,
        progress_cb: ProgressCallback | None = None,
    ) -> dict[str, Any]:
        """Single-IPC high-throughput batch modeling via v2_batch_exec (auto-fallback for fakes)."""
        started = time.monotonic()
        if not items:
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "'batch' must be a non-empty list of part items.", stage="batch_validate")
        skeleton = self._store.load_skeleton()
        verify_opts = dict(verify) if verify else {}
        ws_root = str(self._store.root_dir())
        compiled_items: list[dict[str, Any]] = []
        refs_order: list[ModelRef] = []
        dry_summaries: list[dict[str, Any]] = []

        for idx, raw in enumerate(items):
            if not isinstance(raw, dict) or not raw.get("target") or raw.get("ops") is None:
                raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"batch[{idx}] requires 'target' and 'ops'.", stage="batch_validate", op_index=idx)
            mtype_raw = raw.get("model_type")
            mtype: ModelType = mtype_raw if mtype_raw in ("part", "assembly", "drawing") else "part"
            ref = ModelRef.parse(raw["target"], default_type=mtype)
            refs_order.append(ref)
            is_create = bool(raw.get("create", True))
            p_prof: PartProfile = raw.get("part_profile", default_part_profile)
            m_prof: MaterialProfile = raw.get("material_profile", default_material_profile)
            s_fin: SurfaceFinish = raw.get("surface_finish", default_surface_finish)
            item_harden = bool(raw.get("auto_harden", auto_harden))
            ckw: dict[str, Any] = {
                "part_profile": p_prof, "material_profile": m_prof, "surface_finish": s_fin,
                "create": is_create, "skeleton": skeleton,
            }
            if item_harden and _supports_kwarg(compile_model_plan, "auto_harden"):
                ckw["auto_harden"] = True
                if isinstance(raw.get("nominal_wall_mm"), (int, float)):
                    ckw["nominal_wall_mm"] = float(raw["nominal_wall_mm"])
                mpd = raw.get("main_pull_dir")
                if isinstance(mpd, (list, tuple)) and len(mpd) == 3:
                    ckw["main_pull_dir"] = (float(mpd[0]), float(mpd[1]), float(mpd[2]))
            compiled = compile_model_plan(raw["ops"], **ckw)
            n_ops = compiled.to_native_ops()
            # Ensure target & derived paths stay strictly inside workspace_root
            self._store.resolve_model_path(ref).parent.mkdir(parents=True, exist_ok=True)
            item_payload: dict[str, Any] = {
                "target": ref.ref, "create": is_create, "model_type": mtype,
                "ops": n_ops, "work_dir": ws_root,
                "verify_mode": str(raw.get("verify_mode", verify_mode)),
                "save": bool(raw.get("save", True)),
            }
            if "overwrite" in raw:
                item_payload["overwrite"] = bool(raw["overwrite"])
            if isinstance(raw.get("cmd"), str) and raw["cmd"]:
                item_payload["cmd"] = raw["cmd"]
            if len(n_ops) == 1 and n_ops[0].get("op") in ("mirror_part", "split_bodies", "import_geometry"):
                op0 = dict(n_ops[0])
                for pk in ("output_path", "output_dir", "assemble_into", "file_path", "path"):
                    if isinstance(op0.get(pk), str) and str(op0[pk]).strip():
                        rp = self._resolve_workspace_path(str(op0[pk]), field_name=pk)
                        (rp if pk == "output_dir" else rp.parent).mkdir(parents=True, exist_ok=True)
                        op0[pk] = str(rp)
                n_ops = [op0]
                item_payload["ops"] = n_ops
            if isinstance(raw.get("verify"), dict):
                item_payload["assertions"] = raw["verify"]
            compiled_items.append(item_payload)
            dry_summaries.append({"target": ref.ref, "ops": len(n_ops), "warnings": len(compiled.warnings)})

        if dry_run:
            return {
                "ok": True, "dry_run": True, "batch": True, "total": len(compiled_items),
                "verify_mode": verify_mode, "items": dry_summaries[:12],
                "elapsed_ms": int((time.monotonic() - started) * 1000),
            }

        eff_stop = bool(verify_opts.get("stop_on_error", stop_on_error))

        def _run_batch(report: ProgressCallback, cancel_ev: threading.Event) -> dict[str, Any]:
            if cancel_ev.is_set():
                raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "Batch model tx cancelled before start.", stage="cancelled")
            report("native_batch_exec", 0.35)
            native_res = self._engine.batch_exec(
                compiled_items, work_dir=ws_root, verify_mode=verify_mode,
                save=True, stop_on_error=eff_stop, timeout_s=max(self._native_timeout_s, 600.0),
            )
            if isinstance(native_res, EngineBatchExecResult):
                report("indexing_batch_results", 0.85)
                rows_summary: list[dict[str, Any]] = []
                full_rows: list[dict[str, Any]] = []
                for idx, r in enumerate(native_res.results):
                    ref_i = refs_order[idx] if idx < len(refs_order) else ModelRef.parse(r.target or f"item_{idx}")
                    if r.ok and r.result is not None:
                        prev_e = self._store.get_model_entry(ref_i)
                        next_rev = max(1, prev_e.revision + 1)
                        sh = r.result.model.state_hash or r.result.fingerprint.feature_digest
                        self._store.save_model_entry(
                            ref_i, ModelIndexEntry(ref=ref_i.ref, revision=next_rev, state_hash=sh, lock=LockState(status="unlocked"))
                        )
                        for pm in r.result.produced_models:
                            if isinstance(pm, dict):
                                _normalize_produced_receipt(pm, self._store)
                        rows_summary.append({"ref": ref_i.ref, "ok": True, "rev": next_rev, "vol": round(r.result.summary.volume_mm3, 1)})
                        full_rows.append({"index": r.index, "target": ref_i.ref, "ok": True, "revision": next_rev, "state_hash": sh, "summary": r.result.summary.to_compact_dict(), "elapsed_ms": r.elapsed_ms})
                    else:
                        rows_summary.append({"ref": ref_i.ref, "ok": False, "err": str((r.error or {}).get("code") or "ERROR")})
                        full_rows.append({"index": r.index, "target": ref_i.ref, "ok": False, "error": r.error, "elapsed_ms": r.elapsed_ms})
                rpath = self._store.save_report("batch_model", {"verify_mode": native_res.verify_mode, "total": native_res.total, "succeeded": native_res.succeeded, "failed": native_res.failed, "results": full_rows})
                try:
                    rel_rp = rpath.resolve().relative_to(self._store.root_dir().resolve()).as_posix()
                except ValueError:
                    rel_rp = str(rpath)
                report("done", 1.0)
                return {
                    "ok": native_res.failed == 0, "batch": True, "verify_mode": native_res.verify_mode,
                    "total": native_res.total, "succeeded": native_res.succeeded, "failed": native_res.failed,
                    "failed_targets": [x["ref"] for x in rows_summary if not x["ok"]][:8],
                    "items": rows_summary[:8], "report_path": rel_rp,
                    "elapsed_ms": native_res.elapsed_ms or int((time.monotonic() - started) * 1000),
                }

            # Graceful fallback for engines/fakes without native v2_batch_exec
            ok_cnt, fail_cnt = 0, 0
            fb_rows: list[dict[str, Any]] = []
            for idx, raw in enumerate(items):
                try:
                    sub = self.execute_model_tx(
                        target=raw["target"], ops=raw["ops"], create=bool(raw.get("create", True)),
                        part_profile=raw.get("part_profile", default_part_profile),
                        material_profile=raw.get("material_profile", default_material_profile),
                        surface_finish=raw.get("surface_finish", default_surface_finish),
                        verify_mode=verify_mode, auto_harden=bool(raw.get("auto_harden", auto_harden)),
                    )
                    ok_cnt += 1
                    fb_rows.append({"ref": str(sub.get("model", {}).get("ref", raw["target"])), "ok": True, "rev": sub.get("model", {}).get("revision", 1)})
                except CreoV2Error as exc:
                    fail_cnt += 1
                    fb_rows.append({"ref": str(raw["target"]), "ok": False, "err": exc.error.code.value})
                    if eff_stop:
                        break
            report("done", 1.0)
            return {
                "ok": fail_cnt == 0, "batch": True, "verify_mode": verify_mode,
                "total": len(items), "succeeded": ok_cnt, "failed": fail_cnt,
                "failed_targets": [x["ref"] for x in fb_rows if not x["ok"]][:8],
                "items": fb_rows[:8], "elapsed_ms": int((time.monotonic() - started) * 1000),
            }

        return self._jobs.run_with_progress(
            "creo_model_batch", _run_batch, sync_budget_s=self._sync_budget_s, progress_cb=progress_cb,
        )

    @staticmethod
    def _check_draft_dim_gate(*, ref: ModelRef, skeleton_dims: dict[str, Any], allow_draft_dims: bool) -> int:
        if not skeleton_dims:
            return 0
        unverified = [
            k for k, d in skeleton_dims.items()
            if not d.is_factory_ready and (d.part_id is None or d.part_id.lower() == ref.model_name.lower())
        ]
        if unverified and not allow_draft_dims:
            raise CreoV2Error(
                ErrorCode.VALIDATION_ERROR,
                f"Blocked by dimension confidence gate: {len(unverified)} critical dims unverified ({', '.join(unverified[:4])}).",
                stage="guard_confidence", guide_topic="sop",
                fix_hint="Verify via caliper_blueprint, or pass verify={'allow_draft_dims': True} for draft preview.",
            )
        return len(unverified)

    def _resolve_workspace_path(self, raw_path: str, *, field_name: str = "path") -> Path:
        """Resolve relative paths against workspace_root and block traversal/UNC escapes."""
        cleaned = raw_path.strip()
        if not cleaned or cleaned.startswith("\\\\") or cleaned.startswith("//"):
            raise CreoV2Error(
                ErrorCode.VALIDATION_ERROR,
                f"Invalid or unsafe {field_name}: {raw_path!r}",
                stage="validate_path",
            )
        p = Path(cleaned)
        if ".." in p.parts:
            raise CreoV2Error(
                ErrorCode.VALIDATION_ERROR,
                f"Path traversal ('..') is forbidden in {field_name}: {raw_path!r}",
                stage="validate_path",
            )
        if p.is_absolute():
            return p.resolve()
        ws_root = self._store.root_dir().resolve()
        candidate = (ws_root / p).resolve()
        try:
            candidate.relative_to(ws_root)
        except ValueError as exc:
            raise CreoV2Error(
                ErrorCode.VALIDATION_ERROR,
                f"{field_name} escapes workspace root: {raw_path!r}",
                stage="validate_path",
            ) from exc
        return candidate

    def _dispatch_native_ops(
        self, *, ref: ModelRef, create: bool, model_type: ModelType, native_ops: list[dict[str, Any]],
        verify_opts: dict[str, Any], preview_req_path: str | None, timeout_s: float,
        verify_mode: Literal["reload", "memory_fast"] = "reload",
    ) -> EngineExecResult:
        ws_root = str(self._store.root_dir())
        if len(native_ops) == 1 and native_ops[0].get("op") == "mirror_part":
            p = native_ops[0]
            raw_out = str(p["output_path"])
            resolved_out = self._resolve_workspace_path(raw_out, field_name="output_path")
            if _supports_kwarg(self._engine.mirror_part, "work_dir"):
                resolved_out.parent.mkdir(parents=True, exist_ok=True)
                return self._engine.mirror_part(
                    ref, output_path=str(resolved_out), mirror_plane=p.get("mirror_plane", "RIGHT"),
                    mode=str(p.get("mode", "shell_pair_mirror")), strategy=str(p.get("strategy", "auto")),
                    break_dependency=bool(p.get("break_dependency", False)), overwrite=bool(p.get("overwrite", False)),
                    work_dir=ws_root, timeout_s=timeout_s,
                )
            return self._engine.mirror_part(
                ref, output_path=raw_out, mirror_plane=p.get("mirror_plane", "RIGHT"),
                mode=str(p.get("mode", "shell_pair_mirror")), strategy=str(p.get("strategy", "auto")),
                break_dependency=bool(p.get("break_dependency", False)), overwrite=bool(p.get("overwrite", False)),
                timeout_s=timeout_s,
            )
        if len(native_ops) == 1 and native_ops[0].get("op") == "split_bodies":
            p = native_ops[0]
            raw_dir = str(p["output_dir"])
            resolved_dir = self._resolve_workspace_path(raw_dir, field_name="output_dir")
            raw_asm = p.get("assemble_into")
            resolved_asm = (
                self._resolve_workspace_path(str(raw_asm), field_name="assemble_into")
                if isinstance(raw_asm, str) and raw_asm.strip()
                else None
            )
            if _supports_kwarg(self._engine.split_bodies, "work_dir"):
                resolved_dir.mkdir(parents=True, exist_ok=True)
                if resolved_asm is not None:
                    resolved_asm.parent.mkdir(parents=True, exist_ok=True)
                return self._engine.split_bodies(
                    ref, output_dir=str(resolved_dir), mode=str(p.get("mode", "independent")),
                    break_dependency=bool(p.get("break_dependency", False)), bodies=p.get("bodies"),
                    assemble_into=str(resolved_asm) if resolved_asm is not None else None,
                    overwrite=bool(p.get("overwrite", False)), work_dir=ws_root, timeout_s=timeout_s,
                )
            return self._engine.split_bodies(
                ref, output_dir=raw_dir, mode=str(p.get("mode", "independent")),
                break_dependency=bool(p.get("break_dependency", False)), bodies=p.get("bodies"),
                assemble_into=str(raw_asm) if isinstance(raw_asm, str) and raw_asm.strip() else None,
                overwrite=bool(p.get("overwrite", False)), timeout_s=timeout_s,
            )
        if len(native_ops) == 1 and native_ops[0].get("op") == "import_geometry":
            p = native_ops[0]
            file_path = str(p.get("file_path") or p.get("path") or "")
            if hasattr(self._engine, "import_geometry") and file_path:
                resolved_file = self._resolve_workspace_path(file_path, field_name="file_path")
                self._store.resolve_model_path(ref).parent.mkdir(parents=True, exist_ok=True)
                return self._engine.import_geometry(
                    ref, file_path=str(resolved_file),
                    fmt=str(p["format"]) if isinstance(p.get("format"), str) else None,
                    work_dir=ws_root, timeout_s=timeout_s,
                )
        if verify_mode != "reload" and _supports_kwarg(self._engine.execute_plan, "verify_mode"):
            try:
                return self._engine.execute_plan(
                    ref, create=create, model_type=model_type, ops=native_ops,
                    verify=verify_opts or None, work_dir=ws_root,
                    render_preview_path=preview_req_path, verify_mode=verify_mode, timeout_s=timeout_s,
                )
            except TypeError:
                pass
        return self._engine.execute_plan(
            ref, create=create, model_type=model_type, ops=native_ops,
            verify=verify_opts or None, work_dir=ws_root,
            render_preview_path=preview_req_path, timeout_s=timeout_s,
        )

    def _reset_before_heal_retry(self, *, ref: ModelRef, create: bool, cp: Any) -> None:
        """Restore clean baseline in Creo memory/disk before executing a surgical heal retry."""
        try:
            if create:
                self._engine.session_action("erase", target=ref, force_erase=True)
                self._store.restore_checkpoint_file(cp, ref)
            else:
                restored = self._store.restore_checkpoint_file(cp, ref)
                self._engine.restore_from_checkpoint(ref, str(restored))
        except Exception:
            pass

    def _execute_locked_tx(
        self, *, ref: ModelRef, entry: ModelIndexEntry, create: bool, model_type: ModelType,
        native_ops: list[dict[str, Any]], verify_opts: dict[str, Any], idempotency_key: str | None,
        request_sha256: str, warnings: list[str], unverified_critical_count: int, started: float,
        auto_heal: bool = True, verify_mode: Literal["reload", "memory_fast"] = "reload",
        existing_history: list[dict[str, Any]] | None = None,
        report: ProgressCallback, cancel_event: threading.Event,
    ) -> dict[str, Any]:
        if cancel_event.is_set():
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "Model transaction cancelled before start.", stage="cancelled")
        report("checkpoint", 0.35)
        cp, locked = acquire_write_lock_and_checkpoint(ref=ref, entry=entry, owner="creo_model", store=self._store)
        preview_req_path: str | None = None
        if verify_opts.get("render_preview") is True:
            prev_dir = Path(tempfile.gettempdir()) / "creo_v2_previews"
            prev_dir.mkdir(parents=True, exist_ok=True)
            preview_req_path = str(prev_dir / f"{ref.model_name}_{uuid.uuid4().hex[:8]}.jpg")

        raw_max_rounds = verify_opts.get("max_heal_rounds", 3)
        max_heal_rounds = max(0, min(5, int(raw_max_rounds))) if auto_heal else 0
        current_ops = list(native_ops)
        healing_log: list[dict[str, Any]] = []
        heal_warnings: list[str] = []
        exec_res: EngineExecResult | None = None

        try:
            for round_idx in range(max_heal_rounds + 1):
                if cancel_event.is_set():
                    raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "Model transaction cancelled during heal loop.", stage="cancelled")
                stage_lbl = "native_exec" if round_idx == 0 else f"surgical_heal_retry_{round_idx}"
                report(stage_lbl, min(0.85, 0.45 + 0.12 * round_idx))
                try:
                    exec_res = self._dispatch_native_ops(
                        ref=ref, create=create, model_type=model_type, native_ops=current_ops,
                        verify_opts=verify_opts, preview_req_path=preview_req_path,
                        verify_mode=verify_mode, timeout_s=self._native_timeout_s,
                    )
                    reload_ok = True if verify_mode == "memory_fast" else exec_res.saved_reloaded
                    if not (exec_res.ok and reload_ok and exec_res.assertions_passed):
                        raise CreoV2Error(ErrorCode.ASSERTION_FAILED, "Post-write reload or assertion verification failed.", stage="save_and_verify")
                    break
                except CreoV2Error as exc:
                    if exc.error.code in (ErrorCode.UNKNOWN_OUTCOME, ErrorCode.DAEMON_UNAVAILABLE, ErrorCode.TOOLKIT_BUSY):
                        raise
                    if not auto_heal or round_idx >= max_heal_rounds:
                        raise
                    err_details: dict[str, Any] = dict(exc.error.details)
                    err_details.setdefault("code", exc.error.code.value)
                    err_details.setdefault("message", exc.error.message)
                    err_details.setdefault("stage", exc.error.stage)
                    if exc.error.op_index is not None:
                        err_details.setdefault("op_index", exc.error.op_index)
                    if exc.error.op_label:
                        err_details.setdefault("op_label", exc.error.op_label)
                    if exc.error.candidates:
                        err_details.setdefault("candidates", exc.error.candidates)
                    plan = plan_surgical_heal(
                        current_ops,
                        err_details,
                        attempt=round_idx + 1,
                        max_attempts=max_heal_rounds,
                        existing_history=existing_history,
                    )
                    if not plan.can_retry or not plan.patched_ops:
                        raise
                    report(f"surgical_heal_r{round_idx + 1}:{plan.strategy_name}", min(0.82, 0.50 + 0.10 * (round_idx + 1)))
                    healing_log.append({
                        "round": round_idx + 1,
                        "strategy": plan.strategy_name,
                        "op_index": plan.failed_op_index,
                        "action": plan.action_taken[:120],
                    })
                    heal_warnings.extend(plan.warnings)
                    current_ops = plan.patched_ops
                    self._reset_before_heal_retry(ref=ref, create=create, cp=cp)
        except CreoV2Error as exc:
            if exc.error.code in (ErrorCode.UNKNOWN_OUTCOME, ErrorCode.DAEMON_UNAVAILABLE):
                escalate_unknown_outcome(ref=ref, entry=locked, cp=cp, owner="creo_model", reason=exc.error.message, store=self._store)
                raise CreoV2Error(
                    ErrorCode.UNKNOWN_OUTCOME, exc.error.message, stage=exc.error.stage,
                    op_index=exc.error.op_index, op_label=exc.error.op_label,
                    rollback=RollbackStatus(attempted=False, succeeded=False, model_unchanged=False, current_revision=entry.revision),
                    fix_hint="Reconcile via creo_recover(action='inspect_lock|reconcile_accept|reconcile_rollback').",
                    guide_topic="error_recovery",
                ) from exc
            rb = rollback_or_escalate(ref=ref, original=entry, locked=locked, cp=cp, create=create, owner="creo_model", cause=exc, engine=self._engine, store=self._store)
            fail_details = dict(exc.error.details)
            if healing_log:
                fail_details["healing_attempted"] = len(healing_log)
            raise CreoV2Error(
                exc.error.code, exc.error.message, stage=exc.error.stage, op_index=exc.error.op_index,
                op_label=exc.error.op_label, rollback=rb, candidates=exc.error.candidates,
                fix_hint=exc.error.fix_hint, guide_topic=exc.error.guide_topic,
                details=fail_details if len(fail_details) <= 8 else {"error_category": fail_details.get("error_category"), "healing_attempted": len(healing_log)},
            ) from exc
        except Exception as exc:
            escalate_unknown_outcome(ref=ref, entry=locked, cp=cp, owner="creo_model", reason=f"Unhandled failure: {exc}", store=self._store)
            raise CreoV2Error(
                ErrorCode.UNKNOWN_OUTCOME, f"Unhandled failure during write transaction: {exc}", stage="native_exec",
                rollback=RollbackStatus(attempted=False, succeeded=False, model_unchanged=False, current_revision=entry.revision),
                guide_topic="error_recovery",
            ) from exc

        assert exec_res is not None
        report("committing", 0.90)
        new_rev = entry.revision + 1
        produced = [r for pm in exec_res.produced_models if isinstance(pm, dict) and (r := _normalize_produced_receipt(pm, self._store)) is not None]
        final_hash = exec_res.model.state_hash or exec_res.fingerprint.feature_digest or entry.state_hash
        merged_warnings = [*warnings, *heal_warnings]
        receipt = ModelReceipt(
            ok=True,
            model=ModelIdentity(ref=ref.ref, revision=new_rev, state_hash=final_hash),
            summary=exec_res.summary, changes=exec_res.changes,
            verified=VerificationSummary(saved_reloaded=exec_res.saved_reloaded, assertions_passed=exec_res.assertions_passed, unverified_critical_dims_count=unverified_critical_count),
            produced_models=produced, warnings=merged_warnings,
            elapsed_ms=exec_res.elapsed_ms or int((time.monotonic() - started) * 1000),
        )
        compact = receipt.to_compact_dict()
        if exec_res.preview_path:
            compact["preview_path"] = exec_res.preview_path
        if healing_log:
            compact["healed"] = True
            compact["healing_rounds"] = len(healing_log)
            compact["healing_log"] = [
                {"r": h["round"], "strategy": h["strategy"], "action": h["action"][:64]}
                for h in healing_log[:3]
            ]
            hpath = self._store.save_report(
                f"heal_{ref.model_name}_r{new_rev}",
                {"target": ref.ref, "revision": new_rev, "healing_log": healing_log, "final_ops": current_ops},
            )
            try:
                compact["healing_report"] = hpath.resolve().relative_to(self._store.root_dir().resolve()).as_posix()
            except ValueError:
                compact["healing_report"] = str(hpath)
        if verify_mode == "memory_fast":
            compact["verify_mode"] = "memory_fast"
        for k in ("strategy_used", "symmetry_check", "assembly"):
            if k in exec_res.extra_meta:
                val = exec_res.extra_meta[k]
                if k == "assembly" and isinstance(val, dict) and isinstance(val.get("ref"), str):
                    asm_meta = dict(val)
                    asm_meta["ref"] = _canonical_child_ref(asm_meta["ref"], self._store).ref
                    compact[k] = asm_meta
                else:
                    compact[k] = val
        commit_entry(ref=ref, prev=entry, new_rev=new_rev, state_hash=receipt.model.state_hash, cp=cp, idempotency_key=idempotency_key, req_sha=request_sha256, receipt=compact, store=self._store)
        return compact
