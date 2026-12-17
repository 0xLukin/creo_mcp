"""CreoEnginePort adapter speaking the 0x02 Length-Prefixed Framing v2 daemon protocol."""

from __future__ import annotations

import hashlib
import json
import os
import re
import subprocess
import time
import uuid
from collections.abc import Callable
from pathlib import Path
from typing import Any, Literal, cast

from creo_v2.adapters.native_pipe.win32_ipc import (
    cross_process_mutex,
    mutex_name_for_session,
    send_v2_frame_over_pipe,
)
from creo_v2.domain.dfm_rules import (
    MAX_SLOT_ASPECT_RATIO,
    MAX_WALL_RATIO_HOTSPOT,
    MIN_STEEL_GAP_MM,
    MIN_WALL_MM,
    SHUTOFF_MIN_DRAFT_DEG,
    DfmFinding,
    DfmSeverity,
    MoldComplexityEstimate,
)
from creo_v2.domain.errors import CreoV2Error, ErrorCode
from creo_v2.domain.models import (
    GeometryFingerprint,
    ModelChanges,
    ModelIdentity,
    ModelRef,
    ModelSummary,
    ModelType,
)
from creo_v2.ports.creo_engine import (
    AssembledComponent,
    BatchDfmItemResult,
    BatchExecItemResult,
    BatchInspectItemResult,
    BomPartInfo,
    ClearanceItem,
    CreoEnginePort,
    DrawingResult,
    EngineAssembleResult,
    EngineBatchDfmResult,
    EngineBatchExecResult,
    EngineBatchInspectResult,
    EngineDfmResult,
    EngineExecResult,
    EngineExportResult,
    EngineInspectResult,
    EngineRenderResult,
    ExplodedViewResult,
    FactoryArchiveResult,
    FamtableResult,
    InterferenceItem,
    InterferenceSummary,
    KinematicSweepResult,
    PullDirCandidate,
    PullDirOptimizeResult,
    RoundtripRecord,
    SessionSnapshot,
    SimprepResult,
    SkeletonActionResult,
    TransformSequenceResult,
)
from creo_v2.ports.dfm_heatmap import DFM_FLAG_SOLID_CORE, DfmMeshScalars

DEFAULT_IDLE_SECONDS = 300
STARTUP_WAIT_SECONDS = 20.0
CTRL_PROBE_TIMEOUT_SECONDS = 2.0
DEFAULT_LONG_OP_TIMEOUT_SECONDS = 300.0

TransportFn = Callable[[str, dict[str, object], int, float], dict[str, object]]
_CODE_MAP: dict[str, ErrorCode] = {e.value: e for e in ErrorCode}


def _str_list(v: Any) -> list[str]:
    if not isinstance(v, list):
        return []
    out: list[str] = []
    for x in v:
        if isinstance(x, dict):
            lbl = x.get("name") or x.get("label") or x.get("id")
            out.append(str(lbl) if lbl is not None else str(x))
        else:
            out.append(str(x))
    return out


def _safe_int(v: Any, default: int = 0) -> int:
    if v is None:
        return default
    if isinstance(v, bool):
        return int(v)
    if isinstance(v, (int, float)):
        return int(v)
    if isinstance(v, (list, tuple, dict, set)):
        return len(v)
    if isinstance(v, str):
        try:
            return int(float(v.strip()))
        except ValueError:
            return default
    return default


def _safe_float(v: Any, default: float = 0.0) -> float:
    if v is None or isinstance(v, bool):
        return default
    if isinstance(v, (int, float)):
        return float(v)
    if isinstance(v, str):
        try:
            return float(v.strip())
        except ValueError:
            return default
    return default


def _default_transport(
    pipe_name: str, payload: dict[str, object], connect_timeout_ms: int, io_timeout_s: float
) -> dict[str, object]:
    return send_v2_frame_over_pipe(
        pipe_name, payload, connect_timeout_ms=connect_timeout_ms, io_timeout_s=io_timeout_s
    )


def default_pipe_name(repo_root: Path, session_id: str = "") -> str:
    """Match legacy worker_daemon pipe naming so v1 and v2 share a single daemon instance."""
    base = str(repo_root.resolve()).lower()
    user = os.environ.get("USERNAME", "user").lower()
    digest = hashlib.sha256(f"{base}|{user}|{session_id.strip()}".encode()).hexdigest()[:16]
    return rf"\\.\pipe\creo_mcp_worker_{digest}"


def _read_repo_config(repo_root: Path) -> dict[str, Any]:
    cfg_path = repo_root / "config.json"
    if not cfg_path.is_file():
        return {}
    try:
        data = json.loads(cfg_path.read_text(encoding="utf-8-sig"))
        return data if isinstance(data, dict) else {}
    except (OSError, ValueError):
        return {}


def _is_creo_process_running() -> bool | None:
    """Fast (<150ms) check whether Creo Parametric (xtop.exe) is running on Windows."""
    if os.name != "nt":
        return None
    try:
        proc = subprocess.run(
            ["tasklist", "/FI", "IMAGENAME eq xtop.exe", "/NH"],
            capture_output=True, text=True, timeout=2.0, check=False,
        )
        return "xtop.exe" in (proc.stdout or "").lower()
    except (OSError, subprocess.SubprocessError):
        return None


def _build_creo_env(repo_root: Path) -> dict[str, str]:
    env = os.environ.copy()
    cfg = _read_repo_config(repo_root)
    if not cfg:
        return env
    creo_root = cfg.get("creo_root")
    if isinstance(creo_root, str) and creo_root:
        common = Path(creo_root) / "Common Files"
        dirs = [
            common / "x86e_win64/lib",
            common / "x86e_win64/obj",
            common / "libs/dfor/lib",
            Path(creo_root) / "Parametric/bin",
        ]
        prefix = ";".join(str(d) for d in dirs if d.is_dir())
        if prefix:
            env["PATH"] = f"{prefix};{env.get('PATH', '')}"
        env.setdefault("PRO_COMM_MSG_EXE", str(common / "x86e_win64/obj/pro_comm_msg.exe"))
        psf = Path(creo_root) / "Parametric/bin/parametric.psf"
        if not env.get("PTC_D_LICENSE_FILE") and psf.is_file():
            for line in psf.read_text(encoding="utf-8", errors="replace").splitlines():
                m = re.search(r"PTC_D_LICENSE_FILE[^=]*=(.+)$", line, re.I)
                if m and not line.lstrip().startswith("#"):
                    env["PTC_D_LICENSE_FILE"] = m.group(1).strip()
                    break
    return env


def _to_float3(val: Any) -> tuple[float, float, float]:
    if isinstance(val, (list, tuple)) and len(val) == 3:
        return (float(val[0]), float(val[1]), float(val[2]))
    return (0.0, 0.0, 0.0)


def _parse_dir_list(raw: Any) -> list[tuple[float, float, float]]:
    if not isinstance(raw, list):
        return []
    out: list[tuple[float, float, float]] = []
    for item in raw:
        if not isinstance(item, (list, tuple)) or len(item) != 3:
            continue
        x, y, z = _safe_float(item[0], 0.0), _safe_float(item[1], 0.0), _safe_float(item[2], 0.0)
        if abs(x) + abs(y) + abs(z) < 1e-6:
            continue
        out.append((round(x, 4), round(y, 4), round(z, 4)))
    return out


def _resolve_with_work_dir(raw_path: str, work_dir: str | None) -> str:
    if not raw_path or not work_dir:
        return raw_path
    p = Path(raw_path)
    if p.is_absolute():
        return str(p)
    return str((Path(work_dir) / p).resolve())


def _as_dict(val: Any) -> dict[str, Any]:
    return val if isinstance(val, dict) else {}


def _map_native_error(resp: dict[str, Any], default_stage: str = "native_exec") -> CreoV2Error:
    err_obj = resp.get("error")
    if isinstance(err_obj, dict):
        raw_code = str(err_obj.get("code", "DAEMON_UNAVAILABLE")).upper()
        tk_code = err_obj.get("tk_code")
        code = ErrorCode.CAPABILITY_UNAVAILABLE if tk_code == -40 else _CODE_MAP.get(raw_code, ErrorCode.REGEN_FAILED)
        cands = err_obj.get("candidates")
        details: dict[str, Any] = {}
        raw_details = err_obj.get("details")
        if isinstance(raw_details, dict):
            details.update(raw_details)
        for diag_key in (
            "failed_op_index", "action_index", "failed_op", "failed_label", "component",
            "failed_feature_id", "failed_feature_name", "failed_feature_type", "error_category",
            "parent_ids", "child_ids", "tk_status", "raw_message", "failure_class",
        ):
            if diag_key in err_obj and diag_key not in details and err_obj[diag_key] is not None:
                details[diag_key] = err_obj[diag_key]
        if tk_code is not None:
            details.setdefault("tk_code", tk_code)
        op_idx = err_obj.get("op_index")
        if not isinstance(op_idx, int) or isinstance(op_idx, bool):
            for idx_key in ("failed_op_index", "action_index"):
                cand_idx = details.get(idx_key)
                if isinstance(cand_idx, int) and not isinstance(cand_idx, bool):
                    op_idx = cand_idx
                    break
        op_lbl = err_obj.get("op_label") or details.get("failed_label") or details.get("component")
        return CreoV2Error(
            code,
            str(err_obj.get("message") or resp.get("reason") or "Creo native command failed."),
            stage=str(err_obj.get("stage") or default_stage),
            op_index=op_idx if isinstance(op_idx, int) else None,
            op_label=str(op_lbl) if op_lbl else None,
            candidates=cands if isinstance(cands, list) else [],
            fix_hint=str(err_obj["fix_hint"]) if err_obj.get("fix_hint") else None,
            details=details,
        )
    return CreoV2Error(ErrorCode.DAEMON_UNAVAILABLE, str(resp.get("reason") or "Unknown native daemon error"), stage=default_stage)


def _parse_summary(raw: dict[str, Any], top: dict[str, Any]) -> ModelSummary:
    mp = _as_dict(top.get("mass_properties"))
    area_val = raw.get("area_mm2")
    if area_val is None or _safe_float(area_val) == 0.0:
        for cand in (raw.get("surface_area_mm2"), top.get("surface_area_mm2"), mp.get("surface_area_mm2")):
            if cand is not None and _safe_float(cand) > 0.0:
                area_val = cand
                break
    vol_val = raw.get("volume_mm3")
    if vol_val is None or _safe_float(vol_val) == 0.0:
        for cand in (top.get("volume_mm3"), mp.get("volume_mm3")):
            if cand is not None and _safe_float(cand) > 0.0:
                vol_val = cand
                break
    bbox = _to_float3(raw.get("bbox_mm") or top.get("bbox_mm"))
    if bbox == (0.0, 0.0, 0.0):
        bmin_raw = raw.get("bbox_min") or top.get("bbox_min")
        bmax_raw = raw.get("bbox_max") or top.get("bbox_max")
        if (
            isinstance(bmin_raw, (list, tuple)) and len(bmin_raw) == 3
            and isinstance(bmax_raw, (list, tuple)) and len(bmax_raw) == 3
        ):
            bbox = (
                round(abs(_safe_float(bmax_raw[0]) - _safe_float(bmin_raw[0])), 4),
                round(abs(_safe_float(bmax_raw[1]) - _safe_float(bmin_raw[1])), 4),
                round(abs(_safe_float(bmax_raw[2]) - _safe_float(bmin_raw[2])), 4),
            )
    failed_raw = raw.get("failed_features")
    if failed_raw is None:
        failed_raw = raw.get("features_failed")
    if failed_raw is None:
        failed_raw = top.get("features_failed", 0)
    feat_raw = raw.get("features")
    if feat_raw is None:
        feat_raw = raw.get("feature_count")
    if feat_raw is None:
        feat_raw = top.get("features_total", 0)
    other_raw = raw.get("other_features")
    if other_raw is None:
        other_raw = raw.get("other_count")
    if other_raw is None:
        other_raw = top.get("other_feature_count", 0)
    bodies_raw = raw.get("bodies")
    if bodies_raw is None:
        bodies_raw = raw.get("body_count")
    if bodies_raw is None:
        bodies_raw = top.get("active_bodies_count")
    if bodies_raw is None:
        bodies_raw = top.get("bodies_count", 1)
    mass_raw = raw.get("mass_g")
    if mass_raw is None and mp.get("mass") is not None:
        mass_raw = mp.get("mass")
    return ModelSummary(
        solid=bool(raw.get("solid", top.get("solid", True))),
        volume_mm3=_safe_float(vol_val, 0.0),
        area_mm2=_safe_float(area_val, 0.0),
        mass_g=_safe_float(mass_raw) if mass_raw is not None else None,
        bbox_mm=bbox,
        features=_safe_int(feat_raw, 0),
        other_features=_safe_int(other_raw, 0),
        failed_features=_safe_int(failed_raw, 0),
        bodies=_safe_int(bodies_raw, 1),
        accuracy_mm=_safe_float(top.get("accuracy_mm", raw.get("accuracy_mm", 0.001)), 0.001),
        external_refs_count=_safe_int(top.get("external_refs_count", raw.get("external_refs_count", 0)), 0),
        units=str(top.get("units_length") or raw.get("units") or "mmNs"),
    )


class NativePipeCreoEngine(CreoEnginePort):
    """Persistent v2 daemon client using 0x02 framing, Ctrl-probe pipe, and Local\\ mutex."""

    def __init__(
        self,
        repo_root: Path,
        *,
        pipe_name: str | None = None,
        worker_exe: Path | None = None,
        idle_seconds: int = DEFAULT_IDLE_SECONDS,
        transport: TransportFn | None = None,
        auto_spawn: bool = True,
    ) -> None:
        self._repo_root = repo_root.resolve()
        self._worker_exe = worker_exe or (self._repo_root / "build/creo_worker.exe")
        self._state_file = self._repo_root / "build/worker_daemon.json"
        self._pipe_name = pipe_name or self._discover_or_default_pipe()
        self._ctrl_pipe_name = f"{self._pipe_name}_ctrl"
        self._idle_seconds = idle_seconds
        self._transport: TransportFn = transport or _default_transport
        self._auto_spawn = auto_spawn
        fp_seed = self._pipe_name.lower()
        if transport is not None and pipe_name is None:
            fp_seed = f"{fp_seed}|mock|{os.getpid()}|{id(self)}"
        self._session_fp = hashlib.sha256(fp_seed.encode()).hexdigest()[:16]

    @property
    def pipe_name(self) -> str:
        return self._pipe_name

    @property
    def ctrl_pipe_name(self) -> str:
        return self._ctrl_pipe_name

    def _read_state_json(self) -> dict[str, Any]:
        if not self._state_file.is_file():
            return {}
        try:
            return _as_dict(json.loads(self._state_file.read_text(encoding="utf-8-sig")))
        except (OSError, ValueError):
            return {}

    def _discover_or_default_pipe(self) -> str:
        pn = self._read_state_json().get("pipe_name")
        if isinstance(pn, str) and pn.startswith("\\\\.\\pipe\\"):
            return pn
        return default_pipe_name(self._repo_root, os.environ.get("CREO_MCP_SESSION_ID", ""))

    def _kill_daemon_process(self) -> None:
        pid = self._read_state_json().get("pid")
        if os.name == "nt" and isinstance(pid, int) and pid > 0:
            try:
                subprocess.run(["taskkill", "/PID", str(pid), "/T", "/F"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False, timeout=5)
            except OSError:
                pass
        try:
            self._state_file.unlink(missing_ok=True)
        except OSError:
            pass

    def _spawn_daemon(self) -> None:
        if not self._worker_exe.is_file():
            raise CreoV2Error(
                ErrorCode.DAEMON_UNAVAILABLE,
                f"creo_worker.exe not found at {self._worker_exe}.",
                stage="daemon_spawn",
                fix_hint="Run creo_recover(action='rebuild_worker', apply=True) to build native creo_worker.exe.",
            )
        # Fast-fail (<0.3s) when real transport is used and Creo Parametric (xtop.exe) is not running
        if self._transport is _default_transport:
            creo_running = _is_creo_process_running()
            if creo_running is False:
                cfg = _read_repo_config(self._repo_root)
                creo_root = cfg.get("creo_root") if isinstance(cfg.get("creo_root"), str) else None
                param_exe = str(Path(creo_root) / "Parametric/bin/parametric.exe") if creo_root else "parametric.exe"
                raise CreoV2Error(
                    ErrorCode.DAEMON_UNAVAILABLE,
                    "Creo Parametric (xtop.exe) is not running; cannot attach Creo v2 daemon.",
                    stage="daemon_spawn",
                    fix_hint=(
                        f"Launch Creo Parametric GUI first (e.g. '{param_exe}'), wait until session is ready, "
                        "then retry or verify with creo_session(action='status')."
                    ),
                    details={
                        "creo_running": False,
                        "auto_start_creo": bool(cfg.get("auto_start_creo", False)),
                        "parametric_exe": param_exe,
                    },
                )
            # Reap any stale/orphaned worker recorded in state file to prevent exit_code=23 dual-attach collision
            stale_pid = self._read_state_json().get("pid")
            if isinstance(stale_pid, int) and stale_pid > 0:
                self._kill_daemon_process()
                time.sleep(0.35)

        cmd = [str(self._worker_exe), "daemon", self._pipe_name, str(self._idle_seconds), str(self._state_file)]
        flags = getattr(subprocess, "CREATE_NO_WINDOW", 0x08000000) | getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0x00000200)

        for launch_attempt in range(2):
            try:
                proc = subprocess.Popen(
                    cmd, cwd=self._worker_exe.parent, env=_build_creo_env(self._repo_root),
                    stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                    creationflags=flags, close_fds=True,
                )
            except OSError as exc:
                raise CreoV2Error(ErrorCode.DAEMON_UNAVAILABLE, f"Failed to launch creo_worker.exe: {exc}", stage="daemon_spawn") from exc

            deadline = time.monotonic() + STARTUP_WAIT_SECONDS
            exited_rc: int | None = None
            while time.monotonic() < deadline:
                try:
                    if self._transport(self._pipe_name, {"cmd": "v2_ping", "req_id": uuid.uuid4().hex[:12]}, 400, 2.0).get("ok") is True:
                        return
                except Exception:
                    rc = proc.poll()
                    if rc is not None:
                        exited_rc = rc
                        break
                    time.sleep(0.2)
            if exited_rc is not None:
                # Exit code 23 indicates Creo async attach slot was still releasing from a prior worker; wait once & retry
                if exited_rc == 23 and launch_attempt == 0:
                    self._kill_daemon_process()
                    time.sleep(0.8)
                    continue
                raise CreoV2Error(
                    ErrorCode.DAEMON_UNAVAILABLE,
                    f"creo_worker.exe exited prematurely (exit_code={exited_rc}) before pipe became ready.",
                    stage="daemon_spawn",
                    fix_hint="Verify Creo Parametric GUI is running, no orphan creo_worker.exe holds the async connection, and PTC license/DLL paths are valid.",
                    details={"exit_code": exited_rc},
                )
        raise CreoV2Error(
            ErrorCode.DAEMON_UNAVAILABLE,
            "Creo v2 daemon did not become ready within 20s (Creo may be busy or blocked by a modal dialog).",
            stage="daemon_spawn",
            fix_hint="Check Creo Parametric for open dialogs or run creo_session(action='restart_daemon').",
        )

    def _call_v2(
        self,
        cmd: str,
        params: dict[str, Any] | None = None,
        *,
        timeout_s: float = 30.0,
        allow_spawn: bool = True,
        kill_on_timeout: bool = False,
    ) -> dict[str, Any]:
        payload: dict[str, object] = {"cmd": cmd, "req_id": uuid.uuid4().hex[:12], **(params or {})}
        with cross_process_mutex(mutex_name_for_session(self._session_fp), timeout_ms=5000):
            try:
                resp = self._transport(self._pipe_name, payload, 1500, timeout_s)
            except ConnectionError:
                if not (allow_spawn and self._auto_spawn):
                    raise CreoV2Error(ErrorCode.DAEMON_UNAVAILABLE, f"Creo daemon is offline on pipe {self._pipe_name}.", stage="native_ipc") from None
                self._spawn_daemon()
                try:
                    resp = self._transport(self._pipe_name, payload, 2000, timeout_s)
                except Exception as exc:
                    raise CreoV2Error(ErrorCode.DAEMON_UNAVAILABLE, f"Daemon IPC failed after launch: {exc}", stage="native_ipc") from exc
            except TimeoutError as exc:
                if kill_on_timeout:
                    self._kill_daemon_process()
                    raise CreoV2Error(ErrorCode.UNKNOWN_OUTCOME, f"Daemon timed out during '{cmd}' (possible modal dialog); terminated.", stage="ctrl_probe_timeout") from exc
                if self._transport is _default_transport:
                    # Cleanly recycle stalled read-only/render worker so next call does not hit exit_code=23 dual-attach collision
                    self._kill_daemon_process()
                    time.sleep(0.35)
                raise CreoV2Error(
                    ErrorCode.TOOLKIT_BUSY,
                    f"Daemon timed out waiting for '{cmd}' after {timeout_s:.1f}s; worker recycled.",
                    stage="native_ipc",
                    fix_hint="Retry the command or reduce view complexity / enable simprep on large assemblies.",
                ) from exc
            except OSError as exc:
                raise CreoV2Error(ErrorCode.DAEMON_UNAVAILABLE, f"Named pipe I/O failure during '{cmd}': {exc}", stage="native_ipc") from exc

        if resp.get("ok") is not True:
            raise _map_native_error(resp, default_stage=cmd)
        data = resp.get("data")
        if isinstance(data, dict):
            result = dict(data)
            if "elapsed_ms" not in result and isinstance(resp.get("elapsed_ms"), int):
                result["elapsed_ms"] = resp["elapsed_ms"]
            return result
        return dict(resp)

    def ping(self) -> dict[str, Any]:
        return self._call_v2("v2_ping", timeout_s=5.0)

    def health_probe(self) -> dict[str, Any]:
        try:
            resp = self._transport(self._ctrl_pipe_name, {"cmd": "health_probe", "req_id": uuid.uuid4().hex[:12]}, 400, CTRL_PROBE_TIMEOUT_SECONDS)
            data = resp.get("data")
            return dict(data) if isinstance(data, dict) else dict(resp)
        except Exception:
            return {"ok": False, "state": "offline", "creo_alive": False}

    def session_action(
        self, action: str, *, target: ModelRef | None = None, work_dir: str | None = None, force_erase: bool = False
    ) -> dict[str, Any]:
        if action == "restart_daemon":
            return self.restart_daemon()
        params: dict[str, Any] = {"action": action}
        if target is not None:
            params["target"] = target.ref
        if work_dir is not None:
            params["work_dir"] = work_dir
        if force_erase:
            params["force_erase"] = True
        return self._call_v2("v2_session", params, timeout_s=15.0)

    def session_snapshot(self) -> SessionSnapshot:
        probe = self.health_probe()
        if probe.get("ok") is True:
            state: Literal["idle", "busy", "offline"] = "busy" if str(probe.get("state")) == "busy" else "idle"
            try:
                sess = self._call_v2("v2_session", {"action": "status"}, timeout_s=4.0, allow_spawn=False)
            except CreoV2Error:
                sess = {}
            return SessionSnapshot(
                connected=bool(probe.get("creo_alive", True)),
                daemon_pid=probe.get("pid") if isinstance(probe.get("pid"), int) else None,
                daemon_state=state,
                creo_alive=bool(probe.get("creo_alive", True)),
                gui_available=bool(probe.get("gui_available", True)),
                active_model=sess.get("active_model") if isinstance(sess.get("active_model"), str) else None,
                open_models=list(sess.get("open_models", [])) if isinstance(sess.get("open_models"), list) else [],
                work_dir=sess.get("work_dir") if isinstance(sess.get("work_dir"), str) else None,
            )
        try:
            ping_data = self._call_v2("v2_ping", timeout_s=3.0, allow_spawn=False)
            return SessionSnapshot(
                connected=True,
                daemon_pid=ping_data.get("pid") if isinstance(ping_data.get("pid"), int) else None,
                daemon_state="idle",
                creo_alive=True,
                gui_available=bool(ping_data.get("gui_available", True)),
            )
        except CreoV2Error:
            return SessionSnapshot(connected=False, daemon_state="offline", creo_alive=False)

    def _parse_inspect_data(
        self, target: ModelRef, data: dict[str, Any], *, level: str, page: int
    ) -> EngineInspectResult:
        summary_raw = _as_dict(data.get("summary")) or data
        model_raw = _as_dict(data.get("model"))
        state_hash = str(data.get("state_hash") or model_raw.get("state_hash") or summary_raw.get("state_hash") or "")
        summary = _parse_summary(summary_raw, data)
        fp = GeometryFingerprint(
            units=summary.units, active_bodies=summary.bodies, volume_mm3=summary.volume_mm3,
            area_mm2=summary.area_mm2, bbox_mm=summary.bbox_mm, feature_digest=state_hash,
        )
        raw_items = (
            data.get("items")
            or data.get("features")
            or data.get("faces")
            or data.get("interferences")
            or data.get("pairs")
            or []
        )
        items = raw_items if isinstance(raw_items, list) else []
        anchors = data.get("selector_anchors") or []

        bmin_raw = data.get("bbox_min") or summary_raw.get("bbox_min")
        bmax_raw = data.get("bbox_max") or summary_raw.get("bbox_max")
        bbox_min = _to_float3(bmin_raw) if isinstance(bmin_raw, (list, tuple)) and len(bmin_raw) == 3 else None
        bbox_max = _to_float3(bmax_raw) if isinstance(bmax_raw, (list, tuple)) and len(bmax_raw) == 3 else None

        suppressed = _safe_int(
            data.get("features_suppressed")
            if data.get("features_suppressed") is not None
            else summary_raw.get("features_suppressed", 0),
            0,
        )
        raw_ftc = data.get("feature_type_counts") or summary_raw.get("feature_type_counts")
        feat_type_counts: dict[str, int] = (
            {str(k): _safe_int(v, 0) for k, v in raw_ftc.items()}
            if isinstance(raw_ftc, dict)
            else {}
        )
        raw_mp = data.get("mass_properties")
        mass_props = dict(raw_mp) if isinstance(raw_mp, dict) and raw_mp else None
        raw_comps = data.get("components")
        components = [c for c in raw_comps if isinstance(c, dict)] if isinstance(raw_comps, list) else []
        ext_targets = _str_list(data.get("external_refs_targets"))

        return EngineInspectResult(
            model=ModelIdentity(ref=target.ref, revision=0, state_hash=state_hash),
            summary=summary, level=level,
            items=items,
            page=_safe_int(data.get("page"), page),
            total_items=_safe_int(data.get("total_items"), len(items)),
            selector_anchors=anchors if isinstance(anchors, list) else [],
            fingerprint=fp,
            bbox_min=bbox_min,
            bbox_max=bbox_max,
            suppressed_features=suppressed,
            feature_type_counts=feat_type_counts,
            mass_properties=mass_props,
            components=components,
            external_refs_targets=ext_targets,
            elapsed_ms=_safe_int(data.get("elapsed_ms"), 0),
        )

    def inspect(
        self, target: ModelRef, *, level: str = "summary", filter_spec: dict[str, Any] | None = None,
        near: dict[str, Any] | None = None, page: int = 1, limit: int = 50,
    ) -> EngineInspectResult:
        params: dict[str, Any] = {"target": target.ref, "level": level, "page": page, "limit": limit}
        if filter_spec:
            params["filter"] = filter_spec
        if near:
            params["near"] = near.get("point") if "point" in near else near
        data = self._call_v2("v2_fast_inspect", params, timeout_s=20.0)
        return self._parse_inspect_data(target, data, level=level, page=page)

    def batch_inspect(
        self, items: list[dict[str, Any]], *, level: str = "summary",
        work_dir: str | None = None, stop_on_error: bool = False,
        timeout_s: float = 120.0,
    ) -> EngineBatchInspectResult:
        norm_items: list[dict[str, Any]] = []
        for raw in items:
            it = dict(raw)
            tgt = str(it.get("target") or "")
            if work_dir and tgt:
                it["target"] = _resolve_with_work_dir(tgt, work_dir)
                it.setdefault("work_dir", work_dir)
            it.setdefault("level", level)
            norm_items.append(it)
        params: dict[str, Any] = {
            "items": norm_items, "level": level, "stop_on_error": stop_on_error,
        }
        if work_dir:
            params["work_dir"] = work_dir
        data = self._call_v2("v2_batch_inspect", params, timeout_s=timeout_s)
        out_rows: list[BatchInspectItemResult] = []
        for idx, row in enumerate(data.get("results", []) if isinstance(data.get("results"), list) else []):
            if not isinstance(row, dict):
                continue
            r_tgt = str(row.get("target") or (items[idx].get("target") if idx < len(items) else ""))
            r_lvl = str(row.get("level") or level)
            ok = bool(row.get("ok", False))
            parsed_res: EngineInspectResult | None = None
            if ok and isinstance(row.get("data"), dict):
                parsed_res = self._parse_inspect_data(ModelRef.parse(r_tgt or f"item_{idx}"), row["data"], level=r_lvl, page=1)
            out_rows.append(BatchInspectItemResult(
                index=_safe_int(row.get("index"), idx),
                target=r_tgt,
                level=r_lvl,
                ok=ok,
                elapsed_ms=_safe_int(row.get("elapsed_ms"), 0),
                result=parsed_res,
                error=_as_dict(row.get("error")) or None,
            ))
        return EngineBatchInspectResult(
            total=_safe_int(data.get("total"), len(out_rows)),
            succeeded=_safe_int(data.get("succeeded"), sum(1 for r in out_rows if r.ok)),
            failed=_safe_int(data.get("failed"), sum(1 for r in out_rows if not r.ok)),
            stopped_early=bool(data.get("stopped_early", False)),
            elapsed_ms=_safe_int(data.get("elapsed_ms"), 0),
            results=out_rows,
        )

    def render(
        self, target: ModelRef, *, mode: str = "single", output_dir: str,
        section_planes: list[dict[str, Any]] | None = None, exclude_parts: list[str] | None = None,
        explode_options: dict[str, Any] | None = None,
    ) -> EngineRenderResult:
        params: dict[str, Any] = {"target": target.ref, "mode": mode, "output_dir": output_dir, "hide_datums": True}
        if section_planes:
            params["section_planes"] = section_planes
        if exclude_parts:
            params["exclude_parts"] = exclude_parts
        if explode_options:
            params.update(explode_options)
        render_timeout = 90.0 if mode in ("six_views", "exploded") else (60.0 if mode == "section" else 45.0)
        data = self._call_v2("v2_render", params, timeout_s=render_timeout)
        paths: list[str] = []
        views: list[str] = []
        for entry in data.get("images", []) if isinstance(data.get("images"), list) else []:
            if isinstance(entry, dict) and isinstance(entry.get("path"), str):
                paths.append(entry["path"])
                views.append(str(entry.get("name", f"view_{len(views)}")))
            elif isinstance(entry, str):
                paths.append(entry)
                views.append(f"view_{len(views)}")
        return EngineRenderResult(
            image_paths=paths, mode=str(data.get("mode", mode)), views=views,
            elapsed_ms=int(data.get("elapsed_ms", 0)), model_mutated=bool(data.get("model_contaminated", False)),
        )

    @staticmethod
    def _parse_exec_data(target: ModelRef, data: dict[str, Any], *, cmd: str = "v2_exec_plan") -> EngineExecResult:
        model_raw = _as_dict(data.get("source_model")) if cmd in ("v2_mirror_part", "v2_split_bodies") else _as_dict(data.get("model"))
        summary_raw = _as_dict(data.get("summary"))
        changes_raw, verified_raw = _as_dict(data.get("changes")), _as_dict(data.get("verified"))
        state_hash = str(model_raw.get("state_hash") or data.get("state_hash") or "")
        summary = _parse_summary(summary_raw, data)
        fp = GeometryFingerprint(
            units=summary.units, active_bodies=summary.bodies, volume_mm3=summary.volume_mm3,
            area_mm2=summary.area_mm2, bbox_mm=summary.bbox_mm, feature_digest=state_hash,
        )
        extra: dict[str, Any] = {
            str(k): data[k] for k in ("mode", "strategy_used", "symmetry_check", "assembly") if k in data
        }
        if "verify_mode" in verified_raw:
            extra["verify_mode"] = verified_raw["verify_mode"]
        return EngineExecResult(
            ok=True, model=ModelIdentity(ref=target.ref, revision=0, state_hash=state_hash),
            summary=summary, fingerprint=fp,
            changes=ModelChanges(
                created=list(changes_raw.get("created", [])),
                modified=list(changes_raw.get("modified", [])),
                deleted=list(changes_raw.get("deleted", [])),
            ),
            produced_models=cast(list[dict[str, Any]], data.get("produced_models", [])),
            saved_reloaded=bool(verified_raw.get("saved_reloaded", True)),
            assertions_passed=bool(verified_raw.get("assertions_passed", True)),
            preview_path=str(data["preview_path"]) if isinstance(data.get("preview_path"), str) else None,
            extra_meta=extra,
            elapsed_ms=_safe_int(data.get("elapsed_ms"), 0),
        )

    def execute_plan(
        self, target: ModelRef, *, create: bool, model_type: ModelType, ops: list[dict[str, Any]],
        verify: dict[str, Any] | None = None, work_dir: str | None = None,
        render_preview_path: str | None = None,
        verify_mode: Literal["reload", "memory_fast"] = "reload",
        timeout_s: float = DEFAULT_LONG_OP_TIMEOUT_SECONDS,
    ) -> EngineExecResult:
        params: dict[str, Any] = {
            "target": target.ref, "create": create, "model_type": model_type,
            "ops": ops, "save": True,
            "verify_mode": verify_mode,
            "verify_reload": verify_mode != "memory_fast",
        }
        if verify:
            params["assertions"] = verify
        if work_dir:
            params["work_dir"] = work_dir
        if render_preview_path:
            params["render_preview_path"] = render_preview_path
        data = self._call_v2("v2_exec_plan", params, timeout_s=timeout_s, kill_on_timeout=True)
        return self._parse_exec_data(target, data, cmd="v2_exec_plan")

    def batch_exec(
        self, items: list[dict[str, Any]], *, work_dir: str | None = None,
        verify_mode: Literal["reload", "memory_fast"] = "memory_fast",
        save: bool = True, stop_on_error: bool = False, timeout_s: float = 600.0,
    ) -> EngineBatchExecResult:
        norm_items: list[dict[str, Any]] = []
        for raw in items:
            it = dict(raw)
            it_wd = str(it.get("work_dir") or work_dir or "")
            if it_wd:
                it.setdefault("work_dir", it_wd)
                for pkey in ("output_path", "output_dir", "assemble_into", "file_path", "source_path"):
                    if isinstance(it.get(pkey), str) and it[pkey].strip():
                        it[pkey] = _resolve_with_work_dir(str(it[pkey]), it_wd)
                if isinstance(it.get("ops"), list):
                    norm_ops: list[dict[str, Any]] = []
                    for op in it["ops"]:
                        if isinstance(op, dict):
                            op_c = dict(op)
                            for op_pk in ("output_path", "output_dir", "assemble_into", "file_path", "source_path"):
                                if isinstance(op_c.get(op_pk), str) and op_c[op_pk].strip():
                                    op_c[op_pk] = _resolve_with_work_dir(str(op_c[op_pk]), it_wd)
                            norm_ops.append(op_c)
                    it["ops"] = norm_ops
            it.setdefault("verify_mode", verify_mode)
            it.setdefault("save", save)
            norm_items.append(it)
        params: dict[str, Any] = {
            "items": norm_items, "verify_mode": verify_mode,
            "save": save, "stop_on_error": stop_on_error,
        }
        if work_dir:
            params["work_dir"] = work_dir
        data = self._call_v2("v2_batch_exec", params, timeout_s=timeout_s, kill_on_timeout=True)
        rows: list[BatchExecItemResult] = []
        for idx, row in enumerate(data.get("results", []) if isinstance(data.get("results"), list) else []):
            if not isinstance(row, dict):
                continue
            r_tgt = str(row.get("target") or (items[idx].get("target") if idx < len(items) else f"item_{idx}"))
            r_cmd = str(row.get("cmd") or "v2_exec_plan")
            ok = bool(row.get("ok", False))
            parsed_res = (
                self._parse_exec_data(ModelRef.parse(r_tgt), row["data"], cmd=r_cmd)
                if ok and isinstance(row.get("data"), dict)
                else None
            )
            rows.append(BatchExecItemResult(
                index=_safe_int(row.get("index"), idx),
                target=r_tgt,
                cmd=r_cmd,
                ok=ok,
                elapsed_ms=_safe_int(row.get("elapsed_ms"), 0),
                result=parsed_res,
                error=_as_dict(row.get("error")) or None,
            ))
        return EngineBatchExecResult(
            total=_safe_int(data.get("total"), len(rows)),
            succeeded=_safe_int(data.get("succeeded"), sum(1 for r in rows if r.ok)),
            failed=_safe_int(data.get("failed"), sum(1 for r in rows if not r.ok)),
            stopped_early=bool(data.get("stopped_early", False)),
            verify_mode=str(data.get("verify_mode") or verify_mode),
            elapsed_ms=_safe_int(data.get("elapsed_ms"), 0),
            results=rows,
        )

    def mirror_part(
        self, target: ModelRef, *, output_path: str, mirror_plane: str | dict[str, Any] = "RIGHT",
        mode: str = "shell_pair_mirror", strategy: str = "auto", break_dependency: bool = False,
        overwrite: bool = False, work_dir: str | None = None,
        timeout_s: float = DEFAULT_LONG_OP_TIMEOUT_SECONDS,
    ) -> EngineExecResult:
        resolved_target = _resolve_with_work_dir(target.ref, work_dir) if target.is_path else target.ref
        resolved_out = _resolve_with_work_dir(output_path, work_dir)
        params: dict[str, Any] = {
            "target": resolved_target, "output_path": resolved_out, "mirror_plane": mirror_plane,
            "mode": mode, "strategy": strategy, "break_dependency": break_dependency,
            "overwrite": overwrite, "save": True, "verify_reload": True,
        }
        if work_dir:
            params["work_dir"] = work_dir
        data = self._call_v2("v2_mirror_part", params, timeout_s=timeout_s, kill_on_timeout=True)
        src_raw, summary_raw = _as_dict(data.get("source_model")), _as_dict(data.get("summary"))
        verified_raw = _as_dict(data.get("verified"))
        src_state_hash = str(src_raw.get("state_hash") or "")
        summary = _parse_summary(summary_raw, data)
        fp = GeometryFingerprint(
            units=summary.units, active_bodies=summary.bodies, volume_mm3=summary.volume_mm3,
            area_mm2=summary.area_mm2, bbox_mm=summary.bbox_mm, feature_digest=src_state_hash,
        )
        extra: dict[str, Any] = {str(k): data[k] for k in ("mode", "strategy_used", "symmetry_check") if k in data}
        return EngineExecResult(
            ok=True, model=ModelIdentity(ref=target.ref, revision=0, state_hash=src_state_hash),
            summary=summary, fingerprint=fp, changes=ModelChanges(created=["mirror_part"]),
            produced_models=cast(list[dict[str, Any]], data.get("produced_models", [])),
            saved_reloaded=bool(verified_raw.get("saved_reloaded", True)),
            assertions_passed=bool(verified_raw.get("assertions_passed", True)),
            extra_meta=extra, elapsed_ms=int(data.get("elapsed_ms", 0)),
        )

    def split_bodies(
        self, target: ModelRef, *, output_dir: str, mode: str = "independent",
        break_dependency: bool = False, bodies: list[dict[str, Any]] | None = None,
        assemble_into: str | None = None, overwrite: bool = False,
        work_dir: str | None = None, timeout_s: float = DEFAULT_LONG_OP_TIMEOUT_SECONDS,
    ) -> EngineExecResult:
        resolved_target = _resolve_with_work_dir(target.ref, work_dir) if target.is_path else target.ref
        resolved_dir = _resolve_with_work_dir(output_dir, work_dir)
        resolved_asm = _resolve_with_work_dir(assemble_into, work_dir) if assemble_into else None
        params: dict[str, Any] = {
            "target": resolved_target, "output_dir": resolved_dir, "mode": mode,
            "break_dependency": break_dependency, "overwrite": overwrite,
            "save": True, "verify_reload": True,
        }
        if bodies:
            params["bodies"] = bodies
        if resolved_asm:
            params["assemble_into"] = resolved_asm
        if work_dir:
            params["work_dir"] = work_dir
        data = self._call_v2("v2_split_bodies", params, timeout_s=timeout_s, kill_on_timeout=True)
        src_raw, verified_raw = _as_dict(data.get("source_model")), _as_dict(data.get("verified"))
        state_hash = str(src_raw.get("state_hash") or data.get("state_hash") or "")
        summary = _parse_summary(_as_dict(data.get("summary")), data)
        fp = GeometryFingerprint(
            units=summary.units, active_bodies=summary.bodies, volume_mm3=summary.volume_mm3,
            area_mm2=summary.area_mm2, bbox_mm=summary.bbox_mm, feature_digest=state_hash,
        )
        extra: dict[str, Any] = {str(k): data[k] for k in ("mode", "assembly") if k in data}
        return EngineExecResult(
            ok=True, model=ModelIdentity(ref=target.ref, revision=0, state_hash=state_hash),
            summary=summary, fingerprint=fp, changes=ModelChanges(created=["split_bodies"]),
            produced_models=cast(list[dict[str, Any]], data.get("produced_models", [])),
            saved_reloaded=bool(verified_raw.get("saved_reloaded", True)),
            assertions_passed=bool(verified_raw.get("assertions_passed", True)),
            extra_meta=extra, elapsed_ms=int(data.get("elapsed_ms", 0)),
        )

    def import_geometry(
        self, target: ModelRef, *, file_path: str, fmt: str | None = None,
        work_dir: str | None = None, timeout_s: float = 120.0,
    ) -> EngineExecResult:
        resolved_src = _resolve_with_work_dir(file_path, work_dir)
        params: dict[str, Any] = {
            "source_path": resolved_src, "file_path": resolved_src,
            "target": target.ref, "save": True, "verify_reload": True,
        }
        if fmt:
            params["format"] = fmt.lower()
        if work_dir:
            params["work_dir"] = work_dir
        data = self._call_v2("v2_import", params, timeout_s=timeout_s, kill_on_timeout=True)
        model_raw, summary_raw = _as_dict(data.get("model")), _as_dict(data.get("summary"))
        verified_raw = _as_dict(data.get("verified"))
        state_hash = str(model_raw.get("state_hash") or data.get("state_hash") or "")
        summary = _parse_summary(summary_raw, data)
        fp = GeometryFingerprint(
            units=summary.units, active_bodies=summary.bodies, volume_mm3=summary.volume_mm3,
            area_mm2=summary.area_mm2, bbox_mm=summary.bbox_mm, feature_digest=state_hash,
        )
        return EngineExecResult(
            ok=True, model=ModelIdentity(ref=target.ref, revision=0, state_hash=state_hash),
            summary=summary, fingerprint=fp, changes=ModelChanges(created=["import_geometry"]),
            saved_reloaded=bool(verified_raw.get("saved_reloaded", True)),
            assertions_passed=bool(verified_raw.get("assertions_passed", True)),
            elapsed_ms=int(data.get("elapsed_ms", 0)),
        )

    def assemble(
        self, target: ModelRef, *, create: bool, actions: list[dict[str, Any]],
        check_interference: bool = True, compute_clearance: bool = True,
        interference_allowlist: list[dict[str, Any]] | None = None,
        kinematic_sweep: dict[str, Any] | None = None,
        work_dir: str | None = None, timeout_s: float = DEFAULT_LONG_OP_TIMEOUT_SECONDS,
    ) -> EngineAssembleResult:
        params: dict[str, Any] = {
            "target": target.ref, "create": create, "actions": actions,
            "check_interference": check_interference, "compute_clearance": compute_clearance,
            "save": True, "verify_reload": True,
        }
        if interference_allowlist:
            params["interference_allowlist"] = interference_allowlist
        if kinematic_sweep:
            params["kinematic_sweep"] = kinematic_sweep
        if work_dir:
            params["work_dir"] = work_dir
        data = self._call_v2("v2_assemble", params, timeout_s=timeout_s, kill_on_timeout=True)
        model_raw, summary_raw = _as_dict(data.get("model")), _as_dict(data.get("summary"))
        changes_raw, verified_raw = _as_dict(data.get("changes")), _as_dict(data.get("verified"))
        intf_raw = _as_dict(data.get("interference"))
        state_hash = str(model_raw.get("state_hash") or data.get("state_hash") or "")
        comps = [AssembledComponent.model_validate(c) for c in data.get("components", []) if isinstance(c, dict)]
        intf_items = [InterferenceItem.model_validate(i) for i in intf_raw.get("items", []) if isinstance(i, dict)]
        verdict_raw = str(intf_raw.get("verdict", "PASS")).upper()
        verdict: Literal["PASS", "PASS_WITH_INTENT", "FAIL"] = (
            "FAIL" if verdict_raw == "FAIL" else ("PASS_WITH_INTENT" if verdict_raw == "PASS_WITH_INTENT" else "PASS")
        )
        intf = InterferenceSummary(
            verdict=verdict,
            total_pairs=int(intf_raw.get("total_pairs", len(intf_items))),
            failed_pairs=int(intf_raw.get("failed_pairs", 0)),
            allowed_pairs=int(intf_raw.get("allowed_pairs", 0)),
            items=intf_items,
        )
        clrs = [ClearanceItem.model_validate(c) for c in data.get("clearances", []) if isinstance(c, dict)]
        sweep_raw = data.get("kinematic_sweep")
        sweep = KinematicSweepResult.model_validate(sweep_raw) if isinstance(sweep_raw, dict) else None
        snaps = [str(s) for s in data.get("snapshots", [])] if isinstance(data.get("snapshots"), list) else []
        return EngineAssembleResult(
            ok=True, model=ModelIdentity(ref=target.ref, revision=0, state_hash=state_hash),
            summary=_parse_summary(summary_raw, data),
            placed=list(changes_raw.get("placed", [])), removed=list(changes_raw.get("removed", [])),
            components=comps, bom_summary=cast(list[dict[str, Any]], data.get("bom_summary", [])),
            interference=intf, clearances=clrs, kinematic_sweep=sweep, snapshots=snaps,
            saved_reloaded=bool(verified_raw.get("saved_reloaded", True)),
            elapsed_ms=int(data.get("elapsed_ms", 0)),
        )

    @staticmethod
    def _parse_dfm_data(target: ModelRef, data: dict[str, Any]) -> EngineDfmResult:
        m_raw = _as_dict(data.get("model"))
        c_raw = _as_dict(data.get("mold_complexity_estimate"))
        complexity = MoldComplexityEstimate(
            sliders=int(c_raw.get("sliders_needed", c_raw.get("sliders", 0))),
            lifters=int(c_raw.get("lifters_needed", c_raw.get("lifters", 0))),
            dead_undercut_faces=int(c_raw.get("dead_undercut_faces", 0)),
            thin_wall_zones=int(c_raw.get("thin_wall_zones", 0)),
            hotspot_zones=int(c_raw.get("thick_hotspot_zones", c_raw.get("hotspot_zones", 0))),
            thin_steel_zones=int(c_raw.get("thin_steel_zones", 0)),
            shutoff_violations=int(c_raw.get("shutoff_violations", 0)),
        )
        findings: list[DfmFinding] = []
        for d in data.get("defects", []) if isinstance(data.get("defects"), list) else []:
            if not isinstance(d, dict):
                continue
            sev_raw = str(d.get("severity", "error")).lower()
            sev = DfmSeverity.WARNING if sev_raw in ("warn", "warning") else DfmSeverity.FAIL
            pt = d.get("point_mm")
            anchor = _to_float3(pt) if isinstance(pt, (list, tuple)) and len(pt) == 3 else None
            findings.append(
                DfmFinding(
                    category=str(d.get("category", "unknown")), severity=sev,
                    message=str(d.get("message") or d.get("id") or "DFM violation"),
                    measured_value=float(d["measured"]) if isinstance(d.get("measured"), (int, float)) else None,
                    limit_value=float(d["threshold"]) if isinstance(d.get("threshold"), (int, float)) else None,
                    anchor_point=anchor, selector_hint=_as_dict(d.get("selector")),
                )
            )
        mesh_scalars: DfmMeshScalars | None = None
        ms_raw = data.get("mesh_scalars")
        if isinstance(ms_raw, dict):
            rf_val = ms_raw.get("tri_flags")
            rt_val = ms_raw.get("tri_thickness_mm")
            rs_val = ms_raw.get("tri_steel_gap_mm", ms_raw.get("tri_steel_mm"))
            raw_flags: list[Any] = rf_val if isinstance(rf_val, list) else []
            raw_thick: list[float] = [float(x) for x in rt_val] if isinstance(rt_val, list) else []
            raw_steel: list[float] = [float(x) for x in rs_val] if isinstance(rs_val, list) else []
            flags_out = [
                int(cf) | (DFM_FLAG_SOLID_CORE if idx < len(raw_thick) and raw_thick[idx] < 0.0 else 0)
                for idx, cf in enumerate(raw_flags)
            ]
            mesh_scalars = DfmMeshScalars(
                vertices=ms_raw.get("vertices", []), triangles=ms_raw.get("triangles", []),
                tri_normals=ms_raw.get("tri_normals", []), tri_draft_deg=ms_raw.get("tri_draft_deg", []),
                tri_thickness_mm=raw_thick, tri_steel_gap_mm=raw_steel, tri_flags=flags_out,
            )
        verdict_raw = str(data.get("verdict", "PASS")).upper()
        verdict_v: Literal["PASS", "WARN", "FAIL"] = (
            "FAIL" if verdict_raw == "FAIL" else ("WARN" if verdict_raw in ("WARN", "WARNING") else "PASS")
        )
        rec_sliders = _parse_dir_list(data.get("recommended_slider_dirs")) or _parse_dir_list(
            c_raw.get("recommended_slider_dirs")
        )
        return EngineDfmResult(
            model=ModelIdentity(ref=target.ref, revision=0, state_hash=str(m_raw.get("state_hash") or "")),
            verdict=verdict_v, stats=_as_dict(data.get("stats")), complexity=complexity,
            findings=findings, recommended_slider_dirs=rec_sliders, mesh_scalars=mesh_scalars,
            allowed_interference_count=_safe_int(data.get("allowed_interference_count"), 0),
            elapsed_ms=_safe_int(data.get("elapsed_ms"), 0),
        )

    def dfm_audit(
        self, target: ModelRef, *, main_pull_dir: tuple[float, float, float],
        slider_dirs: list[tuple[float, float, float]] | None = None,
        material: str = "ABS", nominal_wall_mm: float | None = None,
        surface_finish: str = "spark_erode", shutoff_check: bool = True,
        shutoff_selectors: list[dict[str, Any]] | None = None,
        interference_allowlist: list[dict[str, Any]] | None = None,
        include_mesh_scalars: bool = False, work_dir: str | None = None,
        timeout_s: float = 60.0,
    ) -> EngineDfmResult:
        params: dict[str, Any] = {
            "target": target.ref, "main_pull_dir": list(main_pull_dir),
            "slider_dirs": [list(d) for d in (slider_dirs or [])],
            "material": material, "surface_finish": surface_finish,
            "min_wall_mm": MIN_WALL_MM, "max_wall_ratio": MAX_WALL_RATIO_HOTSPOT,
            "min_steel_mm": MIN_STEEL_GAP_MM, "max_slot_aspect_ratio": MAX_SLOT_ASPECT_RATIO,
            "shutoff_check": shutoff_check, "shutoff_min_deg": SHUTOFF_MIN_DRAFT_DEG,
            "shutoff_selectors": shutoff_selectors or [],
            "include_mesh_scalars": include_mesh_scalars, "max_defects": 32,
        }
        if interference_allowlist:
            params["interference_allowlist"] = interference_allowlist
        if nominal_wall_mm is not None:
            params["nominal_wall_mm"] = nominal_wall_mm
        if work_dir:
            params["work_dir"] = work_dir
        data = self._call_v2("v2_dfm_audit", params, timeout_s=timeout_s)
        return self._parse_dfm_data(target, data)

    def batch_dfm(
        self, items: list[dict[str, Any]], *, work_dir: str | None = None,
        auto_optimize_pull: bool = False, apply_recommended_sliders: bool = False,
        include_mesh_scalars: bool = False, stop_on_error: bool = False,
        timeout_s: float = 300.0,
    ) -> EngineBatchDfmResult:
        norm_items: list[dict[str, Any]] = []
        for raw in items:
            it = dict(raw)
            tgt = str(it.get("target") or "")
            if work_dir and tgt:
                it.setdefault("work_dir", work_dir)
            if "include_mesh_scalars" not in it and "generate_heatmap_mesh" not in it:
                it["include_mesh_scalars"] = include_mesh_scalars
            norm_items.append(it)
        params: dict[str, Any] = {
            "items": norm_items,
            "auto_optimize_pull": auto_optimize_pull,
            "apply_recommended_sliders": apply_recommended_sliders,
            "include_mesh_scalars": include_mesh_scalars,
            "stop_on_error": stop_on_error,
            "min_wall_mm": MIN_WALL_MM, "max_wall_ratio": MAX_WALL_RATIO_HOTSPOT,
            "min_steel_mm": MIN_STEEL_GAP_MM, "max_slot_aspect_ratio": MAX_SLOT_ASPECT_RATIO,
            "shutoff_min_deg": SHUTOFF_MIN_DRAFT_DEG, "max_defects": 32,
        }
        if work_dir:
            params["work_dir"] = work_dir
        data = self._call_v2("v2_batch_dfm", params, timeout_s=timeout_s)
        rows: list[BatchDfmItemResult] = []
        for idx, row in enumerate(data.get("results", []) if isinstance(data.get("results"), list) else []):
            if not isinstance(row, dict):
                continue
            r_tgt = str(row.get("target") or (items[idx].get("target") if idx < len(items) else f"item_{idx}"))
            ok = bool(row.get("ok", False))
            parsed_res = (
                self._parse_dfm_data(ModelRef.parse(r_tgt), row["data"])
                if ok and isinstance(row.get("data"), dict)
                else None
            )
            pull_opt = _as_dict(row.get("pull_opt")) or None
            rows.append(BatchDfmItemResult(
                index=_safe_int(row.get("index"), idx),
                target=r_tgt,
                ok=ok,
                elapsed_ms=_safe_int(row.get("elapsed_ms"), 0),
                pull_opt=pull_opt,
                result=parsed_res,
                error=_as_dict(row.get("error")) or None,
            ))
        return EngineBatchDfmResult(
            total=_safe_int(data.get("total"), len(rows)),
            succeeded=_safe_int(data.get("succeeded"), sum(1 for r in rows if r.ok)),
            failed=_safe_int(data.get("failed"), sum(1 for r in rows if not r.ok)),
            stopped_early=bool(data.get("stopped_early", False)),
            pass_count=_safe_int(data.get("pass_count"), sum(1 for r in rows if r.result and r.result.verdict == "PASS")),
            warn_count=_safe_int(data.get("warn_count"), sum(1 for r in rows if r.result and r.result.verdict == "WARN")),
            fail_count=_safe_int(data.get("fail_count"), sum(1 for r in rows if r.result and r.result.verdict == "FAIL")),
            elapsed_ms=_safe_int(data.get("elapsed_ms"), 0),
            results=rows,
        )

    def restore_from_checkpoint(self, target: ModelRef, checkpoint_file: str) -> EngineInspectResult:
        try:
            self._call_v2("v2_session", {"action": "erase", "target": target.ref, "force_erase": True}, timeout_s=10.0)
        except CreoV2Error:
            pass
        self._call_v2("v2_session", {"action": "open", "target": checkpoint_file}, timeout_s=15.0)
        return self.inspect(target, level="summary")

    def export_model(
        self, target: ModelRef, *, fmt: str, output_path: str,
        roundtrip_verify: bool = True, sla_preset: dict[str, Any] | None = None,
        work_dir: str | None = None,
    ) -> EngineExportResult:
        params: dict[str, Any] = {"target": target.ref, "format": fmt.lower(), "output_path": output_path, "roundtrip_verify": roundtrip_verify}
        if work_dir:
            params["work_dir"] = work_dir
        if sla_preset:
            for key in ("chord_height", "angle_control"):
                if key in sla_preset:
                    params[key] = sla_preset[key]
        data = self._call_v2("v2_export", params, timeout_s=30.0)
        files = _str_list(data.get("exported_files")) or [str(data.get("output_path") or output_path)]
        rt = _as_dict(data.get("roundtrip"))
        return EngineExportResult(
            exported_files=files, roundtrip_verified=data.get("roundtrip_verified", rt.get("verified")),
            closed_solid=data.get("closed_solid", rt.get("closed_solid")),
            open_quilts=data.get("open_quilts", rt.get("open_quilts")),
            volume_error_pct=data.get("volume_error_pct", rt.get("volume_error_pct")),
            warnings=_str_list(data.get("warnings")), elapsed_ms=int(data.get("elapsed_ms", 0)),
        )

    def factory_archive(
        self, target: ModelRef, *, output_dir: str, bom_source_assembly: ModelRef | None = None,
        export_parts_universal: bool = True, export_parts_stl: bool = True, roundtrip_verify: bool = True,
        enforce_accuracy_mm: float = 0.001, auto_fix_accuracy: bool = False,
        chord_height: float = 0.015, angle_control: float = 0.5, work_dir: str | None = None, timeout_s: float = 120.0,
    ) -> FactoryArchiveResult:
        params: dict[str, Any] = {
            "target": target.ref, "output_dir": output_dir, "archive_native": True, "export_universal_cad": True,
            "export_parts_universal": export_parts_universal, "export_sla_stl": True, "export_parts_stl": export_parts_stl,
            "roundtrip_verify": roundtrip_verify, "enforce_accuracy_mm": enforce_accuracy_mm,
            "auto_fix_accuracy": auto_fix_accuracy, "chord_height": chord_height, "angle_control": angle_control,
        }
        if bom_source_assembly is not None:
            params["bom_source_assembly"] = bom_source_assembly.ref
        if work_dir:
            params["work_dir"] = work_dir
        data = self._call_v2("v2_factory_archive", params, timeout_s=timeout_s)
        nat, univ, sla, bom = _as_dict(data.get("native_archive")), _as_dict(data.get("universal_cad")), _as_dict(data.get("sla_stl")), _as_dict(data.get("bom"))
        rt_records = [RoundtripRecord.model_validate(x) for x in (univ.get("roundtrip_results") or []) if isinstance(x, dict)]
        bom_items: list[BomPartInfo] = []
        for row in bom.get("items") or []:
            if not isinstance(row, dict):
                continue
            pid = str(row.get("part_id") or row.get("model_name") or "").strip()
            if not pid:
                continue
            mtype = str(row.get("model_type") or "part")
            qty_raw = row.get("qty_per_set") if row.get("qty_per_set") is not None else row.get("qty", 1)
            bom_items.append(BomPartInfo(
                part_id=pid, model_name=str(row.get("model_name") or pid.upper()),
                ref=str(row.get("ref") or f"{pid}.{'asm' if mtype == 'assembly' else 'prt'}"),
                model_type=mtype, qty_per_set=int(qty_raw or 1), volume_mm3=float(row.get("volume_mm3", 0.0)),
                area_mm2=float(row.get("area_mm2", 0.0)), bbox_mm=_to_float3(row.get("bbox_mm")),
                accuracy_type=str(row.get("accuracy_type") or "absolute"),
                accuracy_mm=float(row.get("accuracy_mm", enforce_accuracy_mm)),
                accuracy_ok=bool(row.get("accuracy_ok", True)), external_refs_count=int(row.get("external_refs_count", 0)),
                naming_ok=bool(row.get("naming_ok", True)),
                is_skeleton=bool(row.get("is_skeleton", False)),
                disk_file=str(row["disk_file"]) if isinstance(row.get("disk_file"), str) else None,
            ))
        src_ref = bom_source_assembly or target
        return FactoryArchiveResult(
            target=str(data.get("target") or target.ref),
            target_model_name=str(data.get("target_model_name") or target.model_name.upper()),
            target_model_type=str(data.get("target_model_type") or target.model_type),
            output_dir=str(data.get("output_dir") or output_dir),
            native_dir=str(nat.get("dir") or ""), native_files=_str_list(nat.get("files")),
            purged_versions_removed=int(nat.get("purged_versions_removed", 0)),
            unique_models_count=int(nat.get("unique_models_count", len(bom_items))),
            missing_components=_str_list(nat.get("missing_components")),
            accuracy_target_mm=float(nat.get("accuracy_target_mm", enforce_accuracy_mm)),
            accuracy_auto_fixed=_str_list(nat.get("accuracy_auto_fixed")),
            accuracy_ok=bool(nat.get("accuracy_ok", True)),
            accuracy_issues=[dict(x) for x in (nat.get("accuracy_issues") or []) if isinstance(x, dict)],
            naming_ok=bool(nat.get("naming_ok", True)),
            naming_issues=[dict(x) for x in (nat.get("naming_issues") or []) if isinstance(x, dict)],
            skeleton_models=_str_list(nat.get("skeleton_models") or data.get("skeleton_models")),
            native_passed=bool(nat.get("passed", True)),
            universal_dir=str(univ.get("dir") or ""), step_files=_str_list(univ.get("step_files")),
            parasolid_files=_str_list(univ.get("parasolid_files")),
            parasolid_available=bool(univ.get("parasolid_available", True)),
            roundtrip_results=rt_records,
            all_roundtrip_verified=bool(univ.get("all_roundtrip_verified", data.get("roundtrip_verified", True))),
            sla_dir=str(sla.get("dir") or ""), sla_files=_str_list(sla.get("files")),
            chord_height_mm=float(sla.get("chord_height_mm", chord_height)),
            angle_control_deg=float(sla.get("angle_control_deg", angle_control)),
            bom_source_assembly=str(bom.get("source_assembly") or src_ref.model_name.upper()),
            bom_source_ref=str(bom.get("source_ref") or src_ref.ref),
            total_unique_parts=int(bom.get("total_unique_parts", len(bom_items))),
            total_instances=int(bom.get("total_instances", sum(p.qty_per_set for p in bom_items))),
            total_volume_mm3=float(bom.get("total_volume_mm3", sum(p.volume_mm3 * p.qty_per_set for p in bom_items))),
            bom_items=bom_items, exported_files=_str_list(data.get("exported_files")),
            roundtrip_verified=bool(data.get("roundtrip_verified", univ.get("all_roundtrip_verified", True))),
            warnings=_str_list(data.get("warnings")), elapsed_ms=int(data.get("elapsed_ms", 0)),
        )

    def dfm_optimize_pull(
        self, target: ModelRef, *, candidate_dirs: list[tuple[float, float, float]] | None = None,
        allow_sliders: bool = True, material: str = "ABS", surface_finish: str = "spark_erode",
        work_dir: str | None = None, timeout_s: float = 60.0,
    ) -> PullDirOptimizeResult:
        params: dict[str, Any] = {
            "target": target.ref,
            "evaluate_sliders": allow_sliders,
            "max_sliders": 2 if allow_sliders else 0,
            "material": material,
            "surface_finish": surface_finish,
        }
        if candidate_dirs:
            params["candidate_dirs"] = [list(d) for d in candidate_dirs]
        if work_dir:
            params["work_dir"] = work_dir
        data = self._call_v2("v2_dfm_optimize_pull", params, timeout_s=timeout_s)
        cands: list[PullDirCandidate] = []
        raw_cands = (
            data.get("candidates")
            or data.get("rankings")
            or data.get("ranking")
            or data.get("evaluations")
            or []
        )
        if isinstance(raw_cands, list):
            for item in raw_cands:
                if not isinstance(item, dict):
                    continue
                d_vec = _to_float3(item.get("pull_dir") or item.get("direction") or item.get("dir"))
                uf = item.get("undercut_faces")
                if uf is None:
                    uf = item.get("undercut_face_count")
                es = item.get("estimated_sliders")
                if es is None:
                    es = item.get("sliders")
                el = item.get("estimated_lifters")
                if el is None:
                    el = item.get("lifters")
                sc = item.get("score")
                if sc is None:
                    sc = item.get("moldability_score")
                cands.append(PullDirCandidate(
                    direction=d_vec,
                    label=str(item.get("axis_label") or item.get("name") or item.get("label") or ""),
                    undercut_area_mm2=_safe_float(item.get("undercut_area_mm2"), 0.0),
                    undercut_faces=_safe_int(uf, 0),
                    estimated_sliders=_safe_int(es, 0),
                    estimated_lifters=_safe_int(el, 0),
                    score=_safe_float(sc, 0.0),
                ))
        rec_dir = _to_float3(
            data.get("recommended_pull_dir")
            or data.get("best_pull_dir")
            or (cands[0].direction if cands else (0.0, 0.0, 1.0))
        )
        rec_sliders = _parse_dir_list(
            data.get("recommended_slider_dirs") or data.get("best_slider_dirs")
        )
        return PullDirOptimizeResult(
            target=str(data.get("target") or target.ref),
            recommended_pull_dir=rec_dir,
            recommended_slider_dirs=rec_sliders,
            candidates=cands,
            elapsed_ms=_safe_int(data.get("elapsed_ms"), 0),
            raw=data,
        )

    def skeleton_create(
        self, target: ModelRef, *, skeleton_name: str | None = None,
        datums: list[dict[str, Any]] | None = None, parameters: dict[str, Any] | None = None,
        template_path: str | None = None, overwrite: bool = False, save: bool = True,
        work_dir: str | None = None, timeout_s: float = 120.0,
    ) -> SkeletonActionResult:
        params: dict[str, Any] = {"assembly": target.ref, "target": target.ref, "overwrite": overwrite, "save": save}
        if skeleton_name:
            params["skeleton_name"] = skeleton_name
        if datums:
            params["datums"] = datums
        if parameters:
            params["parameters"] = parameters
        if template_path:
            params["template_path"] = template_path
        if work_dir:
            params["work_dir"] = work_dir
        data = self._call_v2("v2_skeleton_create", params, timeout_s=timeout_s, kill_on_timeout=True)
        return SkeletonActionResult(
            ok=True, action="skeleton_create", target=target.ref,
            assembly=str(data.get("assembly") or target.ref),
            skeleton_model=str(data.get("skeleton_model") or skeleton_name or ""),
            skeleton_path=str(data.get("skeleton_path") or ""),
            track=str(data.get("track") or ""),
            is_creo_skeleton=bool(data.get("is_creo_skeleton", False)),
            datums_created=_str_list(data.get("datums_created")),
            parameters_set=_str_list(data.get("parameters_set")),
            state_hash=str(data.get("state_hash") or ""),
            assembly_state_hash=str(data.get("assembly_state_hash") or ""),
            elapsed_ms=_safe_int(data.get("elapsed_ms"), 0), raw=data,
        )

    def publish_geom(
        self, target: ModelRef, *, name: str = "PUB_GEOM_1",
        refs: list[dict[str, Any] | str] | None = None, save: bool = True,
        work_dir: str | None = None, timeout_s: float = 120.0,
    ) -> SkeletonActionResult:
        params: dict[str, Any] = {"target": target.ref, "name": name, "refs": refs or [], "save": save}
        if work_dir:
            params["work_dir"] = work_dir
        data = self._call_v2("v2_publish_geom", params, timeout_s=timeout_s, kill_on_timeout=True)
        fid = data.get("feature_id")
        raw_refs_pub = data.get("refs_published")
        refs_cnt = (
            _safe_int(data.get("refs_count"), len(refs or []))
            if data.get("refs_count") is not None
            else _safe_int(raw_refs_pub, len(refs or []))
        )
        return SkeletonActionResult(
            ok=True, action="publish_geom", target=str(data.get("target") or target.ref),
            feature_id=_safe_int(fid) if isinstance(fid, (int, float)) and not isinstance(fid, bool) else None,
            feature_name=str(data.get("feature_name") or name),
            refs_published=refs_cnt,
            state_hash=str(data.get("state_hash") or ""),
            elapsed_ms=_safe_int(data.get("elapsed_ms"), 0), raw=data,
        )

    def copy_geom(
        self, target: ModelRef, *, source: str, assembly: str | None = None,
        publish_geom: str | None = None, refs: list[dict[str, Any] | str] | None = None,
        name: str = "COPY_GEOM_1", dependency: str = "automatic",
        enforce_skeleton_dag: bool = True, save: bool = True,
        work_dir: str | None = None, timeout_s: float = 120.0,
    ) -> SkeletonActionResult:
        params: dict[str, Any] = {
            "target": target.ref, "source": source, "name": name,
            "dependency": dependency, "enforce_skeleton_dag": enforce_skeleton_dag, "save": save,
        }
        if assembly:
            params["assembly"] = assembly
        if publish_geom:
            params["publish_geom"] = publish_geom
        if refs:
            params["refs"] = refs
        if work_dir:
            params["work_dir"] = work_dir
        data = self._call_v2("v2_copy_geom", params, timeout_s=timeout_s, kill_on_timeout=True)
        fid = data.get("feature_id")
        return SkeletonActionResult(
            ok=True, action="copy_geom", target=str(data.get("target") or target.ref),
            assembly=assembly or "", skeleton_model=str(data.get("source") or source),
            mode=str(data.get("mode") or ""), refs_mode=str(data.get("refs_mode") or ""),
            feature_id=_safe_int(fid) if isinstance(fid, (int, float)) and not isinstance(fid, bool) else None,
            feature_name=str(data.get("feature_name") or name),
            dag_audit=_as_dict(data.get("dag_audit")),
            state_hash=str(data.get("state_hash") or ""),
            elapsed_ms=_safe_int(data.get("elapsed_ms"), 0), raw=data,
        )

    def transform_sequence(
        self, target: ModelRef, *, stages: list[dict[str, Any]],
        interference_allowlist: list[dict[str, Any]] | None = None,
        compute_clearance: bool = True, stop_on_first_collision: bool = False,
        restore_initial: bool = True,
        swept_envelope_stl: dict[str, Any] | str | None = None,
        work_dir: str | None = None, timeout_s: float = DEFAULT_LONG_OP_TIMEOUT_SECONDS,
    ) -> TransformSequenceResult:
        params: dict[str, Any] = {
            "target": target.ref, "stages": stages,
            "compute_clearance": compute_clearance,
            "stop_on_first_collision": stop_on_first_collision,
            "restore_initial": restore_initial,
        }
        if interference_allowlist:
            params["interference_allowlist"] = interference_allowlist
        if isinstance(swept_envelope_stl, str) and swept_envelope_stl.strip():
            params["swept_envelope_stl"] = {"output_path": swept_envelope_stl.strip()}
        elif isinstance(swept_envelope_stl, dict):
            params["swept_envelope_stl"] = swept_envelope_stl
        if work_dir:
            params["work_dir"] = work_dir
        data = self._call_v2("v2_transform_sequence", params, timeout_s=timeout_s, kill_on_timeout=True)
        v_raw = str(data.get("verdict", "PASS")).upper()
        verdict_v: Literal["PASS", "PASS_WITH_INTENT", "FAIL"] = (
            "FAIL" if v_raw == "FAIL" else ("PASS_WITH_INTENT" if v_raw == "PASS_WITH_INTENT" else "PASS")
        )
        stl_raw = data.get("swept_envelope_stl")
        stl_dict = stl_raw if isinstance(stl_raw, dict) else ({"path": stl_raw} if isinstance(stl_raw, str) else None)
        collisions = [c for c in (data.get("collisions") or []) if isinstance(c, dict)]
        stage_list = [s for s in (data.get("stages") or []) if isinstance(s, dict)]
        mcf = data.get("min_clearance_frame")
        return TransformSequenceResult(
            ok=True, target=str(data.get("target") or target.ref), verdict=verdict_v,
            total_stages=_safe_int(data.get("total_stages"), len(stage_list) or len(stages)),
            total_frames=_safe_int(data.get("total_frames"), 0),
            min_clearance_mm=_safe_float(data["min_clearance_mm"]) if isinstance(data.get("min_clearance_mm"), (int, float)) else None,
            min_clearance_stage=str(data["min_clearance_stage"]) if data.get("min_clearance_stage") else None,
            min_clearance_frame=_safe_int(mcf) if isinstance(mcf, (int, float)) and not isinstance(mcf, bool) else None,
            collisions_count=_safe_int(data.get("collisions_count"), len(collisions)),
            collisions=collisions, stages=stage_list, swept_envelope_stl=stl_dict,
            restored=bool(data.get("restored", True)),
            state_hash_before=str(data.get("state_hash_before") or ""),
            state_hash_after=str(data.get("state_hash_after") or ""),
            elapsed_ms=_safe_int(data.get("elapsed_ms"), 0), raw=data,
        )

    def simprep(
        self, target: ModelRef, *, action: str = "list", name: str | None = None,
        default_rule: str = "include", rules: list[dict[str, Any]] | None = None,
        exclude_parts: list[str] | None = None, graphics_parts: list[str] | None = None,
        geometry_parts: list[str] | None = None, master_parts: list[str] | None = None,
        activate: bool = False, save: bool = True,
        work_dir: str | None = None, timeout_s: float = 120.0,
    ) -> SimprepResult:
        params: dict[str, Any] = {
            "target": target.ref, "action": action, "default_rule": default_rule,
            "activate": activate, "save": save,
        }
        if name:
            params["name"] = name
        if rules:
            params["rules"] = rules
        if exclude_parts:
            params["exclude_parts"] = exclude_parts
        if graphics_parts:
            params["graphics_parts"] = graphics_parts
        if geometry_parts:
            params["geometry_parts"] = geometry_parts
        if master_parts:
            params["master_parts"] = master_parts
        if work_dir:
            params["work_dir"] = work_dir
        data = self._call_v2("v2_simprep", params, timeout_s=timeout_s, kill_on_timeout=True)
        reps = [r for r in (data.get("representations") or []) if isinstance(r, dict)]
        return SimprepResult(
            ok=True, target=str(data.get("target") or target.ref),
            action=str(data.get("action") or action),
            active_rep=str(data["active_rep"]) if data.get("active_rep") else None,
            created_name=str(data["created_name"]) if data.get("created_name") else None,
            items_configured=_safe_int(data.get("items_configured"), 0),
            representations=reps, state_hash=str(data.get("state_hash") or ""),
            elapsed_ms=_safe_int(data.get("elapsed_ms"), 0), raw=data,
        )

    def famtable(
        self, target: ModelRef, *, action: str = "list", instance_name: str | None = None,
        values: dict[str, Any] | None = None, output_dir: str | None = None,
        save_instance: bool = False, save: bool = True,
        work_dir: str | None = None, timeout_s: float = 120.0,
    ) -> FamtableResult:
        params: dict[str, Any] = {
            "target": target.ref, "action": action, "save_instance": save_instance, "save": save,
        }
        if instance_name:
            params["instance_name"] = instance_name
        if values:
            params["values"] = values
        if output_dir:
            params["output_dir"] = output_dir
        if work_dir:
            params["work_dir"] = work_dir
        data = self._call_v2("v2_famtable", params, timeout_s=timeout_s, kill_on_timeout=True)
        cols = [c for c in (data.get("columns") or []) if isinstance(c, dict)]
        insts = [i for i in (data.get("instances") or []) if isinstance(i, dict)]
        raw_ret = data.get("retrieved_model")
        if isinstance(raw_ret, dict):
            ret_name = str(raw_ret.get("name") or raw_ret.get("model_name") or raw_ret)
        elif raw_ret:
            ret_name = str(raw_ret)
        else:
            ret_name = None
        return FamtableResult(
            ok=True, target=str(data.get("target") or target.ref),
            action=str(data.get("action") or action), columns=cols, instances=insts,
            retrieved_model=ret_name,
            saved_path=str(data["saved_path"]) if data.get("saved_path") else None,
            state_hash=str(data.get("state_hash") or ""),
            elapsed_ms=_safe_int(data.get("elapsed_ms"), 0), raw=data,
        )

    def exploded_view(
        self, target: ModelRef, *, action: str = "render", state_name: str = "EXPLODED_V2",
        explode_factor: float = 1.5, axis_bias: list[float] | None = None,
        custom_offsets: list[dict[str, Any]] | None = None, output_dir: str | None = None,
        view: str = "iso", views: list[str] | None = None,
        width: int = 800, height: int = 600, max_kb: int = 150, save: bool = True,
        work_dir: str | None = None, timeout_s: float = 120.0,
    ) -> ExplodedViewResult:
        params: dict[str, Any] = {
            "target": target.ref, "action": action, "state_name": state_name,
            "explode_factor": explode_factor, "view": view,
            "width": width, "height": height, "max_kb": max_kb, "save": save,
        }
        if axis_bias:
            params["axis_bias"] = axis_bias
        if custom_offsets:
            params["custom_offsets"] = custom_offsets
        if output_dir:
            params["output_dir"] = output_dir
        if views:
            params["views"] = views
        if work_dir:
            params["work_dir"] = work_dir
        data = self._call_v2("v2_exploded_view", params, timeout_s=timeout_s)
        imgs = [i for i in (data.get("images") or []) if isinstance(i, dict)]
        first_img = str(imgs[0]["path"]) if imgs and isinstance(imgs[0].get("path"), str) else None
        offs = [o for o in (data.get("offsets_mm") or []) if isinstance(o, dict)]
        return ExplodedViewResult(
            ok=True, target=str(data.get("target") or target.ref),
            action=str(data.get("action") or action),
            state_name=str(data.get("state_name") or state_name),
            explode_states=_str_list(data.get("explode_states")),
            offsets_mm=offs, images=imgs, image_path=first_img,
            model_contaminated=bool(data.get("model_contaminated", False)),
            state_hash_before=str(data.get("state_hash_before") or ""),
            state_hash_after=str(data.get("state_hash_after") or ""),
            elapsed_ms=_safe_int(data.get("elapsed_ms"), 0), raw=data,
        )

    def create_drawing(
        self, target: ModelRef, *, output_dir: str, drawing_name: str | None = None,
        sheet_size: str = "A3", scale: float | None = None, views: list[str] | None = None,
        exploded_view: bool = False, display_style: str = "hidden",
        show_dimensions: bool = True, max_dimensions: int = 24,
        include_title_block: bool = True, include_bom_table: bool | None = None,
        title: str | None = None, material: str | None = None, drawn_by: str | None = None,
        export_formats: list[str] | None = None, keep_in_session: bool = False,
        work_dir: str | None = None, timeout_s: float = 180.0,
    ) -> DrawingResult:
        params: dict[str, Any] = {
            "target": target.ref, "output_dir": output_dir, "sheet_size": sheet_size,
            "exploded_view": exploded_view, "display_style": display_style,
            "show_dimensions": show_dimensions, "max_dimensions": max_dimensions,
            "include_title_block": include_title_block, "keep_in_session": keep_in_session,
            "export_formats": export_formats or ["drw", "pdf", "dxf"],
        }
        if drawing_name:
            params["drawing_name"] = drawing_name
        if scale is not None:
            params["scale"] = scale
        if views:
            params["views"] = views
        if include_bom_table is not None:
            params["include_bom_table"] = include_bom_table
        if title:
            params["title"] = title
        if material:
            params["material"] = material
        if drawn_by:
            params["drawn_by"] = drawn_by
        if work_dir:
            params["work_dir"] = work_dir
        data = self._call_v2("v2_drawing", params, timeout_s=timeout_s, kill_on_timeout=True)
        files_raw = _as_dict(data.get("files"))
        files = {str(k): str(v) for k, v in files_raw.items() if isinstance(v, str) and v}
        fbytes_raw = _as_dict(data.get("file_bytes"))
        fbytes = {str(k): _safe_int(v) for k, v in fbytes_raw.items() if isinstance(v, (int, float))}
        sh_mm = data.get("sheet_mm")
        sheet_tuple = (
            (_safe_float(sh_mm[0], 420.0), _safe_float(sh_mm[1], 297.0))
            if isinstance(sh_mm, (list, tuple)) and len(sh_mm) == 2
            else (420.0, 297.0)
        )
        return DrawingResult(
            ok=True, target=str(data.get("target") or target.ref),
            target_type=str(data.get("target_type") or target.model_type),
            drawing_name=str(data.get("drawing_name") or drawing_name or f"{target.model_name}_drw"),
            sheet_size=str(data.get("sheet_size") or sheet_size),
            sheet_mm=sheet_tuple, scale=_safe_float(data.get("scale"), scale or 1.0),
            views_created=_str_list(data.get("views_created")),
            dimensions_shown=_safe_int(data.get("dimensions_shown"), 0),
            bom_rows=_safe_int(data.get("bom_rows"), 0),
            files=files, file_bytes=fbytes,
            drw_path=files.get("drw"), pdf_path=files.get("pdf"), dxf_path=files.get("dxf"),
            exported_files=list(files.values()),
            warnings=_str_list(data.get("warnings")),
            elapsed_ms=_safe_int(data.get("elapsed_ms"), 0), raw=data,
        )

    def probe_licenses(self) -> dict[str, Any]:
        return self._call_v2("v2_probe_licenses", {}, timeout_s=20.0)

    def setup_callback(self, *, apply: bool = False) -> dict[str, Any]:
        return self._call_v2("v2_setup_callback", {"action": "write_config" if apply else "status"}, timeout_s=10.0)

    def restart_daemon(self) -> dict[str, Any]:
        try:
            self._call_v2("v2_session", {"action": "shutdown"}, timeout_s=3.0, allow_spawn=False)
            time.sleep(0.25)
        except CreoV2Error:
            self._kill_daemon_process()
            time.sleep(0.25)
        return self.ping() if self._auto_spawn else {"ok": True, "restarted": False}

    def model_exists_in_session(self, target: ModelRef) -> bool:
        try:
            resp = self._call_v2("v2_session", {"action": "list"}, timeout_s=5.0, allow_spawn=False)
        except CreoV2Error:
            return False
        models = resp.get("models") or resp.get("open_models") or []
        if not isinstance(models, list):
            return False
        w_name, w_file = target.model_name.lower(), target.filename.lower()
        for item in models:
            low = (item.get("name", "") if isinstance(item, dict) else str(item)).lower()
            if low in (w_name, w_file) or low.startswith(f"{w_file}."):
                return True
        return False

    def raw_command(
        self, cmd: str, params: dict[str, Any] | None = None, *, timeout_s: float = 30.0
    ) -> dict[str, Any]:
        """Developer-mode passthrough (only exposed when CREO_MCP_DEV=1)."""
        return self._call_v2(cmd, params or {}, timeout_s=timeout_s)
