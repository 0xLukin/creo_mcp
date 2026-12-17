"""Zero-extra-fee audio/video reverse-engineering front-end implementing MediaAnalysisPort.

Three decoupled backends:
- codex_cli: two-stage probe + zero-shell-injection Node launch + read-only staging (hardlink / cross-volume copy)
  + Win32 Job Object kernel-level process-tree kill + strict Pydantic validation.
- paste: zero-fee universal fallback parsing pasted JSON/YAML (strips Markdown fences & chatter) + ortho frame extraction.
- api: explicit opt-in only (NEVER triggered by backend="auto"), honestly marks audio_track_analyzed=False.
"""

from __future__ import annotations

import ctypes
import importlib
import json
import os
import re
import shutil
import stat
import subprocess
import sys
import time
import uuid
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import yaml
from pydantic import ValidationError

from creo_v2.adapters.reverse_ext.image_trace import (
    MAX_MEDIA_BYTES,
    ensure_media_within_size_limit,
    extract_ortho_keyframes,
)
from creo_v2.domain.errors import CreoV2Error, ErrorCode
from creo_v2.domain.reverse import VideoIngestDraft
from creo_v2.ports.media import (
    FallbackReason,
    MediaAnalysisPort,
    MediaAnalysisRequest,
    MediaBackendName,
    MediaBackendStatus,
    ProgressCallback,
    RawMediaOutput,
)

VIDEO_EXTS: frozenset[str] = frozenset({".mp4", ".webm", ".mov", ".mkv"})
IMAGE_EXTS: frozenset[str] = frozenset({".jpg", ".jpeg", ".png"})
ALLOWED_MEDIA_EXTS: frozenset[str] = VIDEO_EXTS | IMAGE_EXTS
MAX_PAYLOAD_BYTES = 2 * 1024 * 1024

_UPGRADE_CMD = "npm i -g @openai/codex@latest"
_PROMPT_RESOURCE = "creo://guide/astra_prompt"
_MEDIA_API_INSTALL_HINT = 'pip install openai httpx  # 或 pip install -e ".[media-api]"'
_WIN_RESERVED = frozenset({"CON", "PRN", "AUX", "NUL", *(f"COM{i}" for i in range(1, 10)), *(f"LPT{i}" for i in range(1, 10))})
_SEMVER_RE = re.compile(r"(\d+)\.(\d+)\.(\d+)")
_FENCED_RE = re.compile(r"```(?:json|yaml|yml)?\s*\n(.*?)```", re.IGNORECASE | re.DOTALL)
_ENV_ALLOW = frozenset({"PATH", "SYSTEMROOT", "WINDIR", "USERPROFILE", "HOME", "TEMP", "TMP", "APPDATA", "LOCALAPPDATA", "PATHEXT"})

DEFAULT_ASTRA_PROMPT = (
    "你是塑料玩具逆向工程分析师。仅分析附带媒体与口述音频，严格按 JSON Schema 返回结构化结果（禁止多余字段）。"
    "全部尺寸按 1:1 成品名义毫米录入；视觉估算标 source='astra_vision' 且 verified=false；"
    "口述标 source='audio_spoken'（同步记录 screen_value_mm 与 audio_value_mm）；圆孔/插销统一以直径 Ø 录入；"
    "在 keyframe_hints 标出零件正交静止于方格垫板的秒级时间戳。"
)


@dataclass(frozen=True)
class CodexCliConfig:
    """Runtime-injected configuration for local CLI backend (strictly outside domain/)."""

    default_model: str = os.environ.get("CREO_V2_CODEX_MODEL", "gpt-5.4")
    min_video_version: tuple[int, int, int] = (0, 177, 0)
    codex_bin: str | None = None
    probe_ttl_seconds: float = 60.0
    upgrade_cmd: str = _UPGRADE_CMD


@dataclass(frozen=True)
class _CachedProbe:
    expires_at: float
    status: MediaBackendStatus
    base_cmd: list[str] | None
    video_flag: str | None
    image_flag: str | None


def _parse_semver(text: str) -> tuple[int, int, int] | None:
    m = _SEMVER_RE.search(text)
    return (int(m.group(1)), int(m.group(2)), int(m.group(3))) if m else None


def build_minimal_env(source_env: dict[str, str] | None = None) -> dict[str, str]:
    """Allowlisted environment dictionary preventing leakage of unrelated API keys/tokens."""
    env_in = os.environ if source_env is None else source_env
    return {k: v for k, v in env_in.items() if k.upper() in _ENV_ALLOW or k.upper().startswith("CODEX_")}


def validate_media_path(raw_path: str) -> Path:
    """Validate media path against UNC, device paths, traversal, extension allowlist, and existence."""
    cleaned = raw_path.strip()
    if not cleaned:
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "媒体路径不能为空。", stage="reverse")
    if cleaned.startswith("\\\\") or cleaned.startswith("//"):
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"禁止使用 UNC/设备路径: {raw_path!r}", stage="reverse")
    if ".." in [p for p in cleaned.replace("\\", "/").split("/") if p]:
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"禁止路径穿越 ('..'): {raw_path!r}", stage="reverse")
    path = Path(cleaned)
    if path.stem.upper() in _WIN_RESERVED:
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"禁止保留设备名: {raw_path!r}", stage="reverse")
    if path.suffix.lower() not in ALLOWED_MEDIA_EXTS:
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"不支持的媒体后缀 {path.suffix!r}。", stage="reverse")
    if not path.is_file():
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"媒体文件不存在: {path}", stage="reverse")
    return path.resolve()


class ReadOnlyStagingArea:
    """Isolated staging directory: same-volume hardlink, cross-volume read-only copy (no WinError 17), deterministic cleanup."""

    def __init__(
        self, workspace_root: Path, *, link_fn: Callable[[Path, Path], None] | None = None,
        copy_fn: Callable[[Path, Path], Any] | None = None,
    ) -> None:
        self._link_fn: Callable[[Path, Path], None] = (lambda s, d: os.link(s, d)) if link_fn is None else link_fn
        self._copy_fn: Callable[[Path, Path], Any] = shutil.copy2 if copy_fn is None else copy_fn
        self.staging_dir = workspace_root / ".creo_v2" / "tmp" / f"ingest_{uuid.uuid4().hex[:12]}"
        self._cleaned = False

    def __enter__(self) -> ReadOnlyStagingArea:
        self.staging_dir.mkdir(parents=True, exist_ok=True)
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        self.cleanup()

    def stage_media(self, src: Path, index: int) -> tuple[Path, str]:
        checked = ensure_media_within_size_limit(src, max_bytes=MAX_MEDIA_BYTES, temp_dir=self.staging_dir / "_transcode")
        dst = self.staging_dir / f"media_{index:02d}{checked.suffix.lower()}"
        try:
            self._link_fn(checked, dst)
            return dst, "hardlink"
        except OSError:
            self._copy_fn(checked, dst)
            try:
                os.chmod(dst, stat.S_IREAD)
            except OSError:
                pass
            return dst, "copy"

    def cleanup(self) -> None:
        if self._cleaned or not self.staging_dir.exists():
            self._cleaned = True
            return
        self._cleaned = True
        for root, dirs, files in os.walk(self.staging_dir):
            rpath = Path(root)
            for name in (*files, *dirs):
                try:
                    os.chmod(rpath / name, stat.S_IWRITE | stat.S_IREAD)
                except OSError:
                    pass
        shutil.rmtree(self.staging_dir, ignore_errors=True)


def resolve_codex_invocation(
    codex_bin: str | None = None,
    *,
    which_fn: Callable[[str], str | None] = shutil.which,
) -> list[str] | None:
    """Resolve codex to [node_exe, codex.js] or [codex.exe] without invoking cmd.exe or PowerShell."""
    candidate: Path | None = None
    if codex_bin:
        cpath = Path(codex_bin)
        candidate = cpath if cpath.exists() else (Path(f) if (f := which_fn(codex_bin)) else None)
    else:
        for name in ("codex", "codex.cmd", "codex.exe", "codex.ps1"):
            if found := which_fn(name):
                candidate = Path(found)
                break
    if candidate is None:
        return None

    if candidate.suffix.lower() in (".cmd", ".bat", ".ps1"):
        dp0 = candidate.parent
        codex_js = dp0 / "node_modules" / "@openai" / "codex" / "bin" / "codex.js"
        if not codex_js.exists():
            text = candidate.read_text(encoding="utf-8", errors="ignore")
            m = re.search(r"([A-Za-z0-9_@./\\-]+codex\.js)", text, re.IGNORECASE)
            if m and (alt := dp0 / m.group(1).replace("\\", "/").lstrip("/")).exists():
                codex_js = alt
        if not codex_js.exists():
            return None
        local_node = dp0 / ("node.exe" if sys.platform == "win32" else "node")
        node_exe = str(local_node) if local_node.exists() else which_fn("node")
        return [str(Path(node_exe)), str(codex_js)] if node_exe else None
    return [str(candidate)]


class _ProcessTreeGuard:
    """Windows Job Object (JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE) kernel-level process tree killer."""

    def __init__(self) -> None:
        self._job: int | None = None
        self._k32: Any = None
        if sys.platform == "win32":
            self._init_win32_job()

    def _init_win32_job(self) -> None:
        from ctypes import wintypes

        class _IoCounters(ctypes.Structure):
            _fields_ = [(n, ctypes.c_uint64) for n in ("r_op", "w_op", "o_op", "r_tr", "w_tr", "o_tr")]

        class _BasicLimit(ctypes.Structure):
            _fields_ = [
                ("PerProcessUserTimeLimit", ctypes.c_int64), ("PerJobUserTimeLimit", ctypes.c_int64),
                ("LimitFlags", wintypes.DWORD), ("MinimumWorkingSetSize", ctypes.c_size_t),
                ("MaximumWorkingSetSize", ctypes.c_size_t), ("ActiveProcessLimit", wintypes.DWORD),
                ("Affinity", ctypes.c_size_t), ("PriorityClass", wintypes.DWORD), ("SchedulingClass", wintypes.DWORD),
            ]

        class _ExtLimit(ctypes.Structure):
            _fields_ = [
                ("BasicLimitInformation", _BasicLimit), ("IoInfo", _IoCounters),
                ("ProcessMemoryLimit", ctypes.c_size_t), ("JobMemoryLimit", ctypes.c_size_t),
                ("PeakProcessMemoryUsed", ctypes.c_size_t), ("PeakJobMemoryUsed", ctypes.c_size_t),
            ]

        k32 = ctypes.WinDLL("kernel32", use_last_error=True)
        k32.CreateJobObjectW.argtypes, k32.CreateJobObjectW.restype = [wintypes.LPVOID, wintypes.LPCWSTR], wintypes.HANDLE
        k32.SetInformationJobObject.argtypes = [wintypes.HANDLE, ctypes.c_int, wintypes.LPVOID, wintypes.DWORD]
        k32.SetInformationJobObject.restype = wintypes.BOOL
        k32.AssignProcessToJobObject.argtypes, k32.AssignProcessToJobObject.restype = [wintypes.HANDLE, wintypes.HANDLE], wintypes.BOOL
        k32.TerminateJobObject.argtypes, k32.TerminateJobObject.restype = [wintypes.HANDLE, wintypes.UINT], wintypes.BOOL
        k32.CloseHandle.argtypes, k32.CloseHandle.restype = [wintypes.HANDLE], wintypes.BOOL

        job = k32.CreateJobObjectW(None, None)
        if not job:
            return
        info = _ExtLimit()
        info.BasicLimitInformation.LimitFlags = 0x00002000  # JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE
        if k32.SetInformationJobObject(job, 9, ctypes.byref(info), ctypes.sizeof(info)):
            self._k32, self._job = k32, int(job)
        else:
            k32.CloseHandle(job)

    def assign(self, proc: subprocess.Popen[str]) -> bool:
        raw_h = getattr(proc, "_handle", None)
        if self._job is None or self._k32 is None or raw_h is None:
            return False
        return bool(self._k32.AssignProcessToJobObject(self._job, int(raw_h)))

    def terminate_and_close(self, proc: subprocess.Popen[str] | None = None) -> None:
        if self._job is not None and self._k32 is not None:
            self._k32.TerminateJobObject(self._job, 1)
            self._k32.CloseHandle(self._job)
            self._job = None
        if proc is not None and proc.poll() is None:
            try:
                proc.kill()
            except OSError:
                pass


def _extract_balanced_json(text: str) -> str | None:
    start = text.find("{")
    while start != -1:
        depth, in_str, esc = 0, False, False
        for idx in range(start, len(text)):
            ch = text[idx]
            if in_str:
                esc = (not esc) and (ch == "\\")
                if ch == '"' and not esc:
                    in_str = False
            elif ch == '"':
                in_str = True
            elif ch == "{":
                depth += 1
            elif ch == "}":
                depth -= 1
                if depth == 0:
                    return text[start : idx + 1]
        start = text.find("{", start + 1)
    return None


def parse_untrusted_payload(raw_text: str) -> tuple[VideoIngestDraft, dict[str, Any]]:
    """Strip Markdown fences/chatter and strictly validate JSON/YAML via VideoIngestDraft (extra='forbid')."""
    if len(raw_text.encode("utf-8", errors="ignore")) > MAX_PAYLOAD_BYTES:
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "外部载荷超过 2 MB 安全上限。", stage="reverse", guide_topic="astra_prompt")
    stripped = raw_text.strip()
    if not stripped:
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "粘贴载荷为空。", stage="reverse", guide_topic="astra_prompt")

    cands = [m.group(1).strip() for m in _FENCED_RE.finditer(stripped) if m.group(1).strip()]
    cands.append(stripped)
    if (bal := _extract_balanced_json(stripped)) and bal not in cands:
        cands.append(bal)

    parsed_obj: dict[str, Any] | None = None
    last_err = "格式无效"
    for cand in cands:
        try:
            obj = json.loads(cand)
            if isinstance(obj, dict):
                parsed_obj = obj
                break
        except json.JSONDecodeError as exc:
            last_err = str(exc)
        try:
            y_obj = yaml.safe_load(cand)
            if isinstance(y_obj, dict):
                parsed_obj = y_obj
                break
        except yaml.YAMLError as exc:
            last_err = str(exc)

    if parsed_obj is None:
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"无法解析 JSON/YAML 对象: {last_err}", stage="reverse", fix_hint="贴回 ChatGPT 修复：'请仅输出符合 schema 的纯 JSON 对象，去掉多余解释或尾逗号。'", guide_topic="astra_prompt")
    try:
        return VideoIngestDraft.model_validate(parsed_obj), parsed_obj
    except ValidationError as exc:
        summary = "; ".join(f"{'.'.join(str(p) for p in e['loc'])}: {e['msg']}" for e in exc.errors()[:4])
        raise CreoV2Error(ErrorCode.VALIDATION_ERROR, f"外部载荷未通过安全 Schema 校验 (extra='forbid'): {summary}", stage="reverse", fix_hint=f"请将以下错误贴回 ChatGPT 修正后重贴：{summary}", guide_topic="astra_prompt") from exc


class MultiBackendMediaAnalyzer(MediaAnalysisPort):
    """Decoupled 3-backend media analyzer enforcing auto zero-paid-API & Windows read-only sandbox."""

    def __init__(
        self, config: CodexCliConfig | None = None, *,
        run_cmd_fn: Callable[..., subprocess.CompletedProcess[str]] | None = None,
        popen_fn: Callable[..., subprocess.Popen[str]] | None = None,
        which_fn: Callable[[str], str | None] = shutil.which,
        api_caller: Callable[[MediaAnalysisRequest, list[str]], tuple[str, dict[str, Any]]] | None = None,
        clock_fn: Callable[[], float] = time.monotonic,
    ) -> None:
        self._config = config or CodexCliConfig()
        self._run_cmd_fn = subprocess.run if run_cmd_fn is None else run_cmd_fn
        self._popen_fn = subprocess.Popen if popen_fn is None else popen_fn
        self._which_fn = which_fn
        self._api_caller = api_caller
        self._clock_fn = clock_fn
        self._cache: _CachedProbe | None = None

    def probe(self, backend: MediaBackendName = "auto") -> MediaBackendStatus:
        """Two-stage probe (60s cache for codex_cli) with zero paid calls."""
        if backend == "paste":
            return MediaBackendStatus(backend="paste", available=True, supports_video=True, supports_images=True, detail="零费用粘贴通道就绪。")
        if backend == "api":
            has_key = bool(os.environ.get("OPENAI_API_KEY", "").strip())
            has_sdk = self._has_api_deps()
            return MediaBackendStatus(
                backend="api", available=has_key and has_sdk, supports_video=False, supports_images=has_key and has_sdk,
                detail="显式 API 就绪（抽帧无音轨）" if (has_key and has_sdk) else ("缺少 OPENAI_API_KEY" if not has_key else f"缺依赖: {_MEDIA_API_INSTALL_HINT}"),
            )
        return self._probe_codex_cached().status

    def _has_api_deps(self) -> bool:
        for mod in ("openai", "httpx"):
            try:
                importlib.import_module(mod)
            except Exception:
                return False
        return True

    def _probe_codex_cached(self) -> _CachedProbe:
        now = self._clock_fn()
        if self._cache is not None and now < self._cache.expires_at:
            return self._cache
        base_cmd = resolve_codex_invocation(self._config.codex_bin, which_fn=self._which_fn)
        if base_cmd is None:
            st = MediaBackendStatus(backend="codex_cli", available=False, fallback_reason="CODEX_CLI_MISSING", detail="未找到 codex CLI 或 Node.js。", upgrade_cmd=self._config.upgrade_cmd)
            self._cache = _CachedProbe(now + self._config.probe_ttl_seconds, st, None, None, None)
            return self._cache

        env = build_minimal_env()
        try:
            ver_p = self._run_cmd_fn([*base_cmd, "--version"], capture_output=True, text=True, timeout=10, env=env, check=False)
        except Exception as exc:
            st = MediaBackendStatus(backend="codex_cli", available=False, fallback_reason="CODEX_CLI_MISSING", detail=f"探活失败: {exc}", upgrade_cmd=self._config.upgrade_cmd)
            self._cache = _CachedProbe(now + self._config.probe_ttl_seconds, st, None, None, None)
            return self._cache

        semver = _parse_semver(f"{ver_p.stdout}\n{ver_p.stderr}")
        ver_str = f"{semver[0]}.{semver[1]}.{semver[2]}" if semver else None
        try:
            help_p = self._run_cmd_fn([*base_cmd, "exec", "--help"], capture_output=True, text=True, timeout=10, env=env, check=False)
            help_txt = f"{help_p.stdout}\n{help_p.stderr}"
        except Exception:
            help_txt = ""

        img_flag = "-i" if re.search(r"(?:^|\s)(?:-i|--image)(?:\s|,|=|$)", help_txt, re.MULTILINE) else None
        vid_flag = next(
            (fl for fl in ("--video", "--media", "--attach", "--file") if re.search(rf"(?:^|\s){re.escape(fl)}(?:\s|,|=|$)", help_txt, re.MULTILINE)),
            None,
        )
        sup_vid = (vid_flag is not None) and (semver is not None and semver >= self._config.min_video_version)
        st = MediaBackendStatus(
            backend="codex_cli", available=True, supports_video=sup_vid, supports_images=img_flag is not None,
            version=ver_str, fallback_reason=None if sup_vid else "CODEX_CLI_OUTDATED",
            detail=f"codex-cli {ver_str or 'unknown'} (images={img_flag is not None}, video={sup_vid})",
            upgrade_cmd=None if sup_vid else self._config.upgrade_cmd,
        )
        self._cache = _CachedProbe(now + self._config.probe_ttl_seconds, st, base_cmd, vid_flag, img_flag)
        return self._cache

    def analyze(self, request: MediaAnalysisRequest, *, progress_cb: ProgressCallback | None = None) -> RawMediaOutput:
        """Route across auto (codex_cli -> paste ONLY, never api), codex_cli, paste, or explicit api."""
        if progress_cb:
            progress_cb("probing", 0.05)
        if request.backend == "paste":
            return self._analyze_paste(request, progress_cb=progress_cb)
        if request.backend == "api":
            return self._analyze_api(request, progress_cb=progress_cb)
        if request.backend == "auto":
            if request.raw_payload and not request.media_paths:
                return self._analyze_paste(request, progress_cb=progress_cb)
            return self._analyze_codex(request, allow_fallback=True, progress_cb=progress_cb)
        return self._analyze_codex(request, allow_fallback=False, progress_cb=progress_cb)

    def _fallback(self, reason: FallbackReason, detail: str, upgrade_cmd: str | None = None) -> RawMediaOutput:
        return RawMediaOutput(
            status="fallback_required", backend_used="codex_cli", audio_track_analyzed=False,
            fallback_backend="paste", fallback_reason=reason, upgrade_cmd=upgrade_cmd or self._config.upgrade_cmd,
            prompt_resource=_PROMPT_RESOURCE, warnings=[detail],
            next_step=f"{detail} 读取 {_PROMPT_RESOURCE} 在 ChatGPT 分析后粘贴 JSON 至 backend='paste'（0 费用且照常抽正交帧）。",
        )

    def _collect_videos(self, req: MediaAnalysisRequest) -> list[Path]:
        vids: list[Path] = []
        for raw in ([req.orbit_video_path] if req.orbit_video_path else []) + list(req.media_paths):
            vp = validate_media_path(raw)
            if vp.suffix.lower() in VIDEO_EXTS and vp not in vids:
                vids.append(vp)
        return vids

    def _maybe_extract_keyframes(self, req: MediaAnalysisRequest, draft: VideoIngestDraft, progress_cb: ProgressCallback | None) -> list[str]:
        if not req.extract_ortho_frames:
            return []
        vids = self._collect_videos(req)
        if not vids:
            return []
        if progress_cb:
            progress_cb("extracting_frames", 0.85)
        out_dir = (Path(req.workspace_root) if req.workspace_root else Path.cwd()) / ".creo_v2" / "ingest" / "keyframes"
        paths: list[str] = []
        for vp in vids:
            paths.extend(f.path for f in extract_ortho_keyframes(vp, out_dir, keyframe_hints=draft.keyframe_hints or None, max_frames=6))
        return paths

    def _analyze_paste(self, req: MediaAnalysisRequest, *, progress_cb: ProgressCallback | None) -> RawMediaOutput:
        if not req.raw_payload:
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "backend='paste' 必须提供 raw_payload。", stage="reverse", guide_topic="astra_prompt")
        if progress_cb:
            progress_cb("validating", 0.65)
        draft, raw_obj = parse_untrusted_payload(req.raw_payload)
        kfs = self._maybe_extract_keyframes(req, draft, progress_cb)
        if progress_cb:
            progress_cb("done", 1.0)
        return RawMediaOutput(status="ok", backend_used="paste", draft=draft, raw_json=raw_obj, audio_track_analyzed=draft.audio_track_analyzed, ortho_keyframes=kfs)

    def _analyze_codex(self, req: MediaAnalysisRequest, *, allow_fallback: bool, progress_cb: ProgressCallback | None) -> RawMediaOutput:
        if not req.media_paths:
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "codex_cli 至少需要一个 media_paths 文件。", stage="reverse")
        validated = [validate_media_path(p) for p in req.media_paths]
        has_vid = any(p.suffix.lower() in VIDEO_EXTS for p in validated)
        probe = self._probe_codex_cached()
        st = probe.status

        def _fail_or_fb(reason: FallbackReason, msg: str, upg: str | None = None) -> RawMediaOutput:
            if allow_fallback:
                return self._fallback(reason, msg, upg)
            raise CreoV2Error(ErrorCode.CAPABILITY_UNAVAILABLE, msg, stage="reverse", fix_hint=f"升级 `{self._config.upgrade_cmd}` 或改用 backend='paste'。", guide_topic="astra_prompt")

        if not st.available or probe.base_cmd is None:
            return _fail_or_fb(st.fallback_reason or "CODEX_CLI_MISSING", st.detail or "未找到 codex CLI。", st.upgrade_cmd)
        if has_vid and not st.supports_video:
            return _fail_or_fb("CODEX_CLI_OUTDATED", f"本机 codex-cli ({st.version}) 不支持原生视频附件，严禁丢音轨降静帧。", st.upgrade_cmd)
        if not has_vid and not st.supports_images:
            return _fail_or_fb("CODEX_CLI_OUTDATED", f"本机 codex-cli ({st.version}) 不支持 -i/--image 参数。", st.upgrade_cmd)

        ws_root = Path(req.workspace_root) if req.workspace_root else Path.cwd()
        with ReadOnlyStagingArea(ws_root) as staging:
            if progress_cb:
                progress_cb("staging", 0.20)
            mflags: list[str] = []
            for idx, mpath in enumerate(validated):
                sp, _ = staging.stage_media(mpath, idx)
                mflags.extend([(probe.video_flag or "--video") if sp.suffix.lower() in VIDEO_EXTS else (probe.image_flag or "-i"), str(sp)])

            schema_f = staging.staging_dir / "output_schema.json"
            schema_f.write_text(json.dumps(VideoIngestDraft.model_json_schema(), ensure_ascii=False), encoding="utf-8")
            out_f = staging.staging_dir / "result.json"
            cmd = [
                *probe.base_cmd, "exec", "-m", req.model_override or self._config.default_model,
                "-s", "read-only", "-C", str(staging.staging_dir), "--skip-git-repo-check",
                "--ephemeral", "--color", "never", "--output-schema", str(schema_f), "-o", str(out_f),
                *mflags, "-",
            ]
            if progress_cb:
                progress_cb("analyzing", 0.45)

            job = _ProcessTreeGuard()
            proc: subprocess.Popen[str] | None = None
            try:
                proc = self._popen_fn(
                    cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                    text=True, encoding="utf-8", errors="replace", env=build_minimal_env(), shell=False,
                )
                job.assign(proc)
                try:
                    stdout_t, stderr_t = proc.communicate(input=req.prompt_text or DEFAULT_ASTRA_PROMPT, timeout=req.timeout_seconds)
                except subprocess.TimeoutExpired:
                    job.terminate_and_close(proc)
                    return _fail_or_fb("CODEX_EXEC_TIMEOUT", f"codex exec 超过 {req.timeout_seconds}s 超时并已内核级强杀进程树。")
            finally:
                job.terminate_and_close(proc)

            if proc is None or proc.returncode != 0:
                snip = (stderr_t or stdout_t).strip()[:200]
                is_rollout = any(tok in snip.lower() for tok in ("model", "not found", "rollout", "access", "403", "404", "67375", "permission"))
                return _fail_or_fb("MODEL_ROLLOUT_UNAVAILABLE" if is_rollout else "CODEX_OUTPUT_INVALID", f"codex exec 失败 (code={proc.returncode if proc else -1}): {snip}")

            if progress_cb:
                progress_cb("validating", 0.70)
            raw_text = out_f.read_text(encoding="utf-8") if out_f.exists() else stdout_t
            try:
                draft, raw_obj = parse_untrusted_payload(raw_text)
            except CreoV2Error as exc:
                if allow_fallback:
                    return self._fallback("CODEX_OUTPUT_INVALID", exc.error.message)
                raise

        kfs = self._maybe_extract_keyframes(req, draft, progress_cb)
        if progress_cb:
            progress_cb("done", 1.0)
        return RawMediaOutput(
            status="ok", backend_used="codex_cli", draft=draft, raw_json=raw_obj,
            audio_track_analyzed=draft.audio_track_analyzed if has_vid else False, ortho_keyframes=kfs,
        )

    def _analyze_api(self, req: MediaAnalysisRequest, *, progress_cb: ProgressCallback | None) -> RawMediaOutput:
        api_key = os.environ.get("OPENAI_API_KEY", "").strip()
        if not api_key and self._api_caller is None:
            raise CreoV2Error(ErrorCode.CAPABILITY_UNAVAILABLE, "显式 backend='api' 缺少 OPENAI_API_KEY。", stage="reverse", fix_hint="改用零费用 backend='paste' 或配置 OPENAI_API_KEY。")
        if self._api_caller is None and not self._has_api_deps():
            raise CreoV2Error(ErrorCode.CAPABILITY_UNAVAILABLE, "显式 backend='api' 缺少可选依赖 (openai/httpx)。", stage="reverse", fix_hint=_MEDIA_API_INSTALL_HINT)
        if not req.media_paths and not req.orbit_video_path:
            raise CreoV2Error(ErrorCode.VALIDATION_ERROR, "backend='api' 需提供 media_paths 或 orbit_video_path。", stage="reverse")

        validated = [validate_media_path(p) for p in req.media_paths]
        frame_paths = [str(p) for p in validated if p.suffix.lower() in IMAGE_EXTS]
        vids = self._collect_videos(req)
        if vids:
            out_dir = (Path(req.workspace_root) if req.workspace_root else Path.cwd()) / ".creo_v2" / "ingest" / "keyframes"
            for vp in vids:
                frame_paths.extend(f.path for f in extract_ortho_keyframes(vp, out_dir, max_frames=6))

        if progress_cb:
            progress_cb("analyzing", 0.45)
        raw_text = self._api_caller(req, frame_paths)[0] if self._api_caller else self._invoke_openai_frames(api_key, req, frame_paths)
        if progress_cb:
            progress_cb("validating", 0.75)
        draft, raw_obj = parse_untrusted_payload(raw_text)
        honest = draft.model_copy(update={"audio_track_analyzed": False})
        if progress_cb:
            progress_cb("done", 1.0)
        return RawMediaOutput(
            status="ok", backend_used="api", draft=honest,
            raw_json={**raw_obj, "audio_track_analyzed": False}, audio_track_analyzed=False,
            ortho_keyframes=frame_paths[:6],
            warnings=["api 后端走本地抽帧模式，未分析口述音轨 (audio_track_analyzed=false)，请用 caliper_blueprint 补录硬尺寸。"],
        )

    def _invoke_openai_frames(self, api_key: str, req: MediaAnalysisRequest, frame_paths: list[str]) -> str:
        import base64

        openai_mod: Any = importlib.import_module("openai")
        client = openai_mod.OpenAI(api_key=api_key, timeout=float(req.timeout_seconds))
        content: list[dict[str, Any]] = [{"type": "input_text", "text": req.prompt_text or DEFAULT_ASTRA_PROMPT}]
        for fp in frame_paths[:6]:
            b64 = base64.b64encode(Path(fp).read_bytes()).decode("ascii")
            mime = "image/png" if fp.lower().endswith(".png") else "image/jpeg"
            content.append({"type": "input_image", "image_url": f"data:{mime};base64,{b64}"})
        resp = client.responses.create(model=req.model_override or self._config.default_model, input=[{"role": "user", "content": content}])
        return str(getattr(resp, "output_text", "") or "")
