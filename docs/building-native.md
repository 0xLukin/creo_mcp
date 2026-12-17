# 原生 C++ Worker 编译与部署指南

离线运行 Python 单元测试与静态检查**无需编译 `creo_worker.exe`**；但要连接本机 **PTC Creo Parametric 12.x** 执行真实建模、装配、DFM 与导出，则需要编译 `native/` 源码并生成 `build/creo_worker.exe`。

---

## 1. 环境前置要求

| 组件 | 要求 | 说明 |
|---|---|---|
| 操作系统 | Windows 10 / 11 x64 | 原生通信依赖 Win32 Named Pipe 与 Pro/TOOLKIT x64 库 |
| CAD 软件 | PTC Creo Parametric **12.x**（推荐 `12.4.0.0`） | 需安装 **Creo Parametric Pro/TOOLKIT** 开发包并具备有效 PTC 许可证 |
| C++ 编译器 | Visual Studio 2022 Build Tools（MSVC x64） | 需勾选「使用 C++ 的桌面开发」与 Windows 10/11 SDK |
| Python | 3.11+（推荐 3.12） | 用于运行 MCP 服务端与辅助代码生成脚本 |

---

## 2. 配置本机路径

将 `examples/config.example.json` 复制为仓库根目录下的 `config.json`（已被 `.gitignore` 忽略，不会提交到 Git），或直接设置系统环境变量 `CREO_ROOT`：

```powershell
Copy-Item .\examples\config.example.json .\config.json
$env:CREO_ROOT = "C:\Program Files\PTC\Creo 12.4.0.0"
```

---

## 3. 环境自检

打开 **x64 Native Tools Command Prompt for VS 2022**（或先执行 `vcvars64.bat`），运行：

```powershell
# 1. 校验 MSVC (cl.exe / link.exe) 与 Windows SDK UCRT/UM 头文件及库路径
python .\tools\compiler_preflight.py

# 2. 校验 CREO_ROOT / Pro/TOOLKIT SDK 与现有二进制状态
pwsh .\tools\build_worker.ps1 -CheckEnv
```

当输出 `COMPILER_PREFLIGHT: MSVC, UCRT and Windows SDK headers/libraries found` 且检测到 `protoolkit\includes\ProToolkit.h` 时，表示编译环境就绪。

---

## 4. 代码生成辅助脚本（按 Creo SDK 版本适配）

如果您的本机 Creo 次版本号与默认 `12.4.0.0` 不同，可先按本机 SDK 头文件重新生成编译期常量表：

```powershell
# 重新生成 native/feat_types_generated.inc (ProFeatType constexpr 查表)
python .\tools\gen_feat_types.py

# 重新生成 native/constants.inc (探测 PRO_E_BNBLN_* 等 SDK 宏能力)
python .\tools\generate_constants.py
```

---

## 5. 编译产物与自检验证

将 `native/*.cpp` 链接 Creo Pro/TOOLKIT 静态/动态库输出至 `build/creo_worker.exe` 后，可执行无许可证探针验证编译期能力指纹：

```powershell
.\build\creo_worker.exe build-info
```

正常情况下将输出 JSON，包含 `identity_schema`、`source_digest` 及各高级特征（如 `surface_loft`）的编译期可用状态。

---

## 6. 常见问题排查

- **`cl.exe is unavailable after vcvars64`**：未安装 VS 2022「C++ 桌面开发」组件，或当前终端未进入 x64 Native Tools 环境。
- **`Missing stdio.h / ucrt.lib`**：某些受限企业环境下 `vcvars64.bat` 调用 `reg.exe` 查询 Windows SDK 路径会被安全策略拦截，需手动核对 `INCLUDE` / `LIB` 环境变量指向真实 Windows Kits 版本目录。
- **Creo 会话连接失败 (`DAEMON_UNAVAILABLE`)**：确认 Creo Parametric 已启用异步/外部 Pro/TOOLKIT 通信，或在 MCP 中调用 `creo_session(action="restart_daemon")`；若设置了 `CREO_MCP_SESSION_ID`，请确保目标会话 ID 与当前 Creo 实例一致。
