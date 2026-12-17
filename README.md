<div align="center">

# Creo-MCP

**面向 AI Agent 的原生 PTC Creo Parametric 12.x MCP 引擎**

*参数化 CAD 建模 · 外科级自愈编译 · 注塑 DFM 四联热力图 · 零 Creo 逆向工程 · 模具厂八合一硬门禁交付*

[![CI](https://github.com/0xLukin/creo_mcp/actions/workflows/ci.yml/badge.svg)](https://github.com/0xLukin/creo_mcp/actions/workflows/ci.yml)
[![Python](https://img.shields.io/badge/Python-3.11%2B-3776AB?logo=python&logoColor=white)](pyproject.toml)
[![Creo](https://img.shields.io/badge/PTC%20Creo-12.x%20Pro%2FTOOLKIT-008000)](docs/building-native.md)
[![MCP](https://img.shields.io/badge/MCP-2.x%20stdio-6366F1)](docs/tools-reference.md)
[![Typing](https://img.shields.io/badge/mypy-strict-blue)](pyproject.toml)
[![Coverage](https://img.shields.io/badge/coverage-%E2%89%A590%25-brightgreen)](.github/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

[架构设计](docs/architecture.md) · [MCP 工具手册](docs/tools-reference.md) · [DSL 与 14 大工业宏](docs/dsl-and-macros.md) · [原生 C++ 编译指南](docs/building-native.md) · [贡献指南](CONTRIBUTING.md)

</div>

---

## 这是什么项目？

**Creo-MCP** 是 **Creo-MCP v2** 技术栈的独立开源版本。它把 **常驻原生 C++ Pro/TOOLKIT 引擎 (`creo_worker.exe`)** 与 **5 层 Clean Architecture 的 Python MCP 2.x 服务端 (`creo_v2`)** 结合起来，让 Claude、Cursor、Antigravity 等 AI 客户端能够以声明式 YAML/JSON DSL 安全、可控、可审计地驱动 **PTC Creo Parametric 12.x** 完成工业级产品开发。

它专为**塑胶外壳、消费电子结构件与复杂变形/机构类玩具**设计，不只是调用底层 CAD API 画几何体，而是把 25 年模具与结构工程经验沉淀为离线编译器、语义选择器、自动 DFM 审计与五重质量签发门禁。

---

## 核心特性

- **⚡ 常驻原生 C++ Pro/TOOLKIT 引擎，告别反复冷启动**
  通过本机 Win32 命名管道（`\\.\pipe\creo_mcp_worker_<digest>`）长连接 `creo_worker.exe`，支持 `CREO_MCP_SESSION_ID` 强会话隔离、`session_erase_force` 脏模型强制清理，以及 **25 秒同步超时自动升级异步任务**（`creo_job` + MCP 实时进度推送）。
- **🧠 声明式参数化 DSL + 14 大工业级真实几何宏**
  内置 40+ 原生 Creo 特征（含向心参数化 Clamped B-Spline 精确插值、G2 Boundary Blend 放样、真曲面偏移 `PRO_QUILT`、局部变壁厚抽壳、分型双向拔模、螺旋/变截面扫描）与 **14 个零空壳工业宏**（螺丝柱、穿孔卡扣、止口美工线、加强筋网、压筋销孔、铰链、透气孔、避位槽、刻线、渐开线齿轮、棘轮、燕尾滑轨、磁铁嵌槽等）。
- **🩹 离线几何预检 + 外科级 5 策略自愈闭环**
  提交 Creo 前自动完成 0.005mm 微米端点焊接、自交拦截与离线 3D 装配碰撞预检；再生失败时 `auto_heal=True` 自动对爆裂圆角、尖角抽壳（自动切换 `surface_offset + surface_thicken`）、草图欠约束、选择器漂移与拔模失败执行多轮外科修复，全失败则原子回滚，并配有 `UNKNOWN_OUTCOME` 写锁保护。
- **🔬 注塑 DFM 深度审计与四联热力图**
  基于 BVH 的壁厚 / 热点 / 拔模角 / 倒扣检测、最优开模方向自动寻优、模具成本估算、WC + RSS + 10,000 次 3D 蒙特卡洛公差堆叠、EN71 玩具安全红线校验，以及零 CUDA 依赖的 CPU 四联热力图渲染。
- **📷 零 Creo 逆向工程 + 六视图实物照定量视觉 Diff**
  无需 Creo 许可证即可离线执行拆机视频抽帧（`video_ingest`）、图片轮廓矢量化（`image_trace`）、卡尺尺寸核销（`caliper_blueprint`）、STL 对齐与多高度切片（`mesh_align` / `mesh_slice`）；建模后用 `creo_render(mode="compare")` 计算与实物照的定量 **IoU / Chamfer 误差** 并给出修模建议。
- **📦 模具厂八合一硬门禁交付包 (`factory_package`)**
  一键并行签发 `01_Creo_Native`、`02_Mold_CAD_Universal`（STEP/X_T 反向重导零破面校验）、`03_SLA_Prototype_STL`（含 SLA/SLS/FDM 三工艺手板补偿）、`04_DFM_And_Interference`、`05_Mold_BOM`、`06_2D_Critical_Drawings`、`07_Exploded_Assembly_Views` 与 `08_QA_Signoff_Certificate`（五重零红线硬阻断）。

---

## 系统架构

```mermaid
flowchart LR
  Client["MCP 客户端\n(Claude / Cursor / Antigravity)"] <-->|"stdio · MCP 2.x"| Server["Python 服务端 (src/creo_v2)\n5 层 Clean Architecture"]
  Server <-->|"Win32 Named Pipe\n0x02 帧协议"| Worker["原生守护进程\nbuild/creo_worker.exe"]
  Worker <-->|"Pro/TOOLKIT C++ API"| Creo["PTC Creo Parametric 12.x"]
  Server -.->|"离线扩展 (零 Creo)"| Ext["OpenCV / Trimesh / SciPy\n逆向 · 热力图 · 视觉 Diff"]
```

Python 核心严格遵循 **5 层单向依赖反转（DIP）**，由 `tests/v2/test_architecture_dip.py` 通过 AST 静态解析在 CI 中强制守护：
- `L1 domain/`：纯领域模型、DFM 规则、公差表、Selector v2、错误码（**严格零 I/O**）
- `L2 compiler/`：YAML/JSON DSL 解析、Clamped B-Spline 插值、草图/曲面/装配预检、14 工业宏展开、自愈编译
- `L3 ports/`：引擎、存储、逆向、热力图、视觉对比抽象协议
- `L4 application/`：11 个业务应用服务、原子事务编排、异步任务与恢复
- `L5 adapters/ & mcp/`：Win32 Pipe IPC、本地工作区、逆向扩展与超薄 MCP 协议适配（仅 `mcp/bootstrap.py` 作为组合根注入适配器）

> 深入阅读架构细节与协议设计：[docs/architecture.md](docs/architecture.md)

---

## MCP 工具与资源一览

所有生产工具 Schema 严格控制在 **≤ 12,800 字符** 内（零常驻 Token 税），详细工艺标准通过 `creo_guide` 按需加载：

| 工具 / 资源 | 类型 | 核心能力 |
|---|---|---|
| `creo_session` | 工具 | Creo 会话与常驻 Worker 管理（`status` / `list` / `open` / `close` / `erase` / `purge` / `restart_daemon`） |
| `creo_inspect` | 工具 | 零落盘单件/批量检视（`summary` / `tree` / `topology` / `mass` / `interference`）与 `state_hash` |
| `creo_render` | 工具 | 单视图 / 六视图 / 3D 剖切 / 爆炸图 / 实物照定量 IoU & Chamfer 视觉对比（`<150KB` 内联图） |
| `creo_model` | 工具 | 单件/批量原子建模事务、14 大工业宏、Auto-DFM 硬化、5 策略外科自愈与回滚 |
| `creo_assemble` | 工具 | Top-Down 三级骨架 DAG（`create_skeleton` / `publish_geom` / `copy_geom`）、运动副装配、离线预检与变形扫掠 |
| `creo_dfm` | 工具 | 单件/批量 BVH 注塑 DFM 审计、拔模方向寻优、模具成本、3D 蒙特卡洛公差链、EN71 校验与四联热力图 |
| `creo_reverse` | 工具 | 零 Creo 离线逆向流水线（`video_ingest` / `image_trace` / `caliper_blueprint` / `mesh_align` / `mesh_slice` / `fit_feedback`） |
| `creo_export` | 工具 | 通用格式导出（STEP / Parasolid / STL / 3MF / PDF / DXF）或**模具厂八合一硬门禁交付包** |
| `creo_guide` | 工具 | 按需拉取工程手册与可执行范例（`dsl_ops` / `selector_v2` / `plastic_process` / `tolerance_table` / `toy_macros` / `sop` 等） |
| `creo_job` | 工具 | 追踪超过 25s 同步预算自动升级的后台异步任务（`status` / `wait` / `cancel`） |
| `creo_recover` | 工具 | 写锁核查、回滚/确认对账与原生 Worker 维护恢复 |
| `creo_toolkit_raw` | 工具（DEV） | 仅当 `CREO_MCP_DEV=1` 时启用，透传底层 v2 守护进程原生指令 |
| `creo://guide/{topic}` | Resource | 按需 Markdown 工程知识库资源 |
| `creo://session/snapshot` | Resource | 轻量级 JSON 会话与守护进程健康快照 |

> 完整参数说明与调用范例：[docs/tools-reference.md](docs/tools-reference.md) · [docs/dsl-and-macros.md](docs/dsl-and-macros.md)

---

## 环境要求

| 组件 | 版本要求 | 说明 |
|---|---|---|
| 操作系统 | Windows 10 / 11 x64 | 原生通信依赖 Win32 Named Pipe 与 Creo x64 库 |
| Python | **3.11+**（推荐 3.12） | 运行 MCP 服务端与离线单测 |
| PTC Creo Parametric | **12.x**（推荐 12.4）+ Pro/TOOLKIT | 仅连接实机 CAD 时需要；**离线单元测试与逆向扩展无需 Creo 许可证** |
| C++ 编译器 | Visual Studio 2022 Build Tools（MSVC x64） | 仅自行编译 `native/` 生成 `build/creo_worker.exe` 时需要 |

---

## 快速上手

### 1. 安装 Python 服务端与离线扩展

```powershell
git clone https://github.com/0xLukin/creo_mcp.git
cd creo_mcp

python -m venv .venv
.\.venv\Scripts\Activate.ps1

# 安装核心包 + 离线逆向/热力图/视觉对比扩展 + 开发质检工具
pip install -e ".[re,dev]"

# 运行离线全量测试（无需 Creo 许可证）
pytest tests/v2
```

安装完成后即可使用命令行入口：

```powershell
creo-mcp          # 启动 stdio MCP 2.x 服务端（等价于 python -m creo_v2）
```

### 2. 配置 MCP 客户端（Claude Desktop / Cursor / Antigravity）

参考 [examples/mcp-client-config.json](examples/mcp-client-config.json)，将以下配置加入您的客户端配置文件：

```json
{
  "mcpServers": {
    "creo-mcp": {
      "command": "F:/path/to/creo_mcp/.venv/Scripts/creo-mcp.exe",
      "args": [],
      "env": {
        "CREO_ROOT": "C:/Program Files/PTC/Creo 12.4.0.0",
        "CREO_V2_WORKSPACE": "F:/path/to/your_cad_project",
        "CREO_MCP_SESSION_ID": "dev"
      }
    }
  }
}
```

- `CREO_ROOT`：指向本机 PTC Creo 安装目录（也可复制 `examples/config.example.json` 为根目录 `config.json` 配置）。
- `CREO_V2_WORKSPACE`：指定您的 CAD 工程工作目录（存放 `.creo_v2/` 状态与产出物）。
- `CREO_MCP_SESSION_ID`：可选，强绑定指定 Creo 会话实例，防止误连其他窗口。

### 3. 检查 / 编译原生 C++ Worker

```powershell
# 一键环境体检（MSVC / Windows SDK / CREO_ROOT / Pro/TOOLKIT）
pwsh .\tools\build_worker.ps1 -CheckEnv
```

完整编译流程、代码生成脚本与常见排障详见：[docs/building-native.md](docs/building-native.md)。

---

## 典型端到端工业工作流

```text
1. 实物逆向 (零 Creo)   → creo_reverse(video_ingest / image_trace / caliper_blueprint / mesh_slice)
2. Top-Down 主控骨架    → creo_assemble(create_skeleton → publish_geom → copy_geom, 零循环参照)
3. 壳体建模与视觉校准   → creo_model(DSL + 14 工业宏 + auto_heal) → creo_render(mode="compare")
4. 变形运动学与避位     → creo_assemble(transform_sequence 扫掠包络) → macro:clearance_pocket
5. DFM 审计与八合一交付 → creo_dfm(optimize_pull_dir + 热力图) → creo_export(mode="factory_package")
```

查看完整塑胶外壳建模 DSL 样例：[examples/plastic-enclosure.yaml](examples/plastic-enclosure.yaml)。

---

## 目录架构

```text
creo_mcp/
├── src/creo_v2/                 # Python MCP 2.x 服务端（严格 5 层 Clean Architecture）
│   ├── domain/                  # L1: 纯领域模型、DFM 规则、公差表、Selector v2、错误码
│   ├── compiler/                # L2: DSL 解析、Clamped B-Spline、预检、14 工业宏、自愈编译
│   ├── ports/                   # L3: 抽象端口接口协议
│   ├── application/             # L4: 11 个业务服务、事务回滚、异步 Job、报告生成
│   ├── adapters/                # L5a: Win32 Named Pipe IPC、本地工作区、零 Creo 逆向/热力图/视觉 Diff
│   └── mcp/                     # L5b: MCP Server、组合根 bootstrap.py、按需知识库 guides.py
├── native/                      # 原生 C++ Pro/TOOLKIT Worker 源码（详见 native/README.md）
├── tests/                       # 离线测试套件（21 个测试模块，含 AST 架构门禁与 DSL↔C++ 契约守卫）
├── tools/                       # 原生构建环境体检与 SDK 常量代码生成脚本
├── docs/                        # 深度中文技术文档（架构、工具手册、DSL 与宏、原生编译）
├── examples/                    # 开箱即用的 MCP 客户端配置与塑胶外壳 DSL 范例
├── .github/                     # GitHub Actions CI 工作流与 Issue/PR 模板
├── pyproject.toml               # 打包、Ruff、Mypy Strict、Pytest 统一配置
├── CHANGELOG.md                 # 版本更新日志
├── CONTRIBUTING.md              # 贡献指南与架构红线说明
├── SECURITY.md                  # 本地安全边界与漏洞披露策略
└── LICENSE                      # MIT License
```

---

## 开发与质量门禁

本地提交代码前请运行与 CI 一致的三道门禁（离线即可全部执行）：

```powershell
ruff check src/creo_v2 tests
mypy --strict src/creo_v2
pytest tests/v2 --cov=creo_v2 --cov-fail-under=90
```

其中测试套件内置三类硬性工程守卫：
- `tests/v2/test_architecture_dip.py`：AST 校验 5 层单向依赖、零循环导入、Domain 零 I/O 纯净度；
- `tests/v2/test_dsl_cpp_contract.py`：静态校验 DSL 白名单与 `native/` C++ 分发的真实一致性（杜绝假绿）；
- `tests/v2/test_protocol_budgets.py`：校验 MCP 工具 Schema 字符预算与零常驻 Token 税。

---

## 许可证与声明

本项目基于 [MIT License](LICENSE) 开源。Copyright (c) 2026 0xLukin。

> **免责声明**：Creo-MCP 为独立开源项目，**并非 PTC 官方产品**。连接 PTC Creo Parametric 与使用 Pro/TOOLKIT 仍需具备合法有效的 PTC 商业许可证及已解锁的 Toolkit 运行环境。
