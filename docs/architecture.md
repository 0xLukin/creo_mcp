# 架构设计 (Architecture)

**Creo-MCP v2** 是一套面向 AI Agent 与工业模具交付场景的混合架构系统，由 **Python MCP 服务端 (`src/creo_v2/`)** 与 **原生 C++ PTC Creo Pro/TOOLKIT 常驻工作进程 (`native/`)** 组成。

---

## 1. 端到端系统拓扑

```mermaid
flowchart TB
  subgraph Client["AI / MCP 客户端"]
    MCPClient["Claude Desktop / Cursor / Antigravity / 自定义 Agent"]
  end

  subgraph PyServer["Python MCP 服务端 (src/creo_v2)"]
    L5["L5 · mcp/\n11+1 MCP 工具 & 2 资源 · Composition Root"]
    L4["L4 · application/\n11 个业务服务 · 事务回滚 · 25s 同步/异步升级"]
    L3["L3 · ports/\n抽象端口协议 (CreoEngine / Store / Reverse / Heatmap / VisualDiff)"]
    L2["L2 · compiler/\nDSL 解析 · B-Spline 拟合 · 预检 · 14 工业宏 · 自愈编译"]
    L1["L1 · domain/\n纯领域模型 · DFM 规则 · 公差表 · Selector v2 · 错误码"]
    AD["adapters/\nnative_pipe (Win32 IPC) · workspace · reverse_ext (OpenCV/Trimesh)"]
  end

  subgraph Native["原生 C++ 引擎 (native/ → build/creo_worker.exe)"]
    Daemon["worker_daemon\n长驻命名管道服务 · 会话隔离"]
    Kernel["Pro/TOOLKIT 内核\n建模 / 装配 / DFM / 渲染 / 运动学 / 骨架 / 导出"]
  end

  Creo["PTC Creo Parametric 12.x"]

  MCPClient <-->|"stdio · MCP 2.x"| L5
  L5 --> L4
  L4 --> L2
  L4 --> L3
  L2 --> L1
  L3 --> L1
  AD -.->|"实现端口"| L3
  L5 -.->|"仅 bootstrap.py 注入"| AD
  AD <-->|"Win32 Named Pipe (0x02 帧协议)"| Daemon
  Daemon --> Kernel
  Kernel <-->|"Pro/TOOLKIT API"| Creo
```

---

## 2. Python 5 层 Clean Architecture (DIP)

仓库通过 `tests/v2/test_architecture_dip.py` 在 CI 中使用 **AST 静态解析** 强制执行以下依赖红线：

| 层级 | 目录 | 允许依赖 | 核心职责 |
|---|---|---|---|
| **L1 领域层** | `src/creo_v2/domain/` | 仅 `domain`（**严格零 I/O**） | 领域模型、注塑 DFM 规则、25 年塑胶公差/缩水率表、Selector v2 规范、ActionableError 错误体系、`toy_ir` |
| **L2 编译层** | `src/creo_v2/compiler/` | `domain`, `compiler` | YAML/JSON DSL 解析、Centripetal Clamped B-Spline 插值、微米级草图焊接/曲面/装配预检、14 个塑胶与机构宏展开、Auto-DFM 硬化、5 策略外科自愈编译 |
| **L3 端口层** | `src/creo_v2/ports/` | `domain`, `ports` | 定义 `CreoEnginePort`、`WorkspaceStorePort`、`ReverseEnginePort`、`DfmHeatmapPort`、`VisualDiffPort` 等抽象协议 |
| **L4 应用层** | `src/creo_v2/application/` | `domain`, `compiler`, `ports`, `application` | 建模原子事务、装配编排、DFM 审计、六视图渲染与对比、八合一工厂交付包导出、逆向工程、异步任务与锁恢复 |
| **L5 适配与入口层** | `src/creo_v2/adapters/`<br>`src/creo_v2/mcp/` | `adapters.*` 仅依赖 `domain`/`ports`；仅 `mcp/bootstrap.py` 装配适配器 | Win32 Named Pipe 客户端、本地工作区持久化、零 Creo 逆向/热力图/视觉 Diff 扩展、超薄 MCP 2.x 协议适配 |

---

## 3. 通信协议与可靠性机制

### 3.1 常驻 Worker 与 Win32 Named Pipe
- 传统脚本每次调 Creo 都要冷启动进程，单次操作动辄数十秒。Creo-MCP 将 C++ Pro/TOOLKIT 编译为常驻进程 `build/creo_worker.exe`，通过本机命名管道 `\\.\pipe\creo_mcp_worker_<digest>` 复用暖会话。
- 支持 `CREO_MCP_SESSION_ID` 强会话绑定：连接前校验 `ProEngineerConnectIdGet`，拒绝静默串连到其他 Creo 窗口；支持 `session_erase_force` 强制清理内存脏模型。

### 3.2 25 秒同步预算与异步任务自动升级
- 面向 MCP 客户端默认提供 **25 秒同步预算**；常规建模、查询、渲染在秒级直接返回结果；
- 一旦遇到大型装配干涉、全量热力图或八合一工厂包导出超过预算，`JobManager` 自动升级为后台异步任务并返回 `job_id`，客户端通过 `creo_job(status|wait|cancel)` 追踪并接收实时 MCP Progress 进度推送。

### 3.3 乐观版本锁、幂等键与 `UNKNOWN_OUTCOME` 写锁保护
- **乐观锁 (`expected_revision`)**：所有写操作支持传入期望版本号，若模型在外部被修改，离线即拒并返回 `STALE_REVISION`。
- **幂等键 (`idempotency_key`)**：防止网络重试或 Agent 重复调用导致重复建特征。
- **写锁自保 (`UNKNOWN_OUTCOME`)**：若原生 Worker 在写入关键阶段意外中断，系统立即激活写锁拒绝盲目重试，强制先由 `creo_recover(inspect_lock)` 核查现场，再选择 `reconcile_rollback`（回滚）或 `reconcile_accept`（确认入账）。

### 3.4 零常驻 Token 税设计
- `src/creo_v2/mcp/server.py` 将 11 个生产工具的 Schema 总长度严格控制在 **≤ 12,800 字符** 内（由 `tests/v2/test_protocol_budgets.py` 守卫）；
- 详尽的 25 年注塑/变形玩具工艺标准、公差表、DSL 范例与 SOP 通过 `creo_guide` 工具和 `creo://guide/{topic}` 资源按需懒加载，绝不常驻占用 LLM 上下文窗口。
