# MCP 工具与资源参考手册 (Tools & Resources)

Creo-MCP v2 遵循 **MCP 2.x** 协议，默认暴露 **11 个生产级工具 + 2 个按需资源**（当设置环境变量 `CREO_MCP_DEV=1` 时额外启用第 12 个开发者透传工具 `creo_toolkit_raw`）。

---

## 1. MCP Resources（只读按需资源）

| URI | MIME 类型 | 说明 |
|---|---|---|
| `creo://guide/{topic}` | `text/markdown` | 按需读取工业 CAD 知识库，支持 `dsl_ops`、`selector_v2`、`plastic_process`、`tolerance_table`、`toy_macros`、`error_recovery`、`sop`、`astra_prompt` |
| `creo://session/snapshot` | `application/json` | 获取当前 Creo 12.x 会话、常驻 Worker 守护进程健康度与内存模型快照 |

---

## 2. MCP Tools（11 + 1 工具全览）

### 2.1 `creo_session` — 会话与常驻 Worker 管理
- **性质**：幂等、零落盘
- **参数**：`action`（`status` | `list` | `open` | `close` | `erase` | `purge` | `restart_daemon`）、`target`、`work_dir`
- **典型用途**：查看或重启暖会话 Worker、强制擦除内存脏模型（`erase` 默认强制清除并校验结果）、清理旧版本文件（`purge`）。

### 2.2 `creo_inspect` — 零落盘单件/批量 CT 检视
- **性质**：只读、幂等
- **参数**：`target`、`level`（`summary` | `tree` | `topology` | `mass` | `interference`）、`filter`、`near`、`page`、`limit`、`batch_targets`
- **典型用途**：读取包围盒、质量属性、特征树、Selector v2 语义面/边列表、装配干涉列表与 `state_hash`，支持 `batch_targets` 单次 IPC 批量扫描整套零件。

### 2.3 `creo_render` — 六视图 / 剖面 / 爆炸图与实物照定量 Diff
- **性质**：只读、幂等（返回 `<150KB ImageContent` 内联图）
- **参数**：`target`、`mode`（`single` | `six_views` | `section` | `exploded` | `compare`）、`section_planes`、`exclude_parts`、`reference_image`、`inline_image`
- **典型用途**：生成六视图或 3D 剖切图（支持按零件排除不剖切标准件），并在 `compare` 模式下利用 OpenCV + NumPy 计算与实物参考照的 **IoU 轮廓重合度、Chamfer 边缘误差与象限偏差建议**。

### 2.4 `creo_model` — 原子建模事务、14 大工业宏与外科自愈
- **性质**：写操作（支持 `dry_run`、`expected_revision`、`idempotency_key`、事务回滚）
- **参数**：`target`、`ops`（YAML/JSON 列表或字符串）、`create`、`model_type`、`part_profile`（`thin_shell` | `solid_mechanism` | `wheel_revolve` | `raw`）、`material_profile`（`ABS` | `POM` | `PP` | `PVC` | `PC`）、`surface_finish`、`verify`（含 `verify_mode` 与 `auto_harden`）、`auto_heal`、`batch`
- **典型用途**：单件或批量（`batch` + `verify_mode="memory_fast"` 提速 4×~6×）执行参数化建模；失败时由 `auto_heal=True` 自动执行 5 大外科自愈策略（最多 3 轮，全部失败则原子回滚）。

### 2.5 `creo_assemble` — 多级装配、骨架 DAG 与变形运动学扫掠
- **性质**：写操作（支持离线 3D 预检 `preflight`）
- **参数**：`target`、`actions`（`create_skeleton` / `publish_geom` / `copy_geom` / `place` / `simprep` / `famtable` 等）、`create`、`check_interference`、`interference_allowlist`、`verify_mating_pairs`、`kinematic_sweep`、`transform_sequence`、`preflight`
- **典型用途**：建立 `L0 总控骨架 → L1 模组骨架 → L2 零件` 零循环参照体系；支持 `pin`/`slider`/`cylinder`/`ball`/`planar` 运动副、多关节协同变形剧本（`transform_sequence`）与动态碰撞扫掠包络 STL 导出。

### 2.6 `creo_dfm` — 注塑 DFM 深度审计、拔模寻优与四联热力图
- **性质**：只读、幂等（支持 `batch_targets` 批量审计）
- **参数**：`target`、`main_pull_dir`、`slider_dirs`、`material`、`nominal_wall_mm`、`surface_finish`、`shutoff_check`、`shutoff_selectors`、`interference_allowlist`、`render_heatmap`、`optimize_pull_dir`、`checks`（`tolerance_stackup` / `snap_checks` / `shaft_checks` / EN71 安全检查）
- **典型用途**：基于 BVH 的壁厚/热点/拔模角/倒扣审计、自动寻找最优开模方向、模具穴数与成本估算、WC + RSS + 10,000 次 3D 蒙特卡洛公差堆叠分析，以及四联 DFM 热力图渲染。

### 2.7 `creo_reverse` — 零 Creo 离线逆向工程流水线
- **性质**：离线本地计算（无需 Creo 许可证）
- **参数**：`mode`（`video_ingest` | `image_trace` | `caliper_blueprint` | `mesh_align` | `mesh_slice` | `fit_feedback`）、`inputs`
- **典型用途**：拆机量测视频抽帧建初始骨架、照片轮廓矢量化追踪、游标卡尺 L1_HARD 尺寸核销、STL 网格对齐与多高度切片、手板试装松紧度反馈反调参数。

### 2.8 `creo_export` — 通用 CAD 导出与模具厂八合一硬门禁交付包
- **性质**：幂等
- **参数**：`target`、`output_dir`、`mode`（`single` | `factory_package`）、`formats`（`step` | `parasolid` | `stl` | `3mf` | `pdf` | `dxf`）、`roundtrip_verify`、`sla_preset`、`bom_metadata`、`bom_source_assembly`
- **典型用途**：在 `factory_package` 模式下并行签发标准 8 目录模具厂交付包：
  1. `01_Creo_Native`（Purge 清理 + 0.001mm 绝对精度 + 零循环参照校验）
  2. `02_Mold_CAD_Universal`（STEP + Parasolid `X_T` 100% 反向重导零破面验证）
  3. `03_SLA_Prototype_STL`（高精度手板 STL + SLA/SLS/FDM 三工艺补偿建议）
  4. `04_DFM_And_Interference`（全量 DFM 四联热力图 + 剖面图 + HTML/MD 评审简报）
  5. `05_Mold_BOM`（含缩水率、防双形态件数翻倍、穴数与成本估算的 CSV/MD BOM）
  6. `06_2D_Critical_Drawings`（关键零件与装配 2D 工程图 `.drw`/`.pdf`/`.dxf`）
  7. `07_Exploded_Assembly_Views`（彩色爆炸装配图与装配工艺要点）
  8. `08_QA_Signoff_Certificate`（五重零红线硬签发证书，任一项不达标硬阻断签发）

### 2.9 `creo_guide` — 工程知识库与可执行范例速查
- **性质**：只读、幂等
- **参数**：`topic`、`op_name`（可选，精确拉取某个操作或宏的可执行 YAML/JSON 片段）

### 2.10 `creo_job` — 异步长任务追踪
- **性质**：只读、幂等
- **参数**：`action`（`status` | `wait` | `cancel`）、`job_id`

### 2.11 `creo_recover` — 写锁与原生 Worker 维护恢复
- **性质**：破坏性维护操作（默认 `apply=False` 仅预检）
- **参数**：`action`（`inspect_lock` | `reconcile_accept` | `reconcile_rollback` | `rebuild_worker` | `setup_callback`）、`target`、`apply`

### 2.12 `creo_toolkit_raw`（仅开发者模式）
- 仅在设置环境变量 `CREO_MCP_DEV=1` 时暴露，允许直接透传底层 v2 守护进程原生指令，用于深度调试与内核开发。
