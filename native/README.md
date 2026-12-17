# 原生 C++ Pro/TOOLKIT 引擎 (`native/`)

`native/` 目录包含 **Creo-MCP v2** 的常驻原生 C++ Pro/TOOLKIT 工作进程（编译产物为 `build/creo_worker.exe`）。Python MCP 服务端通过 Windows 命名管道（`\\.\pipe\creo_mcp_worker_<digest>`）与其进行低延迟二进制帧通信，避免每次操作反复冷启动 Creo。

> **为什么当前保持平铺目录结构？**
> 1. PTC Creo Pro/TOOLKIT 的 MSVC 预编译头（`pch.h`）及静态契约测试（`tests/v2/test_dsl_cpp_contract.py`）和代码生成脚本（`tools/gen_feat_types.py`、`tools/generate_constants.py`）均直接引用 `native/<file>`；
> 2. 保持平铺可在保证编译脚本和零回归静态校验稳定的同时，通过下方模块地图快速定位源码。

## 模块分组地图

| 模块层级 | 核心文件 | 职责说明 |
|---|---|---|
| **守护进程与 IPC 通信** | `worker.cpp`, `worker_daemon.cpp`, `worker_daemon.h`, `worker_core.h`, `worker_result_delivery.h`, `result_delivery.h`, `recovery_deadline.h`, `callback_runtime.h` | 常驻 Worker 入口、Win32 Named Pipe 协议分发、会话心跳、超时截止保护与 `build-info` 自检探针 |
| **V2 核心服务内核** | `v2_exec.cpp`, `v2_inspect.cpp`, `v2_assemble.cpp`, `v2_dfm.cpp`, `v2_render.cpp`, `v2_export.cpp`, `v2_kinematics.cpp`, `v2_skeleton.cpp`, `v2_drawing.cpp`, `v2_phase2_part.cpp`, `v2_context.h`, `v2_asm_internal.h`, `v2_phase3_api.h`, `v2_license_probe.h` | 原子建模事务、零落盘拓扑/质量/干涉查询、多级装配与运动学扫掠、注塑 DFM 探针、六视图与剖面渲染、Top-Down 三级骨架（Publish/Copy Geom）、2D 工程图及 STEP/X_T/STL 导出 |
| **通用特征与草图内核** | `generic.cpp`, `generic_dispatch.cpp`, `generic_solid.cpp`, `generic_sketch.cpp`, `generic_hole.cpp`, `generic_round.cpp`, `generic_pattern.cpp`, `generic_refs.cpp`, `generic_inspection.cpp`, `generic_session.cpp`, `generic_verify.cpp`, `generic_run.cpp`, `sketch_coordinates.cpp`, `sketch_edit.cpp`, `sketch_solver.cpp`, `mirror_draft_sweep.cpp`, `linear_pattern.cpp`, `feature_state.cpp`, `operation_guard.cpp`, `import_geometry.cpp`, `udf.cpp` | Pro/TOOLKIT 特征树构造、坐标式草图求解（含精确 Clamped B-Spline）、拔模/倒圆/抽壳/阵列/镜像、特征抑制/恢复/删除与事务防崩守卫 |
| **高阶曲面内核** | `surfaces.cpp`, `surface_loft.cpp`, `surface_boundary_fill.cpp`, `surface_curvature.cpp`, `surface_group.cpp`, `surface_measure.h`, `surface_quality.cpp`, `surface_round.cpp`, `surface_trim.cpp`, `blend_create.cpp`, `blend_loader.cpp`, `blend_sync.cpp`, `loft_mode.cpp`, `loft_seed.cpp`, `quilt_merge.cpp`, `project_curve.cpp`, `spatial_curve.cpp` | G1/G2 Boundary Blend 放样、真曲面偏移（`PRO_QUILT`）、加厚实体化、曲面裁剪、曲率与品质分析 |
| **钣金与几何选择器** | `base_flange.cpp`, `planar_wall.cpp`, `smt_flange.cpp`, `smt_wall_bend.cpp`, `sheetmetal_candidates.cpp`, `semantic_geom_resolver.cpp`, `geometry.cpp`, `geometry_selectors.cpp`, `edge_nearest.cpp`, `point_probe.cpp`, `assembly_constraints.cpp`, `placement.cpp`, `drawing.cpp` | Selector v2 语义面/边/体解析器、最近边/点探针、装配约束定位与钣金法兰/折弯支持 |
| **基础头与第三方依赖** | `pch.h`, `pch.cpp`, `feat_types_generated.inc`, `third_party/json.hpp` (`nlohmann/json`) | 预编译头、自动生成的 `ProFeatType` 查表与头文件式 JSON 解析库 |

## 编译与代码生成

详细编译前置要求、Visual Studio 2022 配置和常见问题请参见：[docs/building-native.md](../docs/building-native.md)。

```powershell
# 环境体检
pwsh .\tools\build_worker.ps1 -CheckEnv

# 如需根据本机 Creo SDK 重新生成特征类型表
python .\tools\gen_feat_types.py
```
