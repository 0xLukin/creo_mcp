# 参数化建模 DSL、Selector v2 与 14 大工业宏指南

Creo-MCP 通过离线编译器（`src/creo_v2/compiler/`）将声明式 YAML / JSON 建模意图编译为经过几何预检、防崩保护与工艺硬化的 Creo 原生指令，再原子提交给 `creo_worker.exe`。

---

## 1. 原生参数化操作（40+ 项）

| 分类 | 支持的 `op` | 关键特性 |
|---|---|---|
| **基准与草图** | `datum_plane`, `datum_axis`, `datum_csys`, `datum_point`, `sketch` | 支持 `text` 浮雕文字、`b_spline` 与 `spline`（自动向心参数化精确插值为 Clamped B-Spline）、微米级断点焊接（0.005mm）与自交拦截 |
| **实体与壳体** | `extrude`, `extrude_cut`, `revolve`, `revolve_cut`, `sweep`, `blend`, `hole`, `draft`, `round`/`fillet`, `chamfer`, `shell`, `rib`, `traj_rib` | 拉伸支持 `to_surface`/`to_next`/`through_all` 与拔模角；`draft` 支持分型双向独立拔模；`round` 支持 `variable_radii` 变半径倒圆；`shell` 支持局部变壁厚 `spec_thicknesses` |
| **高阶外观曲面** | `surface_offset`, `surface_thicken`/`thicken`, `solidify`, `surface_loft`/`boundary_blend`, `helical_sweep`, `var_section_sweep`, `replace_surface` | `surface_offset` 产出独立 `PRO_QUILT`；`boundary_blend` 支持 G1/G2 曲率连续与边界条件；复杂曲壳可走「曲面偏移 → 加厚成壳」路线规避抽壳失败 |
| **拆分、镜像与阵列** | `split_body`, `split_bodies`, `remove_body`, `mirror_part`, `mirror_feature`, `pattern` | 支持 `shell_pair_mirror` 对称左右壳坯生成、独立/关联分体并自动装配 |
| **特征管理与精度** | `set_accuracy`, `set_parameter`, `modify_dim`, `suppress`, `resume`, `delete_feature`, `import_geometry` | 原地参数微调（`modify_dim` 对接手板试装反调）、0.001mm 绝对精度控制、STEP/IGES/Parasolid/STL/3MF 导入 |

> **Creo 拉伸拔模角符号提示**：在 Creo `PRO_E_EXT_DRFT_ANG_VAL` 约定下，无论拉伸加料还是切除，`draft_angle < 0`（负值）表示沿方向向内收窄（正向可脱模拔模），正值则向外撑胖形成倒扣。

---

## 2. Selector v2 语义选择器

为彻底摆脱脆弱的裸几何 ID，所有面/边/体引用统一采用 **Selector v2** 语义查询：

```yaml
selector:
  select: face          # face | edge | body | datum | feature
  where:
    feature: "@body_main"
    role: side          # top | bottom | side | inner | outer
    normal: [0, 0, 1]
    tol_mm: 0.05
    tol_deg: 1.0
  cardinality: many     # one | many
```

- 裸 ID 必须附带版本锁 `{id: 42, at_revision: 7}`，一旦版本漂移即离线拒绝并返回 `STALE_REVISION`。
- 开启 `auto_heal=True` 后，若发生 `SELECTOR_NOT_FOUND` 或 `SELECTOR_AMBIGUOUS`，编译器会按轮次渐进放宽公差并重试。

---

## 3. 14 大工业级塑胶与变形玩具宏

全部宏均编译为**真实 3D 参数化特征**（拒绝空壳占位），并由静态契约测试守护：

| 宏名称 | 用途与内置工艺规则 |
|---|---|
| `macro:boss` | 自攻螺丝柱（M1.6~M4.0 标准底孔/外径、火山口减胶槽 `crater_relief`、梯形加强筋 `gussets`、拔模、根圆角与导向倒角） |
| `macro:snap_fit` | 锥形悬臂卡扣（强制选 `pass_through_hole` 或 `lifter` 脱模策略，自动开 3°~5° 穿孔插穿面，校核 ABS 弯曲应变 `<3.5%`） |
| `macro:lip_groove` | 矩形/自定义轮廓止口（径向间隙 0.05~0.10mm、轴向避空 0.15~0.25mm + 整周美工线槽） |
| `macro:rib_network` | 加强筋网格（推荐 0.5~0.6T 筋厚防缩水、H ≤ 3T、拔模与根部圆角） |
| `macro:pin_hole_pair` | 定位销/压筋紧配销孔（3~4 条压筋、导向倒角与 0.3~0.5mm 底部余隙） |
| `macro:mating_half` | 按 `pair_id` 自动生成与公/母端严格匹配的配对半体特征 |
| `macro:hinge_joint` | 铰链关节（支持 `pin_knuckle` / `c_clip` / 360° 旋转 `ball_socket` + 扇环物理限位挡块） |
| `macro:vent_array` | 矩形/环形发声透气孔阵列，自动拦截 `<0.8mm` 模具薄钢料筋宽 |
| `macro:clearance_pocket` | 直接承接 `transform_sequence` 动态碰撞重心，自动切除带 R0.5 过渡的避位凹槽 |
| `macro:panel_line` | 机甲/玩具外观分色刻线，硬守卫剩余壁厚 `≥ 0.7T` |
| `macro:gear` | 参数化渐开线直齿轮（模数/齿数/20°压力角/侧隙 + 中心孔/D 轴防转扁位） |
| `macro:ratchet_joint` | 咔嗒棘轮关节（单/双向棘齿 + POM/ABS 悬臂弹片弯曲应变校核） |
| `macro:dovetail_slider` | 燕尾槽 / T 槽变形滑轨公母配对 + 终点限位止挡与滑动间隙 |
| `macro:magnet_pocket` | 圆片磁铁 / 防转六角螺母嵌槽 + 底部安全残壁守卫 |

---

## 4. 外科手术自愈闭环 (`auto_heal=True`)

在 `creo_model` 执行期间，若 Creo 再生遇到典型几何失败，自愈编译器默认最多自动尝试 3 轮修复（全失败则原子回滚）：

1. **`ROUND_RADIUS_TOO_LARGE`**：按 `0.65× → 0.40×` 二分降级圆角半径并关闭链传播，末轮安全切除爆裂装饰圆角保主实体。
2. **`SHELL_SHARP_CORNER`**：先在 `≥ 0.8mm` 安全线内微调壁厚，次轮自动降级切换为曲面成壳路线 `surface_offset + surface_thicken`。
3. **`SKETCH_CONSTRAINT`**：自动微米焊合缺口并阶梯提升 `geometry_tolerance_mm`（`0.002 → 0.005mm`）。
4. **`SELECTOR_NOT_FOUND / AMBIGUOUS`**：自动放宽 `tol_mm` / `tol_deg` / `bbox` 或切换 `cardinality="many"`。
5. **`DRAFT_FAILED`**：自动递减拔模角（底线 `≥ 0.5°`）或切换 `split_by="neutral"` 分型双向拔模。

完整可运行的壳体 DSL 样例请参考：[examples/plastic-enclosure.yaml](../examples/plastic-enclosure.yaml)。
