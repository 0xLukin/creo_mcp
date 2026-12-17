# 更新日志 (Changelog)

本项目遵循 [Keep a Changelog](https://keepachangelog.com/zh-CN/1.1.0/) 规范与 [语义化版本 (SemVer)](https://semver.org/lang/zh-CN/)。

## [2.0.0] - 2026-12-17

### 新增 (Added)
- **Creo-MCP v2 独立开源发布**：基于 5 层单向 Clean Architecture（`domain → compiler / ports → application → adapters / mcp`）重构，内置 AST 依赖反转与零循环导入门禁。
- **11 + 1 个生产级 MCP 工具与 2 个按需资源**：覆盖会话管理、零落盘检视、六视图/剖面/定量 Diff 渲染、原子建模事务与自愈、多级装配与变形运动学、注塑 DFM 审计与热力图、零 Creo 逆向工程、八合一模具厂交付包、异步任务追踪与锁恢复。
- **参数化 YAML/JSON DSL 编译器**：支持 40+ 原生 Creo 特征、Centripetal Clamped B-Spline 精确插值拟合、微米级草图端点焊接/自交预检，以及 **14 个工业级塑胶与变形玩具宏**（螺丝柱、穿孔卡扣、止口美工线、加强筋网、压筋销孔、铰链、透气孔、避位槽、刻线、渐开线齿轮、棘轮关节、燕尾滑轨、磁铁嵌槽等）。
- **开源工程治理与中文文档体系**：新增完整中文 `README.md`、`docs/` 深度参考手册（架构设计、MCP 工具参考、DSL 与工业宏指南、原生 C++ 编译指南）、`examples/` 实战配置与建模示例、`CONTRIBUTING.md`、`SECURITY.md` 与 GitHub Issue/PR 模板。

### 修复 (Fixed)
- 统一版本真相源至 `creo_v2.__version__`，移除根目录散落的 `version.py` 及其对 Python 顶级命名空间的污染。
- 修复 `pyproject.toml` 中 `pytest.pythonpath` 缺失项目根目录导致的测试收集失败问题，并补充 `tests/conftest.py`。
- 修复 `tests/v2/test_session_erase_force.py` 的 Ruff `I001` 导入排序告警。
- 补齐 `dsl_parser.py` Clamped B-Spline 拟合、实体规范化与高阶 op 校验单元测试，离线测试覆盖率稳定达到 **≥ 90%** 门禁。

### 移除 (Removed)
- 清理独立开源迁移前依赖旧 v1 包的 10 个根目录遗留测试文件。
