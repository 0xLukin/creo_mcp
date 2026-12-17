## 变更概述

<!-- 简述本次 PR 解决的问题、新增能力或重构范围 -->

## 关联条目

- 关联 Issue / 需求：`#`

## 变更类型

- [ ] 新特性 (`feat`)
- [ ] 问题修复 (`fix`)
- [ ] 架构重构 / 工程优化 (`refactor` / `chore`)
- [ ] 文档与示例 (`docs`)
- [ ] 测试补齐 (`test`)

## 验证记录

请在本地完成以下全部门禁校验并勾选：

- [ ] `ruff check src/creo_v2 tests`（0 报错）
- [ ] `mypy --strict src/creo_v2`（0 报错）
- [ ] `pytest tests/v2 --cov=creo_v2 --cov-fail-under=90`（全绿且覆盖率 ≥ 90%，含 AST DIP 架构门禁与 DSL↔C++ 契约测试）
- [ ] 如涉及版本发布，已同步更新 `src/creo_v2/__init__.py`（`__version__`）与 `CHANGELOG.md`
- [ ] 如涉及 `native/` 原生 C++ 改动，已说明实机 Creo 12.x 验证情况或未测范围
