# 贡献指南 (Contributing Guide)

欢迎参与 **Creo-MCP** 的建设！为了保证这个工业级 CAD MCP 引擎的长期可维护性与零回归质量，提交 PR 前请务必了解以下架构红线与开发规范。

## 1. 架构铁律（CI 自动强制校验）

本项目 Python 层严格遵循 **5 层单向 Clean Architecture (DIP)**，所有约束均由 `tests/v2/test_architecture_dip.py` 通过 AST 静态解析在 CI 中硬门禁执行：

```text
L5: mcp/ (MCP Server & Composition Root)
        │
L4: application/ (业务编排与事务服务)     adapters/ (Win32 Pipe / Workspace / Reverse Ext)
        │                                     │
L3: ports/ (抽象端口协议) ◄────────────────────┘
        │
L2: compiler/ (DSL 解析、预检、宏展开与自愈)
        │
L1: domain/ (纯领域模型、DFM 规则、公差表、错误码)
```

- **单向依赖**：`application/` 严禁直接 `import adapters.*`；所有适配器仅允许在组合根 `src/creo_v2/mcp/bootstrap.py` 中注入。
- **零循环导入**：`src/creo_v2/` 内不允许出现任何模块级循环引用。
- **Domain 零 I/O 纯净度**：`src/creo_v2/domain/` 禁止导入 `os`、`subprocess`、`socket`、`shutil`、`urllib`、`http`、`ctypes`、`tempfile` 等 I/O 模块，且不得硬编码模型供应商名称。
- **DSL ↔ C++ 静态契约**：在 `dsl_parser.KNOWN_OPS` 中新增任意非宏操作时，必须在 `native/v2_exec.cpp` 或 `native/generic_dispatch.cpp` 中存在真实分发实现（由 `tests/v2/test_dsl_cpp_contract.py` 强制校验，杜绝“假绿”）。

## 2. 本地开发环境配置

离线单测与静态检查**无需安装 PTC Creo 或许可证**，任何 Windows 10/11（或仅跑纯逻辑检查）环境均可开发：

```powershell
git clone https://github.com/0xLukin/creo_mcp.git
cd creo_mcp
python -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -e ".[re,dev]"
```

## 3. 提交前必须通过的三道门禁

本地运行以下命令并确保全部 0 报错（与 `.github/workflows/ci.yml` 完全一致）：

```powershell
# 1. 代码风格与导入排序检查
ruff check src/creo_v2 tests

# 2. 严格静态类型检查（零忽略报错）
mypy --strict src/creo_v2

# 3. 离线全量单测 + 架构/契约门禁 + 90% 覆盖率红线
pytest tests/v2 --cov=creo_v2 --cov-fail-under=90
```

## 4. 代码与提交规范

- **Python**：遵循 `pyproject.toml` 中的 Ruff 规则（行宽 100、双引号、LF 换行）和 `mypy --strict`。
- **C++ (`native/`)**：遵循仓库根目录 `.clang-format` 格式化配置。
- **Commit 信息**：推荐使用 Conventional Commits（`feat:`、`fix:`、`refactor:`、`docs:`、`test:`、`chore:`）。
- **版本更新**：唯一版本真相源位于 `src/creo_v2/__init__.py` 的 `__version__`，发布新版本时同步更新 `CHANGELOG.md`。
- **敏感数据红线**：切勿提交本机 `config.json`、商业 CAD 源文件（`.prt`/`.asm`/`.stp`/`.stl`）或任何许可证/API 密钥。
