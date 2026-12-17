# 安全策略 (Security Policy)

## 支持的版本

| 版本 | 安全更新支持 |
| --- | --- |
| `2.x` (`main`) | ✅ 持续维护 |
| `< 2.0` | ❌ 已停止维护 |

## 安全边界与隐私设计

- **纯本地运行**：`creo_v2` MCP 服务端与原生 `creo_worker.exe` 仅通过本机 Windows 命名管道（`\\.\pipe\creo_mcp_worker_<digest>`）通信，不会向任何外部服务器上传您的 CAD 模型、装配体、工程图或 Pro/TOOLKIT 许可证信息。
- **可选云端媒体扩展**：仅当您主动安装 `.[media-api]` 扩展并显式配置外部多模态 API Key 调用 `creo_reverse(mode="video_ingest")` 时，才会产生出站请求；默认工作流完全离线。
- **开发透传工具默认关闭**：`creo_toolkit_raw` 仅在显式设置 `CREO_MCP_DEV=1` 时才会暴露，生产环境默认禁用，防止任意原生命令注入。
- **路径与写锁保护**：所有写入事务具备乐观版本锁（`expected_revision`）、幂等键（`idempotency_key`）及 `UNKNOWN_OUTCOME` 写锁机制，避免模型静默覆盖或损坏。

## 漏洞报告方式

如果您发现安全漏洞（例如路径穿越、命令注入、命名管道提权或异常凭据泄露），**请勿直接提交公开 Issue**，建议通过以下方式私下反馈：

1. 在 GitHub 仓库的 **Security → Advisories → Report a vulnerability** 提交私密安全报告；
2. 报告中请尽量附带复现步骤、影响范围及环境版本（OS / Python / Creo 版本）。

我们会在收到报告后尽快确认并发布修复补丁。
