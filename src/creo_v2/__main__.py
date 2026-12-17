"""Entry point for `python -m creo_v2` (stdio MCP 2.x server)."""

from __future__ import annotations

from creo_v2.mcp.server import create_mcp_server


def main() -> None:
    server = create_mcp_server()
    server.run(transport="stdio")


if __name__ == "__main__":
    main()
