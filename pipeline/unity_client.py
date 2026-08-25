"""
Connection to the Unity MCP bridge. Every other file in this pipeline
imports call_tool() from here instead of each having its own copy of
the connection boilerplate.
"""

import asyncio
from mcp import ClientSession
from mcp.client.streamable_http import streamable_http_client

UNITY_MCP_URL = "http://127.0.0.1:8080/mcp"


async def call_tool(tool_name: str, params: dict) -> dict:
    """Sends one tool call to Unity and returns the result."""
    async with streamable_http_client(UNITY_MCP_URL) as (read, write):
        async with ClientSession(read, write) as session:
            await session.initialize()
            result = await session.call_tool(tool_name, params)
            return result


async def call_tools(calls: list[tuple[str, dict]]) -> list:
    """Sends several tool calls in one connection session, in order."""
    results = []
    async with streamable_http_client(UNITY_MCP_URL) as (read, write):
        async with ClientSession(read, write) as session:
            await session.initialize()
            for tool_name, params in calls:
                result = await session.call_tool(tool_name, params)
                results.append(result)
    return results


def run(coro):
    """Convenience wrapper so calling files don't each need asyncio.run()."""
    return asyncio.run(coro)


async def read_resource(uri: str):
    """Reads an MCP resource (e.g. a specific component's field values)."""
    async with streamable_http_client(UNITY_MCP_URL) as (read, write):
        async with ClientSession(read, write) as session:
            await session.initialize()
            result = await session.read_resource(uri)
            return result