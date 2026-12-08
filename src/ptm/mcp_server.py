"""SDK-free MCP server. JSON-RPC over stdio, Content-Length framing."""

from __future__ import annotations

import json
import sys

from ptm import __version__
from ptm.agent_api import AgentSession
from ptm.config import load_shipped_scenario

PROTOCOL = "2024-11-05"


def serve(scenario_path: str) -> int:
    session = AgentSession(load_shipped_scenario(scenario_path))
    while True:
        message = _read_message()
        if message is None:
            return 0
        response = _handle(session, message)
        if response is not None:
            _write_message(response)


def _handle(session: AgentSession, message: dict) -> dict | None:
    method = message.get("method")
    msg_id = message.get("id")
    if method == "notifications/initialized" or msg_id is None and method and method.startswith("notifications/"):
        return None
    if method == "initialize":
        return _result(
            msg_id,
            {
                "protocolVersion": PROTOCOL,
                "capabilities": {"tools": {}},
                "serverInfo": {"name": "ptm", "version": __version__},
            },
        )
    if method == "tools/list":
        return _result(msg_id, {"tools": _tools()})
    if method == "ping":
        return _result(msg_id, {})
    if method == "tools/call":
        params = message.get("params") or {}
        name = params.get("name")
        arguments = params.get("arguments") or {}
        payload = _call(session, name, arguments)
        text = payload.get("reason") or ("Accepted." if payload.get("ok") else "Refused.")
        if payload.get("ok") and name == "status":
            text = json.dumps(payload)
        return _result(
            msg_id,
            {"content": [{"type": "text", "text": text}], "isError": not payload.get("ok", False), "structured": payload},
        )
    return {
        "jsonrpc": "2.0",
        "id": msg_id,
        "error": {"code": -32601, "message": f"unknown method {method}"},
    }


def _call(session: AgentSession, name: str, arguments: dict) -> dict:
    if name == "start_task":
        return session.start_task(str(arguments.get("zone", "lawn")))
    if name == "pause":
        return session.pause()
    if name == "resume":
        return session.resume()
    if name == "go_home":
        return session.go_home()
    if name == "status":
        return session.status()
    return {"ok": False, "reason": f"Unknown tool {name}."}


def _tools() -> list[dict]:
    zone = {
        "type": "object",
        "properties": {"zone": {"type": "string", "description": "Zone name, usually lawn"}},
        "required": ["zone"],
    }
    empty = {"type": "object", "properties": {}}
    return [
        {"name": "start_task", "description": "Start the device in a zone if the pre-action checks pass.", "inputSchema": zone},
        {"name": "pause", "description": "Pause the task.", "inputSchema": empty},
        {"name": "resume", "description": "Resume after a person acknowledges and the self-test passes.", "inputSchema": empty},
        {"name": "go_home", "description": "Send the device home if the checks pass.", "inputSchema": empty},
        {"name": "status", "description": "Report the permit, handoff and speed.", "inputSchema": empty},
    ]


def _result(msg_id, result: dict) -> dict:
    return {"jsonrpc": "2.0", "id": msg_id, "result": result}


def _read_message() -> dict | None:
    header = sys.stdin.buffer.readline()
    if not header:
        return None
    if header.lower().startswith(b"content-length:"):
        length = int(header.split(b":", 1)[1].strip())
        while True:
            line = sys.stdin.buffer.readline()
            if line in (b"\r\n", b"\n", b""):
                break
        body = sys.stdin.buffer.read(length)
        return json.loads(body.decode("utf-8"))
    # Newline-delimited JSON, used by the unit test as well as the framed form.
    try:
        return json.loads(header.decode("utf-8"))
    except json.JSONDecodeError:
        return None


def _write_message(payload: dict) -> None:
    body = json.dumps(payload).encode("utf-8")
    sys.stdout.buffer.write(f"Content-Length: {len(body)}\r\n\r\n".encode("ascii"))
    sys.stdout.buffer.write(body)
    sys.stdout.buffer.flush()
