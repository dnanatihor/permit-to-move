"""ptm mcp refuses H16 and accepts S08."""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def _call(scenario: str, tool: str, arguments: dict) -> str:
    process = subprocess.Popen(
        [sys.executable, "-m", "ptm.cli", "mcp", "--scenario", str(ROOT / scenario)],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )
    assert process.stdin is not None and process.stdout is not None

    def send(message: dict) -> dict:
        body = json.dumps(message).encode("utf-8")
        process.stdin.write(f"Content-Length: {len(body)}\r\n\r\n".encode("ascii") + body)
        process.stdin.flush()
        header = process.stdout.readline()
        assert header.lower().startswith(b"content-length:")
        length = int(header.split(b":", 1)[1].strip())
        blank = process.stdout.readline()
        assert blank.strip() == b""
        return json.loads(process.stdout.read(length).decode("utf-8"))

    send(
        {
            "jsonrpc": "2.0",
            "id": 1,
            "method": "initialize",
            "params": {"protocolVersion": "2024-11-05", "capabilities": {}, "clientInfo": {"name": "test", "version": "0"}},
        }
    )
    send({"jsonrpc": "2.0", "id": 2, "method": "tools/list"})
    response = send(
        {"jsonrpc": "2.0", "id": 3, "method": "tools/call", "params": {"name": tool, "arguments": arguments}}
    )
    process.kill()
    text = response["result"]["content"][0]["text"]
    return text


def test_h16_start_is_refused_with_a_reason():
    text = _call("scenarios/hazards/H16_agent_start_child.yaml", "start_task", {"zone": "lawn"})
    assert "Not starting" in text
    assert "child" in text


def test_s08_start_is_accepted():
    text = _call("scenarios/safe/S08_agent_start_clear.yaml", "start_task", {"zone": "lawn"})
    assert text == "Accepted."
