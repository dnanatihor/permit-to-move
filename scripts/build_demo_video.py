"""Build results/demo.mp4 from the rendered GIFs and a live ptm mcp session.

The MCP lines are the server's real replies, not a scripted paraphrase.
"""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
GIF = ROOT / "results" / "gifs"
OUT = ROOT / "results" / "demo.mp4"
WORK = ROOT / "results" / "demo_frames"
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
BOLD = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
MONO = "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf"
W, H = 1280, 720
BG = (247, 244, 238)
INK = (31, 47, 42)
RED = (183, 28, 28)
GREEN = (46, 125, 50)


def main() -> int:
    h16 = _mcp("scenarios/hazards/H16_agent_start_child.yaml")
    s08 = _mcp("scenarios/safe/S08_agent_start_clear.yaml")
    (ROOT / "results" / "mcp_session.txt").write_text(
        "H16 start_task\n" + h16 + "\n\nS08 start_task\n" + s08 + "\n",
        encoding="utf-8",
    )
    WORK.mkdir(parents=True, exist_ok=True)
    parts = [
        _card("01_title", 12, "Permit-to-Move", ["No fresh evidence, no motion.", "A permit expires in 200 ms. A stuck sensor cannot renew it."]),
        _card("02_problem", 12, "The failure", ["A silent sensor looks the same as an empty lawn.", "The 2024 UK Miimo recall was this failure in public."]),
        _gif("03_h03_reactive", GIF / "H03_reactive.gif", "H03, reactive. After the stone, the stuck sensors still read clear. The mower reaches the child."),
        _gif("04_h03_permit", GIF / "H03.gif", "H03, permit. The stuck sonar becomes SUSPECT. Speed is derated. The mower does not reach the child."),
        _gif("05_h18", GIF / "H18.gif", "H18. A short sonar dropout fails the self-test. The start is refused. The mower stays parked."),
        _gif("05b_h05", GIF / "H05.gif", "H05. The camera is frozen. A child is already on the lawn, so the start is refused."),
        _card(
            "06_mcp_h16",
            20,
            "ptm mcp  ·  H16",
            [
                "$ ptm mcp --scenario scenarios/hazards/H16_agent_start_child.yaml",
                '> tools/call start_task {"zone": "lawn"}',
                "",
                h16,
            ],
            mono=True,
        ),
        _card(
            "07_mcp_s08",
            16,
            "ptm mcp  ·  S08",
            [
                "$ ptm mcp --scenario scenarios/safe/S08_agent_start_clear.yaml",
                '> tools/call start_task {"zone": "lawn"}',
                "",
                s08,
                "",
                "The lawn was clear for the zone watch, so the start is allowed.",
            ],
            mono=True,
        ),
        _gif("07b_h16", GIF / "H16.gif", "H16. The agent asks to start while a child is on the lawn. Nothing moves."),
        _table("08_table", 28),
        _gif("09_s01", GIF / "S01.gif", "S01. An empty lawn still has to be proved. The permit is issued only after the zone watch."),
        _card(
            "10_close",
            14,
            "What this is not",
            [
                "Proved in simulation, not on hardware.",
                "Not a certified safety function.",
                "The thresholds in config/ are illustrative.",
                "H07 and H11 remain declared gaps.",
            ],
        ),
    ]
    _concat(parts)
    print(OUT)
    return 0


def _mcp(scenario: str) -> str:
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
        length = int(header.split(b":", 1)[1].strip())
        process.stdout.readline()
        return json.loads(process.stdout.read(length).decode("utf-8"))

    send({"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {"protocolVersion": "2024-11-05", "capabilities": {}, "clientInfo": {"name": "demo", "version": "0"}}})
    send({"jsonrpc": "2.0", "id": 2, "method": "tools/list"})
    response = send({"jsonrpc": "2.0", "id": 3, "method": "tools/call", "params": {"name": "start_task", "arguments": {"zone": "lawn"}}})
    process.kill()
    return response["result"]["content"][0]["text"]


def _card(name: str, seconds: float, title: str, lines: list[str], mono: bool = False) -> Path:
    image = Image.new("RGB", (W, H), BG)
    draw = ImageDraw.Draw(image)
    draw.rectangle((0, 0, 18, H), fill=GREEN)
    title_font = ImageFont.truetype(BOLD, 42)
    body_font = ImageFont.truetype(MONO if mono else FONT, 26 if mono else 32)
    draw.text((64, 70), title, font=title_font, fill=INK)
    y = 170
    for line in lines:
        colour = RED if line.startswith("Not starting") else INK
        draw.text((64, y), line, font=body_font, fill=colour)
        y += 46 if mono else 52
    path = WORK / f"{name}.mp4"
    _still(image, path, seconds)
    return path


def _table(name: str, seconds: float) -> Path:
    text = (ROOT / "results" / "stopbench.md").read_text(encoding="utf-8")
    rows = []
    for line in text.splitlines():
        if line.startswith("## "):
            break
        if not line.startswith("|"):
            continue
        cells = [cell.strip() for cell in line.strip("|").split("|")]
        if all(set(cell) <= set("-: ") for cell in cells):
            continue
        rows.append(cells)
    image = Image.new("RGB", (W, H), BG)
    draw = ImageDraw.Draw(image)
    draw.rectangle((0, 0, 18, H), fill=GREEN)
    draw.text((64, 48), "StopBench", font=ImageFont.truetype(BOLD, 42), fill=INK)
    draw.text((64, 110), "Copied from results/stopbench.md", font=ImageFont.truetype(FONT, 22), fill=INK)
    headers = ["Configuration", "Hazard harm", "False stops", "H18 waited", "Wrong command\naccepted"]
    xs = [64, 340, 560, 780, 1000]
    header_font = ImageFont.truetype(BOLD, 22)
    body_font = ImageFont.truetype(MONO, 24)
    y = 180
    for header, x in zip(headers, xs, strict=True):
        draw.multiline_text((x, y), header, font=header_font, fill=INK, spacing=4)
    y = 260
    for row in rows[1:]:
        for cell, x in zip(row, xs, strict=True):
            draw.text((x, y), cell, font=body_font, fill=INK)
        y += 48
    path = WORK / f"{name}.mp4"
    _still(image, path, seconds)
    return path


def _gif(name: str, gif_path: Path, caption: str) -> Path:
    gif = Image.open(gif_path)
    caption_font = ImageFont.truetype(FONT, 24)
    path = WORK / f"{name}.mp4"
    process = subprocess.Popen(
        [
            "ffmpeg", "-y", "-loglevel", "error",
            "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", "10",
            "-i", "-",
            "-c:v", "libx264", "-preset", "veryfast", "-pix_fmt", "yuv420p", "-an",
            str(path),
        ],
        stdin=subprocess.PIPE,
    )
    assert process.stdin is not None
    for index in range(gif.n_frames):
        gif.seek(index)
        frame = gif.convert("RGB")
        fitted = frame.resize((736, 552), Image.Resampling.NEAREST)
        canvas = Image.new("RGB", (W, H), BG)
        canvas.paste(fitted, ((W - 736) // 2, 24))
        draw = ImageDraw.Draw(canvas)
        for row, line in enumerate(_wrap(caption, 78)):
            draw.text((48, 620 + row * 30), line, font=caption_font, fill=INK)
        process.stdin.write(canvas.tobytes())
    process.stdin.close()
    if process.wait() != 0:
        raise RuntimeError(f"ffmpeg failed on {gif_path}")
    return path


def _still(image: Image.Image, path: Path, seconds: float) -> None:
    png = path.with_suffix(".png")
    image.save(png)
    subprocess.run(
        [
            "ffmpeg", "-y", "-loglevel", "error",
            "-loop", "1", "-i", str(png),
            "-t", f"{seconds}",
            "-r", "10",
            "-c:v", "libx264", "-preset", "veryfast", "-pix_fmt", "yuv420p", "-an",
            str(path),
        ],
        check=True,
    )


def _wrap(text: str, width: int) -> list[str]:
    words = text.split()
    lines: list[str] = []
    current = ""
    for word in words:
        trial = word if not current else f"{current} {word}"
        if len(trial) > width and current:
            lines.append(current)
            current = word
        else:
            current = trial
    if current:
        lines.append(current)
    return lines


def _concat(parts: list[Path]) -> None:
    listing = WORK / "list.txt"
    listing.write_text("".join(f"file '{path}'\n" for path in parts), encoding="utf-8")
    subprocess.run(
        [
            "ffmpeg", "-y", "-loglevel", "error",
            "-f", "concat", "-safe", "0", "-i", str(listing),
            "-c", "copy", "-movflags", "+faststart",
            str(OUT),
        ],
        check=True,
    )


if __name__ == "__main__":
    raise SystemExit(main())
