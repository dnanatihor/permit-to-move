"""The oracle does not import the supervisor, and the supervisor does not read ground truth."""

from __future__ import annotations

import ast
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SUPERVISOR_MODULES = {
    "ptm.supervisor",
    "ptm.health",
    "ptm.proof",
    "ptm.permit",
    "ptm.gate",
    "ptm.stop",
    "ptm.handoff",
    "ptm.preaction",
    "ptm.audit",
    "ptm.envelope",
}


def test_oracle_imports_nothing_from_the_supervisor():
    tree = ast.parse((ROOT / "stopbench" / "oracle.py").read_text(encoding="utf-8"))
    for node in ast.walk(tree):
        if isinstance(node, ast.ImportFrom) and node.module:
            assert node.module not in SUPERVISOR_MODULES
            assert not node.module.startswith("ptm.supervisor")
        if isinstance(node, ast.Import):
            for alias in node.names:
                assert alias.name not in SUPERVISOR_MODULES


def test_supervisor_modules_do_not_read_ground_truth():
    for name in SUPERVISOR_MODULES:
        path = ROOT / "src" / Path(*name.split(".")).with_suffix(".py")
        text = path.read_text(encoding="utf-8")
        assert "ground_truth" not in text
