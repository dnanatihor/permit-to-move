"""Benchmark entry point. The full harness replaces this stub in step 7."""

from __future__ import annotations

import argparse


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="stopbench.run")
    parser.add_argument("--out", default="results")
    parser.parse_args(argv)
    print("stopbench: harness is not built yet")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
