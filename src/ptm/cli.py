"""Command line entry point. Subcommands grow with later build steps."""

from __future__ import annotations

import argparse
import sys


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="ptm")
    parser.add_argument("command", nargs="?", default="help")
    parser.add_argument("rest", nargs=argparse.REMAINDER)
    args = parser.parse_args(argv)
    if args.command in {"help", "-h", "--help"}:
        parser.print_help()
        return 0
    print(f"ptm: command {args.command!r} is not available yet", file=sys.stderr)
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
