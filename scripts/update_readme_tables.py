#!/usr/bin/env python3
"""Copies results/<name>.md into README.md between <!-- BEGIN name --> / <!-- END name --> markers,
so README tables are always the files written by scripts/evaluate.py."""

from __future__ import annotations

import os
import re
import sys

ROOT = os.path.join(os.path.dirname(__file__), "..")


def fill(readme: str, results_dir: str) -> str:
    def repl(m: re.Match) -> str:
        name = m.group(1)
        with open(os.path.join(results_dir, f"{name}.md")) as f:
            body = f.read().strip()
        return f"<!-- BEGIN {name} -->\n{body}\n<!-- END {name} -->"

    return re.sub(r"<!-- BEGIN (\S+) -->.*?<!-- END \1 -->", repl, readme, flags=re.S)


def main() -> int:
    path = os.path.join(ROOT, "README.md")
    with open(path) as f:
        text = f.read()
    new = fill(text, os.path.join(ROOT, "results"))
    with open(path, "w") as f:
        f.write(new)
    print("README tables", "updated" if new != text else "unchanged")
    return 0


if __name__ == "__main__":
    sys.exit(main())
