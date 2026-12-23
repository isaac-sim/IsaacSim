# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""Check concrete script import/path defects without executing the target."""
from __future__ import annotations

import ast
import re
import sys
from pathlib import Path


def check_source(source: str) -> list[str]:
    """Return deprecated imports and hardcoded home paths in executable syntax.

    Args:
        source: Python source text.

    Returns:
        Line-numbered defects, or an empty list.
    """
    issues = []
    for node in ast.walk(ast.parse(source)):
        modules = []
        if isinstance(node, ast.Import):
            modules = [alias.name for alias in node.names]
        elif isinstance(node, ast.ImportFrom):
            modules = [node.module or ""]
        for module in modules:
            if module == "omni.isaac" or module.startswith("omni.isaac."):
                issues.append(f"line {node.lineno}: deprecated import {module}")
        if isinstance(node, ast.Constant) and isinstance(node.value, str):
            if re.search(r"(?:/(?:home|Users)/[^/]+/|[A-Za-z]:\\Users\\)", node.value):
                issues.append(f"line {node.lineno}: hardcoded user-specific path")
    return issues


if __name__ == "__main__":
    findings = check_source(Path(sys.argv[1]).read_text())
    print("\n".join(findings) if findings else "AST import/path checks passed")
    raise SystemExit(bool(findings))
