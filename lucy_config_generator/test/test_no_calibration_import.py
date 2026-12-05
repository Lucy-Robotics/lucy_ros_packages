# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

import ast
from pathlib import Path

PACKAGE = Path(__file__).resolve().parent.parent / "lucy_config_generator"
FORBIDDEN = ("lucy_calibration", "lucy_config_pipeline")


def _is_forbidden(name: str) -> bool:
    return any(name == f or name.startswith(f + ".") for f in FORBIDDEN)


def _imports_forbidden(tree: ast.AST) -> bool:
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            if any(_is_forbidden(a.name) for a in node.names):
                return True
        elif isinstance(node, ast.ImportFrom) and node.level == 0:
            module = node.module or ""
            if _is_forbidden(module):
                return True
    return False


def test_generator_imports_neither_lucy_calibration_nor_lucy_config_pipeline():
    offenders = [
        str(path.relative_to(PACKAGE))
        for path in sorted(PACKAGE.rglob("*.py"))
        if _imports_forbidden(ast.parse(path.read_text(encoding="utf-8")))
    ]
    assert offenders == []


def test_generator_has_no_calibration_subpackage():
    assert not (PACKAGE / "calibration").exists()


def test_generator_source_never_mentions_lucy_calibration():
    offenders = [
        str(path.relative_to(PACKAGE))
        for path in sorted(PACKAGE.rglob("*.py"))
        if "lucy_calibration" in path.read_text(encoding="utf-8")
    ]
    assert offenders == []
