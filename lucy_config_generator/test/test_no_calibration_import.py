# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

import ast
from pathlib import Path

PACKAGE = Path(__file__).resolve().parent.parent / "lucy_config_generator"
CALIBRATION = "lucy_config_generator.calibration"


def _imports_calibration(tree: ast.AST) -> bool:
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            if any(
                a.name == CALIBRATION or a.name.startswith(CALIBRATION + ".")
                for a in node.names
            ):
                return True
        elif isinstance(node, ast.ImportFrom):
            module = node.module or ""
            if node.level == 0 and (
                module == CALIBRATION or module.startswith(CALIBRATION + ".")
            ):
                return True
            if node.level > 0 and (
                module == "calibration" or module.startswith("calibration.")
            ):
                return True
            if node.level > 0 and not module:
                if any(a.name == "calibration" for a in node.names):
                    return True
            if node.level == 0 and module == "lucy_config_generator":
                if any(a.name == "calibration" for a in node.names):
                    return True
    return False


def test_generator_core_never_imports_calibration():
    offenders = [
        str(path.relative_to(PACKAGE))
        for path in sorted(PACKAGE.rglob("*.py"))
        if "calibration" not in path.relative_to(PACKAGE).parts[:-1]
        and _imports_calibration(ast.parse(path.read_text(encoding="utf-8")))
    ]
    assert offenders == []
