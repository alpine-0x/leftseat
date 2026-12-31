"""Architectural invariant test: Zero-Cheat Hardware Boundary.

Verifies via static AST inspection that NO module under `leftseat/pilot/`
ever imports `leftseat.sim`, `jsbsim`, or references `SimTruthState`.
"""

from __future__ import annotations

import ast
from pathlib import Path

PILOT_ROOT = Path(__file__).resolve().parents[2] / "src" / "leftseat" / "pilot"
FORBIDDEN_MODULE_PREFIXES = (
    "leftseat.sim",
    "jsbsim",
)
FORBIDDEN_IDENTIFIERS = {
    "SimTruthState",
    "FaultConfig",
    "EnvironmentState",
    "TrafficAircraft",
    "TrafficManager",
    "AtcEngine",
}


def test_pilot_stack_never_imports_sim_or_ground_truth() -> None:
    py_files = sorted(PILOT_ROOT.rglob("*.py"))
    assert py_files, f"No python files found under {PILOT_ROOT}"

    violations: list[str] = []
    for path in py_files:
        tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    if alias.name.startswith(FORBIDDEN_MODULE_PREFIXES):
                        violations.append(f"{path.name}: import {alias.name}")
            elif isinstance(node, ast.ImportFrom):
                mod = node.module or ""
                if mod.startswith(FORBIDDEN_MODULE_PREFIXES):
                    violations.append(f"{path.name}: from {mod} import ...")
                for alias in node.names:
                    if alias.name in FORBIDDEN_IDENTIFIERS:
                        violations.append(f"{path.name}: imported forbidden {alias.name}")
            elif isinstance(node, ast.Name) and node.id in FORBIDDEN_IDENTIFIERS:
                violations.append(f"{path.name}: references forbidden {node.id}")

    assert not violations, "Zero-cheat boundary violations:\n" + "\n".join(violations)
