#!/usr/bin/env python3
"""Enforce DAL-A (MC/DC) and DAL-B/C coverage gates on llvm-cov-19 export JSON."""

from __future__ import annotations

import json
import os
import sys
from pathlib import Path


def norm_path(p: str) -> str:
    return os.path.normpath(p).replace("\\", "/")


def is_dal_a_file(rel: str) -> bool:
    return ("/cpp/src/bus/" in rel or rel.startswith("cpp/src/bus/") or
            "/cpp/src/fcc/" in rel or rel.startswith("cpp/src/fcc/"))


def is_dal_bc_file(rel: str) -> bool:
    if "/cpp/src/chart/" in rel or rel.startswith("cpp/src/chart/"):
        return True
    if "/cpp/src/pilot/control/" in rel or rel.startswith("cpp/src/pilot/control/"):
        return True
    if rel.endswith("/cpp/src/pilot/estimator.cpp") or rel == "cpp/src/pilot/estimator.cpp":
        return True
    if rel.endswith("/cpp/src/pilot/planner.cpp") or rel == "cpp/src/pilot/planner.cpp":
        return True
    return False


def pct(covered: int, count: int) -> float:
    if count <= 0:
        return 100.0
    return 100.0 * covered / count


def aggregate_files(files: list[dict], predicate) -> tuple[list[str], dict[str, tuple[int, int]]]:
    matched: list[str] = []
    totals: dict[str, list[int]] = {
        "functions": [0, 0],
        "lines": [0, 0],
        "branches": [0, 0],
        "mcdc": [0, 0],
    }
    for entry in files:
        fn = norm_path(entry.get("filename", ""))
        if not predicate(fn):
            continue
        matched.append(fn)
        summary = entry.get("summary", {})
        for key in totals:
            metric = summary.get(key)
            if isinstance(metric, dict):
                totals[key][0] += int(metric.get("covered", 0))
                totals[key][1] += int(metric.get("count", 0))
    return matched, {k: (v[0], v[1]) for k, v in totals.items()}


def main() -> int:
    if len(sys.argv) != 2:
        print(f"Usage: {sys.argv[0]} <coverage_mcdc.json>", file=sys.stderr)
        return 2

    report_path = Path(sys.argv[1])
    if not report_path.is_file():
        print(f"ERROR: Coverage JSON not found: {report_path}", file=sys.stderr)
        return 1

    with report_path.open("r", encoding="utf-8") as fh:
        payload = json.load(fh)

    data = payload.get("data", [])
    if not data:
        print("ERROR: Empty llvm-cov export JSON data", file=sys.stderr)
        return 1

    files = data[0].get("files", [])

    dal_a_files, dal_a = aggregate_files(files, is_dal_a_file)
    dal_bc_files, dal_bc = aggregate_files(files, is_dal_bc_file)

    failures: list[str] = []

    if not dal_a_files:
        failures.append("No DAL-A source files found in coverage report (cpp/src/bus/, cpp/src/fcc/)")
    if not dal_bc_files:
        failures.append("No DAL-B/C source files found in coverage report (cpp/src/chart/, cpp/src/pilot/GNC)")

    a_fn_cov, a_fn_cnt = dal_a["functions"]
    a_ln_cov, a_ln_cnt = dal_a["lines"]
    a_br_cov, a_br_cnt = dal_a["branches"]
    a_mc_cov, a_mc_cnt = dal_a["mcdc"]

    a_fn_pct = pct(a_fn_cov, a_fn_cnt)
    a_ln_pct = pct(a_ln_cov, a_ln_cnt)
    a_br_pct = pct(a_br_cov, a_br_cnt)
    a_mc_pct = pct(a_mc_cov, a_mc_cnt)

    print(f"DAL-A ({len(dal_a_files)} files):")
    print(f"  Functions: {a_fn_cov}/{a_fn_cnt} ({a_fn_pct:.2f}%) [gate == 100.00%]")
    print(f"  Lines:     {a_ln_cov}/{a_ln_cnt} ({a_ln_pct:.2f}%) [gate >= 99.00%]")
    print(f"  Branches:  {a_br_cov}/{a_br_cnt} ({a_br_pct:.2f}%) [gate >= 98.00%]")
    print(f"  MC/DC:     {a_mc_cov}/{a_mc_cnt} ({a_mc_pct:.2f}%) [gate >= 95.00%]")

    if a_fn_cnt == 0 or a_fn_cov != a_fn_cnt:
        failures.append(f"DAL-A function coverage {a_fn_pct:.2f}% < 100.00%")
    if a_ln_pct < 99.0:
        failures.append(f"DAL-A line coverage {a_ln_pct:.2f}% < 99.00%")
    if a_br_pct < 98.0:
        failures.append(f"DAL-A branch coverage {a_br_pct:.2f}% < 98.00%")
    if a_mc_cnt == 0 or a_mc_pct < 95.0:
        failures.append(f"DAL-A MC/DC coverage {a_mc_pct:.2f}% ({a_mc_cov}/{a_mc_cnt}) < 95.00%")

    bc_ln_cov, bc_ln_cnt = dal_bc["lines"]
    bc_br_cov, bc_br_cnt = dal_bc["branches"]
    bc_ln_pct = pct(bc_ln_cov, bc_ln_cnt)
    bc_br_pct = pct(bc_br_cov, bc_br_cnt)

    print(f"DAL-B/C ({len(dal_bc_files)} files):")
    print(f"  Lines:     {bc_ln_cov}/{bc_ln_cnt} ({bc_ln_pct:.2f}%) [gate >= 85.00%]")
    print(f"  Branches:  {bc_br_cov}/{bc_br_cnt} ({bc_br_pct:.2f}%) [gate >= 80.00%]")

    if bc_ln_cnt == 0 or bc_ln_pct < 85.0:
        failures.append(f"DAL-B/C line coverage {bc_ln_pct:.2f}% < 85.00%")
    if bc_br_cnt == 0 or bc_br_pct < 80.0:
        failures.append(f"DAL-B/C branch coverage {bc_br_pct:.2f}% < 80.00%")

    if failures:
        print("\nCOVERAGE GATE FAILED:", file=sys.stderr)
        for msg in failures:
            print(f"  - {msg}", file=sys.stderr)
        return 1

    print("\nALL COVERAGE GATES PASSED.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
