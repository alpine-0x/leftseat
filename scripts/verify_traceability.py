#!/usr/bin/env python3
"""Verify LeftSeat DO-178C / DO-333 requirements traceability matrix."""

from __future__ import annotations

import pathlib
import re
import sys

REQUIRED_PREFIXES = ("BUS", "VOT", "LANE", "MVS", "ACT", "GNC")
REQ_ID_RE = re.compile(r"^REQ-(BUS|VOT|LANE|MVS|ACT|GNC)-\d+$")


def strip_backticks(token: str) -> str:
    return token.strip().strip("`").strip()


def split_tokens(cell: str) -> list[str]:
    parts: list[str] = []
    for raw in cell.split(","):
        tok = strip_backticks(raw)
        if tok:
            parts.append(tok)
    return parts


def parse_traceability_rows(md_path: pathlib.Path) -> list[dict[str, str]]:
    if not md_path.is_file():
        raise RuntimeError(f"Missing traceability matrix: {md_path}")

    rows: list[dict[str, str]] = []
    for line_no, raw_line in enumerate(md_path.read_text(encoding="utf-8").splitlines(), start=1):
        line = raw_line.strip()
        if not line.startswith("|"):
            continue
        cells = [c.strip() for c in line.strip("|").split("|")]
        if len(cells) < 6:
            continue
        req_id = strip_backticks(cells[0])
        if not REQ_ID_RE.match(req_id):
            continue
        rows.append(
            {
                "line": str(line_no),
                "req_id": req_id,
                "prefix": req_id.split("-")[1],
                "tier": cells[1].strip(),
                "summary": cells[2].strip(),
                "spec_symbol": cells[3].strip(),
                "formal": cells[4].strip(),
                "tests": cells[5].strip(),
                "raw": line,
            }
        )
    return rows


def discover_cbmc_targets(formal_cmake: pathlib.Path) -> tuple[set[str], bool]:
    if not formal_cmake.is_file():
        return set(), False
    text = formal_cmake.read_text(encoding="utf-8")
    targets: set[str] = set()

    for m in re.finditer(r"\bNAME\s+((?:proof|vacuity)_[A-Za-z0-9_]+)\b", text):
        targets.add(m.group(1))

    has_macro = False
    for m in re.finditer(r"leftseat_add_cbmc_proof\s*\(\s*NAME\s+([A-Za-z0-9_]+)", text):
        base = m.group(1)
        targets.add(f"proof_{base}")
        targets.add(f"vacuity_{base}")
        has_macro = True

    has_vacuity_mode = has_macro or any(t.startswith("vacuity_") for t in targets)
    return targets, has_vacuity_mode


def discover_z3_theorems(z3_cpp: pathlib.Path) -> set[str]:
    if not z3_cpp.is_file():
        return set()
    text = z3_cpp.read_text(encoding="utf-8")
    theorems: set[str] = set()
    for m in re.finditer(r"\bTheorem\s+(\d+[a-z]?)\b", text):
        tok = f"Theorem {m.group(1)}"
        theorems.add(tok)
        # Also record base number (e.g., "Theorem 1" when "Theorem 1a" exists)
        base_num = re.match(r"^(\d+)", m.group(1))
        if base_num:
            theorems.add(f"Theorem {base_num.group(1)}")
    return theorems


def discover_tests(tests_dir: pathlib.Path) -> set[str]:
    discovered: set[str] = set()
    if not tests_dir.is_dir():
        return discovered

    for path in tests_dir.rglob("*"):
        if not path.is_file():
            continue
        if path.suffix in (".cpp", ".cc", ".c", ".hpp", ".h"):
            content = path.read_text(encoding="utf-8", errors="replace")
            for m in re.finditer(r"\bLS_TEST\s*\(\s*([A-Za-z0-9_]+)\s*\)", content):
                discovered.add(m.group(1))
        elif path.name == "CMakeLists.txt":
            content = path.read_text(encoding="utf-8", errors="replace")
            for m in re.finditer(r"\badd_test\s*\(\s*NAME\s+([A-Za-z0-9_]+)", content):
                discovered.add(m.group(1))
            for m in re.finditer(
                r"\bleftseat_add_(?:unit|checkride)_test\s*\(\s*([A-Za-z0-9_]+)", content
            ):
                discovered.add(m.group(1))
    return discovered


def discover_dal_a_sources(repo_root: pathlib.Path) -> list[pathlib.Path]:
    sources: list[pathlib.Path] = []
    for sub in ("cpp/src/bus", "cpp/src/fcc"):
        d = repo_root / sub
        if d.is_dir():
            sources.extend(sorted(d.glob("*.c")))
    return sources


def main() -> int:
    repo_root = pathlib.Path(__file__).resolve().parent.parent
    md_path = repo_root / "formal" / "REQUIREMENTS_TRACEABILITY.md"
    formal_cmake = repo_root / "formal" / "CMakeLists.txt"
    z3_cpp = repo_root / "formal" / "z3" / "verify_z3_theorems.cpp"
    tests_dir = repo_root / "cpp" / "tests"

    errors: list[str] = []

    try:
        rows = parse_traceability_rows(md_path)
    except RuntimeError as exc:
        print(f"[FAIL] {exc}", file=sys.stderr)
        return 1

    if not rows:
        print(f"[FAIL] No REQ-* rows found in {md_path}", file=sys.stderr)
        return 1

    seen_ids: set[str] = set()
    prefix_counts: dict[str, int] = {p: 0 for p in REQUIRED_PREFIXES}

    cbmc_targets, has_vacuity_mode = discover_cbmc_targets(formal_cmake)
    z3_theorems = discover_z3_theorems(z3_cpp)
    known_tests = discover_tests(tests_dir)
    dal_a_sources = discover_dal_a_sources(repo_root)

    for row in rows:
        rid = row["req_id"]
        if rid in seen_ids:
            errors.append(f"Duplicate Req ID {rid} (line {row['line']})")
        seen_ids.add(rid)
        prefix_counts[row["prefix"]] = prefix_counts.get(row["prefix"], 0) + 1

        if not row["spec_symbol"] or row["spec_symbol"] == "-":
            errors.append(f"{rid}: empty Spec Constant / Source Symbol column")
        if not row["formal"] or row["formal"] == "-":
            errors.append(f"{rid}: empty Formal Artifact column")
        if not row["tests"] or row["tests"] == "-":
            errors.append(f"{rid}: empty Verification Test ID column")

        # Validate Formal Artifact column
        formal_cell = row["formal"]
        is_rationale = formal_cell.startswith("Rationale:")
        if not is_rationale:
            for tok in split_tokens(formal_cell):
                if tok.startswith("proof_"):
                    if tok not in cbmc_targets:
                        errors.append(f"{rid}: CBMC target '{tok}' not found in {formal_cmake}")
                    if has_vacuity_mode:
                        vac_tok = "vacuity_" + tok[len("proof_") :]
                        if vac_tok not in cbmc_targets:
                            errors.append(
                                f"{rid}: paired vacuity target '{vac_tok}' for '{tok}' not found in {formal_cmake}"
                            )
                elif tok.startswith("vacuity_"):
                    if tok not in cbmc_targets:
                        errors.append(f"{rid}: CBMC vacuity target '{tok}' not found in {formal_cmake}")
                elif tok.startswith("Theorem "):
                    # Support shorthand like "Theorem 1a/1b" or "Theorem 3a/3b"
                    thm_body = tok[len("Theorem ") :].strip()
                    sub_ids = [s.strip() for s in thm_body.split("/") if s.strip()]
                    for sub in sub_ids:
                        full_thm = f"Theorem {sub}"
                        if full_thm not in z3_theorems:
                            errors.append(
                                f"{rid}: Z3 theorem '{full_thm}' not found in {z3_cpp}"
                            )
                else:
                    errors.append(
                        f"{rid}: unrecognized formal artifact token '{tok}' (expected proof_*, vacuity_*, Theorem <N>, or Rationale: ...)"
                    )

        # Validate Verification Test ID column
        for tok in split_tokens(row["tests"]):
            if tok not in known_tests:
                errors.append(
                    f"{rid}: Verification Test ID '{tok}' not found in LS_TEST(...) or CTest targets under {tests_dir}"
                )

    for p in REQUIRED_PREFIXES:
        if prefix_counts.get(p, 0) < 1:
            errors.append(f"Missing requirement coverage for family REQ-{p}-*")

    # Ensure zero orphaned DAL-A C11 source files
    all_rows_text = "\n".join(r["raw"] for r in rows)
    for src in dal_a_sources:
        rel = src.relative_to(repo_root).as_posix()
        if src.name not in all_rows_text and rel not in all_rows_text:
            errors.append(f"Orphaned DAL-A source file '{rel}' is not referenced in {md_path}")

    if errors:
        print("[FAIL] Requirements traceability verification failed:", file=sys.stderr)
        for err in errors:
            print(f"  - {err}", file=sys.stderr)
        return 1

    print(
        f"[PASS] Verified {len(rows)} requirements across {len(REQUIRED_PREFIXES)} families, "
        f"{len(dal_a_sources)} DAL-A C11 modules, {len(cbmc_targets)} CBMC targets, "
        f"{len(z3_theorems)} Z3 theorems, and {len(known_tests)} tests."
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
