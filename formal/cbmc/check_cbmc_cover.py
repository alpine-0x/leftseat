#!/usr/bin/env python3
"""Run CBMC (proof or --cover vacuity check), optionally partitioned by PROOF_SCENARIO."""

from __future__ import annotations

import argparse
import re
import subprocess
import sys
import time

COVER_SUMMARY_RE = re.compile(r"\*\*\s+(\d+)\s+of\s+(\d+)\s+covered\b")


def run_once(cbmc_bin: str, args: list[str]) -> tuple[int, str, float]:
    t0 = time.monotonic()
    proc = subprocess.run([cbmc_bin, *args], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    dt = time.monotonic() - t0
    if proc.stdout:
        sys.stdout.write(proc.stdout)
    return proc.returncode, proc.stdout or "", dt


def main() -> int:
    parser = argparse.ArgumentParser(description="Run CBMC proof or verify 100% __CPROVER_cover goal satisfaction.")
    parser.add_argument("--cbmc", default="cbmc", help="Path to cbmc executable.")
    parser.add_argument("--mode", choices=("cover", "proof"), default="cover", help="Verification mode.")
    parser.add_argument("--scenarios", type=int, default=1, help="Number of -DPROOF_SCENARIO=k sub-runs (>=1).")
    parser.add_argument("cbmc_args", nargs=argparse.REMAINDER, help="Arguments passed to cbmc (after --).")
    args = parser.parse_args()

    cbmc_args = list(args.cbmc_args)
    if cbmc_args and cbmc_args[0] == "--":
        cbmc_args = cbmc_args[1:]

    if not cbmc_args:
        print("[FAIL] No CBMC arguments supplied to check_cbmc_cover.py", file=sys.stderr)
        return 2

    if args.scenarios < 1:
        print("[FAIL] --scenarios must be >= 1", file=sys.stderr)
        return 2

    total_covered = 0
    total_goals = 0

    for idx in range(args.scenarios):
        run_args = list(cbmc_args)
        if args.scenarios > 1:
            print(f"=== CBMC Scenario {idx}/{args.scenarios - 1} ===")
            run_args = [f"-DPROOF_SCENARIO={idx}", *run_args]

        rc, out, elapsed = run_once(args.cbmc, run_args)
        if rc != 0:
            print(f"[FAIL] CBMC exited with status {rc} (scenario {idx}, {elapsed:.2f}s)", file=sys.stderr)
            return rc
        print(f"[PASS] CBMC Scenario {idx}/{args.scenarios - 1} ({elapsed:.2f}s)")

        if args.mode == "cover":
            matches = COVER_SUMMARY_RE.findall(out)
            if not matches:
                print(
                    f"[FAIL] Could not find CBMC coverage summary line '** <covered> of <total> covered' (scenario {idx})",
                    file=sys.stderr,
                )
                return 1
            covered_str, total_str = matches[-1]
            covered = int(covered_str)
            total = int(total_str)
            if total <= 0 or covered != total:
                print(
                    f"[FAIL] Vacuous or incomplete CBMC cover goals in scenario {idx}: {covered} of {total} covered "
                    "(require total > 0 and covered == total)",
                    file=sys.stderr,
                )
                return 1
            total_covered += covered
            total_goals += total

    if args.mode == "cover":
        if total_goals <= 0 or total_covered != total_goals:
            print(
                f"[FAIL] Aggregate vacuous/incomplete cover goals: {total_covered} of {total_goals}",
                file=sys.stderr,
            )
            return 1
        print(f"[PASS] CBMC vacuity check: {total_covered} of {total_goals} cover goals SATISFIED (100%).")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
