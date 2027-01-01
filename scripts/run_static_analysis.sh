#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
CACHE_ROOT="${LEFTSEAT_CACHE_ROOT:-$HOME/.cache/projects/leftseat-4d5ba97d}"
BUILD_DIR="${CACHE_ROOT}/build-analyze"
CPPCHECK_DIR="${CACHE_ROOT}/cppcheck-build"
ANALYZE_TMP="${CACHE_ROOT}/analyze-tmp"

SCOPE="full"
if [[ "${1:-}" == "--m3-scope" ]]; then
    SCOPE="m3"
fi

mkdir -p "${BUILD_DIR}" "${CPPCHECK_DIR}" "${ANALYZE_TMP}"

echo "=== [0/4] Configuring & building hardened GCC Release tree in ${BUILD_DIR} ==="
cmake -S "${REPO_ROOT}" -B "${BUILD_DIR}" -G Ninja \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
    -DLEFTSEAT_ENABLE_FORMAL=OFF

if [[ "${SCOPE}" == "m3" ]]; then
    cmake --build "${BUILD_DIR}" \
        --target leftseat_bus leftseat_fcc_dal_a test_zero_heap_dal_a test_zero_cheat_boundary \
                 cpp/apps/CMakeFiles/leftseat_import_apt.dir/import_apt/main.cpp.o \
                 cpp/apps/CMakeFiles/leftseat_export.dir/export/main.cpp.o \
                 cpp/apps/CMakeFiles/leftseat_server.dir/server/main.cpp.o \
        --parallel
else
    cmake --build "${BUILD_DIR}" --parallel
fi

# ---------------------------------------------------------------------------
# Pass 1: clang-tidy-19 (fallback clang-tidy) over first-party cpp/ TUs
# ---------------------------------------------------------------------------
echo "=== [1/4] Running clang-tidy (${SCOPE} scope) ==="
CLANG_TIDY_BIN="$(command -v clang-tidy-19 || command -v clang-tidy || true)"
if [[ -z "${CLANG_TIDY_BIN}" ]]; then
    echo "[FAIL] clang-tidy-19 / clang-tidy not found in PATH" >&2
    exit 1
fi
echo "Using ${CLANG_TIDY_BIN}"

TIDY_DB_DIR="${ANALYZE_TMP}/clang-tidy-db"
mkdir -p "${TIDY_DB_DIR}"
python3 - "${BUILD_DIR}/compile_commands.json" "${TIDY_DB_DIR}/compile_commands.json" <<'PY'
import json
import sys

src_db, dst_db = sys.argv[1], sys.argv[2]
with open(src_db, "r", encoding="utf-8") as f:
    entries = json.load(f)

for entry in entries:
    cmd = entry.get("command", "")
    for gcc_only in (" -Wstack-usage=4096", " -fstack-usage"):
        cmd = cmd.replace(gcc_only, "")
    entry["command"] = cmd

with open(dst_db, "w", encoding="utf-8") as f:
    json.dump(entries, f, indent=2)
PY

mapfile -t TIDY_FILES < <(python3 - "${TIDY_DB_DIR}/compile_commands.json" "${REPO_ROOT}" "${SCOPE}" <<'PY'
import json
import os
import sys

cc_path, repo_root, scope = sys.argv[1], os.path.realpath(sys.argv[2]), sys.argv[3]
with open(cc_path, "r", encoding="utf-8") as f:
    entries = json.load(f)

seen = set()
m3_prefixes = (
    os.path.join(repo_root, "cpp", "src", "bus") + os.sep,
    os.path.join(repo_root, "cpp", "src", "fcc") + os.sep,
    os.path.join(repo_root, "cpp", "apps") + os.sep,
    os.path.join(repo_root, "cpp", "tests", "fcc_safety") + os.sep,
)
cpp_prefix = os.path.join(repo_root, "cpp") + os.sep

for entry in entries:
    src = os.path.realpath(entry["file"])
    if "_deps" in src or "/_deps/" in entry.get("directory", ""):
        continue
    if not src.startswith(cpp_prefix):
        continue
    if scope == "m3" and not src.startswith(m3_prefixes):
        continue
    if src not in seen:
        seen.add(src)
        print(src)
PY
)

if [[ ${#TIDY_FILES[@]} -eq 0 ]]; then
    echo "[FAIL] No first-party translation units found in compile_commands.json" >&2
    exit 1
fi

echo "Analyzing ${#TIDY_FILES[@]} translation units with ${CLANG_TIDY_BIN}..."
JOBS="${LEFTSEAT_ANALYSIS_JOBS:-$(nproc 2>/dev/null || echo 4)}"
printf '%s\0' "${TIDY_FILES[@]}" | xargs -0 -n 1 -P "${JOBS}" bash -c '
    tidy_bin="$1"
    db_dir="$2"
    repo_root="$3"
    tu="$4"
    echo "  clang-tidy: ${tu#"${repo_root}/"}"
    "${tidy_bin}" --quiet -p "${db_dir}" "${tu}"
' _ "${CLANG_TIDY_BIN}" "${TIDY_DB_DIR}" "${REPO_ROOT}"

# ---------------------------------------------------------------------------
# Pass 2: cppcheck (C++20 + DAL-A C11 with MISRA C:2012)
# ---------------------------------------------------------------------------
echo "=== [2/4] Running cppcheck (C++20 + DAL-A C11 MISRA C:2012) ==="
if ! command -v cppcheck >/dev/null 2>&1; then
    echo "[FAIL] cppcheck not found in PATH" >&2
    exit 1
fi

rm -rf "${CPPCHECK_DIR:?}"/*
mkdir -p "${CPPCHECK_DIR}/cpp" "${CPPCHECK_DIR}/c11"

CPPCHECK_EXTRA_SUPPRESS=()
if [[ "${SCOPE}" == "m3" ]]; then
    CPPCHECK_CPP_DIRS=("cpp/apps")
    CPPCHECK_EXTRA_SUPPRESS+=(
        "--suppress=noExplicitConstructor:cpp/include/leftseat/chart/*"
        "--suppress=noExplicitConstructor:cpp/include/leftseat/sim/*"
    )
else
    CPPCHECK_CPP_DIRS=(
        "cpp/src/chart"
        "cpp/src/pilot"
        "cpp/src/sim"
        "cpp/apps"
    )
fi

(
    cd "${REPO_ROOT}"
    cppcheck \
        --enable=warning,style,performance,portability \
        --std=c++20 \
        --language=c++ \
        --error-exitcode=1 \
        --inline-suppr \
        --cppcheck-build-dir="${CPPCHECK_DIR}/cpp" \
        -I cpp/include \
        --suppress='*:*_deps/*' \
        --suppress=useStlAlgorithm \
        --suppress=normalCheckLevelMaxBranches \
        "${CPPCHECK_EXTRA_SUPPRESS[@]}" \
        "${CPPCHECK_CPP_DIRS[@]}"

    cppcheck \
        --enable=warning,style,performance,portability \
        --addon=misra \
        --std=c11 \
        --language=c \
        --error-exitcode=1 \
        --inline-suppr \
        --cppcheck-build-dir="${CPPCHECK_DIR}/c11" \
        --suppressions-list=formal/misra_deviations.txt \
        -I cpp/include \
        cpp/src/bus \
        cpp/src/fcc
)

# ---------------------------------------------------------------------------
# Pass 3: Path-sensitive compiler analyzers (gcc -fanalyzer + clang --analyze)
# ---------------------------------------------------------------------------
echo "=== [3/4] Running gcc -fanalyzer and clang --analyze over DAL-A C11 ==="
CLANG_BIN="$(command -v clang-19 || command -v clang || true)"
if [[ -z "${CLANG_BIN}" ]]; then
    echo "[FAIL] clang-19 / clang not found in PATH" >&2
    exit 1
fi

DAL_A_C_FLAGS=(
    -std=c11
    -Wall -Wextra -Werror -pedantic-errors
    -Wconversion -Wdouble-promotion -Wshadow
    -Wstrict-prototypes -Wmissing-prototypes -Wold-style-definition
    -Wundef -Wcast-qual -Wcast-align -Wwrite-strings
    -Wformat=2 -Wformat-security -Wswitch-enum -Wimplicit-fallthrough
    -Wvla -fno-common -fno-fast-math -fno-math-errno
    -I "${REPO_ROOT}/cpp/include"
)

for cfile in "${REPO_ROOT}"/cpp/src/bus/*.c "${REPO_ROOT}"/cpp/src/fcc/*.c; do
    echo "  gcc -fanalyzer: ${cfile#"${REPO_ROOT}/"}"
    gcc -fanalyzer "${DAL_A_C_FLAGS[@]}" -fsyntax-only "${cfile}"

    echo "  ${CLANG_BIN} --analyze: ${cfile#"${REPO_ROOT}/"}"
    "${CLANG_BIN}" --analyze -Xanalyzer -analyzer-werror -Xanalyzer -analyzer-output=text \
        -std=c11 -Wall -Wextra -Werror -I "${REPO_ROOT}/cpp/include" \
        -o "${ANALYZE_TMP}/$(basename "${cfile}").plist" "${cfile}"
done

# ---------------------------------------------------------------------------
# Pass 4: GCC .su static stack usage + zero-cheat/symbol boundary audit
# ---------------------------------------------------------------------------
echo "=== [4/4] Running test_zero_cheat_boundary (LEFTSEAT_REQUIRE_STACK_USAGE=1) ==="
LEFTSEAT_REQUIRE_STACK_USAGE=1 ctest \
    --test-dir "${BUILD_DIR}" \
    -R "^test_zero_cheat_boundary$" \
    --output-on-failure

echo "=== Static analysis (${SCOPE} scope) PASSED ==="
