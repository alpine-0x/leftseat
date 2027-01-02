# LeftSeat — Thin Task-Runner Makefile over CMake/Ninja, Formal Tools, WASM & Web Console
#
# Automatically redirects intermediate build trees to local cache storage when running on
# virtualized/shared filesystems (FUSE/virtiofs/9p/vboxsf/prl_fs).
# CMakeLists.txt remains the single source of truth for C11/C++20/WASM compilation flags.

SHELL := /usr/bin/env bash
.SHELLFLAGS := -eu -o pipefail -c
.DEFAULT_GOAL := help

LEFTSEAT_CACHE_BASE ?= $(if $(XDG_CACHE_HOME),$(XDG_CACHE_HOME),$(HOME)/.cache)/leftseat
FS_TYPE := $(shell stat -f -c %T "$(CURDIR)" 2>/dev/null || true)
ON_SHARED_FS := $(if $(filter 0,$(LEFTSEAT_LOCAL_CACHE)),,$(filter fuse fuseblk fuse.% virtiofs 9p vboxsf prl_fs,$(FS_TYPE)))

ifneq ($(ON_SHARED_FS),)
  BUILD_ROOT ?= $(LEFTSEAT_CACHE_BASE)
  NPM_CACHE_FLAG ?= --cache "$(LEFTSEAT_CACHE_BASE)/npm-cache"
else
  BUILD_ROOT ?= build
  NPM_CACHE_FLAG ?=
endif

CMAKE           ?= cmake
CTEST           ?= ctest
EMCMAKE         ?= emcmake
NPM             ?= npm
CMAKE_GENERATOR ?= Ninja
JOBS            ?= $(shell nproc 2>/dev/null || sysctl -n hw.ncpu 2>/dev/null || echo 4)
CMAKE_EXTRA_ARGS ?=

WEB_DIR         ?= web
HOST            ?= 0.0.0.0
PORT            ?= 8000

RELEASE_DIR     := $(BUILD_ROOT)/build-release
ASAN_DIR        := $(BUILD_ROOT)/build-asan
WASM_DIR        := $(BUILD_ROOT)/build-wasm
ANALYZE_DIR     := $(BUILD_ROOT)/build-analyze
MCDC_DIR        := $(BUILD_ROOT)/build-mcdc

.PHONY: help build test unit checkrides formal asan static-analysis coverage \
        export-replays wasm web-install web-test web-build web-pages web web-dev \
        serve import-apt ci clean

help: ## Show available build, test, formal, WASM, and web targets
	@echo "LeftSeat Makefile (BUILD_ROOT=$(BUILD_ROOT), JOBS=$(JOBS))"
	@echo ""
	@awk 'BEGIN {FS = ":.*## "} /^[a-zA-Z0-9_-]+:.*## / {printf "  \033[36m%-18s\033[0m %s\n", $$1, $$2}' $(MAKEFILE_LIST)
	@echo ""
	@echo "Overrides: BUILD_ROOT=<dir> LEFTSEAT_LOCAL_CACHE=0 JOBS=<n> HOST=<ip> PORT=<port> WEB_DIR=<dir> CMAKE_EXTRA_ARGS=\"...\""

# ---------------------------------------------------------------------------
# Native C11 / C++20 Build & Verification
# ---------------------------------------------------------------------------

build: ## Configure and build native Release targets, unit tests, checkrides, and formal suites
	$(CMAKE) -S . -B "$(RELEASE_DIR)" -G "$(CMAKE_GENERATOR)" -DCMAKE_BUILD_TYPE=Release $(CMAKE_EXTRA_ARGS)
	$(CMAKE) --build "$(RELEASE_DIR)" --parallel "$(JOBS)"

test: build ## Run all 32 Release + Formal CTest gates (CBMC, Z3, traceability, unit, Phases 1-13)
	$(CTEST) --test-dir "$(RELEASE_DIR)" --output-on-failure --parallel "$(JOBS)"

unit: build ## Run fast native unit, fuzz, traceability, Z3, and DAL-A safety tests
	$(CTEST) --test-dir "$(RELEASE_DIR)" -E "proof_|vacuity_|^checkride_" --output-on-failure --parallel "$(JOBS)"

checkrides: build ## Run all Phases 1-13 headless checkrides + all-weather stress matrix
	$(CTEST) --test-dir "$(RELEASE_DIR)" -R "^checkride_" --output-on-failure --parallel "$(JOBS)"

formal: build ## Run requirements traceability, Z3 theorems (1-9), and CBMC proofs + vacuity checks
	$(CTEST) --test-dir "$(RELEASE_DIR)" -R "verify_requirements_traceability|verify_z3_theorems|proof_|vacuity_" --output-on-failure --parallel "$(JOBS)"

asan: ## Build and run ASan + UBSan + float-divide-by-zero CTest suite
	$(CMAKE) -S . -B "$(ASAN_DIR)" -G "$(CMAKE_GENERATOR)" -DCMAKE_BUILD_TYPE=RelWithDebInfo \
		-DCMAKE_C_FLAGS="-fsanitize=address,undefined,float-divide-by-zero -fno-omit-frame-pointer" \
		-DCMAKE_CXX_FLAGS="-fsanitize=address,undefined,float-divide-by-zero -fno-omit-frame-pointer" \
		$(CMAKE_EXTRA_ARGS)
	$(CMAKE) --build "$(ASAN_DIR)" --parallel "$(JOBS)"
	$(CTEST) --test-dir "$(ASAN_DIR)" -E "proof_|vacuity_" --output-on-failure --parallel "$(JOBS)"

static-analysis: ## Run clang-tidy, cppcheck (C++20 + MISRA C:2012), gcc/clang analyzers & .su stack audit
	LEFTSEAT_CACHE_ROOT="$(abspath $(BUILD_ROOT))" LEFTSEAT_REQUIRE_STACK_USAGE=1 ./scripts/run_static_analysis.sh

coverage: ## Run Clang 19 MC/DC (DAL-A) and DAL-B/C coverage threshold gates
	LEFTSEAT_CACHE_DIR="$(abspath $(BUILD_ROOT))" ./scripts/run_coverage_mcdc.sh

# ---------------------------------------------------------------------------
# Replays, Emscripten WASM Worker & 3D Web Console
# ---------------------------------------------------------------------------

export-replays: ## Build leftseat_export and export + verify all 36 LSRB v5 showcase replays
	$(CMAKE) -S . -B "$(RELEASE_DIR)" -G "$(CMAKE_GENERATOR)" -DCMAKE_BUILD_TYPE=Release $(CMAKE_EXTRA_ARGS)
	$(CMAKE) --build "$(RELEASE_DIR)" --target leftseat_export --parallel "$(JOBS)"
	"$(RELEASE_DIR)/cpp/apps/leftseat_export" --output-dir web/public/replays --verify

wasm: ## Build Emscripten ES6 Web Worker (web/public/wasm/leftseat_wasm.{js,wasm})
	$(EMCMAKE) $(CMAKE) -S . -B "$(WASM_DIR)" -G "$(CMAKE_GENERATOR)" -DCMAKE_BUILD_TYPE=Release $(CMAKE_EXTRA_ARGS)
	$(CMAKE) --build "$(WASM_DIR)" --target leftseat_wasm --parallel "$(JOBS)"

web-install: ## Install 3D Web Console npm dependencies (npm ci)
	cd "$(WEB_DIR)" && $(NPM) ci $(NPM_CACHE_FLAG)

web-test: ## Run Web Console Vitest suite with V8 coverage thresholds
	cd "$(WEB_DIR)" && $(NPM) run test:coverage

web-build: ## Typecheck and build Live Console bundle (web/dist)
	cd "$(WEB_DIR)" && $(NPM) run build

web-pages: ## Typecheck and build static GitHub Pages bundle
	cd "$(WEB_DIR)" && $(NPM) run build:pages

web: web-test web-build web-pages ## Run web Vitest coverage + production Live and Pages builds

web-dev: ## Start Vite dev server (proxies /api and /ws to local leftseat_server)
	cd "$(WEB_DIR)" && $(NPM) run dev

# ---------------------------------------------------------------------------
# Local Run, Airport Importer, Full CI & Cleanup
# ---------------------------------------------------------------------------

serve: ## Build leftseat_server and serve web/dist, binary WebSocket, and replays (HOST/PORT)
	$(CMAKE) -S . -B "$(RELEASE_DIR)" -G "$(CMAKE_GENERATOR)" -DCMAKE_BUILD_TYPE=Release $(CMAKE_EXTRA_ARGS)
	$(CMAKE) --build "$(RELEASE_DIR)" --target leftseat_server --parallel "$(JOBS)"
	"$(RELEASE_DIR)/cpp/apps/leftseat_server" --host "$(HOST)" --port "$(PORT)" \
		--web-dir "$(WEB_DIR)/dist" --replays-dir web/public/replays

import-apt: ## Import an airport from X-Plane apt.dat/nav.dat (APT_DAT=... NAV_DAT=... ICAO=... OUT=...)
	@if [[ -z "$(APT_DAT)" || -z "$(NAV_DAT)" || -z "$(ICAO)" || -z "$(OUT)" ]]; then \
		echo "Usage: make import-apt APT_DAT=/path/to/apt.dat NAV_DAT=/path/to/earth_nav.dat ICAO=KSQL OUT=data/airports/KSQL.json" >&2; \
		exit 2; \
	fi
	$(CMAKE) -S . -B "$(RELEASE_DIR)" -G "$(CMAKE_GENERATOR)" -DCMAKE_BUILD_TYPE=Release $(CMAKE_EXTRA_ARGS)
	$(CMAKE) --build "$(RELEASE_DIR)" --target leftseat_import_apt --parallel "$(JOBS)"
	"$(RELEASE_DIR)/cpp/apps/leftseat_import_apt" --apt-dat "$(APT_DAT)" --nav-dat "$(NAV_DAT)" --icao "$(ICAO)" --output "$(OUT)"

ci: test asan static-analysis coverage wasm web ## Run the full local CI verification suite

clean: ## Remove generated CMake/WASM/analyzer/coverage build directories under BUILD_ROOT
	rm -rf "$(RELEASE_DIR)" "$(ASAN_DIR)" "$(WASM_DIR)" "$(ANALYZE_DIR)" "$(MCDC_DIR)"
