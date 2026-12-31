#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace {

std::string run_nm_u(const std::string &archive_path) {
    std::string cmd = "nm -u \"" + archive_path + "\" 2>&1";
    FILE *pipe = popen(cmd.c_str(), "r");
    if (!pipe) {
        std::cerr << "[FAIL] Could not invoke nm -u on " << archive_path << "\n";
        std::exit(1);
    }
    std::string out;
    char buf[512];
    while (std::fgets(buf, sizeof(buf), pipe) != nullptr) {
        out += buf;
    }
    int rc = pclose(pipe);
    if (rc != 0) {
        std::cerr << "[FAIL] nm -u returned non-zero (" << rc << ") on " << archive_path
                  << "\nOutput:\n" << out << "\n";
        std::exit(1);
    }
    return out;
}

bool contains_forbidden_symbol(
    const std::string &nm_out,
    const std::vector<std::string> &exact_symbols,
    const std::vector<std::string> &substring_tokens,
    std::string &hit
) {
    std::istringstream iss(nm_out);
    std::string line;
    while (std::getline(iss, line)) {
        const auto first = line.find_first_not_of(" \t\r\n");
        if (first == std::string::npos) {
            continue;
        }
        const std::string trimmed = line.substr(first);
        if (trimmed.rfind("U ", 0) != 0) {
            continue;
        }
        const std::string sym = trimmed.substr(2);
        // Skip compiler/sanitizer runtime instrumentation symbols
        if (sym.rfind("__asan_", 0) == 0 || sym.rfind("__ubsan_", 0) == 0 ||
            sym.rfind("__tsan_", 0) == 0 || sym.rfind("__msan_", 0) == 0 ||
            sym.rfind("__sanitizer_", 0) == 0) {
            continue;
        }
        for (const auto &ex : exact_symbols) {
            if (sym == ex || sym.rfind(ex + "@", 0) == 0) {
                hit = sym;
                return true;
            }
        }
        for (const auto &tok : substring_tokens) {
            if (sym == tok || sym.find(tok) != std::string::npos) {
                hit = sym;
                return true;
            }
        }
    }
    return false;
}

void check_archive_symbols(
    const std::string &label,
    const std::string &archive_path,
    const std::vector<std::string> &exact_symbols,
    const std::vector<std::string> &substring_tokens
) {
    if (!fs::exists(archive_path)) {
        std::cerr << "[FAIL] Expected archive missing: " << archive_path << "\n";
        std::exit(1);
    }
    const std::string nm_out = run_nm_u(archive_path);
    std::string hit;
    if (contains_forbidden_symbol(nm_out, exact_symbols, substring_tokens, hit)) {
        std::cerr << "[FAIL] Zero-cheat / zero-heap boundary violated in " << label
                  << " (" << archive_path << "): forbidden undefined symbol '" << hit << "'\n";
        std::exit(1);
    }
    std::cout << "[PASS] " << label << " nm -u check clean (" << archive_path << ")\n";
}

void check_directory_sources(
    const fs::path &dir,
    const std::vector<std::string> &forbidden_patterns
) {
    if (!fs::exists(dir)) {
        return;
    }
    for (const auto &entry : fs::recursive_directory_iterator(dir)) {
        if (!entry.is_regular_file()) {
            continue;
        }
        const auto ext = entry.path().extension().string();
        if (ext != ".c" && ext != ".cc" && ext != ".cpp" && ext != ".h" && ext != ".hpp") {
            continue;
        }
        std::ifstream ifs(entry.path());
        std::string content((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
        for (const auto &pat : forbidden_patterns) {
            if (content.find(pat) != std::string::npos) {
                std::cerr << "[FAIL] Forbidden reference '" << pat << "' found in "
                          << entry.path().string() << "\n";
                std::exit(1);
            }
        }
    }
}

} // namespace

int main() {
    const fs::path src_dir(LEFTSEAT_SOURCE_DIR);
    const std::string bus_lib(LEFTSEAT_BUS_LIB);
    const std::string fcc_lib(LEFTSEAT_FCC_LIB);
    const std::string pilot_lib(LEFTSEAT_PILOT_LIB);

    const std::vector<std::string> sim_cheat_tokens = {
        "leftseat_sim",
        "JSBSim",
        "FGFDMExec",
        "SimTruthState",
        "FdmExec",
        "jsbsim"
    };

    const std::vector<std::string> dal_a_alloc_exact = {
        "malloc",
        "calloc",
        "realloc",
        "free",
        "aligned_alloc",
        "posix_memalign",
        "_Znwm",
        "_Znam",
        "_ZdlPv",
        "_ZdaPv"
    };

    check_archive_symbols("leftseat_bus", bus_lib, dal_a_alloc_exact, sim_cheat_tokens);
    check_archive_symbols("leftseat_fcc_dal_a", fcc_lib, dal_a_alloc_exact, sim_cheat_tokens);

    if (fs::exists(pilot_lib)) {
        check_archive_symbols("leftseat_pilot", pilot_lib, {}, sim_cheat_tokens);
    } else {
        std::cout << "[INFO] leftseat_pilot not yet built (" << pilot_lib << "); skipping archive check until M4.\n";
    }

    const std::vector<std::string> dal_a_source_forbidden = {
        "leftseat/sim",
        "JSBSim",
        "FGFDMExec",
        "SimTruthState",
        "<stdlib.h>",
        "malloc(",
        "calloc(",
        "realloc(",
        "free("
    };
    check_directory_sources(src_dir / "cpp/include/leftseat/bus", dal_a_source_forbidden);
    check_directory_sources(src_dir / "cpp/include/leftseat/fcc", dal_a_source_forbidden);
    check_directory_sources(src_dir / "cpp/src/bus", dal_a_source_forbidden);
    check_directory_sources(src_dir / "cpp/src/fcc", dal_a_source_forbidden);

    const std::vector<std::string> pilot_source_forbidden = {
        "leftseat/sim",
        "JSBSim",
        "FGFDMExec",
        "SimTruthState"
    };
    check_directory_sources(src_dir / "cpp/include/leftseat/pilot", pilot_source_forbidden);
    check_directory_sources(src_dir / "cpp/src/pilot", pilot_source_forbidden);

    std::cout << "[PASS] test_zero_cheat_boundary: Zero-Cheat Hardware Boundary & Zero-Heap symbols verified.\n";
    return 0;
}
