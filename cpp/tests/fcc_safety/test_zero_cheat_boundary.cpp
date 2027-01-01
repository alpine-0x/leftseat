#include <algorithm>
#include <cctype>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace {

std::string run_nm_u(const std::string &archive_path) {
    std::string cmd = "nm -u \"" + archive_path + "\" 2>&1";
    FILE *pipe = popen(cmd.c_str(), "r"); // NOLINT(cert-env33-c)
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
        // Skip compiler/sanitizer/coverage runtime instrumentation symbols
        if (sym.rfind("__asan_", 0) == 0 || sym.rfind("__ubsan_", 0) == 0 ||
            sym.rfind("__tsan_", 0) == 0 || sym.rfind("__msan_", 0) == 0 ||
            sym.rfind("__sanitizer_", 0) == 0 || sym.rfind("__llvm_profile_", 0) == 0 ||
            sym.rfind("__gcov_", 0) == 0) {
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
        std::ostringstream oss;
        oss << ifs.rdbuf();
        const std::string content = oss.str();
        for (const auto &pat : forbidden_patterns) {
            if (content.find(pat) != std::string::npos) {
                std::cerr << "[FAIL] Forbidden reference '" << pat << "' found in "
                          << entry.path().string() << "\n";
                std::exit(1);
            }
        }
    }
}

struct StackFrameInfo {
    std::uint64_t bytes = 0;
    std::string qualifier;
    std::string file;
};

void audit_stack_usage(const fs::path &binary_dir) {
    const char *req_env = std::getenv("LEFTSEAT_REQUIRE_STACK_USAGE");
    const bool require_su = (req_env != nullptr && std::string(req_env) == "1");

    const std::vector<fs::path> su_roots = {
        binary_dir / "cpp/src/bus",
        binary_dir / "cpp/src/fcc"
    };

    std::vector<fs::path> su_files;
    for (const auto &root : su_roots) {
        if (!fs::exists(root)) {
            continue;
        }
        for (const auto &entry : fs::recursive_directory_iterator(root)) {
            if (entry.is_regular_file() && entry.path().extension() == ".su") {
                su_files.push_back(entry.path());
            }
        }
    }

    if (su_files.empty()) {
        if (require_su) {
            std::cerr << "[FAIL] LEFTSEAT_REQUIRE_STACK_USAGE=1 set, but no .su files found under "
                      << (binary_dir / "cpp/src/{bus,fcc}").string() << "\n";
            std::exit(1);
        }
        std::cout << "[INFO] No GCC .su stack usage files found (non-GCC compiler); skipping .su audit.\n";
        return;
    }

    constexpr std::uint64_t kMaxStackBytes = 4096u;
    std::map<std::string, StackFrameInfo> frames;

    for (const auto &su_path : su_files) {
        std::ifstream ifs(su_path);
        if (!ifs) {
            std::cerr << "[FAIL] Could not open .su file: " << su_path.string() << "\n";
            std::exit(1);
        }
        std::string line;
        while (std::getline(ifs, line)) {
            if (line.empty()) {
                continue;
            }
            const auto tab1 = line.find('\t');
            const auto tab2 = (tab1 == std::string::npos) ? std::string::npos : line.find('\t', tab1 + 1);
            if (tab1 == std::string::npos || tab2 == std::string::npos) {
                std::cerr << "[FAIL] Malformed .su line in " << su_path.string() << ": " << line << "\n";
                std::exit(1);
            }
            const std::string loc_func = line.substr(0, tab1);
            const std::string bytes_str = line.substr(tab1 + 1, tab2 - tab1 - 1);
            std::string qual = line.substr(tab2 + 1);
            while (!qual.empty() && (qual.back() == '\r' || qual.back() == ' ' || qual.back() == '\t')) {
                qual.pop_back();
            }

            const auto last_colon = loc_func.rfind(':');
            if (last_colon == std::string::npos) {
                std::cerr << "[FAIL] Malformed function field in .su: " << loc_func << "\n";
                std::exit(1);
            }
            const std::string func_name = loc_func.substr(last_colon + 1);
            const std::uint64_t bytes = std::stoull(bytes_str);

            if (qual != "static") {
                std::cerr << "[FAIL] Non-static stack frame in " << su_path.string()
                          << " (" << func_name << "): qualifier='" << qual
                          << "' (" << bytes << " B) - VLA or dynamic allocation prohibited.\n";
                std::exit(1);
            }
            if (bytes > kMaxStackBytes) {
                std::cerr << "[FAIL] Stack frame exceeds " << kMaxStackBytes << " B in "
                          << su_path.string() << " (" << func_name << "): " << bytes << " B\n";
                std::exit(1);
            }

            auto it = frames.find(func_name);
            if (it == frames.end() || bytes > it->second.bytes) {
                frames[func_name] = StackFrameInfo{bytes, qual, su_path.filename().string()};
            }
        }
    }

    auto require_frame = [&](const std::string &fn) -> std::uint64_t {
        const auto it = frames.find(fn);
        if (it == frames.end()) {
            std::cerr << "[FAIL] Expected DAL-A function '" << fn << "' missing from .su audit\n";
            std::exit(1);
        }
        return it->second.bytes;
    };

    auto optional_frame = [&](const std::string &fn) -> std::uint64_t {
        const auto it = frames.find(fn);
        return (it != frames.end()) ? it->second.bytes : 0u;
    };

    std::uint64_t max_voter_helper = 0;
    for (const auto &fn : {
             "channel_is_valid",
             "compute_channel_ssm",
             "aero_crosscheck_ias_kt",
             "copy_channel_to_out",
             "sanitize_voter_output",
             "fcc_angle_median3f",
             "fcc_angle_avg2f",
             "fcc_wrap_180f",
             "fcc_wrap_360f",
             "sig_ok",
             "fcc_median3f",
             "fcc_finite_clamped",
             "fcc_finite_or",
             "fcc_clampf"
         }) {
        max_voter_helper = std::max(max_voter_helper, optional_frame(fn));
    }

    std::uint64_t max_lane = 0;
    for (const auto &fn : {"step_lane_a", "step_lane_b", "step_lane_c"}) {
        max_lane = std::max(max_lane, optional_frame(fn));
    }

    const std::uint64_t worst_case_fcc_step =
        require_frame("fcc_step") +
        require_frame("adahrs_voter_step") +
        max_voter_helper +
        require_frame("fcc_compute_flight_director") +
        require_frame("fcc_lanes_step") +
        max_lane +
        optional_frame("equalize_healthy_integrators") +
        optional_frame("apply_lane_fault") +
        require_frame("fcc_mvs_simplex_step") +
        optional_frame("simplex_safe_envelope_law") +
        require_frame("fcc_actuators_apply") +
        require_frame("cockpit_actuator_bus_cold_and_dark") +
        require_frame("cockpit_actuator_bus_clamp");

    if (worst_case_fcc_step > kMaxStackBytes) {
        std::cerr << "[FAIL] Worst-case fcc_step call-chain stack usage " << worst_case_fcc_step
                  << " B exceeds limit " << kMaxStackBytes << " B\n";
        std::exit(1);
    }

    std::cout << "[PASS] GCC .su stack audit: " << frames.size()
              << " DAL-A functions all static <= " << kMaxStackBytes
              << " B; worst-case fcc_step chain = " << worst_case_fcc_step << " B\n";
}

} // namespace

int main() {
    const fs::path src_dir(LEFTSEAT_SOURCE_DIR);
    const fs::path bin_dir(LEFTSEAT_CMAKE_BINARY_DIR);
    const std::string bus_lib(LEFTSEAT_BUS_LIB);
    const std::string fcc_lib(LEFTSEAT_FCC_LIB);
    const std::string pilot_lib(LEFTSEAT_PILOT_LIB);

    const std::vector<std::string> sim_cheat_tokens = {
        "leftseat_sim",
        "JSBSim",
        "FGFDMExec",
        "SimTruthState",
        "FdmExec",
        "jsbsim",
        "pthread_"
    };

    const std::vector<std::string> dal_a_forbidden_exact = {
        // Heap allocators
        "malloc",
        "calloc",
        "realloc",
        "free",
        "aligned_alloc",
        "posix_memalign",
        "_Znwm",
        "_Znam",
        "_ZdlPv",
        "_ZdaPv",
        // I/O & filesystem
        "fopen",
        "fdopen",
        "freopen",
        "fclose",
        "fread",
        "fwrite",
        "open",
        "openat",
        "read",
        "write",
        "close",
        "stat",
        "lstat",
        "fstat",
        "opendir",
        "readdir",
        "printf",
        "fprintf",
        "sprintf",
        "snprintf",
        "vprintf",
        "vfprintf",
        "vsprintf",
        "vsnprintf",
        "puts",
        "fputs",
        "scanf",
        "sscanf",
        "perror",
        // Networking
        "socket",
        "connect",
        "bind",
        "listen",
        "accept",
        "send",
        "recv",
        "getaddrinfo",
        // RNG
        "rand",
        "srand",
        "random",
        "drand48",
        // Clocks / timing
        "time",
        "gettimeofday",
        "clock_gettime",
        "clock",
        // Process termination / non-local jumps / shell
        "exit",
        "_exit",
        "_Exit",
        "abort",
        "atexit",
        "setjmp",
        "longjmp",
        "getenv",
        "system",
        "popen"
    };

    check_archive_symbols("leftseat_bus", bus_lib, dal_a_forbidden_exact, sim_cheat_tokens);
    check_archive_symbols("leftseat_fcc_dal_a", fcc_lib, dal_a_forbidden_exact, sim_cheat_tokens);

    const std::vector<std::string> pilot_cheat_tokens = {
        "leftseat_sim",
        "JSBSim",
        "FGFDMExec",
        "SimTruthState",
        "FdmExec",
        "jsbsim"
    };
    if (fs::exists(pilot_lib)) {
        check_archive_symbols("leftseat_pilot", pilot_lib, {}, pilot_cheat_tokens);
    } else {
        std::cout << "[INFO] leftseat_pilot not yet built (" << pilot_lib << "); skipping archive check.\n";
    }

    const std::vector<std::string> dal_a_source_forbidden = {
        "leftseat/sim",
        "JSBSim",
        "FGFDMExec",
        "SimTruthState",
        "<stdlib.h>",
        "<stdio.h>",
        "<time.h>",
        "<pthread.h>",
        "<sys/socket.h>",
        "<setjmp.h>",
        "<signal.h>",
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

    audit_stack_usage(bin_dir);

    std::cout << "[PASS] test_zero_cheat_boundary: Zero-Cheat Hardware Boundary, Zero-Heap, Symbol & Stack audits verified.\n";
    return 0;
}
