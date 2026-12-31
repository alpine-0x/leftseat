#pragma once

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

namespace leftseat::test {

struct TestCase {
    std::string name;
    std::function<void()> fn;
};

inline std::vector<TestCase>& registry() {
    static std::vector<TestCase> tests;
    return tests;
}

struct Registrar {
    Registrar(const char* name, std::function<void()> fn) {
        registry().push_back(TestCase{name, std::move(fn)});
    }
};

class Failure : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

inline void fail(const char* file, int line, const std::string& msg) {
    std::ostringstream oss;
    oss << file << ":" << line << ": " << msg;
    throw Failure(oss.str());
}

template <typename T>
inline void stream_val(std::ostringstream& oss, const T& v) {
    if constexpr (std::is_integral_v<T> && sizeof(T) == 1) {
        oss << static_cast<int>(v);
    } else {
        oss << v;
    }
}

inline std::filesystem::path data_dir() {
#ifdef LEFTSEAT_SOURCE_DIR
    return std::filesystem::path(LEFTSEAT_SOURCE_DIR) / "data";
#else
    return std::filesystem::path("data");
#endif
}

inline std::filesystem::path aircraft_dir() {
    return data_dir() / "aircraft";
}

inline int run_all(const char* suite_name) {
    int passed = 0;
    int failed = 0;
    for (const auto& tc : registry()) {
        try {
            tc.fn();
            ++passed;
            std::cout << "[PASS] " << suite_name << "::" << tc.name << "\n";
        } catch (const std::exception& ex) {
            ++failed;
            std::cerr << "[FAIL] " << suite_name << "::" << tc.name << ": " << ex.what() << "\n";
        } catch (...) {
            ++failed;
            std::cerr << "[FAIL] " << suite_name << "::" << tc.name << ": unknown exception\n";
        }
    }
    std::cout << "[" << suite_name << "] " << passed << "/" << (passed + failed) << " passed\n";
    return failed == 0 ? 0 : 1;
}

}  // namespace leftseat::test

#define LS_CONCAT_IMPL(a, b) a##b
#define LS_CONCAT(a, b) LS_CONCAT_IMPL(a, b)

#define LS_TEST(name)                                                              \
    static void LS_CONCAT(ls_test_fn_, __LINE__)();                                \
    static ::leftseat::test::Registrar LS_CONCAT(ls_test_reg_, __LINE__)(          \
        #name, LS_CONCAT(ls_test_fn_, __LINE__));                                  \
    static void LS_CONCAT(ls_test_fn_, __LINE__)()

#define LS_CHECK(cond)                                                             \
    do {                                                                           \
        if (!(cond)) {                                                             \
            ::leftseat::test::fail(__FILE__, __LINE__, "Check failed: " #cond);    \
        }                                                                          \
    } while (false)

#define LS_CHECK_MSG(cond, msg)                                                    \
    do {                                                                           \
        if (!(cond)) {                                                             \
            std::ostringstream _ls_oss;                                            \
            _ls_oss << "Check failed: " #cond << " (" << (msg) << ")";             \
            ::leftseat::test::fail(__FILE__, __LINE__, _ls_oss.str());             \
        }                                                                          \
    } while (false)

#define LS_CHECK_EQ(a, b)                                                          \
    do {                                                                           \
        const auto _ls_a = (a);                                                    \
        const auto _ls_b = (b);                                                    \
        if (!(_ls_a == _ls_b)) {                                                   \
            std::ostringstream _ls_oss;                                            \
            _ls_oss << #a " == " #b " (got ";                                      \
            ::leftseat::test::stream_val(_ls_oss, _ls_a);                          \
            _ls_oss << " vs ";                                                     \
            ::leftseat::test::stream_val(_ls_oss, _ls_b);                          \
            _ls_oss << ")";                                                        \
            ::leftseat::test::fail(__FILE__, __LINE__, _ls_oss.str());             \
        }                                                                          \
    } while (false)

#define LS_CHECK_NEAR(a, b, tol)                                                   \
    do {                                                                           \
        const double _ls_a = static_cast<double>(a);                               \
        const double _ls_b = static_cast<double>(b);                               \
        const double _ls_t = static_cast<double>(tol);                             \
        if (!std::isfinite(_ls_a) || !std::isfinite(_ls_b) ||                      \
            std::abs(_ls_a - _ls_b) > _ls_t) {                                     \
            std::ostringstream _ls_oss;                                            \
            _ls_oss << #a " ~= " #b " within " << _ls_t << " (got " << _ls_a       \
                    << " vs " << _ls_b << ")";                                     \
            ::leftseat::test::fail(__FILE__, __LINE__, _ls_oss.str());             \
        }                                                                          \
    } while (false)
