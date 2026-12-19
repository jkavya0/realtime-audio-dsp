#pragma once

// Minimal test helper so the project has no external dependencies.
// Each test file defines TEST(name) blocks; main() runs them and returns non-zero on failure,
// which is all CTest needs.

#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>

namespace testing {

struct TestCase {
    std::string name;
    std::function<void()> fn;
};

inline std::vector<TestCase>& registry() {
    static std::vector<TestCase> r;
    return r;
}

inline int& failures() {
    static int f = 0;
    return f;
}

struct Registrar {
    Registrar(const char* name, std::function<void()> fn) { registry().push_back({name, std::move(fn)}); }
};

inline int runAll() {
    int failedTests = 0;
    for (auto& t : registry()) {
        const int before = failures();
        t.fn();
        const bool ok = failures() == before;
        std::printf("[%s] %s\n", ok ? " OK " : "FAIL", t.name.c_str());
        if (!ok) ++failedTests;
    }
    std::printf("%zu tests, %d failed\n", registry().size(), failedTests);
    return failedTests == 0 ? 0 : 1;
}

} // namespace testing

#define TEST_CONCAT2(a, b) a##b
#define TEST_CONCAT(a, b) TEST_CONCAT2(a, b)
#define TEST(name)                                                                     \
    static void name();                                                                \
    static testing::Registrar TEST_CONCAT(reg_, name)(#name, name);                    \
    static void name()

#define CHECK(cond)                                                                    \
    do {                                                                               \
        if (!(cond)) {                                                                 \
            std::printf("  %s:%d: CHECK(%s) failed\n", __FILE__, __LINE__, #cond);     \
            ++testing::failures();                                                     \
        }                                                                              \
    } while (0)

#define CHECK_NEAR(a, b, tol)                                                          \
    do {                                                                               \
        const double va_ = static_cast<double>(a), vb_ = static_cast<double>(b);       \
        if (!(std::abs(va_ - vb_) <= (tol))) {                                         \
            std::printf("  %s:%d: |%s - %s| = |%g - %g| > %g\n", __FILE__, __LINE__,  \
                        #a, #b, va_, vb_, static_cast<double>(tol));                   \
            ++testing::failures();                                                     \
        }                                                                              \
    } while (0)

#define TEST_MAIN() \
    int main() { return testing::runAll(); }
