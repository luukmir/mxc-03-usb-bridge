/**
 * @file test_framework.hpp
 * @brief Minimal zero-dependency C++14 unit test framework for host CI tests.
 */

#pragma once

#include <cmath>
#include <cstdio>
#include <vector>

namespace TestFramework {

struct TestCaseEntry {
  const char *name;
  void (*fn)();
};

inline std::vector<TestCaseEntry> &registry() {
  static std::vector<TestCaseEntry> entries;
  return entries;
}

inline int &failureCount() {
  static int count = 0;
  return count;
}

inline int &checkCount() {
  static int count = 0;
  return count;
}

struct Registrar {
  Registrar(const char *name, void (*fn)()) {
    registry().push_back(TestCaseEntry{name, fn});
  }
};

inline void recordCheck(bool cond, const char *expr, const char *file,
                        int line) {
  ++checkCount();
  if (!cond) {
    ++failureCount();
    std::fprintf(stderr, "  FAIL: %s (%s:%d)\n", expr, file, line);
  }
}

inline void recordNear(double actual, double expected, double tol,
                       const char *expr, const char *file, int line) {
  ++checkCount();
  const double diff = std::fabs(actual - expected);
  if (!(diff <= tol)) {
    ++failureCount();
    std::fprintf(stderr,
                 "  FAIL: %s | actual=%.6f expected=%.6f tol=%.6f (%s:%d)\n",
                 expr, actual, expected, tol, file, line);
  }
}

inline int runAll() {
  int passedTests = 0;
  int failedTests = 0;
  for (const auto &entry : registry()) {
    const int before = failureCount();
    std::printf("[ RUN  ] %s\n", entry.name);
    entry.fn();
    if (failureCount() == before) {
      ++passedTests;
      std::printf("[  OK  ] %s\n", entry.name);
    } else {
      ++failedTests;
      std::printf("[ FAIL ] %s\n", entry.name);
    }
  }
  std::printf("\nSummary: %d/%d tests passed (%d checks, %d failures)\n",
              passedTests, passedTests + failedTests, checkCount(),
              failureCount());
  return (failureCount() == 0) ? 0 : 1;
}

} // namespace TestFramework

#define TEST_CASE(name)                                                        \
  static void test_fn_##name();                                                \
  static TestFramework::Registrar test_reg_##name(#name, &test_fn_##name);     \
  static void test_fn_##name()

#define CHECK(expr)                                                            \
  TestFramework::recordCheck(static_cast<bool>(expr), #expr, __FILE__, __LINE__)

#define CHECK_NEAR(actual, expected, tol)                                      \
  TestFramework::recordNear(static_cast<double>(actual),                       \
                            static_cast<double>(expected),                     \
                            static_cast<double>(tol),                          \
                            #actual " ~= " #expected, __FILE__, __LINE__)
