#pragma once

#include <cstdio>
#include <cstdlib>

#include <gtest/gtest.h>

// addSelEntry() hands requests to a detached worker thread that blocks on a
// function-static std::condition_variable for the life of the process.
// Destroying that condition variable during static destruction blocks
// forever in glibc while the worker is waiting on it, so test binaries that
// reach addSelEntry() flush coverage data and exit without running static
// destructors once all tests have finished.
//
// Usage: add `QUICK_EXIT_AFTER_TESTS();` at namespace scope in the test TU.

// Provided by libgcov only in coverage builds; weak so that non-coverage
// builds still link.
extern "C" void __gcov_dump(void) __attribute__((weak));

namespace test_quick_exit
{

class Environment : public testing::Environment
{
  public:
    void TearDown() override
    {
        const bool passed = testing::UnitTest::GetInstance()->Passed();
        if (__gcov_dump != nullptr)
        {
            __gcov_dump();
        }
        std::fflush(nullptr);
        std::_Exit(passed ? EXIT_SUCCESS : EXIT_FAILURE);
    }
};

} // namespace test_quick_exit

// NOLINTNEXTLINE(cppcoreguidelines-macro-usage)
#define QUICK_EXIT_AFTER_TESTS()                                               \
    /* NOLINTNEXTLINE(cppcoreguidelines-owning-memory,cert-err58-cpp) */       \
    static testing::Environment* const quickExitEnvironment =                  \
        testing::AddGlobalTestEnvironment(new test_quick_exit::Environment)
