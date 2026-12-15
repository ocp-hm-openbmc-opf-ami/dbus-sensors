#pragma once

#include <signal.h>
#include <ucontext.h>
#include <unistd.h>

#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

// Test-only crash reporter: prints the fault address, program counter and a
// frame-pointer walk to stderr on a fatal signal, so a crash (including a
// stack overflow) inside a test binary can be located from the log. Resolve
// the printed addresses with addr2line against the test executable.
namespace crash_trace
{

inline void print(const char* label, uintptr_t value)
{
    std::array<char, 80> line{};
    const int n = std::snprintf(line.data(), line.size(), "%s 0x%lx\n", label,
                                static_cast<unsigned long>(value));
    if (n > 0)
    {
        (void)!write(STDERR_FILENO, line.data(), static_cast<size_t>(n));
    }
}

inline void install();

inline void handler(int signal, siginfo_t* info, void* context)
{
    constexpr char banner[] = "\n*** fatal signal ***\n";
    (void)!write(STDERR_FILENO, banner, sizeof(banner) - 1);
    print("fault address", reinterpret_cast<uintptr_t>(info->si_addr));
    // Reference address: subtract the symbol offset of crash_trace::install()
    // (from nm) to get the load base.
    print("install()", reinterpret_cast<uintptr_t>(&install));
#if defined(__aarch64__)
    auto* uc = static_cast<ucontext_t*>(context);
    print("pc", uc->uc_mcontext.pc);
    print("lr", uc->uc_mcontext.regs[30]);
    auto* frame = reinterpret_cast<uintptr_t*>(uc->uc_mcontext.regs[29]);
    for (int depth = 0; depth < 40 && frame != nullptr; ++depth)
    {
        print("frame", frame[1]);
        auto* next = reinterpret_cast<uintptr_t*>(frame[0]);
        if (next <= frame)
        {
            break;
        }
        frame = next;
    }
#else
    (void)context;
#endif
    ::signal(signal, SIG_DFL);
    ::raise(signal);
}

inline void install()
{
    // The handler runs on its own stack so it works after a stack overflow.
    static std::array<char, 1 << 16> altStack{};
    stack_t ss{};
    ss.ss_sp = altStack.data();
    ss.ss_size = altStack.size();
    sigaltstack(&ss, nullptr);
    struct sigaction action{};
    action.sa_sigaction = handler;
    action.sa_flags = SA_SIGINFO | SA_ONSTACK;
    sigemptyset(&action.sa_mask);
    sigaction(SIGSEGV, &action, nullptr);
    sigaction(SIGBUS, &action, nullptr);
    sigaction(SIGABRT, &action, nullptr);
}

} // namespace crash_trace

// Installs the reporter when the test binary starts.
#define INSTALL_CRASH_TRACE()                                                  \
    namespace                                                                  \
    {                                                                          \
    const bool crashTraceInstalled = []() {                                    \
        crash_trace::install();                                                \
        return true;                                                           \
    }();                                                                       \
    }
