// MinGW-only C++ runtime bridge for executables that link the CasADi wheel.
//
// The CasADi wheel's DLLs (libcasadi, its plugins, its libstdc++-6.dll) are
// built against MSVCRT; a UCRT-targeting MinGW g++ (Strawberry 13) is not. The
// two libstdc++ builds are not interchangeable (mbstate_t differs, so iostream
// and codecvt symbols differ), and the two C runtimes keep separate heaps.
// CasADi's C++ API passes heap objects both ways (std::vector, std::string,
// Dict), so:
//  - these executables link their own libstdc++/libgcc statically (no import
//    of the incompatible libstdc++ symbols), while CasADi loads its own runtime
//    from the casadi directory (first on PATH);
//  - every C++ allocation here goes to the MSVCRT heap, the heap CasADi's
//    libstdc++ uses, so an object allocated on one side can be freed on the
//    other. (Exceptions are freed by the throwing runtime's own cleanup.)
// Compiled into each executable that links strangetide_nlp (CMake INTERFACE
// source; only for a UCRT toolchain, and never into a shared library: see
// cmake/OptionalCasadi.cmake), never into strangetide_core.
//
// What the bridge does NOT make compatible (docs/milestone5_setup.md): stream
// and locale objects (std::ostream, std::istream, std::locale, FILE*) must never
// cross the CasADi API (no `std::cout << mx`, no Function::disp(std::cout));
// standard containers cross it only because both libstdc++ builds share their
// layout (same _GLIBCXX_USE_CXX11_ABI, no _GLIBCXX_DEBUG); exceptions thrown by
// CasADi are caught by type through the shared Itanium ABI. A mismatch in any
// of these is not detected at build time.
//
// Resolution of msvcrt.dll: msvcrt.dll is a system DLL already loaded in the
// process (libcasadi.dll and most system DLLs import it), so GetModuleHandleA
// finds it without taking the loader into LoadLibrary from inside operator new;
// LoadLibraryA is the fallback. The four entry points are kept in atomics
// (constant-initialized: no function-local static, no __cxa_guard on the
// allocation path), resolved on first use by whichever thread gets there (all
// resolve the same addresses). A missing DLL or entry point aborts with a
// message: an allocator cannot fail over to another heap.

#if defined(_WIN32) && defined(__GNUC__)

#include <windows.h>

#include <atomic>
#include <cstddef>
#include <cstdlib>
#include <new>

namespace {

using Alloc = void* (*)(std::size_t);
using Release = void (*)(void*);
using AlignedAlloc = void* (*)(std::size_t, std::size_t);

std::atomic<Alloc> g_alloc{nullptr};
std::atomic<Release> g_release{nullptr};
std::atomic<AlignedAlloc> g_aligned_alloc{nullptr};
std::atomic<Release> g_aligned_release{nullptr};

[[noreturn]] void fatal(const char* what) {
    // No allocation here: write straight to the standard error handle.
    const HANDLE h = GetStdHandle(STD_ERROR_HANDLE);
    if (h != nullptr && h != INVALID_HANDLE_VALUE) {
        DWORD n = 0;
        const char prefix[] = "strangetide msvcrt heap bridge: ";
        WriteFile(h, prefix, sizeof(prefix) - 1, &n, nullptr);
        DWORD len = 0;
        while (what[len] != '\0') ++len;
        WriteFile(h, what, len, &n, nullptr);
        WriteFile(h, "\n", 1, &n, nullptr);
    }
    std::abort();
}

void resolve() {
    HMODULE m = GetModuleHandleA("msvcrt.dll");
    if (m == nullptr) m = LoadLibraryA("msvcrt.dll");
    if (m == nullptr) fatal("msvcrt.dll is not available");
    auto get = [m](const char* name) {
        FARPROC p = GetProcAddress(m, name);
        if (p == nullptr) fatal(name);
        return reinterpret_cast<void*>(p);
    };
    g_aligned_release.store(reinterpret_cast<Release>(get("_aligned_free")), std::memory_order_relaxed);
    g_aligned_alloc.store(reinterpret_cast<AlignedAlloc>(get("_aligned_malloc")), std::memory_order_relaxed);
    g_release.store(reinterpret_cast<Release>(get("free")), std::memory_order_relaxed);
    // Published last: a thread that sees g_alloc sees the others.
    g_alloc.store(reinterpret_cast<Alloc>(get("malloc")), std::memory_order_release);
}

Alloc alloc_fn() {
    Alloc f = g_alloc.load(std::memory_order_acquire);
    if (f == nullptr) {
        resolve();
        f = g_alloc.load(std::memory_order_acquire);
    }
    return f;
}

void release(void* p) {
    if (p == nullptr) return;
    // Memory can only come from this bridge's malloc, so the table is resolved.
    alloc_fn();
    g_release.load(std::memory_order_relaxed)(p);
}

void release_aligned(void* p) {
    if (p == nullptr) return;
    alloc_fn();
    g_aligned_release.load(std::memory_order_relaxed)(p);
}

// The C++ allocation loop: retry through the installed new_handler, throw
// std::bad_alloc when there is none.
void* allocate(std::size_t n) {
    const Alloc f = alloc_fn();
    for (;;) {
        if (void* p = f(n != 0 ? n : 1)) return p;
        const std::new_handler h = std::get_new_handler();
        if (h == nullptr) throw std::bad_alloc();
        h();
    }
}

void* allocate_aligned(std::size_t n, std::align_val_t a) {
    alloc_fn();
    const AlignedAlloc f = g_aligned_alloc.load(std::memory_order_relaxed);
    for (;;) {
        if (void* p = f(n != 0 ? n : 1, static_cast<std::size_t>(a))) return p;
        const std::new_handler h = std::get_new_handler();
        if (h == nullptr) throw std::bad_alloc();
        h();
    }
}

void* allocate_nothrow(std::size_t n) noexcept {
    try {
        return allocate(n);
    } catch (...) {
        return nullptr;
    }
}

void* allocate_aligned_nothrow(std::size_t n, std::align_val_t a) noexcept {
    try {
        return allocate_aligned(n, a);
    } catch (...) {
        return nullptr;
    }
}

}  // namespace

void* operator new(std::size_t n) { return allocate(n); }
void* operator new[](std::size_t n) { return allocate(n); }
void* operator new(std::size_t n, const std::nothrow_t&) noexcept { return allocate_nothrow(n); }
void* operator new[](std::size_t n, const std::nothrow_t&) noexcept { return allocate_nothrow(n); }
void operator delete(void* p) noexcept { release(p); }
void operator delete[](void* p) noexcept { release(p); }
void operator delete(void* p, std::size_t) noexcept { release(p); }
void operator delete[](void* p, std::size_t) noexcept { release(p); }
void operator delete(void* p, const std::nothrow_t&) noexcept { release(p); }
void operator delete[](void* p, const std::nothrow_t&) noexcept { release(p); }

void* operator new(std::size_t n, std::align_val_t a) { return allocate_aligned(n, a); }
void* operator new[](std::size_t n, std::align_val_t a) { return allocate_aligned(n, a); }
void* operator new(std::size_t n, std::align_val_t a, const std::nothrow_t&) noexcept {
    return allocate_aligned_nothrow(n, a);
}
void* operator new[](std::size_t n, std::align_val_t a, const std::nothrow_t&) noexcept {
    return allocate_aligned_nothrow(n, a);
}
void operator delete(void* p, std::align_val_t) noexcept { release_aligned(p); }
void operator delete[](void* p, std::align_val_t) noexcept { release_aligned(p); }
void operator delete(void* p, std::size_t, std::align_val_t) noexcept { release_aligned(p); }
void operator delete[](void* p, std::size_t, std::align_val_t) noexcept { release_aligned(p); }
void operator delete(void* p, std::align_val_t, const std::nothrow_t&) noexcept { release_aligned(p); }
void operator delete[](void* p, std::align_val_t, const std::nothrow_t&) noexcept { release_aligned(p); }

#endif
