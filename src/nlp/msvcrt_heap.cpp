// MinGW-only C++ runtime bridge for executables that link the CasADi wheel.
//
// The CasADi wheel's DLLs (libcasadi, its plugins, its libstdc++-6.dll) are
// built against MSVCRT; the local MinGW g++ 13 targets the UCRT. The two
// libstdc++ builds are not interchangeable (mbstate_t differs, so iostream and
// codecvt symbols differ), and the two C runtimes keep separate heaps. CasADi's
// C++ API passes heap objects both ways (std::vector, std::string, Dict), so:
//  - these executables link their own libstdc++/libgcc statically (no import
//    of the incompatible libstdc++ symbols), while CasADi loads its own runtime
//    from the casadi directory (first on PATH);
//  - every C++ allocation here goes to the MSVCRT heap, the heap CasADi's
//    libstdc++ uses, so an object allocated on one side can be freed on the
//    other. (Exceptions are freed by the throwing runtime's own cleanup.)
// Compiled into each executable that links strangetide_nlp (CMake INTERFACE
// source), never into strangetide_core.

#if defined(_WIN32) && defined(__GNUC__)

#include <windows.h>

#include <cstddef>
#include <new>

namespace {

struct MsvcrtHeap {
    using Alloc = void* (*)(std::size_t);
    using Release = void (*)(void*);
    using AlignedAlloc = void* (*)(std::size_t, std::size_t);
    Alloc alloc = nullptr;
    Release release = nullptr;
    AlignedAlloc aligned_alloc = nullptr;
    Release aligned_release = nullptr;
    MsvcrtHeap() {
        HMODULE m = LoadLibraryA("msvcrt.dll");
        alloc = reinterpret_cast<Alloc>(reinterpret_cast<void*>(GetProcAddress(m, "malloc")));
        release = reinterpret_cast<Release>(reinterpret_cast<void*>(GetProcAddress(m, "free")));
        aligned_alloc = reinterpret_cast<AlignedAlloc>(reinterpret_cast<void*>(GetProcAddress(m, "_aligned_malloc")));
        aligned_release = reinterpret_cast<Release>(reinterpret_cast<void*>(GetProcAddress(m, "_aligned_free")));
    }
};

MsvcrtHeap& heap() {
    static MsvcrtHeap h;
    return h;
}

void* allocate(std::size_t n) {
    void* p = heap().alloc(n ? n : 1);
    if (!p) throw std::bad_alloc();
    return p;
}

void* allocate_aligned(std::size_t n, std::align_val_t a) {
    void* p = heap().aligned_alloc(n ? n : 1, static_cast<std::size_t>(a));
    if (!p) throw std::bad_alloc();
    return p;
}

}  // namespace

void* operator new(std::size_t n) { return allocate(n); }
void* operator new[](std::size_t n) { return allocate(n); }
void* operator new(std::size_t n, const std::nothrow_t&) noexcept { return heap().alloc(n ? n : 1); }
void* operator new[](std::size_t n, const std::nothrow_t&) noexcept { return heap().alloc(n ? n : 1); }
void operator delete(void* p) noexcept {
    if (p) heap().release(p);
}
void operator delete[](void* p) noexcept {
    if (p) heap().release(p);
}
void operator delete(void* p, std::size_t) noexcept {
    if (p) heap().release(p);
}
void operator delete[](void* p, std::size_t) noexcept {
    if (p) heap().release(p);
}
void operator delete(void* p, const std::nothrow_t&) noexcept {
    if (p) heap().release(p);
}
void operator delete[](void* p, const std::nothrow_t&) noexcept {
    if (p) heap().release(p);
}
void* operator new(std::size_t n, std::align_val_t a) { return allocate_aligned(n, a); }
void* operator new[](std::size_t n, std::align_val_t a) { return allocate_aligned(n, a); }
void operator delete(void* p, std::align_val_t) noexcept {
    if (p) heap().aligned_release(p);
}
void operator delete[](void* p, std::align_val_t) noexcept {
    if (p) heap().aligned_release(p);
}
void operator delete(void* p, std::size_t, std::align_val_t) noexcept {
    if (p) heap().aligned_release(p);
}
void operator delete[](void* p, std::size_t, std::align_val_t) noexcept {
    if (p) heap().aligned_release(p);
}

#endif
