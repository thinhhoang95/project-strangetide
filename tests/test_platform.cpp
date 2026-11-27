// Process performance: the test runner opts out of Windows power throttling
// before any test runs, so timings and the optimizer's wall-time budgets are
// not distorted by EcoQoS (a 3-4x slowdown of long computations on hybrid CPUs).

#include "strangetide/platform.hpp"
#include "test_helpers.hpp"

namespace {
const bool kFullPerformance = strangetide::request_full_cpu_performance();
}  // namespace

TEST_CASE("The process asks for full CPU performance", "[platform]") {
#ifdef _WIN32
    CHECK(kFullPerformance);
    CHECK(strangetide::request_full_cpu_performance());  // idempotent
#else
    CHECK_FALSE(kFullPerformance);  // a no-op elsewhere
#endif
}
