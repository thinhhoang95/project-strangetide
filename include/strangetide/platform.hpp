#pragma once

// Process-level performance settings.

namespace strangetide {

// Ask the operating system to run this process at full CPU performance. On
// Windows 11, a long computation in a process without a foreground window
// (a CLI, a test runner, a service, a Python worker) is put under power
// throttling (EcoQoS) after a few seconds: it moves to efficiency cores or
// lower clocks, and on a hybrid CPU the same rollout then runs 3-4x slower.
// This opts the process out. A no-op elsewhere. Returns whether the request
// was applied. Call it once at startup (the strangetide CLI and tests do).
bool request_full_cpu_performance();

}  // namespace strangetide
