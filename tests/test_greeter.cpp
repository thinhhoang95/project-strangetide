// Minimal dependency-free test runner. Swap for GoogleTest/Catch2 when needed.
#include <iostream>
#include <string>

#include "strangetide/greeter.hpp"

namespace {
int failures = 0;

void check(bool condition, const std::string& message) {
    if (!condition) {
        std::cerr << "FAIL: " << message << '\n';
        ++failures;
    }
}
} // namespace

int main() {
    check(strangetide::greet("Ada") == "Hello, Ada!", "greet with name");
    check(strangetide::greet("") == "Hello, world!", "greet with empty name");

    if (failures == 0) {
        std::cout << "All tests passed\n";
    }
    return failures == 0 ? 0 : 1;
}
