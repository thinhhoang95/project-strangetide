#include <iostream>

#include "strangetide/greeter.hpp"

int main(int argc, char* argv[]) {
    const char* name = argc > 1 ? argv[1] : "";
    std::cout << strangetide::greet(name) << '\n';
    return 0;
}
