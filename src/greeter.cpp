#include "strangetide/greeter.hpp"

namespace strangetide {

std::string greet(std::string_view name) {
    std::string result = "Hello, ";
    result += name.empty() ? std::string_view{"world"} : name;
    result += "!";
    return result;
}

} // namespace strangetide
