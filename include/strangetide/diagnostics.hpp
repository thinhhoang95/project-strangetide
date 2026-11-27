#pragma once

// Explicit, machine-readable diagnostics. Loaders, the plan compiler and the
// solvers report problems here instead of throwing, so a caller can tell
// invalid input from an unsupported leg from an unreachable constraint.

#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace strangetide {

enum class Severity { Info, Warning, Error };

struct Diagnostic {
    Severity severity = Severity::Error;
    std::string code;       // stable identifier, e.g. "plan.unsupported_leg"
    std::string message;    // human-readable explanation
    std::string source_id;  // leg/restriction/file id the problem refers to
};

class Diagnostics {
public:
    void add(Severity severity, std::string code, std::string message, std::string source_id = {});
    void error(std::string code, std::string message, std::string source_id = {});
    void warning(std::string code, std::string message, std::string source_id = {});
    void info(std::string code, std::string message, std::string source_id = {});

    [[nodiscard]] bool has_errors() const;
    [[nodiscard]] bool empty() const { return items_.empty(); }
    [[nodiscard]] const std::vector<Diagnostic>& items() const { return items_; }
    [[nodiscard]] const Diagnostic* first_error() const;
    [[nodiscard]] bool contains(std::string_view code) const;
    [[nodiscard]] std::string to_string() const;

    void append(const Diagnostics& other);
    void clear() { items_.clear(); }

private:
    std::vector<Diagnostic> items_;
};

// Thrown only for programming errors and for convenience wrappers that turn a
// failed load into an exception.
class StrangetideError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

}  // namespace strangetide
