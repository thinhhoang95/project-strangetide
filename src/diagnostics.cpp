#include "strangetide/diagnostics.hpp"

#include <sstream>

namespace strangetide {

void Diagnostics::add(Severity severity, std::string code, std::string message, std::string source_id) {
    items_.push_back(Diagnostic{severity, std::move(code), std::move(message), std::move(source_id)});
}

void Diagnostics::error(std::string code, std::string message, std::string source_id) {
    add(Severity::Error, std::move(code), std::move(message), std::move(source_id));
}

void Diagnostics::warning(std::string code, std::string message, std::string source_id) {
    add(Severity::Warning, std::move(code), std::move(message), std::move(source_id));
}

void Diagnostics::info(std::string code, std::string message, std::string source_id) {
    add(Severity::Info, std::move(code), std::move(message), std::move(source_id));
}

bool Diagnostics::has_errors() const { return first_error() != nullptr; }

const Diagnostic* Diagnostics::first_error() const {
    for (const auto& d : items_) {
        if (d.severity == Severity::Error) return &d;
    }
    return nullptr;
}

bool Diagnostics::contains(std::string_view code) const {
    for (const auto& d : items_) {
        if (d.code == code) return true;
    }
    return false;
}

std::string Diagnostics::to_string() const {
    std::ostringstream os;
    for (const auto& d : items_) {
        const char* sev = d.severity == Severity::Error     ? "error"
                          : d.severity == Severity::Warning ? "warning"
                                                            : "info";
        os << sev << " [" << d.code << "] " << d.message;
        if (!d.source_id.empty()) os << " (at " << d.source_id << ")";
        os << '\n';
    }
    return os.str();
}

void Diagnostics::append(const Diagnostics& other) {
    items_.insert(items_.end(), other.items_.begin(), other.items_.end());
}

}  // namespace strangetide
