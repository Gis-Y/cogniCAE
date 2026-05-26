#pragma once

#include "model/valve/ValveSpec.h"

#include <string>
#include <vector>

namespace valve {

enum class ValveValidationSeverity {
    Info,
    Warning,
    Error
};

struct ValveValidationMessage {
    ValveValidationSeverity severity = ValveValidationSeverity::Info;
    std::string field;
    std::string message;
};

struct ValveValidationResult {
    std::vector<ValveValidationMessage> messages;

    bool HasErrors() const;
    bool IsOk() const { return !HasErrors(); }
    std::string Summary() const;
};

class ValveValidator {
public:
    static ValveValidationResult Validate(const ValveSpec& spec);
};

} // namespace valve
