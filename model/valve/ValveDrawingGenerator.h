#pragma once

#include "model/valve/ValveSpec.h"

#include <string>

namespace valve {

class ValveDrawingGenerator {
public:
    static bool WriteDxf(const ValveSpec& spec,
        const std::string& filePath,
        std::string* errorMessage = nullptr);
};

} // namespace valve
