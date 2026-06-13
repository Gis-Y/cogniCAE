#pragma once

#include "model/valve/ValveSpec.h"

#include <TDocStd_Document.hxx>

#include <string>
#include <vector>

namespace valve {

struct ValveAssemblyResult {
    Handle(TDocStd_Document) document;
    std::vector<std::string> warnings;

    bool IsValid() const { return !document.IsNull(); }
};

class ValveAssemblyBuilder {
public:
    static ValveAssemblyResult Build(const ValveSpec& spec);
    static bool WriteStep(const Handle(TDocStd_Document)& document,
        const std::string& filePath,
        std::string* errorMessage = nullptr);
    static bool WriteGlb(const Handle(TDocStd_Document)& document,
        const std::string& filePath,
        std::string* errorMessage = nullptr);
};

} // namespace valve
