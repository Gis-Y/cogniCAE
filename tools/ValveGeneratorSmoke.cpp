#include "model/valve/ValveAssemblyBuilder.h"
#include "model/valve/ValveDrawingGenerator.h"
#include "model/valve/ValveProfileRepository.h"
#include "model/valve/ValveValidator.h"

#include <algorithm>
#include <iostream>
#include <string>
#include <vector>

int main(int argc, char* argv[])
{
    if (argc != 3 && argc != 4) {
        std::cerr << "Usage: ValveGeneratorSmoke <output.step> <output.dxf|-> [bom-item-no-or-description]" << std::endl;
        return 1;
    }

    const std::string stepPath = argv[1];
    const std::string dxfPath = argv[2];
    const std::string partFilter = argc == 4 ? argv[3] : "";

    valve::ValveSpec spec = valve::ValveProfileRepository::DefaultProfile();
    const valve::ValveValidationResult validation = valve::ValveValidator::Validate(spec);
    std::cout << validation.Summary() << std::endl;
    if (!validation.IsOk()) {
        return 2;
    }

    if (!partFilter.empty()) {
        std::vector<valve::ValveBomItem> filtered;
        std::copy_if(spec.bom.begin(), spec.bom.end(), std::back_inserter(filtered),
            [&partFilter](const valve::ValveBomItem& item) {
                return item.itemNo == partFilter || item.description == partFilter;
            });

        if (filtered.empty()) {
            std::cerr << "No BOM item matched: " << partFilter << std::endl;
            return 6;
        }

        spec.title += " - Single Part";
        spec.bom = std::move(filtered);
        std::cout << "Generating single BOM item: " << spec.bom.front().itemNo
                  << " " << spec.bom.front().description << std::endl;
    }

    valve::ValveAssemblyResult assembly = valve::ValveAssemblyBuilder::Build(spec);
    for (const std::string& warning : assembly.warnings) {
        std::cerr << "[ASSEMBLY WARN] " << warning << std::endl;
    }
    if (!assembly.IsValid()) {
        std::cerr << "Failed to build valve assembly." << std::endl;
        return 3;
    }

    std::string error;
    if (!valve::ValveAssemblyBuilder::WriteStep(assembly.document, stepPath, &error)) {
        std::cerr << error << std::endl;
        return 4;
    }

    if (dxfPath != "-") {
        if (!valve::ValveDrawingGenerator::WriteDxf(spec, dxfPath, &error)) {
            std::cerr << error << std::endl;
            return 5;
        }
    }

    std::cout << "Generated STEP: " << stepPath << std::endl;
    if (dxfPath != "-") {
        std::cout << "Generated DXF : " << dxfPath << std::endl;
    }
    return 0;
}
