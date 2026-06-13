#include "model/valve/ValveAssemblyBuilder.h"
#include "model/valve/ValveDrawingGenerator.h"
#include "model/valve/ValveProfileRepository.h"
#include "model/valve/ValveValidator.h"

#include <algorithm>
#include <cctype>
#include <iostream>
#include <string>
#include <vector>

namespace {

std::string Lowercase(std::string text)
{
    std::transform(text.begin(), text.end(), text.begin(),
        [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
    return text;
}

bool LooksLikeGlbPath(const std::string& text)
{
    if (text == "-") return true;
    const std::string lower = Lowercase(text);
    return lower.size() >= 4 && lower.substr(lower.size() - 4) == ".glb";
}

} // namespace

int main(int argc, char* argv[])
{
    if (argc < 3 || argc > 5) {
        std::cerr << "Usage: ValveGeneratorSmoke <output.step> <output.dxf|-> [output.glb|-] [bom-item-no-or-description]" << std::endl;
        return 1;
    }

    const std::string stepPath = argv[1];
    const std::string dxfPath = argv[2];
    std::string glbPath;
    std::string partFilter;
    if (argc == 4) {
        if (LooksLikeGlbPath(argv[3])) {
            glbPath = argv[3];
        }
        else {
            partFilter = argv[3];
        }
    }
    else if (argc == 5) {
        glbPath = argv[3];
        partFilter = argv[4];
    }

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

    if (!glbPath.empty() && glbPath != "-") {
        if (!valve::ValveAssemblyBuilder::WriteGlb(assembly.document, glbPath, &error)) {
            std::cerr << error << std::endl;
            return 7;
        }
    }

    std::cout << "Generated STEP: " << stepPath << std::endl;
    if (dxfPath != "-") {
        std::cout << "Generated DXF : " << dxfPath << std::endl;
    }
    if (!glbPath.empty() && glbPath != "-") {
        std::cout << "Generated GLB : " << glbPath << std::endl;
    }
    return 0;
}
