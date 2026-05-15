#include "model/ModelIO/ModelIO.h"

#include <fstream>
#include <iostream>
#include <string>

int main(int argc, char* argv[])
{
    if (argc != 3) {
        std::cerr << "Usage: StepJsonDump <input.step> <output.json>" << std::endl;
        return 1;
    }

    const std::string stepPath = argv[1];
    const std::string jsonPath = argv[2];

    ModelIO io;
    if (!io.Read(stepPath, GeomSTP)) {
        std::cerr << "Failed to read STEP: " << stepPath << std::endl;
        return 2;
    }

    io.Perform();
    const std::string json = io.GetJson();
    if (json.empty()) {
        std::cerr << "ModelIO returned empty JSON for: " << stepPath << std::endl;
        return 3;
    }

    std::ofstream out(jsonPath.c_str(), std::ios::out | std::ios::binary);
    if (!out.is_open()) {
        std::cerr << "Failed to open JSON output: " << jsonPath << std::endl;
        return 4;
    }

    out << json;
    return 0;
}
