#include "SheetFlatten/SheetFlattenCore.h"

#include <iostream>
#include <string>
#include <vector>

int main(int argc, char* argv[])
{
    if (argc != 3) {
        std::cerr << "Usage: SheetFlattenSmoke <input.step> <output.dxf>" << std::endl;
        return 2;
    }

    const std::string stepPath = argv[1];
    const std::string dxfPath = argv[2];

    SheetFlattenCore core;
    core.setSoltListId(std::vector<Standard_Integer>{});
    core.setSplitListId(std::vector<Standard_Integer>{});
    core.setDxfPath(dxfPath);

    if (!core.Read(stepPath)) {
        std::cerr << "Failed to read STEP: " << stepPath << std::endl;
        return 1;
    }

    const int ret = core.Perform();
    if (ret != 0) {
        std::cerr << "Sheet flatten failed with code: " << ret << std::endl;
        return ret;
    }

    std::cout << "Generated DXF: " << dxfPath << std::endl;
    return 0;
}
