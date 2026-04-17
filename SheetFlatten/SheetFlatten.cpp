// SheetFlatten.cpp
//
// 三种使用方式：
//   1. 命令行传参：     SheetFlatten.exe <step路径> <dxf路径>
//   2. 无参数交互运行： SheetFlatten.exe
//   3. 集成到 CogniCAE：调用 RunSheetFlatten(doc, dxfPath)，不经过 main()

#include "SheetFlattenCore.h"
#include <iostream>
#include <string>
using namespace std;

// ─────────────────────────────────────────────────────────────────────────────
// 核心公共接口：供 CogniCAE 直接调用（方式3）
// 传入已加载好的 OCC Document，跳过文件读取步骤
// ─────────────────────────────────────────────────────────────────────────────
int RunSheetFlatten(const Handle(TDocStd_Document)& document,
    const string& dxfPath)
{
    vector<Standard_Integer> slotListId;
    vector<Standard_Integer> sliceListId;

    SheetFlattenCore core;
    core.setdoc(document);          // 直接注入 Document，不调用 Read()
    core.setSoltListId(slotListId);
    core.setSplitListId(sliceListId);
    core.setDxfPath(dxfPath);

    return core.Perform();
}

// ─────────────────────────────────────────────────────────────────────────────
// 从文件路径运行（方式1 / 方式2 的内部实现）
// ─────────────────────────────────────────────────────────────────────────────
static int RunFromFile(const string& stepPath, const string& dxfPath)
{
    vector<Standard_Integer> slotListId;
    vector<Standard_Integer> sliceListId;

    SheetFlattenCore core;
    core.setSoltListId(slotListId);
    core.setSplitListId(sliceListId);
    core.setDxfPath(dxfPath);

    cout << "读取模型: " << stepPath << endl;
    if (!core.Read(stepPath))
    {
        cerr << "错误：无法读取文件 " << stepPath << endl;
        return 1;
    }

    cout << "展开计算中..." << endl;
    return core.Perform();
}

// ─────────────────────────────────────────────────────────────────────────────
// main() 仅在独立运行时编译（方式1 / 方式2）
// 集成到 CogniCAE 后，定义 SHEETFLATTEN_LIB 宏即可屏蔽 main()
// ─────────────────────────────────────────────────────────────────────────────
#ifndef SHEETFLATTEN_LIB

static void printUsage(const char* prog)
{
    cerr << "用法: " << prog
        << " <STEP文件路径> <DXF输出路径>" << endl;
    cerr << "示例: " << prog
        << " \"D:\\1_work\\model\\sheet_20.step\""
        << " \"D:\\1_work\\result.dxf\""
        << endl;
}

int main(int argc, char* argv[])
{
    string stepPath, dxfPath;

    if (argc == 3)
    {
        stepPath = argv[1];
        dxfPath = argv[2];
    }
    else if (argc == 1)
    {
        cout << "请输入 STEP 文件路径: ";
        getline(cin, stepPath);
        cout << "请输入 DXF  输出路径: ";
        getline(cin, dxfPath);
    }
    else
    {
        printUsage(argv[0]);
        return 2;
    }

    if (stepPath.empty() || dxfPath.empty())
    {
        cerr << "错误：路径不能为空" << endl;
        printUsage(argv[0]);
        return 2;
    }

    int ret = RunFromFile(stepPath, dxfPath);

    if (ret == 0)
        cout << "完成，输出: " << dxfPath << endl;
    else
        cerr << "展开失败，错误码: " << ret << endl;

    return ret;
}

#endif // SHEETFLATTEN_LIB