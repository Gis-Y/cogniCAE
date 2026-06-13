#ifndef TRANS_STEP_TO_PLY_TOOL_H
#define TRANS_STEP_TO_PLY_TOOL_H

#include <iostream>
#include <string>
#include <cstring>
#include <fstream>
inline bool processCommandLineExtended(int argc, char* argv[], std::string& inputFile, std::string& outputFile, bool& isTestMode, bool& alsoSTL);
inline void printHelp() {
        std::cout << "Usage: step2ply.exe -i <input_file_path> -o <output_file_path> [-t] [--also-stl]" << std::endl;
        std::cout << "Options:" << std::endl;
        std::cout << "  -i <file>    Input STEP file path" << std::endl;
        std::cout << "  -o <file>    Output PLY file path" << std::endl;
        std::cout << "  -t           Test mode (enable visualization)" << std::endl;
        std::cout << "  --also-stl   Also generate STL mesh file alongside PLY" << std::endl;
}

// 原有的三参数版本保持不变，用于向后兼容
inline bool processCommandLine(int argc, char* argv[], std::string& inputFile, std::string& outputFile, bool& isTestMode) {
        bool alsoSTL = false;
        return processCommandLineExtended(argc, argv, inputFile, outputFile, isTestMode, alsoSTL);
}

// 扩展版本的命令行参数处理函数
inline bool processCommandLineExtended(int argc, char* argv[], std::string& inputFile, std::string& outputFile, bool& isTestMode, bool& alsoSTL) {
        alsoSTL = false;
        
        for (int i = 1; i < argc; ++i) {
                if (strcmp(argv[i], "-h") == 0) {
                        printHelp();
                        return false;
                }
                else if (strcmp(argv[i], "-i") == 0 && i + 1 < argc) {
                        inputFile = argv[++i];
                }
                else if (strcmp(argv[i], "-o") == 0 && i + 1 < argc) {
                        outputFile = argv[++i];
                }
                else if (strcmp(argv[i], "-t") == 0) {
                        isTestMode = true;
                }
                else if (strcmp(argv[i], "--also-stl") == 0) {
                        alsoSTL = true;
                }
        }

        if (inputFile.empty() || outputFile.empty()) {
                std::cerr << "Invalid input or output path." << std::endl;
                printHelp();
                return false;
        }

        // ��������ļ��Ƿ����
        std::ifstream inFile(inputFile);
        if (!inFile) {
                std::cerr << "Input file does not exist: " << inputFile << std::endl;
                return false;
        }

        return true;
}

#endif