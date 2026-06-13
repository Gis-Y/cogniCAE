/***********************************************************************
 * 头文件功能:
 *      此头文件提供了用于处理PLY二进制文件的函数和相关数据结构。
 *      主要功能包括将自定义的三角片网格数据结构(triangle_part_t)
 *      写入PLY二进制文件，以及从PLY二进制文件中读取数据并填充
 *      到三角片网格数据结构中。
 *
 * 作者信息:
 *      作者姓名: 张向奎
 *      作者邮箱: zhangxk@dlut.edu.cn
 *      作者电话: 13614112028
 *
 * 代码声明:
 *      此头文件中的代码由抖音豆包AI引擎在作者引导下生成。
 *      本代码基于原始需求进行开发和改进，继承了相关设计思路
 *      和功能目标。
 ***********************************************************************/
#ifndef PLY_IO_GUID_2F74C3A019B14F4298935D9F089E86B2
#define PLY_IO_GUID_2F74C3A019B14F4298935D9F089E86B2

#include <cstdint>

#include <iostream>
#include <fstream>
#include <vector>
#include <string>
#include <cstring>
#include <cstdint>

namespace std {
        typedef float float32_t;
}

namespace dcip_ply {
    // 结构体用于存储三角片网格信息
    struct triangle_part_t {
        std::vector<float> points; //顶点信息
        std::vector<float> vertexNormals; //顶点法线
        std::vector<int> triangles; //三角片索引
    };

    // 枚举类型用于表示文件头解析的不同状态
    enum class PlyHeaderState {
        INITIAL,
        FOUND_PLY,
        FOUND_FORMAT,
        FOUND_ELEMENT_VERTEX,
        FOUND_ELEMENT_FACE,
        FOUND_END_HEADER
    };

    // 函数用于解析PLY文件头
    bool parsePLYHeader(std::ifstream& infile, size_t& numVertices,
        size_t& numFaces) {
        PlyHeaderState state = PlyHeaderState::INITIAL;
        std::string line;
        while (std::getline(infile, line)) {
            switch (state) {
            case PlyHeaderState::INITIAL:
                if (line == "ply") {
                    state = PlyHeaderState::FOUND_PLY;
                }
                else {
                    return false;
                }
                break;
            case PlyHeaderState::FOUND_PLY:
                if (line.find("format") == 0) {
                    state = PlyHeaderState::FOUND_FORMAT;
                }
                else {
                    return false;
                }
                break;
            case PlyHeaderState::FOUND_FORMAT:
                if (line.find("element vertex") == 0) {
                    sscanf(line.c_str(), "element vertex %zu", &numVertices);
                    state = PlyHeaderState::FOUND_ELEMENT_VERTEX;
                }
                else {
                    return false;
                }
                break;
            case PlyHeaderState::FOUND_ELEMENT_VERTEX:
                if (line.find("element face") == 0) {
                    sscanf(line.c_str(), "element face %zu", &numFaces);
                    state = PlyHeaderState::FOUND_ELEMENT_FACE;
                }
                break;
            case PlyHeaderState::FOUND_ELEMENT_FACE:
                if (line == "end_header") {
                    return true;
                }
                break;
            }
        }
        return false;
    }

    // 如果系统没有htonl函数，自己实现
    inline uint32_t htonl(uint32_t hostlong) {
        uint32_t result = 0;
        result |= (hostlong & 0xFF) << 24;
        result |= ((hostlong >> 8) & 0xFF) << 16;
        result |= ((hostlong >> 16) & 0xFF) << 8;
        result |= (hostlong >> 24) & 0xFF;
        return result;
    }

    // 如果系统没有ntohl函数，自己实现
    inline uint32_t ntohl(uint32_t netlong) {
        return htonl(netlong);
    }

    // 函数用于将triangle_part_t结构体表示的网格数据写入PLY二进制文件
    // 参数:
    //      filename[输入]：要写入的PLY二进制文件的路径和文件名
    //      mesh[输入]：包含三角片网格信息的triangle_part_t结构体
    // 返回值:
    //      如果文件成功打开并写入数据，则返回true；否则返回false
    inline bool writePLYBinary(const std::string& filename,
        const triangle_part_t& mesh) {
        std::ofstream outfile(filename, std::ios::binary);
        if (!outfile) return false;

        // PLY文件头
        outfile << "ply\n";
        outfile << "format binary_big_endian 1.0\n";
        outfile << "element vertex " << mesh.points.size() / 3 << "\n";
        outfile << "property float32 x\n";
        outfile << "property float32 y\n";
        outfile << "property float32 z\n";
        outfile << "property float32 nx\n";
        outfile << "property float32 ny\n";
        outfile << "property float32 nz\n";
        outfile << "element face " << mesh.triangles.size() / 3 << "\n";
        outfile << "property list uint8 int32 vertex_indices\n";
        outfile << "end_header\n";

        // 写入顶点数据（坐标和法线）
        for (size_t i = 0; i < mesh.points.size(); i += 3) {
            std::float32_t x = mesh.points[i];
            std::float32_t y = mesh.points[i + 1];
            std::float32_t z = mesh.points[i + 2];
            std::float32_t nx = mesh.vertexNormals[i];
            std::float32_t ny = mesh.vertexNormals[i + 1];
            std::float32_t nz = mesh.vertexNormals[i + 2];
            uint32_t x_big = htonl(*reinterpret_cast<uint32_t*>(&x));
            uint32_t y_big = htonl(*reinterpret_cast<uint32_t*>(&y));
            uint32_t z_big = htonl(*reinterpret_cast<uint32_t*>(&z));
            uint32_t nx_big = htonl(*reinterpret_cast<uint32_t*>(&nx));
            uint32_t ny_big = htonl(*reinterpret_cast<uint32_t*>(&ny));
            uint32_t nz_big = htonl(*reinterpret_cast<uint32_t*>(&nz));
            outfile.write(reinterpret_cast<const char*>(&x_big), sizeof(uint32_t));
            outfile.write(reinterpret_cast<const char*>(&y_big), sizeof(uint32_t));
            outfile.write(reinterpret_cast<const char*>(&z_big), sizeof(uint32_t));
            outfile.write(reinterpret_cast<const char*>(&nx_big), sizeof(uint32_t));
            outfile.write(reinterpret_cast<const char*>(&ny_big), sizeof(uint32_t));
            outfile.write(reinterpret_cast<const char*>(&nz_big), sizeof(uint32_t));
        }

        // 写入面数据（三角形索引）
        for (size_t i = 0; i < mesh.triangles.size(); i += 3) {
            std::int8_t numVertices = 3;
            outfile.write(reinterpret_cast<const char*>(&numVertices), sizeof(std::int8_t));
            uint32_t index1_big = htonl(static_cast<uint32_t>(mesh.triangles[i]));
            uint32_t index2_big = htonl(static_cast<uint32_t>(mesh.triangles[i + 1]));
            uint32_t index3_big = htonl(static_cast<uint32_t>(mesh.triangles[i + 2]));
            outfile.write(reinterpret_cast<const char*>(&index1_big), sizeof(uint32_t));
            outfile.write(reinterpret_cast<const char*>(&index2_big), sizeof(uint32_t));
            outfile.write(reinterpret_cast<const char*>(&index3_big), sizeof(uint32_t));
        }

        outfile.close();
        return true;
    }

    // 函数用于从PLY二进制文件中读取数据并填充到triangle_part_t结构体中
    // 参数:
    //      filename[输入]：要读取的PLY二进制文件的路径和文件名
    //      mesh[输入/输出]：用于存储读取到的三角片网格信息的triangle_part_t
    //      结构体，函数执行前可用于传入初始数据（如果有），执行后将被填充数据
    // 返回值:
    //      如果文件成功打开并读取数据，则返回true；否则返回false
    inline bool readPLYBinary(const std::string& filename,
        triangle_part_t& mesh) {
        std::ifstream infile(filename, std::ios::binary);
        if (!infile) return false;

        size_t numVertices, numFaces;
        if (!parsePLYHeader(infile, numVertices, numFaces)) {
            return false;
        }

        mesh.points.resize(numVertices * 3);
        mesh.vertexNormals.resize(numVertices * 3);
        mesh.triangles.resize(numFaces * 3);

        // 读取顶点数据（坐标和法线）
        for (size_t i = 0; i < numVertices; ++i) {
            uint32_t x_big, y_big, z_big, nx_big, ny_big, nz_big;
            infile.read(reinterpret_cast<char*>(&x_big), sizeof(uint32_t));
            infile.read(reinterpret_cast<char*>(&y_big), sizeof(uint32_t));
            infile.read(reinterpret_cast<char*>(&z_big), sizeof(uint32_t));
            infile.read(reinterpret_cast<char*>(&nx_big), sizeof(uint32_t));
            infile.read(reinterpret_cast<char*>(&ny_big), sizeof(uint32_t));
            infile.read(reinterpret_cast<char*>(&nz_big), sizeof(uint32_t));

            auto temp = ntohl(x_big);

                                  std::float32_t x = *reinterpret_cast<std::float32_t*>(&temp/*ntohl(x_big)*/);
            temp = ntohl(y_big);  std::float32_t y = *reinterpret_cast<std::float32_t*>(&temp/*ntohl(y_big)*/);
            temp = ntohl(z_big);  std::float32_t z = *reinterpret_cast<std::float32_t*>(&temp/*ntohl(z_big)*/);
            temp = ntohl(nx_big); std::float32_t nx = *reinterpret_cast<std::float32_t*>(&temp/*ntohl(nx_big)*/);
            temp = ntohl(ny_big); std::float32_t ny = *reinterpret_cast<std::float32_t*>(&temp/*ntohl(ny_big)*/);
            temp = ntohl(nz_big); std::float32_t nz = *reinterpret_cast<std::float32_t*>(&temp/*ntohl(nz_big)*/);
            mesh.points[3 * i] = x;
            mesh.points[3 * i + 1] = y;
            mesh.points[3 * i + 2] = z;
            mesh.vertexNormals[3 * i] = nx;
            mesh.vertexNormals[3 * i + 1] = ny;
            mesh.vertexNormals[3 * i + 2] = nz;
        }

        // 读取面数据（三角形索引）
        for (size_t i = 0; i < numFaces; ++i) {
            std::int8_t numVertices;
            infile.read((char*)&numVertices, sizeof(std::int8_t));
            uint32_t index1_big, index2_big, index3_big;
            infile.read(reinterpret_cast<char*>(&index1_big), sizeof(uint32_t));
            infile.read(reinterpret_cast<char*>(&index2_big), sizeof(uint32_t));
            infile.read(reinterpret_cast<char*>(&index3_big), sizeof(uint32_t));
            int32_t index1 = static_cast<int32_t>(ntohl(index1_big));
            int32_t index2 = static_cast<int32_t>(ntohl(index2_big));
            int32_t index3 = static_cast<int32_t>(ntohl(index3_big));
            mesh.triangles[3 * i] = index1;
            mesh.triangles[3 * i + 1] = index2;
            mesh.triangles[3 * i + 2] = index3;
        }

        infile.close();
        return true;
    }
}

#endif // PLY_IO_GUID_2F74C3A019B14F4298935D9F089E86B2