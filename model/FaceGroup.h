#pragma once
#include <vector>
#include <string>
#include <cstdint>
#include <array>
#include <cfloat>

// 边类型
enum EdgeCategory { EC_FREE = 0, EC_INNER = 1, EC_SHARED = 2 };

// 全局边条目（跨面去重）
struct EdgeEntry {
    int occID = 0;
    int compactID = 0;    // 1-based，picking 编码用
    int edgeType = EC_FREE;
    std::vector<float> positions; // xyz 对，长度 = 6 * numSegments
};

// Per-face mesh
struct FaceData {
    std::vector<float>    positions;
    std::vector<float>    normals;
    std::vector<uint32_t> indices;
    std::array<float, 3>  color = { 0.78f, 0.78f, 0.78f };

    // 渲染用平坦数组
    std::vector<float> freeEdges;
    std::vector<float> innerEdges;
    std::vector<float> sharedEdges;

    // 每条线段对应的 compactID（与平坦数组 1:1）
    std::vector<int> freeEdgeCompactIDs;
    std::vector<int> innerEdgeCompactIDs;
    std::vector<int> sharedEdgeCompactIDs;

    int         faceID = 0;
    std::string name;
    bool        hasColor = false;

    float bmin[3] = { FLT_MAX,  FLT_MAX,  FLT_MAX };
    float bmax[3] = { -FLT_MAX, -FLT_MAX, -FLT_MAX };

    bool IsEmpty() const { return positions.empty(); }
};

// 面顶点 GPU 布局: loc 0=pos 1=normal 2=color 3=faceIDf
#pragma pack(push, 1)
struct GPUVertex {
    float px, py, pz;
    float nx, ny, nz;
    float cr, cg, cb;
    float faceIDf;
};
#pragma pack(pop)
static_assert(sizeof(GPUVertex) == 40, "GPUVertex layout mismatch");

// 边顶点 GPU 布局: loc 0=pos 1=compactIDf 2=edgeTypef
#pragma pack(push, 1)
struct GPUEdgeVertex {
    float px, py, pz;
    float compactIDf;
    float edgeTypef;
};
#pragma pack(pop)
static_assert(sizeof(GPUEdgeVertex) == 20, "GPUEdgeVertex layout mismatch");
