#pragma once
#include "model/MeshDB.h"
#include <unordered_set>
#include <vector>

struct MeshUploadData {
    std::vector<GPUVertex> vertices;
    std::vector<uint32_t> indices;
    std::vector<GPUEdgeVertex> edgeVertices;
};

class MeshBuffer {
public:
    MeshBuffer() = default;
    ~MeshBuffer() = default;

    void Upload(const MeshDB& db);
    static MeshUploadData BuildUploadData(const MeshDB& db);
    void UploadPrepared(const MeshUploadData& data);
    void Destroy();

    // 面绘制
    void DrawMesh() const;

    // 边渲染（彩色，含 compactID 和 edgeType）
    void DrawEdgesColored() const;

    // 边 Picking（所有边，用 compactID 编码颜色）
    void DrawEdgesPicking() const;

    bool IsReady()       const { return m_faceVAO != 0; }
    int  VertexCount()   const { return m_vertCount; }
    int  TriangleCount() const { return m_indexCount / 3; }
    int  EdgeVertCount() const { return m_edgeVertCount; }

private:
    void UploadEdgeBuffer(const std::vector<GPUEdgeVertex>& everts);

    // 面
    unsigned int m_faceVAO = 0;
    unsigned int m_faceVBO = 0;
    unsigned int m_faceEBO = 0;
    int          m_indexCount = 0;
    int          m_vertCount = 0;

    // 边（统一 VAO，GPUEdgeVertex，支持彩色和 picking）
    unsigned int m_edgeVAO = 0;
    unsigned int m_edgeVBO = 0;
    int          m_edgeVertCount = 0;
};
