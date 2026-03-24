#pragma once
#include "model/MeshDB.h"
#include <vector>

class MeshBuffer {
public:
    MeshBuffer() = default;
    ~MeshBuffer() = default;

    void Upload(const MeshDB& db);
    void Destroy();

    void DrawMesh() const;
    void DrawEdges(bool freeE, bool innerE, bool sharedE) const;

    bool IsReady()      const { return m_faceVAO != 0; }
    int  VertexCount()  const { return m_vertCount; }
    int  TriangleCount()const { return m_indexCount / 3; }

private:
    void UploadEdgeBuffer(unsigned int& vao, unsigned int& vbo,
        const std::vector<float>& data);

    unsigned int m_faceVAO = 0;
    unsigned int m_faceVBO = 0;
    unsigned int m_faceEBO = 0;
    int          m_indexCount = 0;
    int          m_vertCount = 0;

    unsigned int m_edgeVAO[3] = {};
    unsigned int m_edgeVBO[3] = {};
    int          m_edgeVerts[3] = {};
};