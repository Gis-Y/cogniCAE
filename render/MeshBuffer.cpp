#include "MeshBuffer.h"
#include "model/FaceGroup.h"
#include <QOpenGLFunctions_3_3_Core>
#include <QOpenGLContext>
#include <cstddef>

static QOpenGLFunctions_3_3_Core* GL() {
    auto* ctx = QOpenGLContext::currentContext();
    if (!ctx) return nullptr;
    static QOpenGLFunctions_3_3_Core* s_funcs = nullptr;
    static QOpenGLContext* s_ctx = nullptr;
    if (s_ctx != ctx) {
        auto* f = ctx->versionFunctions<QOpenGLFunctions_3_3_Core>();
        if (!f) return nullptr;
        f->initializeOpenGLFunctions();
        s_funcs = f; s_ctx = ctx;
    }
    return s_funcs;
}

MeshUploadData MeshBuffer::BuildUploadData(const MeshDB& db) {
    MeshUploadData data;
    size_t vertexCount = 0;
    size_t indexCount = 0;
    size_t edgeVertexCount = 0;

    for (const auto& [faceID, fd] : db.GetAll()) {
        if (fd.IsEmpty()) continue;
        vertexCount += fd.positions.size() / 3;
        indexCount += fd.indices.size();
    }
    for (const auto& [compactID, ee] : db.GetAllEdges()) {
        edgeVertexCount += (ee.positions.size() / 6) * 2;
    }

    data.vertices.reserve(vertexCount);
    data.indices.reserve(indexCount);
    data.edgeVertices.reserve(edgeVertexCount);

    for (const auto& [faceID, fd] : db.GetAll()) {
        if (fd.IsEmpty()) continue;
        uint32_t off = (uint32_t)data.vertices.size();
        int nv = (int)(fd.positions.size() / 3);
        for (int v = 0; v < nv; ++v) {
            GPUVertex gv;
            gv.px = fd.positions[v * 3 + 0]; gv.py = fd.positions[v * 3 + 1]; gv.pz = fd.positions[v * 3 + 2];
            gv.nx = fd.normals[v * 3 + 0];   gv.ny = fd.normals[v * 3 + 1];   gv.nz = fd.normals[v * 3 + 2];
            gv.cr = fd.color[0]; gv.cg = fd.color[1]; gv.cb = fd.color[2];
            gv.faceIDf = (float)faceID;
            data.vertices.push_back(gv);
        }
        for (auto i : fd.indices) data.indices.push_back(i + off);
    }

    for (const auto& [compactID, ee] : db.GetAllEdges()) {
        int numSeg = (int)(ee.positions.size() / 6);
        float cIDf = (float)compactID;
        float typef = (float)ee.edgeType;
        for (int s = 0; s < numSeg; ++s) {
            GPUEdgeVertex va, vb;
            va.px = ee.positions[s * 6 + 0]; va.py = ee.positions[s * 6 + 1]; va.pz = ee.positions[s * 6 + 2];
            va.compactIDf = cIDf; va.edgeTypef = typef;
            vb.px = ee.positions[s * 6 + 3]; vb.py = ee.positions[s * 6 + 4]; vb.pz = ee.positions[s * 6 + 5];
            vb.compactIDf = cIDf; vb.edgeTypef = typef;
            data.edgeVertices.push_back(va);
            data.edgeVertices.push_back(vb);
        }
    }

    return data;
}

void MeshBuffer::Upload(const MeshDB& db) {
    UploadPrepared(BuildUploadData(db));
}

void MeshBuffer::UploadPrepared(const MeshUploadData& data) {
    Destroy();
    auto* gl = GL(); if (!gl) return;

    m_vertCount = (int)data.vertices.size();
    m_indexCount = (int)data.indices.size();
    if (m_vertCount == 0 || m_indexCount == 0) return;

    gl->glGenVertexArrays(1, &m_faceVAO);
    gl->glGenBuffers(1, &m_faceVBO);
    gl->glGenBuffers(1, &m_faceEBO);
    gl->glBindVertexArray(m_faceVAO);
    gl->glBindBuffer(GL_ARRAY_BUFFER, m_faceVBO);
    gl->glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)(data.vertices.size() * sizeof(GPUVertex)),
        data.vertices.data(), GL_STATIC_DRAW);
    gl->glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, m_faceEBO);
    gl->glBufferData(GL_ELEMENT_ARRAY_BUFFER, (GLsizeiptr)(data.indices.size() * sizeof(uint32_t)),
        data.indices.data(), GL_STATIC_DRAW);
    constexpr GLsizei S = sizeof(GPUVertex);
    gl->glEnableVertexAttribArray(0);
    gl->glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, S, (void*)offsetof(GPUVertex, px));
    gl->glEnableVertexAttribArray(1);
    gl->glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, S, (void*)offsetof(GPUVertex, nx));
    gl->glEnableVertexAttribArray(2);
    gl->glVertexAttribPointer(2, 3, GL_FLOAT, GL_FALSE, S, (void*)offsetof(GPUVertex, cr));
    gl->glEnableVertexAttribArray(3);
    gl->glVertexAttribPointer(3, 1, GL_FLOAT, GL_FALSE, S, (void*)offsetof(GPUVertex, faceIDf));
    gl->glBindVertexArray(0);

    UploadEdgeBuffer(data.edgeVertices);
}

void MeshBuffer::UploadEdgeBuffer(const std::vector<GPUEdgeVertex>& everts) {
    auto* gl = GL(); if (!gl) return;
    m_edgeVertCount = (int)everts.size();
    if (m_edgeVertCount == 0) return;

    gl->glGenVertexArrays(1, &m_edgeVAO);
    gl->glGenBuffers(1, &m_edgeVBO);
    gl->glBindVertexArray(m_edgeVAO);
    gl->glBindBuffer(GL_ARRAY_BUFFER, m_edgeVBO);
    gl->glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)(everts.size() * sizeof(GPUEdgeVertex)),
        everts.data(), GL_STATIC_DRAW);
    constexpr GLsizei ES = sizeof(GPUEdgeVertex);
    gl->glEnableVertexAttribArray(0);
    gl->glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, ES, (void*)offsetof(GPUEdgeVertex, px));
    gl->glEnableVertexAttribArray(1);
    gl->glVertexAttribPointer(1, 1, GL_FLOAT, GL_FALSE, ES, (void*)offsetof(GPUEdgeVertex, compactIDf));
    gl->glEnableVertexAttribArray(2);
    gl->glVertexAttribPointer(2, 1, GL_FLOAT, GL_FALSE, ES, (void*)offsetof(GPUEdgeVertex, edgeTypef));
    gl->glBindVertexArray(0);
}
void MeshBuffer::DrawMesh() const {
    auto* gl = GL(); if (!gl || !m_faceVAO) return;
    gl->glBindVertexArray(m_faceVAO);
    gl->glDrawElements(GL_TRIANGLES, m_indexCount, GL_UNSIGNED_INT, nullptr);
    gl->glBindVertexArray(0);
}

void MeshBuffer::DrawEdgesColored() const {
    auto* gl = GL(); if (!gl || !m_edgeVAO || m_edgeVertCount == 0) return;
    gl->glBindVertexArray(m_edgeVAO);
    gl->glDrawArrays(GL_LINES, 0, m_edgeVertCount);
    gl->glBindVertexArray(0);
}

void MeshBuffer::DrawEdgesPicking() const {
    // Reuse the edge VAO; the picking shader reads loc 0 and loc 1.
    auto* gl = GL(); if (!gl || !m_edgeVAO || m_edgeVertCount == 0) return;
    gl->glBindVertexArray(m_edgeVAO);
    gl->glDrawArrays(GL_LINES, 0, m_edgeVertCount);
    gl->glBindVertexArray(0);
}

void MeshBuffer::Destroy() {
    auto* gl = GL(); if (!gl) return;
    if (m_faceVAO) {
        gl->glDeleteVertexArrays(1, &m_faceVAO); m_faceVAO = 0;
        gl->glDeleteBuffers(1, &m_faceVBO);      m_faceVBO = 0;
        gl->glDeleteBuffers(1, &m_faceEBO);      m_faceEBO = 0;
    }
    if (m_edgeVAO) {
        gl->glDeleteVertexArrays(1, &m_edgeVAO); m_edgeVAO = 0;
        gl->glDeleteBuffers(1, &m_edgeVBO);      m_edgeVBO = 0;
    }
    m_indexCount = m_vertCount = m_edgeVertCount = 0;
}
