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

void MeshBuffer::Upload(const MeshDB& db) {
    Destroy();
    auto* gl = GL(); if (!gl) return;

    std::vector<GPUVertex> verts;
    std::vector<uint32_t>  idx;
    std::vector<float>     free3, inner3, shared3;
    verts.reserve(1 << 20); idx.reserve(1 << 20);

    for (const auto& [faceID, fd] : db.GetAll()) {
        if (fd.IsEmpty()) continue;
        uint32_t off = (uint32_t)verts.size();
        int nv = (int)(fd.positions.size() / 3);
        for (int v = 0; v < nv; ++v) {
            GPUVertex gv;
            gv.px = fd.positions[v * 3 + 0]; gv.py = fd.positions[v * 3 + 1]; gv.pz = fd.positions[v * 3 + 2];
            gv.nx = fd.normals[v * 3 + 0];   gv.ny = fd.normals[v * 3 + 1];   gv.nz = fd.normals[v * 3 + 2];
            gv.cr = fd.color[0]; gv.cg = fd.color[1]; gv.cb = fd.color[2];
            gv.faceIDf = static_cast<float>(faceID);
            verts.push_back(gv);
        }
        for (auto i : fd.indices) idx.push_back(i + off);
        auto app = [](std::vector<float>& d, const std::vector<float>& s) {
            d.insert(d.end(), s.begin(), s.end()); };
        app(free3, fd.freeEdges); app(inner3, fd.innerEdges); app(shared3, fd.sharedEdges);
    }
    m_vertCount = (int)verts.size();
    m_indexCount = (int)idx.size();

    gl->glGenVertexArrays(1, &m_faceVAO);
    gl->glGenBuffers(1, &m_faceVBO);
    gl->glGenBuffers(1, &m_faceEBO);
    gl->glBindVertexArray(m_faceVAO);
    gl->glBindBuffer(GL_ARRAY_BUFFER, m_faceVBO);
    gl->glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)(verts.size() * sizeof(GPUVertex)), verts.data(), GL_STATIC_DRAW);
    gl->glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, m_faceEBO);
    gl->glBufferData(GL_ELEMENT_ARRAY_BUFFER, (GLsizeiptr)(idx.size() * sizeof(uint32_t)), idx.data(), GL_STATIC_DRAW);
    constexpr GLsizei S = sizeof(GPUVertex);
    gl->glEnableVertexAttribArray(0); gl->glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, S, (void*)offsetof(GPUVertex, px));
    gl->glEnableVertexAttribArray(1); gl->glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, S, (void*)offsetof(GPUVertex, nx));
    gl->glEnableVertexAttribArray(2); gl->glVertexAttribPointer(2, 3, GL_FLOAT, GL_FALSE, S, (void*)offsetof(GPUVertex, cr));
    gl->glEnableVertexAttribArray(3); gl->glVertexAttribPointer(3, 1, GL_FLOAT, GL_FALSE, S, (void*)offsetof(GPUVertex, faceIDf));
    gl->glBindVertexArray(0);

    UploadEdgeBuffer(m_edgeVAO[0], m_edgeVBO[0], free3);
    UploadEdgeBuffer(m_edgeVAO[1], m_edgeVBO[1], inner3);
    UploadEdgeBuffer(m_edgeVAO[2], m_edgeVBO[2], shared3);
    m_edgeVerts[0] = (int)(free3.size() / 3);
    m_edgeVerts[1] = (int)(inner3.size() / 3);
    m_edgeVerts[2] = (int)(shared3.size() / 3);
}

void MeshBuffer::UploadEdgeBuffer(unsigned int& vao, unsigned int& vbo,
    const std::vector<float>& data) {
    if (data.empty()) return;
    auto* gl = GL(); if (!gl) return;
    gl->glGenVertexArrays(1, &vao); gl->glGenBuffers(1, &vbo);
    gl->glBindVertexArray(vao);
    gl->glBindBuffer(GL_ARRAY_BUFFER, vbo);
    gl->glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)(data.size() * sizeof(float)), data.data(), GL_STATIC_DRAW);
    gl->glEnableVertexAttribArray(0);
    gl->glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 12, (void*)0);
    gl->glBindVertexArray(0);
}

void MeshBuffer::DrawMesh() const {
    auto* gl = GL(); if (!gl || !m_faceVAO) return;
    gl->glBindVertexArray(m_faceVAO);
    gl->glDrawElements(GL_TRIANGLES, m_indexCount, GL_UNSIGNED_INT, nullptr);
    gl->glBindVertexArray(0);
}

void MeshBuffer::DrawEdges(bool fe, bool ie, bool se) const {
    auto* gl = GL(); if (!gl) return;
    const bool draw[3] = { fe,ie,se };
    for (int i = 0; i < 3; ++i)
        if (draw[i] && m_edgeVAO[i] && m_edgeVerts[i]) {
            gl->glBindVertexArray(m_edgeVAO[i]);
            gl->glDrawArrays(GL_LINES, 0, m_edgeVerts[i]);
        }
    gl->glBindVertexArray(0);
}

void MeshBuffer::Destroy() {
    auto* gl = GL(); if (!gl) return;
    if (m_faceVAO) {
        gl->glDeleteVertexArrays(1, &m_faceVAO); m_faceVAO = 0;
        gl->glDeleteBuffers(1, &m_faceVBO); m_faceVBO = 0;
        gl->glDeleteBuffers(1, &m_faceEBO); m_faceEBO = 0;
    }
    for (int i = 0; i < 3; ++i) if (m_edgeVAO[i]) {
        gl->glDeleteVertexArrays(1, &m_edgeVAO[i]); m_edgeVAO[i] = 0;
        gl->glDeleteBuffers(1, &m_edgeVBO[i]); m_edgeVBO[i] = 0;
    }
    m_indexCount = m_vertCount = 0;
    for (int i = 0; i < 3; ++i) m_edgeVerts[i] = 0;
}