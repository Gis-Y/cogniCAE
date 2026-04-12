#include "render/GLRenderer.h"
#include "render/FBO.h"
#include "picking/SelectionManager.h"
#include <QOpenGLFunctions_3_3_Core>
#include <QOpenGLContext>
#include <QDebug>
#include <cmath>
#include <vector>
#include <algorithm>

static QOpenGLFunctions_3_3_Core* GL() {
    auto* ctx = QOpenGLContext::currentContext();
    if (!ctx) return nullptr;
    static QOpenGLFunctions_3_3_Core* s_funcs = nullptr;
    static QOpenGLContext* s_ctx = nullptr;
    if (s_ctx != ctx) {
        auto* f = ctx->versionFunctions<QOpenGLFunctions_3_3_Core>();
        if (!f) { qWarning() << "[GL] unavailable"; return nullptr; }
        f->initializeOpenGLFunctions();
        s_funcs = f; s_ctx = ctx;
    }
    return s_funcs;
}

void GLRenderer::CreateSelTex(unsigned int& tex) {
    // 创建 1x1 占位 bitmask 纹理
    auto* gl = GL();
    gl->glGenTextures(1, &tex);
    gl->glBindTexture(GL_TEXTURE_1D, tex);
    uint8_t zero = 0;
    gl->glTexImage1D(GL_TEXTURE_1D, 0, GL_R8UI, 1, 0,
        GL_RED_INTEGER, GL_UNSIGNED_BYTE, &zero);
    gl->glTexParameteri(GL_TEXTURE_1D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    gl->glTexParameteri(GL_TEXTURE_1D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    gl->glBindTexture(GL_TEXTURE_1D, 0);
}

bool GLRenderer::Init(int w, int h) {
    m_vpW = w; m_vpH = h;
    auto* gl = GL();
    if (!gl) { qWarning() << "[GLRenderer] GL unavailable"; return false; }
    if (!m_shaders.Init()) { qWarning() << "[GLRenderer] Shader init failed"; return false; }
    if (!m_faceFBO.Create(w, h, 0x8051u)) { qWarning() << "[GLRenderer] FaceFBO failed"; return false; }
    if (!m_edgeFBO.Create(w, h, 0x8051u)) { qWarning() << "[GLRenderer] EdgeFBO failed"; return false; }

    gl->glEnable(GL_DEPTH_TEST);
    gl->glDepthFunc(GL_LEQUAL);
    gl->glDepthRange(0.0f, 1.0f);
    gl->glEnable(GL_POLYGON_OFFSET_FILL);
    gl->glPolygonOffset(2.0f, 4.0f);
    gl->glLineWidth(1.0f);

    CreateSelTex(m_selMaskTex);
    CreateSelTex(m_edgeSelTex);

    BuildAxesGeometry();
    BuildPivotGeometry();
    m_camera.SetViewport(w, h);
    WarmupShaders();
    qDebug() << "[GLRenderer] Init OK" << w << "x" << h;
    return true;
}

void GLRenderer::Resize(int w, int h) {
    m_vpW = std::max(w, 1); m_vpH = std::max(h, 1);
    m_faceFBO.Resize(m_vpW, m_vpH);
    m_edgeFBO.Resize(m_vpW, m_vpH);
    m_camera.SetViewport(m_vpW, m_vpH);
}

void GLRenderer::Destroy() {
    m_shaders.Destroy(); m_mesh.Destroy();
    m_faceFBO.Destroy(); m_edgeFBO.Destroy();
    auto* gl = GL(); if (!gl) return;
    if (m_axesVAO) { gl->glDeleteVertexArrays(1, &m_axesVAO);  m_axesVAO = 0;  gl->glDeleteBuffers(1, &m_axesVBO);  m_axesVBO = 0; }
    if (m_pivotVAO) { gl->glDeleteVertexArrays(1, &m_pivotVAO); m_pivotVAO = 0; gl->glDeleteBuffers(1, &m_pivotVBO); m_pivotVBO = 0; }
    if (m_selMaskTex) { gl->glDeleteTextures(1, &m_selMaskTex); m_selMaskTex = 0; }
    if (m_edgeSelTex) { gl->glDeleteTextures(1, &m_edgeSelTex);   m_edgeSelTex = 0; }
}

void GLRenderer::LoadScene(const MeshDB& db) {
    m_mesh.Destroy(); m_mesh.Upload(db);
    float bmin[3], bmax[3]; db.GetBounds(bmin, bmax);
    m_camera.FitAll(bmin, bmax);
    qDebug() << "[GLRenderer] Scene:" << m_mesh.TriangleCount() << "tris,"
        << m_mesh.VertexCount() << "verts," << m_mesh.EdgeVertCount() / 2 << "edge segs";
}
void GLRenderer::Clear() { m_mesh.Destroy(); }

void GLRenderer::Render(const SelectionManager& sel, LODManager::Quality lod) {
    auto* gl = GL();
    if (!m_mesh.IsReady()) {
        if (gl) {
            gl->glBindFramebuffer(GL_FRAMEBUFFER, FBO::DefaultFBO());
            gl->glViewport(0, 0, m_vpW, m_vpH);
            gl->glClearColor(0.88f, 0.86f, 0.96f, 1.0f);
            gl->glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        }
        return;
    }
    RenderFacePickingPass();
    RenderEdgePickingPass();
    if (!gl) return;
    gl->glBindFramebuffer(GL_FRAMEBUFFER, FBO::DefaultFBO());
    gl->glViewport(0, 0, m_vpW, m_vpH);
    gl->glClearColor(0.88f, 0.86f, 0.96f, 1.0f);
    gl->glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    RenderMainPass(sel);
    RenderEdgePass(sel);
    RenderAxes();
    if (m_pivotVisible) RenderPivotMarker();
}

void GLRenderer::RenderFacePickingPass() {
    m_faceFBO.Bind();
    auto* gl = GL(); if (!gl) return;
    gl->glClearColor(0, 0, 0, 1);
    gl->glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    gl->glEnable(GL_DEPTH_TEST);
    m_shaders.Use(ShaderManager::PICKING);
    m_shaders.SetMat4(ShaderManager::PICKING, "uMVP", m_camera.MVPMatrix().constData());
    m_mesh.DrawMesh();
    m_faceFBO.Unbind();
}

void GLRenderer::RenderEdgePickingPass() {
    if (m_mesh.EdgeVertCount() == 0) return;
    m_edgeFBO.Bind();
    auto* gl = GL(); if (!gl) return;
    gl->glClearColor(0, 0, 0, 1);
    gl->glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    gl->glEnable(GL_DEPTH_TEST);
    gl->glLineWidth(4.0f);                // ← 拾取时加宽，不影响显示
    m_shaders.Use(ShaderManager::EDGE_PICKING);
    m_shaders.SetMat4(ShaderManager::EDGE_PICKING, "uMVP", m_camera.MVPMatrix().constData());
    m_mesh.DrawEdgesPicking();
    gl->glLineWidth(1.0f);                // ← 立即恢复，不污染后续渲染
    m_edgeFBO.Unbind();
}

void GLRenderer::RenderMainPass(const SelectionManager& sel) {
    m_shaders.Use(ShaderManager::PHONG);
    QMatrix4x4 id;
    QMatrix4x4 mvp = m_camera.MVPMatrix(id);
    QVector3D  eye = m_camera.Position();
    QVector3D  ld = m_camera.LightDir();
    m_shaders.SetMat4(ShaderManager::PHONG, "uMVP", mvp.constData());
    m_shaders.SetMat4(ShaderManager::PHONG, "uModel", id.constData());
    m_shaders.SetVec3(ShaderManager::PHONG, "uViewPos", eye.x(), eye.y(), eye.z());
    m_shaders.SetVec3(ShaderManager::PHONG, "uLightDir", ld.x(), ld.y(), ld.z());
    m_shaders.SetFloat(ShaderManager::PHONG, "uHoverIDf", (float)sel.HoverID());

    auto* gl = GL(); if (!gl) return;
    gl->glActiveTexture(GL_TEXTURE0);
    gl->glBindTexture(GL_TEXTURE_1D, m_selMaskTex);
    m_shaders.SetInt(ShaderManager::PHONG, "uSelMaskTex", 0);
    m_shaders.SetInt(ShaderManager::PHONG, "uSelMaskTexSize", m_selMaskTexSize);
    m_shaders.SetInt(ShaderManager::PHONG, "uSelMaskMinID", m_selMaskMinID);

    gl->glEnable(GL_DEPTH_TEST);
    gl->glEnable(GL_POLYGON_OFFSET_FILL);
    gl->glPolygonOffset(2.0f, 4.0f);
    m_mesh.DrawMesh();
    gl->glDisable(GL_POLYGON_OFFSET_FILL);
    gl->glBindTexture(GL_TEXTURE_1D, 0);
}

void GLRenderer::RenderEdgePass(const SelectionManager& sel) {
    if (m_mesh.EdgeVertCount() == 0) return;
    auto* gl = GL(); if (!gl) return;
    m_shaders.Use(ShaderManager::SHADER_EDGE);
    m_shaders.SetMat4(ShaderManager::SHADER_EDGE, "uMVP",
        m_camera.MVPMatrix().constData());
    gl->glActiveTexture(GL_TEXTURE1);
    gl->glBindTexture(GL_TEXTURE_1D, m_edgeSelTex);
    m_shaders.SetInt(ShaderManager::SHADER_EDGE, "uEdgeSelTex", 1);
    m_shaders.SetInt(ShaderManager::SHADER_EDGE, "uEdgeSelTexSize", m_edgeSelTexSize);
    m_shaders.SetFloat(ShaderManager::SHADER_EDGE, "uEdgeHoverIDf",
        (float)sel.EdgeHoverID());
    gl->glEnable(GL_DEPTH_TEST);
    m_mesh.DrawEdgesColored();
    gl->glBindTexture(GL_TEXTURE_1D, 0);
    gl->glActiveTexture(GL_TEXTURE0);
}

void GLRenderer::UpdateSelectionTexture(
    const std::unordered_set<uint32_t>& ids,
    int /*minFaceID*/, int /*maxFaceID*/)
{
    auto* gl = GL(); if (!gl) return;

    if (ids.empty()) {
        m_selMaskTexSize = 0;
        m_selMaskMinID = 0;
        uint32_t zero = 0;
        gl->glBindTexture(GL_TEXTURE_1D, m_selMaskTex);
        gl->glTexImage1D(GL_TEXTURE_1D, 0, GL_R32UI, 1, 0,
            GL_RED_INTEGER, GL_UNSIGNED_INT, &zero);
        gl->glBindTexture(GL_TEXTURE_1D, 0);
        return;
    }

    uint32_t selMin = *std::min_element(ids.begin(), ids.end());
    uint32_t selMax = *std::max_element(ids.begin(), ids.end());
    int spread = (int)(selMax - selMin);         // 跨度
    int texSize = (spread + 32) / 32;             // texel 数
    m_selMaskMinID = (int)selMin;
    m_selMaskTexSize = texSize;

    std::vector<uint32_t> bits(texSize, 0u);
    for (uint32_t id : ids) {
        int idx = (int)(id - selMin) / 32;
        int bit = (int)(id - selMin) % 32;
        if (idx < texSize) bits[idx] |= (1u << bit);
    }

    gl->glBindTexture(GL_TEXTURE_1D, m_selMaskTex);
    gl->glTexImage1D(GL_TEXTURE_1D, 0, GL_R32UI,
        (GLsizei)texSize, 0,
        GL_RED_INTEGER, GL_UNSIGNED_INT, bits.data());
    gl->glBindTexture(GL_TEXTURE_1D, 0);
}

void GLRenderer::UpdateEdgeSelectionTexture(
    const std::unordered_set<int>& ids)
{
    auto* gl = GL(); if (!gl) return;

    if (ids.empty()) {
        m_edgeSelTexSize = 0;
        uint32_t zero = 0;
        gl->glBindTexture(GL_TEXTURE_1D, m_edgeSelTex);
        gl->glTexImage1D(GL_TEXTURE_1D, 0, GL_R32UI, 1, 0,
            GL_RED_INTEGER, GL_UNSIGNED_INT, &zero);
        gl->glBindTexture(GL_TEXTURE_1D, 0);
        return;
    }

    // compact ID 从 1 开始，求最大值
    int maxID = *std::max_element(ids.begin(), ids.end());
    // 每个 texel 存 32 条边，texel 数 = ceil(maxID / 32)
    int texSize = (maxID + 31) / 32;
    m_edgeSelTexSize = texSize;

    std::vector<uint32_t> bits(texSize, 0u);
    for (int id : ids) {
        if (id < 1) continue;
        int idx = (id - 1) / 32;
        int bit = (id - 1) % 32;
        if (idx < texSize) bits[idx] |= (1u << bit);
    }

    gl->glBindTexture(GL_TEXTURE_1D, m_edgeSelTex);
    gl->glTexImage1D(GL_TEXTURE_1D, 0, GL_R32UI,
        (GLsizei)texSize, 0,
        GL_RED_INTEGER, GL_UNSIGNED_INT, bits.data());
    gl->glBindTexture(GL_TEXTURE_1D, 0);
}

void GLRenderer::BuildAxesGeometry() {
    auto* gl = GL(); if (!gl) return;
    struct V { float x, y, z, r, g, b; };
    V v[] = { {0,0,0,1,0,0},{1,0,0,1,0,0},{0,0,0,0,1,0},{0,1,0,0,1,0},{0,0,0,0,0,1},{0,0,1,0,0,1} };
    m_axesVertCount = 6;
    gl->glGenVertexArrays(1, &m_axesVAO); gl->glGenBuffers(1, &m_axesVBO);
    gl->glBindVertexArray(m_axesVAO);
    gl->glBindBuffer(GL_ARRAY_BUFFER, m_axesVBO);
    gl->glBufferData(GL_ARRAY_BUFFER, sizeof(v), v, GL_STATIC_DRAW);
    gl->glEnableVertexAttribArray(0); gl->glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(V), (void*)0);
    gl->glEnableVertexAttribArray(1); gl->glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(V), (void*)(3 * sizeof(float)));
    gl->glBindVertexArray(0);
}

void GLRenderer::RenderAxes() {
    auto* gl = GL(); if (!gl || !m_axesVAO) return;
    int sz = std::max(std::min(m_vpW, m_vpH) / 6, 60);
    gl->glViewport(10, 10, sz, sz);
    QMatrix4x4 view = m_camera.ViewMatrix();
    view(0, 3) = 0; view(1, 3) = 0; view(2, 3) = 0;
    QMatrix4x4 proj; proj.ortho(-1.6f, 1.6f, -1.6f, 1.6f, -10, 10);
    m_shaders.Use(ShaderManager::AXES);
    m_shaders.SetMat4(ShaderManager::AXES, "uMVP", (proj * view).constData());
    gl->glDisable(GL_DEPTH_TEST); gl->glLineWidth(2.5f);
    gl->glBindVertexArray(m_axesVAO); gl->glDrawArrays(GL_LINES, 0, m_axesVertCount); gl->glBindVertexArray(0);
    gl->glLineWidth(1.0f); gl->glEnable(GL_DEPTH_TEST);
    gl->glViewport(0, 0, m_vpW, m_vpH);
}

void GLRenderer::BuildPivotGeometry() {
    auto* gl = GL(); if (!gl) return;
    const float H = 0.12f, L = 1.0f;
    float v[] = {
        -L - H,-L + H,0, -L + H,-L - H,0,  L + H, L - H,0,
        -L - H,-L + H,0,  L + H, L - H,0,  L - H, L + H,0,
        -L - H, L - H,0,  L - H,-L - H,0,  L + H,-L + H,0,
        -L - H, L - H,0,  L + H,-L + H,0, -L + H, L + H,0,
    };
    m_pivotVertCount = 12;
    gl->glGenVertexArrays(1, &m_pivotVAO); gl->glGenBuffers(1, &m_pivotVBO);
    gl->glBindVertexArray(m_pivotVAO);
    gl->glBindBuffer(GL_ARRAY_BUFFER, m_pivotVBO);
    gl->glBufferData(GL_ARRAY_BUFFER, sizeof(v), v, GL_STATIC_DRAW);
    gl->glEnableVertexAttribArray(0);
    gl->glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void*)0);
    gl->glBindVertexArray(0);
}

void GLRenderer::SetPivotVisible(bool visible, const QVector3D& pos) {
    m_pivotVisible = visible; if (visible) m_pivotPos = pos;
}

void GLRenderer::RenderPivotMarker() {
    auto* gl = GL(); if (!gl || !m_pivotVAO) return;
    QVector4D clip = m_camera.MVPMatrix() * QVector4D(m_pivotPos, 1.0f);
    if (std::abs(clip.w()) < 1e-8f) return;
    QVector3D ndc = QVector3D(clip.x(), clip.y(), clip.z()) / clip.w();
    if (ndc.x() < -1.2f || ndc.x() > 1.2f || ndc.y() < -1.2f || ndc.y() > 1.2f) return;
    const float HALF_PX = 6.0f;
    float sx = HALF_PX / (m_vpW * 0.5f), sy = HALF_PX / (m_vpH * 0.5f);
    QMatrix4x4 xform; xform.setToIdentity();
    xform.translate(ndc.x(), ndc.y(), 0.0f); xform.scale(sx, sy, 1.0f);
    m_shaders.Use(ShaderManager::SHADER_EDGE);
    m_shaders.SetMat4(ShaderManager::SHADER_EDGE, "uMVP", xform.constData());
    m_shaders.SetInt(ShaderManager::SHADER_EDGE, "uEdgeSelTexSize", 0);
    m_shaders.SetFloat(ShaderManager::SHADER_EDGE, "uEdgeHoverIDf", 0.0f);
    gl->glDisable(GL_DEPTH_TEST);
    gl->glBindVertexArray(m_pivotVAO); gl->glDrawArrays(GL_TRIANGLES, 0, m_pivotVertCount); gl->glBindVertexArray(0);
    gl->glEnable(GL_DEPTH_TEST);
}

void GLRenderer::WarmupShaders() {
    auto* gl = GL(); if (!gl) return;
    unsigned int fbo, tex, rbo;
    gl->glGenFramebuffers(1, &fbo); gl->glBindFramebuffer(GL_FRAMEBUFFER, fbo);
    gl->glGenTextures(1, &tex); gl->glBindTexture(GL_TEXTURE_2D, tex);
    gl->glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB8, 1, 1, 0, GL_RGB, GL_UNSIGNED_BYTE, nullptr);
    gl->glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex, 0);
    gl->glGenRenderbuffers(1, &rbo); gl->glBindRenderbuffer(GL_RENDERBUFFER, rbo);
    gl->glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH24_STENCIL8, 1, 1);
    gl->glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER, rbo);
    gl->glViewport(0, 0, 1, 1);
    const int shaders[] = { ShaderManager::PHONG,ShaderManager::PICKING,
                           ShaderManager::SHADER_EDGE,ShaderManager::AXES,ShaderManager::EDGE_PICKING };
    for (int s : shaders) {
        m_shaders.Use(s);
        QMatrix4x4 I; m_shaders.SetMat4(s, "uMVP", I.constData());
        gl->glDrawArrays(GL_TRIANGLES, 0, 0);
    }
    gl->glBindFramebuffer(GL_FRAMEBUFFER, FBO::DefaultFBO());
    gl->glDeleteFramebuffers(1, &fbo); gl->glDeleteTextures(1, &tex); gl->glDeleteRenderbuffers(1, &rbo);
    gl->glFinish();
    qDebug() << "[GLRenderer] Shader warmup done";
}