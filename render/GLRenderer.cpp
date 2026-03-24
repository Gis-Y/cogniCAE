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

// ─────────────────────────────────────────────────────────────────────────────
bool GLRenderer::Init(int w, int h) {
    m_vpW = w; m_vpH = h;
    auto* gl = GL();
    if (!gl) { qWarning() << "[GLRenderer] GL unavailable"; return false; }

    if (!m_shaders.Init()) { qWarning() << "[GLRenderer] Shader init failed";  return false; }
    if (!m_pickFBO.Create(w, h, 0x8051u)) { qWarning() << "[GLRenderer] PickingFBO failed"; return false; }

    qDebug() << "[GLRenderer] Phong prog =" << m_shaders.GetProg(ShaderManager::PHONG);
    qDebug() << "[GLRenderer] Picking prog =" << m_shaders.GetProg(ShaderManager::PICKING);

    gl->glEnable(GL_DEPTH_TEST);
    gl->glDepthFunc(GL_LEQUAL);
    gl->glDepthRange(0.0f, 1.0f);
    gl->glEnable(GL_POLYGON_OFFSET_FILL);
    gl->glPolygonOffset(2.0f, 4.0f);
    gl->glLineWidth(1.0f);

    // ── 多选高亮纹理（GL_R32UI 1D）────────────────────────────────────────────
    gl->glGenTextures(1, &m_selectionTex);
    gl->glBindTexture(GL_TEXTURE_1D, m_selectionTex);
    uint32_t dummy = 0;
    gl->glTexImage1D(GL_TEXTURE_1D, 0, GL_R32UI, 1, 0,
        GL_RED_INTEGER, GL_UNSIGNED_INT, &dummy);
    gl->glTexParameteri(GL_TEXTURE_1D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    gl->glTexParameteri(GL_TEXTURE_1D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    gl->glBindTexture(GL_TEXTURE_1D, 0);

    BuildAxesGeometry();
    BuildPivotGeometry();
    m_camera.SetViewport(w, h);
    WarmupShaders();

    qDebug() << "[GLRenderer] Init OK" << w << "x" << h;
    return true;
}

// ─────────────────────────────────────────────────────────────────────────────
void GLRenderer::Resize(int w, int h) {
    m_vpW = std::max(w, 1); m_vpH = std::max(h, 1);
    m_pickFBO.Resize(m_vpW, m_vpH);
    m_camera.SetViewport(m_vpW, m_vpH);
}

// ─────────────────────────────────────────────────────────────────────────────
void GLRenderer::Destroy() {
    m_shaders.Destroy();
    m_mesh.Destroy();
    m_pickFBO.Destroy();
    auto* gl = GL(); if (!gl) return;
    if (m_axesVAO) {
        gl->glDeleteVertexArrays(1, &m_axesVAO); m_axesVAO = 0;
        gl->glDeleteBuffers(1, &m_axesVBO);      m_axesVBO = 0;
    }
    if (m_pivotVAO) {
        gl->glDeleteVertexArrays(1, &m_pivotVAO); m_pivotVAO = 0;
        gl->glDeleteBuffers(1, &m_pivotVBO);      m_pivotVBO = 0;
    }
    if (m_selectionTex) {
        gl->glDeleteTextures(1, &m_selectionTex);
        m_selectionTex = 0;
    }
}

// ─────────────────────────────────────────────────────────────────────────────
void GLRenderer::LoadScene(const MeshDB& db) {
    m_mesh.Destroy();
    m_mesh.Upload(db);
    float bmin[3], bmax[3];
    db.GetBounds(bmin, bmax);
    m_camera.FitAll(bmin, bmax);
    qDebug() << "[GLRenderer] Scene:" << m_mesh.TriangleCount() << "tris,"
        << m_mesh.VertexCount() << "verts";
}

void GLRenderer::Clear() { m_mesh.Destroy(); }

// ─────────────────────────────────────────────────────────────────────────────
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

    // 1. 拾取通道
    RenderPickingPass();

    // 2. 恢复 Qt 默认帧缓冲
    if (!gl) return;
    gl->glBindFramebuffer(GL_FRAMEBUFFER, FBO::DefaultFBO());
    gl->glViewport(0, 0, m_vpW, m_vpH);
    gl->glClearColor(0.88f, 0.86f, 0.96f, 1.0f);
    gl->glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    // 3. 主 Phong 通道
    RenderMainPass(sel);

    // 4. 边线通道（LOD 控制）
    if (lod == LODManager::FULL) RenderEdgePass();

    // 5. 坐标轴 HUD
    RenderAxes();

    // 6. 枢轴准星（always-on-top）
    if (m_pivotVisible) RenderPivotMarker();
}

// ─────────────────────────────────────────────────────────────────────────────
void GLRenderer::RenderPickingPass() {
    m_pickFBO.Bind();
    auto* gl = GL(); if (!gl) return;
    gl->glClearColor(0, 0, 0, 1);
    gl->glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    gl->glEnable(GL_DEPTH_TEST);
    m_shaders.Use(ShaderManager::PICKING);
    QMatrix4x4 mvp = m_camera.MVPMatrix();
    m_shaders.SetMat4(ShaderManager::PICKING, "uMVP", mvp.constData());
    m_mesh.DrawMesh();
    m_pickFBO.Unbind();
}

// ─────────────────────────────────────────────────────────────────────────────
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

    // ── 多选高亮纹理 ──────────────────────────────────────────────────────────
    auto* gl = GL(); if (!gl) return;
    gl->glActiveTexture(GL_TEXTURE0);
    gl->glBindTexture(GL_TEXTURE_1D, m_selectionTex);
    m_shaders.SetInt(ShaderManager::PHONG, "uSelectionTex", 0);
    m_shaders.SetInt(ShaderManager::PHONG, "uSelectionCount", m_selectionCount);

    gl->glEnable(GL_DEPTH_TEST);
    gl->glEnable(GL_POLYGON_OFFSET_FILL);
    gl->glPolygonOffset(2.0f, 4.0f);
    m_mesh.DrawMesh();
    gl->glDisable(GL_POLYGON_OFFSET_FILL);

    // 解绑纹理，避免影响后续通道
    gl->glBindTexture(GL_TEXTURE_1D, 0);
}

// ─────────────────────────────────────────────────────────────────────────────
void GLRenderer::RenderEdgePass() {
    m_shaders.Use(ShaderManager::SHADER_EDGE);
    QMatrix4x4 mvp = m_camera.MVPMatrix();
    m_shaders.SetMat4(ShaderManager::SHADER_EDGE, "uMVP", mvp.constData());
    auto* gl = GL(); if (!gl) return;
    gl->glEnable(GL_DEPTH_TEST);
    m_shaders.SetVec3(ShaderManager::SHADER_EDGE, "uEdgeColor", 0.5f, 0.0f, 0.0f);
    m_mesh.DrawEdges(true, false, false);
    m_shaders.SetVec3(ShaderManager::SHADER_EDGE, "uEdgeColor", 0.25f, 0.25f, 0.25f);
    m_mesh.DrawEdges(false, true, false);
    m_shaders.SetVec3(ShaderManager::SHADER_EDGE, "uEdgeColor", 0.35f, 0.35f, 0.35f);
    m_mesh.DrawEdges(false, false, true);
}

// ─────────────────────────────────────────────────────────────────────────────
void GLRenderer::UpdateSelectionTexture(const std::unordered_set<uint32_t>& ids) {
    auto* gl = GL(); if (!gl) return;

    m_selectionCount = (int)ids.size();

    std::vector<uint32_t> data(ids.begin(), ids.end());
    if (data.empty()) data.push_back(0);   // 至少 1 个元素，避免长度为 0

    gl->glBindTexture(GL_TEXTURE_1D, m_selectionTex);
    gl->glTexImage1D(GL_TEXTURE_1D, 0, GL_R32UI,
        (GLsizei)data.size(), 0,
        GL_RED_INTEGER, GL_UNSIGNED_INT, data.data());
    gl->glBindTexture(GL_TEXTURE_1D, 0);
}

// ─────────────────────────────────────────────────────────────────────────────
void GLRenderer::BuildAxesGeometry() {
    auto* gl = GL(); if (!gl) return;
    struct V { float x, y, z, r, g, b; };
    V v[] = {
        {0,0,0, 1,0,0}, {1,0,0, 1,0,0},
        {0,0,0, 0,1,0}, {0,1,0, 0,1,0},
        {0,0,0, 0,0,1}, {0,0,1, 0,0,1}
    };
    m_axesVertCount = 6;
    gl->glGenVertexArrays(1, &m_axesVAO); gl->glGenBuffers(1, &m_axesVBO);
    gl->glBindVertexArray(m_axesVAO);
    gl->glBindBuffer(GL_ARRAY_BUFFER, m_axesVBO);
    gl->glBufferData(GL_ARRAY_BUFFER, sizeof(v), v, GL_STATIC_DRAW);
    gl->glEnableVertexAttribArray(0);
    gl->glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(V), (void*)0);
    gl->glEnableVertexAttribArray(1);
    gl->glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(V), (void*)(3 * sizeof(float)));
    gl->glBindVertexArray(0);
}

void GLRenderer::RenderAxes() {
    auto* gl = GL(); if (!gl || !m_axesVAO) return;
    int sz = std::max(std::min(m_vpW, m_vpH) / 6, 60);
    gl->glViewport(10, 10, sz, sz);
    QMatrix4x4 view = m_camera.ViewMatrix();
    view(0, 3) = 0; view(1, 3) = 0; view(2, 3) = 0;
    QMatrix4x4 proj; proj.ortho(-1.6f, 1.6f, -1.6f, 1.6f, -10, 10);
    QMatrix4x4 mvp = proj * view;
    m_shaders.Use(ShaderManager::AXES);
    m_shaders.SetMat4(ShaderManager::AXES, "uMVP", mvp.constData());
    gl->glDisable(GL_DEPTH_TEST);
    gl->glLineWidth(2.5f);
    gl->glBindVertexArray(m_axesVAO);
    gl->glDrawArrays(GL_LINES, 0, m_axesVertCount);
    gl->glBindVertexArray(0);
    gl->glLineWidth(1.0f);
    gl->glEnable(GL_DEPTH_TEST);
    gl->glViewport(0, 0, m_vpW, m_vpH);
}

// ─────────────────────────────────────────────────────────────────────────────
void GLRenderer::BuildPivotGeometry() {
    auto* gl = GL(); if (!gl) return;

    // X 形：两个细长矩形（各两个三角形）
    const float H = 0.12f;  // 半宽
    const float L = 1.0f;   // 半长

    float v[] = {
        // \ 方向矩形
        -L - H, -L + H, 0.0f,
        -L + H, -L - H, 0.0f,
         L + H,  L - H, 0.0f,

        -L - H, -L + H, 0.0f,
         L + H,  L - H, 0.0f,
         L - H,  L + H, 0.0f,

         // / 方向矩形
         -L - H,  L - H, 0.0f,
          L - H, -L - H, 0.0f,
          L + H, -L + H, 0.0f,

         -L - H,  L - H, 0.0f,
          L + H, -L + H, 0.0f,
         -L + H,  L + H, 0.0f,
    };
    m_pivotVertCount = 12;

    gl->glGenVertexArrays(1, &m_pivotVAO); gl->glGenBuffers(1, &m_pivotVBO);
    gl->glBindVertexArray(m_pivotVAO);
    gl->glBindBuffer(GL_ARRAY_BUFFER, m_pivotVBO);
    gl->glBufferData(GL_ARRAY_BUFFER, sizeof(v), v, GL_STATIC_DRAW);
    gl->glEnableVertexAttribArray(0);
    gl->glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE,
        3 * sizeof(float), (void*)0);
    gl->glBindVertexArray(0);
}

void GLRenderer::SetPivotVisible(bool visible, const QVector3D& pos) {
    m_pivotVisible = visible;
    if (visible) m_pivotPos = pos;
}

void GLRenderer::RenderPivotMarker() {
    auto* gl = GL(); if (!gl || !m_pivotVAO) return;

    QMatrix4x4 mvp = m_camera.MVPMatrix();
    QVector4D  clip = mvp * QVector4D(m_pivotPos, 1.0f);
    if (std::abs(clip.w()) < 1e-8f) return;
    QVector3D  ndc = QVector3D(clip.x(), clip.y(), clip.z()) / clip.w();

    if (ndc.x() < -1.2f || ndc.x() > 1.2f ||
        ndc.y() < -1.2f || ndc.y() > 1.2f) return;

    // 固定像素大小
    const float HALF_PX = 6.0f;
    float sx = HALF_PX / (m_vpW * 0.5f);
    float sy = HALF_PX / (m_vpH * 0.5f);

    QMatrix4x4 xform;
    xform.setToIdentity();
    xform.translate(ndc.x(), ndc.y(), 0.0f);
    xform.scale(sx, sy, 1.0f);

    m_shaders.Use(ShaderManager::SHADER_EDGE);
    m_shaders.SetMat4(ShaderManager::SHADER_EDGE, "uMVP", xform.constData());
    m_shaders.SetVec3(ShaderManager::SHADER_EDGE, "uEdgeColor", 0.0f, 0.0f, 0.0f);

    gl->glDisable(GL_DEPTH_TEST);
    gl->glBindVertexArray(m_pivotVAO);
    gl->glDrawArrays(GL_TRIANGLES, 0, m_pivotVertCount);
    gl->glBindVertexArray(0);
    gl->glEnable(GL_DEPTH_TEST);
}

// ─────────────────────────────────────────────────────────────────────────────
void GLRenderer::WarmupShaders() {
    auto* gl = GL(); if (!gl) return;

    unsigned int fbo, tex, rbo;
    gl->glGenFramebuffers(1, &fbo);
    gl->glBindFramebuffer(GL_FRAMEBUFFER, fbo);

    gl->glGenTextures(1, &tex);
    gl->glBindTexture(GL_TEXTURE_2D, tex);
    gl->glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB8, 1, 1, 0,
        GL_RGB, GL_UNSIGNED_BYTE, nullptr);
    gl->glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0,
        GL_TEXTURE_2D, tex, 0);

    gl->glGenRenderbuffers(1, &rbo);
    gl->glBindRenderbuffer(GL_RENDERBUFFER, rbo);
    gl->glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH24_STENCIL8, 1, 1);
    gl->glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT,
        GL_RENDERBUFFER, rbo);

    gl->glViewport(0, 0, 1, 1);

    const int shaders[] = {
        ShaderManager::PHONG,
        ShaderManager::PICKING,
        ShaderManager::SHADER_EDGE,
        ShaderManager::AXES
    };
    for (int s : shaders) {
        m_shaders.Use(s);
        QMatrix4x4 identity;
        m_shaders.SetMat4(s, "uMVP", identity.constData());
        gl->glDrawArrays(GL_TRIANGLES, 0, 0);
    }

    gl->glBindFramebuffer(GL_FRAMEBUFFER, FBO::DefaultFBO());
    gl->glDeleteFramebuffers(1, &fbo);
    gl->glDeleteTextures(1, &tex);
    gl->glDeleteRenderbuffers(1, &rbo);
    gl->glFinish();

    qDebug() << "[GLRenderer] Shader warmup done";
}