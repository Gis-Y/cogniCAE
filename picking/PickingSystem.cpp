#include "picking/PickingSystem.h"
#include "render/PickingFBO.h"
#include "render/MeshBuffer.h"
#include "render/ShaderManager.h"
#include "render/CameraController.h"
#include "picking/SelectionManager.h"
#include <QOpenGLFunctions_3_3_Core>
#include <QOpenGLContext>
#include <QMatrix4x4>

// 必须带缓存 + initializeOpenGLFunctions，否则函数指针全为空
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

PickingSystem::PickingSystem(QObject* parent) : QObject(parent) {}

void PickingSystem::Init(PickingFBO* fbo, MeshBuffer* mesh,
    ShaderManager* shaders, CameraController* camera,
    SelectionManager* sel) {
    m_fbo = fbo; m_mesh = mesh; m_shaders = shaders; m_camera = camera; m_sel = sel;
}

void PickingSystem::RenderPickingPass() {
    if (!IsReady() || !m_mesh->IsReady()) return;
    auto* gl = GL(); if (!gl) return;

    m_fbo->Bind();
    gl->glClearColor(0.0f, 0.0f, 0.0f, 1.0f);
    gl->glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    gl->glEnable(GL_DEPTH_TEST);
    gl->glDepthFunc(GL_LESS);
    gl->glDepthMask(GL_TRUE);

    m_shaders->Use(ShaderManager::PICKING);
    QMatrix4x4 mvp = m_camera->MVPMatrix();
    m_shaders->SetMat4(ShaderManager::PICKING, "uMVP", mvp.constData());

    m_mesh->DrawMesh();
    m_fbo->Unbind();
}

uint32_t PickingSystem::QueryPoint(int x, int y) {
    if (!IsReady()) return 0;
    return m_fbo->ReadFaceID(x, y);
}

void PickingSystem::QueryRegion(int x0, int y0, int x1, int y1,
    std::vector<uint32_t>& outIDs) {
    if (!IsReady()) return;
    m_fbo->ReadRegion(x0, y0, x1, y1, outIDs);
}
