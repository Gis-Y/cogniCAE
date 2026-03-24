#pragma once
#include "render/ShaderManager.h"
#include "render/MeshBuffer.h"
#include "render/FBO.h"
#include "render/PickingFBO.h"
#include "render/CameraController.h"
#include "lod/LODManager.h"
#include "model/MeshDB.h"
#include <QVector3D>
#include <unordered_set>
#include <cstdint>

class SelectionManager;

class GLRenderer {
public:
    GLRenderer() = default;
    ~GLRenderer() = default;

    bool Init(int w, int h);
    void Resize(int w, int h);
    void Destroy();

    void LoadScene(const MeshDB& db);
    void Clear();

    void Render(const SelectionManager& sel, LODManager::Quality lod);

    PickingFBO& GetPickingFBO() { return m_pickFBO; }
    MeshBuffer& GetMeshBuffer() { return m_mesh; }
    ShaderManager& GetShaders() { return m_shaders; }
    CameraController& GetCamera() { return m_camera; }

    bool IsSceneLoaded() const { return m_mesh.IsReady(); }

    // 枢轴准星控制
    void SetPivotVisible(bool visible, const QVector3D& pos = {});

    // 多选高亮：选中变化时由 GLViewport 调用
    void UpdateSelectionTexture(const std::unordered_set<uint32_t>& ids);

    // 供 GLViewport 在 DragEnd 前手动刷新 picking FBO
    void RenderPickingPassPublic() { RenderPickingPass(); }

private:
    void RenderPickingPass();
    void RenderMainPass(const SelectionManager& sel);
    void RenderEdgePass();
    void RenderAxes();
    void BuildAxesGeometry();
    void BuildPivotGeometry();
    void RenderPivotMarker();
    void WarmupShaders();

    ShaderManager    m_shaders;
    MeshBuffer       m_mesh;
    PickingFBO       m_pickFBO;
    CameraController m_camera;

    unsigned int m_axesVAO = 0;
    unsigned int m_axesVBO = 0;
    int          m_axesVertCount = 0;

    unsigned int m_pivotVAO = 0;
    unsigned int m_pivotVBO = 0;
    int          m_pivotVertCount = 0;
    bool         m_pivotVisible = false;
    QVector3D    m_pivotPos;

    // 多选纹理
    unsigned int m_selectionTex = 0;
    int          m_selectionCount = 0;

    int m_vpW = 1, m_vpH = 1;
};