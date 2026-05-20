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

    enum class RenderMode { RENDER_NORMAL, RENDER_WIREFRAME, RENDER_SHADED };

    GLRenderer() = default;
    ~GLRenderer() = default;

    bool Init(int w, int h);
    void Resize(int w, int h);
    void Destroy();

    void LoadScene(const MeshDB& db);
    void LoadScene(const MeshDB& db, const MeshUploadData& uploadData);
    void Clear();

    void Render(const SelectionManager& sel, LODManager::Quality lod);

    PickingFBO& GetPickingFBO() { return m_faceFBO; }
    PickingFBO& GetEdgePickingFBO() { return m_edgeFBO; }
    MeshBuffer& GetMeshBuffer() { return m_mesh; }
    ShaderManager& GetShaders() { return m_shaders; }
    CameraController& GetCamera() { return m_camera; }

    bool IsSceneLoaded() const { return m_mesh.IsReady(); }

    void SetPivotVisible(bool visible, const QVector3D& pos = {});

    void UpdateSelectionTexture(const std::unordered_set<uint32_t>& ids,
        int minFaceID, int maxFaceID);
    void UpdateEdgeSelectionTexture(const std::unordered_set<int>& ids);

    void RenderPickingPassPublic() { RenderFacePickingPass(); }
    void RenderEdgePickingPassPublic() { RenderEdgePickingPass(); }
    void SetRenderMode(RenderMode mode) { m_renderMode = mode; }

private:
    void RenderFacePickingPass();
    void RenderEdgePickingPass();
    void RenderMainPass(const SelectionManager& sel);
    void RenderEdgePass(const SelectionManager& sel);
    void RenderAxes();
    void BuildAxesGeometry();
    void BuildPivotGeometry();
    void RenderPivotMarker();
    void WarmupShaders();
    void CreateSelTex(unsigned int& tex);

    ShaderManager    m_shaders;
    MeshBuffer       m_mesh;
    PickingFBO       m_faceFBO;
    PickingFBO       m_edgeFBO;
    CameraController m_camera;

    unsigned int m_axesVAO = 0;
    unsigned int m_axesVBO = 0;
    int          m_axesVertCount = 0;

    unsigned int m_pivotVAO = 0;
    unsigned int m_pivotVBO = 0;
    int          m_pivotVertCount = 0;
    bool         m_pivotVisible = false;
    QVector3D    m_pivotPos;

    unsigned int m_selMaskTex = 0;
    int          m_selMaskTexSize = 0;  // texel 数量
    int          m_selMaskMinID = 0;  // 已选 ID 最小值
    unsigned int m_edgeSelTex = 0;
    int          m_edgeSelTexSize = 0;


    int m_vpW = 1, m_vpH = 1;



    RenderMode m_renderMode = RenderMode::RENDER_NORMAL;//控制渲染模式
};
