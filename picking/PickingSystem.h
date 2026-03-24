#pragma once
#include <QObject>
#include <cstdint>
#include <vector>

class PickingFBO;
class SelectionManager;
class MeshBuffer;
class ShaderManager;
class CameraController;

class PickingSystem : public QObject {
    Q_OBJECT
public:
    explicit PickingSystem(QObject* parent = nullptr);

    void Init(PickingFBO* fbo,
        MeshBuffer* mesh,
        ShaderManager* shaders,
        CameraController* camera,
        SelectionManager* sel);

    void     RenderPickingPass();
    uint32_t QueryPoint(int x, int y);
    void     QueryRegion(int x0, int y0, int x1, int y1,
        std::vector<uint32_t>& outIDs);

    bool IsReady() const { return m_fbo && m_mesh && m_shaders && m_camera; }

private:
    PickingFBO* m_fbo = nullptr;
    MeshBuffer* m_mesh = nullptr;
    ShaderManager* m_shaders = nullptr;
    CameraController* m_camera = nullptr;
    SelectionManager* m_sel = nullptr;
};