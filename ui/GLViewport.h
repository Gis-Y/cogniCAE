#pragma once
#include <QOpenGLWidget>
#include <QPoint>
#include <QToolBar>
#include <unordered_set>
#include <cstdint>

#include "render/GLRenderer.h"
#include "picking/PickingSystem.h"
#include "picking/SelectionManager.h"
#include "picking/LassoSelector.h"
#include "lod/LODManager.h"

class MeshDB;

class GLViewport : public QOpenGLWidget {
    Q_OBJECT
public:
    explicit GLViewport(QWidget* parent = nullptr);
    ~GLViewport() override;

    void LoadScene(const MeshDB& db);
    void LoadScene(const MeshDB& db, const MeshUploadData& uploadData);
    void ClearScene();

    GLRenderer& Renderer() { return m_renderer; }
    SelectionManager& Selection() { return m_sel; }
    CameraController& Camera() { return m_renderer.GetCamera(); }

    // 外部设置选取模式（工具栏调用）
    void SetSelectMode(SelectionManager::SelectMode mode);

    //设置渲染模式
    void SetRenderMode(GLRenderer::RenderMode mode);

    // 装配体选取：根据面 ID 找出同组所有面 ID
    // 由外部（CogniCAE）提供 SceneGraph 查询，这里只发 signal
signals:
    void FaceHovered(uint32_t faceID);
    void FaceClicked(uint32_t faceID);
    void EdgeClicked(int compactEdgeID);
    void EdgeHovered(int compactEdgeID);
    void SelectionChanged(const std::unordered_set<uint32_t>& ids);
    void EdgeSelectionChanged(const std::unordered_set<int>& ids);
    // 装配体模式下点击，由外部解析层级
    void AssemblyFaceClicked(uint32_t faceID);

protected:
    void initializeGL()          override;
    void resizeGL(int w, int h)  override;
    void paintGL()               override;
    void mousePressEvent(QMouseEvent* e) override;
    void mouseReleaseEvent(QMouseEvent* e) override;
    void mouseMoveEvent(QMouseEvent* e) override;
    void wheelEvent(QWheelEvent* e) override;
    void paintEvent(QPaintEvent* e) override;
    void keyPressEvent(QKeyEvent* e) override;

private slots:
    void OnHoverChanged(uint32_t id);
    void OnSelectionChanged();
    void OnEdgeHoverChanged(int id);
    void OnEdgeSelectionChanged();

private:
    QVector3D PickPivotPoint(int x, int y);
    bool      ShouldUpdateHover(int x, int y);

    // 根据当前模式处理点击
    void HandleClick(int x, int y, Qt::KeyboardModifiers mod);
    void HandleHover(int x, int y);

    GLRenderer       m_renderer;
    PickingSystem    m_picking;
    SelectionManager m_sel;
    LassoSelector    m_lasso;
    LODManager       m_lod;

    enum class DragMode { None, Orbit, Pan, Lasso };
    DragMode m_drag = DragMode::None;
    QPoint   m_lastPos;
    QPoint   m_pressPos;
    bool     m_hasMoved = false;
    QPoint   m_lastHoverPos = { -99,-99 };
    static constexpr int HOVER_THRESHOLD_PX = 3;
    bool     m_sceneLoaded = false;


    bool m_selTexDirty = false;
    bool m_edgeSelTexDirty = false;
};
