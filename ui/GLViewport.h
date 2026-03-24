#pragma once
#include <QOpenGLWidget>  // Qt5::Widgets — always safe to include
#include <QPoint>
#include <unordered_set>
#include <cstdint>

#include "render/GLRenderer.h"
#include "picking/PickingSystem.h"
#include "picking/SelectionManager.h"
#include "picking/LassoSelector.h"
#include "lod/LODManager.h"

class GLViewport : public QOpenGLWidget {
    Q_OBJECT
public:
    explicit GLViewport(QWidget* parent = nullptr);
    ~GLViewport() override;

    void LoadScene(const MeshDB& db);
    void ClearScene();

    GLRenderer& Renderer() { return m_renderer; }
    SelectionManager& Selection() { return m_sel; }
    CameraController& Camera() { return m_renderer.GetCamera(); }

signals:
    void FaceHovered(uint32_t faceID);
    void FaceClicked(uint32_t faceID);
    void SelectionChanged(const std::unordered_set<uint32_t>& ids);

protected:
    void initializeGL()          override;
    void resizeGL(int w, int h)  override;
    void paintGL()               override;

    void mousePressEvent(QMouseEvent* e) override;
    void mouseReleaseEvent(QMouseEvent* e) override;
    void mouseMoveEvent(QMouseEvent* e) override;
    void wheelEvent(QWheelEvent* e) override;
    void paintEvent(QPaintEvent* e) override;

private slots:
    void OnHoverChanged(uint32_t id);
    void OnSelectionChanged();

private:
    QVector3D PickPivotPoint(int x, int y);
    bool      ShouldUpdateHover(int x, int y);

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
    QPoint   m_lastHoverPos = { -99, -99 };
    static constexpr int HOVER_THRESHOLD_PX = 3;
    bool     m_sceneLoaded = false;
};