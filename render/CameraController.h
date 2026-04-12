#pragma once
#include <QMatrix4x4>
#include <QVector3D>
#include <QVector4D>
#include <QQuaternion>
#include <QTimer>
#include <QObject>

class CameraController : public QObject {
    Q_OBJECT
public:
    explicit CameraController(QObject* parent = nullptr);

    void SetViewport(int w, int h);
    void FitAll(const float bmin[3], const float bmax[3]);

    QMatrix4x4 ViewMatrix()       const;
    QMatrix4x4 ProjectionMatrix() const;
    QMatrix4x4 MVPMatrix()        const;
    QMatrix4x4 MVPMatrix(const QMatrix4x4& model) const;
    QMatrix3x3 NormalMatrix()     const;
    QVector3D  Position()         const { return m_eye; }
    QVector3D  LightDir()         const;
    QVector3D  Target()           const { return m_target; }   // ← 新增

    void OrbitBegin(int x, int y, const QVector3D& pivot);
    void OrbitMove(int x, int y);
    void OrbitEnd();

    void PanBegin(int x, int y);
    void PanMove(int x, int y);
    void PanEnd();

    void Zoom(double factor, int mouseX, int mouseY);
    void FocusOn(const QVector3D& center, float radius);

    bool      HasPivot() const { return m_hasPivot; }
    QVector3D Pivot()    const { return m_orbitPivot; }
    bool      IsInteracting() const { return m_orbiting || m_panning; }

signals:
    void NeedsRedraw();
    void ZoomStarted();
    void ZoomStopped();

private slots:
    void OnZoomTimer();

private:
    // ── Arcball 核心 ──────────────────────────────────────────────
    // 把屏幕坐标映射到虚拟半球面（Bell 改进版，边缘用双曲面过渡）
    QVector3D MapToSphere(int x, int y) const;

    QVector3D m_eye{ 0, 0, 10 };
    QVector3D m_target{ 0, 0,  0 };
    QVector3D m_up{ 0, 1,  0 };

    float m_fovY = 45.0f;
    float m_near = 0.01f;
    float m_far = 10000.0f;
    int   m_vpW = 1280;
    int   m_vpH = 800;

    bool      m_orbiting = false;
    bool      m_hasPivot = false;
    QVector3D m_orbitPivot;
    QVector3D m_arcballStart;   // 按下时球面交点（世界空间）

    bool m_panning = false;
    int  m_panLastX = 0, m_panLastY = 0;

    QTimer m_zoomTimer;
    int    m_zoomTimerId = 0;
    int    m_zoomCountdown = 0;
};