#include "ui/GLViewport.h"
#include "render/FBO.h"
#include <QOpenGLFunctions_3_3_Core>
#include <QOpenGLContext>
#include <QMouseEvent>
#include <QWheelEvent>
#include <QPainter>
#include <QSurfaceFormat>
#include <QDebug>
#include <cmath>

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

GLViewport::GLViewport(QWidget* parent) : QOpenGLWidget(parent) {
    QSurfaceFormat fmt;
    fmt.setVersion(3, 3);
    fmt.setProfile(QSurfaceFormat::CoreProfile);
    fmt.setDepthBufferSize(24);
    setFormat(fmt);
    setMouseTracking(true);

    connect(&m_renderer.GetCamera(), &CameraController::ZoomStarted,
        &m_lod, &LODManager::OnZoomStarted);
    connect(&m_renderer.GetCamera(), &CameraController::ZoomStopped,
        &m_lod, &LODManager::OnZoomStopped);
    connect(&m_renderer.GetCamera(), &CameraController::NeedsRedraw,
        this, QOverload<>::of(&QWidget::update));
    connect(&m_sel, &SelectionManager::HoverChanged,
        this, &GLViewport::OnHoverChanged);
    connect(&m_sel, &SelectionManager::SelectionChanged,
        this, &GLViewport::OnSelectionChanged);
    connect(&m_lod, &LODManager::QualityChanged,
        this, [this](LODManager::Quality) { update(); });
}

GLViewport::~GLViewport() {
    makeCurrent();
    m_renderer.Destroy();
    doneCurrent();
}

void GLViewport::initializeGL() {
    if (!m_renderer.Init(width(), height())) {
        qCritical() << "[GLViewport] GLRenderer init failed";
        return;
    }
    m_picking.Init(&m_renderer.GetPickingFBO(),
        &m_renderer.GetMeshBuffer(),
        &m_renderer.GetShaders(),
        &m_renderer.GetCamera(),
        &m_sel);
    m_lasso.Init(&m_picking, &m_sel);
    qDebug() << "[GLViewport] GL" << (char*)glGetString(GL_VERSION);
}

void GLViewport::resizeGL(int w, int h) {
    m_renderer.Resize(w, h);
}

void GLViewport::paintGL() {
    FBO::SetDefaultFBO(defaultFramebufferObject());
    m_renderer.Render(m_sel, m_lod.CurrentQuality());
}

void GLViewport::paintEvent(QPaintEvent* e) {
    QOpenGLWidget::paintEvent(e);
    if (m_lasso.IsActive()) {
        QPainter p(this);
        p.setPen(QPen(QColor(80, 140, 255, 200), 1, Qt::DashLine));
        p.setBrush(QColor(80, 140, 255, 30));
        p.drawRect(m_lasso.CurrentRect());
    }
}

void GLViewport::LoadScene(const MeshDB& db) {
    makeCurrent();
    m_renderer.LoadScene(db);
    m_sceneLoaded = true;
    doneCurrent();
    update();
}

void GLViewport::ClearScene() {
    makeCurrent();
    m_renderer.Clear();
    m_sceneLoaded = false;
    doneCurrent();
    update();
}

// ─────────────────────────────────────────────────────────────────────────────
void GLViewport::mousePressEvent(QMouseEvent* e) {
    m_pressPos = e->pos();
    m_lastPos = e->pos();
    m_hasMoved = false;

    if (e->button() == Qt::MiddleButton) {
        makeCurrent();
        // picking pass 保证 FBO 是最新的
        m_renderer.RenderPickingPassPublic();
        QVector3D pivot = PickPivotPoint(e->pos().x(), e->pos().y());
        doneCurrent();

        m_renderer.GetCamera().OrbitBegin(e->pos().x(), e->pos().y(), pivot);
        m_renderer.SetPivotVisible(true, pivot);
        m_drag = DragMode::Orbit;
        m_lod.OnOrbitStarted();
        update();
    }
    else if (e->button() == Qt::RightButton) {
        m_renderer.GetCamera().PanBegin(e->pos().x(), e->pos().y());
        m_drag = DragMode::Pan;
    }
    else if (e->button() == Qt::LeftButton) {
        m_drag = DragMode::Lasso;
    }
}

void GLViewport::mouseReleaseEvent(QMouseEvent* e) {
    if (e->button() == Qt::MiddleButton) {
        m_renderer.GetCamera().OrbitEnd();
        m_renderer.SetPivotVisible(false);
        m_lod.OnOrbitStopped();
        m_drag = DragMode::None;
        update();
    }
    else if (e->button() == Qt::RightButton) {
        m_renderer.GetCamera().PanEnd();
        m_drag = DragMode::None;
    }
    else if (e->button() == Qt::LeftButton) {
        if (m_drag == DragMode::Lasso && m_hasMoved) {
            makeCurrent();
            m_renderer.RenderPickingPassPublic();  // 确保 FBO 是最新的
            bool add = (e->modifiers() & Qt::ControlModifier) != 0;
            m_lasso.DragEnd(add);
            doneCurrent();
        }
        else {
            makeCurrent();
            uint32_t id = m_picking.QueryPoint(e->pos().x(), e->pos().y());
            doneCurrent();
            if (e->modifiers() & Qt::ControlModifier)
                m_sel.ToggleSelect(id);
            else
                m_sel.SetSelect(id);
            emit FaceClicked(id);
        }
        m_drag = DragMode::None;
        update();
    }
    // 注意：这里没有 hover 逻辑，hover 只在 mouseMoveEvent 里处理
}

void GLViewport::mouseMoveEvent(QMouseEvent* e) {
    int x = e->pos().x();
    int y = e->pos().y();

    if (m_drag == DragMode::Orbit) {
        m_renderer.GetCamera().OrbitMove(x, y);
        m_hasMoved = true;
    }
    else if (m_drag == DragMode::Pan) {
        m_renderer.GetCamera().PanMove(x, y);
        m_hasMoved = true;
    }
    else if (m_drag == DragMode::Lasso) {
        if (!m_hasMoved) {
            QPoint d = e->pos() - m_pressPos;
            if (std::abs(d.x()) + std::abs(d.y()) > 4) {
                m_lasso.DragBegin(m_pressPos.x(), m_pressPos.y());
                m_hasMoved = true;
            }
        }
        if (m_hasMoved) {
            m_lasso.DragMove(x, y);
            update();
        }
    }
    else {
        // 无按键：hover 拾取，需要 GL context
        // mouseMoveEvent 的 hover 分支里，替换原来的代码
        if (m_sceneLoaded && ShouldUpdateHover(x, y)) {
            m_lastHoverPos = { x, y };
            makeCurrent();

            // ── 调试第1步：确认 IsReady ─────────────────────────
            qDebug() << "[DBG] picking ready ="
                << (m_picking.IsReady() ? "YES" : "NO");

            // ── 调试第2步：读 FBO 中心像素，看是否全黑 ─────────────
            auto& fbo = m_renderer.GetPickingFBO();
            if (fbo.IsValid()) {
                auto* gl = QOpenGLContext::currentContext()
                    ->versionFunctions<QOpenGLFunctions_3_3_Core>();
                if (gl) {
                    gl->initializeOpenGLFunctions();
                    gl->glBindFramebuffer(GL_READ_FRAMEBUFFER, fbo.ColorTexture());
                    // 注意：这里故意用 fbo 的实际 FBO id，不是 texture
                    // 先读 fbo 本身
                    gl->glBindFramebuffer(GL_READ_FRAMEBUFFER,
                        /* FBO id, not texture — 需要暴露 m_fbo */ 0);
                }
                qDebug() << "[DBG] pickFBO valid, size ="
                    << fbo.Width() << "x" << fbo.Height();
            }
            else {
                qDebug() << "[DBG] pickFBO NOT valid!";
            }

            // ── 调试第3步：实际拾取 ──────────────────────────────
            uint32_t id = m_picking.QueryPoint(x, y);
            qDebug() << "[DBG] QueryPoint(" << x << "," << y << ") =" << id;

            doneCurrent();
            m_sel.SetHover(id);
        }
    }

    m_lastPos = e->pos();
}

void GLViewport::wheelEvent(QWheelEvent* e) {
    double delta = e->angleDelta().y();
    if (std::abs(delta) < 1.0) return;
    // GLViewport.cpp — wheelEvent
    double factor = (delta > 0) ? 1.04 : (1.0 / 1.04);  // 原来 1.10 → 1.04
    QPoint pos = e->position().toPoint();
    m_renderer.GetCamera().Zoom(factor, pos.x(), pos.y());
}

// ─────────────────────────────────────────────────────────────────────────────
void GLViewport::OnHoverChanged(uint32_t id) {
    emit FaceHovered(id);
    update();
}

void GLViewport::OnSelectionChanged() {
    // ── 同步到 GPU 纹理 ──────────────────────────────────────────
    makeCurrent();
    m_renderer.UpdateSelectionTexture(m_sel.SelectedIDs());
    doneCurrent();

    emit SelectionChanged(m_sel.SelectedIDs());
    update();
}

bool GLViewport::ShouldUpdateHover(int x, int y) {
    int dx = x - m_lastHoverPos.x();
    int dy = y - m_lastHoverPos.y();
    return dx * dx + dy * dy >= HOVER_THRESHOLD_PX * HOVER_THRESHOLD_PX;
}

// ─────────────────────────────────────────────────────────────────────────────
// 调用前须已 makeCurrent()，直接读当前帧缓冲的深度
QVector3D GLViewport::PickPivotPoint(int x, int y) {
    CameraController& cam = m_renderer.GetCamera();

    // 反投影辅助 lambda
    auto unproject = [&](int sx, int sy, float depth) -> std::pair<bool, QVector3D> {
        float ndcX = 2.0f * float(sx) / float(width()) - 1.0f;
        float ndcY = -2.0f * float(sy) / float(height()) + 1.0f;
        float ndcZ = 2.0f * depth - 1.0f;
        bool ok = false;
        QMatrix4x4 inv = cam.MVPMatrix().inverted(&ok);
        if (!ok) return { false, {} };
        QVector4D w = inv * QVector4D(ndcX, ndcY, ndcZ, 1.0f);
        if (std::abs(w.w()) < 1e-8f) return { false, {} };
        return { true, QVector3D(w.x(), w.y(), w.z()) / w.w() };
        };

    auto& pickFBO = m_renderer.GetPickingFBO();

    // ── 1. 鼠标正下方是否直接命中模型 ───────────────────────────
    float depth = pickFBO.ReadDepth(x, y);
    if (depth < 0.9999f) {
        auto [ok, pt] = unproject(x, y, depth);
        if (ok) return pt;
    }

    // ── 2. 向外搜索 picking FBO，找最近的面像素 ─────────────────
    QPoint nearest = pickFBO.FindNearestPixel(x, y, 80);
    if (nearest.x() >= 0) {
        float d = pickFBO.ReadDepth(nearest.x(), nearest.y());
        if (d < 0.9999f) {
            auto [ok, pt] = unproject(nearest.x(), nearest.y(), d);
            if (ok) return pt;
        }
    }

    // ── 3. Fallback：用相机 target ──────────────────────────────
    return cam.Pivot().isNull() ? cam.Position() +
        (cam.Position() - QVector3D{ 0,0,0 }).normalized() * -1.0f
        : cam.Pivot();
}