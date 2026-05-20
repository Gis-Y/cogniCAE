#include "ui/GLViewport.h"
#include "render/FBO.h"
#include "app/AppState.h"
#include "scene/SceneGraph.h"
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
    fmt.setDepthBufferSize(32);
    fmt.setSamples(8);   // ← 开启 8x MSAA，消除所有锯齿
    setFormat(fmt);
    setMouseTracking(true);

    connect(&m_renderer.GetCamera(), &CameraController::ZoomStarted, &m_lod, &LODManager::OnZoomStarted);
    connect(&m_renderer.GetCamera(), &CameraController::ZoomStopped, &m_lod, &LODManager::OnZoomStopped);
    connect(&m_renderer.GetCamera(), &CameraController::NeedsRedraw, this, QOverload<>::of(&QWidget::update));
    connect(&m_sel, &SelectionManager::HoverChanged, this, &GLViewport::OnHoverChanged);
    connect(&m_sel, &SelectionManager::SelectionChanged, this, &GLViewport::OnSelectionChanged);
    connect(&m_sel, &SelectionManager::EdgeHoverChanged, this, &GLViewport::OnEdgeHoverChanged);
    connect(&m_sel, &SelectionManager::EdgeSelectionChanged, this, &GLViewport::OnEdgeSelectionChanged);
    connect(&m_lod, &LODManager::QualityChanged, this, [this](LODManager::Quality) { update(); });
}

GLViewport::~GLViewport() {
    makeCurrent(); m_renderer.Destroy(); doneCurrent();
}

void GLViewport::initializeGL() {
    if (!m_renderer.Init(width(), height())) {
        qCritical() << "[GLViewport] GLRenderer init failed"; return;
    }
    m_picking.Init(&m_renderer.GetPickingFBO(),
        &m_renderer.GetMeshBuffer(),
        &m_renderer.GetShaders(),
        &m_renderer.GetCamera(), &m_sel);
    m_lasso.Init(&m_picking, &m_sel, &m_renderer.GetEdgePickingFBO());   // ← 新增第三个参数
    qDebug() << "[GLViewport] GL" << (char*)glGetString(GL_VERSION);
}

void GLViewport::resizeGL(int w, int h) { m_renderer.Resize(w, h); }

void GLViewport::paintGL() {
    FBO::SetDefaultFBO(defaultFramebufferObject());
    // ── 在 paintGL 里统一上传，GL 上下文由 Qt 保证有效 ──────────────
    if (m_selTexDirty) {
        const MeshDB& db = AppState::Instance().GetMeshDB();
        int minID = db.MinFaceID();
        int maxID = db.MaxFaceID();
        qDebug() << "[Sel] faceID range:" << minID << "-" << maxID
            << "selected count:" << m_sel.SelectedIDs().size();
        m_renderer.UpdateSelectionTexture(
            m_sel.SelectedIDs(), minID, maxID);
        m_selTexDirty = false;
    }
    if (m_edgeSelTexDirty) {
        m_renderer.UpdateEdgeSelectionTexture(m_sel.SelectedEdgeIDs());
        m_edgeSelTexDirty = false;
    }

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
    m_selTexDirty = false;
    m_edgeSelTexDirty = false;
    doneCurrent();
    update();
}

void GLViewport::LoadScene(const MeshDB& db, const MeshUploadData& uploadData) {
    makeCurrent();
    m_renderer.LoadScene(db, uploadData);
    m_sceneLoaded = true;
    m_selTexDirty = false;
    m_edgeSelTexDirty = false;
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


void GLViewport::SetRenderMode(GLRenderer::RenderMode mode) {
    m_renderer.SetRenderMode(mode);
    update();
}

void GLViewport::SetSelectMode(SelectionManager::SelectMode mode) {
    m_sel.SetMode(mode);
    // 切换模式时清除上一模式的选中状态
    m_sel.ClearSelection();
    m_sel.ClearEdgeSelection();


    update();
}

// ─────────────────────────────────────────────────────────────────────────────
//  点击处理（根据模式分发）
// ─────────────────────────────────────────────────────────────────────────────
void GLViewport::HandleClick(int x, int y, Qt::KeyboardModifiers mod) {
    if (m_sel.GetMode() == SelectionManager::MODE_NONE) return;  // ← 新增
    bool ctrl = (mod & Qt::ControlModifier) != 0;

    switch (m_sel.GetMode()) {

    case SelectionManager::MODE_FACE: {
        uint32_t id = m_picking.QueryPoint(x, y);
        if (id == 0) break;          // ← 点空白不清选中
        if (ctrl) m_sel.ToggleSelect(id);
        else      m_sel.SetSelect(id);
        emit FaceClicked(id);
        break;
    }

    case SelectionManager::MODE_EDGE: {
        PickingFBO& edgeFBO = m_renderer.GetEdgePickingFBO();

        // 精确像素
        uint32_t raw = edgeFBO.ReadFaceID(x, y);
        if (raw == 0) {
            QPoint nearest = edgeFBO.FindNearestPixel(x, y, 12);
            if (nearest.x() >= 0)
                raw = edgeFBO.ReadFaceID(nearest.x(), nearest.y());
        }

        // ── 若拾取到的边已经高亮，在附近区域找另一条未高亮的边 ──────
        if (raw != 0 && m_sel.IsEdgeSelected((int)raw)) {
            std::vector<uint32_t> regionIDs;
            edgeFBO.ReadRegion(x - 10, y - 10, x + 10, y + 10, regionIDs);
            for (uint32_t id : regionIDs) {
                if (id != 0 && id != raw && !m_sel.IsEdgeSelected((int)id)) {
                    raw = id;   // 优先选未高亮的相邻边
                    break;
                }
            }
        }

        int compactID = (int)raw;
        if (compactID == 0) break;
        if (ctrl) m_sel.ToggleEdgeSelect(compactID);
        else      m_sel.SetEdgeSelect(compactID);
        emit EdgeClicked(compactID);
        break;
    }

    case SelectionManager::MODE_ASSEMBLY: {
        uint32_t faceID = m_picking.QueryPoint(x, y);
        if (faceID == 0) break;

        const std::vector<int>& siblings =
            AppState::Instance().GetSceneGraph()
            .GetSiblingFaces((int)faceID);

        // 没找到兄弟面则只处理当前面
        const std::vector<int> targets =
            siblings.empty()
            ? std::vector<int>{ (int)faceID }
        : siblings;

        std::vector<uint32_t> faceVec;
        faceVec.reserve(targets.size());

        for (int fid : targets) {
            if (fid > 0) {
                faceVec.push_back(static_cast<uint32_t>(fid));
            }
        }

        std::vector<uint32_t> selectedFaceVec;

        if (ctrl) {
            // Ctrl+点击：追加到已选
            auto curFaces = m_sel.SelectedIDs();
            for (uint32_t id : faceVec) curFaces.insert(id);
            selectedFaceVec.assign(curFaces.begin(), curFaces.end());
        }
        else {
            selectedFaceVec = faceVec;
        }

        m_sel.ClearEdgeSelection();
        m_sel.SetSelectMulti(selectedFaceVec);
        emit AssemblyFaceClicked(faceID);
        break;
    }
    }
}


// GLViewport.cpp — keyPressEvent
void GLViewport::keyPressEvent(QKeyEvent* e) {
    if (e->key() == Qt::Key_Escape) {
        m_sel.ClearSelection();
        m_sel.ClearEdgeSelection();
        update();
    }
}

// ─────────────────────────────────────────────────────────────────────────────
//  Hover 处理
// ─────────────────────────────────────────────────────────────────────────────
void GLViewport::HandleHover(int x, int y) {
    if (m_sel.GetMode() == SelectionManager::MODE_NONE) return;  // ← 新增
    switch (m_sel.GetMode()) {
    case SelectionManager::MODE_FACE:
    case SelectionManager::MODE_ASSEMBLY: {
        uint32_t id = m_picking.QueryPoint(x, y);
        m_sel.SetHover(id);
        m_sel.SetEdgeHover(0);
        break;
    }
    case SelectionManager::MODE_EDGE: {
        PickingFBO& edgeFBO = m_renderer.GetEdgePickingFBO();

        uint32_t raw = edgeFBO.ReadFaceID(x, y);

        // hover 搜索半径小一点（6px），避免误触
        if (raw == 0) {
            QPoint nearest = edgeFBO.FindNearestPixel(x, y, 6);
            if (nearest.x() >= 0)
                raw = edgeFBO.ReadFaceID(nearest.x(), nearest.y());
        }

        m_sel.SetEdgeHover((int)raw);
        m_sel.SetHover(0);
        break;
    }
    }
}

// ─────────────────────────────────────────────────────────────────────────────
void GLViewport::mousePressEvent(QMouseEvent* e) {
    m_pressPos = e->pos(); m_lastPos = e->pos(); m_hasMoved = false;

    if (e->button() == Qt::MiddleButton) {
        makeCurrent();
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
        auto mode = m_sel.GetMode();
        // MODE_NONE 和边模式不支持框选（边有专属区域选取）
        m_drag = (mode == SelectionManager::MODE_NONE ||
            mode == SelectionManager::MODE_EDGE)
            ? DragMode::None : DragMode::Lasso;
    }
}

void GLViewport::mouseReleaseEvent(QMouseEvent* e) {
    if (e->button() == Qt::MiddleButton) {
        m_renderer.GetCamera().OrbitEnd();
        m_renderer.SetPivotVisible(false);
        m_lod.OnOrbitStopped();
        m_drag = DragMode::None; update();
    }
    else if (e->button() == Qt::RightButton) {
        m_renderer.GetCamera().PanEnd();
        m_drag = DragMode::None;
    }
    else if (e->button() == Qt::LeftButton) {
        if (m_drag == DragMode::Lasso && m_hasMoved) {
            makeCurrent();
            m_renderer.RenderPickingPassPublic();
            if (m_sel.GetMode() == SelectionManager::MODE_EDGE)
                m_renderer.RenderEdgePickingPassPublic();   // ← 边模式需要
            bool add = (e->modifiers() & Qt::ControlModifier) != 0;
            m_lasso.DragEnd(add);
            doneCurrent();
        }
        else {
            makeCurrent();
            m_renderer.RenderPickingPassPublic();
            m_renderer.RenderEdgePickingPassPublic();
            HandleClick(e->pos().x(), e->pos().y(), e->modifiers());
            doneCurrent();
        }
        m_drag = DragMode::None; update();
    }
}

void GLViewport::mouseMoveEvent(QMouseEvent* e) {
    int x = e->pos().x(), y = e->pos().y();

    if (m_drag == DragMode::Orbit) {
        m_renderer.GetCamera().OrbitMove(x, y); m_hasMoved = true;
    }
    else if (m_drag == DragMode::Pan) {
        m_renderer.GetCamera().PanMove(x, y); m_hasMoved = true;
    }
    else if (m_drag == DragMode::Lasso) {
        if (!m_hasMoved) {
            QPoint d = e->pos() - m_pressPos;
            if (std::abs(d.x()) + std::abs(d.y()) > 4) {
                m_lasso.DragBegin(m_pressPos.x(), m_pressPos.y());
                m_hasMoved = true;
            }
        }
        if (m_hasMoved) { m_lasso.DragMove(x, y); update(); }
    }
    else {
        if (m_sceneLoaded && ShouldUpdateHover(x, y)) {
            m_lastHoverPos = { x, y };
            makeCurrent();
            HandleHover(x, y);
            doneCurrent();
        }
    }
    m_lastPos = e->pos();
}

void GLViewport::wheelEvent(QWheelEvent* e) {
    double delta = e->angleDelta().y();
    if (std::abs(delta) < 1.0) return;
    // delta 比例缩放：标准鼠标一格 = 120，每格缩放 15%
    // 触控板快速滑动 delta 更大，自动加速；慢速滑动细腻
    double steps = delta / 120.0;
    double factor = std::pow(1.15, steps);   // 1.15^1=15%, 1.15^2=32%...


    QPoint pos = e->position().toPoint();
    m_renderer.GetCamera().Zoom(factor, pos.x(), pos.y());
}

void GLViewport::OnHoverChanged(uint32_t id) {
    emit FaceHovered(id); update();
}
void GLViewport::OnSelectionChanged() {
    /*makeCurrent();
    const MeshDB& db = AppState::Instance().GetMeshDB();
    m_renderer.UpdateSelectionTexture(
        m_sel.SelectedIDs(),
        db.MinFaceID(),
        db.MaxFaceID());
    doneCurrent();*/
    m_selTexDirty = true;
    emit SelectionChanged(m_sel.SelectedIDs());
    update();
}
void GLViewport::OnEdgeHoverChanged(int id) {
    emit EdgeHovered(id); update();
}
void GLViewport::OnEdgeSelectionChanged() {
    /*makeCurrent();
    m_renderer.UpdateEdgeSelectionTexture(m_sel.SelectedEdgeIDs());
    doneCurrent();*/
    m_edgeSelTexDirty = true;
    emit EdgeSelectionChanged(m_sel.SelectedEdgeIDs()); update();
}

bool GLViewport::ShouldUpdateHover(int x, int y) {
    int dx = x - m_lastHoverPos.x(), dy = y - m_lastHoverPos.y();
    return dx * dx + dy * dy >= HOVER_THRESHOLD_PX * HOVER_THRESHOLD_PX;
}

QVector3D GLViewport::PickPivotPoint(int x, int y) {
    CameraController& cam = m_renderer.GetCamera();
    auto unproject = [&](int sx, int sy, float depth) -> std::pair<bool, QVector3D> {
        float ndcX = 2.0f * float(sx) / float(width()) - 1.0f;
        float ndcY = -2.0f * float(sy) / float(height()) + 1.0f;
        float ndcZ = 2.0f * depth - 1.0f;
        bool ok = false;
        QMatrix4x4 inv = cam.MVPMatrix().inverted(&ok);
        if (!ok) return { false,{} };
        QVector4D w = inv * QVector4D(ndcX, ndcY, ndcZ, 1.0f);
        if (std::abs(w.w()) < 1e-8f) return { false,{} };
        return { true, QVector3D(w.x(),w.y(),w.z()) / w.w() };
        };
    auto& fbo = m_renderer.GetPickingFBO();
    float depth = fbo.ReadDepth(x, y);
    if (depth < 0.9999f) {
        auto [ok, pt] = unproject(x, y, depth);
        if (ok) return pt;
    }
    QPoint nearest = fbo.FindNearestPixel(x, y, 80);
    if (nearest.x() >= 0) {
        float d = fbo.ReadDepth(nearest.x(), nearest.y());
        if (d < 0.9999f) {
            auto [ok, pt] = unproject(nearest.x(), nearest.y(), d);
            if (ok) return pt;
        }
    }
    return cam.Pivot().isNull() ? cam.Position() : cam.Pivot();
}
