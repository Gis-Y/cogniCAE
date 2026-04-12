#include "render/CameraController.h"
#include <QtMath>
#include <QDebug>
#include <algorithm>

CameraController::CameraController(QObject* parent) : QObject(parent) {
    m_zoomTimer.setSingleShot(false);
    m_zoomTimer.setInterval(100);
    connect(&m_zoomTimer, &QTimer::timeout, this, &CameraController::OnZoomTimer);
}

void CameraController::SetViewport(int w, int h) {
    m_vpW = std::max(w, 1);
    m_vpH = std::max(h, 1);
}

void CameraController::FitAll(const float bmin[3], const float bmax[3]) {
    float cx = (bmin[0] + bmax[0]) * 0.5f;
    float cy = (bmin[1] + bmax[1]) * 0.5f;
    float cz = (bmin[2] + bmax[2]) * 0.5f;
    float dx = bmax[0] - bmin[0], dy = bmax[1] - bmin[1], dz = bmax[2] - bmin[2];
    float radius = 0.5f * std::sqrt(dx * dx + dy * dy + dz * dz);
    if (radius < 1e-6f) radius = 1.0f;
    m_target = { cx, cy, cz };
    float dist = radius / std::sin(qDegreesToRadians(m_fovY * 0.5f)) * 1.2f;
    m_eye = m_target + QVector3D(0, 0, dist);
    m_up = { 0, 1, 0 };
    m_near = dist * 0.005f;   // 原来 0.001f → 收紧 5 倍
    m_far = dist * 10.0f;    // 不变，比值从 1:10000 降到 1:2000
    emit NeedsRedraw();
}

QMatrix4x4 CameraController::ViewMatrix() const {
    QMatrix4x4 v; v.lookAt(m_eye, m_target, m_up); return v;
}
QMatrix4x4 CameraController::ProjectionMatrix() const {
    QMatrix4x4 p;
    float aspect = (m_vpH > 0) ? float(m_vpW) / float(m_vpH) : 1.0f;
    p.perspective(m_fovY, aspect, m_near, m_far);
    return p;
}
QMatrix4x4 CameraController::MVPMatrix() const {
    return ProjectionMatrix() * ViewMatrix();
}
QMatrix4x4 CameraController::MVPMatrix(const QMatrix4x4& model) const {
    return ProjectionMatrix() * ViewMatrix() * model;
}
QMatrix3x3 CameraController::NormalMatrix() const {
    return ViewMatrix().normalMatrix();
}
QVector3D CameraController::LightDir() const {
    // 光源方向跟着相机走，从右上方照射
    QVector3D fwd = (m_target - m_eye).normalized();
    QVector3D right = QVector3D::crossProduct(fwd, m_up).normalized();
    return -(right * 0.5f + m_up * 0.7f + fwd * 0.3f).normalized();
}

// ── Orbit ─────────────────────────────────────────────────────────────────────
// ── Arcball 映射 ──────────────────────────────────────────────────────────────
// 把屏幕坐标归一化到 [-1,1]，投影到半球面
// 球外区域用双曲面过渡（Bell 方法），消除边缘不连续
QVector3D CameraController::MapToSphere(int x, int y) const {
    // 归一化到 [-1, 1]，以视口中心为原点
    float nx = (2.0f * float(x) / float(m_vpW)) - 1.0f;
    float ny = -(2.0f * float(y) / float(m_vpH)) + 1.0f;

    float len2 = nx * nx + ny * ny;

    float nz;
    if (len2 <= 0.5f) {
        // 球面内部：标准半球投影
        nz = std::sqrt(1.0f - len2);
    }
    else {
        // 球面外部：双曲面过渡（Bell 改进，避免边缘跳变）
        nz = 0.5f / std::sqrt(len2);
    }

    return QVector3D(nx, ny, nz).normalized();
}

// ── OrbitBegin ────────────────────────────────────────────────────────────────
void CameraController::OrbitBegin(int x, int y, const QVector3D& pivot) {
    m_orbiting = true;
    m_hasPivot = true;
    m_orbitPivot = pivot;
    m_arcballStart = MapToSphere(x, y);
}

// ── OrbitMove ────────────────────────────────────────────────────────────────
void CameraController::OrbitMove(int x, int y) {
    if (!m_orbiting) return;

    QVector3D arcballEnd = MapToSphere(x, y);

    // 两点点积接近 1 时跳过（防止极小扰动产生 NaN）
    float dot = QVector3D::dotProduct(m_arcballStart, arcballEnd);
    dot = std::clamp(dot, -1.0f, 1.0f);
    if (dot > 0.9999f) return;

    // 旋转轴 = 两球面向量叉积（在相机空间）
    QVector3D axis = QVector3D::crossProduct(m_arcballStart, arcballEnd).normalized();
    float     angle = std::acos(dot) * (180.0f / float(M_PI)) * 2.5f; // 2.5 = 灵敏度系数

    // 轴从相机空间变换到世界空间
    QMatrix4x4 viewInv = ViewMatrix().inverted();
    QVector3D  worldAxis = viewInv.mapVector(axis).normalized();

    // 绕 pivot 用四元数旋转 eye/target
    QQuaternion q = QQuaternion::fromAxisAndAngle(worldAxis, angle);

    m_eye = m_orbitPivot + q.rotatedVector(m_eye - m_orbitPivot);
    m_target = m_orbitPivot + q.rotatedVector(m_target - m_orbitPivot);
    m_up = q.rotatedVector(m_up).normalized();

    // 防止 up 退化
    if (m_up.length() < 0.01f) m_up = QVector3D(0, 1, 0);

    // 更新裁剪平面
    float dist = (m_eye - m_target).length();
    m_near = std::max(dist * 0.005f, 0.01f);   // 原来 0.0001f
    m_far = dist * 100.0f;

    // 关键：更新起点为当前点，下一帧继续做增量旋转
    m_arcballStart = arcballEnd;

    emit NeedsRedraw();
}

// ── OrbitEnd ─────────────────────────────────────────────────────────────────
void CameraController::OrbitEnd() {
    m_orbiting = false;
    m_hasPivot = false;
    emit NeedsRedraw();
}

// ── Pan ───────────────────────────────────────────────────────────────────────
void CameraController::PanBegin(int x, int y) {
    m_panning = true;
    m_panLastX = x;
    m_panLastY = y;
}
void CameraController::PanMove(int x, int y) {
    if (!m_panning) return;
    int dx = x - m_panLastX, dy = y - m_panLastY;
    m_panLastX = x; m_panLastY = y;
    float dist = (m_eye - m_target).length();
    float upp = 2.0f * dist * std::tan(qDegreesToRadians(m_fovY * 0.5f)) / float(m_vpH);
    QVector3D right = QVector3D::crossProduct(m_eye - m_target, m_up).normalized();
    QVector3D delta = right * (-dx * upp) + m_up * (dy * upp);
    m_eye += delta;
    m_target += delta;
    emit NeedsRedraw();
}
void CameraController::PanEnd() { m_panning = false; }

// ── Zoom ─────────────────────────────────────────────────────────────────────
void CameraController::Zoom(double factor, int mouseX, int mouseY) {
    if (m_zoomTimerId == -1) {
        emit ZoomStarted();
        m_zoomTimer.start();
        m_zoomTimerId = 0;
    }
    m_zoomCountdown = 3;

    QMatrix4x4 view = ViewMatrix();
    QMatrix4x4 proj = ProjectionMatrix();
    QMatrix4x4 vp = proj * view;

    // 焦点深度
    QVector4D fNDC = vp * QVector4D(m_target, 1.0f);
    float fDepth = (std::abs(fNDC.w()) > 1e-8f) ? fNDC.z() / fNDC.w() : 0.0f;

    // 鼠标反投影
    float ndcX = (2.0f * mouseX / m_vpW) - 1.0f;
    float ndcY = 1.0f - (2.0f * mouseY / m_vpH);
    bool ok;
    QMatrix4x4 vpInv = vp.inverted(&ok);
    if (!ok) return;
    QVector4D w4 = vpInv * QVector4D(ndcX, ndcY, fDepth, 1.0f);
    if (std::abs(w4.w()) < 1e-8f) return;
    QVector3D P = QVector3D(w4.x(), w4.y(), w4.z()) / w4.w();

    float dist = (m_eye - m_target).length();

    // ── 关键修复：最小步长保证近距离仍有效 ─────────────────────────────────
    float frac = float(1.0 - 1.0 / factor);
    float rawDelta = (P - m_eye).length() * frac;
    // 最小步长 = 场景对角线的 0.05%，保证极近时仍能移动
    float minStep = std::max(dist * 0.005f, 0.0001f);
    if (rawDelta < minStep) {
        // 沿视线方向强制移动最小步长
        QVector3D dir = (P - m_eye);
        float len = dir.length();
        if (len > 1e-8f) {
            QVector3D step = dir / len * minStep * (factor > 1.0 ? 1.0f : -1.0f);
            m_eye += step;
            m_target += step;
        }
    }
    else {
        QVector3D delta = (P - m_eye) * frac;
        m_eye += delta;
        m_target += delta;
    }

    // 更新裁剪平面
    float newDist = (m_eye - m_target).length();
    m_near = std::max(newDist * 0.005f, 0.001f);
    m_far = newDist * 100.0f;

    emit NeedsRedraw();
}

void CameraController::FocusOn(const QVector3D& center, float radius) {
    float dist = radius / std::sin(qDegreesToRadians(m_fovY * 0.5f)) * 1.5f;
    QVector3D dir = (m_eye - m_target).normalized();
    m_target = center;
    m_eye = center + dir * dist;
    m_near = dist * 0.005f;   // 原来 0.001f
    m_far = dist * 10.0f;
    emit NeedsRedraw();
}

void CameraController::OnZoomTimer() {
    if (m_zoomCountdown <= 0) {
        m_zoomTimer.stop();
        m_zoomTimerId = -1;
        emit ZoomStopped();
        emit NeedsRedraw();
    }
    else {
        --m_zoomCountdown;
    }
}