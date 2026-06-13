#include "render/CameraController.h"
#include <QtMath>
#include <QDebug>
#include <algorithm>
#include <cmath>
#include <cfloat>

CameraController::CameraController(QObject* parent) : QObject(parent) {
    m_zoomTimer.setSingleShot(false);
    m_zoomTimer.setInterval(100);
    connect(&m_zoomTimer, &QTimer::timeout, this, &CameraController::OnZoomTimer);
}

void CameraController::SetViewport(int w, int h) {
    m_vpW = std::max(w, 1);
    m_vpH = std::max(h, 1);
}

// ── 投影模式切换 ────────────────────────────────────────────────────────────
void CameraController::SetProjectionMode(bool ortho) {
    if (ortho == m_useOrtho) return;
    m_useOrtho = ortho;
    if (ortho) {
        // 从当前透视距离反算正交半高，保证切换瞬间画面大小不变
        float dist = (m_eye - m_target).length();
        m_orthoHalfSize = dist * std::tan(qDegreesToRadians(m_fovY * 0.5f));
    }
    UpdateClipPlanes();
    emit NeedsRedraw();
}

void CameraController::UpdateClipPlanes() {
    const float radius = std::max(m_sceneRadius, 1.0f);
    QVector3D forward = m_target - m_eye;
    if (forward.length() < 1e-6f) {
        forward = QVector3D(0, 0, -1);
    }
    else {
        forward.normalize();
    }

    float nearCandidate = 0.0f;
    float farCandidate = 0.0f;
    if (m_hasSceneBounds) {
        nearCandidate = FLT_MAX;
        farCandidate = -FLT_MAX;
        for (int ix = 0; ix < 2; ++ix) {
            for (int iy = 0; iy < 2; ++iy) {
                for (int iz = 0; iz < 2; ++iz) {
                    const QVector3D corner(
                        ix ? m_sceneMax.x() : m_sceneMin.x(),
                        iy ? m_sceneMax.y() : m_sceneMin.y(),
                        iz ? m_sceneMax.z() : m_sceneMin.z());
                    const float depth = QVector3D::dotProduct(corner - m_eye, forward);
                    nearCandidate = std::min(nearCandidate, depth);
                    farCandidate = std::max(farCandidate, depth);
                }
            }
        }
        const float pad = std::max(radius * 0.01f, 0.05f);
        nearCandidate -= pad;
        farCandidate += pad;
    }
    else {
        const float centerDist = QVector3D::dotProduct(m_sceneCenter - m_eye, forward);
        const float pad = radius * 1.35f;
        nearCandidate = centerDist - pad;
        farCandidate = centerDist + pad;
    }

    if (!std::isfinite(nearCandidate) || !std::isfinite(farCandidate) || farCandidate <= 0.0f) {
        const float dist = std::max((m_eye - m_target).length(), 1.0f);
        m_near = std::max(dist * 0.01f, 0.01f);
        m_far = std::max(dist + radius * 2.0f, m_near + 1.0f);
        return;
    }

    const float minRange = std::max(radius * 0.02f, 1.0f);
    m_near = std::max(nearCandidate, 0.01f);
    m_far = std::max(farCandidate, m_near + minRange);
}

void CameraController::FitAll(const float bmin[3], const float bmax[3]) {
    float cx = (bmin[0] + bmax[0]) * 0.5f;
    float cy = (bmin[1] + bmax[1]) * 0.5f;
    float cz = (bmin[2] + bmax[2]) * 0.5f;
    float dx = bmax[0] - bmin[0], dy = bmax[1] - bmin[1], dz = bmax[2] - bmin[2];
    float radius = 0.5f * std::sqrt(dx * dx + dy * dy + dz * dz);
    if (radius < 1e-6f) radius = 1.0f;
    m_sceneCenter = { cx, cy, cz };
    m_sceneMin = { bmin[0], bmin[1], bmin[2] };
    m_sceneMax = { bmax[0], bmax[1], bmax[2] };
    m_hasSceneBounds = true;
    m_sceneRadius = radius;
    m_target = { cx, cy, cz };

    if (m_useOrtho) {
        // 正交：直接用包围盒尺寸设 half-size，加 20% margin
        float maxExtent = std::max({ dx, dy, dz }) * 0.7f;
        m_orthoHalfSize = std::max(maxExtent, 1.0f);
        float dist = m_orthoHalfSize * 5.0f;  // 任意安全距离，正交往后靠一点
        m_eye = m_target + QVector3D(0, 0, dist);
    } else {
        float dist = radius / std::sin(qDegreesToRadians(m_fovY * 0.5f)) * 1.2f;
        m_eye = m_target + QVector3D(0, 0, dist);
    }

    m_up = { 0, 1, 0 };
    UpdateClipPlanes();
    emit NeedsRedraw();
}

QMatrix4x4 CameraController::ViewMatrix() const {
    QMatrix4x4 v; v.lookAt(m_eye, m_target, m_up); return v;
}

QMatrix4x4 CameraController::ProjectionMatrix() const {
    QMatrix4x4 p;
    float aspect = (m_vpH > 0) ? float(m_vpW) / float(m_vpH) : 1.0f;
    if (m_useOrtho) {
        float hw = m_orthoHalfSize * aspect;
        float hh = m_orthoHalfSize;
        p.ortho(-hw, hw, -hh, hh, m_near, m_far);
    } else {
        p.perspective(m_fovY, aspect, m_near, m_far);
    }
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
    QVector3D fwd = (m_target - m_eye).normalized();
    QVector3D right = QVector3D::crossProduct(fwd, m_up).normalized();
    QVector3D up = m_up.normalized();

    // Direction from the key light toward the model. The shader negates this
    // value to get the surface-to-light vector. This keeps the key light near
    // the camera, slightly upper-left, similar to Ansys Mechanical.
    return (right * 0.45f - up * 0.62f + fwd * 0.64f).normalized();
}

// ── Orbit ─────────────────────────────────────────────────────────────────────
QVector3D CameraController::MapToSphere(int x, int y) const {
    float nx = (2.0f * float(x) / float(m_vpW)) - 1.0f;
    float ny = -(2.0f * float(y) / float(m_vpH)) + 1.0f;

    float len2 = nx * nx + ny * ny;

    float nz;
    if (len2 <= 0.5f) {
        nz = std::sqrt(1.0f - len2);
    } else {
        nz = 0.5f / std::sqrt(len2);
    }

    return QVector3D(nx, ny, nz).normalized();
}

void CameraController::OrbitBegin(int x, int y, const QVector3D& pivot) {
    m_orbiting = true;
    m_hasPivot = true;
    m_orbitPivot = pivot;
    m_arcballStart = MapToSphere(x, y);
}

void CameraController::OrbitMove(int x, int y) {
    if (!m_orbiting) return;

    QVector3D arcballEnd = MapToSphere(x, y);

    float dot = QVector3D::dotProduct(m_arcballStart, arcballEnd);
    dot = std::clamp(dot, -1.0f, 1.0f);
    if (dot > 0.9999f) return;

    QVector3D axis = QVector3D::crossProduct(arcballEnd, m_arcballStart).normalized();
    float     angle = std::acos(dot) * (180.0f / float(M_PI)) * 2.5f;

    QMatrix4x4 viewInv = ViewMatrix().inverted();
    QVector3D  worldAxis = viewInv.mapVector(axis).normalized();

    QQuaternion q = QQuaternion::fromAxisAndAngle(worldAxis, angle);

    m_eye = m_orbitPivot + q.rotatedVector(m_eye - m_orbitPivot);
    m_target = m_orbitPivot + q.rotatedVector(m_target - m_orbitPivot);
    m_up = q.rotatedVector(m_up).normalized();

    if (m_up.length() < 0.01f) m_up = QVector3D(0, 1, 0);

    // 更新裁剪平面
    UpdateClipPlanes();

    m_arcballStart = arcballEnd;

    emit NeedsRedraw();
}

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

    // 正交和透视用不同的像素→世界单位换算
    float upp;  // units per pixel at target depth
    if (m_useOrtho) {
        upp = 2.0f * m_orthoHalfSize / float(m_vpH);
    } else {
        float dist = (m_eye - m_target).length();
        upp = 2.0f * dist * std::tan(qDegreesToRadians(m_fovY * 0.5f)) / float(m_vpH);
    }

    QVector3D right = QVector3D::crossProduct(m_eye - m_target, m_up).normalized();
    QVector3D delta = right * (dx * upp) + m_up * (dy * upp);
    m_eye += delta;
    m_target += delta;
    UpdateClipPlanes();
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

    if (m_useOrtho) {
        // 正交：缩放 = 改变视口大小 halfSize
        m_orthoHalfSize /= float(factor);
        m_orthoHalfSize = std::max(m_orthoHalfSize, 0.001f);
    } else {
        // 透视：缩放 = 沿视线方向移动相机
        QMatrix4x4 vp = ProjectionMatrix() * ViewMatrix();

        QVector4D fNDC = vp * QVector4D(m_target, 1.0f);
        float fDepth = (std::abs(fNDC.w()) > 1e-8f) ? fNDC.z() / fNDC.w() : 0.0f;
        float ndcX = (2.0f * mouseX / m_vpW) - 1.0f;
        float ndcY = 1.0f - (2.0f * mouseY / m_vpH);
        bool ok;
        QMatrix4x4 vpInv = vp.inverted(&ok);
        if (!ok) return;
        QVector4D w4 = vpInv * QVector4D(ndcX, ndcY, fDepth, 1.0f);
        if (std::abs(w4.w()) < 1e-8f) return;
        QVector3D P = QVector3D(w4.x(), w4.y(), w4.z()) / w4.w();

        float frac = float(1.0 - 1.0 / factor);
        m_eye += (P - m_eye) * frac;
        m_target += (P - m_target) * frac;

    }

    UpdateClipPlanes();
    emit NeedsRedraw();
}

void CameraController::FocusOn(const QVector3D& center, float radius) {
    if (m_useOrtho) {
        // 正交：用半径直接设 half-size
        m_orthoHalfSize = radius * 1.5f;
        m_target = center;
        // 保持相机方向不变，距离任意（正交下距离不影响画面大小）
        QVector3D dir = (m_eye - m_target).normalized();
        if (dir.length() < 0.01f) dir = QVector3D(0, 0, 1);
        m_eye = center + dir * (m_orthoHalfSize * 5.0f);
    } else {
        float dist = radius / std::sin(qDegreesToRadians(m_fovY * 0.5f)) * 1.5f;
        QVector3D dir = (m_eye - m_target).normalized();
        m_target = center;
        m_eye = center + dir * dist;
    }
    UpdateClipPlanes();
    emit NeedsRedraw();
}

void CameraController::OnZoomTimer() {
    if (m_zoomCountdown <= 0) {
        m_zoomTimer.stop();
        m_zoomTimerId = -1;
        emit ZoomStopped();
        emit NeedsRedraw();
    } else {
        --m_zoomCountdown;
    }
}
