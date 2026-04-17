#include "DxfCanvas.h"

#include <QPainter>
#include <QPen>
#include <QWheelEvent>
#include <QMouseEvent>
#include <QRectF>
#include <cmath>
#include <algorithm>
#include <limits>

// ─── DXF 标准颜色表（ACI 索引 0-255，此处列出最常用前 10 个）────────────────
static QColor s_aciColors[] = {
    QColor(0,   0,   0),   // 0  ByBlock → 用前景色
    QColor(255,   0,   0), // 1  红
    QColor(255, 255,   0), // 2  黄
    QColor(0,   255,   0), // 3  绿
    QColor(0,   255, 255), // 4  青
    QColor(0,     0, 255), // 5  蓝
    QColor(255,   0, 255), // 6  洋红
    QColor(255, 255, 255), // 7  白/黑（自适应）
    QColor(128, 128, 128), // 8  暗灰
    QColor(192, 192, 192), // 9  浅灰
};

QColor DxfCanvas::ColorFromIndex(int idx)
{
    if (idx >= 1 && idx <= 9)
        return s_aciColors[idx];
    // 0 = ByBlock, 256 = ByLayer → 默认白色线条（深色背景）
    return QColor(220, 220, 220);
}

// ─────────────────────────────────────────────────────────────────────────────
DxfCanvas::DxfCanvas(QWidget* parent) : QWidget(parent)
{
    setMouseTracking(true);
    setFocusPolicy(Qt::StrongFocus);
    // 深色背景（CAD 风格）
    QPalette pal = palette();
    pal.setColor(QPalette::Window, QColor(30, 30, 30));
    setPalette(pal);
    setAutoFillBackground(true);
}

// ─────────────────────────────────────────────────────────────────────────────
void DxfCanvas::SetScene(const DxfScene& scene)
{
    m_scene = scene;
    ComputeBounds();
    FitAll();
    update();
}

// ─────────────────────────────────────────────────────────────────────────────
void DxfCanvas::ComputeBounds()
{
    m_bminX = m_bminY =  std::numeric_limits<double>::max();
    m_bmaxX = m_bmaxY = -std::numeric_limits<double>::max();

    auto expandPt = [&](double x, double y) {
        m_bminX = std::min(m_bminX, x); m_bminY = std::min(m_bminY, y);
        m_bmaxX = std::max(m_bmaxX, x); m_bmaxY = std::max(m_bmaxY, y);
    };

    for (auto& l : m_scene.lines) {
        expandPt(l.p1.x, l.p1.y); expandPt(l.p2.x, l.p2.y);
    }
    for (auto& c : m_scene.circles) {
        expandPt(c.center.x - c.radius, c.center.y - c.radius);
        expandPt(c.center.x + c.radius, c.center.y + c.radius);
    }
    for (auto& a : m_scene.arcs) {
        expandPt(a.center.x - a.radius, a.center.y - a.radius);
        expandPt(a.center.x + a.radius, a.center.y + a.radius);
    }
    for (auto& p : m_scene.polylines) {
        for (auto& seg : p.segments) {
            expandPt(seg.first.x, seg.first.y);
            expandPt(seg.second.x, seg.second.y);
        }
    }

    // 防止空场景
    if (m_bminX > m_bmaxX) { m_bminX = 0; m_bmaxX = 1; m_bminY = 0; m_bmaxY = 1; }
}

// ─────────────────────────────────────────────────────────────────────────────
void DxfCanvas::FitAll()
{
    if (width() <= 0 || height() <= 0) { m_scale = 1.0; m_offset = {0,0}; return; }

    double worldW = m_bmaxX - m_bminX;
    double worldH = m_bmaxY - m_bminY;
    if (worldW < 1e-9) worldW = 1.0;
    if (worldH < 1e-9) worldH = 1.0;

    double margin = 0.05;
    double scaleX = width()  * (1.0 - 2*margin) / worldW;
    double scaleY = height() * (1.0 - 2*margin) / worldH;
    m_scale = std::min(scaleX, scaleY);

    // 世界中心 → 屏幕中心
    double cx = (m_bminX + m_bmaxX) * 0.5;
    double cy = (m_bminY + m_bmaxY) * 0.5;
    m_offset.setX(width()  * 0.5 - cx * m_scale);
    m_offset.setY(height() * 0.5 + cy * m_scale); // Y 轴翻转
}

// ─────────────────────────────────────────────────────────────────────────────
// 世界坐标 → 屏幕坐标（Y 轴翻转，DXF 向上为正，屏幕向下为正）
QPointF DxfCanvas::ToScreen(double x, double y) const
{
    return QPointF(x * m_scale + m_offset.x(),
                  -y * m_scale + m_offset.y());
}

// ─────────────────────────────────────────────────────────────────────────────
void DxfCanvas::paintEvent(QPaintEvent*)
{
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing, true);

    // ── 绘制线段 ───────────────────────────────────────────────────────────
    for (auto& l : m_scene.lines) {
        QColor col = ColorFromIndex(l.colorIndex);
        p.setPen(QPen(col, 1.0));
        p.drawLine(ToScreen(l.p1.x, l.p1.y), ToScreen(l.p2.x, l.p2.y));
    }

    // ── 绘制多段线 ─────────────────────────────────────────────────────────
    for (auto& pl : m_scene.polylines) {
        QColor col = ColorFromIndex(pl.colorIndex);
        p.setPen(QPen(col, 1.0));
        for (auto& seg : pl.segments) {
            p.drawLine(ToScreen(seg.first.x, seg.first.y),
                       ToScreen(seg.second.x, seg.second.y));
        }
    }

    // ── 绘制圆 ─────────────────────────────────────────────────────────────
    for (auto& c : m_scene.circles) {
        QColor col = ColorFromIndex(c.colorIndex);
        p.setPen(QPen(col, 1.0));
        p.setBrush(Qt::NoBrush);

        QPointF center = ToScreen(c.center.x, c.center.y);
        double  r      = c.radius * m_scale;
        p.drawEllipse(center, r, r);
    }

    // ── 绘制弧 ─────────────────────────────────────────────────────────────
    for (auto& a : m_scene.arcs) {
        QColor col = ColorFromIndex(a.colorIndex);
        p.setPen(QPen(col, 1.0));
        p.setBrush(Qt::NoBrush);

        QPointF center = ToScreen(a.center.x, a.center.y);
        double  r      = a.radius * m_scale;
        QRectF  rect(center.x() - r, center.y() - r, 2*r, 2*r);

        // DXF 角度：CCW，X 轴为 0°；Qt drawArc：CCW，3点钟为 0，单位 1/16°
        // DXF Y 轴已翻转，弧方向取反
        int startAngle = qRound( a.startAngle * 16.0);
        int spanAngle  = qRound((a.endAngle - a.startAngle) * 16.0);
        if (spanAngle <= 0) spanAngle += 360 * 16;

        p.drawArc(rect, startAngle, spanAngle);
    }

    // ── 状态提示（空场景）─────────────────────────────────────────────────
    if (m_scene.lines.empty() && m_scene.circles.empty() &&
        m_scene.arcs.empty()  && m_scene.polylines.empty()) {
        p.setPen(QColor(120, 120, 120));
        p.setFont(QFont("Arial", 14));
        p.drawText(rect(), Qt::AlignCenter, "No DXF data  —  Open a file to display");
    }
}

// ─────────────────────────────────────────────────────────────────────────────
void DxfCanvas::wheelEvent(QWheelEvent* e)
{
    // 以鼠标位置为中心缩放
    QPointF mouse = e->position();
    double factor = (e->angleDelta().y() > 0) ? 1.15 : 1.0 / 1.15;

    // 保持鼠标下的世界点不动
    m_offset.setX(mouse.x() + (m_offset.x() - mouse.x()) * factor);
    m_offset.setY(mouse.y() + (m_offset.y() - mouse.y()) * factor);
    m_scale *= factor;

    update();
}

void DxfCanvas::mousePressEvent(QMouseEvent* e)
{
    if (e->button() == Qt::MiddleButton || e->button() == Qt::RightButton) {
        m_dragging  = true;
        m_lastMouse = e->pos();
        setCursor(Qt::ClosedHandCursor);
    }
}

void DxfCanvas::mouseReleaseEvent(QMouseEvent* e)
{
    if (m_dragging) { m_dragging = false; setCursor(Qt::ArrowCursor); }
}

void DxfCanvas::mouseMoveEvent(QMouseEvent* e)
{
    if (m_dragging) {
        QPoint delta = e->pos() - m_lastMouse;
        m_offset += QPointF(delta);
        m_lastMouse = e->pos();
        update();
    }
}
