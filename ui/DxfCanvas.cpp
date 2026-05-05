#include "DxfCanvas.h"

#include <QPainter>
#include <QPen>
#include <QBrush>
#include <QFont>
#include <QFontMetrics>
#include <QPolygonF>
#include <QRectF>
#include <QWheelEvent>
#include <QMouseEvent>
#include <QResizeEvent>
#include <QRegularExpression>
#include <cmath>
#include <algorithm>
#include <limits>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// ─── 线宽配置 ────────────────────────────────────────────────────────────
static double LineWidthForLayer(const std::string& /*layer*/)
{
    return 0.0;  // 全部 cosmetic 1px，外轮廓线靠重复线去重保证清晰
}

// ─── 图层优先级（数字越大越"强"，重合时保留优先级高的）────────────────
static int LayerPriority(const std::string& layer)
{
    if (layer == "外轮廓线") return 100;
    if (layer == "尺寸标注") return 80;
    if (layer == "折弯标注") return 70;
    if (layer == "折弯线")   return 60;
    if (layer == "中心线")   return 50;
    if (layer == "辅助线")   return 40;
    if (layer == "0")        return 10;
    return 30;
}

// ─── 几何辅助 ─────────────────────────────────────────────────────────────
static bool PointsNearlyEqual(const DxfPoint& a, const DxfPoint& b,
    double tol = 0.05)
{
    return std::fabs(a.x - b.x) < tol && std::fabs(a.y - b.y) < tol;
}

// 点 p 在以 a→b 为方向的参数 t 上的投影（仅在两线共线时有意义）
static double ProjectT(const DxfPoint& p, const DxfPoint& a, const DxfPoint& b)
{
    double dx = b.x - a.x, dy = b.y - a.y;
    double len2 = dx * dx + dy * dy;
    if (len2 < 1e-12) return 0.0;
    return ((p.x - a.x) * dx + (p.y - a.y) * dy) / len2;
}

// 点到线段所在直线的垂直距离
static double PointLineDist(const DxfPoint& p, const DxfPoint& a, const DxfPoint& b)
{
    double dx = b.x - a.x, dy = b.y - a.y;
    double len = std::hypot(dx, dy);
    if (len < 1e-9) return std::hypot(p.x - a.x, p.y - a.y);
    return std::fabs((p.x - a.x) * dy - (p.y - a.y) * dx) / len;
}

// 两条线是否共线（同方向，距离在 tol 内）
static bool LinesCollinear(const DxfLine& a, const DxfLine& b, double tol = 0.05)
{
    return PointLineDist(a.p1, b.p1, b.p2) < tol
        && PointLineDist(a.p2, b.p1, b.p2) < tol;
}

// 返回点在 a→b 参数 t 处的坐标
static DxfPoint PointAtT(const DxfPoint& a, const DxfPoint& b, double t)
{
    return { a.x + t * (b.x - a.x),
             a.y + t * (b.y - a.y),
             a.z + t * (b.z - a.z) };
}

// ─── DXF 标准颜色表（ACI 索引 0–9 为常用色，30 ≈ 橙）────────────────────
static const QColor s_aciColors[] = {
    QColor(0,   0,   0),   // 0  ByBlock / 特殊
    QColor(255,   0,   0),   // 1  红
    QColor(255, 255,   0),   // 2  黄
    QColor(0, 255,   0),   // 3  绿
    QColor(0, 255, 255),   // 4  青
    QColor(0,   0, 255),   // 5  蓝
    QColor(255,   0, 255),   // 6  洋红
    QColor(255, 255, 255),   // 7  白
    QColor(128, 128, 128),   // 8  暗灰
    QColor(192, 192, 192),   // 9  浅灰
};

QColor DxfCanvas::ColorFromIndex(int aci)
{
    if (aci >= 1 && aci <= 9) return s_aciColors[aci];
    if (aci == 30)            return QColor(255, 165, 0);
    return QColor(220, 220, 220);
}

QColor DxfCanvas::ColorForEntity(int aci, const std::string& layer)
{
    static const std::map<std::string, QColor> s_layerColors = {
        { "0",        QColor(0, 255,  50) },  // 荧光绿
        { "外轮廓线", QColor(255, 255, 255) },  // 纯白
        { "中心线",   QColor(255, 128,   0) },  // 橙
        { "辅助线",   QColor(255, 128,   0) },  // 橙
        { "折弯线",   QColor(255, 128,   0) },  // 橙（虚线）
        { "折弯标注", QColor(255, 255,   0) },  // 黄
        { "尺寸标注", QColor(234,  26,  26) },  // 亮红
    };
    auto it = s_layerColors.find(layer);
    if (it != s_layerColors.end()) return it->second;
    return ColorFromIndex(aci);
}

QPen DxfCanvas::PenForEntity(int aci, const std::string& layer, double widthPx)
{
    QPen pen(ColorForEntity(aci, layer), widthPx);
    pen.setCosmetic(true);
    if (layer == "折弯线") {
        QVector<qreal> dash{ 6.0, 3.0 };
        pen.setStyle(Qt::CustomDashLine);
        pen.setDashPattern(dash);
    }
    return pen;
}

// ─── 构造 ────────────────────────────────────────────────────────────────
DxfCanvas::DxfCanvas(QWidget* parent) : QWidget(parent)
{
    setMouseTracking(true);
    setFocusPolicy(Qt::StrongFocus);

    QPalette pal = palette();
    pal.setColor(QPalette::Window, QColor(190, 190, 190));  // 犀牛风格灰背景
    setPalette(pal);
    setAutoFillBackground(true);
}

// ─── SetScene：接收数据 + 去除重复线（仿 Rhino SelDup）────────────────
void DxfCanvas::SetScene(const DxfScene& scene)
{
    m_scene = scene;

    auto& lines = m_scene.lines;
    std::vector<DxfLine> result;
    result.reserve(lines.size() * 2);  // 预留截断后可能多出的段

    // ── 把每条低优先级线拿出来，检查是否被任何更高优先级的线"盖住" ──
    for (size_t i = 0; i < lines.size(); ++i) {
        const DxfLine& cur = lines[i];

        // 收集"所有共线且优先级更高"的线作为覆盖者
        std::vector<std::pair<double, double>> coverRanges;  // 在 cur 参数空间中的 [t0, t1]
        for (size_t j = 0; j < lines.size(); ++j) {
            if (i == j) continue;
            const DxfLine& other = lines[j];
            if (LayerPriority(other.layer) <= LayerPriority(cur.layer)) continue;
            if (!LinesCollinear(cur, other)) continue;

            // 把 other 的两端点投影到 cur 的参数空间
            double t1 = ProjectT(other.p1, cur.p1, cur.p2);
            double t2 = ProjectT(other.p2, cur.p1, cur.p2);
            if (t1 > t2) std::swap(t1, t2);
            // 裁到 [0, 1] 范围内，不交就跳过
            t1 = std::max(0.0, t1);
            t2 = std::min(1.0, t2);
            if (t2 <= t1 + 1e-6) continue;
            coverRanges.emplace_back(t1, t2);
        }

        if (coverRanges.empty()) {
            // 没有被任何高优先级线覆盖，原样保留
            result.push_back(cur);
            continue;
        }

        // ── 合并覆盖区间 ──
        std::sort(coverRanges.begin(), coverRanges.end());
        std::vector<std::pair<double, double>> merged;
        for (const auto& r : coverRanges) {
            if (!merged.empty() && r.first <= merged.back().second + 1e-6)
                merged.back().second = std::max(merged.back().second, r.second);
            else
                merged.push_back(r);
        }

        // ── 求补集：cur 上未被覆盖的段 ──
        double cursor = 0.0;
        for (const auto& r : merged) {
            if (r.first > cursor + 1e-6) {
                // [cursor, r.first] 是未覆盖段，保留
                DxfLine seg = cur;
                seg.p1 = PointAtT(cur.p1, cur.p2, cursor);
                seg.p2 = PointAtT(cur.p1, cur.p2, r.first);
                // 过滤掉过短的段（小于 tol 的忽略）
                if (std::hypot(seg.p2.x - seg.p1.x, seg.p2.y - seg.p1.y) > 0.05)
                    result.push_back(seg);
            }
            cursor = std::max(cursor, r.second);
        }
        if (cursor < 1.0 - 1e-6) {
            DxfLine seg = cur;
            seg.p1 = PointAtT(cur.p1, cur.p2, cursor);
            seg.p2 = PointAtT(cur.p1, cur.p2, 1.0);
            if (std::hypot(seg.p2.x - seg.p1.x, seg.p2.y - seg.p1.y) > 0.05)
                result.push_back(seg);
        }
    }

    m_scene.lines = std::move(result);

    ComputeBounds();
    m_fitPending = true;
    update();
}

// ─── 包围盒 ──────────────────────────────────────────────────────────────
void DxfCanvas::ComputeBounds()
{
    m_bminX = m_bminY = std::numeric_limits<double>::infinity();
    m_bmaxX = m_bmaxY = -std::numeric_limits<double>::infinity();

    auto expandPt = [&](double x, double y) {
        m_bminX = std::min(m_bminX, x);
        m_bminY = std::min(m_bminY, y);
        m_bmaxX = std::max(m_bmaxX, x);
        m_bmaxY = std::max(m_bmaxY, y);
        };

    for (const auto& l : m_scene.lines) {
        expandPt(l.p1.x, l.p1.y);
        expandPt(l.p2.x, l.p2.y);
    }
    for (const auto& c : m_scene.circles) {
        expandPt(c.center.x - c.radius, c.center.y - c.radius);
        expandPt(c.center.x + c.radius, c.center.y + c.radius);
    }
    for (const auto& a : m_scene.arcs) {
        expandPt(a.center.x - a.radius, a.center.y - a.radius);
        expandPt(a.center.x + a.radius, a.center.y + a.radius);
    }
    for (const auto& pl : m_scene.polylines)
        for (const auto& s : pl.segments) {
            expandPt(s.first.x, s.first.y);
            expandPt(s.second.x, s.second.y);
        }
    for (const auto& t : m_scene.texts) expandPt(t.pos.x, t.pos.y);
    for (const auto& d : m_scene.dimsLinear) {
        expandPt(d.ext1.x, d.ext1.y);
        expandPt(d.ext2.x, d.ext2.y);
        expandPt(d.textPos.x, d.textPos.y);
    }
    for (const auto& d : m_scene.dimsRadial) {
        expandPt(d.center.x, d.center.y);
        expandPt(d.ptOnArc.x, d.ptOnArc.y);
    }

    if (!std::isfinite(m_bminX) || m_bminX > m_bmaxX) {
        m_bminX = -1; m_bmaxX = 1; m_bminY = -1; m_bmaxY = 1;
    }
}

// ─── FitAll ───────────────────────────────────────────────────────────────
void DxfCanvas::FitAll()
{
    if (width() <= 0 || height() <= 0) {
        m_fitPending = true;
        return;
    }

    double wX = m_bmaxX - m_bminX;
    double wY = m_bmaxY - m_bminY;
    if (wX < 1e-9) wX = 1;
    if (wY < 1e-9) wY = 1;

    const double margin = 0.85;
    double scaleX = width() * margin / wX;
    double scaleY = height() * margin / wY;
    m_scale = std::min(scaleX, scaleY);

    double cx = (m_bminX + m_bmaxX) * 0.5;
    double cy = (m_bminY + m_bmaxY) * 0.5;
    m_offset.setX(width() * 0.5 - cx * m_scale);
    m_offset.setY(height() * 0.5 + cy * m_scale);  // Y 翻转

    m_fitPending = false;
}

// ─── 世界坐标 → 屏幕坐标 ──────────────────────────────────────────────────
QPointF DxfCanvas::ToScreen(double x, double y) const
{
    return QPointF(x * m_scale + m_offset.x(),
        -y * m_scale + m_offset.y());
}

// ─── paintEvent ───────────────────────────────────────────────────────────
void DxfCanvas::paintEvent(QPaintEvent*)
{
    if (m_fitPending) FitAll();

    QPainter p(this);
    // 全程开启抗锯齿
    p.setRenderHint(QPainter::Antialiasing, true);
    p.setRenderHint(QPainter::TextAntialiasing, true);

    // 按图层优先级升序绘制
    std::vector<const DxfLine*> sortedLines;
    sortedLines.reserve(m_scene.lines.size());
    for (const auto& l : m_scene.lines) sortedLines.push_back(&l);
    std::stable_sort(sortedLines.begin(), sortedLines.end(),
        [](const DxfLine* a, const DxfLine* b) {
            return LayerPriority(a->layer) < LayerPriority(b->layer);
        });
    for (const auto* l : sortedLines) {
        if (l->hidden) continue;
        DrawLine(p, *l);
    }

    for (const auto& pl : m_scene.polylines) DrawPolyline(p, pl);
    for (const auto& c : m_scene.circles)   DrawCircle(p, c);
    for (const auto& a : m_scene.arcs)      DrawArc(p, a);

    for (const auto& d : m_scene.dimsLinear) DrawDimLinear(p, d);
    for (const auto& d : m_scene.dimsRadial) DrawDimRadial(p, d);
    for (const auto& t : m_scene.texts)      DrawTextEntity(p, t);

    const bool empty =
        m_scene.lines.empty() && m_scene.circles.empty() &&
        m_scene.arcs.empty() && m_scene.polylines.empty() &&
        m_scene.texts.empty() && m_scene.dimsLinear.empty() &&
        m_scene.dimsRadial.empty();
    if (empty) {
        p.setPen(QColor(100, 100, 100));
        p.setFont(QFont("Arial", 14));
        p.drawText(rect(), Qt::AlignCenter,
            QStringLiteral("No DXF data — Open a file to display"));
    }
}

// ─── 直线 ─────────────────────────────────────────────────────────────────
void DxfCanvas::DrawLine(QPainter& p, const DxfLine& l)
{
    QPen pen = PenForEntity(l.colorIndex, l.layer);
    pen.setWidthF(0.0);           // cosmetic 0 = AA 下真正 1px 无模糊
    pen.setCosmetic(true);
    pen.setCapStyle(Qt::FlatCap);
    p.setPen(pen);

    p.drawLine(ToScreen(l.p1.x, l.p1.y),
        ToScreen(l.p2.x, l.p2.y));
}

// ─── 多段线 ───────────────────────────────────────────────────────────────
void DxfCanvas::DrawPolyline(QPainter& p, const DxfPolyline& pl)
{
    QPen pen = PenForEntity(pl.colorIndex, pl.layer);
    pen.setWidthF(0.0);
    pen.setCosmetic(true);
    pen.setCapStyle(Qt::FlatCap);
    p.setPen(pen);
    for (const auto& s : pl.segments)
        p.drawLine(ToScreen(s.first.x, s.first.y),
            ToScreen(s.second.x, s.second.y));
}

// ─── 圆 ───────────────────────────────────────────────────────────────────
void DxfCanvas::DrawCircle(QPainter& p, const DxfCircle& c)
{
    QPen pen = PenForEntity(c.colorIndex, c.layer);
    pen.setWidthF(LineWidthForLayer(c.layer));
    pen.setCosmetic(true);
    p.setPen(pen);
    p.setBrush(Qt::NoBrush);

    QPointF ct = ToScreen(c.center.x, c.center.y);
    double  r = c.radius * m_scale;
    p.drawEllipse(ct, r, r);
}

// ─── 弧 ───────────────────────────────────────────────────────────────────
void DxfCanvas::DrawArc(QPainter& p, const DxfArc& a)
{
    QPen pen = PenForEntity(a.colorIndex, a.layer);
    pen.setWidthF(LineWidthForLayer(a.layer));
    pen.setCosmetic(true);
    p.setPen(pen);
    p.setBrush(Qt::NoBrush);

    QPointF ct = ToScreen(a.center.x, a.center.y);
    double  r = a.radius * m_scale;
    QRectF  rect(ct.x() - r, ct.y() - r, 2 * r, 2 * r);

    int startAngle = qRound(a.startAngle * 16.0);
    int spanAngle = qRound((a.endAngle - a.startAngle) * 16.0);
    if (spanAngle <= 0) spanAngle += 360 * 16;

    p.drawArc(rect, startAngle, spanAngle);
}

// ─── 文字 ─────────────────────────────────────────────────────────────────
void DxfCanvas::DrawTextEntity(QPainter& p, const DxfText& t)
{
    if (t.text.empty()) return;

    QColor col = ColorForEntity(t.colorIndex, t.layer);
    p.setPen(col);

    QFont f = p.font();
    int px = std::max(2, int(t.height * m_scale));
    f.setPixelSize(px);
    p.setFont(f);

    QPointF pos = ToScreen(t.pos.x, t.pos.y);

    p.save();
    p.translate(pos);
    p.rotate(-(t.rotationRad * 180.0 / M_PI));

    // 替换 CAD 控制字符
    QString displayTxt = QString::fromStdString(t.text);
    displayTxt.replace("%%d", "°");
    displayTxt.replace("%%p", "±");
    displayTxt.replace("%%c", "Ø");

    // 解析 \U+XXXX Unicode 转义
    QRegularExpression re("\\\\U\\+([0-9A-Fa-f]{4})");
    QRegularExpressionMatch match;
    while ((match = re.match(displayTxt)).hasMatch()) {
        QString fullMatch = match.captured(0);
        QString hexStr = match.captured(1);
        bool ok;
        int unicodeVal = hexStr.toInt(&ok, 16);
        if (ok) {
            displayTxt.replace(fullMatch, QString(QChar(unicodeVal)));
        }
        else {
            break;
        }
    }

    p.drawText(QPointF(0, 0), displayTxt);
    p.restore();
}

// ─── 箭头 ─────────────────────────────────────────────────────────────────
void DxfCanvas::DrawArrowHead(QPainter& p, const QPointF& tip,
    const QPointF& dirIn, double sizePx,
    const QColor& color)
{
    double len = std::hypot(dirIn.x(), dirIn.y());
    if (len < 1e-6) return;

    QPointF u(dirIn.x() / len, dirIn.y() / len);
    QPointF n(-u.y(), u.x());

    QPointF tail = tip + u * sizePx;
    QPointF left = tail + n * (sizePx * 0.35);
    QPointF right = tail - n * (sizePx * 0.35);

    QPolygonF poly;
    poly << tip << left << right;

    p.save();
    p.setPen(Qt::NoPen);
    p.setBrush(color);
    p.drawPolygon(poly);
    p.restore();
}

// ─── 线性标注 ────────────────────────────────────────────────────────────
void DxfCanvas::DrawDimLinear(QPainter& p, const DxfDimLinear& d)
{
    const QColor col = ColorForEntity(d.colorIndex, d.layer);
    QPen pen(col, 0.0);
    pen.setCosmetic(true);
    p.setPen(pen);

    const bool horiz = std::fabs(d.angleDeg) < 1.0;

    double d1x, d1y, d2x, d2y;
    if (horiz) {
        d1x = d.ext1.x; d1y = d.textPos.y;
        d2x = d.ext2.x; d2y = d.textPos.y;
    }
    else {
        d1x = d.textPos.x; d1y = d.ext1.y;
        d2x = d.textPos.x; d2y = d.ext2.y;
    }

    QPointF e1 = ToScreen(d.ext1.x, d.ext1.y);
    QPointF e2 = ToScreen(d.ext2.x, d.ext2.y);
    QPointF D1 = ToScreen(d1x, d1y);
    QPointF D2 = ToScreen(d2x, d2y);

    auto extended = [](const QPointF& from, const QPointF& to, double extraPx) {
        QPointF v = to - from;
        double len = std::hypot(v.x(), v.y());
        if (len < 1e-6) return to;
        return to + QPointF(v.x() / len * extraPx, v.y() / len * extraPx);
        };
    p.drawLine(e1, extended(e1, D1, 3.0));
    p.drawLine(e2, extended(e2, D2, 3.0));
    p.drawLine(D1, D2);

    const double arrowSize = 7.0;
    DrawArrowHead(p, D1, D2 - D1, arrowSize, col);
    DrawArrowHead(p, D2, D1 - D2, arrowSize, col);

    double worldLen = std::hypot(d.ext2.x - d.ext1.x,
        d.ext2.y - d.ext1.y);
    QString txt = d.text.empty()
        ? QString::number(worldLen, 'f', 2)
        : QString::fromStdString(d.text);

    QFont f = p.font();
    int px = std::max(10, int(2.5 * m_scale));
    f.setPixelSize(px);
    p.setFont(f);
    QFontMetrics fm(f);

    QPointF mid = (D1 + D2) * 0.5;
    if (horiz) {
        QPointF pos(mid.x() - fm.horizontalAdvance(txt) / 2.0,
            mid.y() - 4);
        p.drawText(pos, txt);
    }
    else {
        p.save();
        p.translate(mid.x() - 4, mid.y());
        p.rotate(-90);
        p.drawText(QPointF(-fm.horizontalAdvance(txt) / 2.0,
            -fm.descent()), txt);
        p.restore();
    }
}

// ─── 半径标注 ────────────────────────────────────────────────────────────
void DxfCanvas::DrawDimRadial(QPainter& p, const DxfDimRadial& d)
{
    const QColor col = ColorForEntity(d.colorIndex, d.layer);
    QPen pen(col, 0.0);
    pen.setCosmetic(true);
    p.setPen(pen);

    QPointF center = ToScreen(d.center.x, d.center.y);
    QPointF arcPt = ToScreen(d.ptOnArc.x, d.ptOnArc.y);

    p.drawLine(center, arcPt);
    DrawArrowHead(p, arcPt, center - arcPt, 7.0, col);

    QString txt = QStringLiteral("R") + QString::number(d.radius, 'f', 2);
    QFont f = p.font();
    int px = std::max(10, int(2.5 * m_scale));
    f.setPixelSize(px);
    p.setFont(f);

    QPointF mid = (center + arcPt) * 0.5;
    p.drawText(mid + QPointF(4, -4), txt);
}

// ─── 滚轮缩放 ────────────────────────────────────────────────────────────
void DxfCanvas::wheelEvent(QWheelEvent* e)
{
    QPointF mouse = e->position();
    double factor = (e->angleDelta().y() > 0) ? 1.15 : (1.0 / 1.15);

    m_offset.setX(mouse.x() + (m_offset.x() - mouse.x()) * factor);
    m_offset.setY(mouse.y() + (m_offset.y() - mouse.y()) * factor);
    m_scale *= factor;

    m_fitPending = false;
    update();
}

// ─── 鼠标拖拽 ────────────────────────────────────────────────────────────
void DxfCanvas::mousePressEvent(QMouseEvent* e)
{
    if (e->button() == Qt::MiddleButton || e->button() == Qt::RightButton) {
        m_dragging = true;
        m_lastMouse = e->pos();
        setCursor(Qt::ClosedHandCursor);
    }
}

void DxfCanvas::mouseReleaseEvent(QMouseEvent* /*e*/)
{
    if (m_dragging) {
        m_dragging = false;
        setCursor(Qt::ArrowCursor);
    }
}

void DxfCanvas::mouseMoveEvent(QMouseEvent* e)
{
    if (m_dragging) {
        QPoint delta = e->pos() - m_lastMouse;
        m_offset += QPointF(delta);
        m_lastMouse = e->pos();
        m_fitPending = false;
        update();
    }
}

// ─── 尺寸变化 ────────────────────────────────────────────────────────────
void DxfCanvas::resizeEvent(QResizeEvent* e)
{
    QWidget::resizeEvent(e);
    if (m_fitPending) {
        FitAll();
        update();
    }
}

void DxfCanvas::showEvent(QShowEvent* e)
{
    QWidget::showEvent(e);
    // 首次显示时窗口尺寸才确定，这时再 Fit
    if (m_fitPending) {
        FitAll();
        update();
    }
}