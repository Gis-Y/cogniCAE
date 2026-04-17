#pragma once
#include <QWidget>
#include <QTransform>
#include <QPointF>
#include <vector>
#include <string>
#include <tuple>

// ─── 从 Apex_DxfRead 直接复制的轻量数据结构 ───────────────────────────────
struct DxfPoint { double x, y, z; };

struct DxfLine {
    DxfPoint  p1, p2;
    int       colorIndex;
    std::string layer;
};

struct DxfCircle {
    DxfPoint center;
    double   radius;
    int      colorIndex;
    std::string layer;
};

struct DxfArc {
    DxfPoint center;
    double   radius;
    double   startAngle;   // degrees
    double   endAngle;     // degrees
    int      colorIndex;
    std::string layer;
};

struct DxfPolyline {
    std::vector<std::pair<DxfPoint, DxfPoint>> segments;
    int      colorIndex;
    std::string layer;
};

// ─── DXF 场景数据（由 DxfViewerDialog 传入）─────────────────────────────────
struct DxfScene {
    std::vector<DxfLine>     lines;
    std::vector<DxfCircle>   circles;
    std::vector<DxfArc>      arcs;
    std::vector<DxfPolyline> polylines;
};

// ─── 画布控件 ────────────────────────────────────────────────────────────────
class DxfCanvas : public QWidget {
    Q_OBJECT
public:
    explicit DxfCanvas(QWidget* parent = nullptr);

    void SetScene(const DxfScene& scene);
    void FitAll();

protected:
    void paintEvent(QPaintEvent*) override;
    void wheelEvent(QWheelEvent*) override;
    void mousePressEvent(QMouseEvent*) override;
    void mouseReleaseEvent(QMouseEvent*) override;
    void mouseMoveEvent(QMouseEvent*) override;

private:
    // 把 DXF 世界坐标 → 屏幕坐标
    QPointF ToScreen(double x, double y) const;

    // 计算包围盒
    void ComputeBounds();

    // 根据 DXF colorIndex 返回 QColor
    static QColor ColorFromIndex(int idx);

    DxfScene  m_scene;

    // 包围盒 (世界坐标)
    double m_bminX = 0, m_bminY = 0;
    double m_bmaxX = 1, m_bmaxY = 1;

    // 视图变换：平移 + 缩放
    double  m_scale  = 1.0;
    QPointF m_offset;         // 屏幕像素偏移

    // 鼠标拖拽
    bool    m_dragging = false;
    QPoint  m_lastMouse;
};
