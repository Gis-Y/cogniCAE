#pragma once
#include <QWidget>
#include <QPointF>
#include <QColor>
#include <QPen>
#include <vector>
#include <string>
#include <map>
#include <utility>

// ─── 轻量数据结构（从 Apex_DxfRead 转换后的中间表示）─────────────────────
struct DxfPoint { double x, y, z; };

struct DxfLine {
    DxfPoint    p1, p2;
    int         colorIndex;
    std::string layer;
    bool        hidden = false;   // ← 新增：被高优先级重合线遮挡
};

struct DxfCircle {
    DxfPoint    center;
    double      radius;
    int         colorIndex;
    std::string layer;
};

struct DxfArc {
    DxfPoint    center;
    double      radius;
    double      startAngle;     // 角度（度）
    double      endAngle;       // 角度（度）
    int         colorIndex;
    std::string layer;
};

struct DxfPolyline {
    std::vector<std::pair<DxfPoint, DxfPoint>> segments;
    int         colorIndex;
    std::string layer;
};

struct DxfText {
    DxfPoint    pos;            // 插入点（左下基线）
    double      height;         // 字高（世界单位）
    double      rotationRad;    // 旋转角（弧度，DXF CCW）
    std::string text;
    int         colorIndex;
    std::string layer;
};

struct DxfDimLinear {
    DxfPoint    ext1, ext2;     // 被测量的两个端点
    DxfPoint    textPos;        // 标注文字中心 / 标注线位置
    double      angleDeg;       // 0 = 水平，90 = 垂直
    std::string text;           // "" 表示自动测量并显示
    int         colorIndex;
    std::string layer;
};

struct DxfDimRadial {
    DxfPoint    center;         // 圆心
    DxfPoint    ptOnArc;        // 弧上一点（引线箭头落点）
    double      radius;
    int         colorIndex;
    std::string layer;
};

struct DxfScene {
    std::vector<DxfLine>      lines;
    std::vector<DxfCircle>    circles;
    std::vector<DxfArc>       arcs;
    std::vector<DxfPolyline>  polylines;
    std::vector<DxfText>      texts;
    std::vector<DxfDimLinear> dimsLinear;
    std::vector<DxfDimRadial> dimsRadial;
};

// ─── 画布控件 ────────────────────────────────────────────────────────────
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
    void resizeEvent(QResizeEvent*) override;
    void showEvent(QShowEvent*) override;   // ← 新增

private:
    // 世界坐标 → 屏幕坐标（Y 翻转）
    QPointF ToScreen(double x, double y) const;

    // 包围盒
    void ComputeBounds();

    // 颜色 / 画笔
    static QColor ColorFromIndex(int aci);
    static QColor ColorForEntity(int aci, const std::string& layer);
    static QPen   PenForEntity(int aci, const std::string& layer,
        double widthPx = 1.0);

    // 各实体绘制
    void DrawLine(QPainter& p, const DxfLine& l);
    void DrawCircle(QPainter& p, const DxfCircle& c);
    void DrawArc(QPainter& p, const DxfArc& a);
    void DrawPolyline(QPainter& p, const DxfPolyline& pl);
    void DrawTextEntity(QPainter& p, const DxfText& t);
    void DrawDimLinear(QPainter& p, const DxfDimLinear& d);
    void DrawDimRadial(QPainter& p, const DxfDimRadial& d);

    // 辅助：画箭头（tip 为箭尖屏幕坐标，dirIn 为从 tip 指向尾部的向量）
    void DrawArrowHead(QPainter& p, const QPointF& tip,
        const QPointF& dirIn,
        double sizePx, const QColor& color);

    DxfScene m_scene;

    // 包围盒（世界坐标）
    double m_bminX = 0, m_bminY = 0;
    double m_bmaxX = 1, m_bmaxY = 1;

    // 视图变换：平移 + 缩放
    double  m_scale = 1.0;
    QPointF m_offset;

    // 鼠标拖拽
    bool   m_dragging = false;
    QPoint m_lastMouse;
    bool   m_fitPending = true;  // 首帧或 SetScene 后自动 FitAll
};