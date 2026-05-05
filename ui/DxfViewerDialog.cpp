#include "DxfViewerDialog.h"
#include "DxfCanvas.h"

// ── Apex_DxfRead（你上传的 DXF 解析器）────────────────────────────────────
//    根据你的项目实际头文件路径调整
#include "Apex_DxfRead.hxx"

#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QToolBar>
#include <QAction>
#include <QFileDialog>
#include <QStatusBar>
#include <QLabel>
#include <QMessageBox>
#include <QFileInfo>
#include <QApplication>

// ─────────────────────────────────────────────────────────────────────────────
DxfViewerDialog::DxfViewerDialog(QWidget* parent)
    : QDialog(parent, Qt::Window)          // Qt::Window → 有独立标题栏
{
    setWindowTitle("DXF Viewer");
    resize(1000, 700);
    setAttribute(Qt::WA_DeleteOnClose);    // 关闭即销毁，不泄内存

    // ── 工具栏 ──────────────────────────────────────────────────────────────
    auto* toolbar = new QToolBar(this);
    toolbar->setMovable(false);

    auto* actOpen = new QAction(QIcon::fromTheme("document-open"), "Open DXF…", this);
    actOpen->setShortcut(QKeySequence::Open);
    actOpen->setToolTip("Open a DXF file (Ctrl+O)");

    auto* actFit = new QAction(QIcon::fromTheme("zoom-fit-best"), "Fit All", this);
    actFit->setShortcut(QKeySequence("F"));
    actFit->setToolTip("Fit drawing to window (F)");

    toolbar->addAction(actOpen);
    toolbar->addSeparator();
    toolbar->addAction(actFit);

    // 右侧操作提示
    auto* hint = new QLabel("  Middle-drag: Pan   Scroll: Zoom   F: Fit All", this);
    hint->setStyleSheet("color: #888; font-size: 11px;");
    auto* spacer = new QWidget(); spacer->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
    toolbar->addWidget(spacer);
    toolbar->addWidget(hint);

    // ── 画布 ────────────────────────────────────────────────────────────────
    m_canvas = new DxfCanvas(this);

    // ── 布局 ────────────────────────────────────────────────────────────────
    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(0);
    layout->addWidget(toolbar);
    layout->addWidget(m_canvas, 1);   // 画布占剩余空间

    connect(actOpen, &QAction::triggered, this, &DxfViewerDialog::OnOpenDxf);
    connect(actFit,  &QAction::triggered, this, &DxfViewerDialog::OnFitAll);
}

// ─────────────────────────────────────────────────────────────────────────────
void DxfViewerDialog::OnOpenDxf()
{
    QString path = QFileDialog::getOpenFileName(
        this,
        "Open DXF File",
        "",
        "DXF Files (*.dxf);;All Files (*.*)");

    if (path.isEmpty()) return;
    LoadDxf(path);
}

// ─────────────────────────────────────────────────────────────────────────────
void DxfViewerDialog::OnFitAll()
{
    m_canvas->FitAll();
    m_canvas->update();
}

// ─────────────────────────────────────────────────────────────────────────────
void DxfViewerDialog::LoadDxf(const QString& path)
{
    QApplication::setOverrideCursor(Qt::WaitCursor);

    // ── 1. 解析 DXF ─────────────────────────────────────────────────────────
    Apex_DxfRead reader;
    try {
        reader.Import(path.toLocal8Bit().toStdString());
        reader.Render();   // 填充 vec_LatestLine / Circle / Arc / Polyline
        
    }
    catch (const std::exception& ex) {
        QApplication::restoreOverrideCursor();
        QMessageBox::critical(this, "Import Error",
            QString("Failed to parse DXF:\n%1\n\n%2").arg(path).arg(ex.what()));
        return;
    }

    QApplication::restoreOverrideCursor();

    // ── 2. 转换为 DxfScene ──────────────────────────────────────────────────
    DxfScene scene;

    // Lines
    // tuple: StartPoint, EndPoint, ownerID, layerName, colorIndex, mid, sid
    for (auto& t : reader.vec_LatestLine) {
        auto& p1  = std::get<0>(t);
        auto& p2  = std::get<1>(t);
        int   col = std::get<4>(t);
        std::string layer = std::get<3>(t);
        scene.lines.push_back({ {p1.x, p1.y, p1.z}, {p2.x, p2.y, p2.z}, col, layer });
    }

    // Circles
    // tuple: center, radius, ownerID, layerName, colorIndex, mid, sid
    for (auto& t : reader.vec_LatestCircle) {
        auto& c   = std::get<0>(t);
        double r  = std::get<1>(t);
        int   col = std::get<4>(t);
        std::string layer = std::get<3>(t);
        scene.circles.push_back({ {c.x, c.y, c.z}, r, col, layer });
    }

    // Arcs
    // tuple: center, radius, startAngle, endAngle, ownerID, layerName, colorIndex, mid, sid
    for (auto& t : reader.vec_LatestArc) {
        auto& c       = std::get<0>(t);
        double r      = std::get<1>(t);
        double start  = std::get<2>(t);
        double end    = std::get<3>(t);
        int    col    = std::get<6>(t);
        std::string layer = std::get<5>(t);
        scene.arcs.push_back({ {c.x, c.y, c.z}, r, start, end, col, layer });
    }

    // Polylines
    // tuple: vector<pair<point,point>>, ownerID, layerName, colorIndex, mid, sid
    for (auto& t : reader.vec_LatestPolyline) {
        auto& segs = std::get<0>(t);
        int   col  = std::get<3>(t);
        std::string layer = std::get<2>(t);
        DxfPolyline pl;
        pl.colorIndex = col;
        pl.layer      = layer;
        for (auto& seg : segs) {
            pl.segments.push_back({
                { seg.first.x,  seg.first.y,  seg.first.z  },
                { seg.second.x, seg.second.y, seg.second.z }
            });
        }
        scene.polylines.push_back(std::move(pl));
    }


    // 文字
    for (auto& [pt, height, rot, color, _, text, d6, d7, layer, s9, i10, i11, i12]
        : reader.vec_LatestText)
    {
        DxfText d;
        d.pos = { pt.x, pt.y, 0 };
        d.height = height;
        d.rotationRad = rot;
        d.text = text;
        d.colorIndex = color;
        d.layer = layer;

        scene.texts.push_back(d);
    }
    // 线性标注、半径标注同理

    // ── 3. 推入画布 ─────────────────────────────────────────────────────────
    m_canvas->SetScene(scene);   // SetScene 内部自动 ComputeBounds + FitAll + update

    // 更新标题栏显示文件名
    setWindowTitle(QString("DXF Viewer — %1").arg(QFileInfo(path).fileName()));
}
