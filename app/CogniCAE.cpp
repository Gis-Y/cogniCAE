#include "app/CogniCAE.h"
#include "app/AppState.h"
#include "ui/GLViewport.h"
#include "ui/ModelTreeWidget.h"
#include "ui/PropertyPanel.h"
#include "ui/ValveDesignWidget.h"
#include "scene/SceneGraph.h"
#include "scene/ISceneVisitor.h"
#include "net/CadInferenceClient.h"
#include "render/GLRenderer.h"
#include "picking/SelectionManager.h"
#include "ui/DxfViewerDialog.h"
#include "util/ScopeExit.h"
#include"Apex_DxfRead.hxx"

#include <TDocStd_Document.hxx>
int RunSheetFlatten(const Handle(TDocStd_Document)& document, const std::string& dxfPath);

#include <QFile>
#include <QDir>
#include <QMenuBar>
#include <QMenu>
#include <QAction>
#include <QActionGroup>
#include <QToolBar>
#include <QDockWidget>
#include <QFileDialog>
#include <QFileInfo>
#include <QMessageBox>
#include <QStatusBar>
#include <QScrollArea>
#include <QStackedWidget>
#include <QLabel>
#include <QVBoxLayout>
#include <QApplication>
#include <QDebug>
#include <QElapsedTimer>
#include <QTimer>
#include <QWheelEvent>
#include <cmath>
#include <functional>
#include <future>
#include <QProgressDialog>

// ─────────────────────────────────────────────────────────────────────────────
//  构造函数
// ─────────────────────────────────────────────────────────────────────────────
CogniCAE::CogniCAE(QWidget* parent) : QMainWindow(parent) {
    setWindowTitle("CogniCAE");
    resize(1440, 900);

    // ── 中央区域：Stack 在 3D 视口和图片之间切换 ──────────────────────────
    m_stack = new QStackedWidget(this);
    m_viewport = new GLViewport(m_stack);

    // 图片显示区域：先创建 ScrollArea，再创建 QLabel（由 setWidget 管理所有权）
    m_imgScroll = new QScrollArea(m_stack);
    m_imgLabel = new QLabel();
    m_imgLabel->setAlignment(Qt::AlignCenter);
    m_imgLabel->setStyleSheet("background:#1e1e1e;");
    m_imgScroll->setWidget(m_imgLabel);
    m_imgScroll->setWidgetResizable(true);
    m_imgScroll->setStyleSheet("background:#1e1e1e; border:none;");
    m_imgScroll->viewport()->installEventFilter(this);  // 鼠标滚轮缩放

    m_dxfCanvas = new DxfCanvas(m_stack);
    m_stack->addWidget(m_viewport);   // 0 = 3D
    m_stack->addWidget(m_imgScroll);  // 1 = 图片
    m_stack->addWidget(m_dxfCanvas);  // 2 = DXF  ← 新增
    m_stack->setCurrentIndex(0);
    setCentralWidget(m_stack);

    SetupDocks();
    SetupMenus();
    SetupModeToolBar();

    // ── AI 推理客户端 ──────────────────────────────────────────────────────
    m_inferClient = new CadInferenceClient("http://10.7.20.101:8000", this);
    connect(m_inferClient, &CadInferenceClient::stepReady,
        this, &CogniCAE::OnStepReady);
    connect(m_inferClient, &CadInferenceClient::errorOccurred,
        this, &CogniCAE::OnInferError);
    // 状态变化 → 状态栏实时显示
    connect(m_inferClient, &CadInferenceClient::statusChanged,
        this, [this](const QString& s) {
            static const QHash<QString, QString> labels{
                {"uploading",   "上传图纸中…"},
                {"queued",      "服务器排队中…"},
                {"running",     "AI 推理中…"},
                {"downloading", "下载 STEP 结果…"},
                {"done",        "推理完成"},
                {"failed",      "推理失败"},
            };
            statusBar()->showMessage(labels.value(s, s));
        });

    // ── Viewport → Tree ──────────────────────────────────────────────────
    connect(m_viewport, &GLViewport::FaceClicked,
        m_tree, &ModelTreeWidget::OnFaceClicked);
    connect(m_viewport, &GLViewport::SelectionChanged,
        m_tree, &ModelTreeWidget::OnSelectionChanged);

    // ── Viewport → PropertyPanel ─────────────────────────────────────────
    connect(m_viewport, &GLViewport::FaceClicked, this, &CogniCAE::OnFaceClicked);
    connect(m_viewport, &GLViewport::FaceHovered, this, &CogniCAE::OnFaceHovered);
    connect(m_viewport, &GLViewport::EdgeClicked, this, &CogniCAE::OnEdgeClicked);
    connect(m_viewport, &GLViewport::EdgeHovered, this, &CogniCAE::OnEdgeHovered);

    // ── 装配体选取 ────────────────────────────────────────────────────────
    connect(m_viewport, &GLViewport::AssemblyFaceClicked,
        this, &CogniCAE::OnAssemblyFaceClicked);

    // ── Tree → Viewport ──────────────────────────────────────────────────
    connect(m_tree, &ModelTreeWidget::FaceSelectedInTree, this,
        [this](uint32_t id) {
            m_viewport->Selection().SetSelect(id);
            m_viewport->update();
        });
    connect(m_tree, &ModelTreeWidget::FaceFocusRequested,
        this, &CogniCAE::OnFocusRequested);

    statusBar()->showMessage("Ready  —  File › Import STEP to load a model");
}

// ─────────────────────────────────────────────────────────────────────────────
//  工具栏
// ─────────────────────────────────────────────────────────────────────────────
void CogniCAE::SetupModeToolBar() {

    // ── 拾取模式工具栏 ─────────────────────────────────────────────────────
    auto* tb = addToolBar("Select Mode");
    tb->setMovable(false);

    m_modeGroup = new QActionGroup(this);
    m_modeGroup->setExclusive(false);   // 允许全部取消选中（MODE_NONE）

    auto* actFace = new QAction("Face", this);
    auto* actEdge = new QAction("Edge", this);
    auto* actAsm = new QAction("Body", this);
    actFace->setCheckable(true); actFace->setChecked(false);   // 默认无拾取
    actEdge->setCheckable(true);
    actAsm->setCheckable(true);
    actFace->setToolTip("面拾取模式（再次点击关闭拾取）");
    actEdge->setToolTip("边拾取模式");
    actAsm->setToolTip("体拾取模式");

    m_modeGroup->addAction(actFace);
    m_modeGroup->addAction(actEdge);
    m_modeGroup->addAction(actAsm);
    tb->addActions({ actFace, actEdge, actAsm });

    // Face：toggle，再点关闭
    connect(actFace, &QAction::toggled, this,
        [this, actFace, actEdge, actAsm](bool checked) {
            if (checked) {
                actEdge->setChecked(false);
                actAsm->setChecked(false);
                m_viewport->SetSelectMode(SelectionManager::MODE_FACE);
                statusBar()->showMessage("Mode: Face");
            }
            else {
                m_viewport->SetSelectMode(SelectionManager::MODE_NONE);
                m_viewport->Selection().ClearSelection();
                m_viewport->Selection().ClearEdgeSelection();
                m_viewport->update();
                statusBar()->showMessage("Mode: 无拾取");
            }
        });

    connect(actEdge, &QAction::toggled, this,
        [this, actFace, actEdge, actAsm](bool checked) {
            if (checked) {
                actFace->setChecked(false);
                actAsm->setChecked(false);
                m_viewport->SetSelectMode(SelectionManager::MODE_EDGE);
                statusBar()->showMessage("Mode: Edge");
            }
            else {
                m_viewport->SetSelectMode(SelectionManager::MODE_NONE);
                m_viewport->update();
                statusBar()->showMessage("Mode: 无拾取");
            }
        });

    connect(actAsm, &QAction::toggled, this,
        [this, actFace, actEdge, actAsm](bool checked) {
            if (checked) {
                actFace->setChecked(false);
                actEdge->setChecked(false);
                m_viewport->SetSelectMode(SelectionManager::MODE_ASSEMBLY);
                statusBar()->showMessage("Mode: Body");
            }
            else {
                m_viewport->SetSelectMode(SelectionManager::MODE_NONE);
                m_viewport->update();
                statusBar()->showMessage("Mode: 无拾取");
            }
        });

    // ── 渲染模式工具栏 ─────────────────────────────────────────────────────
    auto* tb2 = addToolBar("Render Mode");
    tb2->setMovable(false);

    auto* renderGroup = new QActionGroup(this);
    auto* actNormal = new QAction("正常", this);
    auto* actWireframe = new QAction("线框", this);
    auto* actShaded = new QAction("着色", this);
    actNormal->setCheckable(true); actNormal->setChecked(true);
    actWireframe->setCheckable(true);
    actShaded->setCheckable(true);
    actNormal->setToolTip("正常着色模式");
    actWireframe->setToolTip("线框模式（着色面 + 黑色网格线）");
    actShaded->setToolTip("正背面着色（正面银色，背面荧光绿）");

    renderGroup->addAction(actNormal);
    renderGroup->addAction(actWireframe);
    renderGroup->addAction(actShaded);
    tb2->addActions({ actNormal, actWireframe, actShaded });

    connect(actNormal, &QAction::triggered, this, [this] {
        m_viewport->SetRenderMode(GLRenderer::RenderMode::RENDER_NORMAL);
        statusBar()->showMessage("Render: 正常");
        });
    connect(actWireframe, &QAction::triggered, this, [this] {
        m_viewport->SetRenderMode(GLRenderer::RenderMode::RENDER_WIREFRAME);
        statusBar()->showMessage("Render: 线框");
        });
    connect(actShaded, &QAction::triggered, this, [this] {
        m_viewport->SetRenderMode(GLRenderer::RenderMode::RENDER_SHADED);
        statusBar()->showMessage("Render: 着色");
        });

    // ── 视图切换工具栏（3D / 图片）────────────────────────────────────────
    auto* tb3 = addToolBar("View Switch");
    tb3->setMovable(false);

    m_actShow3D = new QAction("3D 模型", this);
    m_actShowImg = new QAction("推理图片", this);
    m_actShowDxf = new QAction("展开 DXF", this);    // ← 新增
    m_actShow3D->setCheckable(true);  m_actShow3D->setChecked(true);
    m_actShowImg->setCheckable(true); m_actShowImg->setEnabled(false);
    m_actShowDxf->setCheckable(true); m_actShowDxf->setEnabled(false);   // 没展开前禁用

    auto* viewGroup = new QActionGroup(this);
    viewGroup->addAction(m_actShow3D);
    viewGroup->addAction(m_actShowImg);
    viewGroup->addAction(m_actShowDxf);
    tb3->addActions({ m_actShow3D, m_actShowImg, m_actShowDxf });

    connect(m_actShowDxf, &QAction::triggered, this, [this] {
        m_stack->setCurrentIndex(2);
        statusBar()->showMessage("视图: 展开 DXF");
        });

    connect(m_actShow3D, &QAction::triggered, this, [this] {
        m_stack->setCurrentIndex(0);
        statusBar()->showMessage("视图: 3D 模型");
        });
    connect(m_actShowImg, &QAction::triggered, this, [this] {
        m_stack->setCurrentIndex(1);
        // 切换到图片视图时 size() 已有效，再缩放适配
        if (!m_currentPixmap.isNull()) {
            QSize available = m_imgScroll->viewport()->size();
            QPixmap scaled = m_currentPixmap.scaled(
                available, Qt::KeepAspectRatio, Qt::SmoothTransformation);
            m_imgScale = (double)scaled.width() / m_currentPixmap.width();
            m_imgLabel->setPixmap(scaled);
            m_imgLabel->resize(scaled.size());
        }
        statusBar()->showMessage("视图: 推理图片");
        });

    // ── 推理工具栏 ─────────────────────────────────────────────────────────
    auto* tb4 = addToolBar("Inference");
    tb4->setMovable(false);

    auto* actSelectImg = new QAction("选图片", this);
    actSelectImg->setToolTip("选择用于推理的图纸图片");

    m_actStartInfer = new QAction("▶ 开始推理", this);
    m_actStartInfer->setToolTip("对已加载的图片发起 AI 推理");
    m_actStartInfer->setEnabled(false);   // 未选图片前禁用

    tb4->addAction(actSelectImg);
    tb4->addAction(m_actStartInfer);

    connect(actSelectImg, &QAction::triggered, this, &CogniCAE::OnSelectImage);
    connect(m_actStartInfer, &QAction::triggered, this, &CogniCAE::OnStartInfer);

    // ── 钣金展开工具栏 ─────────────────────────────────────────────────────
    auto* tbFlatten = addToolBar("Sheet Flatten");
    tbFlatten->setMovable(false);

    auto* actSetDir = new QAction("📁 展开输出目录", this);
    actSetDir->setToolTip("设置展开 DXF 的输出文件夹");

    m_flattenAct = new QAction("▶ 展开", this);
    m_flattenAct->setToolTip("将当前 STEP 模型展开为 DXF");
    m_flattenAct->setEnabled(false);   // 加载模型后才启用

    tbFlatten->addAction(actSetDir);
    tbFlatten->addAction(m_flattenAct);

    connect(actSetDir, &QAction::triggered, this, &CogniCAE::OnSetFlattenDir);
    connect(m_flattenAct, &QAction::triggered, this, &CogniCAE::OnFlattenSheet);

    auto* tbValve = addToolBar("Valve Design");
    tbValve->setMovable(false);
    m_valveDesignAct = new QAction("Valve Design", this);
    m_valveDesignAct->setToolTip("Open the API 6A trunnion ball valve parameter generator");
    tbValve->addAction(m_valveDesignAct);
    connect(m_valveDesignAct, &QAction::triggered, this, &CogniCAE::OnOpenValveDesign);
}

// ─────────────────────────────────────────────────────────────────────────────
//  菜单
// ─────────────────────────────────────────────────────────────────────────────
void CogniCAE::SetupMenus() {
    QMenu* fileMenu = menuBar()->addMenu("&File");

    QAction* importAct = fileMenu->addAction("Import STEP…");
    importAct->setShortcut(QKeySequence("Ctrl+O"));
    connect(importAct, &QAction::triggered, this, &CogniCAE::OnImportStep);
    fileMenu->addSeparator();

    QAction* folderAct = fileMenu->addAction("Set Inference Output Folder…");
    connect(folderAct, &QAction::triggered, this, &CogniCAE::OnSetInferFolder);

    m_inferImageAct = fileMenu->addAction("Load Image for Inference…");
    m_inferImageAct->setShortcut(QKeySequence("Ctrl+I"));
    m_inferImageAct->setEnabled(true);
    connect(m_inferImageAct, &QAction::triggered, this, &CogniCAE::OnSelectImage);

    // ── 新增：打开 DXF 查看器 ──────────────────────────────────────────────
    QAction* dxfAct = fileMenu->addAction("Open DXF Viewer…");
    dxfAct->setShortcut(QKeySequence("Ctrl+D"));
    connect(dxfAct, &QAction::triggered, this, &CogniCAE::OnOpenDxf);

    fileMenu->addSeparator();
    fileMenu->addAction("E&xit", this, &QWidget::close, QKeySequence::Quit);

    QMenu* viewMenu = menuBar()->addMenu("&View");
    viewMenu->addAction("Fit All", this, [this]() {
        if (AppState::Instance().HasScene()) {
            float bmin[3], bmax[3];
            AppState::Instance().GetMeshDB().GetBounds(bmin, bmax);
            m_viewport->Camera().FitAll(bmin, bmax);
            m_viewport->update();
        }
        }, QKeySequence("F"));

    QMenu* geometryMenu = menuBar()->addMenu("Geomery");
    geometryMenu->addAction(QString::fromUtf8("焊缝"));

    QMenu* toolsMenu = menuBar()->addMenu("&Tools");
    toolsMenu->addAction("Valve Design", this, &CogniCAE::OnOpenValveDesign);
}

// ─────────────────────────────────────────────────────────────────────────────
//  停靠窗口
// ─────────────────────────────────────────────────────────────────────────────
void CogniCAE::SetupDocks() {
    auto* treeDock = new QDockWidget("Model Tree", this);
    treeDock->setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea);
    m_tree = new ModelTreeWidget(treeDock);
    treeDock->setWidget(m_tree);
    addDockWidget(Qt::LeftDockWidgetArea, treeDock);
    treeDock->setMinimumWidth(220);

    auto* propDock = new QDockWidget("Properties", this);
    propDock->setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea);
    auto* scroll = new QScrollArea(propDock);
    m_propPanel = new PropertyPanel(scroll);
    scroll->setWidget(m_propPanel);
    scroll->setWidgetResizable(true);
    propDock->setWidget(scroll);
    addDockWidget(Qt::RightDockWidgetArea, propDock);
    propDock->setMinimumWidth(200);

    m_valveDock = new QDockWidget("Valve Design", this);
    m_valveDock->setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea);
    m_valveDesignWidget = new ValveDesignWidget(m_valveDock);
    m_valveDock->setWidget(m_valveDesignWidget);
    addDockWidget(Qt::RightDockWidgetArea, m_valveDock);
    m_valveDock->setMinimumWidth(360);
    tabifyDockWidget(propDock, m_valveDock);
    m_valveDock->hide();

    connect(m_valveDesignWidget, &ValveDesignWidget::StepGenerated,
        this, [this](const QString& path) {
            LoadStepFile(path);
            if (m_actShow3D) {
                m_actShow3D->setChecked(true);
            }
            if (m_stack) {
                m_stack->setCurrentIndex(0);
            }
        });
    connect(m_valveDesignWidget, &ValveDesignWidget::DxfGenerated,
        this, [this](const QString& path) {
            LoadDxfIntoCanvas(path);
            if (m_actShowDxf) {
                m_actShowDxf->setEnabled(true);
                m_actShowDxf->setChecked(true);
            }
            if (m_stack) {
                m_stack->setCurrentIndex(2);
            }
        });
}

// ─────────────────────────────────────────────────────────────────────────────
//  导入 STEP
// ─────────────────────────────────────────────────────────────────────────────
void CogniCAE::OnImportStep() {
    QString path = QFileDialog::getOpenFileName(
        this, "Import STEP File", "",
        "STEP Files (*.stp *.step);;All Files (*.*)");
    if (path.isEmpty()) return;
    LoadStepFile(path);
}

// ─────────────────────────────────────────────────────────────────────────────
//  视口事件
// ─────────────────────────────────────────────────────────────────────────────
void CogniCAE::OnFaceClicked(uint32_t faceID) {
    m_propPanel->ShowFace(faceID, &AppState::Instance().GetMeshDB());
    if (faceID != 0) statusBar()->showMessage(QString("Face %1").arg(faceID));
}
void CogniCAE::OnFaceHovered(uint32_t faceID) {
    if (faceID != 0) statusBar()->showMessage(QString("Face %1").arg(faceID));
    else             statusBar()->clearMessage();
}
void CogniCAE::OnEdgeClicked(int compactID) {
    m_propPanel->ShowEdge(compactID, &AppState::Instance().GetMeshDB());
    if (compactID != 0)
        statusBar()->showMessage(QString("Edge (compact=%1)").arg(compactID));
}
void CogniCAE::OnEdgeHovered(int compactID) {
    if (compactID != 0) statusBar()->showMessage(QString("Edge %1").arg(compactID));
    else                statusBar()->clearMessage();
}

// ─────────────────────────────────────────────────────────────────────────────
//  装配体选取
// ─────────────────────────────────────────────────────────────────────────────
std::unordered_set<uint32_t> CogniCAE::CollectSiblingFaces(uint32_t faceID) const {
    const AssemblyNode* root = const_cast<SceneGraph&>(
        AppState::Instance().GetSceneGraph()).Root();
    if (!root) return { faceID };

    std::unordered_set<uint32_t> result;
    std::function<bool(const SceneNode*)> collect =
        [&](const SceneNode* node) -> bool {
        if (const auto* mn = dynamic_cast<const MeshNode*>(node)) {
            if ((uint32_t)mn->FaceID() == faceID) { result.insert(faceID); return true; }
            return false;
        }
        if (const auto* an = dynamic_cast<const AssemblyNode*>(node)) {
            for (const auto& child : an->Children()) {
                if (collect(child.get())) {
                    result.clear();
                    std::function<void(const SceneNode*)> gatherFaces =
                        [&](const SceneNode* n) {
                        if (const auto* m = dynamic_cast<const MeshNode*>(n))
                            result.insert((uint32_t)m->FaceID());
                        for (const auto& c : n->Children()) gatherFaces(c.get());
                        };
                    gatherFaces(an);
                    return true;
                }
            }
        }
        return false;
        };
    collect(root);
    if (result.empty()) result.insert(faceID);
    return result;
}

void CogniCAE::OnAssemblyFaceClicked(uint32_t faceID) {
    int     count = (int)m_viewport->Selection().SelectedIDs().size();
    QString parentName = AppState::Instance().GetSceneGraph().GetParentName((int)faceID);
    QString msg = parentName.isEmpty()
        ? QString("Assembly: %1 faces selected").arg(count)
        : QString("Assembly [%1]: %2 faces selected").arg(parentName).arg(count);
    statusBar()->showMessage(msg);
}

void CogniCAE::OnFocusRequested(uint32_t faceID) {
    const FaceData* fd = AppState::Instance().GetMeshDB().GetFace((int)faceID);
    if (!fd) return;
    float cx = (fd->bmin[0] + fd->bmax[0]) * 0.5f;
    float cy = (fd->bmin[1] + fd->bmax[1]) * 0.5f;
    float cz = (fd->bmin[2] + fd->bmax[2]) * 0.5f;
    float dx = fd->bmax[0] - fd->bmin[0];
    float dy = fd->bmax[1] - fd->bmin[1];
    float dz = fd->bmax[2] - fd->bmin[2];
    float radius = 0.5f * std::sqrt(dx * dx + dy * dy + dz * dz);
    if (radius < 1e-6f) radius = 1.0f;
    m_viewport->Camera().FocusOn({ cx, cy, cz }, radius);
    m_viewport->Selection().SetSelect(faceID);
    m_viewport->update();
}

// ─────────────────────────────────────────────────────────────────────────────
//  加载 STEP 文件（内部公共方法）
// ─────────────────────────────────────────────────────────────────────────────
void CogniCAE::LoadStepFile(const QString& path) {
    QElapsedTimer totalTimer;
    totalTimer.start();
    auto totalLog = util::MakeScopeExit([&] {
        qInfo().noquote()
            << QString("[ImportTiming] CogniCAE::LoadStepFile total: %1 ms file=%2 faces=%3 edges=%4")
            .arg(totalTimer.elapsed())
            .arg(path)
            .arg(AppState::Instance().GetMeshDB().FaceCount())
            .arg(AppState::Instance().GetMeshDB().EdgeCount());
        });

    statusBar()->showMessage("Importing " + path + "…");
    QApplication::setOverrideCursor(Qt::WaitCursor);

    bool imported = false;
    {
        QElapsedTimer timer;
        timer.start();
        auto log = util::MakeScopeExit([&] {
            qInfo().noquote()
                << QString("[ImportTiming] AppState::ImportStep: %1 ms").arg(timer.elapsed());
            });
        imported = AppState::Instance().ImportStep(path.toLocal8Bit().constData());
    }

    QApplication::restoreOverrideCursor();

    if (!imported) {
        QMessageBox::critical(this, "Import Error", "Failed to import:\n" + path);
        statusBar()->showMessage("Import failed.");
        return;
    }

    m_currentStepPath = path;
    if (m_flattenAct) m_flattenAct->setEnabled(true);

    const MeshDB& meshDB = AppState::Instance().GetMeshDB();
    auto uploadFuture = std::async(std::launch::async, [&meshDB] {
        QElapsedTimer timer;
        timer.start();
        auto log = util::MakeScopeExit([&] {
            qInfo().noquote()
                << QString("[ImportTiming] MeshBuffer::BuildUploadData: %1 ms").arg(timer.elapsed());
            });
        return MeshBuffer::BuildUploadData(meshDB);
        });

    {
        QElapsedTimer timer;
        timer.start();
        auto log = util::MakeScopeExit([&] {
            qInfo().noquote()
                << QString("[ImportTiming] ModelTreeWidget::Populate: %1 ms").arg(timer.elapsed());
            });
        m_tree->Populate(AppState::Instance().GetSceneGraph(),
            meshDB);
    }

    MeshUploadData uploadData;
    {
        QElapsedTimer timer;
        timer.start();
        auto log = util::MakeScopeExit([&] {
            qInfo().noquote()
                << QString("[ImportTiming] MeshBuffer::BuildUploadData wait: %1 ms").arg(timer.elapsed());
            });
        uploadData = uploadFuture.get();
    }

    {
        QElapsedTimer timer;
        timer.start();
        auto log = util::MakeScopeExit([&] {
            qInfo().noquote()
                << QString("[ImportTiming] GLViewport::LoadScene: %1 ms").arg(timer.elapsed());
            });
        m_viewport->LoadScene(meshDB, uploadData);
    }

    statusBar()->showMessage(
        QString("Loaded %1  —  %2 faces  %3 edges")
        .arg(QFileInfo(path).fileName())
        .arg(AppState::Instance().GetMeshDB().FaceCount())
        .arg(AppState::Instance().GetMeshDB().EdgeCount()));
}

// ─────────────────────────────────────────────────────────────────────────────
//  钣金展开
// ─────────────────────────────────────────────────────────────────────────────
void CogniCAE::OnSetFlattenDir() {
    QString dir = QFileDialog::getExistingDirectory(
        this, "选择展开 DXF 输出文件夹", m_flattenDir);
    if (dir.isEmpty()) return;
    m_flattenDir = dir;
    statusBar()->showMessage("展开输出目录：" + m_flattenDir);
}

void CogniCAE::OnFlattenSheet() {
    if (m_currentStepPath.isEmpty() || !AppState::Instance().HasScene()) {
        QMessageBox::warning(this, "展开", "请先导入 STEP 模型。");
        return;
    }

    QString stem = QFileInfo(m_currentStepPath).completeBaseName();
    QString initDir = m_flattenDir.isEmpty()
        ? QFileInfo(m_currentStepPath).absolutePath() : m_flattenDir;
    QString dxfPath = QFileDialog::getSaveFileName(
        this, "保存展开 DXF",
        QDir(initDir).filePath(stem + ".dxf"),
        "DXF Files (*.dxf)");
    if (dxfPath.isEmpty()) return;

    m_flattenDir = QFileInfo(dxfPath).absolutePath();

    Handle(TDocStd_Document) doc;
    AppState::Instance().GetModelIO().GetDocument(doc);
    if (doc.IsNull()) {
        QMessageBox::critical(this, "展开", "内部错误：OCC Document 为空。");
        return;
    }

    statusBar()->showMessage("展开中：" + dxfPath + "…");
    QApplication::setOverrideCursor(Qt::WaitCursor);
    int ret = RunSheetFlatten(doc, dxfPath.toLocal8Bit().constData());
    QApplication::restoreOverrideCursor();

    if (ret == 0) {
        statusBar()->showMessage("展开完成：" + dxfPath);
        QMessageBox::information(this, "展开完成", "DXF 已生成：\n" + dxfPath);
        LoadDxfIntoCanvas(dxfPath);          // ← 新增
        m_actShowDxf->setEnabled(true);
        m_actShowDxf->setChecked(true);
        m_stack->setCurrentIndex(2);
    }
    else {
        statusBar()->showMessage("展开失败，错误码：" + QString::number(ret));
        QMessageBox::critical(this, "展开失败",
            QString("展开返回错误码 %1\n请检查模型是否为钣金件。").arg(ret));
    }
}

// ─────────────────────────────────────────────────────────────────────────────
//  AI 推理
// ─────────────────────────────────────────────────────────────────────────────
void CogniCAE::OnSetInferFolder() {
    QString dir = QFileDialog::getExistingDirectory(
        this, "Select Inference Output Folder", m_outputDir);
    if (dir.isEmpty()) return;
    m_outputDir = dir;
    statusBar()->showMessage("Output folder: " + m_outputDir);
}

// ── 第一步：只选图，显示到界面，不推理 ────────────────────────────────────
void CogniCAE::OnSelectImage() {
    QString imagePath = QFileDialog::getOpenFileName(
        this, "选择图纸图片", "", "Images (*.png *.jpg *.jpeg)");
    if (imagePath.isEmpty()) return;

    m_pendingImagePath = imagePath;
    ShowImage(imagePath);
    if (m_actStartInfer) m_actStartInfer->setEnabled(true);
    statusBar()->showMessage("图片已加载，点击「开始推理」发起推理  —  " +
        QFileInfo(imagePath).fileName());
}

// ── 第二步：按下推理按钮才发起推理 ────────────────────────────────────────
void CogniCAE::OnStartInfer() {
    if (m_pendingImagePath.isEmpty()) return;

    // 推理时才检查输出文件夹
    if (m_outputDir.isEmpty()) {
        OnSetInferFolder();
        if (m_outputDir.isEmpty()) {
            statusBar()->showMessage("请先设置推理输出文件夹");
            return;
        }
    }

    if (m_actStartInfer) m_actStartInfer->setEnabled(false);
    statusBar()->showMessage("推理中…");
    m_inferClient->predict(m_pendingImagePath);
}

// ── 推理完成：保存 STEP，自动加载，切回 3D 视图 ──────────────────────────
void CogniCAE::OnStepReady(const QString& /*taskId*/, const QByteArray& stepData) {
    QString stem = QFileInfo(m_pendingImagePath).completeBaseName();
    QString savePath = QDir(m_outputDir).filePath(stem + ".step");

    // 避免覆盖已有文件
    if (QFile::exists(savePath)) {
        int idx = 1;
        do {
            savePath = QDir(m_outputDir).filePath(
                QString("%1_%2.step").arg(stem).arg(idx++));
        } while (QFile::exists(savePath));
    }

    QFile f(savePath);
    if (!f.open(QIODevice::WriteOnly)) {
        QMessageBox::critical(this, "Save Error",
            "Cannot write STEP file:\n" + savePath);
        return;
    }
    f.write(stepData);
    f.close();

    LoadStepFile(savePath);

    // 推理完成：切回 3D，恢复推理按钮
    if (m_actShow3D) { m_actShow3D->setChecked(true); m_stack->setCurrentIndex(0); }
    if (m_actStartInfer)   m_actStartInfer->setEnabled(true);
}

void CogniCAE::OnInferError(const QString& /*taskId*/, const QString& msg) {
    QApplication::restoreOverrideCursor();
    QMessageBox::warning(this, "Inference Failed", msg);
    statusBar()->showMessage("Inference failed: " + msg);
    if (m_actStartInfer) m_actStartInfer->setEnabled(true);  // 失败也恢复按钮
}

// ─────────────────────────────────────────────────────────────────────────────
//  图片显示
// ─────────────────────────────────────────────────────────────────────────────
void CogniCAE::ShowImage(const QString& imagePath) {
    if (imagePath.isEmpty() || !m_imgLabel || !m_imgScroll) return;
    QPixmap pix(imagePath);
    if (pix.isNull()) return;

    m_currentPixmap = pix;
    m_imgScale = 1.0;

    // 先以原图显示，避免 size() 为 0 时崩溃
    m_imgLabel->setPixmap(m_currentPixmap);
    m_imgLabel->adjustSize();

    if (m_actShowImg) m_actShowImg->setEnabled(true);
    if (m_actShowImg) m_actShowImg->setChecked(true);
    m_stack->setCurrentIndex(1);

    // 延迟一帧，等 ScrollArea 布局完成，再缩放到适合大小
    QTimer::singleShot(0, this, [this]() {
        if (m_currentPixmap.isNull() || !m_imgScroll) return;
        QSize   available = m_imgScroll->viewport()->size();
        QPixmap scaled = m_currentPixmap.scaled(
            available, Qt::KeepAspectRatio, Qt::SmoothTransformation);
        m_imgScale = (double)scaled.width() / m_currentPixmap.width();
        m_imgLabel->setPixmap(scaled);
        m_imgLabel->resize(scaled.size());
        });
}

// ─────────────────────────────────────────────────────────────────────────────
//  图片滚轮缩放（事件过滤器）
// ─────────────────────────────────────────────────────────────────────────────
bool CogniCAE::eventFilter(QObject* obj, QEvent* e) {
    if (obj == m_imgScroll->viewport() &&
        e->type() == QEvent::Wheel &&
        !m_currentPixmap.isNull())
    {
        QWheelEvent* we = dynamic_cast<QWheelEvent*>(e);
        if (!we) return QMainWindow::eventFilter(obj, e);

        double delta = we->angleDelta().y();
        double factor = (delta > 0) ? 1.15 : (1.0 / 1.15);
        m_imgScale = qBound(0.05, m_imgScale * factor, 20.0);

        QSize   newSize = m_currentPixmap.size() * m_imgScale;
        QPixmap scaled = m_currentPixmap.scaled(
            newSize, Qt::KeepAspectRatio, Qt::SmoothTransformation);
        m_imgLabel->setPixmap(scaled);
        m_imgLabel->resize(scaled.size());
        return true;   // 拦截，不让 ScrollArea 滚动
    }
    return QMainWindow::eventFilter(obj, e);
}

void CogniCAE::OnOpenValveDesign()
{
    if (!m_valveDock) return;
    m_valveDock->show();
    m_valveDock->raise();
}

// ③ 新增 slot 实现（文件末尾添加）
void CogniCAE::OnOpenDxf()
{
    QString path = QFileDialog::getOpenFileName(this,
        "打开 DXF", "", "DXF Files (*.dxf)");
    if (path.isEmpty()) return;
    LoadDxfIntoCanvas(path);
    m_actShowDxf->setEnabled(true);
    m_actShowDxf->setChecked(true);
    m_stack->setCurrentIndex(2);
}


void CogniCAE::LoadDxfIntoCanvas(const QString& path)
{
    Apex_DxfRead reader;
    reader.Import(path.toLocal8Bit().toStdString());
    reader.Render();

    DxfScene scene;

    // Lines
    // tuple: StartPoint, EndPoint, ownerID, layerName, colorIndex, mid, sid
    for (auto& t : reader.vec_LatestLine) {
        auto& p1 = std::get<0>(t);
        auto& p2 = std::get<1>(t);
        int   col = std::get<4>(t);
        std::string layer = std::get<3>(t);
        scene.lines.push_back({ {p1.x, p1.y, p1.z}, {p2.x, p2.y, p2.z}, col, layer });
    }

    // Circles
    // tuple: center, radius, ownerID, layerName, colorIndex, mid, sid
    for (auto& t : reader.vec_LatestCircle) {
        auto& c = std::get<0>(t);
        double r = std::get<1>(t);
        int   col = std::get<4>(t);
        std::string layer = std::get<3>(t);
        scene.circles.push_back({ {c.x, c.y, c.z}, r, col, layer });
    }

    // Arcs
    // tuple: center, radius, startAngle, endAngle, ownerID, layerName, colorIndex, mid, sid
    for (auto& t : reader.vec_LatestArc) {
        auto& c = std::get<0>(t);
        double r = std::get<1>(t);
        double start = std::get<2>(t);
        double end = std::get<3>(t);
        int    col = std::get<6>(t);
        std::string layer = std::get<5>(t);
        scene.arcs.push_back({ {c.x, c.y, c.z}, r, start, end, col, layer });
    }

    // Polylines
    // tuple: vector<pair<point,point>>, ownerID, layerName, colorIndex, mid, sid
    for (auto& t : reader.vec_LatestPolyline) {
        auto& segs = std::get<0>(t);
        int   col = std::get<3>(t);
        std::string layer = std::get<2>(t);
        DxfPolyline pl;
        pl.colorIndex = col;
        pl.layer = layer;
        for (auto& seg : segs) {
            pl.segments.push_back({
                { seg.first.x,  seg.first.y,  seg.first.z  },
                { seg.second.x, seg.second.y, seg.second.z }
                });
        }
        scene.polylines.push_back(std::move(pl));
    }


    // 文字
    for (auto& [pt, height, color, tempt, _, text, rot, d7, type, layer, i10, i11, i12]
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

    // 线性标注
    for (auto& t : reader.vec_LatestDimAligned) {
        auto& p1 = std::get<0>(t);
        auto& p2 = std::get<1>(t);
        std::string text = std::get<2>(t);
        std::string layer = std::get<3>(t); // [提取] 图层名
        int col = std::get<4>(t);           // [提取] 颜色

        DxfDimLinear d;
        d.ext1 = { p1.x, p1.y, p1.z };
        d.ext2 = { p2.x, p2.y, p2.z };
        d.text = text;

        // 【最关键的赋值】：把抓到的图层名和颜色传给画布实体
        d.layer = layer;
        d.colorIndex = col;

        // (注：如果你的 DxfDimLinear 还需要计算 textPos 或 angleDeg，请根据原逻辑补全)

        scene.dimsLinear.push_back(d);
    }


    // …… 拷贝 Lines/Circles/Arcs/Polylines/Texts/Dims（和 DxfViewerDialog 一致）……
    m_dxfCanvas->SetScene(scene);
}
