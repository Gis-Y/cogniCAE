#include "app/CogniCAE.h"
#include "app/AppState.h"
#include "ui/GLViewport.h"
#include "ui/ModelTreeWidget.h"
#include "ui/PropertyPanel.h"
#include "scene/SceneGraph.h"
#include "scene/ISceneVisitor.h"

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
#include <QApplication>
#include <QDebug>
#include <cmath>
#include <functional>

CogniCAE::CogniCAE(QWidget* parent) : QMainWindow(parent) {
    setWindowTitle("CogniCAE");
    resize(1440, 900);

    m_viewport = new GLViewport(this);
    setCentralWidget(m_viewport);

    SetupDocks();
    SetupMenus();
    SetupModeToolBar();

    // Viewport → Tree（只有 click，不要 hover）
    connect(m_viewport, &GLViewport::FaceClicked,
        m_tree, &ModelTreeWidget::OnFaceClicked);
    connect(m_viewport, &GLViewport::SelectionChanged,
        m_tree, &ModelTreeWidget::OnSelectionChanged);

    // Viewport → PropertyPanel
    connect(m_viewport, &GLViewport::FaceClicked, this, &CogniCAE::OnFaceClicked);
    connect(m_viewport, &GLViewport::FaceHovered, this, &CogniCAE::OnFaceHovered);
    connect(m_viewport, &GLViewport::EdgeClicked, this, &CogniCAE::OnEdgeClicked);
    connect(m_viewport, &GLViewport::EdgeHovered, this, &CogniCAE::OnEdgeHovered);

    // 装配体选取
    connect(m_viewport, &GLViewport::AssemblyFaceClicked,
        this, &CogniCAE::OnAssemblyFaceClicked);

    // Tree → Viewport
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
void CogniCAE::SetupModeToolBar() {
    auto* tb = addToolBar("Select Mode");
    tb->setMovable(false);

    m_modeGroup = new QActionGroup(this);

    auto* actFace = new QAction("Face", this);
    actFace->setCheckable(true); actFace->setChecked(true);
    actFace->setToolTip("Face selection mode");

    auto* actEdge = new QAction("Edge", this);
    actEdge->setCheckable(true);
    actEdge->setToolTip("Edge selection mode");

    auto* actAsm = new QAction("Assembly", this);
    actAsm->setCheckable(true);
    actAsm->setToolTip("Assembly/Part selection mode");

    m_modeGroup->addAction(actFace);
    m_modeGroup->addAction(actEdge);
    m_modeGroup->addAction(actAsm);

    tb->addActions({ actFace, actEdge, actAsm });

    connect(actFace, &QAction::triggered, this, [this] {
        m_viewport->SetSelectMode(SelectionManager::MODE_FACE);
        statusBar()->showMessage("Mode: Face");
        });
    connect(actEdge, &QAction::triggered, this, [this] {
        m_viewport->SetSelectMode(SelectionManager::MODE_EDGE);
        statusBar()->showMessage("Mode: Edge");
        });
    connect(actAsm, &QAction::triggered, this, [this] {
        m_viewport->SetSelectMode(SelectionManager::MODE_ASSEMBLY);
        statusBar()->showMessage("Mode: Assembly");
        });
}

// ─────────────────────────────────────────────────────────────────────────────
void CogniCAE::SetupMenus() {
    QMenu* fileMenu = menuBar()->addMenu("&File");
    QAction* importAct = fileMenu->addAction("Import STEP…");
    importAct->setShortcut(QKeySequence("Ctrl+O"));
    connect(importAct, &QAction::triggered, this, &CogniCAE::OnImportStep);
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
}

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
}

// ─────────────────────────────────────────────────────────────────────────────
void CogniCAE::OnImportStep() {
    QString path = QFileDialog::getOpenFileName(
        this, "Import STEP File", "", "STEP Files (*.stp *.step);;All Files (*.*)");
    if (path.isEmpty()) return;

    statusBar()->showMessage("Importing " + path + "…");
    QApplication::setOverrideCursor(Qt::WaitCursor);

    std::string json = AppState::Instance().ImportStep(path.toLocal8Bit().constData());

    QApplication::restoreOverrideCursor();

    if (json.empty()) {
        QMessageBox::critical(this, "Import Error", "Failed to import:\n" + path);
        statusBar()->showMessage("Import failed."); return;
    }

    m_tree->Populate(AppState::Instance().GetSceneGraph(),
        AppState::Instance().GetMeshDB());
    m_viewport->LoadScene(AppState::Instance().GetMeshDB());

    statusBar()->showMessage(
        QString("Loaded %1  —  %2 faces  %3 edges")
        .arg(QFileInfo(path).fileName())
        .arg(AppState::Instance().GetMeshDB().FaceCount())
        .arg(AppState::Instance().GetMeshDB().EdgeCount()));
}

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
    if (compactID != 0)
        statusBar()->showMessage(QString("Edge (compact=%1)").arg(compactID));
}
void CogniCAE::OnEdgeHovered(int compactID) {
    if (compactID != 0) statusBar()->showMessage(QString("Edge %1").arg(compactID));
    else                statusBar()->clearMessage();
}

// ─────────────────────────────────────────────────────────────────────────────
//  装配体选取：找到 faceID 所在最近零件节点，选中该节点下所有面
// ─────────────────────────────────────────────────────────────────────────────
std::unordered_set<uint32_t> CogniCAE::CollectSiblingFaces(uint32_t faceID) const {
    const SceneGraph& sg = AppState::Instance().GetSceneGraph();
    const AssemblyNode* root = const_cast<SceneGraph&>(
        AppState::Instance().GetSceneGraph()).Root();
    if (!root) return { faceID };

    std::unordered_set<uint32_t> result;

    // 递归搜索：找到包含 faceID 的最近 AssemblyNode，收集其下所有 MeshNode
    std::function<bool(const SceneNode*)> collect =
        [&](const SceneNode* node) -> bool {
        if (const auto* mn = dynamic_cast<const MeshNode*>(node)) {
            if ((uint32_t)mn->FaceID() == faceID) { result.insert(faceID); return true; }
            return false;
        }
        if (const auto* an = dynamic_cast<const AssemblyNode*>(node)) {
            for (const auto& child : an->Children()) {
                if (collect(child.get())) {
                    // 找到目标面，收集同级所有面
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
    // 选取已在 GLViewport::HandleClick 完成，这里只更新状态栏
    int count = (int)m_viewport->Selection().SelectedIDs().size();
    QString parentName = AppState::Instance().GetSceneGraph()
        .GetParentName((int)faceID);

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
    m_viewport->Camera().FocusOn({ cx,cy,cz }, radius);
    m_viewport->Selection().SetSelect(faceID);
    m_viewport->update();
}