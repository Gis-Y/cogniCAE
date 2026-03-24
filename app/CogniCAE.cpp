#include "app/CogniCAE.h"
#include "app/AppState.h"
#include "ui/GLViewport.h"
#include "ui/ModelTreeWidget.h"
#include "ui/PropertyPanel.h"

#include <QMenuBar>
#include <QMenu>
#include <QAction>
#include <QDockWidget>
#include <QFileDialog>
#include <QFileInfo>
#include <QMessageBox>
#include <QStatusBar>
#include <QScrollArea>
#include <QApplication>
#include <QDebug>
#include <cmath>

// ─────────────────────────────────────────────────────────────────────────────
CogniCAE::CogniCAE(QWidget* parent) : QMainWindow(parent) {
    setWindowTitle("CogniCAE");
    resize(1440, 900);

    // ── Central widget: OpenGL viewport ──────────────────────────────────────
    m_viewport = new GLViewport(this);
    setCentralWidget(m_viewport);

    // ── Docks ─────────────────────────────────────────────────────────────────
    SetupDocks();
    SetupMenus();

    // ── Viewport → Tree ───────────────────────────────────────────────────────
    connect(m_viewport, &GLViewport::FaceClicked,
        m_tree, &ModelTreeWidget::OnFaceClicked);
    connect(m_viewport, &GLViewport::SelectionChanged,
        m_tree, &ModelTreeWidget::OnSelectionChanged);

    // ── Viewport → PropertyPanel ──────────────────────────────────────────────
    connect(m_viewport, &GLViewport::FaceClicked,
        this, &CogniCAE::OnFaceClicked);
    connect(m_viewport, &GLViewport::FaceHovered,
        this, &CogniCAE::OnFaceHovered);

    // ── Tree → Viewport ───────────────────────────────────────────────────────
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
    // ── Left: model tree ──────────────────────────────────────────────────────
    auto* treeDock = new QDockWidget("Model Tree", this);
    treeDock->setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea);
    m_tree = new ModelTreeWidget(treeDock);
    treeDock->setWidget(m_tree);
    addDockWidget(Qt::LeftDockWidgetArea, treeDock);
    treeDock->setMinimumWidth(220);

    // ── Right: properties ─────────────────────────────────────────────────────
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
        this, "Import STEP File", {},
        "STEP Files (*.stp *.step);;All Files (*.*)");

    if (path.isEmpty()) return;

    statusBar()->showMessage("Importing " + path + "…");
    QApplication::setOverrideCursor(Qt::WaitCursor);

    std::string json = AppState::Instance().ImportStep(
        path.toLocal8Bit().constData());

    QApplication::restoreOverrideCursor();

    if (json.empty()) {
        QMessageBox::critical(this, "Import Error",
            "Failed to import:\n" + path);
        statusBar()->showMessage("Import failed.");
        return;
    }

    // Populate tree
    m_tree->Populate(AppState::Instance().GetSceneGraph(),
        AppState::Instance().GetMeshDB());

    // Upload to GPU and fit camera
    m_viewport->LoadScene(AppState::Instance().GetMeshDB());

    statusBar()->showMessage(
        QString("Loaded %1  —  %2 faces")
        .arg(QFileInfo(path).fileName())
        .arg(AppState::Instance().GetMeshDB().FaceCount()));
}

void CogniCAE::OnFaceClicked(uint32_t faceID) {
    m_propPanel->ShowFace(faceID, &AppState::Instance().GetMeshDB());
}

void CogniCAE::OnFaceHovered(uint32_t faceID) {
    if (faceID != 0)
        statusBar()->showMessage(QString("Face %1").arg(faceID));
    else
        statusBar()->clearMessage();
}

void CogniCAE::OnFocusRequested(uint32_t faceID) {
    const FaceData* fd = AppState::Instance().GetMeshDB().GetFace(
        static_cast<int>(faceID));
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