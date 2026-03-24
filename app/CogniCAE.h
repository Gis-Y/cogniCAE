#pragma once
#include <QMainWindow>
#include <cstdint>

class GLViewport;
class ModelTreeWidget;
class PropertyPanel;
class QDockWidget;

// ─────────────────────────────────────────────────────────────────────────────
//  CogniCAE — Qt MainWindow
//
//  Wires:
//    File menu → AppState::ImportStep → GLViewport::LoadScene
//    GLViewport signals → ModelTreeWidget / PropertyPanel
//    ModelTreeWidget signals → GLViewport (select / focus)
// ─────────────────────────────────────────────────────────────────────────────
class CogniCAE : public QMainWindow {
    Q_OBJECT
public:
    explicit CogniCAE(QWidget* parent = nullptr);
    ~CogniCAE() override = default;

private slots:
    void OnImportStep();
    void OnFaceClicked  (uint32_t faceID);
    void OnFaceHovered  (uint32_t faceID);
    void OnFocusRequested(uint32_t faceID);

private:
    void SetupMenus();
    void SetupDocks();

    GLViewport*       m_viewport  = nullptr;
    ModelTreeWidget*  m_tree      = nullptr;
    PropertyPanel*    m_propPanel = nullptr;
};
