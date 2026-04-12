#pragma once
#include <QMainWindow>
#include <cstdint>
#include <unordered_set>

class GLViewport;
class ModelTreeWidget;
class PropertyPanel;
class QDockWidget;
class QActionGroup;
class SceneGraph;

class CogniCAE : public QMainWindow {
    Q_OBJECT
public:
    explicit CogniCAE(QWidget* parent = nullptr);
    ~CogniCAE() override = default;

private slots:
    void OnImportStep();
    void OnFaceClicked(uint32_t faceID);
    void OnFaceHovered(uint32_t faceID);
    void OnEdgeClicked(int compactID);
    void OnEdgeHovered(int compactID);
    void OnFocusRequested(uint32_t faceID);
    // 装配体模式：根据面 ID 找出整个零件的所有面 ID
    void OnAssemblyFaceClicked(uint32_t faceID);

private:
    void SetupMenus();
    void SetupDocks();
    void SetupModeToolBar();

    // 从 SceneGraph 查找 faceID 所属最近零件节点的所有子面 ID
    std::unordered_set<uint32_t> CollectSiblingFaces(uint32_t faceID) const;

    GLViewport* m_viewport = nullptr;
    ModelTreeWidget* m_tree = nullptr;
    PropertyPanel* m_propPanel = nullptr;
    QActionGroup* m_modeGroup = nullptr;
};