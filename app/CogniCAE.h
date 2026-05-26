#pragma once
#include <QMainWindow>
#include <QPixmap>
#include <QDir>
#include <cstdint>
#include <unordered_set>
#include "ui/DxfCanvas.h"   // 或前置声明

class GLViewport;
class ModelTreeWidget;
class PropertyPanel;
class QDockWidget;
class QActionGroup;
class QStackedWidget;
class QLabel;
class QScrollArea;
class SceneGraph;
class CadInferenceClient;
class ValveDesignWidget;

class CogniCAE : public QMainWindow {
    Q_OBJECT
public:
    explicit CogniCAE(QWidget* parent = nullptr);
    ~CogniCAE() override = default;

protected:
    bool eventFilter(QObject* obj, QEvent* e) override;

private slots:
    // ── 模型导入 ────────────────────────────────────────────────────────────
    void OnImportStep();

    // ── 视口事件 ────────────────────────────────────────────────────────────
    void OnFaceClicked(uint32_t faceID);
    void OnFaceHovered(uint32_t faceID);
    void OnEdgeClicked(int compactID);
    void OnEdgeHovered(int compactID);
    void OnFocusRequested(uint32_t faceID);
    void OnAssemblyFaceClicked(uint32_t faceID);

    // ── AI 推理 ─────────────────────────────────────────────────────────────
    void OnSetInferFolder();                                           // 设置输出文件夹
    void OnSelectImage();                                              // 选图片（不推理）
    void OnStartInfer();                                               // 开始推理
    void OnStepReady(const QString& taskId, const QByteArray& data);  // 推理完成
    void OnInferError(const QString& taskId, const QString& msg);     // 推理失败

    // ── 钣金展开 ────────────────────────────────────────────────────────────
    void OnSetFlattenDir();   // 设置展开输出目录
    void OnFlattenSheet();    // 执行展开
    void OnOpenDxf();          // ← 新增


    void OnOpenValveDesign();
    void LoadDxfIntoCanvas(const QString& path);

private:
    void SetupMenus();
    void SetupDocks();
    void SetupModeToolBar();
    void LoadStepFile(const QString& path);
    void ShowImage(const QString& imagePath);

    // 从 SceneGraph 查找 faceID 所属最近零件节点的所有子面 ID
    std::unordered_set<uint32_t> CollectSiblingFaces(uint32_t faceID) const;

    // ── 中央区域：3D 视口 / 图片切换 ────────────────────────────────────────
    QStackedWidget* m_stack = nullptr;   // index 0=3D  index 1=图片
    GLViewport* m_viewport = nullptr;
    QLabel* m_imgLabel = nullptr;   // 图片显示
    QScrollArea* m_imgScroll = nullptr;   // 图片滚动区

    // ── 侧边面板 ────────────────────────────────────────────────────────────
    ModelTreeWidget* m_tree = nullptr;
    PropertyPanel* m_propPanel = nullptr;
    QDockWidget* m_valveDock = nullptr;
    ValveDesignWidget* m_valveDesignWidget = nullptr;

    // ── 工具栏 Action 组 ────────────────────────────────────────────────────
    QActionGroup* m_modeGroup = nullptr;

    // 视图切换
    QAction* m_actShow3D = nullptr;
    QAction* m_actShowImg = nullptr;

    // 推理
    QAction* m_actStartInfer = nullptr;
    QAction* m_inferImageAct = nullptr;   // 菜单入口

    // 钣金展开
    QAction* m_flattenAct = nullptr;
    QAction* m_valveDesignAct = nullptr;

    // ── 图片缩放状态 ─────────────────────────────────────────────────────────
    QPixmap  m_currentPixmap;
    double   m_imgScale = 1.0;

    // ── 数据 ────────────────────────────────────────────────────────────────
    CadInferenceClient* m_inferClient = nullptr;
    QString             m_outputDir;           // 推理输出文件夹
    QString             m_pendingImagePath;    // 当前推理图片路径

    QString             m_flattenDir;          // 钣金展开输出目录
    QString             m_currentStepPath;     // 当前导入的 STEP 路径

    // 成员
    DxfCanvas* m_dxfCanvas = nullptr;   // 新增
    QAction* m_actShowDxf = nullptr;   // 新增
};
