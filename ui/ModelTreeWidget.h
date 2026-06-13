#pragma once
#include <QWidget>
#include <QTreeView>
#include <QStandardItemModel>
#include <QVBoxLayout>
#include <QLineEdit>
#include <unordered_map>
#include <unordered_set>
#include <cstdint>

class MeshDB;
class SceneGraph;
class AssemblyNode;
class MeshNode;

// ─────────────────────────────────────────────────────────────────────────────
//  ModelTreeWidget
//
//  左侧面板，展示 STEP 装配体层次结构。
//  双向联动：
//    • 3D click / 框选 → 树高亮 + 滚动
//    • 树单击  → 3D 单选
//    • 树双击  → 3D 聚焦
// ─────────────────────────────────────────────────────────────────────────────
class ModelTreeWidget : public QWidget {
    Q_OBJECT
public:
    explicit ModelTreeWidget(QWidget* parent = nullptr);
    ~ModelTreeWidget() override;

    // 主入口：从 SceneGraph + MeshDB 构建层次树
    void Populate(const SceneGraph& graph, const MeshDB& db);
    void Clear();

public slots:
    void OnFaceClicked(uint32_t faceID);
    void OnSelectionChanged(const std::unordered_set<uint32_t>& ids);

signals:
    void FaceSelectedInTree(uint32_t faceID);
    void FaceFocusRequested(uint32_t faceID);

private slots:
    void OnTreeClicked(const QModelIndex& idx);
    void OnTreeDoubleClicked(const QModelIndex& idx);
    void OnSearchTextChanged(const QString& text);
    void OnItemExpanded(const QModelIndex& idx);

private:
    // 递归建树辅助
    void BuildAssemblyItem(QStandardItem* parentItem,
        const AssemblyNode& node,
        const MeshDB& db);

    void BuildFaceItem(QStandardItem* parentItem,
        const MeshNode& node,
        const MeshDB& db);
    void EnsureFacesBuilt(QStandardItem* parentItem);

    QTreeView* m_view = nullptr;
    QStandardItemModel* m_model = nullptr;
    QLineEdit* m_search = nullptr;

    // faceID → 名称列 QModelIndex（用于快速定位）
    std::unordered_map<uint32_t, QModelIndex> m_idToIndex;
    std::unordered_map<QStandardItem*, const AssemblyNode*> m_lazyFaceNodes;
    const MeshDB* m_db = nullptr;

    static constexpr int FACE_ID_ROLE = Qt::UserRole + 1;  // int faceID
    static constexpr int NODE_TYPE_ROLE = Qt::UserRole + 2;  // "face" | "assembly"
    static constexpr int PLACEHOLDER_ROLE = Qt::UserRole + 3;
};
