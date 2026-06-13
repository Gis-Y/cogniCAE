#include "ui/ModelTreeWidget.h"
#include "model/MeshDB.h"
#include "scene/SceneGraph.h"
#include "scene/ISceneVisitor.h"
#include <QColor>
#include <QFont>
#include <QHeaderView>
#include <QIcon>
#include <QItemSelectionModel>
#include <QPixmap>

ModelTreeWidget::ModelTreeWidget(QWidget* parent) : QWidget(parent) {
    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(0);

    m_search = new QLineEdit(this);
    m_search->setPlaceholderText("Search...");
    m_search->setClearButtonEnabled(true);
    m_search->setContentsMargins(4, 4, 4, 4);
    layout->addWidget(m_search);

    m_view = new QTreeView(this);
    m_model = new QStandardItemModel(this);
    m_model->setHorizontalHeaderLabels({ "Name", "Type", "ID" });

    m_view->setModel(m_model);
    m_view->setSelectionMode(QAbstractItemView::ExtendedSelection);
    m_view->setUniformRowHeights(true);
    m_view->setAnimated(false);
    m_view->header()->setStretchLastSection(false);
    m_view->header()->setSectionResizeMode(0, QHeaderView::Stretch);
    m_view->header()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
    m_view->header()->setSectionResizeMode(2, QHeaderView::ResizeToContents);

    layout->addWidget(m_view);

    connect(m_view, &QTreeView::clicked,
        this, &ModelTreeWidget::OnTreeClicked);
    connect(m_view, &QTreeView::doubleClicked,
        this, &ModelTreeWidget::OnTreeDoubleClicked);
    connect(m_view, &QTreeView::expanded,
        this, &ModelTreeWidget::OnItemExpanded);
    connect(m_search, &QLineEdit::textChanged,
        this, &ModelTreeWidget::OnSearchTextChanged);
}

ModelTreeWidget::~ModelTreeWidget()
{
    if (m_search) {
        m_search->setClearButtonEnabled(false);
    }
    qDebug() << "~ModelTreeWidget";
}

void ModelTreeWidget::Populate(const SceneGraph& graph, const MeshDB& db) {
    Clear();
    m_db = &db;

    const AssemblyNode* root = graph.Root();
    if (!root) return;

    auto* rootName = new QStandardItem(root->Name());
    rootName->setEditable(false);
    rootName->setData("assembly", NODE_TYPE_ROLE);
    rootName->setData(0, FACE_ID_ROLE);
    QFont f = rootName->font();
    f.setBold(true);
    rootName->setFont(f);

    auto* rootType = new QStandardItem("Assembly");
    rootType->setEditable(false);
    auto* rootID = new QStandardItem("");
    rootID->setEditable(false);

    m_model->invisibleRootItem()->appendRow({ rootName, rootType, rootID });

    for (const auto& child : root->Children()) {
        if (auto* asmChild = dynamic_cast<AssemblyNode*>(child.get())) {
            BuildAssemblyItem(rootName, *asmChild, db);
        }
        else if (auto* meshChild = dynamic_cast<MeshNode*>(child.get())) {
            BuildFaceItem(rootName, *meshChild, db);
        }
    }

    m_view->expandToDepth(1);
    m_view->resizeColumnToContents(1);
    m_view->resizeColumnToContents(2);
}

void ModelTreeWidget::BuildAssemblyItem(QStandardItem* parentItem,
    const AssemblyNode& node,
    const MeshDB& db) {
    auto* nameItem = new QStandardItem(node.Name());
    nameItem->setEditable(false);
    nameItem->setData("assembly", NODE_TYPE_ROLE);
    nameItem->setData(0, FACE_ID_ROLE);

    QFont f = nameItem->font();
    f.setBold(true);
    nameItem->setFont(f);
    nameItem->setForeground(QColor(30, 80, 160));

    QString typeStr = node.componentType.isEmpty() ? "Component" : node.componentType;
    auto* typeItem = new QStandardItem(typeStr);
    typeItem->setEditable(false);
    auto* idItem = new QStandardItem("");
    idItem->setEditable(false);

    parentItem->appendRow({ nameItem, typeItem, idItem });

    bool hasDirectFaces = false;
    for (const auto& child : node.Children()) {
        if (auto* asmChild = dynamic_cast<AssemblyNode*>(child.get())) {
            BuildAssemblyItem(nameItem, *asmChild, db);
        }
        else if (dynamic_cast<MeshNode*>(child.get())) {
            hasDirectFaces = true;
        }
    }

    if (hasDirectFaces) {
        auto* placeholderName = new QStandardItem("");
        placeholderName->setEditable(false);
        placeholderName->setData(true, PLACEHOLDER_ROLE);
        placeholderName->setData("placeholder", NODE_TYPE_ROLE);
        auto* placeholderType = new QStandardItem("");
        placeholderType->setEditable(false);
        auto* placeholderID = new QStandardItem("");
        placeholderID->setEditable(false);
        nameItem->appendRow({ placeholderName, placeholderType, placeholderID });
        m_lazyFaceNodes[nameItem] = &node;
    }
}

void ModelTreeWidget::BuildFaceItem(QStandardItem* parentItem,
    const MeshNode& node,
    const MeshDB& db) {
    int fid = node.FaceID();
    const FaceData* fd = db.GetFace(fid);

    QString displayName = node.Name().isEmpty()
        ? QString("Face_%1").arg(fid)
        : node.Name();

    auto* nameItem = new QStandardItem(displayName);
    nameItem->setEditable(false);
    nameItem->setData(fid, FACE_ID_ROLE);
    nameItem->setData("face", NODE_TYPE_ROLE);

    if (fd) {
        QColor col(int(fd->color[0] * 255),
            int(fd->color[1] * 255),
            int(fd->color[2] * 255));
        QPixmap px(12, 12);
        px.fill(col);
        nameItem->setIcon(QIcon(px));
    }
    nameItem->setForeground(QColor(50, 50, 50));

    auto* typeItem = new QStandardItem("Face");
    typeItem->setEditable(false);

    auto* idItem = new QStandardItem(QString::number(fid));
    idItem->setEditable(false);
    idItem->setForeground(QColor(120, 120, 120));

    parentItem->appendRow({ nameItem, typeItem, idItem });
    m_idToIndex[static_cast<uint32_t>(fid)] = nameItem->index();
}

void ModelTreeWidget::EnsureFacesBuilt(QStandardItem* parentItem) {
    if (!parentItem || !m_db) return;
    auto lazyIt = m_lazyFaceNodes.find(parentItem);
    if (lazyIt == m_lazyFaceNodes.end()) return;

    const AssemblyNode* node = lazyIt->second;
    m_lazyFaceNodes.erase(lazyIt);

    for (int row = parentItem->rowCount() - 1; row >= 0; --row) {
        QStandardItem* child = parentItem->child(row, 0);
        if (child && child->data(PLACEHOLDER_ROLE).toBool()) {
            parentItem->removeRow(row);
        }
    }

    for (const auto& child : node->Children()) {
        if (auto* meshChild = dynamic_cast<MeshNode*>(child.get())) {
            BuildFaceItem(parentItem, *meshChild, *m_db);
        }
    }
}

void ModelTreeWidget::Clear() {
    m_model->clear();
    m_model->setHorizontalHeaderLabels({ "Name", "Type", "ID" });
    m_idToIndex.clear();
    m_lazyFaceNodes.clear();
    m_db = nullptr;
}

void ModelTreeWidget::OnFaceClicked(uint32_t faceID) {
    if (faceID == 0) {
        m_view->clearSelection();
        return;
    }
    auto it = m_idToIndex.find(faceID);
    if (it == m_idToIndex.end()) return;

    QModelIndex parent = it->second.parent();
    if (parent.isValid() && !m_view->isExpanded(parent)) return;

    m_view->blockSignals(true);
    m_view->setCurrentIndex(it->second);
    m_view->scrollTo(it->second, QAbstractItemView::PositionAtCenter);
    m_view->blockSignals(false);
}

void ModelTreeWidget::OnSelectionChanged(
    const std::unordered_set<uint32_t>& ids)
{
    m_view->blockSignals(true);
    m_view->clearSelection();
    QModelIndex first;

    for (uint32_t id : ids) {
        auto it = m_idToIndex.find(id);
        if (it == m_idToIndex.end()) continue;

        QModelIndex parent = it->second.parent();
        if (parent.isValid() && !m_view->isExpanded(parent)) continue;

        m_view->selectionModel()->select(
            it->second,
            QItemSelectionModel::Select | QItemSelectionModel::Rows);
        if (!first.isValid()) first = it->second;
    }

    if (first.isValid()) {
        m_view->scrollTo(first, QAbstractItemView::PositionAtCenter);
    }
    m_view->blockSignals(false);
}

void ModelTreeWidget::OnTreeClicked(const QModelIndex& idx) {
    QModelIndex nameIdx = m_model->index(idx.row(), 0, idx.parent());
    QString nodeType = m_model->data(nameIdx, NODE_TYPE_ROLE).toString();
    if (nodeType != "face") return;
    int fid = m_model->data(nameIdx, FACE_ID_ROLE).toInt();
    if (fid > 0) emit FaceSelectedInTree(static_cast<uint32_t>(fid));
}

void ModelTreeWidget::OnTreeDoubleClicked(const QModelIndex& idx) {
    QModelIndex nameIdx = m_model->index(idx.row(), 0, idx.parent());
    QString nodeType = m_model->data(nameIdx, NODE_TYPE_ROLE).toString();
    if (nodeType != "face") return;
    int fid = m_model->data(nameIdx, FACE_ID_ROLE).toInt();
    if (fid > 0) emit FaceFocusRequested(static_cast<uint32_t>(fid));
}

void ModelTreeWidget::OnItemExpanded(const QModelIndex& idx) {
    QModelIndex nameIdx = m_model->index(idx.row(), 0, idx.parent());
    EnsureFacesBuilt(m_model->itemFromIndex(nameIdx));
}

void ModelTreeWidget::OnSearchTextChanged(const QString& text) {
    if (text.isEmpty()) {
        m_view->collapseAll();
        m_view->expandToDepth(1);
        return;
    }

    m_view->expandAll();

    for (auto& [fid, idx] : m_idToIndex) {
        QString name = m_model->data(idx, Qt::DisplayRole).toString();
        if (name.contains(text, Qt::CaseInsensitive)) {
            m_view->scrollTo(idx, QAbstractItemView::PositionAtCenter);
            break;
        }
    }
}
