#include "scene/SceneGraph.h"
#include "scene/ISceneVisitor.h"
#include "model/ModelIO/ModelIO.h"
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonArray>
#include <QJsonValue>
#include <QDebug>

namespace {
bool IsInternalXcafName(const QString& name) {
    return name.startsWith("=>[")
        || (name.startsWith("[") && name.endsWith("]") && name.contains(':'));
}

QString FromUtf8(const std::string& text) {
    return QString::fromUtf8(text.c_str());
}
}

SceneGraph::SceneGraph() {
    m_root = std::make_shared<AssemblyNode>("Scene Root");
}

// ─────────────────────────────────────────────────────────────────────────────
void SceneGraph::Populate(const std::string& json, const MeshDB& db) {
    Clear();
    m_root = std::make_shared<AssemblyNode>("Model");
    m_root->componentType = "Assembly";

    if (json.empty()) {
        qWarning() << "[SceneGraph] empty JSON, fallback to flat list";
        for (int fid : db.FaceIDs()) {
            const FaceData* fd = db.GetFace(fid);
            if (!fd) continue;
            QString name = fd->name.empty()
                ? QString("Face_%1").arg(fid)
                : QString::fromStdString(fd->name);
            auto node = std::make_shared<MeshNode>(fid, name);
            m_faceNodes[fid] = node;
            m_root->AddChild(node);
        }
        BuildFaceGroupIndex();
        return;
    }

    QJsonParseError err;
    QJsonDocument doc = QJsonDocument::fromJson(
        QByteArray::fromStdString(json), &err);

    if (doc.isNull() || !doc.isObject()) {
        qWarning() << "[SceneGraph] JSON parse error:" << err.errorString();
        return;
    }

    QJsonObject root = doc.object();
    QString rootName = root.value("name").toString("Model");
    m_root->SetName(rootName);

    QJsonArray children = root.value("children").toArray();
    for (const QJsonValue& child : children) {
        if (child.isObject()) {
            QJsonObject obj = child.toObject();
            ParseNode(&obj, m_root.get(), db);
        }
    }

    BuildFaceGroupIndex();
    qDebug() << "[SceneGraph] Populated from JSON:"
        << m_faceNodes.size() << "faces";
}

// ─────────────────────────────────────────────────────────────────────────────
void SceneGraph::Populate(ModelIO& io, const MeshDB& db) {
    Clear();
    m_root = std::make_shared<AssemblyNode>("Model");
    m_root->componentType = "Assembly";

    CTree& tree = io.GetTreeRef();
    TreeLabel* rootLabel = tree.get();
    if (rootLabel) {
        QString rootName = FromUtf8(rootLabel->Name);
        if (IsInternalXcafName(rootName) || rootName.isEmpty()) {
            rootName = "Model";
        }
        m_root->SetName(rootName);

        for (CTree::iterator it = tree.begin(); it != tree.end(); ++it) {
            BuildModelTreeNode(it.node(), m_root.get(), db);
        }
    }

    BuildFaceGroupIndex();
    qDebug() << "[SceneGraph] Populated from ModelIO tree:"
        << m_faceNodes.size() << "faces";
}

void SceneGraph::ParseNode(const void* qjsonobj,
    SceneNode* parent,
    const MeshDB& db)
{
    const QJsonObject& obj = *static_cast<const QJsonObject*>(qjsonobj);

    QString type = obj.value("type").toString();
    QString name = obj.value("name").toString();
    int     id = obj.value("id").toInt(0);
    if (IsInternalXcafName(name)) {
        name.clear();
    }

    if (type == "Face") {
        // 叶子节点：id == faceID
        const FaceData* fd = db.GetFace(id);
        QString displayName = name;
        if (fd && !fd->name.empty() && fd->name != "NoName")
            displayName = QString::fromStdString(fd->name);
        if (displayName.isEmpty())
            displayName = QString("Face_%1").arg(id);

        auto node = std::make_shared<MeshNode>(id, displayName);
        m_faceNodes[id] = node;
        parent->AddChild(node);

    }
    else {
        // 中间节点：Shape / Component
        auto asmNode = std::make_shared<AssemblyNode>();

        if (auto* parentAsm = dynamic_cast<AssemblyNode*>(parent)) {
            asmNode->componentType =
                (parentAsm->componentType == "Assembly") ? "Component" : "Part";
        }
        else {
            asmNode->componentType = "Component";
        }

        if (name.isEmpty()) {
            name = QString("%1_%2").arg(asmNode->componentType).arg(id);
        }
        asmNode->SetName(name);

        parent->AddChild(asmNode);

        QJsonArray children = obj.value("children").toArray();
        for (const QJsonValue& child : children) {
            if (child.isObject()) {
                QJsonObject childObj = child.toObject();
                ParseNode(&childObj, asmNode.get(), db);
            }
        }
    }
}

// ─────────────────────────────────────────────────────────────────────────────
void SceneGraph::BuildModelTreeNode(void* treeNode,
    SceneNode* parent,
    const MeshDB& db)
{
    CTree* node = static_cast<CTree*>(treeNode);
    if (!node || !node->get()) {
        return;
    }

    TreeLabel* label = node->get();
    const int id = label->id;

    if (label->NodeType == TreeFace) {
        const FaceData* fd = db.GetFace(id);
        QString displayName = FromUtf8(label->GetJsonName());
        if (fd && !fd->name.empty() && fd->name != "NoName") {
            displayName = FromUtf8(fd->name);
        }
        if (IsInternalXcafName(displayName) || displayName.isEmpty()) {
            displayName = QString("Face_%1").arg(id);
        }

        auto meshNode = std::make_shared<MeshNode>(id, displayName);
        m_faceNodes[id] = meshNode;
        parent->AddChild(meshNode);
        return;
    }

    auto asmNode = std::make_shared<AssemblyNode>();
    if (auto* parentAsm = dynamic_cast<AssemblyNode*>(parent)) {
        asmNode->componentType =
            (parentAsm->componentType == "Assembly") ? "Component" : "Part";
    }
    else {
        asmNode->componentType = "Component";
    }

    QString name = FromUtf8(label->Name);
    if (IsInternalXcafName(name)) {
        name.clear();
    }
    if (name.isEmpty()) {
        name = QString("%1_%2").arg(asmNode->componentType).arg(id);
    }
    asmNode->SetName(name);
    parent->AddChild(asmNode);

    for (CTree::iterator it = node->begin(); it != node->end(); ++it) {
        BuildModelTreeNode(it.node(), asmNode.get(), db);
    }
}

void SceneGraph::Clear() {
    if (m_root) m_root->RemoveAll();
    m_faceNodes.clear();
    m_groups.clear();
    m_faceToGroup.clear();
    m_faceParent.clear();
}

void SceneGraph::Traverse(ISceneVisitor& v) {
    if (m_root) m_root->Accept(v);
}

// SceneGraph.cpp — BuildFaceGroupIndex()
void SceneGraph::BuildFaceGroupIndex() {
    m_groups.clear();
    m_faceToGroup.clear();
    m_faceParent.clear();

    std::function<void(const SceneNode*)> collect =
        [&](const SceneNode* node) {
        const auto* asm_ = dynamic_cast<const AssemblyNode*>(node);
        if (!asm_) return;

        // 收集直接子 MeshNode
        std::vector<int> group;
        for (const auto& child : asm_->Children()) {
            if (const auto* mn = dynamic_cast<const MeshNode*>(child.get())) {
                group.push_back(mn->FaceID());
                m_faceParent[mn->FaceID()] = asm_->Name();
            }
        }

        if (!group.empty()) {
            int groupIdx = (int)m_groups.size();
            m_groups.push_back(std::move(group));
            // 每个 faceID 只存一个 int（组下标）
            for (int fid : m_groups[groupIdx])
                m_faceToGroup[fid] = groupIdx;
        }

        for (const auto& child : asm_->Children())
            if (dynamic_cast<const AssemblyNode*>(child.get()))
                collect(child.get());
        };

    collect(m_root.get());
}

std::vector<int> SceneGraph::GetSiblingFaces(int faceID) const {
    static const std::vector<int> s_empty;
    auto it = m_faceToGroup.find(faceID);
    if (it == m_faceToGroup.end()) return s_empty;
    return m_groups[it->second];
}

QString SceneGraph::GetParentName(int faceID) const {
    auto it = m_faceParent.find(faceID);
    return (it != m_faceParent.end()) ? it->second : QString();
}
