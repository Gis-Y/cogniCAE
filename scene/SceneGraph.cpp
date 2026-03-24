#include "scene/SceneGraph.h"
#include "scene/ISceneVisitor.h"
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonArray>
#include <QJsonValue>
#include <QDebug>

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

    qDebug() << "[SceneGraph] Populated from JSON:"
        << m_faceNodes.size() << "faces";
}

// ─────────────────────────────────────────────────────────────────────────────
void SceneGraph::ParseNode(const void* qjsonobj,
    SceneNode* parent,
    const MeshDB& db)
{
    const QJsonObject& obj = *static_cast<const QJsonObject*>(qjsonobj);

    QString type = obj.value("type").toString();
    QString name = obj.value("name").toString();
    int     id = obj.value("id").toInt(0);

    if (type == "Face") {
        // 叶子节点：id == faceID
        const FaceData* fd = db.GetFace(id);
        QString displayName = name;
        if (fd && !fd->name.empty())
            displayName = QString::fromStdString(fd->name);
        if (displayName.isEmpty())
            displayName = QString("Face_%1").arg(id);

        auto node = std::make_shared<MeshNode>(id, displayName);
        m_faceNodes[id] = node;
        parent->AddChild(node);

    }
    else {
        // 中间节点：Shape / Component
        auto asmNode = std::make_shared<AssemblyNode>(name);

        if (auto* parentAsm = dynamic_cast<AssemblyNode*>(parent)) {
            asmNode->componentType =
                (parentAsm->componentType == "Assembly") ? "Component" : "Part";
        }
        else {
            asmNode->componentType = "Component";
        }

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
void SceneGraph::Clear() {
    if (m_root) m_root->RemoveAll();
    m_faceNodes.clear();
}

void SceneGraph::Traverse(ISceneVisitor& v) {
    if (m_root) m_root->Accept(v);
}