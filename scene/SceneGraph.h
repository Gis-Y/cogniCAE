#pragma once
#include "ISceneVisitor.h"
#include "model/MeshDB.h"
#include <memory>
#include <string>
#include <unordered_map>

class AssemblyNode;
class ModelIO;

// ─────────────────────────────────────────────────────────────────────────────
//  SceneGraph
//
//  从 ModelIO::GetJson() 返回的 JSON 字符串重建装配体层次。
//  JSON 格式（BaseIO::Node2Json 输出）：
//    { "name":"...", "type":"Shape"|"Face", "id":int,
//      "color":"#RRGGBB", "children":[...] }
//  type=="Face" 的节点 id 就是 MeshDB 里的 faceID。
// ─────────────────────────────────────────────────────────────────────────────
class SceneGraph {
public:
    SceneGraph();

    // 主入口：从 JSON 字符串 + MeshDB 建层次树
    void Populate(const std::string& json, const MeshDB& db);
    void Populate(ModelIO& io, const MeshDB& db);
    void Clear();

    AssemblyNode* Root() { return m_root.get(); }
    const AssemblyNode* Root() const {
        return m_root.get();
    }

    void Traverse(ISceneVisitor& v);

    const std::unordered_map<int, std::shared_ptr<SceneNode>>& FaceNodeMap() const {
        return m_faceNodes;
    }
    const std::vector<std::vector<int>>& FaceGroups() const { return m_groups; }

    // 装配体选取：返回与 faceID 同一直接父节点下的所有面 ID
    std::vector<int> GetSiblingFaces(int faceID) const;

    // 返回 faceID 所属的直接父节点名
    QString GetParentName(int faceID) const;

private:
    // 递归解析一个 JSON 对象，挂到 parent 下
    void ParseNode(const void* qjsonobj,   // QJsonObject* 避免 Qt 头污染
        SceneNode* parent,
        const MeshDB& db);
    void BuildModelTreeNode(void* treeNode,
        SceneNode* parent,
        const MeshDB& db);

    void BuildFaceGroupIndex();

private:

    std::shared_ptr<AssemblyNode>                        m_root;
    std::unordered_map<int, std::shared_ptr<SceneNode>>  m_faceNodes;
    std::vector<std::vector<int>>    m_groups;
    std::unordered_map<int, int>     m_faceToGroup;  // faceID → groupIndex
    std::unordered_map<int, QString> m_faceParent;   // faceID → 父节点名
};
