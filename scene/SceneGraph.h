#pragma once
#include "ISceneVisitor.h"
#include "model/MeshDB.h"
#include <memory>
#include <string>
#include <unordered_map>

class AssemblyNode;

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
    void Clear();

    AssemblyNode* Root() { return m_root.get(); }
    const AssemblyNode* Root() const {
        return m_root.get();
    }

    void Traverse(ISceneVisitor& v);

    const std::unordered_map<int, std::shared_ptr<SceneNode>>& FaceNodeMap() const {
        return m_faceNodes;
    }

private:
    // 递归解析一个 JSON 对象，挂到 parent 下
    void ParseNode(const void* qjsonobj,   // QJsonObject* 避免 Qt 头污染
        SceneNode* parent,
        const MeshDB& db);

    std::shared_ptr<AssemblyNode>                        m_root;
    std::unordered_map<int, std::shared_ptr<SceneNode>>  m_faceNodes;
};