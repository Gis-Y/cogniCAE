#pragma once
#include "SceneNode.h"

// ─────────────────────────────────────────────────────────────────────────────
//  ISceneVisitor — implemented by GLRenderer to traverse the graph
// ─────────────────────────────────────────────────────────────────────────────
class MeshNode;
class AssemblyNode;

class ISceneVisitor {
public:
    virtual ~ISceneVisitor() = default;
    virtual void Visit(MeshNode&     node) = 0;
    virtual void Visit(AssemblyNode& node) = 0;
};

// ─────────────────────────────────────────────────────────────────────────────
//  AssemblyNode — internal node (part group, component, assembly level)
// ─────────────────────────────────────────────────────────────────────────────
class AssemblyNode : public SceneNode {
public:
    explicit AssemblyNode(const QString& name = {}) { m_name = name; }
    void Accept(ISceneVisitor& v) override {
        v.Visit(*this);
        for (auto& c : m_children) c->Accept(v);
    }
    // Optional: assembly-level metadata
    QString componentType;   // "Assembly" | "Component" | "Part"
};

// ─────────────────────────────────────────────────────────────────────────────
//  MeshNode — leaf node, references a face's GPU data by faceID
// ─────────────────────────────────────────────────────────────────────────────
class MeshNode : public SceneNode {
public:
    explicit MeshNode(int faceID, const QString& name = {}) : m_faceID(faceID) {
        m_name = name;
    }
    int  FaceID() const { return m_faceID; }
    void Accept(ISceneVisitor& v) override { v.Visit(*this); }

private:
    int m_faceID;
};
