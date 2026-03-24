#pragma once
#include <QMatrix4x4>
#include <QString>
#include <vector>
#include <memory>

// ─────────────────────────────────────────────────────────────────────────────
//  SceneNode — base node in the scene graph tree
// ─────────────────────────────────────────────────────────────────────────────
class SceneNode {
public:
    virtual ~SceneNode() = default;

    const QString& Name()    const { return m_name; }
    void SetName(const QString& n) { m_name = n; }

    bool IsVisible()          const { return m_visible; }
    void SetVisible(bool v)         { m_visible = v; }

    bool IsDirty()            const { return m_dirty; }
    void MarkDirty()                { m_dirty = true; }
    void ClearDirty()               { m_dirty = false; }

    // Local transform
    const QMatrix4x4& LocalMatrix() const { return m_local; }
    void SetLocalMatrix(const QMatrix4x4& m) { m_local = m; MarkDirty(); }

    // Child management
    void AddChild(std::shared_ptr<SceneNode> child);
    void RemoveAll();
    const std::vector<std::shared_ptr<SceneNode>>& Children() const { return m_children; }

    // Visitor pattern
    virtual void Accept(class ISceneVisitor& v) = 0;

protected:
    QString  m_name;
    bool     m_visible = true;
    bool     m_dirty   = false;
    QMatrix4x4 m_local;
    std::vector<std::shared_ptr<SceneNode>> m_children;
};
