#include "scene/SceneNode.h"

void SceneNode::AddChild(std::shared_ptr<SceneNode> child) {
    m_children.push_back(std::move(child));
    MarkDirty();
}
void SceneNode::RemoveAll() {
    m_children.clear();
    MarkDirty();
}