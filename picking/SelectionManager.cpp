#include "picking/SelectionManager.h"

SelectionManager::SelectionManager(QObject* parent) : QObject(parent) {}

void SelectionManager::SetMode(SelectMode m) {
    if (m_mode == m) return;
    m_mode = m;
    emit ModeChanged(m);
}

// ─────────────────────────────────────────────────────────────────────────────
//  面
// ─────────────────────────────────────────────────────────────────────────────
void SelectionManager::ClearHoverInternal() {
    if (m_hoverID != 0) { m_hoverID = 0; emit HoverChanged(0); }
}
void SelectionManager::SetHover(uint32_t id) {
    if (m_hoverID == id) return;
    m_hoverID = id;
    emit HoverChanged(id);
}
void SelectionManager::SetSelect(uint32_t id) {
    if (m_selected.size() == 1 && m_primaryID == id && id != 0) return;
    if (m_selected.empty() && id == 0) return;
    m_selected.clear();
    m_primaryID = id;
    if (id != 0) m_selected.insert(id);
    ClearHoverInternal();
    emit SelectionChanged();
}
void SelectionManager::ToggleSelect(uint32_t id) {
    if (id == 0) return;
    if (m_selected.count(id)) { m_selected.erase(id); m_primaryID = m_selected.empty() ? 0u : *m_selected.begin(); }
    else { m_selected.insert(id); m_primaryID = id; }
    ClearHoverInternal();
    emit SelectionChanged();
}
void SelectionManager::AddSelect(uint32_t id) {
    if (id == 0) return;
    m_selected.insert(id); m_primaryID = id;
    ClearHoverInternal();
    emit SelectionChanged();
}
void SelectionManager::SetSelectMulti(const std::vector<uint32_t>& ids) {
    m_selected.clear();
    for (auto id : ids) if (id != 0) m_selected.insert(id);
    m_primaryID = m_selected.empty() ? 0u : *m_selected.begin();
    ClearHoverInternal();
    emit SelectionChanged();
}
void SelectionManager::ClearSelection() {
    if (m_selected.empty() && m_primaryID == 0) return;
    m_selected.clear(); m_primaryID = 0;
    emit SelectionChanged();
}
bool SelectionManager::IsSelected(uint32_t id) const { return m_selected.count(id) > 0; }

// ─────────────────────────────────────────────────────────────────────────────
//  边
// ─────────────────────────────────────────────────────────────────────────────
void SelectionManager::ClearEdgeHoverInternal() {
    if (m_edgeHoverID != 0) { m_edgeHoverID = 0; emit EdgeHoverChanged(0); }
}
void SelectionManager::SetEdgeHover(int id) {
    if (m_edgeHoverID == id) return;
    m_edgeHoverID = id;
    emit EdgeHoverChanged(id);
}
void SelectionManager::SetEdgeSelect(int id) {
    m_selectedEdges.clear();
    if (id != 0) m_selectedEdges.insert(id);
    ClearEdgeHoverInternal();
    emit EdgeSelectionChanged();
}
void SelectionManager::ToggleEdgeSelect(int id) {
    if (id == 0) return;
    if (m_selectedEdges.count(id)) m_selectedEdges.erase(id);
    else                           m_selectedEdges.insert(id);
    ClearEdgeHoverInternal();
    emit EdgeSelectionChanged();
}
void SelectionManager::SetEdgeSelectMulti(const std::vector<int>& ids) {
    m_selectedEdges.clear();
    for (auto id : ids) if (id != 0) m_selectedEdges.insert(id);
    ClearEdgeHoverInternal();
    emit EdgeSelectionChanged();
}
void SelectionManager::ClearEdgeSelection() {
    if (m_selectedEdges.empty()) return;
    m_selectedEdges.clear();
    emit EdgeSelectionChanged();
}
bool SelectionManager::IsEdgeSelected(int id) const { return m_selectedEdges.count(id) > 0; }