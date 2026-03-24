#include "picking/SelectionManager.h"

SelectionManager::SelectionManager(QObject* parent) : QObject(parent) {}

// ── 内部：清除 hover（不对外发信号，由调用方决定是否需要重绘）──────────────────
void SelectionManager::ClearHoverInternal() {
    if (m_hoverID != 0) {
        m_hoverID = 0;
        emit HoverChanged(0);
    }
}

// ── Hover ─────────────────────────────────────────────────────────────────────
void SelectionManager::SetHover(uint32_t id) {
    if (m_hoverID == id) return;
    m_hoverID = id;
    emit HoverChanged(id);
}

// ── Select ────────────────────────────────────────────────────────────────────
void SelectionManager::SetSelect(uint32_t id) {
    // 去重：相同选中状态不重复发信号
    if (m_selected.size() == 1 && m_primaryID == id && id != 0) return;
    if (m_selected.empty() && id == 0)                        return;

    m_selected.clear();
    m_primaryID = id;
    if (id != 0) m_selected.insert(id);

    // 选中后清 hover，防止 m_hoverID 卡在被选面上导致下次移入时不刷新
    ClearHoverInternal();

    emit SelectionChanged();
}

void SelectionManager::ToggleSelect(uint32_t id) {
    if (id == 0) return;
    if (m_selected.count(id)) {
        m_selected.erase(id);
        m_primaryID = m_selected.empty() ? 0u : *m_selected.begin();
    }
    else {
        m_selected.insert(id);
        m_primaryID = id;
    }
    ClearHoverInternal();
    emit SelectionChanged();
}

void SelectionManager::AddSelect(uint32_t id) {
    if (id == 0) return;
    m_selected.insert(id);
    m_primaryID = id;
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
    m_selected.clear();
    m_primaryID = 0;
    emit SelectionChanged();
}

bool SelectionManager::IsSelected(uint32_t id) const {
    return m_selected.count(id) > 0;
}