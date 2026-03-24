#pragma once
#include <QObject>
#include <unordered_set>
#include <vector>
#include <cstdint>

class SelectionManager : public QObject {
    Q_OBJECT
public:
    explicit SelectionManager(QObject* parent = nullptr);

    // ── Hover ─────────────────────────────────────────────────────────────────
    void     SetHover(uint32_t faceID);        // 0 = clear
    uint32_t HoverID()  const { return m_hoverID; }

    // ── Select ────────────────────────────────────────────────────────────────
    void SetSelect(uint32_t faceID);        // 单选（清除旧选）
    void ToggleSelect(uint32_t faceID);        // Ctrl+click
    void AddSelect(uint32_t faceID);
    void SetSelectMulti(const std::vector<uint32_t>& ids);
    void ClearSelection();

    bool     IsSelected(uint32_t faceID) const;
    uint32_t PrimarySelectID() const { return m_primaryID; }
    const std::unordered_set<uint32_t>& SelectedIDs() const { return m_selected; }
    bool HasSelection() const { return !m_selected.empty(); }

signals:
    void HoverChanged(uint32_t newID);
    void SelectionChanged();

private:
    void ClearHoverInternal();   // 内部清 hover，选中/取消选中时调用

    uint32_t                     m_hoverID = 0;
    uint32_t                     m_primaryID = 0;
    std::unordered_set<uint32_t> m_selected;
};