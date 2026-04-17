#pragma once
#include <QObject>
#include <unordered_set>
#include <vector>
#include <cstdint>

class SelectionManager : public QObject {
    Q_OBJECT
public:

    enum SelectMode { MODE_NONE = -1, MODE_FACE = 0, MODE_EDGE, MODE_ASSEMBLY };

    explicit SelectionManager(QObject* parent = nullptr);

    // ── 模式 ──────────────────────────────────────────────────────────────────
    SelectMode  GetMode() const { return m_mode; }
    void        SetMode(SelectMode m);

    // ── 面 Hover / Select ─────────────────────────────────────────────────────
    void     SetHover(uint32_t faceID);
    uint32_t HoverID() const { return m_hoverID; }

    void SetSelect(uint32_t faceID);
    void ToggleSelect(uint32_t faceID);
    void AddSelect(uint32_t faceID);
    void SetSelectMulti(const std::vector<uint32_t>& ids);
    void ClearSelection();

    bool     IsSelected(uint32_t faceID) const;
    uint32_t PrimarySelectID() const { return m_primaryID; }
    const std::unordered_set<uint32_t>& SelectedIDs() const { return m_selected; }
    bool HasSelection() const { return !m_selected.empty(); }

    // ── 边 Hover / Select ─────────────────────────────────────────────────────
    void SetEdgeHover(int compactID);   // 0 = clear
    int  EdgeHoverID()  const { return m_edgeHoverID; }

    void SetEdgeSelect(int compactID);
    void ToggleEdgeSelect(int compactID);
    void SetEdgeSelectMulti(const std::vector<int>& ids);
    void ClearEdgeSelection();

    bool IsEdgeSelected(int compactID) const;
    const std::unordered_set<int>& SelectedEdgeIDs() const { return m_selectedEdges; }
    bool HasEdgeSelection() const { return !m_selectedEdges.empty(); }

signals:
    void HoverChanged(uint32_t newID);
    void SelectionChanged();
    void EdgeHoverChanged(int compactID);
    void EdgeSelectionChanged();
    void ModeChanged(SelectMode m);

private:
    void ClearHoverInternal();
    void ClearEdgeHoverInternal();

    SelectMode m_mode = MODE_NONE;

    // 面
    uint32_t                     m_hoverID = 0;
    uint32_t                     m_primaryID = 0;
    std::unordered_set<uint32_t> m_selected;

    // 边
    int                          m_edgeHoverID = 0;
    std::unordered_set<int>      m_selectedEdges;
};