#include "picking/LassoSelector.h"
#include "picking/PickingSystem.h"
#include "picking/SelectionManager.h"
#include "render/PickingFBO.h"

LassoSelector::LassoSelector(QObject* parent) : QObject(parent) {}

void LassoSelector::Init(PickingSystem* ps, SelectionManager* sel,
    PickingFBO* edgeFBO) {
    m_ps = ps; m_sel = sel; m_edgeFBO = edgeFBO;
}

void LassoSelector::DragBegin(int x, int y) {
    m_start = { x, y }; m_current = { x, y }; m_active = true;
}
void LassoSelector::DragMove(int x, int y) { m_current = { x, y }; }

void LassoSelector::DragEnd(bool addMode) {
    m_active = false;
    if (!m_ps || !m_sel) return;

    auto mode = m_sel->GetMode();

    // MODE_NONE：框选无效
    if (mode == SelectionManager::MODE_NONE) return;

    // 边模式：从边 FBO 读取区域内的 compactID
    if (mode == SelectionManager::MODE_EDGE) {
        if (!m_edgeFBO) return;
        std::vector<uint32_t> raw;
        m_edgeFBO->ReadRegion(
            m_start.x(), m_start.y(),
            m_current.x(), m_current.y(), raw);

        std::vector<int> edgeIDs;
        edgeIDs.reserve(raw.size());
        for (uint32_t id : raw)
            if (id != 0) edgeIDs.push_back((int)id);

        if (addMode) {
            auto cur = m_sel->SelectedEdgeIDs();
            for (int id : edgeIDs) cur.insert(id);
            m_sel->SetEdgeSelectMulti(
                std::vector<int>(cur.begin(), cur.end()));
        }
        else {
            m_sel->SetEdgeSelectMulti(edgeIDs);
        }
        return;
    }

    // 面模式 / 装配体模式：从面 FBO 读取区域内的 faceID
    std::vector<uint32_t> ids;
    m_ps->QueryRegion(
        m_start.x(), m_start.y(),
        m_current.x(), m_current.y(), ids);

    if (addMode) {
        for (uint32_t id : ids) m_sel->AddSelect(id);
    }
    else {
        m_sel->SetSelectMulti(ids);
    }
    emit SelectionCommitted(ids);
}

QRect LassoSelector::CurrentRect() const {
    return QRect(m_start, m_current).normalized();
}