#include "picking/LassoSelector.h"
#include "picking/PickingSystem.h"
#include "picking/SelectionManager.h"

LassoSelector::LassoSelector(QObject* parent) : QObject(parent) {}

void LassoSelector::Init(PickingSystem* ps, SelectionManager* sel) {
    m_ps = ps; m_sel = sel;
}
void LassoSelector::DragBegin(int x, int y) { m_start = { x,y }; m_current = { x,y }; m_active = true; }
void LassoSelector::DragMove(int x, int y) { m_current = { x,y }; }
void LassoSelector::DragEnd(bool addMode) {
    m_active = false;
    if (!m_ps) return;
    std::vector<uint32_t> ids;
    m_ps->QueryRegion(m_start.x(), m_start.y(), m_current.x(), m_current.y(), ids);
    if (m_sel) m_sel->SetSelectMulti(ids);
    emit SelectionCommitted(ids);
}
QRect LassoSelector::CurrentRect() const { return QRect(m_start, m_current).normalized(); }