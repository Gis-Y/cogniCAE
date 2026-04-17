#pragma once
#include <QObject>
#include <QPoint>
#include <QRect>
#include <vector>
#include <cstdint>

class PickingSystem;
class PickingFBO;       // 边框选
class SelectionManager;

class LassoSelector : public QObject {
    Q_OBJECT
public:
    explicit LassoSelector(QObject* parent = nullptr);

    void Init(PickingSystem* ps, SelectionManager* sel,
        PickingFBO* edgeFBO = nullptr);   // ← 新增 edgeFBO 参数

    void  DragBegin(int x, int y);
    void  DragMove(int x, int y);
    void  DragEnd(bool addMode);

    bool  IsActive()    const { return m_active; }
    QRect CurrentRect() const;

signals:
    void SelectionCommitted(const std::vector<uint32_t>& ids);

private:
    PickingSystem* m_ps = nullptr;
    SelectionManager* m_sel = nullptr;
    PickingFBO* m_edgeFBO = nullptr;   // ← 新增
    bool   m_active = false;
    QPoint m_start;
    QPoint m_current;
};