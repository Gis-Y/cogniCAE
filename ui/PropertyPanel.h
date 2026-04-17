#pragma once
#include <QWidget>
#include <QLabel>
#include <QFormLayout>
#include <cstdint>

class MeshDB;

class PropertyPanel : public QWidget {
    Q_OBJECT
public:
    explicit PropertyPanel(QWidget* parent = nullptr);

public slots:
    void ShowFace(uint32_t faceID, const MeshDB* db);
    void ShowEdge(int compactID, const MeshDB* db);   // ← 新增
    void Clear();

private:
    QWidget* m_faceGroup = nullptr;   // 面属性组
    QWidget* m_edgeGroup = nullptr;   // 边属性组

    // 面属性
    QLabel* m_lblID = nullptr;
    QLabel* m_lblName = nullptr;
    QLabel* m_lblTris = nullptr;
    QLabel* m_lblVerts = nullptr;
    QLabel* m_lblColor = nullptr;
    QLabel* m_lblBounds = nullptr;

    // 边属性（新增）
    QLabel* m_lblEdgeID = nullptr;
    QLabel* m_lblEdgeType = nullptr;
    QLabel* m_lblEdgeSegs = nullptr;
    QLabel* m_lblEdgeLen = nullptr;
};