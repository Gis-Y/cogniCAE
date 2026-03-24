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
    void Clear();

private:
    QLabel* m_lblID       = nullptr;
    QLabel* m_lblName     = nullptr;
    QLabel* m_lblTris     = nullptr;
    QLabel* m_lblVerts    = nullptr;
    QLabel* m_lblColor    = nullptr;
    QLabel* m_lblBounds   = nullptr;
};
