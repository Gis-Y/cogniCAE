#include "ui/PropertyPanel.h"
#include "model/MeshDB.h"

PropertyPanel::PropertyPanel(QWidget* parent) : QWidget(parent) {
    auto* form = new QFormLayout(this);
    form->setContentsMargins(8, 8, 8, 8);
    form->setSpacing(6);

    auto make = [&](const QString& label) -> QLabel* {
        auto* lbl = new QLabel("—", this);
        lbl->setWordWrap(true);
        form->addRow(label, lbl);
        return lbl;
        };

    m_lblID = make("Face ID:");
    m_lblName = make("Name:");
    m_lblTris = make("Triangles:");
    m_lblVerts = make("Vertices:");
    m_lblColor = make("Color:");
    m_lblBounds = make("Bounds:");
}

void PropertyPanel::ShowFace(uint32_t faceID, const MeshDB* db) {
    if (!db || faceID == 0) { Clear(); return; }
    const FaceData* fd = db->GetFace(static_cast<int>(faceID));
    if (!fd) { Clear(); return; }

    m_lblID->setText(QString::number(faceID));
    m_lblName->setText(fd->name.empty()
        ? QString("Face_%1").arg(faceID)
        : QString::fromStdString(fd->name));
    m_lblTris->setText(QString::number(fd->indices.size() / 3));
    m_lblVerts->setText(QString::number(fd->positions.size() / 3));

    m_lblColor->setText(QString("R:%1  G:%2  B:%3")
        .arg(int(fd->color[0] * 255))
        .arg(int(fd->color[1] * 255))
        .arg(int(fd->color[2] * 255)));

    m_lblBounds->setText(
        QString("[%1, %2, %3]\n[%4, %5, %6]")
        .arg(fd->bmin[0], 0, 'f', 3).arg(fd->bmin[1], 0, 'f', 3).arg(fd->bmin[2], 0, 'f', 3)
        .arg(fd->bmax[0], 0, 'f', 3).arg(fd->bmax[1], 0, 'f', 3).arg(fd->bmax[2], 0, 'f', 3));
}

void PropertyPanel::Clear() {
    for (auto* lbl : { m_lblID, m_lblName, m_lblTris, m_lblVerts, m_lblColor, m_lblBounds })
        lbl->setText("—");
}