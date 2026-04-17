#include "ui/PropertyPanel.h"
#include "model/MeshDB.h"
#include "model/FaceGroup.h"
#include <cmath>

PropertyPanel::PropertyPanel(QWidget* parent) : QWidget(parent) {
    auto* mainLayout = new QVBoxLayout(this);
    mainLayout->setContentsMargins(8, 8, 8, 8);
    mainLayout->setSpacing(4);

    auto makeGroup = [&](QWidget*& group, QFormLayout*& form) {
        group = new QWidget(this);
        form = new QFormLayout(group);
        form->setContentsMargins(0, 0, 0, 0);
        form->setSpacing(6);
        mainLayout->addWidget(group);
        };

    auto make = [&](QFormLayout* form, const QString& label) -> QLabel* {
        auto* lbl = new QLabel("—", this);
        lbl->setWordWrap(true);
        form->addRow(label, lbl);
        return lbl;
        };

    // ── 面属性组 ──────────────────────────────────────────────────
    QFormLayout* faceForm = nullptr;
    makeGroup(m_faceGroup, faceForm);
    m_lblID = make(faceForm, "Face ID:");
    m_lblName = make(faceForm, "Name:");
    m_lblTris = make(faceForm, "Triangles:");
    m_lblVerts = make(faceForm, "Vertices:");
    m_lblColor = make(faceForm, "Color:");
    m_lblBounds = make(faceForm, "Bounds:");

    // ── 边属性组 ──────────────────────────────────────────────────
    QFormLayout* edgeForm = nullptr;
    makeGroup(m_edgeGroup, edgeForm);
    m_lblEdgeID = make(edgeForm, "Edge ID:");
    m_lblEdgeType = make(edgeForm, "Type:");
    m_lblEdgeSegs = make(edgeForm, "Segments:");
    m_lblEdgeLen = make(edgeForm, "Length:");

    mainLayout->addStretch();

    // 初始全隐藏
    m_faceGroup->hide();
    m_edgeGroup->hide();
}

void PropertyPanel::ShowFace(uint32_t faceID, const MeshDB* db) {
    m_edgeGroup->hide();    // 隐藏边属性
    m_faceGroup->show();    // 显示面属性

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

void PropertyPanel::ShowEdge(int compactID, const MeshDB* db) {
    m_faceGroup->hide();    // 隐藏面属性
    m_edgeGroup->show();    // 显示边属性

    if (!db || compactID == 0) { Clear(); return; }
    const EdgeEntry* ee = db->GetEdgeByCompact(compactID);
    if (!ee) { Clear(); return; }

    m_lblEdgeID->setText(QString("compact=%1  occ=%2")
        .arg(ee->compactID).arg(ee->occID));

    QString typeStr;
    switch (ee->edgeType) {
    case EC_FREE:   typeStr = "自由边 (Free)";   break;
    case EC_INNER:  typeStr = "内边 (Inner)";    break;
    case EC_SHARED: typeStr = "共享边 (Shared)"; break;
    default:        typeStr = "Unknown";
    }
    m_lblEdgeType->setText(typeStr);

    int numSegs = (int)(ee->positions.size() / 6);
    m_lblEdgeSegs->setText(QString::number(numSegs));

    double totalLen = 0.0;
    for (int i = 0; i < numSegs; ++i) {
        float ax = ee->positions[i * 6 + 0], ay = ee->positions[i * 6 + 1], az = ee->positions[i * 6 + 2];
        float bx = ee->positions[i * 6 + 3], by = ee->positions[i * 6 + 4], bz = ee->positions[i * 6 + 5];
        float dx = bx - ax, dy = by - ay, dz = bz - az;
        totalLen += std::sqrt(dx * dx + dy * dy + dz * dz);
    }
    m_lblEdgeLen->setText(QString("%1").arg(totalLen, 0, 'f', 4));
}

void PropertyPanel::Clear() {
    m_faceGroup->hide();
    m_edgeGroup->hide();
}