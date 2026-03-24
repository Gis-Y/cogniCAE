#include "StepReader.h"
#include "ModelIO.h"          // your existing OCC wrapper
#include "model/MeshDB.h"
#include <QDebug>

std::string StepReader::Import(const std::string& filepath,
                                ModelIO&           io,
                                MeshDB&            db) {
    db.Clear();

    // ── 1. Delegate to existing OCC pipeline ─────────────────────────────────
    io.Read(filepath, GeomSTP);
    io.Perform();

    std::string json = io.GetJson();
    if (json.empty()) {
        qWarning() << "[StepReader] ModelIO returned empty JSON for"
                   << QString::fromStdString(filepath);
        return {};
    }

    // ── 2. Convert tessellation into MeshDB ──────────────────────────────────
    db.Populate(io);

    qDebug() << "[StepReader] Loaded" << db.FaceCount()
             << "faces, diagonal =" << db.DiagonalLength();
    return json;
}
