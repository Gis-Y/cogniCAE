#include "app/AppState.h"
#include <QDebug>

std::string AppState::ImportStep(const std::string& filepath) {
    Clear();

    m_modelIO.Read(filepath, GeomSTP);
    m_modelIO.Perform();

    std::string json = m_modelIO.GetJson();
    if (json.empty()) {
        qWarning() << "[AppState] ModelIO returned empty JSON for"
            << QString::fromStdString(filepath);
        return {};
    }

    // 先填充 MeshDB（几何数据）
    m_meshDB.Populate(m_modelIO);

    // 再用 JSON 建层次树（JSON 里的 id 与 MeshDB faceID 对应）
    m_sceneGraph.Populate(json, m_meshDB);
    m_meshDB.ApplyFallbackColorsByGroups(m_sceneGraph.FaceGroups());

    qDebug() << "[AppState] Imported" << m_meshDB.FaceCount()
        << "faces from" << QString::fromStdString(filepath);
    return json;
}

void AppState::Clear() {
    m_meshDB.Clear();
    m_sceneGraph.Clear();
}
