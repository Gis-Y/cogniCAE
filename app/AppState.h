#pragma once
#include "model/MeshDB.h"
#include "model/ModelIO/ModelIO.h"
#include "scene/SceneGraph.h"
#include <QString>
#include <string>

// ─────────────────────────────────────────────────────────────────────────────
//  AppState — single source of truth for non-GPU application data
//
//  Owns ModelIO (OCC), MeshDB, and SceneGraph.
//  GLViewport references MeshDB read-only.
//  CogniCAE (MainWindow) calls ImportStep() and observes SceneLoaded signal.
// ─────────────────────────────────────────────────────────────────────────────
class AppState {
public:
    static AppState& Instance() {
        static AppState s;
        return s;
    }

    // Import a STEP file and populate MeshDB + SceneGraph.
    bool ImportStep(const std::string& filepath);

    void Clear();

    MeshDB&     GetMeshDB()     { return m_meshDB; }
    SceneGraph& GetSceneGraph() { return m_sceneGraph; }
    ModelIO&    GetModelIO()    { return m_modelIO; }

    bool HasScene() const { return !m_meshDB.IsEmpty(); }

private:
    AppState() = default;

    ModelIO    m_modelIO;
    MeshDB     m_meshDB;
    SceneGraph m_sceneGraph;
};
