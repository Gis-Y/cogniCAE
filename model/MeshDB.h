#pragma once
#include "FaceGroup.h"
#include <unordered_map>
#include <vector>

class ModelIO;   // forward-declare so MeshDB.h stays OCC-free

// ─────────────────────────────────────────────────────────────────────────────
//  MeshDB — central geometry database
//
//  Stores the tessellated representation produced by OCC / ModelIO.
//  Everything above this layer (SceneGraph, MeshBuffer, PickingSystem) works
//  exclusively with FaceData and has no OCC dependency.
// ─────────────────────────────────────────────────────────────────────────────
class MeshDB {
public:
    MeshDB() = default;
    ~MeshDB() = default;

    // ── Build ────────────────────────────────────────────────────────────────
    // Convert from ModelIO's NCollection map → FaceData map.
    // Computes smooth per-vertex normals and resolves edge categories.
    void Populate(ModelIO& io);
    void Clear();

    // ── Query ────────────────────────────────────────────────────────────────
    const FaceData*  GetFace(int faceID) const;
    FaceData*        GetFaceMutable(int faceID);
    const std::unordered_map<int, FaceData>& GetAll() const { return m_faces; }
    bool             IsEmpty() const { return m_faces.empty(); }
    int              FaceCount() const { return static_cast<int>(m_faces.size()); }

    // Scene-wide axis-aligned bounding box
    void GetBounds(float out_bmin[3], float out_bmax[3]) const;
    float DiagonalLength() const;

    // Sorted list of face IDs (stable order for BVH build)
    const std::vector<int>& FaceIDs() const { return m_faceIDList; }

private:
    void ComputeSmoothNormals(FaceData& fd);
    void UpdateSceneBounds(const FaceData& fd);

    std::unordered_map<int, FaceData> m_faces;
    std::vector<int>                  m_faceIDList;

    float m_sceneMin[3] = { FLT_MAX,  FLT_MAX,  FLT_MAX};
    float m_sceneMax[3] = {-FLT_MAX, -FLT_MAX, -FLT_MAX};
};
