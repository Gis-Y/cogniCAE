#pragma once
#include "FaceGroup.h"
#include <unordered_map>
#include <vector>

class ModelIO;

class MeshDB {
public:
    MeshDB() = default;
    ~MeshDB() = default;

    void Populate(ModelIO& io);
    void ApplyFallbackColorsByGroups(const std::vector<std::vector<int>>& groups);
    void Clear();

    // ── 面 ────────────────────────────────────────────────────────────────────
    const FaceData* GetFace(int faceID) const;
    FaceData* GetFaceMutable(int faceID);
    const std::unordered_map<int, FaceData>& GetAll() const { return m_faces; }
    bool  IsEmpty()   const { return m_faces.empty(); }
    int   FaceCount() const { return (int)m_faces.size(); }
    const std::vector<int>& FaceIDs() const { return m_faceIDList; }

    // ── 边（compactID 1-based）────────────────────────────────────────────────
    const EdgeEntry* GetEdgeByCompact(int compactID) const;
    const std::unordered_map<int, EdgeEntry>& GetAllEdges() const { return m_edges; }
    int   EdgeCount() const { return (int)m_edges.size(); }
    int   OccToCompact(int occID) const;

    // ── 场景包围盒 ────────────────────────────────────────────────────────────
    void  GetBounds(float out_bmin[3], float out_bmax[3]) const;
    float DiagonalLength() const;

    int MinFaceID() const { return m_minFaceID; }
    int MaxFaceID() const { return m_maxFaceID; }

private:
    void UpdateSceneBounds(const FaceData& fd);

    std::unordered_map<int, FaceData>  m_faces;
    std::vector<int>                   m_faceIDList;

    std::unordered_map<int, EdgeEntry> m_edges;        // key = compactID
    std::unordered_map<int, int>       m_occToCompact; // occID → compactID
    int                                m_nextCompact = 1;

    float m_sceneMin[3] = { FLT_MAX,  FLT_MAX,  FLT_MAX };
    float m_sceneMax[3] = { -FLT_MAX, -FLT_MAX, -FLT_MAX };

    int m_minFaceID = INT_MAX;
    int m_maxFaceID = 0;
};
