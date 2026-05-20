#include "model/MeshDB.h"
#include "model/ModelIO/ModelIO.h"
#include <NCollection_IndexedDataMap.hxx>
#include <cmath>
#include <algorithm>
#include <cfloat>

static float len3(float x, float y, float z) {
    return std::sqrt(x * x + y * y + z * z);
}

// 文件顶部加这个函数（放在 len3 下面）
static std::array<float, 3> GenerateColor(int index) {
    // 黄金比例步进色相，低饱和度，视觉柔和不刺眼
    const float golden = 0.618033988749895f;
    float h = std::fmod(index * golden, 1.0f);
    float s = 0.38f;   // 饱和度 38%：柔和不艳
    float v = 0.72f;   // 亮度 72%：不过暗

    // HSV → RGB
    int   hi = int(h * 6.0f) % 6;
    float f = h * 6.0f - int(h * 6.0f);
    float p = v * (1.0f - s);
    float q = v * (1.0f - f * s);
    float t = v * (1.0f - (1.0f - f) * s);
    switch (hi) {
    case 0: return { v, t, p };
    case 1: return { q, v, p };
    case 2: return { p, v, t };
    case 3: return { p, q, v };
    case 4: return { t, p, v };
    default: return { v, p, q };
    }
}

void MeshDB::Clear() {
    m_faces.clear();
    m_faceIDList.clear();
    m_edges.clear();
    m_occToCompact.clear();
    m_nextCompact = 1;
    for (int i = 0; i < 3; ++i) {
        m_sceneMin[i] = FLT_MAX;
        m_sceneMax[i] = -FLT_MAX;
    }
    m_minFaceID = INT_MAX;
    m_maxFaceID = -INT_MAX;
}

void MeshDB::Populate(ModelIO& io) {
    Clear();

    const NCollection_IndexedDataMap<int, FaceProperty>& faceMap = io.GetFaceMapRef();

    for (NCollection_IndexedDataMap<int, FaceProperty>::Iterator it(faceMap);
        it.More(); it.Next())
    {
        int origID = it.Key();
        const FaceProperty& fp = it.Value();
        if (fp.points.empty() || fp.elements.empty()) continue;

        FaceData fd;
        fd.faceID = origID;
        fd.name = (fp.name.empty() || fp.name == "NoName") ? std::string() : fp.name;
        // 修改后
        fd.hasColor = fp.hasColor;
        if (fp.hasColor) {
            fd.color = { fp.red / 255.0f, fp.green / 255.0f, fp.blue / 255.0f };
        }
        else {
            fd.color = { 0.78f, 0.78f, 0.78f };
        }

        // ── 1. 坐标 ──────────────────────────────────────────────────────────
        int numVerts = (int)(fp.points.size() / 3);
        fd.positions.resize(fp.points.size());
        for (size_t i = 0; i < fp.points.size(); ++i)
            fd.positions[i] = (float)fp.points[i];

        // ── 2. 索引 ──────────────────────────────────────────────────────────
        fd.indices.resize(fp.elements.size());
        for (size_t i = 0; i < fp.elements.size(); ++i)
            fd.indices[i] = (uint32_t)fp.elements[i];

        // ── 3. 法线 ──────────────────────────────────────────────────────────
        if (!fp.normals.empty() && fp.normals.size() == fp.points.size()) {
            fd.normals.resize(fp.normals.size());
            for (size_t i = 0; i < fp.normals.size(); ++i)
                fd.normals[i] = (float)fp.normals[i];
        }
        else {
            fd.normals.assign(numVerts * 3, 0.0f);
            int numTris = (int)(fp.elements.size() / 3);
            for (int t = 0; t < numTris; ++t) {
                int i0 = fp.elements[t * 3 + 0];
                int i1 = fp.elements[t * 3 + 1];
                int i2 = fp.elements[t * 3 + 2];
                const float* p0 = fd.positions.data() + i0 * 3;
                const float* p1 = fd.positions.data() + i1 * 3;
                const float* p2 = fd.positions.data() + i2 * 3;
                float e1[3] = { p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2] };
                float e2[3] = { p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2] };
                float n[3] = { e1[1] * e2[2] - e1[2] * e2[1],
                                e1[2] * e2[0] - e1[0] * e2[2],
                                e1[0] * e2[1] - e1[1] * e2[0] };
                for (int vi : {i0, i1, i2}) {
                    fd.normals[vi * 3 + 0] += n[0];
                    fd.normals[vi * 3 + 1] += n[1];
                    fd.normals[vi * 3 + 2] += n[2];
                }
            }
            for (int v = 0; v < numVerts; ++v) {
                float* nv = fd.normals.data() + v * 3;
                float L = len3(nv[0], nv[1], nv[2]);
                if (L > 1e-8f) { nv[0] /= L; nv[1] /= L; nv[2] /= L; }
                else { nv[0] = 0;  nv[1] = 1;  nv[2] = 0; }
            }
        }

        // ── 4. 边：分配全局 compactID，同时收集平坦数组 ──────────────────────
        for (const auto& ep : fp.edgeProperties) {
            // 确定 EdgeCategory
            int cat = (ep.edgeType == FreeEdge) ? EC_FREE :
                (ep.edgeType == InnerEdge) ? EC_INNER : EC_SHARED;

            // 分配 / 查找 compactID
            int compactID;
            auto oit = m_occToCompact.find(ep.id);
            if (oit != m_occToCompact.end()) {
                compactID = oit->second;
            }
            else {
                compactID = m_nextCompact++;
                m_occToCompact[ep.id] = compactID;

                // 新建全局 EdgeEntry（世界坐标来自本面顶点）
                EdgeEntry ee;
                ee.occID = ep.id;
                ee.compactID = compactID;
                ee.edgeType = cat;
                for (size_t i = 0; i + 1 < ep.edges.size(); ++i) {
                    int a = ep.edges[i] * 3;
                    int b = ep.edges[i + 1] * 3;
                    if (a + 2 < (int)fd.positions.size() &&
                        b + 2 < (int)fd.positions.size()) {
                        ee.positions.push_back(fd.positions[a]);
                        ee.positions.push_back(fd.positions[a + 1]);
                        ee.positions.push_back(fd.positions[a + 2]);
                        ee.positions.push_back(fd.positions[b]);
                        ee.positions.push_back(fd.positions[b + 1]);
                        ee.positions.push_back(fd.positions[b + 2]);
                    }
                }
                m_edges[compactID] = std::move(ee);
            }

            // 追加到面的平坦数组
            auto appendFlat = [&](std::vector<float>& dst,
                std::vector<int>& ids)
                {
                    for (size_t i = 0; i + 1 < ep.edges.size(); ++i) {
                        int a = ep.edges[i] * 3;
                        int b = ep.edges[i + 1] * 3;
                        if (a + 2 < (int)fd.positions.size() &&
                            b + 2 < (int)fd.positions.size()) {
                            dst.push_back(fd.positions[a]);
                            dst.push_back(fd.positions[a + 1]);
                            dst.push_back(fd.positions[a + 2]);
                            dst.push_back(fd.positions[b]);
                            dst.push_back(fd.positions[b + 1]);
                            dst.push_back(fd.positions[b + 2]);
                            ids.push_back(compactID);
                        }
                    }
                };

            if (cat == EC_FREE)
                appendFlat(fd.freeEdges, fd.freeEdgeCompactIDs);
            else if (cat == EC_INNER)
                appendFlat(fd.innerEdges, fd.innerEdgeCompactIDs);
            else
                appendFlat(fd.sharedEdges, fd.sharedEdgeCompactIDs);
        }

        // ── 5. 包围盒 ─────────────────────────────────────────────────────────
        for (int v = 0; v < numVerts; ++v)
            for (int c = 0; c < 3; ++c) {
                float val = fd.positions[v * 3 + c];
                fd.bmin[c] = std::min(fd.bmin[c], val);
                fd.bmax[c] = std::max(fd.bmax[c], val);
            }

        UpdateSceneBounds(fd);
        m_faceIDList.push_back(origID);
        m_faces[origID] = std::move(fd);
        m_minFaceID = std::min(m_minFaceID, origID);
        m_maxFaceID = std::max(m_maxFaceID, origID);
    }
}

void MeshDB::ApplyFallbackColorsByGroups(const std::vector<std::vector<int>>& groups) {
    std::unordered_map<int, bool> visited;
    visited.reserve(m_faces.size());

    for (size_t groupIndex = 0; groupIndex < groups.size(); ++groupIndex) {
        const auto& group = groups[groupIndex];
        if (group.empty()) continue;

        auto c = GenerateColor(static_cast<int>(groupIndex) + 1);
        for (int fid : group) {
            auto it = m_faces.find(fid);
            if (it == m_faces.end()) continue;
            visited[fid] = true;
            if (!it->second.hasColor) {
                it->second.color = { c[0], c[1], c[2] };
            }
        }
    }

    for (auto& [fid, fd] : m_faces) {
        if (fd.hasColor || visited.find(fid) != visited.end()) continue;
        auto c = GenerateColor(fid);
        fd.color = { c[0], c[1], c[2] };
    }
}

void MeshDB::UpdateSceneBounds(const FaceData& fd) {
    for (int c = 0; c < 3; ++c) {
        m_sceneMin[c] = std::min(m_sceneMin[c], fd.bmin[c]);
        m_sceneMax[c] = std::max(m_sceneMax[c], fd.bmax[c]);
    }
}

const FaceData* MeshDB::GetFace(int id) const {
    auto it = m_faces.find(id); return (it != m_faces.end()) ? &it->second : nullptr;
}
FaceData* MeshDB::GetFaceMutable(int id) {
    auto it = m_faces.find(id); return (it != m_faces.end()) ? &it->second : nullptr;
}
const EdgeEntry* MeshDB::GetEdgeByCompact(int cid) const {
    auto it = m_edges.find(cid); return (it != m_edges.end()) ? &it->second : nullptr;
}
int MeshDB::OccToCompact(int occID) const {
    auto it = m_occToCompact.find(occID);
    return (it != m_occToCompact.end()) ? it->second : 0;
}
void MeshDB::GetBounds(float out_bmin[3], float out_bmax[3]) const {
    for (int c = 0; c < 3; ++c) { out_bmin[c] = m_sceneMin[c]; out_bmax[c] = m_sceneMax[c]; }
}
float MeshDB::DiagonalLength() const {
    float dx = m_sceneMax[0] - m_sceneMin[0];
    float dy = m_sceneMax[1] - m_sceneMin[1];
    float dz = m_sceneMax[2] - m_sceneMin[2];
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}
