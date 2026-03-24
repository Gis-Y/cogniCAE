#include "model/MeshDB.h"
#include "model/ModelIO/ModelIO.h"
#include <NCollection_IndexedDataMap.hxx>
#include <cmath>
#include <algorithm>
#include <cfloat>

static float len3(float x, float y, float z) {
    return std::sqrt(x * x + y * y + z * z);
}

void MeshDB::Clear() {
    m_faces.clear();
    m_faceIDList.clear();
    for (int i = 0; i < 3; ++i) {
        m_sceneMin[i] = FLT_MAX;
        m_sceneMax[i] = -FLT_MAX;
    }
}

void MeshDB::Populate(ModelIO& io) {
    Clear();

    NCollection_IndexedDataMap<int, FaceProperty> faceMap;
    io.GetFaceMap(faceMap);

    for (NCollection_IndexedDataMap<int, FaceProperty>::Iterator it(faceMap);
        it.More(); it.Next())
    {
        int origID = it.Key();
        const FaceProperty& fp = it.Value();

        if (fp.points.empty() || fp.elements.empty()) continue;

        FaceData fd;
        fd.faceID = origID;
        fd.name = fp.name;
        fd.color = { fp.red / 255.0f, fp.green / 255.0f, fp.blue / 255.0f };

        // ── 1. 坐标 double → float ───────────────────────────────────────────
        int numVerts = static_cast<int>(fp.points.size() / 3);
        fd.positions.resize(fp.points.size());
        for (size_t i = 0; i < fp.points.size(); ++i)
            fd.positions[i] = static_cast<float>(fp.points[i]);

        // ── 2. 索引 ──────────────────────────────────────────────────────────
        fd.indices.resize(fp.elements.size());
        for (size_t i = 0; i < fp.elements.size(); ++i)
            fd.indices[i] = static_cast<uint32_t>(fp.elements[i]);

        // ── 3. 法线：OCC 已经算好了，直接转 float ────────────────────────────
        // FaceProperty::normals 是 OCC ComputeNormals() 填充的 vector<double>
        if (!fp.normals.empty() && fp.normals.size() == fp.points.size()) {
            // OCC 法线数量与顶点一致，直接用
            fd.normals.resize(fp.normals.size());
            for (size_t i = 0; i < fp.normals.size(); ++i)
                fd.normals[i] = static_cast<float>(fp.normals[i]);
        }
        else {
            // OCC 法线为空（未调用 ComputeNormals 或网格退化），自己算
            fd.normals.assign(numVerts * 3, 0.0f);
            int numTris = static_cast<int>(fp.elements.size() / 3);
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

        // ── 4. 边线：edgeProperties 是 set<EdgeProperty> ────────────────────
        auto appendEdge = [&](std::vector<float>& dst,
            const std::vector<int>& edgeIdx) {
                for (size_t i = 0; i + 1 < edgeIdx.size(); ++i) {
                    int a = edgeIdx[i] * 3, b = edgeIdx[i + 1] * 3;
                    dst.push_back(fd.positions[a]);
                    dst.push_back(fd.positions[a + 1]);
                    dst.push_back(fd.positions[a + 2]);
                    dst.push_back(fd.positions[b]);
                    dst.push_back(fd.positions[b + 1]);
                    dst.push_back(fd.positions[b + 2]);
                }
            };

        // set<EdgeProperty> 用范围 for 遍历
        for (const auto& ep : fp.edgeProperties) {
            if (ep.edgeType == FreeEdge)   appendEdge(fd.freeEdges, ep.edges);
            else if (ep.edgeType == InnerEdge)  appendEdge(fd.innerEdges, ep.edges);
            else                                appendEdge(fd.sharedEdges, ep.edges);
        }

        // ── 5. 包围盒 AABB ───────────────────────────────────────────────────
        for (int v = 0; v < numVerts; ++v) {
            for (int c = 0; c < 3; ++c) {
                float val = fd.positions[v * 3 + c];
                fd.bmin[c] = std::min(fd.bmin[c], val);
                fd.bmax[c] = std::max(fd.bmax[c], val);
            }
        }

        UpdateSceneBounds(fd);
        m_faceIDList.push_back(origID);
        m_faces[origID] = std::move(fd);
    }
}

void MeshDB::UpdateSceneBounds(const FaceData& fd) {
    for (int c = 0; c < 3; ++c) {
        m_sceneMin[c] = std::min(m_sceneMin[c], fd.bmin[c]);
        m_sceneMax[c] = std::max(m_sceneMax[c], fd.bmax[c]);
    }
}

const FaceData* MeshDB::GetFace(int id) const {
    auto it = m_faces.find(id);
    return (it != m_faces.end()) ? &it->second : nullptr;
}
FaceData* MeshDB::GetFaceMutable(int id) {
    auto it = m_faces.find(id);
    return (it != m_faces.end()) ? &it->second : nullptr;
}

void MeshDB::GetBounds(float out_bmin[3], float out_bmax[3]) const {
    for (int c = 0; c < 3; ++c) {
        out_bmin[c] = m_sceneMin[c];
        out_bmax[c] = m_sceneMax[c];
    }
}

float MeshDB::DiagonalLength() const {
    float dx = m_sceneMax[0] - m_sceneMin[0];
    float dy = m_sceneMax[1] - m_sceneMin[1];
    float dz = m_sceneMax[2] - m_sceneMin[2];
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}