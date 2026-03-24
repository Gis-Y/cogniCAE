#pragma once
#include <vector>
#include <string>
#include <cstdint>
#include <array>
#include <cfloat>

// ─────────────────────────────────────────────────────────────────────────────
//  FaceGroup.h
//  Lightweight, GPU-ready geometry structs — zero OCC dependency.
//  MeshDB::Populate() converts from ModelIO into these structures.
// ─────────────────────────────────────────────────────────────────────────────

// Per-face mesh, already tessellated to triangles
struct FaceData {
    // Geometry ─── flat arrays, ready to map into VBO
    std::vector<float>    positions;    // xyz triplets:  [3 * numVerts]
    std::vector<float>    normals;      // xyz triplets:  [3 * numVerts]
    std::vector<uint32_t> indices;      // triangle list: [3 * numTris]

    // Original display colour [0..1]
    std::array<float, 3> color = {0.78f, 0.78f, 0.78f};

    // Edge lines stored as interleaved start/end xyz pairs
    // Length = 6 * numSegments for each category
    std::vector<float> freeEdges;
    std::vector<float> innerEdges;
    std::vector<float> sharedEdges;

    // Identity
    int         faceID = 0;
    std::string name;

    // Axis-aligned bounding box (computed by MeshDB::Populate)
    float bmin[3] = { FLT_MAX,  FLT_MAX,  FLT_MAX};
    float bmax[3] = {-FLT_MAX, -FLT_MAX, -FLT_MAX};

    bool IsEmpty() const { return positions.empty(); }
};

// GPU vertex layout — one struct, one VBO, one stride
// Attribute locations (must match phong.vert and picking.vert):
//   0 → position  (vec3)
//   1 → normal    (vec3)
//   2 → color     (vec3)   original face colour, used by Phong pass
//   3 → faceID    (uint)   encoded ID, used by Picking pass
#pragma pack(push, 1)
struct GPUVertex {
    float    px, py, pz;     // 12 bytes
    float    nx, ny, nz;     // 12 bytes
    float    cr, cg, cb;     // 12 bytes
    float faceIDf;         //  4 bytes  ─ total 40 bytes
};
#pragma pack(pop)
static_assert(sizeof(GPUVertex) == 40, "GPUVertex layout mismatch");
