#pragma once
#include <string>

class MeshDB;
class ModelIO;

// ─────────────────────────────────────────────────────────────────────────────
//  StepReader
//
//  Thin adapter: calls your existing ModelIO::Read / Perform / GetFaceMap
//  and writes results into MeshDB.  All OCC code stays inside ModelIO; this
//  file has zero OCC headers of its own.
//
//  Usage:
//      StepReader reader;
//      std::string json = reader.Import(filepath, modelIO, meshDB);
//      if (!json.empty()) { /* success */ }
// ─────────────────────────────────────────────────────────────────────────────
class StepReader {
public:
    // Returns the JSON string from ModelIO::GetJson(), or "" on failure.
    static std::string Import(const std::string& filepath,
                               ModelIO&           io,
                               MeshDB&            db);
};
