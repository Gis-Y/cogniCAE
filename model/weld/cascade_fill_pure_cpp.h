#pragma once

#include <vector>

class ModelIO;

namespace CascadeFill {

void ComputeInit(const char* fileName);
void PrintTime();

double ComputeFaceProperty(int faceID, int calcBranch, int typeBranch);
double ComputePairDist(int ref1, int ref2);
double ComputePairAngle(int ref1, int ref2);
double SetTolerance(double value);

void ComputeAngle(double minAngle, double maxAngle, const char* filePath);
void ComputeDistance(double minDist, double maxDist, const char* filePath);
void FindParallelFaces(double minDist, double maxDist, const char* filePath);
void WhichIsCone(double minC, double maxC, const char* filePath);

void PerformParallel(const int* faceIDs, int idSize, const char* filePath, bool isSeparate);
void PerformParallel(const std::vector<int>& faceIDs, const char* filePath, bool isSeparate);

void PerformAll(const int* faceIDs, int idSize, const char* filePath, bool isSeparate);
void PerformAll(const std::vector<int>& faceIDs, const char* filePath, bool isSeparate);

void Debug();
ModelIO* GetEntryEx();
void SetDb(ModelIO* db);

} // namespace CascadeFill
