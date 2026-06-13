#include <algorithm>
#include <cmath>
#include <climits>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <stack>
#include <map>
#include <set>
#include <string>
#include <vector>

#include <chrono>

#include "ModelIO/BaseIO.h"
#include "ModelIO/ModelIO.h"
#include "ModelIO/jsoncpp/json/json.h"
#include <Adaptor3d_TopolTool.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepOffsetAPI_MakePipe.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>
#include <GCPnts_UniformAbscissa.hxx>
#include <Geom_Circle.hxx>
#include <Geom_ConicalSurface.hxx>
#include <ShapeAnalysis_Edge.hxx>
#include <gp_Cone.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <Geom_Plane.hxx>
#include <BRepTools_ReShape.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepProj_Projection.hxx>
#include <GCPnts_AbscissaPoint.hxx>
#include <gp_Cylinder.hxx>
#include <omp.h>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <IntAna_IntConicQuad.hxx>
#include <gp_Circ.hxx>
#include <GeomLProp_SLProps.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <Geom_Ellipse.hxx>
#include <TDF_Attribute.hxx>
#include <BRepCheck_Wire.hxx>
#include <GC_MakeCircle.hxx>
#include <Geom_BSplineCurve.hxx>
#include <GeomAPI_Interpolate.hxx>

using namespace std;

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

struct ResultDistance {
        Standard_Integer face1ID;
        Standard_Integer face2ID;
        Standard_Real minDist;
};

struct ResultAngle {
        Standard_Integer face1ID;
        Standard_Integer face2ID;
        Standard_Real angle;
        Standard_Integer componentID;
};

struct ResultPair {
    Standard_Integer face1ID;
    Standard_Integer face2ID;
    Standard_Real distance;
    //gp_Pnt center1;  // 面中心点
    //gp_Pnt center2;
    //gp_Dir normal1;
    //gp_Dir normal2;
};

struct ProcessedModelResult {
    NCollection_DataMap<Standard_Integer, TopoDS_Shape> componentReplacementMap;
};

// 树节点结构，对应JSON中的每个对象
struct TreeNode {
    int id;                 // 节点ID
    string name;            // 节点名称
    string type;            // 节点类型（Shape/Face等）
    int level;              // 节点层级
    string color;      // 节点颜色
    vector<unique_ptr<TreeNode>> children;  // 子节点列表

    // 构造函数
    TreeNode(int id_, const std::string& name_, const std::string& type_, const std::string& color_, int level_)
        : id(id_), name(name_), type(type_), color(color_), level(level_) {
    }
};

vector<int> facesID;
vector<int> componentsID;
TopTools_ListOfShape faces;
TopTools_ListOfShape coneFaces;//圆锥面
TopTools_ListOfShape components;
NCollection_DataMap<TopoDS_Face, Standard_Integer> face_IDMap;
NCollection_DataMap<Standard_Integer, TopoDS_Face> ID_FaceMap;
NCollection_DataMap<Standard_Integer, TopoDS_Face> ID_coneFaceMap;
NCollection_DataMap<TopoDS_Shape, Standard_Integer> component_IDMap;
NCollection_DataMap<Standard_Integer, TopoDS_Shape> ID_Component;
NCollection_DataMap<Standard_Integer, TopoDS_Shape> ID_Component1;
NCollection_DataMap<Standard_Integer, Standard_Integer> faceID_ComponentIDMap;
//NCollection_DataMap<Standard_Integer, Standard_Integer> parallelFaceIDMap;
//NCollection_DataMap<Standard_Integer, Standard_Integer> parallelFaceIDMap_r;
std::vector<ResultDistance> resultDist;
std::vector<ResultAngle> resultAngle;
std::vector<ResultPair> resultParallel;
NCollection_DataMap<Standard_Integer, ResultPair> resultParallelMap;
TopoDS_Shape originShape;
double tor;//用于比较法向量是否相反和比较面积差
Handle(TDocStd_Document) doc;
// 用于保存模型历史状态的栈（每次执行前的originModel）
ModelIO g_modelIO;
std::stack<TopoDS_Shape> modelHistoryStack;
Standard_Integer gFaceId;
//NCollection_IndexedDataMap<TopoDS_Shape, std::string, TopTools_ShapeMapHasher> shapeToBrepName;
string json_data;
ProcessedModelResult r;
TopTools_ListOfShape failedLoftMap;//异常放样体

double GetModelTolerance(const TopoDS_Shape& shape) {
    Bnd_Box bbox;
    BRepBndLib::AddOptimal(shape, bbox);
    if (bbox.IsVoid()) return Precision::Confusion(); // 默认容差

    double xMin, yMin, zMin, xMax, yMax, zMax;
    bbox.Get(xMin, yMin, zMin, xMax, yMax, zMax);
    double diagonal = sqrt(pow(xMax - xMin, 2) + pow(yMax - yMin, 2) + pow(zMax - zMin, 2));

    // 对角线的1e-4倍
    return std::max(diagonal * 1e-5, Precision::Confusion());
}

void Initialize(const Standard_CString &FileName) {
        facesID.clear();
        componentsID.clear();
        faces.Clear();
        components.Clear();
        face_IDMap.Clear();
        ID_FaceMap.Clear();
        ID_coneFaceMap.Clear();
        component_IDMap.Clear();
        ID_Component.Clear();
        //ID_Component1.Clear();
        faceID_ComponentIDMap.Clear();
        resultDist.clear();
        resultAngle.clear();
        originShape = TopoDS_Shape();

        g_modelIO.Read(FileName, GeomSTP);
        //g_modelIO.ReadEx(FileName, GeomSTP);
        g_modelIO.Perform();
        //g_modelIO.PerformEx();
        std::cout << "sss" << std::endl;
        json_data =
            g_modelIO.GetJsonEx(true, facesID, componentsID, faceID_ComponentIDMap);
        std::cout << "eee" << std::endl;
        for (int i = 0; i < facesID.size(); ++i) {
                faces.Append(g_modelIO.idFacePropertyMap
                                 .FindFromKey(facesID[i])
                                 .faceObj);
                face_IDMap.Bind(
                    g_modelIO.idFacePropertyMap.FindFromKey(facesID[i]).faceObj,
                    facesID[i]);
                ID_FaceMap.Bind(facesID[i], g_modelIO.idFacePropertyMap
                                                .FindFromKey(facesID[i])
                                                .faceObj);
        }

        for (int i = 0; i < componentsID.size(); ++i) {
                components.Append(
                    g_modelIO.idShapeMap.FindFromKey(componentsID[i]));
                component_IDMap.Bind(
                    g_modelIO.idShapeMap.FindFromKey(componentsID[i]),
                    componentsID[i]);
                ID_Component.Bind(
                    componentsID[i],
                    g_modelIO.idShapeMap.FindFromKey(componentsID[i]));
        }

        originShape = g_modelIO.GetShape();
        std::cout << "\n=== 输出最终模型ori ===\n";
        std::string fusedFilenameOri = "fused_model_ori.step";
        //std::cout << "导出STEP文件: " << fusedFilename << "\n";
        STEPControl_Writer writerPre;
        writerPre.Transfer(originShape, STEPControl_AsIs);
        if (writerPre.Write(fusedFilenameOri.c_str()) != IFSelect_RetDone) {
            //std::cerr << "错误: 导出STEP文件失败\n";
        }
        else {
            //std::cout << "模型成功导出到: " << fusedFilename << "\n";
        }
        tor = GetModelTolerance(originShape);
        //g_modelIO.SetDocument(doc);
        gFaceId = facesID.size();
        //g_modelIO.GetM_shapeToBrepName(shapeToBrepName);
}

struct TopoDS_FaceHasher {
        std::size_t operator()(const TopoDS_Face &face) const {
                // 使用OCCT的TopoDS_Shape::HashCode方法
                // 参数1000000是哈希范围，可根据需要调整
                return face.HashCode(1000000);
        }
};

Standard_Real BoxDistanceSquared(const Bnd_Box &box1, const Bnd_Box &box2) {
        Standard_Real dx = 0.0, dy = 0.0, dz = 0.0;

        // 计算X轴方向的最小距离
        if (box1.CornerMax().X() < box2.CornerMin().X())
                dx = box2.CornerMin().X() - box1.CornerMax().X();
        else if (box2.CornerMax().X() < box1.CornerMin().X())
                dx = box1.CornerMin().X() - box2.CornerMax().X();

        // 计算Y轴方向的最小距离
        if (box1.CornerMax().Y() < box2.CornerMin().Y())
                dy = box2.CornerMin().Y() - box1.CornerMax().Y();
        else if (box2.CornerMax().Y() < box1.CornerMin().Y())
                dy = box1.CornerMin().Y() - box2.CornerMax().Y();

        // 计算Z轴方向的最小距离
        if (box1.CornerMax().Z() < box2.CornerMin().Z())
                dz = box2.CornerMin().Z() - box1.CornerMax().Z();
        else if (box2.CornerMax().Z() < box1.CornerMin().Z())
                dz = box1.CornerMin().Z() - box2.CornerMax().Z();

        return dx * dx + dy * dy + dz * dz;
}

#if 0
void ComputeDist(
    Standard_Real min, Standard_Real max,
    std::vector<ResultDistance> &resultFaces, const TopTools_ListOfShape &faces,
    const NCollection_DataMap<TopoDS_Face, Standard_Integer> &face_IDMap,
    const NCollection_DataMap<Standard_Integer, Standard_Integer>
        &faceID_ComponentIDMap,
    const char *filePath, const bool reuseMesh = false) {
        resultFaces.clear();
        // 使用哈希表缓存已网格化的面
        static std::unordered_map<TopoDS_Face, bool, TopoDS_FaceHasher>
            meshedFaces;

        // 面的包围盒映射
        NCollection_DataMap<TopoDS_Face, Bnd_Box> faceBoxMap;

        // 为每个面计算包围盒
        BRepBndLib brepBndLib;
        for (TopTools_ListOfShape::Iterator it(faces); it.More(); it.Next()) {
                const TopoDS_Face &face = TopoDS::Face(it.Value());
                if (face.IsNull())
                        continue;

                // 优化1: 重用已有网格
                if (!reuseMesh || meshedFaces.find(face) == meshedFaces.end()) {
                        BRepMesh_IncrementalMesh mesher(face, 0.1);
                        mesher.Perform();
                        meshedFaces[face] = true;
                }

                // 计算并存储面的包围盒
                Bnd_Box bbox;
                brepBndLib.Add(face, bbox);
                faceBoxMap.Bind(face, bbox);
        }

        // 优化2: 使用空间分区预筛选可能的面组合
        std::vector<std::pair<TopoDS_Face, TopoDS_Face>> candidatePairs;

        for (TopTools_ListOfShape::Iterator it1(faces); it1.More();
             it1.Next()) {
                const TopoDS_Face &face1 = TopoDS::Face(it1.Value());
                if (face1.IsNull())
                        continue;

                Standard_Integer face1ID = face_IDMap.Find(face1);
                Standard_Integer comp1ID = faceID_ComponentIDMap.Find(face1ID);

                // 获取当前面的包围盒
                const Bnd_Box &box1 = faceBoxMap.Find(face1);

                // 从当前面之后开始遍历
                TopTools_ListOfShape::Iterator it2(it1);
                it2.Next();

                for (; it2.More(); it2.Next()) {
                        const TopoDS_Face &face2 = TopoDS::Face(it2.Value());
                        if (face2.IsNull())
                                continue;

                        Standard_Integer face2ID = face_IDMap.Find(face2);
                        Standard_Integer comp2ID =
                            faceID_ComponentIDMap.Find(face2ID);

                        // 跳过同一组件的面
                        if (comp1ID == comp2ID)
                                continue;

                        // 优化3: 包围盒快速排斥
                        const Bnd_Box &box2 = faceBoxMap.Find(face2);
                        if (BoxDistanceSquared(box1, box2) > max * max)
                                continue; // 包围盒距离超过阈值，不可能满足条件

                        candidatePairs.push_back({face1, face2});
                }
        }

        // 优化4: 使用并行计算处理候选对
#pragma omp parallel
        {
                std::vector<ResultDistance> localResults;

#pragma omp for nowait
                for (int i = 0; i < candidatePairs.size(); i++) {
                        const auto &pair = candidatePairs[i];
                        const TopoDS_Face &face1 = pair.first;
                        const TopoDS_Face &face2 = pair.second;

                        // 重新获取ID(避免线程安全问题)
                        Standard_Integer face1ID = face_IDMap.Find(face1);
                        Standard_Integer face2ID = face_IDMap.Find(face2);

                        // 计算两面之间的最小距离
                        BRepExtrema_DistShapeShape distTool;
                        distTool.LoadS1(face1);
                        distTool.LoadS2(face2);
                        distTool.Perform();

                        if (distTool.IsDone() && !distTool.InnerSolution()) {
                                Standard_Real distance = distTool.Value();

                                // 检查距离是否在指定范围内
                                if (distance >= min && distance <= max) {
                                        ResultDistance result;
                                        result.face1ID = face1ID;
                                        result.face2ID = face2ID;
                                        result.minDist = distance;
                                        localResults.push_back(result);
                                }
                        }
                }

                // 合并结果
#pragma omp critical
                resultFaces.insert(resultFaces.end(), localResults.begin(),
                                   localResults.end());
        }

        //isComputeDist = true;

        try {
                const std::string &outputFile = filePath;
                std::ofstream file(outputFile);
                if (file.is_open()) {
                        file << "Face1ID,Face2ID,MinDistance\n";

                        for (const auto &result : resultFaces) {
                                file << result.face1ID << "," << result.face2ID
                                     << "," << result.minDist << "\n";
                        }

                        file.close();
                        std::cout << "Results saved to: " << outputFile
                                  << std::endl;
                } else {
                        std::cerr << "Unable to open file: " << outputFile
                                  << std::endl;
                }
        } catch (const std::exception &e) {
                std::cerr << "Error writing to file: " << e.what() << std::endl;
        }
}
#endif

//每次计算在上一次结果上追加
void ComputeDistEx(
    Standard_Real min, Standard_Real max,
    std::vector<ResultDistance>& resultFaces, // 输入输出参数，保留之前的结果
    const TopTools_ListOfShape& faces,
    const NCollection_DataMap<TopoDS_Face, Standard_Integer>& face_IDMap,
    const NCollection_DataMap<Standard_Integer, Standard_Integer>& faceID_ComponentIDMap,
    const char* filePath,
    const bool reuseMesh = false
) {
    // 使用哈希表缓存已网格化的面
    static std::unordered_map<TopoDS_Face, bool, TopoDS_FaceHasher> meshedFaces;

    // 面的包围盒映射
    NCollection_DataMap<TopoDS_Face, Bnd_Box> faceBoxMap;

    // 为每个面计算包围盒
    BRepBndLib brepBndLib;
    for (TopTools_ListOfShape::Iterator it(faces); it.More(); it.Next()) {
        const TopoDS_Face& face = TopoDS::Face(it.Value());
        if (face.IsNull())
            continue;

        // 优化1: 重用已有网格
        if (!reuseMesh || meshedFaces.find(face) == meshedFaces.end()) {
            BRepMesh_IncrementalMesh mesher(face, 0.1);
            mesher.Perform();
            meshedFaces[face] = true;
        }

        // 计算并存储面的包围盒
        Bnd_Box bbox;
        brepBndLib.Add(face, bbox);
        faceBoxMap.Bind(face, bbox);
    }

    // 优化2: 使用空间分区预筛选可能的面组合
    std::vector<std::pair<TopoDS_Face, TopoDS_Face>> candidatePairs;

    for (TopTools_ListOfShape::Iterator it1(faces); it1.More(); it1.Next()) {
        const TopoDS_Face& face1 = TopoDS::Face(it1.Value());
        if (face1.IsNull())
            continue;

        Standard_Integer face1ID = face_IDMap.Find(face1);
        Standard_Integer comp1ID = faceID_ComponentIDMap.Find(face1ID);

        // 获取当前面的包围盒
        const Bnd_Box& box1 = faceBoxMap.Find(face1);

        // 从当前面之后开始遍历
        TopTools_ListOfShape::Iterator it2(it1);
        it2.Next();

        for (; it2.More(); it2.Next()) {
            const TopoDS_Face& face2 = TopoDS::Face(it2.Value());
            if (face2.IsNull())
                continue;

            Standard_Integer face2ID = face_IDMap.Find(face2);
            Standard_Integer comp2ID = faceID_ComponentIDMap.Find(face2ID);

            // 跳过同一组件的面
            if (comp1ID == comp2ID)
                continue;

            // 优化3: 包围盒快速排斥
            const Bnd_Box& box2 = faceBoxMap.Find(face2);
            if (BoxDistanceSquared(box1, box2) > max * max)
                continue; // 包围盒距离超过阈值，不可能满足条件

            candidatePairs.push_back({ face1, face2 });
        }
    }

    // 临时存储本次计算的新结果
    std::vector<ResultDistance> newResults;

    // 优化4: 使用并行计算处理候选对
#pragma omp parallel
    {
        std::vector<ResultDistance> localResults;

#pragma omp for nowait
        for (int i = 0; i < candidatePairs.size(); i++) {
            const auto& pair = candidatePairs[i];
            const TopoDS_Face& face1 = pair.first;
            const TopoDS_Face& face2 = pair.second;

            // 重新获取ID(避免线程安全问题)
            Standard_Integer face1ID = face_IDMap.Find(face1);
            Standard_Integer face2ID = face_IDMap.Find(face2);

            // 检查是否已存在相同的面对组合
            bool exists = std::any_of(resultFaces.begin(), resultFaces.end(),
                [face1ID, face2ID](const ResultDistance& rd) {
                    return (rd.face1ID == face1ID && rd.face2ID == face2ID) ||
                        (rd.face1ID == face2ID && rd.face2ID == face1ID);
                });

            if (exists) continue;

            // 计算两面之间的最小距离
            BRepExtrema_DistShapeShape distTool;
            distTool.LoadS1(face1);
            distTool.LoadS2(face2);
            distTool.Perform();

            if (distTool.IsDone() && !distTool.InnerSolution()) {
                Standard_Real distance = distTool.Value();

                // 检查距离是否在指定范围内
                if (distance >= min && distance <= max) {
                    ResultDistance result;
                    result.face1ID = face1ID;
                    result.face2ID = face2ID;
                    result.minDist = distance;
                    localResults.push_back(result);
                }
            }
        }

        // 合并结果
#pragma omp critical
        {
            newResults.insert(newResults.end(), localResults.begin(), localResults.end());
        }
    }

    // 将新结果追加到总结果集
    resultFaces.insert(resultFaces.end(), newResults.begin(), newResults.end());

    // 输出本次新计算的结果到CSV（不包含之前的结果）
    try {
        const std::string& outputFile = filePath;
        std::ofstream file(outputFile);
        if (file.is_open()) {
            file << "Face1ID,Face2ID,MinDistance\n";

            for (const auto& result : newResults) {
                file << result.face1ID << "," << result.face2ID
                    << "," << result.minDist << "\n";
            }

            file.close();
            std::cout << "New results saved to: " << outputFile
                << std::endl;
        }
        else {
            std::cerr << "Unable to open file: " << outputFile
                << std::endl;
        }
    }
    catch (const std::exception& e) {
        std::cerr << "Error writing to file: " << e.what() << std::endl;
    }
}

// 计算面面积的辅助函数
Standard_Real CalculateFaceArea(const TopoDS_Face &face) {
        GProp_GProps props;
        BRepGProp::SurfaceProperties(face, props);
        return props.Mass();
}

gp_Dir CorrectedNormal(const TopoDS_Face &face) {
        // 1. 获取面的几何属性
        BRepAdaptor_Surface surf(face, Standard_False);
        if (surf.GetType() != GeomAbs_Plane) {
                throw std::runtime_error("Only plane faces are supported");
                // std::cout << "Only plane faces are supported" << std::endl;
                // return { 0,0,0 };
        }

        // 2. 获取原始法向量
        gp_Dir rawNormal = surf.Plane().Axis().Direction();
        int faceID = face_IDMap.Find(face);
        /*
        // 调试输出：原始法向量
        std::cout << "\n=== Debugging CorrectedNormal ===" << std::endl;
        std::cout << "Face: " << faceID << std::dec << std::endl;
        std::cout << "Raw Normal (before transform): ("
            << rawNormal.X() << ", "
            << rawNormal.Y() << ", "
            << rawNormal.Z() << ")" << std::endl;
        */
        // 3. 应用面的变换
        TopLoc_Location loc = face.Location();
        if (!loc.IsIdentity()) {
                rawNormal.Transform(loc.Transformation());
                /*
                std::cout << "After transformation: ("
                    << rawNormal.X() << ", "
                    << rawNormal.Y() << ", "
                    << rawNormal.Z() << ")" << std::endl;
                    */
        }

        // 4. 计算面质心（修正部分）
        GProp_GProps props;
        BRepGProp::SurfaceProperties(face, props);
        gp_Pnt faceCenter = props.CentreOfMass();
        /*
        std::cout << "Face center of mass: ("
            << faceCenter.X() << ", "
            << faceCenter.Y() << ", "
            << faceCenter.Z() << ")" << std::endl;
        */
        // 5. 创建测试点
        double safeOffset = 1e-6;
        gp_Pnt testPoint =
            faceCenter.Translated(gp_Vec(rawNormal) * safeOffset);
        /*
        std::cout << "Test point: ("
            << testPoint.X() << ", "
            << testPoint.Y() << ", "
            << testPoint.Z() << ")" << std::endl;
        */
        // 6. 验证法向量方向
        TopoDS_Shape directParent =
            ID_Component.Find(faceID_ComponentIDMap.Find(faceID));
        BRepClass3d_SolidClassifier classifier(directParent, faceCenter,
                                               Precision::Confusion());
        classifier.Perform(testPoint, Precision::Confusion());

        // std::cout << "比较的父实体：" << component_IDMap.Find(directParent)
        // << std::endl;
        if (classifier.State() == TopAbs_IN) {
                // std::cout << "Normal needs reversal (test point is INSIDE)"
                // << std::endl;
                rawNormal.Reverse();
        }

        /*
        // 调试输出：最终修正后的法向量
        std::cout << "Corrected Normal: ("
            << rawNormal.X() << ", "
            << rawNormal.Y() << ", "
            << rawNormal.Z() << ")" << std::endl;
        std::cout << "=== End Debugging ===" << std::endl;
        */
        return rawNormal;
}

void ComputeAngEx(
    Standard_Real minAngle, Standard_Real maxAngle,
    std::vector<ResultAngle>& resultAngle, const TopTools_ListOfShape& faces,
    const NCollection_DataMap<TopoDS_Face, Standard_Integer>& face_IDMap,
    const NCollection_DataMap<Standard_Integer, Standard_Integer>
    & faceID_ComponentIDMap,
    const char* filePath) {

    // Create a local vector to store results for this run
    std::vector<ResultAngle> currentResults;

    // 参数检查
    if (minAngle < 0.0 || maxAngle > 180.0 || minAngle > maxAngle) {
        throw std::invalid_argument(
            "Angle range must be [0, 180] degrees");
    }

    // 构建边-面邻接关系
    TopTools_IndexedDataMapOfShapeListOfShape edgeToFacesMap;
    for (TopTools_ListIteratorOfListOfShape faceIt(faces); faceIt.More();
        faceIt.Next()) {
        const TopoDS_Face& face = TopoDS::Face(faceIt.Value());
        for (TopExp_Explorer edgeExp(face, TopAbs_EDGE); edgeExp.More();
            edgeExp.Next()) {
            const TopoDS_Edge& edge =
                TopoDS::Edge(edgeExp.Current());
            if (!edgeToFacesMap.Contains(edge)) {
                edgeToFacesMap.Add(edge,
                    TopTools_ListOfShape());
            }
            edgeToFacesMap.ChangeFromKey(edge).Append(face);
        }
    }

    // 使用OpenMP并行处理每条边的相邻面
    std::vector<ResultAngle> parallelResults;
#pragma omp parallel
    {
        std::vector<ResultAngle> threadResults;

#pragma omp for nowait
        for (int i = 1; i <= edgeToFacesMap.Extent(); ++i) {
            const TopTools_ListOfShape& adjacentFaces =
                edgeToFacesMap.FindFromIndex(i);
            if (adjacentFaces.Extent() != 2)
                continue;

            // 获取相邻面
            TopTools_ListIteratorOfListOfShape faceIt(adjacentFaces);
            const TopoDS_Face& face1 = TopoDS::Face(faceIt.Value());
            const TopoDS_Face& face2 = TopoDS::Face(adjacentFaces.Last());

            // 检查组件一致性
            int face1ID = face_IDMap.Find(face1);
            int face2ID = face_IDMap.Find(face2);
            int compID1 = faceID_ComponentIDMap.Find(face1ID);
            int compID2 = faceID_ComponentIDMap.Find(face2ID);
            if (compID1 != compID2)
                continue;

            // 检查平面类型
            BRepAdaptor_Surface surf1(face1, Standard_True);
            BRepAdaptor_Surface surf2(face2, Standard_True);
            if (surf1.GetType() != GeomAbs_Plane ||
                surf2.GetType() != GeomAbs_Plane)
                continue;

            // 计算面积确定面ID顺序
            double area1 = CalculateFaceArea(face1);
            double area2 = CalculateFaceArea(face2);
            bool isFace1Smaller = (area1 <= area2);
            int smallerFaceID = isFace1Smaller ? face1ID : face2ID;
            int largerFaceID = isFace1Smaller ? face2ID : face1ID;

            // 计算校正后的法向量和角度
            gp_Dir normal1 = CorrectedNormal(face1);
            gp_Dir normal2 = CorrectedNormal(face2);
            Standard_Real dotProduct = normal1.Dot(normal2);
            dotProduct = Max(-1.0, Min(1.0, dotProduct));
            Standard_Real angleRad = acos(dotProduct);
            Standard_Real angleDeg = angleRad * 180.0 / M_PI;

            // 添加角度方向性检查
            TopTools_IndexedMapOfShape face1Edges;
            TopExp_Explorer edgeExp1(face1, TopAbs_EDGE);
            while (edgeExp1.More()) {
                face1Edges.Add(edgeExp1.Current());
                edgeExp1.Next();
            }

            TopoDS_Edge commonEdge;
            TopExp_Explorer edgeExp2(face2, TopAbs_EDGE);
            while (edgeExp2.More()) {
                const TopoDS_Edge& edge =
                    TopoDS::Edge(edgeExp2.Current());
                if (face1Edges.FindIndex(edge) > 0) {
                    commonEdge = edge;
                    break;
                }
                edgeExp2.Next();
            }

            if (!commonEdge.IsNull()) {
                // 计算边方向向量
                BRepAdaptor_Curve curve(commonEdge);
                double midParam =
                    (curve.FirstParameter() + curve.LastParameter()) /
                    2;
                gp_Vec edgeDir = curve.DN(midParam, 1).Normalized();

                // 计算法向量叉积
                gp_Vec crossProd = gp_Vec(normal1) ^ gp_Vec(normal2);

                // 根据右手定则确定角度方向
                angleDeg = 180.0 - angleDeg; // 转换为补角
            }
            else {
#pragma omp critical
                {
                    std::cerr
                        << "Warning: No common edge found between faces "
                        << face_IDMap.Find(face1) << " and "
                        << face_IDMap.Find(face2)
                        << ", using default angle calculation" << std::endl;
                }
            }

            // 筛选角度范围
            if (angleDeg >= minAngle && angleDeg <= maxAngle) {
                threadResults.push_back(
                    { smallerFaceID, largerFaceID, angleDeg, compID1 });
            }
        }

#pragma omp critical
        {
            parallelResults.insert(parallelResults.end(), threadResults.begin(), threadResults.end());
        }
    }

    // Merge parallel results into current results
    currentResults = std::move(parallelResults);

    // Append current results to the persistent resultAngle vector
    resultAngle.insert(resultAngle.end(), currentResults.begin(), currentResults.end());

    // Write only current results to file
    try {
        const std::string& outputFile = filePath;
        std::ofstream file(outputFile);
        if (file.is_open()) {
            file << "face1ID,face2ID,componentID,Angle\n"
                << std::fixed << std::setprecision(3);

            for (const auto& r : currentResults) {
                file << r.face1ID << "," << r.face2ID << ","
                    << r.componentID << "," << r.angle << "\n";
            }

            file.close();
            std::cout << "Results saved to: " << outputFile
                << std::endl;
        }
        else {
            std::cerr << "Unable to open file: " << outputFile
                << std::endl;
        }
    }
    catch (const std::exception& e) {
        std::cerr << "Error writing to file: " << e.what() << std::endl;
    }
}

#if 0
// 扫掠法填充
Standard_Boolean
PerformVEx1(const std::vector<Standard_Integer> &faceIDs, // 输入面ID数组
            const std::vector<ResultAngle> &resultFaces, // 面夹角关系数据
            const NCollection_DataMap<Standard_Integer, TopoDS_Face>
                &ID_FaceMap, // 面ID到几何面的映射
            const NCollection_DataMap<Standard_Integer, TopoDS_Shape>
                &ID_Component,               // 组件ID到几何体的映射
            const TopoDS_Shape &originModel, // 原始模型
            const char *filePath,
            bool generateSweep = true // 是否生成扫掠体文件
) {
        try {
                std::cout << "generateSweep: " << generateSweep << std::endl;
                // ==================== 1. 初始化清理 ====================
                // ==================== 2. 准备存储容器 ====================
                std::vector<TopoDS_Shape>
                    allSweepResults; // 存储所有生成的扫掠体
                Standard_Integer processedCount = 0; // 成功处理的面计数器

                // ==================== 3. 批量处理每个面 ====================
                for (const auto &faceID : faceIDs) {
                        std::cout << "\n开始处理面 " << faceID << "..."
                                  << std::endl;

                        // 3.1 查找相邻面和夹角信息
                        Standard_Integer neighborFaceID = -1;
                        Standard_Real radianAngle = 0.0;
                        Standard_Real degreeAngle = 0.0;
                        Standard_Integer componentID = -1;
                        bool isAcuteAngle = false;

                        for (const auto &result : resultFaces) {
                                if (result.face1ID == faceID ||
                                    result.face2ID == faceID) {
                                        neighborFaceID =
                                            (result.face1ID == faceID)
                                                ? result.face2ID
                                                : result.face1ID;
                                        degreeAngle = result.angle;
                                        radianAngle =
                                            degreeAngle * M_PI / 180.0;
                                        componentID = result.componentID;
                                        isAcuteAngle = (degreeAngle < 90.0);
                                        break;
                                }
                        }

                        if (neighborFaceID == -1) {
                                std::cerr << "Warning：Not found " << faceID
                                          << " Adjacent face ,find next"
                                          << std::endl;
                                continue;
                        }

                        // 3.2 获取目标面和相邻面几何体
                        if (!ID_FaceMap.IsBound(faceID) ||
                            !ID_FaceMap.IsBound(neighborFaceID)) {
                                std::cerr << "Warning：Not found " << faceID
                                          << " or " << neighborFaceID
                                          << " find next" << std::endl;
                                continue;
                        }

                        const TopoDS_Face &targetFace = ID_FaceMap.Find(faceID);
                        const TopoDS_Face &neighborFace =
                            ID_FaceMap.Find(neighborFaceID);

                        // 3.3 查找公共边
                        TopTools_IndexedMapOfShape targetEdges;
                        for (TopExp_Explorer edgeExp(targetFace, TopAbs_EDGE);
                             edgeExp.More(); edgeExp.Next()) {
                                targetEdges.Add(edgeExp.Current());
                        }

                        TopoDS_Edge commonEdge;
                        for (TopExp_Explorer neighborEdgeExp(neighborFace,
                                                             TopAbs_EDGE);
                             neighborEdgeExp.More(); neighborEdgeExp.Next()) {
                                const TopoDS_Edge &edge =
                                    TopoDS::Edge(neighborEdgeExp.Current());
                                if (targetEdges.FindIndex(edge) > 0) {
                                        commonEdge = edge;
                                        break;
                                }
                        }

                        if (commonEdge.IsNull()) {
                                std::cerr
                                    << "Warning：Not found common edge in "
                                    << faceID << " and " << neighborFaceID
                                    << std::endl;
                                continue;
                        }

                        // 3.4 获取公共边顶点
                        TopTools_IndexedMapOfShape commonVertices;
                        for (TopExp_Explorer vertexExp(commonEdge,
                                                       TopAbs_VERTEX);
                             vertexExp.More(); vertexExp.Next()) {
                                commonVertices.Add(vertexExp.Current());
                        }

                        if (commonVertices.Size() != 2) {
                                std::cerr << "Warning: The common edge must "
                                             "have 2 vertices and faces "
                                          << faceID << " find next"
                                          << std::endl;
                                continue;
                        }

                        gp_Pnt v0 =
                            BRep_Tool::Pnt(TopoDS::Vertex(commonVertices(1)));
                        gp_Pnt v1 =
                            BRep_Tool::Pnt(TopoDS::Vertex(commonVertices(2)));

                        // 3.5 查找相连边并计算长度
                        TopoDS_Edge connectedEdge;
                        for (TopExp_Explorer edgeExp(targetFace, TopAbs_EDGE);
                             edgeExp.More(); edgeExp.Next()) {
                                const TopoDS_Edge &edge =
                                    TopoDS::Edge(edgeExp.Current());
                                if (edge.IsSame(commonEdge))
                                        continue;

                                TopTools_IndexedMapOfShape edgeVertices;
                                for (TopExp_Explorer evExp(edge, TopAbs_VERTEX);
                                     evExp.More(); evExp.Next()) {
                                        edgeVertices.Add(evExp.Current());
                                }

                                if (edgeVertices.Size() < 2)
                                        continue;

                                gp_Pnt e0 = BRep_Tool::Pnt(
                                    TopoDS::Vertex(edgeVertices(1)));
                                gp_Pnt e1 = BRep_Tool::Pnt(
                                    TopoDS::Vertex(edgeVertices(2)));

                                if (e0.IsEqual(v0, 1e-6) ||
                                    e0.IsEqual(v1, 1e-6) ||
                                    e1.IsEqual(v0, 1e-6) ||
                                    e1.IsEqual(v1, 1e-6)) {
                                        connectedEdge = edge;
                                        break;
                                }
                        }

                        if (connectedEdge.IsNull()) {
                                std::cerr
                                    << "Warning: Connection edge not found in "
                                    << faceID << " find next" << std::endl;
                                continue;
                        }

                        Standard_Real edgeLength =
                            BRep_Tool::Pnt(TopExp::FirstVertex(connectedEdge))
                                .Distance(BRep_Tool::Pnt(
                                    TopExp::LastVertex(connectedEdge)));

                        // 3.6 建立局部坐标系
                        gp_Pnt origin = v0;
                        gp_Vec yVec(v0, v1);
                        if (yVec.Magnitude() < Precision::Confusion()) {
                                std::cerr << "Warning: The length of the "
                                             "common edge is zero, face "
                                          << faceID << " skip" << std::endl;
                                continue;
                        }
                        yVec.Normalize();

                        // 查找X轴方向（必须连接原点v0）
                        gp_Vec xVec;
                        for (TopExp_Explorer edgeExp(neighborFace, TopAbs_EDGE);
                             edgeExp.More(); edgeExp.Next()) {
                                const TopoDS_Edge &edge =
                                    TopoDS::Edge(edgeExp.Current());
                                if (edge.IsSame(commonEdge))
                                        continue;

                                gp_Pnt pFirst =
                                    BRep_Tool::Pnt(TopExp::FirstVertex(edge));
                                gp_Pnt pLast =
                                    BRep_Tool::Pnt(TopExp::LastVertex(edge));

                                if (pFirst.IsEqual(origin,
                                                   Precision::Confusion())) {
                                        xVec = gp_Vec(origin, pLast);
                                        break;
                                } else if (pLast.IsEqual(
                                               origin,
                                               Precision::Confusion())) {
                                        xVec = gp_Vec(origin, pFirst);
                                        break;
                                }
                        }

                        if (xVec.Magnitude() < Precision::Confusion()) {
                                std::cerr << "Warning: No edge connecting to "
                                             "the origin was found in face "
                                          << neighborFaceID << " , find next"
                                          << std::endl;
                                continue;
                        }
                        xVec.Normalize();

                        gp_Vec zVec = xVec.Crossed(yVec);
                        zVec.Normalize();

                        // 3.7 定义三个关键点
                        gp_Pnt p1 = origin; // 原点

                        // 点p2：目标面中连接v0的边端点
                        gp_Pnt p2;
                        for (TopExp_Explorer edgeExp(targetFace, TopAbs_EDGE);
                             edgeExp.More(); edgeExp.Next()) {
                                const TopoDS_Edge &edge =
                                    TopoDS::Edge(edgeExp.Current());
                                if (edge.IsSame(commonEdge))
                                        continue;

                                gp_Pnt pFirst =
                                    BRep_Tool::Pnt(TopExp::FirstVertex(edge));
                                gp_Pnt pLast =
                                    BRep_Tool::Pnt(TopExp::LastVertex(edge));

                                if (pFirst.IsEqual(origin,
                                                   Precision::Confusion())) {
                                        p2 = pLast;
                                        break;
                                } else if (pLast.IsEqual(
                                               origin,
                                               Precision::Confusion())) {
                                        p2 = pFirst;
                                        break;
                                }
                        }

                        // 点p3：根据角度类型计算
                        gp_Pnt p3;
                        if (isAcuteAngle) {
                            // 锐角处理：使用修正后的法向量方向
                            try {
                                // 获取相邻面修正后的法向量
                                gp_Dir neighborNormal = CorrectedNormal(neighborFace);

                                // 计算zVec与修正法向量的方向关系
                                Standard_Real dotProduct = zVec.Dot(gp_Vec(neighborNormal));

                                // 确定偏移方向（相同则负方向，不同则正方向）
                                Standard_Real zDirection = (dotProduct > 0) ? -1.0 : 1.0;

                                // 计算偏移距离（保持原三角函数关系）
                                Standard_Real offsetDistance = std::cos(M_PI / 2 - radianAngle) * edgeLength;

                                // 沿Z轴方向偏移
                                p3 = origin.Translated(zVec * zDirection * offsetDistance);

                                /*
                                // 调试输出
                                std::cout << "锐角处理 - 面ID: " << faceID
                                    << " | 法向量: (" << neighborNormal.X() << ", "
                                    << neighborNormal.Y() << ", " << neighborNormal.Z() << ")"
                                    << " | 点积: " << dotProduct
                                    << " | 方向: " << (zDirection > 0 ? "正Z" : "负Z")
                                    << " | 距离: " << offsetDistance << std::endl;
                                */
                            }
                            catch (const std::exception& e) {
                                //std::cerr << "错误: 计算法向量失败 - " << e.what()
                                    //<< " (面 " << neighborFaceID << ")" << std::endl;
                                continue;
                            }
                        }
                        else {
                            // 钝角处理：保持原逻辑（沿X轴负方向偏移）
                            Standard_Real offsetDistance = std::cos(M_PI - radianAngle) * edgeLength;
                            p3 = origin.Translated(xVec * (-offsetDistance));

                            // 调试输出
                            //std::cout << "钝角处理 - 面ID: " << faceID
                                //<< " | 距离: " << offsetDistance << std::endl;
                        }

                        // 3.8 创建三角形面并扫掠
                        TopoDS_Edge e3 = BRepBuilderAPI_MakeEdge(p1, p2);
                        TopoDS_Edge e4 = BRepBuilderAPI_MakeEdge(p2, p3);
                        TopoDS_Edge e5 = BRepBuilderAPI_MakeEdge(p3, p1);

                        TopoDS_Wire wire = BRepBuilderAPI_MakeWire(e3, e4, e5);
                        TopoDS_Face triangleFace =
                            BRepBuilderAPI_MakeFace(wire);

                        // 执行扫掠操作
                        BRepOffsetAPI_MakePipe pipeMaker(
                            BRepBuilderAPI_MakeWire(commonEdge), triangleFace);
                        pipeMaker.Build();

                        if (!pipeMaker.IsDone()) {
                                std::cerr << "Warning: face " << faceID
                                          << " sweep operation failed, skip"
                                          << std::endl;
                                continue;
                        }

                        TopoDS_Shape sweepResult = pipeMaker.Shape();
                        allSweepResults.push_back(sweepResult);
                        processedCount++;

                        std::cout << "generateSweep:" << generateSweep
                                  << std::endl;

                        // 3.9 选择性保存扫掠体文件
                        if (generateSweep) {
                                STEPControl_Writer stepWriter;
                                stepWriter.Transfer(sweepResult,
                                                    STEPControl_AsIs);
                                std::string filename = std::string(filePath) +
                                                       "sweep_result_face" +
                                                       std::to_string(faceID) +
                                                       ".step";
                                std::cout << "filename:" << filename
                                          << std::endl;
                                if (stepWriter.Write(filename.c_str()) !=
                                    IFSelect_RetDone) {
                                        std::cerr << "Warning: Unable to save "
                                                     "sweep for face "
                                                  << faceID << std::endl;
                                } else {
                                        std::cout << "Sweep file generate: "
                                                  << filename << std::endl;
                                }
                        }
                }

                // ==================== 4. 统一融合处理 ====================
                if (allSweepResults.empty()) {
                        std::cerr << "错误：未生成任何有效的扫掠体"
                                  << std::endl;
                        return Standard_False;
                }

                std::cout << "\n开始融合 " << processedCount
                          << " 个扫掠体到原始模型..." << std::endl;

                // 4.1 增量融合所有扫掠体
                TopoDS_Shape fusedModel = originModel;
                for (size_t i = 0; i < allSweepResults.size(); ++i) {
                        BRepAlgoAPI_Fuse fuseAlgo(fusedModel,
                                                  allSweepResults[i]);
                        fuseAlgo.Build();

                        if (!fuseAlgo.IsDone()) {
                                std::cerr << "警告：第 " << i + 1
                                          << " 个扫掠体融合失败" << std::endl;
                                continue;
                        }
                        fusedModel = fuseAlgo.Shape();
                }

                // 4.2 保存最终融合模型（带时间戳版本）
                STEPControl_Writer stepWriter;
                stepWriter.Transfer(fusedModel, STEPControl_AsIs);

                // 获取当前时间并格式化为字符串
                auto now = std::chrono::system_clock::now();
                auto in_time_t = std::chrono::system_clock::to_time_t(now);
                std::tm tm_buf;
                localtime_s(&tm_buf, &in_time_t); // Windows安全版本
                // 对于非Windows系统使用: localtime_r(&in_time_t, &tm_buf);

                std::ostringstream timeStream;
                timeStream << std::put_time(&tm_buf, "%Y%m%d_%H%M%S");
                std::string timeStr = timeStream.str();

                // 构建带时间戳的文件名
                std::string fusedFilename =
                    std::string(filePath) + "fused_model_" + timeStr + ".step";

                fusedFilename = std::string(filePath) + "fused_model.step";

                if (stepWriter.Write(fusedFilename.c_str()) !=
                    IFSelect_RetDone) {
                        // std::cerr << "错误：无法保存最终融合模型" <<
                        // std::endl;
                        return Standard_False;
                }

                std::cout << "处理完成！最终融合模型已保存为：" << fusedFilename
                          << std::endl;
                return Standard_True;

        } catch (const Standard_Failure &e) {
                 std::cerr << "OCCT错误: " << e.GetMessageString() <<
                 std::endl;
                return Standard_False;
        } catch (const std::exception &e) {
                 std::cerr << "系统错误: " << e.what() << std::endl;
                return Standard_False;
        }

}
#endif

#if 0
double CalculateEdgeLength(const TopoDS_Edge& edge) {
    try {
        BRepAdaptor_Curve adaptor(edge);

        // 检查曲线类型
        if (adaptor.GetType() == GeomAbs_OtherCurve) {
            std::cerr << "Error: Unsupported curve type." << std::endl;
            return 0.0;
        }

        // 精确计算简单曲线类型
        if (adaptor.GetType() == GeomAbs_Line) {
            return adaptor.LastParameter() - adaptor.FirstParameter();
        }
        else if (adaptor.GetType() == GeomAbs_Circle) {
            Handle(Geom_Circle) circle = Handle(Geom_Circle)::DownCast(adaptor.Curve().Curve());
            return circle->Circ().Length() * (adaptor.LastParameter() - adaptor.FirstParameter()) / (2 * M_PI);
        }

        // 验证参数范围
        Standard_Real firstParam = adaptor.FirstParameter();
        Standard_Real lastParam = adaptor.LastParameter();
        if (firstParam >= lastParam) {
            std::cerr << "Error: Invalid parameter range." << std::endl;
            return 0.0;
        }

        // 动态确定采样点数
        Standard_Integer nbSegments = Max(20, Min(100,
            (Standard_Integer)((lastParam - firstParam) / 0.1))); // 每0.1单位一个采样点

        GCPnts_UniformAbscissa sampler(adaptor, nbSegments);
        if (!sampler.IsDone() || sampler.NbPoints() < 2) {
            std::cerr << "Error: Sampling failed." << std::endl;
            return 0.0;
        }

        // 计算长度
        double length = 0.0;
        gp_Pnt prevPoint = adaptor.Value(sampler.Parameter(1));

        for (Standard_Integer i = 2; i <= sampler.NbPoints(); i++) {
            gp_Pnt currentPoint = adaptor.Value(sampler.Parameter(i));
            length += prevPoint.Distance(currentPoint);
            prevPoint = currentPoint;
        }

        return length;
    }
    catch (const Standard_Failure& e) {
        std::cerr << "OCCT Exception: " << e.GetMessageString() << std::endl;
        return 0.0;
    }
}
//double CalculateEdgeLengthEx(const TopoDS_Edge& edge) {
//    try {
//        BRepAdaptor_Curve adaptor(edge);
//
//        // 检查曲线类型（跳过无效曲线）
//        if (adaptor.GetType() == GeomAbs_OtherCurve) {
//            std::cerr << "Warning: Unsupported curve type for edge length calculation" << std::endl;
//            return 0.0;
//        }
//
//        // 优化：直接使用 OpenCASCADE 原生函数计算长度（更精确、高效）
//        Standard_Real length = BRep_Tool::Length(edge);
//
//        // 验证长度有效性
//        if (length < 1e-6) {
//            std::cerr << "Warning: Edge length is too small (" << length << ")" << std::endl;
//            return 0.0;
//        }
//
//        return length;
//
//        // 保留原采样逻辑（如需自定义计算可启用，否则用上面的原生接口即可）
//        /*
//        // 验证参数范围
//        Standard_Real firstParam = adaptor.FirstParameter();
//        Standard_Real lastParam = adaptor.LastParameter();
//        if (firstParam >= lastParam - 1e-6) {
//            std::cerr << "Error: Invalid parameter range (" << firstParam << ", " << lastParam << ")" << std::endl;
//            return 0.0;
//        }
//
//        // 动态确定采样点数
//        Standard_Integer nbSegments = Max(20, Min(100,
//            (Standard_Integer)((lastParam - firstParam) / 0.1))); // 每0.1单位一个采样点
//
//        GCPnts_UniformAbscissa sampler(adaptor, nbSegments);
//        if (!sampler.IsDone() || sampler.NbPoints() < 2) {
//            std::cerr << "Error: Sampling failed for edge length calculation" << std::endl;
//            return 0.0;
//        }
//
//        // 计算长度
//        double length = 0.0;
//        gp_Pnt prevPoint = adaptor.Value(sampler.Parameter(1));
//        for (Standard_Integer i = 2; i <= sampler.NbPoints(); i++) {
//            gp_Pnt currentPoint = adaptor.Value(sampler.Parameter(i));
//            length += prevPoint.Distance(currentPoint);
//            prevPoint = currentPoint;
//        }
//        return length;
//        */
//    }
//    catch (const Standard_Failure& e) {
//        std::cerr << "OCCT Exception in CalculateEdgeLength: " << e.GetMessageString() << std::endl;
//        return 0.0;
//    }
//    catch (const std::exception& e) {
//        std::cerr << "Exception in CalculateEdgeLength: " << e.what() << std::endl;
//        return 0.0;
//    }
//    catch (...) {
//        std::cerr << "Unknown Exception in CalculateEdgeLength" << std::endl;
//        return 0.0;
//    }
//}

//扫掠法填充圆锥面
Standard_Boolean
PerformConeEx(const std::vector<Standard_Integer> &conefaceIDs,
              const TopTools_ListOfShape &faces,
              NCollection_DataMap<Standard_Integer, TopoDS_Face> &ID_FaceMap,
              NCollection_DataMap<Standard_Integer, Standard_Integer>
                  &faceID_ComponentIDMap,
              TopoDS_Shape &originModel, const char *filePath,
              bool generateSweep = true) {
        try {
                //TopoDS_Shape finalFusedModel = originModel;
                int isExistCount = 0;

                for (const auto &conefaceID : conefaceIDs) {
                        // 1. 验证圆锥面存在
                        if (!ID_FaceMap.IsBound(conefaceID)) {
                                std::cerr << "Error: Cone face ID "
                                          << conefaceID << " not found."
                                          << std::endl;
                                continue;
                        }

                        // 2. 获取并验证圆锥面类型
                        TopoDS_Face coneFace = ID_FaceMap.Find(conefaceID);
                        Handle(Geom_Surface) surface =
                            BRep_Tool::Surface(coneFace);
                        if (!surface->IsKind(
                                STANDARD_TYPE(Geom_ConicalSurface))) {
                                std::cerr << "Error: Face " << conefaceID
                                          << " is not a conical surface."
                                          << std::endl;
                                isExistCount++;
                                std::cout << "isExistCount: " << isExistCount
                                          << std::endl;
                                continue;
                        }

                        Handle(Geom_ConicalSurface) coneSurface =
                            Handle(Geom_ConicalSurface)::DownCast(surface);

                        // 3. 获取圆锥几何属性
                        gp_Pnt apex = coneSurface->Apex();
                        gp_Dir coneAxis = coneSurface->Axis().Direction();

                        // 4. 提取圆弧边
                        std::vector<TopoDS_Edge> arcEdges;
                        TopExp_Explorer edgeExplorer(coneFace, TopAbs_EDGE);
                        while (edgeExplorer.More()) {
                                const TopoDS_Edge &edge =
                                    TopoDS::Edge(edgeExplorer.Current());
                                Standard_Real first, last;
                                Handle(Geom_Curve) curve =
                                    BRep_Tool::Curve(edge, first, last);
                                if (curve->IsKind(STANDARD_TYPE(Geom_Circle))) {
                                        arcEdges.push_back(edge);
                                }
                                edgeExplorer.Next();
                        }

                        // 5. 验证圆弧边数量
                        if (arcEdges.size() != 2) {
                                std::cerr << "Error: Expected 2 circular "
                                             "edges, found "
                                          << arcEdges.size() << std::endl;
                                continue;
                        }

                        // 6. 确定短圆弧
                        double len1 = 0.0, len2 = 0.0;
                        TopoDS_Edge shortArc, longArc;
                        len1 = CalculateEdgeLength(arcEdges[0]);
                        len2 = CalculateEdgeLength(arcEdges[1]);
                        shortArc = (len1 < len2) ? arcEdges[0] : arcEdges[1];
                        longArc = (len1 > len2) ? arcEdges[0] : arcEdges[1];

                        // 7. 建立局部坐标系
                        TopoDS_Vertex v1, v2;
                        TopExp::Vertices(shortArc, v1, v2);
                        gp_Pnt p1 = BRep_Tool::Pnt(v1);
                        gp_Pnt p2 = BRep_Tool::Pnt(v2);
                        gp_Pnt origin =
                            (p1.Distance(apex) > p2.Distance(apex)) ? p1 : p2;

                        gp_Vec originToApex(origin, apex);
                        double projLength = originToApex.Dot(gp_Vec(coneAxis));
                        gp_Pnt projectionPoint =
                            apex.Translated(gp_Vec(coneAxis) * (-projLength));
                        gp_Vec xVec(origin, projectionPoint);

                        // 8. 处理坐标系退化情况
                        if (xVec.SquareMagnitude() < Precision::Confusion()) {
                                Standard_Real arcFirst, arcLast;
                                Handle(Geom_Curve) arcCurve = BRep_Tool::Curve(
                                    shortArc, arcFirst, arcLast);
                                Handle(Geom_Circle) circle =
                                    Handle(Geom_Circle)::DownCast(arcCurve);
                                gp_Vec tangentVec;
                                circle->D1(arcFirst, origin, tangentVec);
                                xVec = tangentVec.Normalized();
                        } else {
                                xVec.Normalize();
                        }

                        gp_Dir xDir(xVec);
                        gp_Vec yVec = coneAxis.Crossed(xDir);
                        yVec.Normalize();
                        gp_Dir yDir(yVec);
                        gp_Ax3 localSystem(origin, coneAxis, xDir);

                        // 9. 处理相邻边
                        std::vector<TopoDS_Edge> adjacentEdges;
                        TopExp_Explorer edgeExp(coneFace, TopAbs_EDGE);
                        while (edgeExp.More()) {
                                TopoDS_Edge currentEdge =
                                    TopoDS::Edge(edgeExp.Current());
                                TopoDS_Vertex v1, v2;
                                TopExp::Vertices(currentEdge, v1, v2);
                                gp_Pnt p1 = BRep_Tool::Pnt(v1);
                                gp_Pnt p2 = BRep_Tool::Pnt(v2);

                                if (p1.IsEqual(origin,
                                               Precision::Confusion()) ||
                                    p2.IsEqual(origin,
                                               Precision::Confusion())) {
                                        Handle(Geom_Curve) curve;
                                        Standard_Real first, last;
                                        curve = BRep_Tool::Curve(currentEdge,
                                                                 first, last);

                                        if (!curve->IsKind(
                                                STANDARD_TYPE(Geom_Circle))) {
                                                adjacentEdges.push_back(
                                                    currentEdge);
                                        }
                                }

                                edgeExp.Next();
                        }

                        // 10. 扫掠处理每条相邻边
                        for (size_t i = 0; i < adjacentEdges.size(); i++) {
                                TopoDS_Edge currentEdge = adjacentEdges[i];
                                TopoDS_Vertex ev1, ev2;
                                TopExp::Vertices(currentEdge, ev1, ev2);
                                gp_Pnt otherPoint = BRep_Tool::Pnt(
                                    origin.IsEqual(BRep_Tool::Pnt(ev1),
                                                   Precision::Confusion())
                                        ? ev2
                                        : ev1);

                                double edgeLength = origin.Distance(otherPoint);
                                double coneAngle = coneSurface->SemiAngle();
                                gp_Pnt thirdPoint = origin.Translated(
                                    xVec * (-edgeLength * cos(coneAngle)));

                                // 创建三角形
                                TopoDS_Wire wire = BRepBuilderAPI_MakeWire(
                                    BRepBuilderAPI_MakeEdge(origin, otherPoint),
                                    BRepBuilderAPI_MakeEdge(otherPoint,
                                                            thirdPoint),
                                    BRepBuilderAPI_MakeEdge(thirdPoint,
                                                            origin));
                                TopoDS_Face triangleFace =
                                    BRepBuilderAPI_MakeFace(wire);

                                // 扫掠
                                BRepOffsetAPI_MakePipe pipeMaker(
                                    BRepBuilderAPI_MakeWire(shortArc),
                                    triangleFace);
                                pipeMaker.Build();
                                if (!pipeMaker.IsDone()) {
                                        std::cerr
                                            << "Error: Pipe failed for edge "
                                            << i << std::endl;
                                        continue;
                                }
                                TopoDS_Shape sweepShape = pipeMaker.Shape();

                                // 选择性保存扫掠体
                                if (generateSweep) {
                                        STEPControl_Writer writer;
                                        writer.Transfer(sweepShape,
                                                        STEPControl_AsIs);
                                        std::string sweepFile =
                                            std::string(filePath) +
                                            "solid_" +
                                            std::to_string(conefaceID) +
                                            ".step";
                                        writer.Write(sweepFile.c_str());
                                }

                                // 增量融合
                                BRepAlgoAPI_Fuse fuse(originModel,
                                                      sweepShape);
                                if (fuse.IsDone()) {
                                    originModel = fuse.Shape();
                                       // originModel = finalFusedModel;
                                }
                        }
                }

                // std::cout << "isExistCount: " << isExistCount << std::endl;
                if (isExistCount == conefaceIDs.size()) {
                        std::cout << "Error: There is no cone surface"
                                  << std::endl;
                        return Standard_False;
                }

                // 保存最终结果
                auto now = std::chrono::system_clock::now();
                std::time_t time = std::chrono::system_clock::to_time_t(now);
                std::tm tm;
                localtime_s(&tm, &time);
                char timestamp[20];
                std::strftime(timestamp, sizeof(timestamp), "%Y%m%d_%H%M%S",
                              &tm);

                STEPControl_Writer finalWriter;
                finalWriter.Transfer(originModel, STEPControl_AsIs);
                std::string fusedFile = std::string(filePath) +
                                        "fused_model_cone_" +
                                        std::string(timestamp) + ".step";

                fusedFile = std::string(filePath) + "fused_model.step";

                if (finalWriter.Write(fusedFile.c_str()) != IFSelect_RetDone) {
                        std::cerr << "Error: Failed to save final fused model"
                                  << std::endl;
                        return Standard_False;
                } else {
                        std::cout
                            << "Successfully saved final model: " << fusedFile
                            << std::endl;
                        return Standard_True;
                }
        } catch (const Standard_Failure &e) {
                std::cerr << "OCCT Error: " << e.GetMessageString()
                          << std::endl;
        } catch (...) {
                std::cerr << "Unknown error occurred." << std::endl;
        }
}
#endif

// 方向检测与校正函数
bool CheckAndAlignWireDirection(const TopoDS_Wire& wire1, TopoDS_Wire& wire2) {
    std::cout << "调用了CheckAndAlignWireDirection" << std::endl;
    // 获取首尾顶点
    TopoDS_Vertex w1First, w1Last, w2First, w2Last;
    TopExp::Vertices(wire1, w1First, w1Last);
    TopExp::Vertices(wire2, w2First, w2Last);

    // 计算方向匹配度
    double distSameDir = BRep_Tool::Pnt(w1First).Distance(BRep_Tool::Pnt(w2First)) +
        BRep_Tool::Pnt(w1Last).Distance(BRep_Tool::Pnt(w2Last));

    double distOppositeDir = BRep_Tool::Pnt(w1First).Distance(BRep_Tool::Pnt(w2Last)) +
        BRep_Tool::Pnt(w1Last).Distance(BRep_Tool::Pnt(w2First));

    // 需要反转的情况
    if (distOppositeDir < distSameDir) {
        wire2.Reverse();
        return true;
    }
    return true;
}


#if 0
//投影法填充圆锥面
void PerformConeEx1(
    const std::vector<Standard_Integer> conefaceIDs,
    const NCollection_DataMap<Standard_Integer, TopoDS_Face> ID_coneFaceMap,
    const NCollection_DataMap<Standard_Integer, Standard_Integer> faceID_ComponentIDMap,
    const NCollection_DataMap<Standard_Integer, TopoDS_Shape> ID_Component,
    TopoDS_Shape& originModel,
    const char* filePath,
    bool isSeparate)
{
    // 输入检查（保持不变）
    if (conefaceIDs.empty() || ID_coneFaceMap.IsEmpty()) {
        std::cerr << "错误: 输入数据无效" << std::endl;
        return;
    }

    // 计算模型包围盒（保持不变）
    Bnd_Box modelBBox;
    BRepBndLib::Add(originModel, modelBBox);
    double expansionFactor = sqrt(modelBBox.SquareExtent()) * 1.0;
    if (expansionFactor < Precision::Confusion()) {
        expansionFactor = 100.0;
    }

    // 存储组件更新映射（保持不变）
    NCollection_DataMap<TopoDS_Shape, TopoDS_Shape> componentReplacementMap;
    NCollection_DataMap<Standard_Integer, NCollection_List<TopoDS_Shape>> componentLoftsMap;

    // 处理每个圆锥面
    for (const Standard_Integer conefaceID : conefaceIDs) {
        if (!ID_coneFaceMap.IsBound(conefaceID)) {
            std::cerr << "警告: 圆锥面ID " << conefaceID << " 未找到，跳过" << std::endl;
            continue;
        }

        const TopoDS_Face& coneFace = ID_FaceMap.Find(conefaceID);

        // 1. 验证是否为圆锥面（保持不变）
        Handle(Geom_Surface) surface = BRep_Tool::Surface(coneFace);
        if (!surface->IsKind(STANDARD_TYPE(Geom_ConicalSurface))) {
            std::cerr << "警告: 面 " << conefaceID << " 不是圆锥面，跳过" << std::endl;
            continue;
        }

        // 获取圆锥几何属性（保持不变）
        Handle(Geom_ConicalSurface) coneSurface = Handle(Geom_ConicalSurface)::DownCast(surface);
        gp_Pnt apex = coneSurface->Apex();
        gp_Dir axisDir = coneSurface->Axis().Direction();

        // 2. 提取圆弧边（保持不变）
        std::vector<TopoDS_Edge> arcEdges;
        TopExp_Explorer edgeExplorer(coneFace, TopAbs_EDGE);
        while (edgeExplorer.More()) {
            const TopoDS_Edge& edge = TopoDS::Edge(edgeExplorer.Current());
            Standard_Real first, last;
            Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);
            if (!curve.IsNull() && curve->IsKind(STANDARD_TYPE(Geom_Circle))) {
                arcEdges.push_back(edge);
            }
            edgeExplorer.Next();
        }

        // 3. 根据圆弧边数量选择投影面
        if (arcEdges.empty()) {
            std::cerr << "Warning: Conical surface " << conefaceID << " no rounded edges, skip" << std::endl;
            continue;
        }

        Handle(Geom_Plane) projPlane;
        TopoDS_Wire targetWire = BRepTools::OuterWire(coneFace);
        ShapeFix_Wire wireFixer;
        wireFixer.Load(targetWire);
        wireFixer.Perform();
        targetWire = wireFixer.Wire();

        if (arcEdges.size() == 2) {
            // 双圆弧边处理 - 修改为固定使用短圆弧所在平面
            double len1 = CalculateEdgeLength(arcEdges[0]);
            double len2 = CalculateEdgeLength(arcEdges[1]);
            TopoDS_Edge shortArc = (len1 < len2) ? arcEdges[0] : arcEdges[1];

            // 输出短圆弧长度信息
            double shortArcLength = (len1 < len2) ? len1 : len2;
            double longArcLength = (len1 < len2) ? len2 : len1;
            std::cout << "圆锥面 " << conefaceID << " 的短圆弧长度: " << shortArcLength << std::endl;
            std::cout << "圆锥面 " << conefaceID << " 的短圆弧长度: " << longArcLength << std::endl;

            // 获取短圆弧几何数据
            Standard_Real arcFirst, arcLast;
            Handle(Geom_Curve) shortArcCurve = BRep_Tool::Curve(shortArc, arcFirst, arcLast);
            Handle(Geom_Circle) shortArcCircle = Handle(Geom_Circle)::DownCast(shortArcCurve);
            if (!shortArcCircle.IsNull()) {
                projPlane = new Geom_Plane(shortArcCircle->Position());
            }
        }
        else if (arcEdges.size() == 1) {
            continue; // 单圆弧边处理保持不变（跳过）
        }

        // 检查投影平面有效性
        if (projPlane.IsNull()) {
            std::cerr << "Error: Unable to create a valid projection plane for conical surface " << conefaceID << std::endl;
            continue;
        }

        // 4. 创建扩展投影面
        gp_Pln planeGeometry = projPlane->Pln();
        gp_Pnt center = planeGeometry.Location();
        double actualExpansion = (arcEdges.size() == 1) ? expansionFactor * 1.5 : expansionFactor;
        gp_Pnt corner1 = center.Translated(gp_Vec(-actualExpansion, -actualExpansion, 0));
        gp_Pnt corner2 = center.Translated(gp_Vec(actualExpansion, actualExpansion, 0));
        BRepBuilderAPI_MakeFace largePlane(planeGeometry, corner1.X(), corner2.X(), corner1.Y(), corner2.Y());

        // 5. 生成投影线框
        TopoDS_Wire projectedWire;
        try {
            gp_Dir projDir = (arcEdges.size() == 1) ?
                axisDir.Reversed() :
                projPlane->Axis().Direction().Reversed();

            BRepProj_Projection projector(targetWire, largePlane.Face(), projDir);
            BRepBuilderAPI_MakeWire wireMaker;
            for (; projector.More(); projector.Next()) {
                wireMaker.Add(projector.Current());
            }
            projectedWire = wireMaker.Wire();

            // 修复线框
            ShapeFix_Wire projFixer;
            projFixer.Load(projectedWire);
            projFixer.FixConnected();
            projFixer.Perform();
            projectedWire = projFixer.Wire();

            if (!CheckAndAlignWireDirection(targetWire, projectedWire)) {
                std::cerr << "Warning: Unable to correct wireframe orientation, skip" << std::endl;
                continue;
            }
        }
        catch (...) {
            std::cerr << "Warning: Projection wireframe generation failed, skip" << std::endl;
            continue;
        }

        // 6. 执行放样
        try {
            BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
            loftGenerator.AddWire(targetWire);
            loftGenerator.AddWire(projectedWire);

            // 设置放样参数
            if (arcEdges.size() == 1) {
                // 尖顶圆锥使用保守参数
                loftGenerator.SetMaxDegree(3);
                loftGenerator.SetParType(Approx_ChordLength);
            }
            else {
                loftGenerator.SetMaxDegree(5);
                loftGenerator.SetParType(Approx_ChordLength);
            }

            loftGenerator.Build();
            if (!loftGenerator.IsDone()) {
                throw Standard_Failure("放样失败");
            }

            // 保存独立文件
            if (isSeparate) {
                std::string stepFilename = std::string(filePath) +
                    "solid_" + std::to_string(conefaceID) + ".step";

                STEPControl_Writer stepWriter;
                stepWriter.Transfer(loftGenerator.Shape(), STEPControl_AsIs);
                stepWriter.Write(stepFilename.c_str());
            }

            // 记录到组件
            if (faceID_ComponentIDMap.IsBound(conefaceID)) {
                Standard_Integer componentId = faceID_ComponentIDMap.Find(conefaceID);
                if (!componentLoftsMap.IsBound(componentId)) {
                    componentLoftsMap.Bind(componentId, NCollection_List<TopoDS_Shape>());
                }
                componentLoftsMap(componentId).Append(loftGenerator.Shape());
            }
        }
        catch (...) {
            std::cerr << "Warning: Layout operation failed, skip" << std::endl;
        }
    }

    // 7. 组件融合
    for (NCollection_DataMap<Standard_Integer, NCollection_List<TopoDS_Shape>>::Iterator it(componentLoftsMap);
        it.More(); it.Next()) {
        Standard_Integer componentId = it.Key();
        const TopoDS_Shape& targetComponent = ID_Component.Find(componentId);
        const NCollection_List<TopoDS_Shape>& loftShapes = it.Value();

        if (loftShapes.IsEmpty()) continue;

        // 合并放样体
        TopoDS_Shape combinedLoft = loftShapes.First();
        for (NCollection_List<TopoDS_Shape>::Iterator loftIt(loftShapes); loftIt.More(); loftIt.Next()) {
            if (!loftIt.Value().IsSame(combinedLoft)) {
                BRepAlgoAPI_Fuse fuser(combinedLoft, loftIt.Value());
                if (fuser.IsDone()) {
                    combinedLoft = fuser.Shape();
                }
            }
        }

        // 与原始组件融合
        BRepAlgoAPI_Fuse finalFuser(targetComponent, combinedLoft);
        if (finalFuser.IsDone()) {
            componentReplacementMap.Bind(targetComponent, finalFuser.Shape());
        }
    }

    // 8. 模型更新与导出
    if (!componentReplacementMap.IsEmpty()) {
        BRepTools_ReShape reshapper;
        for (NCollection_DataMap<TopoDS_Shape, TopoDS_Shape>::Iterator it(componentReplacementMap);
            it.More(); it.Next()) {
            reshapper.Replace(it.Key(), it.Value());
        }
        originModel = reshapper.Apply(originModel);
    }

    // 保存最终模型
    std::string fusedFilename = std::string(filePath) + "fused_model.step";
    STEPControl_Writer writer;
    writer.Transfer(originModel, STEPControl_AsIs);
    writer.Write(fusedFilename.c_str());
}
#endif

#if 0
//判定面是否为平面
bool FaceType(
    Standard_Integer faceID, const TopTools_ListOfShape &faces,
    const NCollection_DataMap<Standard_Integer, TopoDS_Face> &ID_FaceMap) {
        // 检查ID是否存在于映射中
        if (!ID_FaceMap.IsBound(faceID)) {
                std::cout << "ID not found" << std::endl;
                return false;
        }

        // 获取对应面
        const TopoDS_Face &face = ID_FaceMap.Find(faceID);

        // 使用BRepAdaptor_Surface判断面类型
        BRepAdaptor_Surface adaptor(face);
        return adaptor.GetType() == GeomAbs_Plane;
}
#endif

void DebugFile() {
        std::ofstream debugFile("DebugFile1.txt");
        if (!debugFile.is_open()) {
                std::cerr << "Failed to create DebugFile.txt" << std::endl;
                // return;
        }

        debugFile << "================= Debug Information =================\n";

        debugFile << "\n--- vector<int> facesID ---\n";
        for (size_t i = 0; i < facesID.size(); ++i) {
                debugFile << "Index " << i << ": " << facesID[i] << "\n";
        }

        debugFile << "\n--- vector<int> componentsID ---\n";
        for (size_t i = 0; i < componentsID.size(); ++i) {
                debugFile << "Index " << i << ": " << componentsID[i] << "\n";
        }

        debugFile << "\n--- face_IDMap ---\n";
        debugFile << "Size: " << face_IDMap.Extent() << "\n";

        debugFile << "\n--- ID_FaceMap ---\n";
        debugFile << "Size: " << ID_FaceMap.Extent() << "\n";

        debugFile << "\n--- component_IDMap ---\n";
        debugFile << "Size: " << component_IDMap.Extent() << "\n";

        debugFile << "\n--- ID_Component ---\n";
        debugFile << "Size: " << ID_Component.Extent() << "\n";

        debugFile << "\n--- ID_Component1 ---\n";
        debugFile << "Size: " << ID_Component1.Extent() << "\n";

        debugFile << "\n--- faceID_ComponentIDMap ---\n";
        debugFile << "Size: " << faceID_ComponentIDMap.Extent() << "\n";

        debugFile << "\n--- TopTools_ListOfShape faces ---\n";
        debugFile << "Size: " << faces.Extent() << "\n";

        debugFile << "\n--- TopTools_ListOfShape components ---\n";
        debugFile << "Size: " << components.Extent() << "\n";

        debugFile << "\n--- std::vector<ResultDistance> resultDist ---\n";
        debugFile << "Size: " << resultDist.size() << "\n";

        debugFile << "\n--- std::vector<ResultAngle> resultAngle ---\n";
        debugFile << "Size: " << resultAngle.size() << "\n";

        debugFile << "\n--- std::vector<ResultPair> resultParallel ---\n";
        debugFile << "Size: " << resultParallel.size() << "\n";

        debugFile << "TopoDS_Shape originShape "
                  << (originShape.IsNull() ? "Not Exist(IsNull)" : "Exist")
                  << "\n";

        debugFile << "\n================= Debug End =================\n";
        debugFile.close();
        std::cout << "Debug information saved to DebugFile.txt" << std::endl;
}

#if 0
void clearOld(const char *filePath, bool isClearSweep = true,
              bool isClearFused = true) {
        std::string cmd =
            std::string("del /Q \"") + filePath + "sweep_result_*\" > nul 2>&1";

        std::cout << cmd;
        system(cmd.c_str());
        if (isClearSweep) {
                std::string cmd = std::string("del /Q \"") + filePath +
                                  "sweep_result_*\" > nul 2>&1";
                std::cout << cmd;
                system(cmd.c_str());
        }
        if (isClearFused) {
                std::string cmd = std::string("del /Q \"") + filePath +
                                  "fused_model_*\" > nul 2>&1";
                system(cmd.c_str());
        }
}
#endif

#if 0
void FindFacingParallelFacesEx1(
    Standard_Real angularTolerance,
    Standard_Real areaTolerance,
    const TopTools_ListOfShape& faces,
    std::vector<ResultPair>& resultParallel,
    const NCollection_DataMap<TopoDS_Face, Standard_Integer>& face_IDMap,
    const NCollection_DataMap<Standard_Integer, Standard_Integer>& faceID_ComponentIDMap,
    const NCollection_DataMap<Standard_Integer, TopoDS_Shape>& ID_Component,
    const char* outputFileName,
    Standard_Real minDistance = 0.0,
    Standard_Real maxDistance = std::numeric_limits<Standard_Real>::max())
{
    // ==================== 0. 组件级包围盒预筛选（可选优化） ====================
    bool useBBoxFilter = false;
    NCollection_DataMap<Standard_Integer, Bnd_Box> componentBBoxes;

    // 检查是否启用包围盒筛选（当组件数量较多且maxDistance较小时有效）
    if (ID_Component.Size() > 10 && maxDistance < 1e6) {
        useBBoxFilter = true;
        for (NCollection_DataMap<Standard_Integer, TopoDS_Shape>::Iterator it(ID_Component); it.More(); it.Next()) {
            Bnd_Box bbox;
            BRepBndLib::AddOptimal(it.Value(), bbox);
            componentBBoxes.Bind(it.Key(), bbox);
        }
        std::cout << "Enabled component-level bounding box pre-filtering." << std::endl;
    }

    // ==================== 1. 预处理阶段 ====================
    std::vector<TopoDS_Face> validFaces;
    std::vector<Standard_Integer> faceIDs;
    std::vector<Standard_Integer> compIDs;
    std::vector<gp_Dir> normals;
    std::vector<gp_Pnt> centers;
    std::vector<Standard_Real> areas;  // 新增：存储每个面的面积

    // 预分配内存
    validFaces.reserve(faces.Size());
    faceIDs.reserve(faces.Size());
    compIDs.reserve(faces.Size());
    normals.reserve(faces.Size());
    centers.reserve(faces.Size());
    areas.reserve(faces.Size());

    // 过滤非平面面并预处理数据
    for (TopTools_ListOfShape::Iterator it(faces); it.More(); it.Next()) {
        const TopoDS_Face& face = TopoDS::Face(it.Value());
        if (face.IsNull()) continue;

        // 显式检查是否为平面
        BRepAdaptor_Surface adaptor(face);
        if (adaptor.GetType() != GeomAbs_Plane) continue;

        // 计算法向量和中心点
        // 使用OCCT自带方法获取法向量
        gp_Dir normal;
        try {
            // 方法1：直接从平面获取法向量（最快）
            if (adaptor.GetType() == GeomAbs_Plane) {
                gp_Pln plane = adaptor.Plane();
                normal = plane.Axis().Direction();

                // 考虑面的方向性
                if (face.Orientation() == TopAbs_REVERSED) {
                    normal.Reverse();
                }
            }
        }
        catch (...) {
            normal = gp_Dir(0, 0, 1); // 失败时返回默认法向量
        }
        GProp_GProps props;
        BRepGProp::SurfaceProperties(face, props);
        gp_Pnt center = props.CentreOfMass();

        // 计算面面积
        GProp_GProps areaProps;
        BRepGProp::SurfaceProperties(face, areaProps);
        Standard_Real area = areaProps.Mass();

        // 获取ID映射
        Standard_Integer faceID = face_IDMap.Find(face);
        Standard_Integer compID = faceID_ComponentIDMap.Find(faceID);


        validFaces.push_back(face);
        faceIDs.push_back(faceID);
        compIDs.push_back(compID);
        normals.push_back(normal);
        centers.push_back(center);
        areas.push_back(area);
    }

    const Standard_Integer faceCount = validFaces.size();
    resultParallel.clear();
    resultParallel.reserve(faceCount * faceCount / 4);

    // ==================== 2. 并行检测阶段 ====================
#pragma omp parallel
    {
        std::vector<ResultPair> localResults;
#pragma omp single
        {
            std::cout << "当前并行线程数: " << omp_get_num_threads() << std::endl;
        }
#pragma omp for schedule(dynamic)
        for (Standard_Integer i = 0; i < faceCount; i++) {
            const Standard_Integer face1ID = faceIDs[i];
            const Standard_Integer comp1ID = compIDs[i];
            const gp_Dir& normal1 = normals[i];
            const gp_Pnt& center1 = centers[i];
            const Standard_Real area1 = areas[i];  // 获取面1的面积
            Bnd_Box bbox1;

            if (!useBBoxFilter && maxDistance < 1e6) {
                BRepBndLib::AddOptimal(validFaces[i], bbox1);
            }

            BRepExtrema_DistShapeShape distTool;

            for (Standard_Integer j = i + 1; j < faceCount; j++) {
                const Standard_Integer face2ID = faceIDs[j];
                const Standard_Integer comp2ID = compIDs[j];


                // 条件0：组件级包围盒筛选
                if (useBBoxFilter) {
                    const Bnd_Box& bboxComp1 = componentBBoxes.Find(comp1ID);
                    const Bnd_Box& bboxComp2 = componentBBoxes.Find(comp2ID);
                    if (bboxComp1.Distance(bboxComp2) > maxDistance) {
                        continue;
                    }
                }
                // 条件0a：面级包围盒筛选
                else if (maxDistance < 1e6) {
                    Bnd_Box bbox2;
                    BRepBndLib::AddOptimal(validFaces[j], bbox2);
                    if (bbox1.Distance(bbox2) > maxDistance) {
                        continue;
                    }
                }

                // 条件1：不同组件
                if (comp1ID == comp2ID) {
                    continue;
                }

                // 条件2：法向量相反
                const gp_Dir& normal2 = normals[j];
                if (!normal1.IsOpposite(normal2, angularTolerance)) {
                    continue;
                }

                // 条件3：位置相对性
                gp_Vec relativeVec(center1, centers[j]);
                if (relativeVec.Dot(gp_Vec(normal1)) <= 0) {
                    continue;
                }

                // 新增条件4：b相对于a的位置仅有a法向量方向的偏移
                gp_Vec normalVec1(normal1);

                // 计算相对向量在法向量方向的分量
                Standard_Real parallelComponent = relativeVec.Dot(normalVec1);

                // 计算横向偏移量（应接近0）
                Standard_Real transverseOffset = relativeVec.CrossMagnitude(normalVec1);

                // 如果横向偏移超过容差，跳过（容差可设为maxDistance的1%或其他合适值）
                if (transverseOffset > maxDistance * 0.01) {
                    continue;
                }

                // 新增条件5：面积差满足容差
                const Standard_Real area2 = areas[j];
                if (std::abs(area1 - area2) > areaTolerance) {
                    continue;
                }

                // 精确距离计算
                distTool.LoadS1(validFaces[i]);
                distTool.LoadS2(validFaces[j]);
                distTool.Perform();

                if (distTool.IsDone() && !distTool.InnerSolution()) {
                    const Standard_Real distance = distTool.Value();
                    if (distance >= minDistance && distance <= maxDistance) {
                        //localResults.push_back({ face1ID, face2ID, distance, center1, centers[j], normal1, normal2 });
                        localResults.push_back({ face1ID, face2ID, distance});
                    }
                }
            }
        }

#pragma omp critical
        resultParallel.insert(resultParallel.end(), localResults.begin(), localResults.end());
    }

    // ==================== 3. 结果后处理 ====================
    std::sort(resultParallel.begin(), resultParallel.end(),
        [](const ResultPair& a, const ResultPair& b) {
            return (a.face1ID != b.face1ID) ?
                (a.face1ID < b.face1ID) :
                (a.face2ID < b.face2ID);
        });

    // ==================== 4. 结果保存 ====================
    if (outputFileName != nullptr) {
        std::ofstream outFile(outputFileName);
        if (outFile.is_open()) {
            outFile << "Face1ID,Face2ID,Distance\n";
            for (const auto& pair : resultParallel) {
                outFile << pair.face1ID << ","
                    << pair.face2ID << ","
                    << pair.distance << "\n";
            }
        }
    }
}
#endif

//结果追加而非清空
void FindFacingParallelFacesEx2(
        Standard_Real angularTolerance,
        Standard_Real areaTolerance,
        const TopTools_ListOfShape& faces,
        NCollection_DataMap<Standard_Integer, ResultPair>& resultsParallel,  // 修改为DataMap
        const NCollection_DataMap<TopoDS_Face, Standard_Integer>& face_IDMap,
        const NCollection_DataMap<Standard_Integer, Standard_Integer>& faceID_ComponentIDMap,
        const NCollection_DataMap<Standard_Integer, TopoDS_Shape>& ID_Component,
        const char* outputFileName,
        Standard_Real minDistance = 0.0,
        Standard_Real maxDistance = std::numeric_limits<Standard_Real>::max())
{
    // ==================== 0. 组件级包围盒预筛选（可选优化） ====================
    bool useBBoxFilter = false;
    NCollection_DataMap<Standard_Integer, Bnd_Box> componentBBoxes;

    if (ID_Component.Size() > 10 && maxDistance < 1e6) {
        useBBoxFilter = true;
        for (NCollection_DataMap<Standard_Integer, TopoDS_Shape>::Iterator it(ID_Component); it.More(); it.Next()) {
            Bnd_Box bbox;
            BRepBndLib::AddOptimal(it.Value(), bbox);
            componentBBoxes.Bind(it.Key(), bbox);
        }
        std::cout << "Enabled component-level bounding box pre-filtering." << std::endl;
    }

    // ==================== 1. 预处理阶段 ====================
    std::vector<TopoDS_Face> validFaces;
    std::vector<Standard_Integer> faceIDs;
    std::vector<Standard_Integer> compIDs;
    std::vector<gp_Dir> normals;
    std::vector<gp_Pnt> centers;
    std::vector<Standard_Real> areas;

    validFaces.reserve(faces.Size());
    faceIDs.reserve(faces.Size());
    compIDs.reserve(faces.Size());
    normals.reserve(faces.Size());
    centers.reserve(faces.Size());
    areas.reserve(faces.Size());

    for (TopTools_ListOfShape::Iterator it(faces); it.More(); it.Next()) {
        const TopoDS_Face& face = TopoDS::Face(it.Value());
        if (face.IsNull()) continue;

        BRepAdaptor_Surface adaptor(face);
        if (adaptor.GetType() != GeomAbs_Plane) continue;

        gp_Dir normal;
        try {
            if (adaptor.GetType() == GeomAbs_Plane) {
                gp_Pln plane = adaptor.Plane();
                normal = plane.Axis().Direction();
                if (face.Orientation() == TopAbs_REVERSED) {
                    normal.Reverse();
                }
            }
        }
        catch (...) {
            normal = gp_Dir(0, 0, 1);
        }

        GProp_GProps props;
        BRepGProp::SurfaceProperties(face, props);
        gp_Pnt center = props.CentreOfMass();

        GProp_GProps areaProps;
        BRepGProp::SurfaceProperties(face, areaProps);
        Standard_Real area = areaProps.Mass();

        Standard_Integer faceID = face_IDMap.Find(face);
        Standard_Integer compID = faceID_ComponentIDMap.Find(faceID);

        validFaces.push_back(face);
        faceIDs.push_back(faceID);
        compIDs.push_back(compID);
        normals.push_back(normal);
        centers.push_back(center);
        areas.push_back(area);
    }

    const Standard_Integer faceCount = validFaces.size();
    resultsParallel.Clear();  // 使用Clear()代替clear()

    // ==================== 2. 并行检测阶段 ====================
#pragma omp parallel
    {
        NCollection_DataMap<Standard_Integer, ResultPair> localResults;  // 线程局部结果

#pragma omp single
        {
            std::cout << "当前并行线程数: " << omp_get_num_threads() << std::endl;
        }

#pragma omp for schedule(dynamic)
        for (Standard_Integer i = 0; i < faceCount; i++) {
            const Standard_Integer face1ID = faceIDs[i];
            const Standard_Integer comp1ID = compIDs[i];
            const gp_Dir& normal1 = normals[i];
            const gp_Pnt& center1 = centers[i];
            const Standard_Real area1 = areas[i];
            Bnd_Box bbox1;

            if (!useBBoxFilter && maxDistance < 1e6) {
                BRepBndLib::AddOptimal(validFaces[i], bbox1);
            }

            BRepExtrema_DistShapeShape distTool;

            for (Standard_Integer j = i + 1; j < faceCount; j++) {
                const Standard_Integer face2ID = faceIDs[j];
                const Standard_Integer comp2ID = compIDs[j];

                if (useBBoxFilter) {
                    const Bnd_Box& bboxComp1 = componentBBoxes.Find(comp1ID);
                    const Bnd_Box& bboxComp2 = componentBBoxes.Find(comp2ID);
                    if (bboxComp1.Distance(bboxComp2) > maxDistance) {
                        continue;
                    }
                }
                else if (maxDistance < 1e6) {
                    Bnd_Box bbox2;
                    BRepBndLib::AddOptimal(validFaces[j], bbox2);
                    if (bbox1.Distance(bbox2) > maxDistance) {
                        continue;
                    }
                }

                if (comp1ID == comp2ID) {
                    continue;
                }

                const gp_Dir& normal2 = normals[j];
                if (!normal1.IsOpposite(normal2, angularTolerance)) {
                    continue;
                }

                gp_Vec relativeVec(center1, centers[j]);
                if (relativeVec.Dot(gp_Vec(normal1)) <= 0) {
                    continue;
                }

                gp_Vec normalVec1(normal1);
                Standard_Real transverseOffset = relativeVec.CrossMagnitude(normalVec1);

                if (transverseOffset > maxDistance * 0.01) {
                    continue;
                }

                const Standard_Real area2 = areas[j];
                if (std::abs(area1 - area2) > areaTolerance) {
                    continue;
                }

                distTool.LoadS1(validFaces[i]);
                distTool.LoadS2(validFaces[j]);
                distTool.Perform();

                if (distTool.IsDone() && !distTool.InnerSolution()) {
                    const Standard_Real distance = distTool.Value();
                    if (distance >= minDistance && distance <= maxDistance) {
                        ResultPair pair;
                        pair.face1ID = face1ID;
                        pair.face2ID = face2ID;
                        pair.distance = distance;
                        //pair.center1 = center1;
                        //pair.center2 = centers[j];
                        //pair.normal1 = normal1;
                        //pair.normal2 = normal2;

                        // 双向存储：以face1ID和face2ID分别作为键值
                        if (!localResults.IsBound(face1ID)) {
                            localResults.Bind(face1ID, pair);
                        }
                        if (!localResults.IsBound(face2ID)) {
                            localResults.Bind(face2ID, pair);
                        }
                    }
                }
            }
        }

        // 合并线程局部结果到全局结果
#pragma omp critical
        {
            for (NCollection_DataMap<Standard_Integer, ResultPair>::Iterator it(localResults); it.More(); it.Next()) {
                if (!resultsParallel.IsBound(it.Key())) {
                    resultsParallel.Bind(it.Key(), it.Value());
                }
            }
        }
    }

    // ==================== 3. 结果后处理 ====================
    // 不再需要排序，因为结果存储在DataMap中

    // ==================== 4. 结果保存 ====================
    if (outputFileName != nullptr) {
        std::ofstream outFile(outputFileName);
        if (outFile.is_open()) {
            outFile << "Face1ID,Face2ID,Distance\n";

            // 使用set去重，避免因为双向存储导致重复输出
            std::set<std::pair<Standard_Integer, Standard_Integer>> uniquePairs;

            for (NCollection_DataMap<Standard_Integer, ResultPair>::Iterator it(resultsParallel); it.More(); it.Next()) {
                const ResultPair& pair = it.Value();

                // 创建排序后的面ID对用于去重
                auto sortedPair = (pair.face1ID < pair.face2ID) ?
                    std::make_pair(pair.face1ID, pair.face2ID) :
                    std::make_pair(pair.face2ID, pair.face1ID);

                if (uniquePairs.insert(sortedPair).second) {
                    outFile << pair.face1ID << ","
                        << pair.face2ID << ","
                        << pair.distance << "\n";
                }
            }
        }
    }
}

#if 0
//扫掠法填充平行面
bool PerformStrictlyParallelEx2(
    std::vector<Standard_Integer> FaceIDs,
    NCollection_DataMap<Standard_Integer, NCollection_List<ResultPair>>& resultParallel, // 修改为DataMap类型
    NCollection_DataMap<Standard_Integer, TopoDS_Face> ID_FaceMap,
    NCollection_DataMap<Standard_Integer, TopoDS_Shape> ID_Component,
    NCollection_DataMap<Standard_Integer, Standard_Integer> faceID_ComponentIDMap,
    TopoDS_Shape& originModel,
    const char* outputFileName,
    bool isSweep)
{
    // 1. 输入检查
    if (FaceIDs.empty() || resultParallel.IsEmpty()) {
        std::cout << "Error: Input face IDs or parallel pairs are empty" << std::endl;
        return false;
    }

    bool allParallel = true;
    Handle(BRepTools_ReShape) reshape = new BRepTools_ReShape();

    // 2. 创建组件工作副本
    NCollection_DataMap<Standard_Integer, TopoDS_Shape> workingComponents;
    for (NCollection_DataMap<Standard_Integer, TopoDS_Shape>::Iterator it(ID_Component); it.More(); it.Next()) {
        workingComponents.Bind(it.Key(), it.Value());
    }

    // 3. 处理每个面生成扫掠体
    for (const auto& face1ID : FaceIDs) {
        std::cout << "\nProcessing Face " << face1ID << std::endl;

        // 3.1 查找平行面对
        std::vector<const ResultPair*> matchingPairs;

        // 检查face1ID作为主键的情况
        if (resultParallel.IsBound(face1ID)) {
            for (NCollection_List<ResultPair>::Iterator it(resultParallel.Find(face1ID)); it.More(); it.Next()) {
                matchingPairs.push_back(&it.Value());
            }
        }

        // 检查face1ID作为配对ID的情况（需要遍历整个map）
        for (NCollection_DataMap<Standard_Integer, NCollection_List<ResultPair>>::Iterator mapIt(resultParallel);
            mapIt.More(); mapIt.Next()) {
            for (NCollection_List<ResultPair>::Iterator listIt(mapIt.Value()); listIt.More(); listIt.Next()) {
                if (listIt.Value().face2ID == face1ID) {
                    matchingPairs.push_back(&listIt.Value());
                }
            }
        }

        if (matchingPairs.empty()) {
            std::cout << "Warning: No parallel pair found for face " << face1ID << std::endl;
            allParallel = false;
            continue;
        }

        // 3.2 选择距离最近的配对
        std::sort(matchingPairs.begin(), matchingPairs.end(),
            [](const ResultPair* a, const ResultPair* b) {
                return a->distance < b->distance;
            });

        const ResultPair& pair = *matchingPairs.front();
        Standard_Integer currentFaceID = face1ID;
        Standard_Integer parallelFaceID = (pair.face1ID == face1ID) ? pair.face2ID : pair.face1ID;

        // 3.3 获取几何数据
        if (!ID_FaceMap.IsBound(currentFaceID) || !ID_FaceMap.IsBound(parallelFaceID)) {
            std::cout << "Error: Faces not found in ID_FaceMap" << std::endl;
            allParallel = false;
            continue;
        }

        TopoDS_Face face1 = ID_FaceMap.Find(currentFaceID);
        TopoDS_Face face2 = ID_FaceMap.Find(parallelFaceID);

        if (face1.IsNull() || face2.IsNull()) {
            std::cout << "Error: Faces are null" << std::endl;
            allParallel = false;
            continue;
        }

        // 3.4 验证平行性
        const gp_Dir& normal1 = (pair.face1ID == face1ID) ? pair.normal1 : pair.normal2;
        const gp_Dir& normal2 = (pair.face1ID == face1ID) ? pair.normal2 : pair.normal1;

        if (!normal1.IsParallel(normal2, Precision::Angular())) {
            std::cout << "Normals are not parallel" << std::endl;
            allParallel = false;
            continue;
        }

        // 3.5 生成扫掠体
        const gp_Pnt& center1 = (pair.face1ID == face1ID) ? pair.center1 : pair.center2;
        const gp_Pnt& center2 = (pair.face1ID == face1ID) ? pair.center2 : pair.center1;

        gp_Vec translationVec(center1, center2);
        if (translationVec.Magnitude() < Precision::Confusion()) {
            std::cout << "Coincident centers" << std::endl;
            allParallel = false;
            continue;
        }

        BRepPrimAPI_MakePrism prismMaker(face1, translationVec);
        TopoDS_Shape sweptShape = prismMaker.Shape();

        if (sweptShape.IsNull()) {
            std::cout << "Error: Sweep result is null" << std::endl;
            allParallel = false;
            continue;
        }

        // 3.6 保存扫掠体（可选）
        if (isSweep) {
            std::stringstream sweepFilename;
            sweepFilename << outputFileName << "/sweep_" << currentFaceID << ".step";
            STEPControl_Writer sweepWriter;
            if (sweepWriter.Transfer(sweptShape, STEPControl_AsIs) != IFSelect_RetDone ||
                sweepWriter.Write(sweepFilename.str().c_str()) != IFSelect_RetDone) {
                std::cout << "Failed to save sweep" << std::endl;
            }
        }

        // 3.7 获取所属组件
        if (!faceID_ComponentIDMap.IsBound(currentFaceID)) {
            std::cout << "Error: Component mapping not found for face " << currentFaceID << std::endl;
            allParallel = false;
            continue;
        }

        Standard_Integer compID = faceID_ComponentIDMap.Find(currentFaceID);
        if (!workingComponents.IsBound(compID)) {
            std::cout << "Error: Working component not found for ID " << compID << std::endl;
            allParallel = false;
            continue;
        }

        TopoDS_Shape currentComp = workingComponents.Find(compID);

        // 3.8 执行融合
        BRepAlgoAPI_Fuse fuseMaker(currentComp, sweptShape);
        fuseMaker.SetFuzzyValue(Precision::Confusion());
        fuseMaker.SetGlue(BOPAlgo_GlueShift);
        fuseMaker.SetToFillHistory(false);
        fuseMaker.Build();

        if (!fuseMaker.IsDone()) {
            std::cout << "Error: Fusion failed for face " << currentFaceID << std::endl;
            allParallel = false;
            continue;
        }

        // 更新组件副本
        workingComponents.ChangeFind(compID) = fuseMaker.Shape();
        std::cout << "Successfully updated component " << compID << std::endl;
    }

    // 4. 注册替换关系
    for (NCollection_DataMap<Standard_Integer, TopoDS_Shape>::Iterator it(workingComponents); it.More(); it.Next()) {
        Standard_Integer compID = it.Key();
        const TopoDS_Shape& oldComp = ID_Component.Find(compID);
        const TopoDS_Shape& newComp = it.Value();

        if (!oldComp.IsSame(newComp)) {
            reshape->Replace(oldComp, newComp);
            std::cout << "Registered replacement for component " << compID << std::endl;
        }
    }

    // 5. 执行模型替换
    originModel = reshape->Apply(originModel);
    std::cout << "Model replacement completed" << std::endl;

    /*
    // 6. 统一相同域
    ShapeUpgrade_UnifySameDomain unifier(originModel);
    unifier.SetLinearTolerance(Precision::Confusion());
    unifier.SetAngularTolerance(Precision::Angular());
    unifier.Build();
    originModel = unifier.Shape();*/

    // 7. 保存结果
    std::time_t now = std::time(nullptr);
    std::tm tm = *std::localtime(&now);
    std::stringstream outputFilename;
    outputFilename << outputFileName << "/replaced_model_"
        << std::put_time(&tm, "%Y%m%d_%H%M%S") << ".step";

    Interface_Static::SetIVal("write.step.assembly", 1);
    Interface_Static::SetIVal("write.step.schema", 3);
    STEPControl_Writer writer;
    if (writer.Transfer(originModel, STEPControl_AsIs) != IFSelect_RetDone ||
        writer.Write(outputFilename.str().c_str()) != IFSelect_RetDone) {
        std::cout << "Error: Failed to save result model" << std::endl;
        return false;
    }

    std::cout << "Result successfully saved to: " << outputFilename.str() << std::endl;
    return allParallel;
}
#endif

#if 0
double CalculateEdgeLength1(const TopoDS_Edge& edge) {
    try {
        BRepAdaptor_Curve adaptor(edge);

        // 检查曲线类型
        if (adaptor.GetType() == GeomAbs_OtherCurve) {
            std::cerr << "Error: Unsupported curve type." << std::endl;
            return 0.0;
        }

        // 精确计算简单曲线类型
        if (adaptor.GetType() == GeomAbs_Line) {
            return adaptor.LastParameter() - adaptor.FirstParameter();
        }
        else if (adaptor.GetType() == GeomAbs_Circle) {
            Handle(Geom_Circle) circle = Handle(Geom_Circle)::DownCast(adaptor.Curve().Curve());
            return circle->Circ().Length() * (adaptor.LastParameter() - adaptor.FirstParameter()) / (2 * M_PI);
        }

        // 验证参数范围
        Standard_Real firstParam = adaptor.FirstParameter();
        Standard_Real lastParam = adaptor.LastParameter();
        if (firstParam >= lastParam) {
            std::cerr << "Error: Invalid parameter range." << std::endl;
            return 0.0;
        }

        // 动态确定采样点数
        Standard_Integer nbSegments = Max(20, Min(100,
            (Standard_Integer)((lastParam - firstParam) / 0.1))); // 每0.1单位一个采样点

        GCPnts_UniformAbscissa sampler(adaptor, nbSegments);
        if (!sampler.IsDone() || sampler.NbPoints() < 2) {
            std::cerr << "Error: Sampling failed." << std::endl;
            return 0.0;
        }

        // 计算长度
        double length = 0.0;
        gp_Pnt prevPoint = adaptor.Value(sampler.Parameter(1));

        for (Standard_Integer i = 2; i <= sampler.NbPoints(); i++) {
            gp_Pnt currentPoint = adaptor.Value(sampler.Parameter(i));
            length += prevPoint.Distance(currentPoint);
            prevPoint = currentPoint;
        }

        return length;
    }
    catch (const Standard_Failure& e) {
        std::cerr << "OCCT Exception: " << e.GetMessageString() << std::endl;
        return 0.0;
    }
}
#endif

#if 0
std::tuple<double, double> AnalyzeConeFaceArcs(const TopoDS_Face& coneFace) {
    // 验证输入是否为圆锥面
    Handle(Geom_Surface) surface = BRep_Tool::Surface(coneFace);
    if (!surface->IsKind(STANDARD_TYPE(Geom_ConicalSurface))) {
        throw std::invalid_argument("Input face is not a conical surface");
    }

    // 统计圆弧边
    int arcEdgeCount = 0;
    std::vector<double> arcLengths;

    TopTools_IndexedMapOfShape edges;
    TopExp::MapShapes(coneFace, TopAbs_EDGE, edges);

    for (int i = 1; i <= edges.Size(); ++i) {
        const TopoDS_Edge& edge = TopoDS::Edge(edges(i));

        Standard_Real first, last;
        Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);

        if (!curve.IsNull() && curve->IsKind(STANDARD_TYPE(Geom_Circle))) {
            arcEdgeCount++;

            // 计算长度
            double len = CalculateEdgeLength(edge);
            arcLengths.push_back(len);
        }
    }


    if (arcEdgeCount == 2)
        return { arcLengths[0], arcLengths[1] };
    else
        return { 0,0 };
}
std::tuple<double, double> AnalyzeConeFaceArcsEx(const TopoDS_Face& coneFace) {
    //std::cout << 3.31 << std::endl;
    try {
        // 修复：使用 BRepAdaptor_Surface 正确判断圆锥面类型（GeomAbs_Cone）
        //std::cout << 3.32 << std::endl;
        BRepAdaptor_Surface surfAdaptor(coneFace);
        if (surfAdaptor.GetType() != GeomAbs_Cone) {
            std::cerr << "Warning: Input face is not a conical surface (face type: " << surfAdaptor.GetType() << ")" << std::endl;
            return { 0.0, 0.0 };
        }

        // 统计圆弧边
        int arcEdgeCount = 0;
        std::vector<double> arcLengths;

        TopTools_IndexedMapOfShape edges;
        TopExp::MapShapes(coneFace, TopAbs_EDGE, edges);
        //std::cout << 3.33 << std::endl;
        for (int i = 1; i <= edges.Size(); ++i) {
            const TopoDS_Edge& edge = TopoDS::Edge(edges(i));

            Standard_Real first, last;
            Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);

            // 安全判断：曲线非空 + 是圆弧（Geom_Circle）
            if (!curve.IsNull() && curve->IsKind(STANDARD_TYPE(Geom_Circle))) {
                arcEdgeCount++;
                // 修复：使用 CalculateEdgeLength 计算长度（或直接用 BRep_Tool::Length 更高效）
                //std::cout << 3.34 << std::endl;
                double len = CalculateEdgeLength(edge);
                // 过滤无效长度（避免 0 长度边影响结果）
                if (len > 1e-6) {
                    arcLengths.push_back(len);
                }
                else {
                    std::cerr << "Warning: Arc edge has invalid length (" << len << "), skipped" << std::endl;
                }
            }
        }
        //std::cout << 3.35 << std::endl;

        // 修复：处理圆弧边数量异常的情况（输出警告）
        if (arcEdgeCount == 2) {
            return { arcLengths[0], arcLengths[1] };
        }
        else {
            std::cerr << "Warning: Cone face has " << arcEdgeCount << " arc edges (expected 2), returned (0,0)" << std::endl;
            return { 0.0, 0.0 };
        }
    }
    catch (const Standard_Failure& e) {
        // 捕获 OpenCASCADE 标准异常
        std::cerr << "OCCT Exception in AnalyzeConeFaceArcs: " << e.GetMessageString() << std::endl;
        return { 0.0, 0.0 };
    }
    catch (const std::exception& e) {
        // 捕获 C++ 标准异常
        std::cerr << "Exception in AnalyzeConeFaceArcs: " << e.what() << std::endl;
        return { 0.0, 0.0 };
    }
    catch (...) {
        // 捕获未知异常
        std::cerr << "Unknown Exception in AnalyzeConeFaceArcs" << std::endl;
        return { 0.0, 0.0 };
    }
}
#endif

#if 0
std::tuple<double, double> AnalyzeConeFaceArcsEx1(const TopoDS_Face& coneFace) {
    // 双重判断：同时通过 Geom_Surface::IsKind 和 BRepAdaptor_Surface 验证圆锥面
    Handle(Geom_Surface) surface = BRep_Tool::Surface(coneFace);
    // 1. 原始的 Geom_Surface::IsKind 判断
    if (!surface->IsKind(STANDARD_TYPE(Geom_ConicalSurface))) {
        throw std::invalid_argument("Input face is not a conical surface (Geom_Surface check failed)");
    }
    // 2. 新增 BRepAdaptor_Surface 二次验证
    BRepAdaptor_Surface surfAdaptor(coneFace);
    if (surfAdaptor.GetType() != GeomAbs_Cone) {
        throw std::invalid_argument("Input face is not a conical surface (BRepAdaptor_Surface check failed)");
    }

    std::cout << "0" << std::endl;
    // 以下逻辑完全保留原始版本，未做任何修改
    int arcEdgeCount = 0;
    std::vector<double> arcLengths;

    TopTools_IndexedMapOfShape edges;
    TopExp::MapShapes(coneFace, TopAbs_EDGE, edges);
    std::cout << "1" << std::endl;
    for (int i = 1; i <= edges.Size(); ++i) {
        const TopoDS_Edge& edge = TopoDS::Edge(edges(i));

        Standard_Real first, last;
        Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);
        std::cout << "2" << std::endl;
        if (!curve.IsNull() && curve->IsKind(STANDARD_TYPE(Geom_Circle))) {
            arcEdgeCount++;

            double len = CalculateEdgeLength(edge);
            arcLengths.push_back(len);
        }
    }
    std::cout << "3" << std::endl;
    if (arcEdgeCount == 2)
        return { arcLengths[0], arcLengths[1] };
    else
        return { 0,0 };
}
std::pair<Standard_Real, Standard_Real> AnalyzeConeFaceArcsR(const TopoDS_Face& coneFace)
{
    // 存储当前面的圆弧边（仅保留 Geom_Circle 类型的边）
    std::vector<gp_Circ> arcCircles;

    // 遍历圆锥面的所有边
    TopExp_Explorer edgeExp(coneFace, TopAbs_EDGE);
    while (edgeExp.More())
    {
        const TopoDS_Edge& edge = TopoDS::Edge(edgeExp.Current());
        Standard_Real firstParam, lastParam; // 曲线参数范围（圆弧无需用到，仅为获取曲线）

        // 提取边的几何曲线（OCCT标准用法）
        Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, firstParam, lastParam);
        if (curve.IsNull())
        {
            edgeExp.Next();
            continue; // 跳过无效曲线
        }

        // 判断曲线是否为圆弧（动态类型判断，避免类型转换错误）
        if (curve->DynamicType() == STANDARD_TYPE(Geom_Circle))
        {
            // 转换为 Geom_Circle 并获取其底层 gp_Circle（存储几何属性）
            Handle(Geom_Circle) geomCircle = Handle(Geom_Circle)::DownCast(curve);
            gp_Circ circle = geomCircle->Circ(); // 获取圆弧的几何定义（含半径、圆心、法向）
            arcCircles.push_back(circle);
        }

        edgeExp.Next();
    }

    // 严格验证：必须包含且仅包含两条圆弧边，否则返回无效值
    if (arcCircles.size() != 2)
    {
        return { 0.0, 0.0 };
    }

    // 提取两条圆弧的半径（顺序与边遍历顺序一致，可根据需求调整排序）
    Standard_Real radius1 = arcCircles[0].Radius();
    Standard_Real radius2 = arcCircles[1].Radius();

    return { radius1, radius2 };
}
#endif

#if 0
//过滤圆锥面
void FindConeFaces(
    const TopTools_ListOfShape& faces,
    const NCollection_DataMap<TopoDS_Face, Standard_Integer>& face_IDMap,
    NCollection_DataMap<Standard_Integer, TopoDS_Face>& ID_coneFaceMap,  // 保留旧数据
    const char* filePath,
    Standard_Real minArcLen,
    Standard_Real maxArcLen)
{
    // 验证半径范围有效性
    if (minArcLen < 0 || maxArcLen < 0 || minArcLen > maxArcLen) {
        std::cerr << "Error: Invalid arc range [" << minArcLen << ", " << maxArcLen << "]" << std::endl;
        return;
    }

    // -------------------------- 新增：初始化过滤结果文件 --------------------------
    std::ofstream singleArcFile;  // 存储“只有一条圆弧边”的圆锥面ID
    if (filePath != nullptr) {
        // 构建过滤结果文件路径（在原路径基础上添加 _single_arc 后缀）
        std::string singleArcPath = std::string(filePath) + "_single_arc.csv";
        singleArcFile.open(singleArcPath);
        if (singleArcFile.is_open()) {
            singleArcFile << "FaceID,Reason" << std::endl;  // 表头：面ID + 过滤原因
        }
        else {
            std::cerr << "Warning: Cannot create single-arc filter file " << singleArcPath << std::endl;
        }
    }

    // -------------------------- 原有：有效结果文件初始化 --------------------------
    std::ofstream outFile;
    if (filePath != nullptr) {
        std::string csvPath = std::string(filePath);
        outFile.open(csvPath);
        if (!outFile.is_open()) {
            std::cerr << "Error: Cannot create output file " << csvPath << std::endl;
            // 关闭已打开的过滤结果文件
            if (singleArcFile.is_open()) singleArcFile.close();
            return;
        }
        outFile << "FaceID,Arc1Len,Arc2Len,SemiAngle(deg)" << std::endl;
    }

    // 遍历所有面
    for (TopTools_ListOfShape::Iterator it(faces); it.More(); it.Next()) {
        const TopoDS_Face& face = TopoDS::Face(it.Value());

        // 获取面类型（仅处理圆锥面）
        BRepAdaptor_Surface adaptor(face);
        if (adaptor.GetType() != GeomAbs_Cone) {
            continue;
        }

        // -------------------------- 提取并统计圆弧边 --------------------------
        //TopExp_Explorer edgeExp(face, TopAbs_EDGE);
        //std::vector<gp_Circ> arcCircs;  // 存储有效圆弧边的几何信息
        //while (edgeExp.More()) {
        //    const TopoDS_Edge& edge = TopoDS::Edge(edgeExp.Current());
        //    Standard_Real firstParam, lastParam;
        //    Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, firstParam, lastParam);

        //    if (!curve.IsNull() && curve->IsKind(STANDARD_TYPE(Geom_Circle))) {
        //        Handle(Geom_Circle) geomCircle = Handle(Geom_Circle)::DownCast(curve);
        //        arcCircs.push_back(geomCircle->Circ());
        //    }
        //    edgeExp.Next();
        //}
        // -------------------------- 提取并统计圆弧边（优化后） --------------------------
        TopExp_Explorer edgeExp(face, TopAbs_EDGE);
        std::vector<gp_Circ> arcCircs;  // 存储有效圆弧边的几何信息
        Standard_Real tolerance = Precision::Confusion();  // OCCT默认精度（约1e-7）

        while (edgeExp.More()) {
            const TopoDS_Edge& edge = TopoDS::Edge(edgeExp.Current());
            Standard_Real firstParam, lastParam;
            Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, firstParam, lastParam);

            if (curve.IsNull()) {
                edgeExp.Next();
                continue;
            }

            // 场景1：直接是 Geom_Circle → 直接提取
            if (curve->IsKind(STANDARD_TYPE(Geom_Circle))) {
                Handle(Geom_Circle) geomCircle = Handle(Geom_Circle)::DownCast(curve);
                arcCircs.push_back(geomCircle->Circ());
                edgeExp.Next();
                continue;
            }

            // 场景2：是 Geom_TrimmedCurve → 解析底层曲线
            if (curve->IsKind(STANDARD_TYPE(Geom_TrimmedCurve))) {
                Handle(Geom_TrimmedCurve) trimmedCurve = Handle(Geom_TrimmedCurve)::DownCast(curve);
                Handle(Geom_Curve) basisCurve = trimmedCurve->BasisCurve();  // 获取底层原始曲线
                if (basisCurve->IsKind(STANDARD_TYPE(Geom_Circle))) {
                    Handle(Geom_Circle) geomCircle = Handle(Geom_Circle)::DownCast(basisCurve);
                    arcCircs.push_back(geomCircle->Circ());
                }
                edgeExp.Next();
                continue;
            }
            edgeExp.Next();
        }

        // -------------------------- 核心逻辑：判断圆弧边数量 --------------------------
        Standard_Integer faceID = -1;
        // 先获取当前圆锥面的ID（若存在）
        if (face_IDMap.IsBound(face)) {
            faceID = face_IDMap.Find(face);
        }

        // 情况1：只有一条圆弧边 → 写入过滤文件
        if (arcCircs.size() == 1) {
            if (filePath != nullptr && singleArcFile.is_open() && faceID != -1) {
                singleArcFile << faceID << ",Cone face has only 1 arc edge" << std::endl;
            }
            continue;  // 跳过后续有效结果判断
        }

        // 情况2：不是两条圆弧边 → 跳过（不写入任何文件，仅静默过滤）
        if (arcCircs.size() != 2) {
            continue;
        }

        // 情况3：有两条圆弧边 → 按原有逻辑判断半径范围
        Standard_Real radius1 = arcCircs[0].Radius();
        Standard_Real radius2 = arcCircs[1].Radius();
        bool isRadius1InRange = (radius1 >= minArcLen) && (radius1 <= maxArcLen);
        bool isRadius2InRange = (radius2 >= minArcLen) && (radius2 <= maxArcLen);

        if (isRadius1InRange || isRadius2InRange) {
            // 获取圆锥半角（弧度制转角度制）
            gp_Cone cone = adaptor.Cone();
            Standard_Real semiAngleDeg = cone.SemiAngle() * 180.0 / M_PI;

            // 添加到结果映射
            if (faceID != -1) {
                ID_coneFaceMap.Bind(faceID, face);

                // 写入有效结果文件
                if (filePath != nullptr && outFile.is_open()) {
                    outFile << faceID << "," << radius1 << "," << radius2 << "," << semiAngleDeg << std::endl;
                }

                // 调试输出
#ifdef DEBUG
                std::cout << "Found valid cone face ID: " << faceID
                    << ", Radius1: " << radius1
                    << ", Radius2: " << radius2
                    << ", SemiAngle: " << semiAngleDeg << " deg" << std::endl;
#endif
            }
        }
    }

    // -------------------------- 关闭所有文件 --------------------------
    if (outFile.is_open()) {
        outFile.close();
    }
    if (singleArcFile.is_open()) {
        singleArcFile.close();
        std::cout << "Single-arc cone face IDs saved to: " << std::string(filePath) + "_single_arc.csv" << std::endl;
    }
}

//不要求圆锥面只有一条圆弧边
void FindConeFacesEx(
    const TopTools_ListOfShape& faces,
    const NCollection_DataMap<TopoDS_Face, Standard_Integer>& face_IDMap,
    NCollection_DataMap<Standard_Integer, TopoDS_Face>& ID_coneFaceMap,  // 保留旧数据
    const char* filePath,
    Standard_Real minArcLen,
    Standard_Real maxArcLen)
{
    // 验证半径范围有效性
    if (minArcLen < 0 || maxArcLen < 0 || minArcLen > maxArcLen) {
        std::cerr << "Error: Invalid arc range [" << minArcLen << ", " << maxArcLen << "]" << std::endl;
        return;
    }

    // -------------------------- 初始化过滤结果文件（记录所有非有效圆锥面） --------------------------
    std::ofstream filterFile;  // 存储被过滤的圆锥面（0条圆弧边、1条圆弧边、3条及以上但无符合半径的）
    if (filePath != nullptr) {
        std::string filterPath = std::string(filePath) + "_filtered.csv";
        filterFile.open(filterPath);
        if (filterFile.is_open()) {
            filterFile << "FaceID,ArcCount,Reason" << std::endl;  // 表头：面ID + 圆弧边数 + 过滤原因
        }
        else {
            std::cerr << "Warning: Cannot create filter file " << filterPath << std::endl;
        }
    }

    // -------------------------- 有效结果文件初始化 --------------------------
    std::ofstream outFile;
    if (filePath != nullptr) {
        std::string csvPath = std::string(filePath);
        outFile.open(csvPath);
        if (!outFile.is_open()) {
            std::cerr << "Error: Cannot create output file " << csvPath << std::endl;
            if (filterFile.is_open()) filterFile.close();
            return;
        }
        // 表头：面ID + 圆弧1半径 + 圆弧2半径 + 总圆弧数 + 半角（deg）
        outFile << "FaceID,Arc1Radius,Arc2Radius,TotalArcCount,SemiAngle(deg)" << std::endl;
    }

    // 遍历所有面
    for (TopTools_ListOfShape::Iterator it(faces); it.More(); it.Next()) {
        const TopoDS_Face& face = TopoDS::Face(it.Value());

        // 获取面类型（仅处理圆锥面）
        BRepAdaptor_Surface adaptor(face);
        if (adaptor.GetType() != GeomAbs_Cone) {
            continue;
        }

        // -------------------------- 提取并统计圆弧边（修正边长度计算） --------------------------
        TopExp_Explorer edgeExp(face, TopAbs_EDGE);
        std::vector<gp_Circ> arcCircs;  // 存储所有有效圆弧边的几何信息
        Standard_Real tolerance = Precision::Confusion();  // OCCT默认精度（约1e-7）

        while (edgeExp.More()) {
            const TopoDS_Edge& edge = TopoDS::Edge(edgeExp.Current());
            Standard_Real firstParam, lastParam;
            Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, firstParam, lastParam);

            if (curve.IsNull()) {
                edgeExp.Next();
                continue;
            }

            // 确保参数范围有效
            if (firstParam > lastParam) {
                std::swap(firstParam, lastParam);
            }

            /*
            // 修正：通过 BRepAdaptor_Curve 计算边长度（OCCT标准用法）
            BRepAdaptor_Curve edgeAdaptor(edge);
            Standard_Real edgeLength = edgeAdaptor.Length();
            if (edgeLength < tolerance) {
                edgeExp.Next();
                continue;  // 跳过零长度无效边
            }*/

            // 场景1：直接是 Geom_Circle
            if (curve->IsKind(STANDARD_TYPE(Geom_Circle))) {
                Handle(Geom_Circle) geomCircle = Handle(Geom_Circle)::DownCast(curve);
                arcCircs.push_back(geomCircle->Circ());
                edgeExp.Next();
                continue;
            }

            // 场景2：是 Geom_TrimmedCurve（底层为圆）
            if (curve->IsKind(STANDARD_TYPE(Geom_TrimmedCurve))) {
                Handle(Geom_TrimmedCurve) trimmedCurve = Handle(Geom_TrimmedCurve)::DownCast(curve);
                Handle(Geom_Curve) basisCurve = trimmedCurve->BasisCurve();
                if (basisCurve->IsKind(STANDARD_TYPE(Geom_Circle))) {
                    Handle(Geom_Circle) geomCircle = Handle(Geom_Circle)::DownCast(basisCurve);
                    arcCircs.push_back(geomCircle->Circ());
                }
                edgeExp.Next();
                continue;
            }

            edgeExp.Next();
        }

        // -------------------------- 核心逻辑：无圆弧边数量限制，按半径筛选 --------------------------
        Standard_Integer faceID = -1;
        if (face_IDMap.IsBound(face)) {
            faceID = face_IDMap.Find(face);
        }
        Standard_Integer arcCount = arcCircs.size();  // 当前圆锥面的圆弧边总数
        gp_Cone cone = adaptor.Cone();
        Standard_Real semiAngleDeg = cone.SemiAngle() * 180.0 / M_PI;  // 半角（角度制）
        bool isFaceValid = false;  // 标记当前圆锥面是否有效（有符合半径的圆弧边）
        std::vector<Standard_Real> validRadii;  // 存储符合半径范围的圆弧半径

        // 收集所有符合半径范围的圆弧
        for (const auto& circ : arcCircs) {
            Standard_Real radius = circ.Radius();
            if (radius >= minArcLen && radius <= maxArcLen) {
                validRadii.push_back(radius);
                isFaceValid = true;
            }
        }

        // -------------------------- 情况1：有效圆锥面（有符合半径的圆弧边） --------------------------
        if (isFaceValid && faceID != -1) {
            // 添加到结果映射（覆盖旧值）
            ID_coneFaceMap.Bind(faceID, face);

            // 写入有效结果文件（不足2条补0.0，超过2条仅显示前两条，总数量标注）
            Standard_Real r1 = validRadii.empty() ? 0.0 : validRadii[0];
            Standard_Real r2 = validRadii.size() >= 2 ? validRadii[1] : 0.0;
            if (filePath != nullptr && outFile.is_open()) {
                outFile << faceID << "," << r1 << "," << r2 << "," << arcCount << "," << semiAngleDeg << std::endl;
            }

            // 调试输出
#ifdef DEBUG
            std::cout << "Found valid cone face ID: " << faceID
                << ", TotalArcCount: " << arcCount
                << ", ValidRadii: ";
            for (const auto& r : validRadii) std::cout << r << " ";
            std::cout << ", SemiAngle: " << semiAngleDeg << " deg" << std::endl;
#endif
        }
        // -------------------------- 情况2：无效圆锥面（无符合半径的圆弧边） --------------------------
        else {
            if (filePath != nullptr && filterFile.is_open() && faceID != -1) {
                std::string reason;
                if (arcCount == 0) {
                    reason = "Cone face has 0 arc edges";
                }
                else if (arcCount == 1) {
                    reason = "Cone face has 1 arc edge (radius not in range)";
                }
                else {
                    reason = "Cone face has " + std::to_string(arcCount) + " arc edges (no valid radius)";
                }
                filterFile << faceID << "," << arcCount << "," << reason << std::endl;
            }
        }
    }

    // -------------------------- 关闭所有文件 --------------------------
    if (outFile.is_open()) {
        outFile.close();
    }
    if (filterFile.is_open()) {
        filterFile.close();
        std::cout << "Filtered cone face IDs saved to: " << std::string(filePath) + "_filtered.csv" << std::endl;
    }
}
#endif 

//按半角筛选圆锥面
void FindConeFacesSem(
    const TopTools_ListOfShape& faces,
    const NCollection_DataMap<TopoDS_Face, Standard_Integer>& face_IDMap,
    NCollection_DataMap<Standard_Integer, TopoDS_Face>& ID_coneFaceMap,  // 保留旧数据
    const char* filePath,
    Standard_Real minSemiAngle,  // 新增：最小半角（角度制）
    Standard_Real maxSemiAngle)  // 新增：最大半角（角度制）
{
    // 验证半角范围有效性（角度制，需≥0且最小值≤最大值）
    if (minSemiAngle < 0 || maxSemiAngle < 0 || minSemiAngle > maxSemiAngle) {
        std::cerr << "Error: Invalid semi-angle range [" << minSemiAngle << ", " << maxSemiAngle << "] deg" << std::endl;
        return;
    }

    // -------------------------- 初始化过滤结果文件 --------------------------
    std::ofstream filterFile;
    if (filePath != nullptr) {
        std::string filterPath = std::string(filePath) + "_filtered.csv";
        filterFile.open(filterPath);
        if (filterFile.is_open()) {
            filterFile << "FaceID,ArcCount,SemiAngle(deg),Reason" << std::endl;  // 新增半角列
        }
        else {
            std::cerr << "Warning: Cannot create filter file " << filterPath << std::endl;
        }
    }

    // -------------------------- 有效结果文件初始化 --------------------------
    std::ofstream outFile;
    if (filePath != nullptr) {
        std::string csvPath = std::string(filePath);
        outFile.open(csvPath);
        if (!outFile.is_open()) {
            std::cerr << "Error: Cannot create output file " << csvPath << std::endl;
            if (filterFile.is_open()) filterFile.close();
            return;
        }
        // 表头保留圆弧信息（仅展示，不参与筛选），核心新增半角范围标注
        outFile << "FaceID,Arc1Radius,Arc2Radius,TotalArcCount,SemiAngle(deg),AngleRange(deg)" << std::endl;
    }

    // 遍历所有面
    for (TopTools_ListOfShape::Iterator it(faces); it.More(); it.Next()) {
        const TopoDS_Face& face = TopoDS::Face(it.Value());

        // 获取面类型（仅处理圆锥面）
        BRepAdaptor_Surface adaptor(face);
        if (adaptor.GetType() != GeomAbs_Cone) {
            continue;
        }

        // -------------------------- 提取圆弧边信息（保留原有逻辑，仅用于展示） --------------------------
        TopExp_Explorer edgeExp(face, TopAbs_EDGE);
        std::vector<gp_Circ> arcCircs;
        Standard_Real tolerance = Precision::Confusion();

        while (edgeExp.More()) {
            const TopoDS_Edge& edge = TopoDS::Edge(edgeExp.Current());
            Standard_Real firstParam, lastParam;
            Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, firstParam, lastParam);

            if (curve.IsNull()) {
                edgeExp.Next();
                continue;
            }

            // 确保参数范围有效
            if (firstParam > lastParam) {
                std::swap(firstParam, lastParam);
            }

            // 场景1：直接是 Geom_Circle
            if (curve->IsKind(STANDARD_TYPE(Geom_Circle))) {
                Handle(Geom_Circle) geomCircle = Handle(Geom_Circle)::DownCast(curve);
                arcCircs.push_back(geomCircle->Circ());
                edgeExp.Next();
                continue;
            }

            // 场景2：是 Geom_TrimmedCurve（底层为圆）
            if (curve->IsKind(STANDARD_TYPE(Geom_TrimmedCurve))) {
                Handle(Geom_TrimmedCurve) trimmedCurve = Handle(Geom_TrimmedCurve)::DownCast(curve);
                Handle(Geom_Curve) basisCurve = trimmedCurve->BasisCurve();
                if (basisCurve->IsKind(STANDARD_TYPE(Geom_Circle))) {
                    Handle(Geom_Circle) geomCircle = Handle(Geom_Circle)::DownCast(basisCurve);
                    arcCircs.push_back(geomCircle->Circ());
                }
                edgeExp.Next();
                continue;
            }

            edgeExp.Next();
        }

        // -------------------------- 核心逻辑：按半角范围筛选（角度制） --------------------------
        Standard_Integer faceID = -1;
        if (face_IDMap.IsBound(face)) {
            faceID = face_IDMap.Find(face);
        }
        Standard_Integer arcCount = arcCircs.size();
        gp_Cone cone = adaptor.Cone();

        // OCCT 原生半角为弧度制，转换为角度制用于判断和输出
        Standard_Real semiAngleRad = cone.SemiAngle();
        Standard_Real semiAngleDeg = semiAngleRad * 180.0 / M_PI;

        // 核心筛选条件：半角在输入的角度范围之内
        bool isFaceValid = (semiAngleDeg >= minSemiAngle) && (semiAngleDeg <= maxSemiAngle);

        // 收集圆弧半径（仅用于展示，不影响筛选）
        std::vector<Standard_Real> arcRadii;
        for (const auto& circ : arcCircs) {
            arcRadii.push_back(circ.Radius());
        }

        // -------------------------- 情况1：有效圆锥面（半角在范围内） --------------------------
        if (isFaceValid && faceID != -1) {
            // 添加到结果映射（覆盖旧值）
            ID_coneFaceMap.Bind(faceID, face);

            // 写入有效结果文件（圆弧半径不足2条补0.0，展示半角和筛选范围）
            Standard_Real r1 = arcRadii.empty() ? 0.0 : arcRadii[0];
            Standard_Real r2 = arcRadii.size() >= 2 ? arcRadii[1] : 0.0;
            std::string angleRangeStr = std::to_string(minSemiAngle) + "-" + std::to_string(maxSemiAngle);
            if (filePath != nullptr && outFile.is_open()) {
                outFile << faceID << "," << r1 << "," << r2 << "," << arcCount << "," << semiAngleDeg << "," << angleRangeStr << std::endl;
            }

            // 调试输出
#ifdef DEBUG
            std::cout << "Found valid cone face ID: " << faceID
                << ", TotalArcCount: " << arcCount
                << ", SemiAngle: " << semiAngleDeg << " deg"
                << ", AngleRange: " << angleRangeStr << " deg" << std::endl;
#endif
        }
        // -------------------------- 情况2：无效圆锥面（半角不在范围内） --------------------------
        else {
            if (filePath != nullptr && filterFile.is_open() && faceID != -1) {
                std::string reason = "Semi-angle (" + std::to_string(semiAngleDeg) + " deg) not in range [" + std::to_string(minSemiAngle) + ", " + std::to_string(maxSemiAngle) + "] deg";
                filterFile << faceID << "," << arcCount << "," << semiAngleDeg << "," << reason << std::endl;
            }
        }
    }

    // -------------------------- 关闭所有文件 --------------------------
    if (outFile.is_open()) {
        outFile.close();
    }
    if (filterFile.is_open()) {
        filterFile.close();
        std::cout << "Filtered cone face IDs saved to: " << std::string(filePath) + "_filtered.csv" << std::endl;
    }
}

// 计算两个面的夹角
Standard_Real ComputeFacePairAngle(
    Standard_Integer faceID1,
    Standard_Integer faceID2)
{
    // --- 步骤1：检查输入有效性 ---
    if (!ID_FaceMap.IsBound(faceID1) || !ID_FaceMap.IsBound(faceID2)) {
        std::cout<<"Error: Invalid face IDs (not found in ID_FaceMap)."<<std::endl;
        return -1.0;
    }

    // --- 步骤3：获取面并校验类型 ---
    TopoDS_Face face1 = ID_FaceMap.Find(faceID1);
    TopoDS_Face face2 = ID_FaceMap.Find(faceID2);

    BRepAdaptor_Surface surf1(face1), surf2(face2);
    if (surf1.GetType() != GeomAbs_Plane || surf2.GetType() != GeomAbs_Plane) {
        std::cout << "请选择平面" << std::endl;
        return -1.0;
    }

    try {
        // --- 步骤4：计算校正后的法向量 ---
        gp_Dir normal1 = CorrectedNormal(face1);
        gp_Dir normal2 = CorrectedNormal(face2);

        // --- 步骤5：计算夹角（弧度转角度） ---
        Standard_Real dot = normal1.Dot(normal2);
        Standard_Real angleRad = acos(std::min(std::max(dot, -1.0), 1.0)); // 避免浮点误差
        Standard_Real angleDeg = angleRad * (180.0 / M_PI);
        angleDeg = 180.0 - angleDeg;


        return angleDeg;
    }
    catch (const std::exception& e) {
        std::cerr << "Error in normal calculation: " << e.what() << std::endl;
        return -1.0;
    }
}

//计算两个面的距离
Standard_Real ComputeFacePairDistance(
    Standard_Integer faceID1,
    Standard_Integer faceID2)
{
    // --- 1. 输入验证 ---
    if (!ID_FaceMap.IsBound(faceID1) || !ID_FaceMap.IsBound(faceID2)) {
        std::cout << "Error: Invalid face IDs (not found)." << std::endl;
        return -1.0;
    }

    // --- 2. 获取面对象 ---
    TopoDS_Face face1 = ID_FaceMap.Find(faceID1);
    TopoDS_Face face2 = ID_FaceMap.Find(faceID2);

    if (face1.IsNull() || face2.IsNull()) {
        std::cout << "Error: Invalid face IDs (ID is null)." << std::endl;
        return -1.0;
    }

    // --- 3. 网格化处理（确保计算精度）---
    BRepMesh_IncrementalMesh mesher1(face1, 0.1);  // 可根据需求调整精度参数
    BRepMesh_IncrementalMesh mesher2(face2, 0.1);
    mesher1.Perform();
    mesher2.Perform();

    // --- 4. 计算最小距离 ---
    BRepExtrema_DistShapeShape distTool;
    distTool.LoadS1(face1);
    distTool.LoadS2(face2);
    distTool.Perform();

    if (!distTool.IsDone()) {
        std::cerr << "Error: 距离计算失败" << std::endl;
        return -1.0;
    }

    // 排除自相交情况
    if (distTool.InnerSolution()) {
        //std::cerr << "Warning: 两面存在相交或包含关系" << std::endl;
        return 0.0;
    }

    // --- 5. 返回有效距离 ---
    Standard_Real minDist = distTool.Value();
    if (minDist < tor) {
        minDist = 0.0;  // 处理浮点误差
    }

    return minDist;
}

//面分类
void ClassifyFaces(
    const std::vector<Standard_Integer>& faceIDs,
    const NCollection_DataMap<Standard_Integer, TopoDS_Face>& ID_FaceMap,
    std::vector<Standard_Integer>& planarFaces,
    std::vector<Standard_Integer>& conicalFaces,
    std::vector<Standard_Integer>& otherFaces)
{
    for (const auto& faceID : faceIDs)
    {
        if (!ID_FaceMap.IsBound(faceID))
        {
            continue; // 跳过不存在的面ID
        }

        const TopoDS_Face& face = ID_FaceMap.Find(faceID);
        TopLoc_Location loc;
        Handle(Geom_Surface) surface = BRep_Tool::Surface(face, loc);

        if (surface->DynamicType() == STANDARD_TYPE(Geom_Plane))
        {
            planarFaces.push_back(faceID);
        }
        else if (surface->DynamicType() == STANDARD_TYPE(Geom_ConicalSurface))
        {
            conicalFaces.push_back(faceID);
        }
        else
        {
            otherFaces.push_back(faceID);
        }
    }
}


#if 0
//投影法填充v型
void PerformVEx2(
    const std::vector<Standard_Integer> faceIDs,
    const std::vector<ResultAngle> resultFaces,
    const NCollection_DataMap<Standard_Integer, TopoDS_Face> ID_FaceMap,
    const NCollection_DataMap<Standard_Integer, TopoDS_Shape> ID_Component,
    TopoDS_Shape& originModel,
    const char* filePath,
    bool isSeparate)
{
    // 输入检查
    if (faceIDs.empty() || resultFaces.empty() || ID_FaceMap.IsEmpty()) {
        std::cerr << "Error: Invalid input data" << std::endl;
        return;
    }

    // 计算模型包围盒
    Bnd_Box modelBBox;
    BRepBndLib::Add(originModel, modelBBox);
    double expansionFactor = sqrt(modelBBox.SquareExtent()) * 1.0;
    if (expansionFactor < Precision::Confusion()) {
        expansionFactor = 100.0;
    }

    // 创建原始模型的深拷贝
    BRepBuilderAPI_Copy copier(originModel);
    copier.Build();

    // 存储组件更新映射 (旧组件 -> 新组件)
    NCollection_DataMap<TopoDS_Shape, TopoDS_Shape> componentReplacementMap;

    // 存储每个组件对应的所有放样体
    NCollection_DataMap<Standard_Integer, NCollection_List<TopoDS_Shape>> componentLoftsMap;

    // 处理每个目标面
    for (const Standard_Integer faceID : faceIDs) {
        for (const ResultAngle& angleData : resultFaces) {
            if (angleData.face1ID != faceID && angleData.face2ID != faceID) {
                continue;
            }

            // 获取目标面和投影面
            Standard_Integer targetFaceID = (angleData.face1ID == faceID) ? angleData.face1ID : angleData.face2ID;
            Standard_Integer projectedFaceID = (angleData.face1ID == faceID) ? angleData.face2ID : angleData.face1ID;

            if (!ID_FaceMap.IsBound(targetFaceID) || !ID_FaceMap.IsBound(projectedFaceID)) {
                std::cerr << "Warning: Face ID " << targetFaceID << " or " << projectedFaceID << " not found, skip" << std::endl;
                continue;
            }

            const TopoDS_Face& targetFace = ID_FaceMap.Find(targetFaceID);
            const TopoDS_Face& projectedFace = ID_FaceMap.Find(projectedFaceID);

            // 1. 提取并修复目标线框
            TopoDS_Wire targetWire = BRepTools::OuterWire(targetFace);
            ShapeFix_Wire targetFixer;
            targetFixer.Load(targetWire);
            targetFixer.FixConnected();
            targetFixer.Perform();
            targetWire = targetFixer.Wire();

            // 2. 生成投影线框（根据角度类型选择投影面）
            TopoDS_Wire projectedWire;
            try {
                // 判断角度类型
                bool isObtuseAngle = (angleData.angle >= 90.0); // ≥90°为钝角

                Handle(Geom_Plane) projPlane;
                if (isObtuseAngle) {
                    // 钝角：使用相邻面所在平面
                    std::cout << "钝角" << std::endl;
                    projPlane = Handle(Geom_Plane)::DownCast(BRep_Tool::Surface(projectedFace));
                }
                else {
                    // 锐角：构造过公共边且与相邻面垂直的平面
                    std::cout << "锐角" << std::endl;
                    TopTools_IndexedMapOfShape targetEdges, projectedEdges;
                    TopExp::MapShapes(targetFace, TopAbs_EDGE, targetEdges);
                    TopExp::MapShapes(projectedFace, TopAbs_EDGE, projectedEdges);

                    // 寻找公共边
                    TopoDS_Edge commonEdge;
                    for (int i = 1; i <= targetEdges.Size(); i++) {
                        if (projectedEdges.Contains(targetEdges(i))) {
                            commonEdge = TopoDS::Edge(targetEdges(i));
                            break;
                        }
                    }

                    if (commonEdge.IsNull()) {
                        std::cerr << "Warning: No common edge found, skip sharp angle processing" << std::endl;
                        continue;
                    }

                    // 获取公共边的几何信息
                    Standard_Real first, last;
                    Handle(Geom_Curve) curve = BRep_Tool::Curve(commonEdge, first, last);
                    gp_Pnt edgeMidpoint = curve->Value((first + last) / 2.0);

                    // 获取相邻面的法向量
                    Handle(Geom_Plane) adjacentPlane = Handle(Geom_Plane)::DownCast(
                        BRep_Tool::Surface(projectedFace));
                    gp_Dir adjacentNormal = adjacentPlane->Axis().Direction();

                    // 计算垂直平面的法向量（公共边方向 × 相邻面法向量）
                    gp_Vec edgeVec = curve->DN((first + last) / 2.0, 1); // 边的一阶导数（切向量）
                    gp_Vec crossVec = edgeVec ^ adjacentNormal;

                    // 检查叉积结果是否为零向量
                    if (crossVec.Magnitude() < Precision::Confusion()) {
                        std::cerr << "Warning: Unable to construct vertical plane (cross product result is zero vector), skip acute angle processing" << std::endl;
                        continue;
                    }

                    // 创建单位方向向量
                    gp_Dir newNormal(crossVec);
                    projPlane = new Geom_Plane(edgeMidpoint, newNormal);
                }

                // 创建投影面（扩大范围）
                gp_Pln planeGeometry = projPlane->Pln();
                gp_Pnt center = planeGeometry.Location();
                gp_Pnt corner1 = center.Translated(gp_Vec(-expansionFactor, -expansionFactor, 0));
                gp_Pnt corner2 = center.Translated(gp_Vec(expansionFactor, expansionFactor, 0));
                BRepBuilderAPI_MakeFace largePlane(planeGeometry, corner1.X(), corner2.X(), corner1.Y(), corner2.Y());

                // 执行投影
                BRepProj_Projection projector(targetWire, largePlane.Face(),
                    projPlane->Axis().Direction().Reversed());

                BRepBuilderAPI_MakeWire wireMaker;
                for (; projector.More(); projector.Next()) {
                    wireMaker.Add(projector.Current());
                }
                projectedWire = wireMaker.Wire();

                // 修复投影线框
                ShapeFix_Wire projFixer;
                projFixer.Load(projectedWire);
                projFixer.FixConnected();
                projFixer.Perform();
                projectedWire = projFixer.Wire();

                // 3. 方向校正
                if (!CheckAndAlignWireDirection(targetWire, projectedWire)) {
                    std::cerr << "Warning: Unable to correct wireframe orientation, skip" << std::endl;
                    continue;
                }
            }
            catch (...) {
                std::cerr << "Warning: Projection wireframe generation failed, skip" << std::endl;
                continue;
            }

            // 4. 执行放样
            try {
                BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
                loftGenerator.AddWire(targetWire);
                loftGenerator.AddWire(projectedWire);

                // 设置放样参数
                loftGenerator.SetMaxDegree(5);
                loftGenerator.SetParType(Approx_ChordLength);
                loftGenerator.CheckCompatibility(Standard_True);

                loftGenerator.Build();
                if (!loftGenerator.IsDone()) {
                    throw Standard_Failure("放样失败");
                }

                /*
                // 保存放样结果到临时文件（调试用）
                std::string loftFilename = "debug_loft_face_" + std::to_string(targetFaceID) + ".brep";
                BRepTools::Write(loftGenerator.Shape(), loftFilename.c_str());
                std::cout << "放样结果已保存到 " << loftFilename << std::endl;*/

                // === 新增：独立保存STEP文件 ===
                if (isSeparate) {
                    std::string stepFilename = std::string(filePath) +
                        "solid_" +
                        std::to_string(targetFaceID) +
                        ".step";
                    STEPControl_Writer stepWriter;
                    stepWriter.Transfer(loftGenerator.Shape(), STEPControl_AsIs);
                    if (stepWriter.Write(stepFilename.c_str()) == IFSelect_RetDone) {
                        std::cout << "The layout has been independently saved to " << stepFilename << std::endl;
                    }
                    else {
                        std::cerr << "Warning: Unable to save the layout to " << stepFilename << std::endl;
                    }
                }

                // 5. 获取目标面所属组件并记录放样体
                if (faceID_ComponentIDMap.IsBound(targetFaceID)) {
                    Standard_Integer targetComponentId = faceID_ComponentIDMap.Find(targetFaceID);
                    const TopoDS_Shape& targetComponent = ID_Component.Find(targetComponentId);

                    // 将放样体添加到对应组件的列表中
                    if (!componentLoftsMap.IsBound(targetComponentId)) {
                        componentLoftsMap.Bind(targetComponentId, NCollection_List<TopoDS_Shape>());
                    }
                    componentLoftsMap(targetComponentId).Append(loftGenerator.Shape());
                }
                else {
                    std::cerr << "Warning: Not found target face ID  " << targetFaceID << " corresponding components, skip" << std::endl;
                }
            }
            catch (...) {
                std::cerr << "Warning: Layout operation failed, skip" << std::endl;
            }
        }
    }

    // 对每个组件合并所有放样体后执行融合
    for (NCollection_DataMap<Standard_Integer, NCollection_List<TopoDS_Shape>>::Iterator it(componentLoftsMap);
        it.More(); it.Next()) {
        Standard_Integer componentId = it.Key();
        const TopoDS_Shape& targetComponent = ID_Component.Find(componentId);
        const NCollection_List<TopoDS_Shape>& loftShapes = it.Value();

        if (loftShapes.IsEmpty()) {
            continue;
        }

        // 合并所有放样体
        TopoDS_Shape combinedLoft = loftShapes.First();
        for (NCollection_List<TopoDS_Shape>::Iterator loftIt(loftShapes); loftIt.More(); loftIt.Next()) {
            if (!loftIt.Value().IsSame(combinedLoft)) {
                BRepAlgoAPI_Fuse fuser(combinedLoft, loftIt.Value());
                if (fuser.IsDone()) {
                    combinedLoft = fuser.Shape();
                }
            }
        }

        // 将合并后的放样体与原始组件融合
        BRepAlgoAPI_Fuse finalFuser(targetComponent, combinedLoft);
        if (finalFuser.IsDone()) {
            componentReplacementMap.Bind(targetComponent, finalFuser.Shape());
            std::cout << "Successfully integrated component " << componentId <<std::endl;
        }
        else {
            std::cerr << "Warning: Component " << componentId << " final fusion failure" << std::endl;
        }
    }

    std::string fusedFilename = std::string(filePath) + "fused_model.step";
    // 如果没有需要更新的组件，直接导出原始模型
    if (componentReplacementMap.IsEmpty()) {
        std::cerr << "Warning: No components need to be updated, export original model" << std::endl;
        STEPControl_Writer writer;
        writer.Transfer(originModel, STEPControl_AsIs);
        if (writer.Write(fusedFilename.c_str()) != IFSelect_RetDone) {
            std::cerr << "Error: Exporting STEP file failed" << std::endl;
        }
        return;
    }

    // 创建模型更新工具并执行替换
    BRepTools_ReShape reshapper;
    for (NCollection_DataMap<TopoDS_Shape, TopoDS_Shape>::Iterator it(componentReplacementMap);
        it.More(); it.Next()) {
        reshapper.Replace(it.Key(), it.Value());
    }

    // 应用所有替换
    originModel = reshapper.Apply(originModel);

    // 导出更新后的模型
    STEPControl_Writer writer;
    writer.Transfer(originModel, STEPControl_AsIs);
    if (writer.Write(fusedFilename.c_str()) != IFSelect_RetDone) {
        std::cerr << "Error: Exporting STEP file failed" << std::endl;
    }
    else {
        std::cout << "The model has been successfully exported to: " << fusedFilename << std::endl;
    }
}
#endif

//打印面属性
void PrintFaceProperty(Standard_Integer faceID, const NCollection_DataMap<Standard_Integer, TopoDS_Face>& ID_FaceMap)
{
    // 检查面ID是否存在
    if (!ID_FaceMap.IsBound(faceID)) {
        std::cerr << "Error: Face ID " << faceID << "not found" << std::endl;
        return;
    }

    const TopoDS_Face& face = ID_FaceMap.Find(faceID);
    //std::cout << "\n=== 面 " << faceID << " 的属性 ===" << std::endl;

    // 1. 计算面积
    GProp_GProps areaProps;
    BRepGProp::SurfaceProperties(face, areaProps);
    std::cout << "面积: " << areaProps.Mass() << std::endl;

    // 2. 计算周长
    double perimeter = 0.0;
    TopTools_IndexedMapOfShape edges;
    TopExp::MapShapes(face, TopAbs_EDGE, edges);

    for (int i = 1; i <= edges.Extent(); ++i) {
        const TopoDS_Edge& edge = TopoDS::Edge(edges(i));
        Standard_Real first, last;
        Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);

        if (!curve.IsNull()) {
            // 直接使用BRepAdaptor_Curve计算单边长度
            BRepAdaptor_Curve adaptor(edge);
            perimeter += GCPnts_AbscissaPoint::Length(adaptor, first, last, Precision::Confusion());
        }
    }
    std::cout << "周长: " << perimeter << std::endl;

    // 3. 输出曲面类型和额外属性
    Handle(Geom_Surface) surface = BRep_Tool::Surface(face);
    if (surface->IsKind(STANDARD_TYPE(Geom_Plane))) {
        std::cout << "类型: 平面" << std::endl;
    }
    else if (surface->IsKind(STANDARD_TYPE(Geom_CylindricalSurface))) {
        std::cout << "类型：圆柱面" << std::endl;
        Handle(Geom_CylindricalSurface) cylinder = Handle(Geom_CylindricalSurface)::DownCast(surface);
        std::cout << "圆柱半径: " << cylinder->Cylinder().Radius() << std::endl;
    }
    else if (surface->IsKind(STANDARD_TYPE(Geom_ConicalSurface))) {
        std::cout << "类型：圆锥面" << std::endl;
        Handle(Geom_ConicalSurface) cone = Handle(Geom_ConicalSurface)::DownCast(surface);
        double semiAngle = cone->Cone().SemiAngle();                         // 半顶角（弧度）

        std::cout << "半顶角: " << semiAngle * 180.0 / M_PI << "°" << std::endl;
        std::cout << "圆锥体角度: " << 2 * semiAngle * 180.0 / M_PI << "°" << std::endl;
    }
    else {
        std::cout << "类型: 其他曲面 (" << surface->DynamicType()->Name() << ")" << std::endl;
    }
}

double FaceProperty1(Standard_Integer faceID, const NCollection_DataMap<Standard_Integer, TopoDS_Face>& ID_FaceMap,
    int calcBranch, int typeBranch)
{
    // 检查面ID是否存在
    if (!ID_FaceMap.IsBound(faceID)) {
        std::cerr << "错误: 未找到面ID " << faceID << std::endl;
        return -1.0;
    }

    const TopoDS_Face& face = ID_FaceMap.Find(faceID);

    // 获取曲面类型
    Handle(Geom_Surface) surface = BRep_Tool::Surface(face);
    int surfaceType = 3; // 默认为其他类型
    if (surface->IsKind(STANDARD_TYPE(Geom_Plane))) {
        surfaceType = 0;
    }
    else if (surface->IsKind(STANDARD_TYPE(Geom_CylindricalSurface))) {
        surfaceType = 1;
    }
    else if (surface->IsKind(STANDARD_TYPE(Geom_ConicalSurface))) {
        surfaceType = 2;
    }

    // 根据计算分支和类型分支返回相应属性
    switch (calcBranch) {
    case 0: // 测类型
        if (typeBranch == -1) {
            return (double)surfaceType;
        }
        break;

    case 1: // 测面积
    {
        GProp_GProps areaProps;
        BRepGProp::SurfaceProperties(face, areaProps);
        return areaProps.Mass();
    }

    case 2: // 测周长
    {
        double perimeter = 0.0;
        TopTools_IndexedMapOfShape edges;
        TopExp::MapShapes(face, TopAbs_EDGE, edges);

        for (int i = 1; i <= edges.Extent(); ++i) {
            const TopoDS_Edge& edge = TopoDS::Edge(edges(i));
            Standard_Real first, last;
            Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);

            if (!curve.IsNull()) {
                BRepAdaptor_Curve adaptor(edge);
                perimeter += GCPnts_AbscissaPoint::Length(adaptor, first, last, Precision::Confusion());
            }
        }
        return perimeter;
    }

    case 3: // 测圆柱半径
        if (typeBranch == 1 && surfaceType == 1) {
            Handle(Geom_CylindricalSurface) cylinder = Handle(Geom_CylindricalSurface)::DownCast(surface);
            return cylinder->Cylinder().Radius();
        }
        break;

    case 4: // 测圆锥体角度
        if (typeBranch == 2 && surfaceType == 2) {
            Handle(Geom_ConicalSurface) cone = Handle(Geom_ConicalSurface)::DownCast(surface);
            double semiAngle = cone->Cone().SemiAngle();
            return 2 * semiAngle * 180.0 / M_PI;
        }
        break;

    case 5: // 测半顶角
        if (typeBranch == 2 && surfaceType == 2) {
            Handle(Geom_ConicalSurface) cone = Handle(Geom_ConicalSurface)::DownCast(surface);
            return cone->Cone().SemiAngle() * 180.0 / M_PI;
        }
        break;

    case 6: // 圆柱面长弧长
    case 7: // 圆柱面短弧长
    case 8: // 圆锥面长弧长
    case 9: // 圆锥面短弧长
    {
        if ((calcBranch == 6 || calcBranch == 7) && surfaceType != 1) return -1.0;
        if ((calcBranch == 8 || calcBranch == 9) && surfaceType != 2) return -1.0;

        // 收集所有非直线边的弧长
        std::vector<double> arcLengths;
        TopTools_IndexedMapOfShape edges;
        TopExp::MapShapes(face, TopAbs_EDGE, edges);

        for (int i = 1; i <= edges.Extent(); ++i) {
            const TopoDS_Edge& edge = TopoDS::Edge(edges(i));
            Standard_Real first, last;
            Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);

            if (!curve.IsNull() && !curve->IsKind(STANDARD_TYPE(Geom_Line))) {
                BRepAdaptor_Curve adaptor(edge);
                double length = GCPnts_AbscissaPoint::Length(adaptor, first, last, Precision::Confusion());
                arcLengths.push_back(length);
            }
        }

        // 排序弧长
        std::sort(arcLengths.begin(), arcLengths.end());

        // 返回相应的弧长
        if (arcLengths.empty()) return 0.0;

        if (calcBranch == 6 || calcBranch == 8) { // 长弧长
            return arcLengths.back();
        }
        else { // 短弧长
            return arcLengths.front();
        }
    }

    default:
        std::cerr << "错误: 无效的计算分支 " << calcBranch << std::endl;
        break;
    }

    return -1.0; // 默认返回错误值
}


//打印当前时间
void printCurrentTime() {
    // 获取当前时间点
    auto now = std::chrono::system_clock::now();

    // 转换为time_t（C风格时间）
    std::time_t now_time = std::chrono::system_clock::to_time_t(now);

    // 转换为本地时间
    std::tm* local_time = std::localtime(&now_time);

    // 输出格式化时间
    std::cout << "当前时间: "
        << std::put_time(local_time, "%Y-%m-%d %H:%M:%S")
        << std::endl;
}
#if 0
//v型和圆锥面统一填充初版
void PerformAllFaces(
    const std::vector<Standard_Integer>& faceIDs,
    const std::vector<ResultAngle>& resultFaces,
    const NCollection_DataMap<Standard_Integer, TopoDS_Face>& ID_FaceMap,
    const NCollection_DataMap<Standard_Integer, TopoDS_Face>& ID_coneFaceMap,
    const NCollection_DataMap<Standard_Integer, Standard_Integer>& faceID_ComponentIDMap,
    const NCollection_DataMap<Standard_Integer, TopoDS_Shape>& ID_Component,
    TopoDS_Shape& originModel,
    const char* filePath,
    bool isSeparate)
{
    // ==================== 1. 输入检查 ====================
    if (faceIDs.empty() || ID_FaceMap.IsEmpty()) {
        std::cerr << "Error: Invalid input data" << std::endl;
        return;
    }

    // ==================== 2. 面分类 ====================
    std::vector<Standard_Integer> planarFaces, conicalFaces;

    // 分类逻辑（优化：减少临时对象）
    for (const auto& faceID : faceIDs) {
        if (!ID_FaceMap.IsBound(faceID)) continue;

        const TopoDS_Face& face = ID_FaceMap.Find(faceID);
        TopLoc_Location loc;
        Handle(Geom_Surface) surface = BRep_Tool::Surface(face, loc);

        if (surface->DynamicType() == STANDARD_TYPE(Geom_Plane)) {
            planarFaces.push_back(faceID);
        }
        else if (surface->DynamicType() == STANDARD_TYPE(Geom_ConicalSurface)) {
            conicalFaces.push_back(faceID);
        }
    }

    if (planarFaces.empty() && conicalFaces.empty()) {
        std::cerr << "Warning: No planar or conical faces to process" << std::endl;
        return;
    }

    // ==================== 3. 计算模型包围盒 ====================
    Bnd_Box modelBBox;
    BRepBndLib::Add(originModel, modelBBox);
    double expansionFactor = sqrt(modelBBox.SquareExtent()) * 1.0;
    if (expansionFactor < Precision::Confusion()) {
        expansionFactor = 100.0;
    }

    // ==================== 4. 初始化数据结构 ====================
    NCollection_DataMap<TopoDS_Shape, TopoDS_Shape> componentReplacementMap;
    NCollection_DataMap<Standard_Integer, NCollection_List<TopoDS_Shape>> componentLoftsMap;

    // ==================== 5. 处理平面面 ====================
    const size_t PLANAR_BATCH_SIZE = 50; // 分批处理平面面
    for (size_t batchStart = 0; batchStart < planarFaces.size(); batchStart += PLANAR_BATCH_SIZE) {
        size_t batchEnd = std::min(batchStart + PLANAR_BATCH_SIZE, planarFaces.size());

        for (size_t i = batchStart; i < batchEnd; ++i) {
            Standard_Integer faceID = planarFaces[i];

            for (const ResultAngle& angleData : resultFaces) {
                if (angleData.face1ID != faceID && angleData.face2ID != faceID) continue;

                Standard_Integer targetFaceID = (angleData.face1ID == faceID) ? angleData.face1ID : angleData.face2ID;
                Standard_Integer projectedFaceID = (angleData.face1ID == faceID) ? angleData.face2ID : angleData.face1ID;

                if (!ID_FaceMap.IsBound(targetFaceID) || !ID_FaceMap.IsBound(projectedFaceID)) {
                    std::cerr << "Warning: Face ID " << targetFaceID << " or " << projectedFaceID << " not found, skip" << std::endl;
                    continue;
                }

                const TopoDS_Face& targetFace = ID_FaceMap.Find(targetFaceID);
                const TopoDS_Face& projectedFace = ID_FaceMap.Find(projectedFaceID);

                // 提取并修复目标线框（使用局部作用域及时释放资源）
                TopoDS_Wire targetWire;
                {
                    TopoDS_Wire outerWire = BRepTools::OuterWire(targetFace);
                    ShapeFix_Wire targetFixer;
                    targetFixer.Load(outerWire);
                    targetFixer.FixConnected();
                    targetFixer.Perform();
                    targetWire = targetFixer.Wire();
                }

                // 生成投影线框
                TopoDS_Wire projectedWire;
                try {
                    bool isObtuseAngle = (angleData.angle >= 90.0);
                    Handle(Geom_Plane) projPlane;

                    if (isObtuseAngle) {
                        projPlane = Handle(Geom_Plane)::DownCast(BRep_Tool::Surface(projectedFace));
                    }
                    else {
                        // 锐角处理逻辑（优化：减少临时对象）
                        TopoDS_Edge commonEdge;
                        {
                            TopTools_IndexedMapOfShape targetEdges, projectedEdges;
                            TopExp::MapShapes(targetFace, TopAbs_EDGE, targetEdges);
                            TopExp::MapShapes(projectedFace, TopAbs_EDGE, projectedEdges);

                            for (int i = 1; i <= targetEdges.Size(); i++) {
                                if (projectedEdges.Contains(targetEdges(i))) {
                                    commonEdge = TopoDS::Edge(targetEdges(i));
                                    break;
                                }
                            }
                        }

                        if (commonEdge.IsNull()) {
                            std::cerr << "Warning: No common edge found, skip sharp angle processing" << std::endl;
                            continue;
                        }

                        Standard_Real first, last;
                        Handle(Geom_Curve) curve = BRep_Tool::Curve(commonEdge, first, last);
                        gp_Pnt edgeMidpoint = curve->Value((first + last) / 2.0);

                        Handle(Geom_Plane) adjacentPlane = Handle(Geom_Plane)::DownCast(
                            BRep_Tool::Surface(projectedFace));
                        gp_Dir adjacentNormal = adjacentPlane->Axis().Direction();

                        gp_Vec edgeVec = curve->DN((first + last) / 2.0, 1);
                        gp_Vec crossVec = edgeVec ^ adjacentNormal;

                        if (crossVec.Magnitude() < Precision::Confusion()) {
                            std::cerr << "Warning: Unable to construct vertical plane, skip acute angle processing" << std::endl;
                            continue;
                        }

                        projPlane = new Geom_Plane(edgeMidpoint, gp_Dir(crossVec));
                    }

                    // 创建扩展投影面（使用局部作用域）
                    BRepBuilderAPI_MakeFace largePlane;
                    {
                        gp_Pln planeGeometry = projPlane->Pln();
                        gp_Pnt center = planeGeometry.Location();
                        gp_Pnt corner1 = center.Translated(gp_Vec(-expansionFactor, -expansionFactor, 0));
                        gp_Pnt corner2 = center.Translated(gp_Vec(expansionFactor, expansionFactor, 0));
                        largePlane = BRepBuilderAPI_MakeFace(planeGeometry, corner1.X(), corner2.X(), corner1.Y(), corner2.Y());
                    }

                    // 执行投影
                    {
                        BRepProj_Projection projector(targetWire, largePlane.Face(),
                            projPlane->Axis().Direction().Reversed());

                        BRepBuilderAPI_MakeWire wireMaker;
                        for (; projector.More(); projector.Next()) {
                            wireMaker.Add(projector.Current());
                        }
                        projectedWire = wireMaker.Wire();
                    }

                    // 修复投影线框（使用局部作用域）
                    {
                        ShapeFix_Wire projFixer;
                        projFixer.Load(projectedWire);
                        projFixer.FixConnected();
                        projFixer.Perform();
                        projectedWire = projFixer.Wire();
                    }

                    if (!CheckAndAlignWireDirection(targetWire, projectedWire)) {
                        std::cerr << "Warning: Unable to correct wireframe orientation, skip" << std::endl;
                        continue;
                    }
                }
                catch (...) {
                    std::cerr << "Warning: Projection wireframe generation failed, skip" << std::endl;
                    continue;
                }

                // 执行放样（使用局部作用域及时释放资源）
                try {
                    TopoDS_Shape loftShape;
                    {
                        BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
                        loftGenerator.AddWire(targetWire);
                        loftGenerator.AddWire(projectedWire);
                        loftGenerator.SetMaxDegree(5);
                        loftGenerator.SetParType(Approx_ChordLength);
                        loftGenerator.CheckCompatibility(Standard_True);
                        loftGenerator.Build();

                        if (!loftGenerator.IsDone()) {
                            throw Standard_Failure("Loft failed");
                        }
                        loftShape = loftGenerator.Shape();
                    }

                    // 独立保存
                    if (isSeparate) {
                        std::string stepFilename = std::string(filePath) +
                            "solid_" + std::to_string(targetFaceID) + ".step";
                        STEPControl_Writer stepWriter;
                        stepWriter.Transfer(loftShape, STEPControl_AsIs);
                        stepWriter.Write(stepFilename.c_str());
                    }

                    // 记录到组件
                    if (faceID_ComponentIDMap.IsBound(targetFaceID)) {
                        Standard_Integer targetComponentId = faceID_ComponentIDMap.Find(targetFaceID);
                        if (!componentLoftsMap.IsBound(targetComponentId)) {
                            componentLoftsMap.Bind(targetComponentId, NCollection_List<TopoDS_Shape>());
                        }
                        componentLoftsMap(targetComponentId).Append(loftShape);
                    }
                }
                catch (...) {
                    std::cerr << "Warning: Loft operation failed, skip" << std::endl;
                }
            }
        }
    }

    // ==================== 6. 处理圆锥面 ====================
    const size_t CONICAL_BATCH_SIZE = 30; // 分批处理圆锥面
    for (size_t batchStart = 0; batchStart < conicalFaces.size(); batchStart += CONICAL_BATCH_SIZE) {
        size_t batchEnd = std::min(batchStart + CONICAL_BATCH_SIZE, conicalFaces.size());

        for (size_t i = batchStart; i < batchEnd; ++i) {
            Standard_Integer conefaceID = conicalFaces[i];

            if (!ID_coneFaceMap.IsBound(conefaceID)) {
                std::cerr << "Warning: Conical face ID " << conefaceID << " not found, skip" << std::endl;
                continue;
            }

            const TopoDS_Face& coneFace = ID_coneFaceMap.Find(conefaceID);
            Handle(Geom_Surface) surface = BRep_Tool::Surface(coneFace);

            if (!surface->IsKind(STANDARD_TYPE(Geom_ConicalSurface))) {
                std::cerr << "Warning: Face " << conefaceID << " is not conical, skip" << std::endl;
                continue;
            }

            Handle(Geom_ConicalSurface) coneSurface = Handle(Geom_ConicalSurface)::DownCast(surface);
            gp_Dir axisDir = coneSurface->Axis().Direction();

            // 提取圆弧边（使用局部作用域）
            std::vector<TopoDS_Edge> arcEdges;
            {
                TopExp_Explorer edgeExplorer(coneFace, TopAbs_EDGE);
                while (edgeExplorer.More()) {
                    const TopoDS_Edge& edge = TopoDS::Edge(edgeExplorer.Current());
                    Standard_Real first, last;
                    Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);
                    if (!curve.IsNull() && curve->IsKind(STANDARD_TYPE(Geom_Circle))) {
                        arcEdges.push_back(edge);
                    }
                    edgeExplorer.Next();
                }
            }

            if (arcEdges.empty()) {
                std::cerr << "Warning: Conical surface " << conefaceID << " has no arc edges, skip" << std::endl;
                continue;
            }

            // 提取并修复目标线框（使用局部作用域）
            TopoDS_Wire targetWire;
            {
                TopoDS_Wire outerWire = BRepTools::OuterWire(coneFace);
                ShapeFix_Wire wireFixer;
                wireFixer.Load(outerWire);
                wireFixer.Perform();
                targetWire = wireFixer.Wire();
            }

            Handle(Geom_Plane) projPlane;
            if (arcEdges.size() == 2) {
                // 双圆弧边：使用短圆弧所在平面
                double len1 = CalculateEdgeLength(arcEdges[0]);
                double len2 = CalculateEdgeLength(arcEdges[1]);
                TopoDS_Edge shortArc = (len1 < len2) ? arcEdges[0] : arcEdges[1];

                Standard_Real arcFirst, arcLast;
                Handle(Geom_Curve) shortArcCurve = BRep_Tool::Curve(shortArc, arcFirst, arcLast);
                Handle(Geom_Circle) shortArcCircle = Handle(Geom_Circle)::DownCast(shortArcCurve);
                if (!shortArcCircle.IsNull()) {
                    projPlane = new Geom_Plane(shortArcCircle->Position());
                }
            }
            else if (arcEdges.size() == 1) {
                // 单圆弧边：使用圆锥轴线方向的反向
                projPlane = new Geom_Plane(coneSurface->Apex(), axisDir.Reversed());
            }

            if (projPlane.IsNull()) {
                std::cerr << "Error: Failed to create projection plane for conical surface " << conefaceID << std::endl;
                continue;
            }

            // 创建扩展投影面（使用局部作用域）
            BRepBuilderAPI_MakeFace largePlane;
            {
                gp_Pln planeGeometry = projPlane->Pln();
                gp_Pnt center = planeGeometry.Location();
                double actualExpansion = (arcEdges.size() == 1) ? expansionFactor * 1.5 : expansionFactor;
                gp_Pnt corner1 = center.Translated(gp_Vec(-actualExpansion, -actualExpansion, 0));
                gp_Pnt corner2 = center.Translated(gp_Vec(actualExpansion, actualExpansion, 0));
                largePlane = BRepBuilderAPI_MakeFace(planeGeometry, corner1.X(), corner2.X(), corner1.Y(), corner2.Y());
            }

            // 生成投影线框（使用局部作用域）
            TopoDS_Wire projectedWire;
            try {
                gp_Dir projDir = (arcEdges.size() == 1) ?
                    axisDir.Reversed() :
                    projPlane->Axis().Direction().Reversed();

                {
                    BRepProj_Projection projector(targetWire, largePlane.Face(), projDir);
                    BRepBuilderAPI_MakeWire wireMaker;
                    for (; projector.More(); projector.Next()) {
                        wireMaker.Add(projector.Current());
                    }
                    projectedWire = wireMaker.Wire();
                }

                {
                    ShapeFix_Wire projFixer;
                    projFixer.Load(projectedWire);
                    projFixer.FixConnected();
                    projFixer.Perform();
                    projectedWire = projFixer.Wire();
                }

                if (!CheckAndAlignWireDirection(targetWire, projectedWire)) {
                    std::cerr << "Warning: Failed to align wire direction, skip" << std::endl;
                    continue;
                }
            }
            catch (...) {
                std::cerr << "Warning: Projection wire generation failed, skip" << std::endl;
                continue;
            }

            // 执行放样（使用局部作用域）
            try {
                TopoDS_Shape loftShape;
                {
                    BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
                    loftGenerator.AddWire(targetWire);
                    loftGenerator.AddWire(projectedWire);

                    if (arcEdges.size() == 1) {
                        loftGenerator.SetMaxDegree(3);
                    }
                    else {
                        loftGenerator.SetMaxDegree(5);
                    }
                    loftGenerator.SetParType(Approx_ChordLength);

                    loftGenerator.Build();
                    if (!loftGenerator.IsDone()) {
                        throw Standard_Failure("Loft failed");
                    }
                    loftShape = loftGenerator.Shape();
                }

                // 独立保存
                if (isSeparate) {
                    std::string stepFilename = std::string(filePath) +
                        "solid_" + std::to_string(conefaceID) + ".step";
                    STEPControl_Writer stepWriter;
                    stepWriter.Transfer(loftShape, STEPControl_AsIs);
                    stepWriter.Write(stepFilename.c_str());
                }

                // 记录到组件
                if (faceID_ComponentIDMap.IsBound(conefaceID)) {
                    Standard_Integer componentId = faceID_ComponentIDMap.Find(conefaceID);
                    if (!componentLoftsMap.IsBound(componentId)) {
                        componentLoftsMap.Bind(componentId, NCollection_List<TopoDS_Shape>());
                    }
                    componentLoftsMap(componentId).Append(loftShape);
                }
            }
            catch (...) {
                std::cerr << "Warning: Loft operation failed, skip" << std::endl;
            }
        }
    }

    // ==================== 7. 合并放样体并更新模型 ====================
    for (NCollection_DataMap<Standard_Integer, NCollection_List<TopoDS_Shape>>::Iterator it(componentLoftsMap);
        it.More(); it.Next()) {
        Standard_Integer componentId = it.Key();
        const TopoDS_Shape& targetComponent = ID_Component.Find(componentId);
        const NCollection_List<TopoDS_Shape>& loftShapes = it.Value();

        if (loftShapes.IsEmpty()) continue;

        // 合并放样体（使用局部作用域）
        TopoDS_Shape combinedLoft;
        {
            combinedLoft = loftShapes.First();
            for (NCollection_List<TopoDS_Shape>::Iterator loftIt(loftShapes); loftIt.More(); loftIt.Next()) {
                if (!loftIt.Value().IsSame(combinedLoft)) {
                    BRepAlgoAPI_Fuse fuser(combinedLoft, loftIt.Value());
                    if (fuser.IsDone()) {
                        combinedLoft = fuser.Shape();
                    }
                }
            }
        }

        // 与原始组件融合
        {
            BRepAlgoAPI_Fuse finalFuser(targetComponent, combinedLoft);
            if (finalFuser.IsDone()) {
                componentReplacementMap.Bind(targetComponent, finalFuser.Shape());
            }
        }
    }

    // ==================== 8. 更新模型并导出 ====================
    if (!componentReplacementMap.IsEmpty()) {
        BRepTools_ReShape reshapper;
        for (NCollection_DataMap<TopoDS_Shape, TopoDS_Shape>::Iterator it(componentReplacementMap);
            it.More(); it.Next()) {
            reshapper.Replace(it.Key(), it.Value());
        }
        originModel = reshapper.Apply(originModel);
    }

    // 保存最终模型
    std::string fusedFilename = std::string(filePath) + "fused_model.step";
    STEPControl_Writer writer;
    writer.Transfer(originModel, STEPControl_AsIs);
    if (writer.Write(fusedFilename.c_str()) != IFSelect_RetDone) {
        std::cerr << "Error: Failed to export STEP file" << std::endl;
    }
    else {
        std::cout << "Model successfully exported to: " << fusedFilename << std::endl;
    }
}
#endif

#if 0
void PerformAllFacesEx(
    const std::vector<Standard_Integer>& faceIDs,
    const std::vector<ResultAngle>& resultFaces,
    const NCollection_DataMap<Standard_Integer, ResultPair>& resultsParallel,
    const NCollection_DataMap<Standard_Integer, TopoDS_Face>& ID_FaceMap,
    const NCollection_DataMap<Standard_Integer, TopoDS_Face>& ID_coneFaceMap,
    const NCollection_DataMap<Standard_Integer, Standard_Integer>& faceID_ComponentIDMap,
    const NCollection_DataMap<Standard_Integer, TopoDS_Shape>& ID_Component,
    TopoDS_Shape& originModel,
    const char* filePath,
    bool isSeparate)
{
    if (faceIDs.empty() || ID_FaceMap.IsEmpty()) {
        std::cerr << "Error: Invalid input data" << std::endl;
        return;
    }

    std::vector<Standard_Integer> planarFaces, conicalFaces;

    for (const auto& faceID : faceIDs) {
        if (!ID_FaceMap.IsBound(faceID)) continue;

        const TopoDS_Face& face = ID_FaceMap.Find(faceID);
        TopLoc_Location loc;
        Handle(Geom_Surface) surface = BRep_Tool::Surface(face, loc);

        if (surface->DynamicType() == STANDARD_TYPE(Geom_Plane)) {
            planarFaces.push_back(faceID);
        }
        else if (surface->DynamicType() == STANDARD_TYPE(Geom_ConicalSurface)) {
            conicalFaces.push_back(faceID);
        }
    }

    if (planarFaces.empty() && conicalFaces.empty()) {
        std::cerr << "Warning: No planar or conical faces to process" << std::endl;
        return;
    }

    Bnd_Box modelBBox;
    BRepBndLib::Add(originModel, modelBBox);
    double expansionFactor = sqrt(modelBBox.SquareExtent()) * 1.0;
    if (expansionFactor < Precision::Confusion()) {
        expansionFactor = 100.0;
    }

    NCollection_DataMap<TopoDS_Shape, TopoDS_Shape> componentReplacementMap;
    NCollection_DataMap<Standard_Integer, NCollection_List<TopoDS_Shape>> componentLoftsMap;

    const size_t PLANAR_BATCH_SIZE = 50;
    for (size_t batchStart = 0; batchStart < planarFaces.size(); batchStart += PLANAR_BATCH_SIZE) {
        size_t batchEnd = std::min(batchStart + PLANAR_BATCH_SIZE, planarFaces.size());

        for (size_t i = batchStart; i < batchEnd; ++i) {
            Standard_Integer faceID = planarFaces[i];
            bool isParallelCase = resultsParallel.IsBound(faceID);
            Standard_Integer pairedFaceID = -1;

            if (isParallelCase) {
                const ResultPair& pair = resultsParallel.Find(faceID);
                pairedFaceID = (pair.face1ID == faceID) ? pair.face2ID : pair.face1ID;

                if (!ID_FaceMap.IsBound(pairedFaceID)) {
                    std::cerr << "Warning: Paired face ID " << pairedFaceID << " not found, skip" << std::endl;
                    continue;
                }

                const TopoDS_Face& face1 = ID_FaceMap.Find(faceID);
                const TopoDS_Face& face2 = ID_FaceMap.Find(pairedFaceID);

                TopoDS_Wire wire1, wire2;
                {
                    TopoDS_Wire outerWire = BRepTools::OuterWire(face1);
                    ShapeFix_Wire fixer;
                    fixer.Load(outerWire);
                    fixer.Perform();
                    wire1 = fixer.Wire();
                }
                {
                    TopoDS_Wire outerWire = BRepTools::OuterWire(face2);
                    ShapeFix_Wire fixer;
                    fixer.Load(outerWire);
                    fixer.Perform();
                    wire2 = fixer.Wire();
                }

                TopoDS_Shape loftShape;
                try {
                    BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
                    loftGenerator.AddWire(wire1);
                    loftGenerator.AddWire(wire2);
                    loftGenerator.SetMaxDegree(5);
                    loftGenerator.SetParType(Approx_ChordLength);
                    loftGenerator.CheckCompatibility(Standard_True);
                    loftGenerator.Build();

                    if (!loftGenerator.IsDone()) {
                        throw Standard_Failure("Loft failed");
                    }
                    loftShape = loftGenerator.Shape();
                }
                catch (...) {
                    std::cerr << "Warning: Loft operation failed for parallel faces, skip" << std::endl;
                    continue;
                }

                if (isSeparate) {
                    std::string stepFilename = std::string(filePath) +
                        "solid_" + std::to_string(faceID) + "_parallel.step";
                    STEPControl_Writer stepWriter;
                    stepWriter.Transfer(loftShape, STEPControl_AsIs);
                    stepWriter.Write(stepFilename.c_str());
                }

                Standard_Integer targetComponentId = -1;
                if (faceID_ComponentIDMap.IsBound(faceID)) {
                    targetComponentId = faceID_ComponentIDMap.Find(faceID);
                }
                else if (faceID_ComponentIDMap.IsBound(pairedFaceID)) {
                    targetComponentId = faceID_ComponentIDMap.Find(pairedFaceID);
                }

                if (targetComponentId != -1) {
                    if (!componentLoftsMap.IsBound(targetComponentId)) {
                        componentLoftsMap.Bind(targetComponentId, NCollection_List<TopoDS_Shape>());
                    }
                    componentLoftsMap(targetComponentId).Append(loftShape);
                }
            }
            else {
                for (const ResultAngle& angleData : resultFaces) {
                    if (angleData.face1ID != faceID && angleData.face2ID != faceID) continue;

                    Standard_Integer targetFaceID = (angleData.face1ID == faceID) ? angleData.face1ID : angleData.face2ID;
                    Standard_Integer adjacentFaceID = (angleData.face1ID == faceID) ? angleData.face2ID : angleData.face1ID;

                    if (!ID_FaceMap.IsBound(targetFaceID) || !ID_FaceMap.IsBound(adjacentFaceID)) {
                        std::cerr << "Warning: Face ID " << targetFaceID << " or " << adjacentFaceID << " not found, skip" << std::endl;
                        continue;
                    }

                    const TopoDS_Face& targetFace = ID_FaceMap.Find(targetFaceID);
                    const TopoDS_Face& adjacentFace = ID_FaceMap.Find(adjacentFaceID);

                    TopoDS_Edge commonEdge;
                    {
                        TopTools_IndexedMapOfShape targetEdges, adjacentEdges;
                        TopExp::MapShapes(targetFace, TopAbs_EDGE, targetEdges);
                        TopExp::MapShapes(adjacentFace, TopAbs_EDGE, adjacentEdges);

                        for (int i = 1; i <= targetEdges.Size(); i++) {
                            if (adjacentEdges.Contains(targetEdges(i))) {
                                commonEdge = TopoDS::Edge(targetEdges(i));
                                break;
                            }
                        }
                    }

                    if (commonEdge.IsNull()) {
                        std::cerr << "Warning: No common edge found between faces " << targetFaceID
                            << " and " << adjacentFaceID << ", skip" << std::endl;
                        continue;
                    }

                    TopoDS_Edge oppositeEdge;
                    {
                        TopExp_Explorer vertexExp(commonEdge, TopAbs_VERTEX);
                        TopoDS_Vertex vertex1 = TopoDS::Vertex(vertexExp.Current());
                        vertexExp.Next();
                        TopoDS_Vertex vertex2 = TopoDS::Vertex(vertexExp.Current());

                        TopExp_Explorer edgeExp(targetFace, TopAbs_EDGE);
                        for (; edgeExp.More(); edgeExp.Next()) {
                            const TopoDS_Edge& currentEdge = TopoDS::Edge(edgeExp.Current());
                            if (currentEdge.IsSame(commonEdge)) continue;

                            bool isConnected = false;
                            TopExp_Explorer currentEdgeVertexExp(currentEdge, TopAbs_VERTEX);
                            for (; currentEdgeVertexExp.More(); currentEdgeVertexExp.Next()) {
                                const TopoDS_Vertex& currentVertex = TopoDS::Vertex(currentEdgeVertexExp.Current());
                                if (currentVertex.IsSame(vertex1) || currentVertex.IsSame(vertex2)) {
                                    isConnected = true;
                                    break;
                                }
                            }

                            if (!isConnected) {
                                oppositeEdge = currentEdge;
                                break;
                            }
                        }
                    }

                    if (oppositeEdge.IsNull()) {
                        std::cerr << "Warning: Unable to find opposite edge for face " << targetFaceID << ", skip" << std::endl;
                        continue;
                    }

                    TopoDS_Face projectionFace;
                    if (faceID_ComponentIDMap.IsBound(targetFaceID)) {
                        Standard_Integer componentID = faceID_ComponentIDMap.Find(targetFaceID);
                        const TopoDS_Shape& component = ID_Component.Find(componentID);

                        TopTools_IndexedMapOfShape componentFaces;
                        TopExp::MapShapes(component, TopAbs_FACE, componentFaces);

                        for (int i = 1; i <= componentFaces.Size(); i++) {
                            const TopoDS_Face& candidateFace = TopoDS::Face(componentFaces(i));
                            if (candidateFace.IsSame(targetFace)) continue;

                            TopTools_IndexedMapOfShape candidateEdges;
                            TopExp::MapShapes(candidateFace, TopAbs_EDGE, candidateEdges);

                            for (int j = 1; j <= candidateEdges.Size(); j++) {
                                if (candidateEdges(j).IsSame(oppositeEdge)) {
                                    projectionFace = candidateFace;
                                    break;
                                }
                            }
                            if (!projectionFace.IsNull()) break;
                        }
                    }

                    if (projectionFace.IsNull()) {
                        std::cerr << "Warning: Unable to find projection face for face " << targetFaceID << ", skip" << std::endl;
                        continue;
                    }

                    TopoDS_Wire targetWire;
                    {
                        TopoDS_Wire outerWire = BRepTools::OuterWire(targetFace);
                        ShapeFix_Wire targetFixer;
                        targetFixer.Load(outerWire);
                        targetFixer.FixConnected();
                        targetFixer.Perform();
                        targetWire = targetFixer.Wire();
                    }

                    Handle(Geom_Plane) projPlane = Handle(Geom_Plane)::DownCast(BRep_Tool::Surface(projectionFace));
                    if (projPlane.IsNull()) {
                        std::cerr << "Warning: Projection face is not planar for face " << targetFaceID << ", skip" << std::endl;
                        continue;
                    }

                    BRepBuilderAPI_MakeFace largePlane;
                    {
                        gp_Pln planeGeometry = projPlane->Pln();
                        gp_Pnt center = planeGeometry.Location();
                        gp_Pnt corner1 = center.Translated(gp_Vec(-expansionFactor, -expansionFactor, 0));
                        gp_Pnt corner2 = center.Translated(gp_Vec(expansionFactor, expansionFactor, 0));
                        largePlane = BRepBuilderAPI_MakeFace(planeGeometry, corner1.X(), corner2.X(), corner1.Y(), corner2.Y());
                    }

                    TopoDS_Wire projectedWire;
                    try {
                        BRepProj_Projection projector(targetWire, largePlane.Face(),
                            projPlane->Axis().Direction().Reversed());

                        BRepBuilderAPI_MakeWire wireMaker;
                        for (; projector.More(); projector.Next()) {
                            wireMaker.Add(projector.Current());
                        }
                        projectedWire = wireMaker.Wire();

                        ShapeFix_Wire projFixer;
                        projFixer.Load(projectedWire);
                        projFixer.FixConnected();
                        projFixer.Perform();
                        projectedWire = projFixer.Wire();

                        if (!CheckAndAlignWireDirection(targetWire, projectedWire)) {
                            std::cerr << "Warning: Unable to correct wireframe orientation, skip" << std::endl;
                            continue;
                        }
                    }
                    catch (...) {
                        std::cerr << "Warning: Projection wireframe generation failed, skip" << std::endl;
                        continue;
                    }

                    try {
                        TopoDS_Shape loftShape;
                        {
                            BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
                            loftGenerator.AddWire(targetWire);
                            loftGenerator.AddWire(projectedWire);
                            loftGenerator.SetMaxDegree(5);
                            loftGenerator.SetParType(Approx_ChordLength);
                            loftGenerator.CheckCompatibility(Standard_True);
                            loftGenerator.Build();

                            if (!loftGenerator.IsDone()) {
                                throw Standard_Failure("Loft failed");
                            }
                            loftShape = loftGenerator.Shape();
                        }

                        if (isSeparate) {
                            std::string stepFilename = std::string(filePath) +
                                "solid_" + std::to_string(targetFaceID) + ".step";
                            STEPControl_Writer stepWriter;
                            stepWriter.Transfer(loftShape, STEPControl_AsIs);
                            stepWriter.Write(stepFilename.c_str());
                        }

                        if (faceID_ComponentIDMap.IsBound(targetFaceID)) {
                            Standard_Integer targetComponentId = faceID_ComponentIDMap.Find(targetFaceID);
                            if (!componentLoftsMap.IsBound(targetComponentId)) {
                                componentLoftsMap.Bind(targetComponentId, NCollection_List<TopoDS_Shape>());
                            }
                            componentLoftsMap(targetComponentId).Append(loftShape);
                        }
                    }
                    catch (...) {
                        std::cerr << "Warning: Loft operation failed, skip" << std::endl;
                    }
                }
            }
        }
    }

    const size_t CONICAL_BATCH_SIZE = 30;
    for (size_t batchStart = 0; batchStart < conicalFaces.size(); batchStart += CONICAL_BATCH_SIZE) {
        size_t batchEnd = std::min(batchStart + CONICAL_BATCH_SIZE, conicalFaces.size());

        for (size_t i = batchStart; i < batchEnd; ++i) {
            Standard_Integer conefaceID = conicalFaces[i];

            if (!ID_coneFaceMap.IsBound(conefaceID)) {
                std::cerr << "Warning: Conical face ID " << conefaceID << " not found, skip" << std::endl;
                continue;
            }

            const TopoDS_Face& coneFace = ID_coneFaceMap.Find(conefaceID);
            Handle(Geom_Surface) surface = BRep_Tool::Surface(coneFace);

            if (!surface->IsKind(STANDARD_TYPE(Geom_ConicalSurface))) {
                std::cerr << "Warning: Face " << conefaceID << " is not conical, skip" << std::endl;
                continue;
            }

            Handle(Geom_ConicalSurface) coneSurface = Handle(Geom_ConicalSurface)::DownCast(surface);
            gp_Dir axisDir = coneSurface->Axis().Direction();

            std::vector<TopoDS_Edge> arcEdges;
            {
                TopExp_Explorer edgeExplorer(coneFace, TopAbs_EDGE);
                while (edgeExplorer.More()) {
                    const TopoDS_Edge& edge = TopoDS::Edge(edgeExplorer.Current());
                    Standard_Real first, last;
                    Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);
                    if (!curve.IsNull() && curve->IsKind(STANDARD_TYPE(Geom_Circle))) {
                        arcEdges.push_back(edge);
                    }
                    edgeExplorer.Next();
                }
            }

            if (arcEdges.empty()) {
                std::cerr << "Warning: Conical surface " << conefaceID << " has no arc edges, skip" << std::endl;
                continue;
            }

            TopoDS_Wire targetWire;
            {
                TopoDS_Wire outerWire = BRepTools::OuterWire(coneFace);
                ShapeFix_Wire wireFixer;
                wireFixer.Load(outerWire);
                wireFixer.Perform();
                targetWire = wireFixer.Wire();
            }

            Handle(Geom_Plane) projPlane;
            if (arcEdges.size() == 2) {
                double len1 = CalculateEdgeLength(arcEdges[0]);
                double len2 = CalculateEdgeLength(arcEdges[1]);
                TopoDS_Edge shortArc = (len1 < len2) ? arcEdges[0] : arcEdges[1];

                Standard_Real arcFirst, arcLast;
                Handle(Geom_Curve) shortArcCurve = BRep_Tool::Curve(shortArc, arcFirst, arcLast);
                Handle(Geom_Circle) shortArcCircle = Handle(Geom_Circle)::DownCast(shortArcCurve);
                if (!shortArcCircle.IsNull()) {
                    projPlane = new Geom_Plane(shortArcCircle->Position());
                }
            }
            else if (arcEdges.size() == 1) {
                projPlane = new Geom_Plane(coneSurface->Apex(), axisDir.Reversed());
            }

            if (projPlane.IsNull()) {
                std::cerr << "Error: Failed to create projection plane for conical surface " << conefaceID << std::endl;
                continue;
            }

            BRepBuilderAPI_MakeFace largePlane;
            {
                gp_Pln planeGeometry = projPlane->Pln();
                gp_Pnt center = planeGeometry.Location();
                double actualExpansion = (arcEdges.size() == 1) ? expansionFactor * 1.5 : expansionFactor;
                gp_Pnt corner1 = center.Translated(gp_Vec(-actualExpansion, -actualExpansion, 0));
                gp_Pnt corner2 = center.Translated(gp_Vec(actualExpansion, actualExpansion, 0));
                largePlane = BRepBuilderAPI_MakeFace(planeGeometry, corner1.X(), corner2.X(), corner1.Y(), corner2.Y());
            }

            TopoDS_Wire projectedWire;
            try {
                gp_Dir projDir = (arcEdges.size() == 1) ?
                    axisDir.Reversed() :
                    projPlane->Axis().Direction().Reversed();

                {
                    BRepProj_Projection projector(targetWire, largePlane.Face(), projDir);
                    BRepBuilderAPI_MakeWire wireMaker;
                    for (; projector.More(); projector.Next()) {
                        wireMaker.Add(projector.Current());
                    }
                    projectedWire = wireMaker.Wire();
                }

                {
                    ShapeFix_Wire projFixer;
                    projFixer.Load(projectedWire);
                    projFixer.FixConnected();
                    projFixer.Perform();
                    projectedWire = projFixer.Wire();
                }

                if (!CheckAndAlignWireDirection(targetWire, projectedWire)) {
                    std::cerr << "Warning: Failed to align wire direction, skip" << std::endl;
                    continue;
                }
            }
            catch (...) {
                std::cerr << "Warning: Projection wire generation failed, skip" << std::endl;
                continue;
            }

            try {
                TopoDS_Shape loftShape;
                {
                    BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
                    loftGenerator.AddWire(targetWire);
                    loftGenerator.AddWire(projectedWire);

                    if (arcEdges.size() == 1) {
                        loftGenerator.SetMaxDegree(3);
                    }
                    else {
                        loftGenerator.SetMaxDegree(5);
                    }
                    loftGenerator.SetParType(Approx_ChordLength);

                    loftGenerator.Build();
                    if (!loftGenerator.IsDone()) {
                        throw Standard_Failure("Loft failed");
                    }
                    loftShape = loftGenerator.Shape();
                }

                if (isSeparate) {
                    std::string stepFilename = std::string(filePath) +
                        "solid_" + std::to_string(conefaceID) + ".step";
                    STEPControl_Writer stepWriter;
                    stepWriter.Transfer(loftShape, STEPControl_AsIs);
                    stepWriter.Write(stepFilename.c_str());
                }

                if (faceID_ComponentIDMap.IsBound(conefaceID)) {
                    Standard_Integer componentId = faceID_ComponentIDMap.Find(conefaceID);
                    if (!componentLoftsMap.IsBound(componentId)) {
                        componentLoftsMap.Bind(componentId, NCollection_List<TopoDS_Shape>());
                    }
                    componentLoftsMap(componentId).Append(loftShape);
                }
            }
            catch (...) {
                std::cerr << "Warning: Loft operation failed, skip" << std::endl;
            }
        }
    }

    for (NCollection_DataMap<Standard_Integer, NCollection_List<TopoDS_Shape>>::Iterator it(componentLoftsMap);
        it.More(); it.Next()) {
        Standard_Integer componentId = it.Key();
        const TopoDS_Shape& targetComponent = ID_Component.Find(componentId);
        const NCollection_List<TopoDS_Shape>& loftShapes = it.Value();

        if (loftShapes.IsEmpty()) continue;

        TopoDS_Shape combinedLoft;
        {
            combinedLoft = loftShapes.First();
            for (NCollection_List<TopoDS_Shape>::Iterator loftIt(loftShapes); loftIt.More(); loftIt.Next()) {
                if (!loftIt.Value().IsSame(combinedLoft)) {
                    BRepAlgoAPI_Fuse fuser(combinedLoft, loftIt.Value());
                    if (fuser.IsDone()) {
                        combinedLoft = fuser.Shape();
                    }
                }
            }
        }

        {
            BRepAlgoAPI_Fuse finalFuser(targetComponent, combinedLoft);
            if (finalFuser.IsDone()) {
                componentReplacementMap.Bind(targetComponent, finalFuser.Shape());
            }
        }
    }

    if (!componentReplacementMap.IsEmpty()) {
        BRepTools_ReShape reshapper;
        for (NCollection_DataMap<TopoDS_Shape, TopoDS_Shape>::Iterator it(componentReplacementMap);
            it.More(); it.Next()) {
            reshapper.Replace(it.Key(), it.Value());
        }
        originModel = reshapper.Apply(originModel);
    }

    std::string fusedFilename = std::string(filePath) + "fused_model.step";
    STEPControl_Writer writer;
    writer.Transfer(originModel, STEPControl_AsIs);
    if (writer.Write(fusedFilename.c_str()) != IFSelect_RetDone) {
        std::cerr << "Error: Failed to export STEP file" << std::endl;
    }
    else {
        std::cout << "Model successfully exported to: " << fusedFilename << std::endl;
    }
}
#endif

#if 0
// 检查并修复放样体
TopoDS_Shape CheckAndFixLoftShape(const TopoDS_Shape& loftShape, Standard_Integer faceID, double tolerance = Precision::Confusion())
{
    // 1. 基本有效性检查
    if (loftShape.IsNull()) {
        std::cerr << "Error: Null loft shape for face " << faceID << std::endl;
        return TopoDS_Shape();
    }

    // 2. 使用BRepCheck进行全面分析
    BRepCheck_Analyzer analyzer(loftShape);
    if (!analyzer.IsValid()) {
        std::cerr << "Warning: Invalid loft shape detected for face " << faceID << ", attempting repair..." << std::endl;

        // 3. 使用ShapeFix进行修复
        Handle(ShapeFix_Shape) fixer = new ShapeFix_Shape;
        fixer->Init(loftShape);
        fixer->SetPrecision(tolerance);
        fixer->SetMaxTolerance(10 * tolerance); // 允许最大10倍公差
        fixer->Perform();

        // 验证修复结果
        BRepCheck_Analyzer postFixAnalyzer(fixer->Shape());
        if (!postFixAnalyzer.IsValid()) {
            std::cerr << "Error: Failed to repair loft shape for face " << faceID << std::endl;
            return TopoDS_Shape();
        }
        return fixer->Shape();
    }

    // 4. 额外检查：微小缝隙和退化边
    TopTools_IndexedMapOfShape edges;
    TopExp::MapShapes(loftShape, TopAbs_EDGE, edges);

    for (int i = 1; i <= edges.Size(); ++i) {
        const TopoDS_Edge& edge = TopoDS::Edge(edges(i));

        // 检查退化边
        if (BRep_Tool::Degenerated(edge)) {
            std::cerr << "Warning: Degenerated edge found in loft shape for face " << faceID << std::endl;
        }

        // 检查高公差边
        double edgeTol = BRep_Tool::Tolerance(edge);
        if (edgeTol > tolerance) {
            std::cerr << "Warning: High tolerance edge (" << edgeTol << ") in loft shape for face " << faceID << std::endl;
        }
    }

    return loftShape;
}

//只检查不修复
TopoDS_Shape CheckLoftShapeOnly(const TopoDS_Shape& loftShape, Standard_Integer faceID, double tolerance = Precision::Confusion())
{
    // 1. 基本有效性检查
    if (loftShape.IsNull()) {
        std::cerr << "Error: Null loft shape for face " << faceID << std::endl;
        return TopoDS_Shape(); // 返回空形状表示跳过
    }

    // 2. 使用BRepCheck进行全面分析
    BRepCheck_Analyzer analyzer(loftShape);
    if (!analyzer.IsValid()) {
        std::cerr << "Error: Invalid loft shape detected for face " << faceID << " (skipping)" << std::endl;
        return TopoDS_Shape(); // 返回空形状表示跳过
    }

    // 3. 额外检查：微小缝隙和退化边
    bool hasProblems = false;
    TopTools_IndexedMapOfShape edges;
    TopExp::MapShapes(loftShape, TopAbs_EDGE, edges);

    for (int i = 1; i <= edges.Size(); ++i) {
        const TopoDS_Edge& edge = TopoDS::Edge(edges(i));

        // 检查退化边
        if (BRep_Tool::Degenerated(edge)) {
            std::cerr << "Warning: Degenerated edge found in loft shape for face " << faceID << std::endl;
            hasProblems = true;
        }

        // 检查高公差边
        double edgeTol = BRep_Tool::Tolerance(edge);
        if (edgeTol > tolerance) {
            std::cerr << "Warning: High tolerance edge (" << edgeTol << ") in loft shape for face " << faceID << std::endl;
            hasProblems = true;
        }
    }

    // 4. 根据检查结果决定是否跳过
    if (hasProblems) {
        std::cerr << "Error: Loft shape for face " << faceID << " has quality issues (skipping)" << std::endl;
        return TopoDS_Shape(); // 返回空形状表示跳过
    }

    return loftShape; // 返回原始形状表示通过检查
}
#endif
#if 0
void PerformAllFacesEx1(
    const std::vector<Standard_Integer>& faceIDs,
    const std::vector<ResultAngle>& resultFaces,
    const NCollection_DataMap<Standard_Integer, ResultPair>& resultsParallel,
    const NCollection_DataMap<Standard_Integer, TopoDS_Face>& ID_FaceMap,
    const NCollection_DataMap<Standard_Integer, TopoDS_Face>& ID_coneFaceMap,
    const NCollection_DataMap<Standard_Integer, Standard_Integer>& faceID_ComponentIDMap,
    const NCollection_DataMap<Standard_Integer, TopoDS_Shape>& ID_Component,
    TopoDS_Shape& originModel,
    const char* filePath,
    bool isSeparate)
{
    if (faceIDs.empty() || ID_FaceMap.IsEmpty()) {
        std::cerr << "Error: Invalid input data" << std::endl;
        return;
    }

    /*已弃用
    for (auto id : faceIDs)
    {
        if (HasCircularReference(ID_FaceMap(id)))
        {
            std::cout << id <<"有循环引用" << std::endl;
        }
    }*/

    std::vector<Standard_Integer> planarFaces, conicalFaces;

    for (const auto& faceID : faceIDs) {
        if (!ID_FaceMap.IsBound(faceID)) continue;

        const TopoDS_Face& face = ID_FaceMap.Find(faceID);
        TopLoc_Location loc;
        Handle(Geom_Surface) surface = BRep_Tool::Surface(face, loc);

        if (surface->DynamicType() == STANDARD_TYPE(Geom_Plane)) {
            planarFaces.push_back(faceID);
        }
        else if (surface->DynamicType() == STANDARD_TYPE(Geom_ConicalSurface)) {
            conicalFaces.push_back(faceID);
        }
    }

    if (planarFaces.empty() && conicalFaces.empty()) {
        std::cerr << "Warning: No planar or conical faces to process" << std::endl;
        return;
    }

    Bnd_Box modelBBox;
    BRepBndLib::Add(originModel, modelBBox);
    double expansionFactor = sqrt(modelBBox.SquareExtent()) * 1.0;
    if (expansionFactor < Precision::Confusion()) {
        expansionFactor = 100.0;
    }

    NCollection_DataMap<TopoDS_Shape, TopoDS_Shape> componentReplacementMap;
    NCollection_DataMap<Standard_Integer, NCollection_List<TopoDS_Shape>> componentLoftsMap;

    const size_t PLANAR_BATCH_SIZE = 50;
    for (size_t batchStart = 0; batchStart < planarFaces.size(); batchStart += PLANAR_BATCH_SIZE) {
        size_t batchEnd = std::min(batchStart + PLANAR_BATCH_SIZE, planarFaces.size());

        for (size_t i = batchStart; i < batchEnd; ++i) {
            Standard_Integer faceID = planarFaces[i];
            bool isParallelCase = resultsParallel.IsBound(faceID);
            Standard_Integer pairedFaceID = -1;

            if (isParallelCase) {
                const ResultPair& pair = resultsParallel.Find(faceID);
                pairedFaceID = (pair.face1ID == faceID) ? pair.face2ID : pair.face1ID;

                if (!ID_FaceMap.IsBound(pairedFaceID)) {
                    std::cerr << "Warning: Paired face ID " << pairedFaceID << " not found, skip" << std::endl;
                    continue;
                }

                const TopoDS_Face& face1 = ID_FaceMap.Find(faceID);
                const TopoDS_Face& face2 = ID_FaceMap.Find(pairedFaceID);

                TopoDS_Wire wire1, wire2;
                {
                    TopoDS_Wire outerWire = BRepTools::OuterWire(face1);
                    ShapeFix_Wire fixer;
                    fixer.Load(outerWire);
                    fixer.Perform();
                    wire1 = fixer.Wire();
                }
                {
                    TopoDS_Wire outerWire = BRepTools::OuterWire(face2);
                    ShapeFix_Wire fixer;
                    fixer.Load(outerWire);
                    fixer.Perform();
                    wire2 = fixer.Wire();
                }

                TopoDS_Shape loftShape;
                try {
                    BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
                    loftGenerator.AddWire(wire1);
                    loftGenerator.AddWire(wire2);
                    loftGenerator.SetMaxDegree(5);
                    loftGenerator.SetParType(Approx_ChordLength);
                    loftGenerator.CheckCompatibility(Standard_True);
                    loftGenerator.Build();

                    if (!loftGenerator.IsDone()) {
                        throw Standard_Failure("Loft failed");
                    }
                    loftShape = loftGenerator.Shape();

                    // ========== 新增：放样体验证与修复 ==========
                    TopoDS_Shape fixedLoft = CheckLoftShapeOnly(loftShape, faceID);
                    if (fixedLoft.IsNull()) {
                        std::cerr << "Error: Loft shape validation failed for face " << faceID << ", skipping" << std::endl;
                        continue;
                    }
                    loftShape = fixedLoft;
                }
                catch (...) {
                    std::cerr << "Warning: Loft operation failed for parallel faces, skip" << std::endl;
                    continue;
                }

                if (isSeparate) {
                    std::string stepFilename = std::string(filePath) +
                        "solid_" + std::to_string(faceID) + "_parallel.step";
                    STEPControl_Writer stepWriter;
                    stepWriter.Transfer(loftShape, STEPControl_AsIs);
                    stepWriter.Write(stepFilename.c_str());
                }

                Standard_Integer targetComponentId = -1;
                if (faceID_ComponentIDMap.IsBound(faceID)) {
                    targetComponentId = faceID_ComponentIDMap.Find(faceID);
                }
                else if (faceID_ComponentIDMap.IsBound(pairedFaceID)) {
                    targetComponentId = faceID_ComponentIDMap.Find(pairedFaceID);
                }

                if (targetComponentId != -1) {
                    if (!componentLoftsMap.IsBound(targetComponentId)) {
                        componentLoftsMap.Bind(targetComponentId, NCollection_List<TopoDS_Shape>());
                    }
                    componentLoftsMap(targetComponentId).Append(loftShape);
                }
            }
            else {
                for (const ResultAngle& angleData : resultFaces) {
                    if (angleData.face1ID != faceID && angleData.face2ID != faceID) continue;

                    Standard_Integer targetFaceID = (angleData.face1ID == faceID) ? angleData.face1ID : angleData.face2ID;
                    Standard_Integer adjacentFaceID = (angleData.face1ID == faceID) ? angleData.face2ID : angleData.face1ID;

                    if (!ID_FaceMap.IsBound(targetFaceID) || !ID_FaceMap.IsBound(adjacentFaceID)) {
                        std::cerr << "Warning: Face ID " << targetFaceID << " or " << adjacentFaceID << " not found, skip" << std::endl;
                        continue;
                    }

                    const TopoDS_Face& targetFace = ID_FaceMap.Find(targetFaceID);
                    const TopoDS_Face& adjacentFace = ID_FaceMap.Find(adjacentFaceID);

                    TopoDS_Edge commonEdge;
                    {
                        TopTools_IndexedMapOfShape targetEdges, adjacentEdges;
                        TopExp::MapShapes(targetFace, TopAbs_EDGE, targetEdges);
                        TopExp::MapShapes(adjacentFace, TopAbs_EDGE, adjacentEdges);

                        for (int i = 1; i <= targetEdges.Size(); i++) {
                            if (adjacentEdges.Contains(targetEdges(i))) {
                                commonEdge = TopoDS::Edge(targetEdges(i));
                                break;
                            }
                        }
                    }

                    if (commonEdge.IsNull()) {
                        std::cerr << "Warning: No common edge found between faces " << targetFaceID
                            << " and " << adjacentFaceID << ", skip" << std::endl;
                        continue;
                    }

                    TopoDS_Edge oppositeEdge;
                    {
                        TopExp_Explorer vertexExp(commonEdge, TopAbs_VERTEX);
                        TopoDS_Vertex vertex1 = TopoDS::Vertex(vertexExp.Current());
                        vertexExp.Next();
                        TopoDS_Vertex vertex2 = TopoDS::Vertex(vertexExp.Current());

                        TopExp_Explorer edgeExp(targetFace, TopAbs_EDGE);
                        for (; edgeExp.More(); edgeExp.Next()) {
                            const TopoDS_Edge& currentEdge = TopoDS::Edge(edgeExp.Current());
                            if (currentEdge.IsSame(commonEdge)) continue;

                            bool isConnected = false;
                            TopExp_Explorer currentEdgeVertexExp(currentEdge, TopAbs_VERTEX);
                            for (; currentEdgeVertexExp.More(); currentEdgeVertexExp.Next()) {
                                const TopoDS_Vertex& currentVertex = TopoDS::Vertex(currentEdgeVertexExp.Current());
                                if (currentVertex.IsSame(vertex1) || currentVertex.IsSame(vertex2)) {
                                    isConnected = true;
                                    break;
                                }
                            }

                            if (!isConnected) {
                                oppositeEdge = currentEdge;
                                break;
                            }
                        }
                    }

                    if (oppositeEdge.IsNull()) {
                        std::cerr << "Warning: Unable to find opposite edge for face " << targetFaceID << ", skip" << std::endl;
                        continue;
                    }

                    TopoDS_Face projectionFace;
                    if (faceID_ComponentIDMap.IsBound(targetFaceID)) {
                        Standard_Integer componentID = faceID_ComponentIDMap.Find(targetFaceID);
                        const TopoDS_Shape& component = ID_Component.Find(componentID);

                        TopTools_IndexedMapOfShape componentFaces;
                        TopExp::MapShapes(component, TopAbs_FACE, componentFaces);

                        for (int i = 1; i <= componentFaces.Size(); i++) {
                            const TopoDS_Face& candidateFace = TopoDS::Face(componentFaces(i));
                            if (candidateFace.IsSame(targetFace)) continue;

                            TopTools_IndexedMapOfShape candidateEdges;
                            TopExp::MapShapes(candidateFace, TopAbs_EDGE, candidateEdges);

                            for (int j = 1; j <= candidateEdges.Size(); j++) {
                                if (candidateEdges(j).IsSame(oppositeEdge)) {
                                    projectionFace = candidateFace;
                                    break;
                                }
                            }
                            if (!projectionFace.IsNull()) break;
                        }
                    }

                    if (projectionFace.IsNull()) {
                        std::cerr << "Warning: Unable to find projection face for face " << targetFaceID << ", skip" << std::endl;
                        continue;
                    }

                    TopoDS_Wire targetWire;
                    {
                        TopoDS_Wire outerWire = BRepTools::OuterWire(targetFace);
                        ShapeFix_Wire targetFixer;
                        targetFixer.Load(outerWire);
                        targetFixer.FixConnected();
                        targetFixer.Perform();
                        targetWire = targetFixer.Wire();
                    }

                    Handle(Geom_Plane) projPlane = Handle(Geom_Plane)::DownCast(BRep_Tool::Surface(projectionFace));
                    if (projPlane.IsNull()) {
                        std::cerr << "Warning: Projection face is not planar for face " << targetFaceID << ", skip" << std::endl;
                        continue;
                    }

                    BRepBuilderAPI_MakeFace largePlane;
                    {
                        gp_Pln planeGeometry = projPlane->Pln();
                        gp_Pnt center = planeGeometry.Location();
                        gp_Pnt corner1 = center.Translated(gp_Vec(-expansionFactor, -expansionFactor, 0));
                        gp_Pnt corner2 = center.Translated(gp_Vec(expansionFactor, expansionFactor, 0));
                        largePlane = BRepBuilderAPI_MakeFace(planeGeometry, corner1.X(), corner2.X(), corner1.Y(), corner2.Y());
                    }

                    TopoDS_Wire projectedWire;
                    try {
                        BRepProj_Projection projector(targetWire, largePlane.Face(),
                            projPlane->Axis().Direction().Reversed());

                        BRepBuilderAPI_MakeWire wireMaker;
                        for (; projector.More(); projector.Next()) {
                            wireMaker.Add(projector.Current());
                        }
                        projectedWire = wireMaker.Wire();

                        ShapeFix_Wire projFixer;
                        projFixer.Load(projectedWire);
                        projFixer.FixConnected();
                        projFixer.Perform();
                        projectedWire = projFixer.Wire();

                        if (!CheckAndAlignWireDirection(targetWire, projectedWire)) {
                            std::cerr << "Warning: Unable to correct wireframe orientation, skip" << std::endl;
                            continue;
                        }
                    }
                    catch (...) {
                        std::cerr << "Warning: Projection wireframe generation failed, skip" << std::endl;
                        continue;
                    }

                    try {
                        TopoDS_Shape loftShape;
                        {
                            BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
                            loftGenerator.AddWire(targetWire);
                            loftGenerator.AddWire(projectedWire);
                            loftGenerator.SetMaxDegree(5);
                            loftGenerator.SetParType(Approx_ChordLength);
                            loftGenerator.CheckCompatibility(Standard_True);
                            loftGenerator.Build();

                            if (!loftGenerator.IsDone()) {
                                throw Standard_Failure("Loft failed");
                            }
                            loftShape = loftGenerator.Shape();

                            // ========== 新增：放样体验证与修复 ==========
                            TopoDS_Shape fixedLoft = CheckLoftShapeOnly(loftShape, targetFaceID);
                            if (fixedLoft.IsNull()) {
                                std::cerr << "Error: Loft shape validation failed for face " << targetFaceID << ", skipping" << std::endl;
                                continue;
                            }
                            loftShape = fixedLoft;
                        }

                        if (isSeparate) {
                            std::string stepFilename = std::string(filePath) +
                                "solid_" + std::to_string(targetFaceID) + ".step";
                            STEPControl_Writer stepWriter;
                            stepWriter.Transfer(loftShape, STEPControl_AsIs);
                            stepWriter.Write(stepFilename.c_str());
                        }

                        if (faceID_ComponentIDMap.IsBound(targetFaceID)) {
                            Standard_Integer targetComponentId = faceID_ComponentIDMap.Find(targetFaceID);
                            if (!componentLoftsMap.IsBound(targetComponentId)) {
                                componentLoftsMap.Bind(targetComponentId, NCollection_List<TopoDS_Shape>());
                            }
                            componentLoftsMap(targetComponentId).Append(loftShape);
                        }
                    }
                    catch (...) {
                        std::cerr << "Warning: Loft operation failed, skip" << std::endl;
                    }
                }
            }
        }
    }

    const size_t CONICAL_BATCH_SIZE = 30;
    for (size_t batchStart = 0; batchStart < conicalFaces.size(); batchStart += CONICAL_BATCH_SIZE) {
        size_t batchEnd = std::min(batchStart + CONICAL_BATCH_SIZE, conicalFaces.size());

        for (size_t i = batchStart; i < batchEnd; ++i) {
            Standard_Integer conefaceID = conicalFaces[i];

            if (!ID_coneFaceMap.IsBound(conefaceID)) {
                std::cerr << "Warning: Conical face ID " << conefaceID << " not found, skip" << std::endl;
                continue;
            }

            const TopoDS_Face& coneFace = ID_coneFaceMap.Find(conefaceID);
            Handle(Geom_Surface) surface = BRep_Tool::Surface(coneFace);

            if (!surface->IsKind(STANDARD_TYPE(Geom_ConicalSurface))) {
                std::cerr << "Warning: Face " << conefaceID << " is not conical, skip" << std::endl;
                continue;
            }

            Handle(Geom_ConicalSurface) coneSurface = Handle(Geom_ConicalSurface)::DownCast(surface);
            gp_Dir axisDir = coneSurface->Axis().Direction();

            std::vector<TopoDS_Edge> arcEdges;
            {
                TopExp_Explorer edgeExplorer(coneFace, TopAbs_EDGE);
                while (edgeExplorer.More()) {
                    const TopoDS_Edge& edge = TopoDS::Edge(edgeExplorer.Current());
                    Standard_Real first, last;
                    Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);
                    if (!curve.IsNull() && curve->IsKind(STANDARD_TYPE(Geom_Circle))) {
                        arcEdges.push_back(edge);
                    }
                    edgeExplorer.Next();
                }
            }

            if (arcEdges.empty()) {
                std::cerr << "Warning: Conical surface " << conefaceID << " has no arc edges, skip" << std::endl;
                continue;
            }

            TopoDS_Wire targetWire;
            {
                TopoDS_Wire outerWire = BRepTools::OuterWire(coneFace);
                ShapeFix_Wire wireFixer;
                wireFixer.Load(outerWire);
                wireFixer.Perform();
                targetWire = wireFixer.Wire();
            }

            Handle(Geom_Plane) projPlane;
            if (arcEdges.size() == 2) {
                double len1 = CalculateEdgeLength(arcEdges[0]);
                double len2 = CalculateEdgeLength(arcEdges[1]);
                TopoDS_Edge shortArc = (len1 < len2) ? arcEdges[0] : arcEdges[1];

                Standard_Real arcFirst, arcLast;
                Handle(Geom_Curve) shortArcCurve = BRep_Tool::Curve(shortArc, arcFirst, arcLast);
                Handle(Geom_Circle) shortArcCircle = Handle(Geom_Circle)::DownCast(shortArcCurve);
                if (!shortArcCircle.IsNull()) {
                    projPlane = new Geom_Plane(shortArcCircle->Position());
                }
            }
            else if (arcEdges.size() == 1) {
                projPlane = new Geom_Plane(coneSurface->Apex(), axisDir.Reversed());
            }

            if (projPlane.IsNull()) {
                std::cerr << "Error: Failed to create projection plane for conical surface " << conefaceID << std::endl;
                continue;
            }

            BRepBuilderAPI_MakeFace largePlane;
            {
                gp_Pln planeGeometry = projPlane->Pln();
                gp_Pnt center = planeGeometry.Location();
                double actualExpansion = (arcEdges.size() == 1) ? expansionFactor * 1.5 : expansionFactor;
                gp_Pnt corner1 = center.Translated(gp_Vec(-actualExpansion, -actualExpansion, 0));
                gp_Pnt corner2 = center.Translated(gp_Vec(actualExpansion, actualExpansion, 0));
                largePlane = BRepBuilderAPI_MakeFace(planeGeometry, corner1.X(), corner2.X(), corner1.Y(), corner2.Y());
            }

            TopoDS_Wire projectedWire;
            try {
                gp_Dir projDir = (arcEdges.size() == 1) ?
                    axisDir.Reversed() :
                    projPlane->Axis().Direction().Reversed();

                {
                    BRepProj_Projection projector(targetWire, largePlane.Face(), projDir);
                    BRepBuilderAPI_MakeWire wireMaker;
                    for (; projector.More(); projector.Next()) {
                        wireMaker.Add(projector.Current());
                    }
                    projectedWire = wireMaker.Wire();
                }

                {
                    ShapeFix_Wire projFixer;
                    projFixer.Load(projectedWire);
                    projFixer.FixConnected();
                    projFixer.Perform();
                    projectedWire = projFixer.Wire();
                }

                if (!CheckAndAlignWireDirection(targetWire, projectedWire)) {
                    std::cerr << "Warning: Failed to align wire direction, skip" << std::endl;
                    continue;
                }
            }
            catch (...) {
                std::cerr << "Warning: Projection wire generation failed, skip" << std::endl;
                continue;
            }

            try {
                TopoDS_Shape loftShape;
                {
                    BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
                    loftGenerator.AddWire(targetWire);
                    loftGenerator.AddWire(projectedWire);

                    if (arcEdges.size() == 1) {
                        loftGenerator.SetMaxDegree(3);
                    }
                    else {
                        loftGenerator.SetMaxDegree(5);
                    }
                    loftGenerator.SetParType(Approx_ChordLength);

                    loftGenerator.Build();
                    if (!loftGenerator.IsDone()) {
                        throw Standard_Failure("Loft failed");
                    }
                    loftShape = loftGenerator.Shape();

                    // ========== 新增：放样体验证与修复 ==========
                    TopoDS_Shape fixedLoft = CheckLoftShapeOnly(loftShape, conefaceID);
                    if (fixedLoft.IsNull()) {
                        std::cerr << "Error: Loft shape validation failed for conical face " << conefaceID << ", skipping" << std::endl;
                        continue;
                    }
                    loftShape = fixedLoft;
                }

                if (isSeparate) {
                    std::string stepFilename = std::string(filePath) +
                        "solid_" + std::to_string(conefaceID) + ".step";
                    STEPControl_Writer stepWriter;
                    stepWriter.Transfer(loftShape, STEPControl_AsIs);
                    stepWriter.Write(stepFilename.c_str());
                }

                if (faceID_ComponentIDMap.IsBound(conefaceID)) {
                    Standard_Integer componentId = faceID_ComponentIDMap.Find(conefaceID);
                    if (!componentLoftsMap.IsBound(componentId)) {
                        componentLoftsMap.Bind(componentId, NCollection_List<TopoDS_Shape>());
                    }
                    componentLoftsMap(componentId).Append(loftShape);
                }
            }
            catch (...) {
                std::cerr << "Warning: Loft operation failed, skip" << std::endl;
            }
        }
    }

    for (NCollection_DataMap<Standard_Integer, NCollection_List<TopoDS_Shape>>::Iterator it(componentLoftsMap);
        it.More(); it.Next()) {
        Standard_Integer componentId = it.Key();
        const TopoDS_Shape& targetComponent = ID_Component.Find(componentId);
        const NCollection_List<TopoDS_Shape>& loftShapes = it.Value();

        if (loftShapes.IsEmpty()) continue;

        TopoDS_Shape combinedLoft;
        {
            combinedLoft = loftShapes.First();
            for (NCollection_List<TopoDS_Shape>::Iterator loftIt(loftShapes); loftIt.More(); loftIt.Next()) {
                if (!loftIt.Value().IsSame(combinedLoft)) {
                    BRepAlgoAPI_Fuse fuser(combinedLoft, loftIt.Value());
                    if (fuser.IsDone()) {
                        combinedLoft = fuser.Shape();
                    }
                }
            }
        }

        // ========== 新增：融合体验证 ==========
        {
            BRepCheck_Analyzer fuseChecker(combinedLoft);
            if (!fuseChecker.IsValid()) {
                std::cerr << "Warning: Invalid fused loft shape for component " << componentId << ", attempting repair..." << std::endl;
                Handle(ShapeFix_Shape) fixer = new ShapeFix_Shape(combinedLoft);
                fixer->Perform();
                combinedLoft = fixer->Shape();
            }
        }

        {
            BRepAlgoAPI_Fuse finalFuser(targetComponent, combinedLoft);
            if (finalFuser.IsDone()) {
                componentReplacementMap.Bind(targetComponent, finalFuser.Shape());
            }
        }
    }

    //AnalyzeFaces(faceIDs, ID_FaceMap);
    //DetectProblematicFaces(faceIDs, ID_FaceMap);

    if (!componentReplacementMap.IsEmpty()) {
        BRepTools_ReShape reshapper;
        for (NCollection_DataMap<TopoDS_Shape, TopoDS_Shape>::Iterator it(componentReplacementMap);
            it.More(); it.Next()) {
            reshapper.Replace(it.Key(), it.Value());
        }
        originModel = reshapper.Apply(originModel);
    }

    /*
    // ========== 新增：最终模型验证 ==========
    {
        BRepCheck_Analyzer modelChecker(originModel);
        if (!modelChecker.IsValid()) {
            std::cerr << "Warning: Final model contains invalid shapes, attempting repair..." << std::endl;
            Handle(ShapeFix_Shape) modelFixer = new ShapeFix_Shape(originModel);
            modelFixer->Perform();
            originModel = modelFixer->Shape();
        }
    }*/

    std::string fusedFilename = std::string(filePath) + "fused_model.step";
    STEPControl_Writer writer;
    writer.Transfer(originModel, STEPControl_AsIs);
    if (writer.Write(fusedFilename.c_str()) != IFSelect_RetDone) {
        std::cerr << "Error: Failed to export STEP file" << std::endl;
    }
    else {
        std::cout << "Model successfully exported to: " << fusedFilename << std::endl;
    }
}
#endif

// 配置体积验证容差（可根据需求调整，建议设为模型体积的1e-6~1e-3）
const double VOLUME_TOLERANCE_RATIO = 1e-4;  // Relative tolerance (0.01%)
const double ABSOLUTE_TOLERANCE = 1e-6;      // Absolute tolerance (prevents division by zero)

// 辅助函数：计算形状体积（复用已有逻辑，封装为独立函数）
double CalculateShapeVolume(const TopoDS_Shape& shape) {
    if (shape.IsNull()) {
        std::cerr << "[Volume Calculation] Null shape, volume set to 0" << std::endl;
        return 0.0;
    }
    try {
        GProp_GProps volumeProps;
        if (shape.ShapeType() == TopAbs_COMPOUND) {
            // 复合形状：遍历所有子实体，累加体积
            double totalVol = 0.0;
            for (TopExp_Explorer exp(shape, TopAbs_SOLID); exp.More(); exp.Next()) {
                GProp_GProps subVolProps;
                BRepGProp::VolumeProperties(exp.Current(), subVolProps);
                totalVol += std::abs(subVolProps.Mass());
            }
            return totalVol;
        }
        else {
            // 普通形状：直接计算
            BRepGProp::VolumeProperties(shape, volumeProps);
            return std::abs(volumeProps.Mass());
        }
    }
    catch (...) {
        std::cerr << "[Volume Calculation] Failed to compute volume, set to 0" << std::endl;
        return 0.0;
    }
}

// 适配"融合后允许合理体积衰减"的验证函数
bool ValidateVolume(
    double actualVol,
    double expectedVol,
    double loftVol,
    const std::string& stepName,
    Standard_Integer componentId) {

    // 1. 基础误差计算
    double absError = fabs(actualVol - expectedVol);
    double relError = (expectedVol > 1e-6) ? (absError / expectedVol) * 100.0 : 100.0;
    double volumeDecay = (expectedVol > actualVol) ? (expectedVol - actualVol) : 0.0;

    // 2. 动态容差（适配小组件场景）
    const double MAX_REL_ERROR = 0.1;          // 放宽到0.1%（覆盖正常浮点误差）
    const double MAX_ABS_ERROR = 1000.0;       // 绝对误差阈值：1000（适配小组件）
    const double MAX_DECAY_RATIO = 2.0;        // 最大允许衰减：放样体体积的2倍
    double maxAcceptableDecay = loftVol * MAX_DECAY_RATIO;

    // 3. 验证规则（仅拦截极端异常）
    bool isRelErrorPass = (relError <= MAX_REL_ERROR);
    bool isAbsErrorPass = (absError <= MAX_ABS_ERROR);
    bool isDecayAcceptable = (volumeDecay <= maxAcceptableDecay);

    // 4. 最终结果：相对/绝对误差二选一通过 + 衰减可接受
    bool isPass = (isRelErrorPass || isAbsErrorPass) && isDecayAcceptable;

    // 5. 英文日志输出（适配工程环境）
    std::cout << "\n[Component " << componentId << "] " << stepName << " Volume Validation:" << std::endl;
    std::cout << "  Expected Volume (v1+v2): " << expectedVol << std::endl;
    std::cout << "  Actual Volume (v3):       " << actualVol << std::endl;
    std::cout << "  Absolute Error:           " << absError << " (Tolerance: " << MAX_ABS_ERROR << ")" << std::endl;
    std::cout << "  Relative Error:           " << relError << "% (Tolerance: " << MAX_REL_ERROR << "%)" << std::endl;
    std::cout << "  Volume Decay:             " << (volumeDecay <= maxAcceptableDecay ? "Acceptable" : "Exceeds Tolerance") << std::endl;

    if (isPass) {
        std::cout << "  Validation Result: ✅ Passed (normal fusion tolerance)" << std::endl;
    }
    else {
        std::cout << "  Validation Result: ❌ Failed (extreme volume anomaly)" << std::endl;
        std::cout << "  Failure Reasons:" << std::endl;
        if (!isRelErrorPass) std::cout << "    - Relative error exceeds " << MAX_REL_ERROR << "%" << std::endl;
        if (!isAbsErrorPass) std::cout << "    - Absolute error exceeds tolerance (" << MAX_ABS_ERROR << ")" << std::endl;
        if (!isDecayAcceptable) std::cout << "    - Volume decay exceeds " << MAX_DECAY_RATIO << "x loft volume" << std::endl;
    }

    return isPass;
}

void PerformAllFacesEx2(
    const std::vector<Standard_Integer>& faceIDs,
    std::vector<ResultAngle>& resultFaces,
    const NCollection_DataMap<Standard_Integer, ResultPair>& resultsParallel,
    const NCollection_DataMap<Standard_Integer, TopoDS_Face>& ID_FaceMap,
    const NCollection_DataMap<Standard_Integer, TopoDS_Face>& ID_coneFaceMap,
    const NCollection_DataMap<Standard_Integer, Standard_Integer>& faceID_ComponentIDMap,
    const NCollection_DataMap<Standard_Integer, TopoDS_Shape>& ID_Component,
    TopoDS_Shape& originModel,
    const char* filePath,
    bool isSeparate)
{
    // 输入验证
    std::cout << "\n=== 开始处理 ===\n";
    std::cout << "共有 " << faceIDs.size() << " 个面需要处理\n";
    std::cout << "ID_FaceMap 包含 " << ID_FaceMap.Size() << " 个面\n";

    if (faceIDs.empty() || ID_FaceMap.IsEmpty()) {
        std::cerr << "错误: 输入数据无效 - ";
        if (faceIDs.empty()) std::cerr << "faceIDs为空 ";
        if (ID_FaceMap.IsEmpty()) std::cerr << "ID_FaceMap为空";
        std::cerr << std::endl;
        return;
    }

    // 记录每个面参与的所有配对
    std::unordered_map<Standard_Integer, std::vector<const ResultAngle*>> faceToAllPairs;
    for (const ResultAngle& angleData : resultFaces) {
        faceToAllPairs[angleData.face1ID].push_back(&angleData);
        faceToAllPairs[angleData.face2ID].push_back(&angleData);
    }
    std::cout << "已建立面配对关系\n";

    // 计算放样体体积的函数
    auto ComputeLoftVolume = [](const TopoDS_Shape& loftShape) -> double {
        try {
            GProp_GProps volumeProps;
            BRepGProp::VolumeProperties(loftShape, volumeProps);
            double vol = std::abs(volumeProps.Mass());
            std::cout << "[体积计算] 放样体体积: " << vol << std::endl;
            return vol;
        }
        catch (...) {
            std::cerr << "放样错误\n";
            return 0.0;
        }
        };

    // 计算边长的函数
    auto CalculateEdgeLength = [](const TopoDS_Edge& edge) -> double {
        try {
            Standard_Real first, last;
            Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);
            if (curve.IsNull()) {
                std::cerr << "[边长计算] 警告: 曲线为空\n";
                return 0.0;
            }

            GProp_GProps lengthProps;
            BRepGProp::LinearProperties(edge, lengthProps);
            double len = lengthProps.Mass();
            std::cout << "[边长计算] 边长度: " << len << std::endl;
            return len;
        }
        catch (...) {
            std::cerr << "[边长计算] 错误: 计算边长失败\n";
            return 0.0;
        }
        };

    /*已在外部实现
    // 检查并调整线框方向的函数
    auto CheckAndAlignWireDirection = [](const TopoDS_Wire& wire1, TopoDS_Wire& wire2) -> bool {
        std::cout << "[方向检查] 开始检查线框方向\n";
        // 简化的方向检查逻辑，实际应根据需要实现
        return Standard_True;
        };*/

        // 分类平面和锥形面
    std::vector<Standard_Integer> planarFaces, conicalFaces;
    //std::cout << "\n=== 面分类 ===\n";
    for (const auto& faceID : faceIDs) {
        if (!ID_FaceMap.IsBound(faceID)) {
            std::cerr << "警告: 面 " << faceID << " 不在缓存中\n";
            continue;
        }

        const TopoDS_Face& face = ID_FaceMap.Find(faceID);
        TopLoc_Location loc;
        Handle(Geom_Surface) surface = BRep_Tool::Surface(face, loc);

        if (surface->DynamicType() == STANDARD_TYPE(Geom_Plane)) {
            planarFaces.push_back(faceID);
        }
        else if (surface->DynamicType() == STANDARD_TYPE(Geom_ConicalSurface)) {
            conicalFaces.push_back(faceID);
        }
    }

    std::cout << "共处理 " << planarFaces.size() << " 个平面, "
        << conicalFaces.size() << " 个锥形面\n";

    if (planarFaces.empty() && conicalFaces.empty()) {
        std::cerr << "警告: 没有面需要处理\n";
        return;
    }

    // 计算模型边界框
    Bnd_Box modelBBox;
    BRepBndLib::Add(originModel, modelBBox);
    double expansionFactor = sqrt(modelBBox.SquareExtent()) * 1.0;
    if (expansionFactor < Precision::Confusion()) {
        expansionFactor = 100.0;
    }
    //std::cout << "\n模型边界信息:\n";
    //std::cout << "边界框对角线长度: " << sqrt(modelBBox.SquareExtent()) << "\n";
    //std::cout << "扩展因子: " << expansionFactor << std::endl;

    NCollection_DataMap<TopoDS_Shape, TopoDS_Shape> componentReplacementMap;
    NCollection_DataMap<Standard_Integer, NCollection_List<TopoDS_Shape>> componentLoftsMap;
    std::unordered_set<Standard_Integer> processedFaces;

    // 平面处理部分
    const size_t PLANAR_BATCH_SIZE = 50;
    std::cout << "\n=== 开始处理平面 ===\n";
    std::cout << "批处理大小: " << PLANAR_BATCH_SIZE << "\n";
    std::cout << "总平面数: " << planarFaces.size() << "\n";

    for (size_t batchStart = 0; batchStart < planarFaces.size(); batchStart += PLANAR_BATCH_SIZE) {
        size_t batchEnd = std::min(batchStart + PLANAR_BATCH_SIZE, planarFaces.size());
        std::cout << "\n处理批处理: " << batchStart << " 到 " << (batchEnd - 1) << "\n";

        for (size_t i = batchStart; i < batchEnd; ++i) {
            Standard_Integer faceID = planarFaces[i];
            std::cout << "\n处理面 " << faceID << " (" << (i + 1) << "/" << planarFaces.size() << ")\n";

            if (processedFaces.find(faceID) != processedFaces.end()) {
                std::cout << "面 " << faceID << " 已处理，跳过\n";
                continue;
            }

            bool isParallelCase = resultsParallel.IsBound(faceID);
            //std::cout << "平行情况: " << (isParallelCase ? "是" : "否") << "\n";
            Standard_Integer pairedFaceID = -1;

            if (isParallelCase) {
                // 平行面处理逻辑
                std::cout << "处理平行面情况\n";
                const ResultPair& pair = resultsParallel.Find(faceID);
                pairedFaceID = (pair.face1ID == faceID) ? pair.face2ID : pair.face1ID;
                std::cout << "配对面ID: " << pairedFaceID << "\n";

                if (!ID_FaceMap.IsBound(pairedFaceID)) {
                    std::cerr << "警告: 配对面ID " << pairedFaceID << " 未找到，跳过\n";
                    continue;
                }

                if (processedFaces.find(pairedFaceID) != processedFaces.end()) {
                    std::cout << "配对面 " << pairedFaceID << " 已处理，跳过\n";
                    continue;
                }

                const TopoDS_Face& face1 = ID_FaceMap.Find(faceID);
                const TopoDS_Face& face2 = ID_FaceMap.Find(pairedFaceID);

                // 修复线框
                std::cout << "修复线框...\n";
                TopoDS_Wire wire1, wire2;
                {
                    TopoDS_Wire outerWire = BRepTools::OuterWire(face1);
                    ShapeFix_Wire fixer;
                    fixer.Load(outerWire);
                    fixer.Perform();
                    wire1 = fixer.Wire();
                    std::cout << "面 " << faceID << " 线框修复完成\n";
                }
                {
                    TopoDS_Wire outerWire = BRepTools::OuterWire(face2);
                    ShapeFix_Wire fixer;
                    fixer.Load(outerWire);
                    fixer.Perform();
                    wire2 = fixer.Wire();
                    std::cout << "面 " << pairedFaceID << " 线框修复完成\n";
                }

                // 生成放样体
                std::cout << "生成放样体...\n";
                TopoDS_Shape loftShape;
                try {
                    BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
                    loftGenerator.AddWire(wire1);
                    loftGenerator.AddWire(wire2);
                    loftGenerator.SetMaxDegree(5);
                    loftGenerator.SetParType(Approx_ChordLength);
                    loftGenerator.CheckCompatibility(Standard_True);
                    loftGenerator.Build();

                    if (!loftGenerator.IsDone()) {
                        throw Standard_Failure("放样失败");
                    }
                    loftShape = loftGenerator.Shape();
                    std::cout << "放样体生成成功\n";
                    double vol = ComputeLoftVolume(loftShape);
                    std::cout << "放样体体积: " << vol << "\n";
                }
                catch (...) {
                    std::cerr << "警告: 平行面放样操作失败，跳过\n";
                    continue;
                }

                if (isSeparate) {
                    std::string stepFilename = std::string(filePath) +
                        "solid_" + std::to_string(faceID) + ".step";
                    std::cout << "导出STEP文件: " << stepFilename << "\n";
                    STEPControl_Writer stepWriter;
                    stepWriter.Transfer(loftShape, STEPControl_AsIs);
                    stepWriter.Write(stepFilename.c_str());
                }

                // 确定目标组件ID
                Standard_Integer targetComponentId = -1;
                if (faceID_ComponentIDMap.IsBound(faceID)) {
                    targetComponentId = faceID_ComponentIDMap.Find(faceID);
                }
                else if (faceID_ComponentIDMap.IsBound(pairedFaceID)) {
                    targetComponentId = faceID_ComponentIDMap.Find(pairedFaceID);
                }

                if (targetComponentId != -1) {
                    std::cout << "目标组件ID: " << targetComponentId << "\n";
                    if (!componentLoftsMap.IsBound(targetComponentId)) {
                        componentLoftsMap.Bind(targetComponentId, NCollection_List<TopoDS_Shape>());
                    }
                    componentLoftsMap(targetComponentId).Append(loftShape);
                    std::cout << "放样体添加到组件 " << targetComponentId << "\n";
                }

                processedFaces.insert(faceID);
                processedFaces.insert(pairedFaceID);
                //std::cout << "标记面 " << faceID << " 和 " << pairedFaceID << " 为已处理\n";
            }
            else {
                // 非平行面处理 - 新逻辑
                std::cout << "处理非平行面情况\n";
                auto it = faceToAllPairs.find(faceID);
                if (it == faceToAllPairs.end()) {
                    std::cerr << "警告: 面 " << faceID << " 没有相邻配对\n";
                    continue;
                }

                const std::vector<const ResultAngle*>& angleDatas = it->second;
                //std::cout << "找到 " << angleDatas.size() << " 个相邻配对\n";
                std::vector<std::pair<TopoDS_Shape, Standard_Integer>> allLofts;

                for (const ResultAngle* angleData : angleDatas) {
                    Standard_Integer adjacentFaceID = (angleData->face1ID == faceID) ?
                        angleData->face2ID : angleData->face1ID;
                    std::cout << "\n处理相邻面 " << adjacentFaceID << "\n";

                    if (processedFaces.find(adjacentFaceID) != processedFaces.end()) {
                        std::cout << "相邻面 " << adjacentFaceID << " 已处理，跳过\n";
                        continue;
                    }

                    if (!ID_FaceMap.IsBound(adjacentFaceID)) {
                        std::cerr << "警告: 面ID " << adjacentFaceID << " 未找到，跳过\n";
                        continue;
                    }

                    const TopoDS_Face& targetFace = ID_FaceMap.Find(faceID);
                    const TopoDS_Face& adjacentFace = ID_FaceMap.Find(adjacentFaceID);

                    // 查找共同边
                    std::cout << "查找共同边...\n";
                    TopoDS_Edge commonEdge;
                    {
                        TopTools_IndexedMapOfShape targetEdges, adjacentEdges;
                        TopExp::MapShapes(targetFace, TopAbs_EDGE, targetEdges);
                        TopExp::MapShapes(adjacentFace, TopAbs_EDGE, adjacentEdges);

                        for (int i = 1; i <= targetEdges.Size(); i++) {
                            if (adjacentEdges.Contains(targetEdges(i))) {
                                commonEdge = TopoDS::Edge(targetEdges(i));
                                break;
                            }
                        }
                    }

                    if (commonEdge.IsNull()) {
                        std::cerr << "警告: 面 " << faceID << " 和 " << adjacentFaceID << " 没有共同边，跳过\n";
                        continue;
                    }
                    std::cout << "找到共同边\n";

                    // 查找对面边
                    std::cout << "查找对面边...\n";
                    TopoDS_Edge oppositeEdge;
                    {
                        TopExp_Explorer vertexExp(commonEdge, TopAbs_VERTEX);
                        TopoDS_Vertex vertex1 = TopoDS::Vertex(vertexExp.Current());
                        vertexExp.Next();
                        TopoDS_Vertex vertex2 = TopoDS::Vertex(vertexExp.Current());

                        TopExp_Explorer edgeExp(targetFace, TopAbs_EDGE);
                        for (; edgeExp.More(); edgeExp.Next()) {
                            const TopoDS_Edge& currentEdge = TopoDS::Edge(edgeExp.Current());
                            if (currentEdge.IsSame(commonEdge)) continue;

                            bool isConnected = false;
                            TopExp_Explorer currentEdgeVertexExp(currentEdge, TopAbs_VERTEX);
                            for (; currentEdgeVertexExp.More(); currentEdgeVertexExp.Next()) {
                                const TopoDS_Vertex& currentVertex = TopoDS::Vertex(currentEdgeVertexExp.Current());
                                if (currentVertex.IsSame(vertex1) || currentVertex.IsSame(vertex2)) {
                                    isConnected = true;
                                    break;
                                }
                            }

                            if (!isConnected) {
                                oppositeEdge = currentEdge;
                                break;
                            }
                        }
                    }

                    if (oppositeEdge.IsNull()) {
                        std::cerr << "警告: 无法为面 " << faceID << " 找到对面边，跳过\n";
                        continue;
                    }
                    std::cout << "找到对面边\n";

                    // 查找投影面
                    std::cout << "查找投影面...\n";
                    TopoDS_Face projectionFace;
                    if (faceID_ComponentIDMap.IsBound(faceID)) {
                        Standard_Integer componentID = faceID_ComponentIDMap.Find(faceID);
                        const TopoDS_Shape& component = ID_Component.Find(componentID);

                        TopTools_IndexedMapOfShape componentFaces;
                        TopExp::MapShapes(component, TopAbs_FACE, componentFaces);

                        for (int i = 1; i <= componentFaces.Size(); i++) {
                            const TopoDS_Face& candidateFace = TopoDS::Face(componentFaces(i));
                            if (candidateFace.IsSame(targetFace)) continue;

                            TopTools_IndexedMapOfShape candidateEdges;
                            TopExp::MapShapes(candidateFace, TopAbs_EDGE, candidateEdges);

                            for (int j = 1; j <= candidateEdges.Size(); j++) {
                                if (candidateEdges(j).IsSame(oppositeEdge)) {
                                    projectionFace = candidateFace;
                                    break;
                                }
                            }
                            if (!projectionFace.IsNull()) break;
                        }
                    }

                    if (projectionFace.IsNull()) {
                        std::cerr << "警告: 无法为面 " << faceID << " 找到投影面，跳过\n";
                        continue;
                    }
                    std::cout << "找到投影面\n";

                    // 修复目标线框
                    std::cout << "修复目标线框...\n";
                    TopoDS_Wire targetWire;
                    {
                        TopoDS_Wire outerWire = BRepTools::OuterWire(targetFace);
                        ShapeFix_Wire targetFixer;
                        targetFixer.Load(outerWire);
                        targetFixer.FixConnected();
                        targetFixer.Perform();
                        targetWire = targetFixer.Wire();
                        //std::cout << "目标线框修复完成\n";
                    }

                    Handle(Geom_Plane) projPlane = Handle(Geom_Plane)::DownCast(BRep_Tool::Surface(projectionFace));
                    if (projPlane.IsNull()) {
                        std::cerr << "警告: 投影面不是平面，跳过\n";
                        continue;
                    }
                    std::cout << "投影面验证为平面\n";

                    // 创建大平面
                    std::cout << "创建大平面...\n";
                    BRepBuilderAPI_MakeFace largePlane;
                    {
                        gp_Pln planeGeometry = projPlane->Pln();
                        gp_Pnt center = planeGeometry.Location();
                        gp_Pnt corner1 = center.Translated(gp_Vec(-expansionFactor, -expansionFactor, 0));
                        gp_Pnt corner2 = center.Translated(gp_Vec(expansionFactor, expansionFactor, 0));
                        largePlane = BRepBuilderAPI_MakeFace(planeGeometry, corner1.X(), corner2.X(), corner1.Y(), corner2.Y());
                        std::cout << "大平面创建完成\n";
                    }

                    // 生成投影线框
                    std::cout << "生成投影线框...\n";
                    TopoDS_Wire projectedWire;
                    try {
                        BRepProj_Projection projector(targetWire, largePlane.Face(),
                            projPlane->Axis().Direction().Reversed());

                        BRepBuilderAPI_MakeWire wireMaker;
                        for (; projector.More(); projector.Next()) {
                            wireMaker.Add(projector.Current());
                        }
                        projectedWire = wireMaker.Wire();

                        ShapeFix_Wire projFixer;
                        projFixer.Load(projectedWire);
                        projFixer.FixConnected();
                        projFixer.Perform();
                        projectedWire = projFixer.Wire();
                        std::cout << "投影线框生成完成\n";

                        if (!CheckAndAlignWireDirection(targetWire, projectedWire)) {
                            std::cerr << "警告: 无法校正线框方向，跳过\n";
                            continue;
                        }
                    }
                    catch (...) {
                        std::cerr << "警告: 投影线框生成失败，跳过\n";
                        continue;
                    }

                    // 生成放样体
                    std::cout << "尝试生成放样体...\n";
                    try {
                        TopoDS_Shape loftShape;
                        {
                            BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
                            loftGenerator.AddWire(targetWire);
                            loftGenerator.AddWire(projectedWire);
                            loftGenerator.SetMaxDegree(5);
                            loftGenerator.SetParType(Approx_ChordLength);
                            loftGenerator.CheckCompatibility(Standard_True);
                            loftGenerator.Build();

                            if (!loftGenerator.IsDone()) {
                                throw Standard_Failure("放样失败");
                            }
                            loftShape = loftGenerator.Shape();
                            std::cout << "放样体生成成功\n";
                        }

                        double currentVolume = ComputeLoftVolume(loftShape);
                        std::cout << "放样体体积: " << currentVolume << "\n";
                        std::cout << "面 " << faceID << " 和 " << adjacentFaceID
                            << " 之间的放样体体积: " << currentVolume << "\n";

                        /*
                        // 保存临时BREP文件
                        if (isSeparate) {
                            std::string tempFilename = std::string(filePath) +
                                "temp_" + std::to_string(faceID) + "_" +
                                std::to_string(adjacentFaceID) + ".brep";
                            std::cout << "导出临时BREP文件: " << tempFilename << "\n";
                            BRepTools::Write(loftShape, tempFilename.c_str());
                        }*/

                        // 记录所有放样体
                        allLofts.emplace_back(loftShape, adjacentFaceID);
                        std::cout << "放样体添加到候选列表\n";
                    }
                    catch (...) {
                        std::cerr << "警告: 放样操作失败，跳过\n";
                    }
                }

                // 比较所有放样体体积并决定最终保存格式
                if (!allLofts.empty()) {
                    std::cout << "\n=== 放样体比较 ===\n";
                    //std::cout << "共有 " << allLofts.size() << " 个候选放样体\n";

                    // 计算所有放样体的体积
                    std::vector<std::pair<TopoDS_Shape, double>> loftVolumes;
                    for (auto& loftInfo : allLofts) {
                        double vol = ComputeLoftVolume(loftInfo.first);
                        loftVolumes.emplace_back(loftInfo.first, vol);
                    }

                    // 找出最大体积
                    auto maxLoftV = std::max_element(loftVolumes.begin(), loftVolumes.end(),
                        [](const auto& a, const auto& b) {
                            return a.second < b.second;
                        });

                    double maxVolume = maxLoftV->second;
                    //std::cout << "最大体积: " << maxVolume << "\n";


                    // 输出比较结果
                    std::cout << "\n=== 面 " << faceID << " 的体积比较 ===\n";
                    for (size_t i = 0; i < loftVolumes.size(); ++i) {
                        std::cout << "相邻面 " << allLofts[i].second
                            << " - 体积: " << loftVolumes[i].second
                            << (loftVolumes[i].second == maxVolume ? " (最大)" : "") << "\n";
                    }/**/

                    // 输出最终选择
                    auto maxLoftIt = std::max_element(allLofts.begin(), allLofts.end(),
                        [&ComputeLoftVolume](const auto& a, const auto& b) {
                            return ComputeLoftVolume(a.first) < ComputeLoftVolume(b.first);
                        });

                    std::cout << "\n选择面 " << maxLoftIt->second
                        << " 的放样体 (最大体积: " << maxVolume << ")\n";

                    // 保存最佳放样体为STEP
                    if (isSeparate) {
                        std::string stepFilename = std::string(filePath) +
                            "solid_" + std::to_string(faceID) + ".step";
                        std::cout << "导出最佳放样体STEP文件: " << stepFilename << "\n";
                        STEPControl_Writer stepWriter;
                        stepWriter.Transfer(maxLoftIt->first, STEPControl_AsIs);
                        stepWriter.Write(stepFilename.c_str());
                    }

                    /*
                    // 保存其他放样体为BREP
                    for (auto& loftInfo : allLofts) {
                        if (loftInfo.first.IsSame(maxLoftIt->first)) continue;

                        std::string brepFilename = std::string(filePath) +
                            "alt_" + std::to_string(faceID) + "_" +
                            std::to_string(loftInfo.second) + ".brep";
                        std::cout << "导出备选放样体BREP文件: " << brepFilename << "\n";
                        BRepTools::Write(loftInfo.first, brepFilename.c_str());
                    }*/

                    // 将最佳放样体加入组件
                    if (faceID_ComponentIDMap.IsBound(faceID)) {
                        Standard_Integer targetComponentId = faceID_ComponentIDMap.Find(faceID);
                        if (!componentLoftsMap.IsBound(targetComponentId)) {
                            componentLoftsMap.Bind(targetComponentId, NCollection_List<TopoDS_Shape>());
                        }
                        componentLoftsMap(targetComponentId).Append(maxLoftIt->first);
                        std::cout << "最佳放样体添加到组件 " << targetComponentId << "\n";
                    }

                    // 标记面为已处理
                    processedFaces.insert(faceID);
                    processedFaces.insert(maxLoftIt->second);
                    std::cout << "标记面 " << faceID << " 和 " << maxLoftIt->second << " 为已处理\n";
                }
                else {
                    std::cerr << "警告: 面 " << faceID << " 处理失败\n";
                }
            }
        }
    }

    // 锥形面处理部分
    const size_t CONICAL_BATCH_SIZE = 30;
    std::cout << "\n=== 开始处理锥形面 ===\n";
    //std::cout << "批处理大小: " << CONICAL_BATCH_SIZE << "\n";
    std::cout << "总锥形面数: " << conicalFaces.size() << "\n";

    for (size_t batchStart = 0; batchStart < conicalFaces.size(); batchStart += CONICAL_BATCH_SIZE) {
        size_t batchEnd = std::min(batchStart + CONICAL_BATCH_SIZE, conicalFaces.size());
        //std::cout << "\n处理批处理: " << batchStart << " 到 " << (batchEnd - 1) << "\n";

        for (size_t i = batchStart; i < batchEnd; ++i) {
            Standard_Integer conefaceID = conicalFaces[i];
            //std::cout << "\n处理锥形面 " << conefaceID << " (" << (i + 1) << "/" << conicalFaces.size() << ")\n";

            if (processedFaces.find(conefaceID) != processedFaces.end()) {
                //std::cout << "锥形面 " << conefaceID << " 已处理，跳过\n";
                continue;
            }

            if (!ID_coneFaceMap.IsBound(conefaceID)) {
                //std::cerr << "警告: 锥形面ID " << conefaceID << " 未找到，跳过\n";
                continue;
            }

            const TopoDS_Face& coneFace = ID_coneFaceMap.Find(conefaceID);
            Handle(Geom_Surface) surface = BRep_Tool::Surface(coneFace);

            if (!surface->IsKind(STANDARD_TYPE(Geom_ConicalSurface))) {
                //std::cerr << "警告: 面 " << conefaceID << " 不是锥形面，跳过\n";
                continue;
            }

            Handle(Geom_ConicalSurface) coneSurface = Handle(Geom_ConicalSurface)::DownCast(surface);
            gp_Dir axisDir = coneSurface->Axis().Direction();
            //std::cout << "锥形面轴方向: (" << axisDir.X() << ", " << axisDir.Y() << ", " << axisDir.Z() << ")\n";

            // 查找弧边
            std::cout << "查找弧边...\n";
            std::vector<TopoDS_Edge> arcEdges;
            {
                TopExp_Explorer edgeExplorer(coneFace, TopAbs_EDGE);
                while (edgeExplorer.More()) {
                    const TopoDS_Edge& edge = TopoDS::Edge(edgeExplorer.Current());
                    Standard_Real first, last;
                    Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);
                    if (!curve.IsNull() && curve->IsKind(STANDARD_TYPE(Geom_Circle))) {
                        arcEdges.push_back(edge);
                    }
                    edgeExplorer.Next();
                }
            }

            if (arcEdges.empty()) {
                std::cerr << "警告: 锥形面 " << conefaceID << " 没有弧边，跳过\n";
                continue;
            }
            std::cout << "找到 " << arcEdges.size() << " 条弧边\n";

            // 修复目标线框
            //std::cout << "修复目标线框...\n";
            TopoDS_Wire targetWire;
            {
                TopoDS_Wire outerWire = BRepTools::OuterWire(coneFace);
                ShapeFix_Wire wireFixer;
                wireFixer.Load(outerWire);
                wireFixer.Perform();
                targetWire = wireFixer.Wire();
                std::cout << "目标线框修复完成\n";
            }

            // 确定投影平面
            std::cout << "确定投影平面...\n";
            Handle(Geom_Plane) projPlane;
            if (arcEdges.size() == 2) {
                std::cout << "两条弧边情况\n";
                double len1 = CalculateEdgeLength(arcEdges[0]);
                double len2 = CalculateEdgeLength(arcEdges[1]);
                std::cout << "弧边长度: " << len1 << " 和 " << len2 << "\n";
                TopoDS_Edge shortArc = (len1 < len2) ? arcEdges[0] : arcEdges[1];

                Standard_Real arcFirst, arcLast;
                Handle(Geom_Curve) shortArcCurve = BRep_Tool::Curve(shortArc, arcFirst, arcLast);
                Handle(Geom_Circle) shortArcCircle = Handle(Geom_Circle)::DownCast(shortArcCurve);
                if (!shortArcCircle.IsNull()) {
                    projPlane = new Geom_Plane(shortArcCircle->Position());
                    std::cout << "从短弧创建投影平面\n";
                }
            }
            else if (arcEdges.size() == 1) {
                std::cout << "单条弧边情况\n";
                projPlane = new Geom_Plane(coneSurface->Apex(), axisDir.Reversed());
                std::cout << "从顶点创建投影平面\n";
            }

            if (projPlane.IsNull()) {
                std::cerr << "错误: 无法为锥形面 " << conefaceID << " 创建投影平面\n";
                continue;
            }
            std::cout << "投影平面创建成功\n";

            // 创建大平面
            std::cout << "创建大平面...\n";
            BRepBuilderAPI_MakeFace largePlane;
            {
                gp_Pln planeGeometry = projPlane->Pln();
                gp_Pnt center = planeGeometry.Location();
                double actualExpansion = (arcEdges.size() == 1) ? expansionFactor * 1.5 : expansionFactor;
                //std::cout << "实际扩展因子: " << actualExpansion << "\n";
                gp_Pnt corner1 = center.Translated(gp_Vec(-actualExpansion, -actualExpansion, 0));
                gp_Pnt corner2 = center.Translated(gp_Vec(actualExpansion, actualExpansion, 0));
                largePlane = BRepBuilderAPI_MakeFace(planeGeometry, corner1.X(), corner2.X(), corner1.Y(), corner2.Y());
                std::cout << "大平面创建完成\n";
            }

            // 生成投影线框
            std::cout << "生成投影线框...\n";
            TopoDS_Wire projectedWire;
            try {
                gp_Dir projDir = (arcEdges.size() == 1) ?
                    axisDir.Reversed() :
                    projPlane->Axis().Direction().Reversed();
                std::cout << "投影方向: (" << projDir.X() << ", " << projDir.Y() << ", " << projDir.Z() << ")\n";

                {
                    BRepProj_Projection projector(targetWire, largePlane.Face(), projDir);
                    BRepBuilderAPI_MakeWire wireMaker;
                    for (; projector.More(); projector.Next()) {
                        wireMaker.Add(projector.Current());
                    }
                    projectedWire = wireMaker.Wire();
                }

                {
                    ShapeFix_Wire projFixer;
                    projFixer.Load(projectedWire);
                    projFixer.FixConnected();
                    projFixer.Perform();
                    projectedWire = projFixer.Wire();
                }
                std::cout << "投影线框生成完成\n";

                if (!CheckAndAlignWireDirection(targetWire, projectedWire)) {
                    std::cerr << "警告: 无法对齐线框方向，跳过\n";
                    continue;
                }
            }
            catch (...) {
                std::cerr << "警告: 投影线框生成失败，跳过\n";
                continue;
            }

            // 生成放样体
            std::cout << "尝试生成放样体...\n";
            try {
                TopoDS_Shape loftShape;
                {
                    BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
                    loftGenerator.AddWire(targetWire);
                    loftGenerator.AddWire(projectedWire);

                    if (arcEdges.size() == 1) {
                        loftGenerator.SetMaxDegree(3);
                        //std::cout << "设置最大次数为3\n";
                    }
                    else {
                        loftGenerator.SetMaxDegree(5);
                        //std::cout << "设置最大次数为5\n";
                    }
                    loftGenerator.SetParType(Approx_ChordLength);

                    loftGenerator.Build();
                    if (!loftGenerator.IsDone()) {
                        throw Standard_Failure("放样失败");
                    }
                    loftShape = loftGenerator.Shape();
                    std::cout << "放样体生成成功\n";
                }

                if (isSeparate) {
                    std::string filename = std::string(filePath) +
                        "solid_" + std::to_string(conefaceID) + ".step";
                    //std::cout << "导出STEP文件: " << filename << "\n";
                    STEPControl_Writer stepWriter;
                    stepWriter.Transfer(loftShape, STEPControl_AsIs);
                    stepWriter.Write(filename.c_str());
                }

                if (faceID_ComponentIDMap.IsBound(conefaceID)) {
                    Standard_Integer componentId = faceID_ComponentIDMap.Find(conefaceID);
                    if (!componentLoftsMap.IsBound(componentId)) {
                        componentLoftsMap.Bind(componentId, NCollection_List<TopoDS_Shape>());
                    }
                    componentLoftsMap(componentId).Append(loftShape);
                    std::cout << "放样体添加到组件 " << componentId << "\n";
                }

                processedFaces.insert(conefaceID);
                //std::cout << "标记锥形面 " << conefaceID << " 为已处理\n";
            }
            catch (...) {
                std::cerr << "警告: 放样操作失败，跳过\n";
            }
        }
    }
#if 0
    // 融合放样体到原始组件
    //std::cout << "\n=== 融合放样体到原始组件 ===\n";
    for (NCollection_DataMap<Standard_Integer, NCollection_List<TopoDS_Shape>>::Iterator it(componentLoftsMap);
        it.More(); it.Next()) {
        Standard_Integer componentId = it.Key();
        const TopoDS_Shape& targetComponent = ID_Component.Find(componentId);
        const NCollection_List<TopoDS_Shape>& loftShapes = it.Value();

        //std::cout << "处理组件 " << componentId << "，有 " << loftShapes.Size() << " 个放样体\n";

        if (loftShapes.IsEmpty()) {
            // std::cout << "组件 " << componentId << " 没有放样体，跳过\n";
            continue;
        }

        /*
        auto FixShape = [](const TopoDS_Shape& shape) -> TopoDS_Shape {
            ShapeFix_Shape fixer(shape);
            fixer.Perform();
            return fixer.Shape();
            };*/

            // 合并所有放样体
            //std::cout << "合并放样体...\n";
        TopoDS_Shape combinedLoft;
        if (!loftShapes.IsEmpty()) {
            combinedLoft = loftShapes.First();
            //std::cout << "初始放样体: " << combinedLoft.HashCode(INT_MAX) << "\n";

            int fusionCount = 0;
            for (NCollection_List<TopoDS_Shape>::Iterator loftIt(loftShapes); loftIt.More(); loftIt.Next()) {
                //TopoDS_Shape shapeToFuse = FixShape(loftIt.Value());
                if (loftIt.Value().IsSame(combinedLoft)) {
                    //std::cout << "放样体 " << loftIt.Value().HashCode(INT_MAX)
                        //<< " 与当前合并体相同，跳过\n";

                    /*
                    // 保存当前融合结果到STEP文件
                    std::string stepFilename = std::string(filePath) +
                        "fusion_step_" + std::to_string(componentId) +
                        "_" + std::to_string(fusionCount) + ".step";

                    std::cout << "保存中间融合结果到: " << stepFilename << "\n";
                    STEPControl_Writer stepWriter;
                    stepWriter.Transfer(combinedLoft, STEPControl_AsIs);
                    if (stepWriter.Write(stepFilename.c_str()) != IFSelect_RetDone) {
                        std::cerr << "警告: 中间STEP文件保存失败\n";
                    }*/

                    continue;
                }

                //std::cout << "融合放样体 " << loftIt.Value().HashCode(INT_MAX)
                    //<< " 到 " << combinedLoft.HashCode(INT_MAX) << "\n";
                BRepAlgoAPI_Fuse fuser(combinedLoft, loftIt.Value());
                if (fuser.IsDone()) {
                    combinedLoft = fuser.Shape();
                    fusionCount++;
                    //std::cout << "融合成功 (" << fusionCount << ")\n";

                    /*
                    // 保存当前融合结果到STEP文件
                    std::string stepFilename = std::string(filePath) +
                        "fusion_step_" + std::to_string(componentId) +
                        "_" + std::to_string(fusionCount) + ".step";

                    std::cout << "保存中间融合结果到: " << stepFilename << "\n";
                    STEPControl_Writer stepWriter;
                    stepWriter.Transfer(combinedLoft, STEPControl_AsIs);
                    if (stepWriter.Write(stepFilename.c_str()) != IFSelect_RetDone) {
                        std::cerr << "警告: 中间STEP文件保存失败\n";
                    }
                    */

                }
                else {
                    //std::cerr << "警告: 融合操作失败\n";

                    // 将两个输入形状保存为一个复合形状
                    TopoDS_Compound failedCompound;
                    BRep_Builder builder;
                    builder.MakeCompound(failedCompound);
                    builder.Add(failedCompound, combinedLoft);
                    builder.Add(failedCompound, loftIt.Value());

                    /*
                   // 保存失败的输入形状以供调试
                   std::string failFilename = std::string(filePath) +
                       "fusion_failed_" + std::to_string(componentId) +
                       "_" + std::to_string(fusionCount) + ".step";

                   STEPControl_Writer failWriter;
                   failWriter.Transfer(failedCompound, STEPControl_AsIs);
                   if (failWriter.Write(failFilename.c_str()) != IFSelect_RetDone) {
                       std::cerr << "警告: 失败案例保存失败\n";
                   }
                   */
                }
            }
            //std::cout << "完成合并，共执行 " << fusionCount << " 次融合\n";
        }

        STEPControl_Writer preFuseWriter;
        preFuseWriter.Transfer(targetComponent, STEPControl_AsIs);
        preFuseWriter.Write("pre_fuse_component.step"); // 检查此文件是否有曲面

        // 将合并后的放样体与原始组件融合
        //std::cout << "将合并放样体与组件融合...\n";
        {

            BRepAlgoAPI_Fuse finalFuser(targetComponent, combinedLoft);
            /*
            std::string stepFilename = std::string(filePath) +
                "finalFuser_" + std::to_string(componentId) + ".step";

            //std::cout << "保存最终融合结果到: " << stepFilename << "\n";
            STEPControl_Writer stepWriter;
            stepWriter.Transfer(finalFuser, STEPControl_AsIs);
            if (stepWriter.Write(stepFilename.c_str()) != IFSelect_RetDone) {
                std::cerr << "警告: 最终STEP文件保存失败\n";
            }*/

            if (finalFuser.IsDone()) {
                componentReplacementMap.Bind(targetComponent, finalFuser.Shape());
                //std::cout << "组件 " << componentId << " 融合成功\n";
            }
            else {
                //std::cerr << "警告: 组件 " << componentId << " 融合失败\n";
            }
        }
    }
#endif 
    std::cout << "\n=== 输出最终模型pre ===\n";
    std::string fusedFilenamePre = std::string(filePath) + "fused_model_pre.step";
    //std::cout << "导出STEP文件: " << fusedFilename << "\n";
    STEPControl_Writer writerPre;
    writerPre.Transfer(originModel, STEPControl_AsIs);
    if (writerPre.Write(fusedFilenamePre.c_str()) != IFSelect_RetDone) {
        //std::cerr << "错误: 导出STEP文件失败\n";
    }
    else {
        //std::cout << "模型成功导出到: " << fusedFilename << "\n";
    }
    // 融合放样体到原始组件（新增体积验证：逐个融合+实时验证）
    std::cout << componentLoftsMap.Size() << std::endl;
    std::cout << "\n=== Merging Loft Shapes into Original Components (with Volume Validation) ===" << std::endl;
    if (!componentLoftsMap.IsEmpty()) {
        for (NCollection_DataMap<Standard_Integer, NCollection_List<TopoDS_Shape>>::Iterator it(componentLoftsMap);it.More(); it.Next()) 
        {
        Standard_Integer componentId = it.Key();
        const TopoDS_Shape& originalComponent = ID_Component.Find(componentId); // 原始组件（仅作为初始值）
        const NCollection_List<TopoDS_Shape>& loftShapes = it.Value();

        std::cout << "\n==== Processing Component " << componentId << " ====" << std::endl;
        std::cout << "  Original Component: " << componentId << ", Number of Loft Shapes: " << loftShapes.Size() << std::endl;

        if (loftShapes.IsEmpty()) {
            std::cout << "  Component " << componentId << " has no loft shapes, skipping" << std::endl;
            continue;
        }

        // ========== 初始化：当前组件为原始组件 ==========
        TopoDS_Shape currentComponent = originalComponent;
        double currentComponentVol = CalculateShapeVolume(currentComponent);
        std::cout << "  Initial Original Component Volume (v1): " << currentComponentVol << std::endl;

        // ========== 遍历每个放样体，逐个与当前组件融合 ==========
        int loftIndex = 1;
        for (NCollection_List<TopoDS_Shape>::Iterator loftIt(loftShapes); loftIt.More(); loftIt.Next()) {
            const TopoDS_Shape& currentLoft = loftIt.Value();
            double loftVol = CalculateShapeVolume(currentLoft);
            std::cout << "\n  Processing Loft Shape " << loftIndex << "/" << loftShapes.Size() << std::endl;
            std::cout << "    Current Component Volume (v1): " << currentComponentVol << std::endl;
            std::cout << "    Current Loft Volume (v2): " << loftVol << std::endl;

            // 保存融合前的组件状态（验证失败时恢复）
            TopoDS_Shape componentBeforeFusion = currentComponent;
            double componentVolBeforeFusion = currentComponentVol;

            // ========== 融合当前放样体与当前组件 ==========
            BRepAlgoAPI_Fuse fuser(currentComponent, currentLoft);
            failedLoftMap.Append(currentLoft);//D_E_B_U_G
            if (!fuser.IsDone()) {
                std::cerr << "  Warning: Failed to fuse Loft Shape " << loftIndex << " with component, skipping this loft" << std::endl;
                // 存入异常容器（TopTools_ListOfShape 直接 Append）
                failedLoftMap.Append(currentLoft);
                loftIndex++;
                continue;
            }

            // ========== 计算融合后体积并验证 ==========
            TopoDS_Shape fusedComponent = fuser.Shape();
            double fusedVol = CalculateShapeVolume(fusedComponent);
            std::cout << "    Fused Component Volume (v3): " << fusedVol << std::endl;

            // 验证：v3 ≈ v1 + v2
            double expectedVol = currentComponentVol + loftVol;
            bool isValidationPass = ValidateVolume(
                fusedVol,                  // 实际融合体积v3
                expectedVol,               // 预期体积v1+v2
                loftVol,                   // 当前放样体体积v2（用于计算衰减容忍值）
                "Loft Fusion - Step " + std::to_string(loftIndex),
                componentId
            );

            // ========== 验证结果处理 ==========
            if (!isValidationPass) {
                std::cerr << "  Warning: Volume validation failed for Loft Shape " << loftIndex
                    << ", skipping fusion of this loft" << std::endl;
                // 恢复融合前的组件状态
                currentComponent = componentBeforeFusion;
                currentComponentVol = componentVolBeforeFusion;
                // 存入异常容器（TopTools_ListOfShape 直接 Append）
                failedLoftMap.Append(currentLoft);
            }
            else {
                std::cout << "  Success: Loft Shape " << loftIndex << " fused to component (volume validation passed)" << std::endl;
                // 验证通过：更新当前组件为融合后结果
                currentComponent = fusedComponent;
                currentComponentVol = fusedVol;
            }

            loftIndex++;
        }

        // ========== 步骤4：最终组件处理 ==========
        std::cout << "\n  Final Component Volume after all valid lofts fused: " << currentComponentVol << std::endl;
        // 绑定最终组件（无论是否有失败放样体，都保存当前融合结果）
        componentReplacementMap.Bind(originalComponent, currentComponent);

        if (!componentReplacementMap.IsBound(originalComponent)) {
            std::cerr << "Error: Failed to bind fused component " << componentId << " to replacement map" << std::endl;
        }
        // 新增验证：融合后的组件是否为实体
        if (currentComponent.ShapeType() != TopAbs_SOLID) {
            std::cerr << "Warning: Fused component " << componentId << " is not a solid (type: " << currentComponent.ShapeType() << ")" << std::endl;
        }

        // ========== 打印异常放样体日志 ==========
        std::cout << "  Global failed loft shapes count: " << failedLoftMap.Size() << std::endl;
        std::cout << "  Component " << componentId << " fusion completed" << std::endl;
    }
    }
    // 更新原始模型
    //std::cout << "\n=== 更新原始模型 ===\n";
    if (!componentReplacementMap.IsEmpty()) {
        //std::cout << "替换 " << componentReplacementMap.Size() << " 个组件\n";
        BRepTools_ReShape reshapper;
        for (NCollection_DataMap<TopoDS_Shape, TopoDS_Shape>::Iterator it(componentReplacementMap);
            it.More(); it.Next()) {
            reshapper.Replace(it.Key(), it.Value());
            //std::cout << "替换组件 " << it.Key().HashCode(INT_MAX) << "\n";
        }
        originModel = reshapper.Apply(originModel);
        //std::cout << "原始模型更新完成\n";
    }
    else {
        //std::cout << "没有组件需要替换\n";
    }

    // 输出最终模型
    std::cout << "\n=== 输出最终模型 ===\n";
    std::string fusedFilename = std::string(filePath) + "fused_model.step";
    //std::cout << "导出STEP文件: " << fusedFilename << "\n";
    STEPControl_Writer writer;
    writer.Transfer(originModel, STEPControl_AsIs);
    if (writer.Write(fusedFilename.c_str()) != IFSelect_RetDone) {
        //std::cerr << "错误: 导出STEP文件失败\n";
    }
    else {
        //std::cout << "模型成功导出到: " << fusedFilename << "\n";
    }

    std::cout << "\n=== 处理完成 ===\n";
    std::cout << "共处理 " << processedFaces.size() << " 个面\n";
    std::cout << "平面处理: " << planarFaces.size() << " 个\n";
    std::cout << "锥形面处理: " << conicalFaces.size() << " 个\n";
}

//扫掠法
void PerformAllFaces_S(
    const std::vector<Standard_Integer>& faceIDs,
    std::vector<ResultAngle>& resultFaces,
    const NCollection_DataMap<Standard_Integer, ResultPair>& resultsParallel,
    const NCollection_DataMap<Standard_Integer, TopoDS_Face>& ID_FaceMap,
    const NCollection_DataMap<Standard_Integer, TopoDS_Face>& ID_coneFaceMap,
    const NCollection_DataMap<Standard_Integer, Standard_Integer>& faceID_ComponentIDMap,
    const NCollection_DataMap<Standard_Integer, TopoDS_Shape>& ID_Component,
    TopoDS_Shape& originModel,
    const char* filePath,
    bool isSeparate)
{
    // 输入验证
    std::cout << "\n=== 开始处理 ===\n";
    std::cout << "共有 " << faceIDs.size() << " 个面需要处理\n";
    std::cout << "ID_FaceMap 包含 " << ID_FaceMap.Size() << " 个面\n";

    if (faceIDs.empty() || ID_FaceMap.IsEmpty()) {
        std::cerr << "错误: 输入数据无效 - ";
        if (faceIDs.empty()) std::cerr << "faceIDs为空 ";
        if (ID_FaceMap.IsEmpty()) std::cerr << "ID_FaceMap为空";
        std::cerr << std::endl;
        return;
    }

    // 记录每个面参与的所有配对
    std::unordered_map<Standard_Integer, std::vector<const ResultAngle*>> faceToAllPairs;
    for (const ResultAngle& angleData : resultFaces) {
        faceToAllPairs[angleData.face1ID].push_back(&angleData);
        faceToAllPairs[angleData.face2ID].push_back(&angleData);
    }
    std::cout << "已建立面配对关系\n";

    // 计算放样体/扫掠体体积的函数（复用）
    auto ComputeVolume = [](const TopoDS_Shape& shape) -> double {
        try {
            GProp_GProps props;
            BRepGProp::VolumeProperties(shape, props);
            return std::abs(props.Mass());
        }
        catch (...) {
            std::cerr << "体积计算错误\n";
            return 0.0;
        }
        };

    // 计算边长的函数（圆锥面处理用）
    auto CalculateEdgeLength = [](const TopoDS_Edge& edge) -> double {
        try {
            GProp_GProps lengthProps;
            BRepGProp::LinearProperties(edge, lengthProps);
            return lengthProps.Mass();
        }
        catch (...) {
            std::cerr << "[边长计算] 错误: 计算边长失败\n";
            return 0.0;
        }
        };

    // 分类平面和锥形面
    std::vector<Standard_Integer> planarFaces, conicalFaces;
    for (const auto& faceID : faceIDs) {
        if (!ID_FaceMap.IsBound(faceID)) {
            std::cerr << "警告: 面 " << faceID << " 不在缓存中\n";
            continue;
        }

        const TopoDS_Face& face = ID_FaceMap.Find(faceID);
        Handle(Geom_Surface) surface = BRep_Tool::Surface(face);

        if (surface->DynamicType() == STANDARD_TYPE(Geom_Plane)) {
            planarFaces.push_back(faceID);
        }
        else if (surface->DynamicType() == STANDARD_TYPE(Geom_ConicalSurface)) {
            conicalFaces.push_back(faceID);
        }
    }

    std::cout << "共处理 " << planarFaces.size() << " 个平面, "
        << conicalFaces.size() << " 个锥形面\n";

    if (planarFaces.empty() && conicalFaces.empty()) {
        std::cerr << "警告: 没有面需要处理\n";
        return;
    }

    // 计算模型边界框（用于后续扩展参数）
    Bnd_Box modelBBox;
    BRepBndLib::Add(originModel, modelBBox);
    double expansionFactor = sqrt(modelBBox.SquareExtent()) * 1.0;
    if (expansionFactor < Precision::Confusion()) {
        expansionFactor = 100.0;
    }

    NCollection_DataMap<TopoDS_Shape, TopoDS_Shape> componentReplacementMap;
    NCollection_DataMap<Standard_Integer, NCollection_List<TopoDS_Shape>> componentLoftsMap;
    std::unordered_set<Standard_Integer> processedFaces;

    // 平面处理部分（平行面保留放样，非平行面改为扫掠）
    const size_t PLANAR_BATCH_SIZE = 50;
    std::cout << "\n=== 开始处理平面 ===\n";
    std::cout << "批处理大小: " << PLANAR_BATCH_SIZE << "\n";
    std::cout << "总平面数: " << planarFaces.size() << "\n";

    for (size_t batchStart = 0; batchStart < planarFaces.size(); batchStart += PLANAR_BATCH_SIZE) {
        size_t batchEnd = std::min(batchStart + PLANAR_BATCH_SIZE, planarFaces.size());
        std::cout << "\n处理批处理: " << batchStart << " 到 " << (batchEnd - 1) << "\n";

        for (size_t i = batchStart; i < batchEnd; ++i) {
            Standard_Integer faceID = planarFaces[i];
            std::cout << "\n处理面 " << faceID << " (" << (i + 1) << "/" << planarFaces.size() << ")\n";

            if (processedFaces.find(faceID) != processedFaces.end()) {
                std::cout << "面 " << faceID << " 已处理，跳过\n";
                continue;
            }

            bool isParallelCase = resultsParallel.IsBound(faceID);
            Standard_Integer pairedFaceID = -1;

            if (isParallelCase) {
                // 平行面处理：保留原放样逻辑不变
                std::cout << "处理平行面情况（放样）\n";
                const ResultPair& pair = resultsParallel.Find(faceID);
                pairedFaceID = (pair.face1ID == faceID) ? pair.face2ID : pair.face1ID;
                std::cout << "配对面ID: " << pairedFaceID << "\n";

                if (!ID_FaceMap.IsBound(pairedFaceID)) {
                    std::cerr << "警告: 配对面ID " << pairedFaceID << " 未找到，跳过\n";
                    continue;
                }

                if (processedFaces.find(pairedFaceID) != processedFaces.end()) {
                    std::cout << "配对面 " << pairedFaceID << " 已处理，跳过\n";
                    continue;
                }

                const TopoDS_Face& face1 = ID_FaceMap.Find(faceID);
                const TopoDS_Face& face2 = ID_FaceMap.Find(pairedFaceID);

                // 修复线框
                TopoDS_Wire wire1, wire2;
                {
                    TopoDS_Wire outerWire = BRepTools::OuterWire(face1);
                    ShapeFix_Wire fixer;
                    fixer.Load(outerWire);
                    fixer.Perform();
                    wire1 = fixer.Wire();
                }
                {
                    TopoDS_Wire outerWire = BRepTools::OuterWire(face2);
                    ShapeFix_Wire fixer;
                    fixer.Load(outerWire);
                    fixer.Perform();
                    wire2 = fixer.Wire();
                }

                // 生成放样体
                TopoDS_Shape loftShape;
                try {
                    BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
                    loftGenerator.AddWire(wire1);
                    loftGenerator.AddWire(wire2);
                    loftGenerator.SetMaxDegree(5);
                    loftGenerator.SetParType(Approx_ChordLength);
                    loftGenerator.CheckCompatibility(Standard_True);
                    loftGenerator.Build();

                    if (!loftGenerator.IsDone()) {
                        throw Standard_Failure("放样失败");
                    }
                    loftShape = loftGenerator.Shape();
                    std::cout << "放样体生成成功，体积: " << ComputeVolume(loftShape) << "\n";
                }
                catch (...) {
                    std::cerr << "警告: 平行面放样操作失败，跳过\n";
                    continue;
                }

                // 单独保存放样体（isSeparate控制）
                if (isSeparate) {
                    std::string stepFilename = std::string(filePath) + "solid_" + std::to_string(faceID) + ".step";
                    std::cout << "导出平行面放样体: " << stepFilename << "\n";
                    STEPControl_Writer stepWriter;
                    stepWriter.Transfer(loftShape, STEPControl_AsIs);
                    stepWriter.Write(stepFilename.c_str());
                }

                // 归类到组件
                Standard_Integer targetComponentId = -1;
                if (faceID_ComponentIDMap.IsBound(faceID)) {
                    targetComponentId = faceID_ComponentIDMap.Find(faceID);
                }
                else if (faceID_ComponentIDMap.IsBound(pairedFaceID)) {
                    targetComponentId = faceID_ComponentIDMap.Find(pairedFaceID);
                }

                if (targetComponentId != -1) {
                    if (!componentLoftsMap.IsBound(targetComponentId)) {
                        componentLoftsMap.Bind(targetComponentId, NCollection_List<TopoDS_Shape>());
                    }
                    componentLoftsMap(targetComponentId).Append(loftShape);
                }

                processedFaces.insert(faceID);
                processedFaces.insert(pairedFaceID);
            }
            else {
                // 非平行面处理：替换为PerformVEx1中的扫掠逻辑
                std::cout << "处理非平行面情况（扫掠）\n";
                auto it = faceToAllPairs.find(faceID);
                if (it == faceToAllPairs.end()) {
                    std::cerr << "警告: 面 " << faceID << " 没有相邻配对，跳过\n";
                    continue;
                }

                const std::vector<const ResultAngle*>& angleDatas = it->second;
                std::vector<std::pair<TopoDS_Shape, Standard_Integer>> allSweeps;

                for (const ResultAngle* angleData : angleDatas) {
                    Standard_Integer adjacentFaceID = (angleData->face1ID == faceID) ? angleData->face2ID : angleData->face1ID;
                    std::cout << "\n处理相邻面 " << adjacentFaceID << "\n";

                    if (processedFaces.find(adjacentFaceID) != processedFaces.end()) {
                        std::cout << "相邻面 " << adjacentFaceID << " 已处理，跳过\n";
                        continue;
                    }

                    if (!ID_FaceMap.IsBound(adjacentFaceID)) {
                        std::cerr << "警告: 面ID " << adjacentFaceID << " 未找到，跳过\n";
                        continue;
                    }

                    // 获取目标面和相邻面
                    const TopoDS_Face& targetFace = ID_FaceMap.Find(faceID);
                    const TopoDS_Face& neighborFace = ID_FaceMap.Find(adjacentFaceID);

                    // 查找公共边（扫掠路径）
                    TopoDS_Edge commonEdge;
                    {
                        TopTools_IndexedMapOfShape targetEdges, neighborEdges;
                        TopExp::MapShapes(targetFace, TopAbs_EDGE, targetEdges);
                        TopExp::MapShapes(neighborFace, TopAbs_EDGE, neighborEdges);

                        for (int i = 1; i <= targetEdges.Size(); ++i) {
                            if (neighborEdges.Contains(targetEdges(i))) {
                                commonEdge = TopoDS::Edge(targetEdges(i));
                                break;
                            }
                        }
                    }

                    if (commonEdge.IsNull()) {
                        std::cerr << "警告: 无公共边，跳过\n";
                        continue;
                    }
                    std::cout << "找到公共边\n";

                    // 获取公共边顶点
                    TopTools_IndexedMapOfShape commonVertices;
                    TopExp::MapShapes(commonEdge, TopAbs_VERTEX, commonVertices);
                    if (commonVertices.Size() != 2) {
                        std::cerr << "警告: 公共边顶点数量异常，跳过\n";
                        continue;
                    }
                    gp_Pnt v0 = BRep_Tool::Pnt(TopoDS::Vertex(commonVertices(1)));
                    gp_Pnt v1 = BRep_Tool::Pnt(TopoDS::Vertex(commonVertices(2)));

                    // 查找相连边并计算长度
                    TopoDS_Edge connectedEdge;
                    for (TopExp_Explorer edgeExp(targetFace, TopAbs_EDGE); edgeExp.More(); edgeExp.Next()) {
                        const TopoDS_Edge& edge = TopoDS::Edge(edgeExp.Current());
                        if (edge.IsSame(commonEdge)) continue;

                        TopTools_IndexedMapOfShape edgeVertices;
                        TopExp::MapShapes(edge, TopAbs_VERTEX, edgeVertices);
                        if (edgeVertices.Size() < 2) continue;

                        gp_Pnt e0 = BRep_Tool::Pnt(TopoDS::Vertex(edgeVertices(1)));
                        gp_Pnt e1 = BRep_Tool::Pnt(TopoDS::Vertex(edgeVertices(2)));

                        if (e0.IsEqual(v0, 1e-6) || e0.IsEqual(v1, 1e-6) ||
                            e1.IsEqual(v0, 1e-6) || e1.IsEqual(v1, 1e-6)) {
                            connectedEdge = edge;
                            break;
                        }
                    }

                    if (connectedEdge.IsNull()) {
                        std::cerr << "警告: 无相连边，跳过\n";
                        continue;
                    }
                    Standard_Real edgeLength = BRep_Tool::Pnt(TopExp::FirstVertex(connectedEdge)).Distance(
                        BRep_Tool::Pnt(TopExp::LastVertex(connectedEdge)));

                    // 建立局部坐标系
                    gp_Pnt origin = v0;
                    gp_Vec yVec(v0, v1);
                    if (yVec.Magnitude() < Precision::Confusion()) {
                        std::cerr << "警告: 公共边长度为0，跳过\n";
                        continue;
                    }
                    yVec.Normalize();

                    // 确定X轴方向
                    gp_Vec xVec;
                    for (TopExp_Explorer edgeExp(neighborFace, TopAbs_EDGE); edgeExp.More(); edgeExp.Next()) {
                        const TopoDS_Edge& edge = TopoDS::Edge(edgeExp.Current());
                        if (edge.IsSame(commonEdge)) continue;

                        gp_Pnt pFirst = BRep_Tool::Pnt(TopExp::FirstVertex(edge));
                        gp_Pnt pLast = BRep_Tool::Pnt(TopExp::LastVertex(edge));

                        if (pFirst.IsEqual(origin, Precision::Confusion())) {
                            xVec = gp_Vec(origin, pLast);
                            break;
                        }
                        else if (pLast.IsEqual(origin, Precision::Confusion())) {
                            xVec = gp_Vec(origin, pFirst);
                            break;
                        }
                    }

                    if (xVec.Magnitude() < Precision::Confusion()) {
                        std::cerr << "警告: 无原点连接边，跳过\n";
                        continue;
                    }
                    xVec.Normalize();
                    gp_Vec zVec = xVec.Crossed(yVec);
                    zVec.Normalize();

                    // 定义三角形扫掠轮廓的三个点
                    gp_Pnt p1 = origin;  // 原点

                    // 点p2：目标面中连接v0的边端点
                    gp_Pnt p2;
                    for (TopExp_Explorer edgeExp(targetFace, TopAbs_EDGE); edgeExp.More(); edgeExp.Next()) {
                        const TopoDS_Edge& edge = TopoDS::Edge(edgeExp.Current());
                        if (edge.IsSame(commonEdge)) continue;

                        gp_Pnt pFirst = BRep_Tool::Pnt(TopExp::FirstVertex(edge));
                        gp_Pnt pLast = BRep_Tool::Pnt(TopExp::LastVertex(edge));

                        if (pFirst.IsEqual(origin, Precision::Confusion())) {
                            p2 = pLast;
                            break;
                        }
                        else if (pLast.IsEqual(origin, Precision::Confusion())) {
                            p2 = pFirst;
                            break;
                        }
                    }

                    // 点p3：根据角度类型计算（锐角/钝角）
                    gp_Pnt p3;
                    Standard_Real degreeAngle = angleData->angle;
                    Standard_Real radianAngle = degreeAngle * M_PI / 180.0;
                    bool isAcuteAngle = (degreeAngle < 90.0);

                    if (isAcuteAngle) {
                        // 锐角处理：使用修正后的法向量方向
                        try {
                            // 获取相邻面修正后的法向量
                            gp_Dir neighborNormal = CorrectedNormal(neighborFace);

                            // 计算zVec与修正法向量的方向关系
                            Standard_Real dotProduct = zVec.Dot(gp_Vec(neighborNormal));

                            // 确定偏移方向（相同则负方向，不同则正方向）
                            Standard_Real zDirection = (dotProduct > 0) ? -1.0 : 1.0;

                            // 计算偏移距离（保持原三角函数关系）
                            Standard_Real offsetDistance = std::cos(M_PI / 2 - radianAngle) * edgeLength;

                            // 沿Z轴方向偏移
                            p3 = origin.Translated(zVec * zDirection * offsetDistance);

                            /*
                            // 调试输出
                            std::cout << "锐角处理 - 面ID: " << faceID
                                << " | 法向量: (" << neighborNormal.X() << ", "
                                << neighborNormal.Y() << ", " << neighborNormal.Z() << ")"
                                << " | 点积: " << dotProduct
                                << " | 方向: " << (zDirection > 0 ? "正Z" : "负Z")
                                << " | 距离: " << offsetDistance << std::endl;
                            */
                        }
                        catch (const std::exception& e) {
                            //std::cerr << "错误: 计算法向量失败 - " << e.what()
                                //<< " (面 " << neighborFaceID << ")" << std::endl;
                            continue;
                        }
                    }
                    else {
                        // 钝角处理：沿X轴负方向
                        Standard_Real offsetDistance = std::cos(M_PI - radianAngle) * edgeLength;
                        p3 = origin.Translated(xVec * (-offsetDistance));
                    }

                    // 创建三角形轮廓
                    TopoDS_Edge e3 = BRepBuilderAPI_MakeEdge(p1, p2);
                    TopoDS_Edge e4 = BRepBuilderAPI_MakeEdge(p2, p3);
                    TopoDS_Edge e5 = BRepBuilderAPI_MakeEdge(p3, p1);
                    TopoDS_Wire wire = BRepBuilderAPI_MakeWire(e3, e4, e5);
                    TopoDS_Face triangleFace = BRepBuilderAPI_MakeFace(wire);

                    // 执行扫掠（沿公共边）
                    BRepOffsetAPI_MakePipe pipeMaker(BRepBuilderAPI_MakeWire(commonEdge), triangleFace);
                    pipeMaker.Build();
                    if (!pipeMaker.IsDone()) {
                        std::cerr << "警告: 扫掠操作失败，跳过\n";
                        continue;
                    }
                    TopoDS_Shape sweepShape = pipeMaker.Shape();
                    std::cout << "扫掠体生成成功，体积: " << ComputeVolume(sweepShape) << "\n";

                    allSweeps.emplace_back(sweepShape, adjacentFaceID);
                }

                // 筛选最优扫掠体（体积最大）
                if (!allSweeps.empty()) {
                    auto maxSweepIt = std::max_element(allSweeps.begin(), allSweeps.end(),
                        [&ComputeVolume](const auto& a, const auto& b) {
                            return ComputeVolume(a.first) < ComputeVolume(b.first);
                        });

                    // 单独保存最优扫掠体
                    if (isSeparate) {
                        std::string stepFilename = std::string(filePath) + "solid_" + std::to_string(faceID) + ".step";
                        std::cout << "导出最优扫掠体: " << stepFilename << "\n";
                        STEPControl_Writer stepWriter;
                        stepWriter.Transfer(maxSweepIt->first, STEPControl_AsIs);
                        stepWriter.Write(stepFilename.c_str());
                    }

                    // 归类到组件
                    if (faceID_ComponentIDMap.IsBound(faceID)) {
                        Standard_Integer targetComponentId = faceID_ComponentIDMap.Find(faceID);
                        if (!componentLoftsMap.IsBound(targetComponentId)) {
                            componentLoftsMap.Bind(targetComponentId, NCollection_List<TopoDS_Shape>());
                        }
                        componentLoftsMap(targetComponentId).Append(maxSweepIt->first);
                    }

                    processedFaces.insert(faceID);
                    processedFaces.insert(maxSweepIt->second);
                }
                else {
                    std::cerr << "警告: 面 " << faceID << " 未生成有效扫掠体\n";
                }
            }
        }
    }

    // 锥形面处理部分：替换为PerformConeEx中的扫掠逻辑
    const size_t CONICAL_BATCH_SIZE = 30;
    std::cout << "\n=== 开始处理锥形面 ===\n";
    std::cout << "总锥形面数: " << conicalFaces.size() << "\n";

    for (size_t batchStart = 0; batchStart < conicalFaces.size(); batchStart += CONICAL_BATCH_SIZE) {
        size_t batchEnd = std::min(batchStart + CONICAL_BATCH_SIZE, conicalFaces.size());

        for (size_t i = batchStart; i < batchEnd; ++i) {
            Standard_Integer conefaceID = conicalFaces[i];
            std::cout << "\n处理锥形面 " << conefaceID << " (" << (i + 1) << "/" << conicalFaces.size() << ")\n";

            if (processedFaces.find(conefaceID) != processedFaces.end()) {
                std::cout << "锥形面 " << conefaceID << " 已处理，跳过\n";
                continue;
            }

            if (!ID_coneFaceMap.IsBound(conefaceID)) {
                std::cerr << "警告: 锥形面ID " << conefaceID << " 未找到，跳过\n";
                continue;
            }

            const TopoDS_Face& coneFace = ID_coneFaceMap.Find(conefaceID);
            Handle(Geom_Surface) surface = BRep_Tool::Surface(coneFace);
            if (!surface->IsKind(STANDARD_TYPE(Geom_ConicalSurface))) {
                std::cerr << "警告: 面 " << conefaceID << " 不是锥形面，跳过\n";
                continue;
            }

            Handle(Geom_ConicalSurface) coneSurface = Handle(Geom_ConicalSurface)::DownCast(surface);
            gp_Pnt apex = coneSurface->Apex();
            gp_Dir coneAxis = coneSurface->Axis().Direction();
            Standard_Real coneAngle = coneSurface->SemiAngle();

            // 提取圆弧边
            std::vector<TopoDS_Edge> arcEdges;
            TopExp_Explorer edgeExplorer(coneFace, TopAbs_EDGE);
            while (edgeExplorer.More()) {
                const TopoDS_Edge& edge = TopoDS::Edge(edgeExplorer.Current());
                Standard_Real first, last;
                Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);
                if (curve->IsKind(STANDARD_TYPE(Geom_Circle))) {
                    arcEdges.push_back(edge);
                }
                edgeExplorer.Next();
            }

            if (arcEdges.size() != 2) {
                std::cerr << "警告: 圆锥面需2条圆弧边，实际找到 " << arcEdges.size() << " 条，跳过\n";
                continue;
            }

            // 确定短圆弧（扫掠路径）
            double len1 = CalculateEdgeLength(arcEdges[0]);
            double len2 = CalculateEdgeLength(arcEdges[1]);
            TopoDS_Edge shortArc = (len1 < len2) ? arcEdges[0] : arcEdges[1];

            // 建立局部坐标系
            TopoDS_Vertex v1, v2;
            TopExp::Vertices(shortArc, v1, v2);
            gp_Pnt p1 = BRep_Tool::Pnt(v1);
            gp_Pnt p2 = BRep_Tool::Pnt(v2);
            gp_Pnt origin = (p1.Distance(apex) > p2.Distance(apex)) ? p1 : p2;

            gp_Vec originToApex(origin, apex);
            double projLength = originToApex.Dot(gp_Vec(coneAxis));
            gp_Pnt projectionPoint = apex.Translated(gp_Vec(coneAxis) * (-projLength));
            gp_Vec xVec(origin, projectionPoint);

            // 处理坐标系退化
            if (xVec.SquareMagnitude() < Precision::Confusion()) {
                Standard_Real arcFirst, arcLast;
                Handle(Geom_Curve) arcCurve = BRep_Tool::Curve(shortArc, arcFirst, arcLast);
                Handle(Geom_Circle) circle = Handle(Geom_Circle)::DownCast(arcCurve);
                gp_Vec tangentVec;
                circle->D1(arcFirst, origin, tangentVec);
                xVec = tangentVec.Normalized();
            }
            else {
                xVec.Normalize();
            }

            gp_Dir xDir(xVec);
            gp_Vec yVec = coneAxis.Crossed(xDir);
            yVec.Normalize();

            // 查找相邻边（非圆弧边）
            std::vector<TopoDS_Edge> adjacentEdges;
            TopExp_Explorer edgeExp(coneFace, TopAbs_EDGE);
            while (edgeExp.More()) {
                TopoDS_Edge currentEdge = TopoDS::Edge(edgeExp.Current());
                TopoDS_Vertex ev1, ev2;
                TopExp::Vertices(currentEdge, ev1, ev2);
                gp_Pnt p1 = BRep_Tool::Pnt(ev1);
                gp_Pnt p2 = BRep_Tool::Pnt(ev2);

                if (p1.IsEqual(origin, Precision::Confusion()) || p2.IsEqual(origin, Precision::Confusion())) {
                    Handle(Geom_Curve) curve;
                    Standard_Real first, last;
                    curve = BRep_Tool::Curve(currentEdge, first, last);
                    if (!curve->IsKind(STANDARD_TYPE(Geom_Circle))) {  // 排除圆弧边
                        adjacentEdges.push_back(currentEdge);
                    }
                }
                edgeExp.Next();
            }

            // 对每条相邻边生成扫掠体
            for (const auto& currentEdge : adjacentEdges) {
                TopoDS_Vertex ev1, ev2;
                TopExp::Vertices(currentEdge, ev1, ev2);
                gp_Pnt otherPoint = BRep_Tool::Pnt(
                    origin.IsEqual(BRep_Tool::Pnt(ev1), Precision::Confusion()) ? ev2 : ev1);

                double edgeLength = origin.Distance(otherPoint);
                gp_Pnt thirdPoint = origin.Translated(xVec * (-edgeLength * cos(coneAngle)));

                // 创建三角形轮廓
                TopoDS_Wire wire = BRepBuilderAPI_MakeWire(
                    BRepBuilderAPI_MakeEdge(origin, otherPoint),
                    BRepBuilderAPI_MakeEdge(otherPoint, thirdPoint),
                    BRepBuilderAPI_MakeEdge(thirdPoint, origin));
                TopoDS_Face triangleFace = BRepBuilderAPI_MakeFace(wire);

                // 执行扫掠（沿短圆弧）
                BRepOffsetAPI_MakePipe pipeMaker(BRepBuilderAPI_MakeWire(shortArc), triangleFace);
                pipeMaker.Build();
                if (!pipeMaker.IsDone()) {
                    std::cerr << "警告: 圆锥面扫掠失败，跳过\n";
                    continue;
                }
                TopoDS_Shape sweepShape = pipeMaker.Shape();
                std::cout << "圆锥面扫掠体生成成功，体积: " << ComputeVolume(sweepShape) << "\n";

                // 单独保存扫掠体
                if (isSeparate) {
                    std::string filename = std::string(filePath) + "solid_" + std::to_string(conefaceID) + ".step";
                    std::cout << "导出圆锥面扫掠体: " << filename << "\n";
                    STEPControl_Writer stepWriter;
                    stepWriter.Transfer(sweepShape, STEPControl_AsIs);
                    stepWriter.Write(filename.c_str());
                }

                // 归类到组件
                if (faceID_ComponentIDMap.IsBound(conefaceID)) {
                    Standard_Integer componentId = faceID_ComponentIDMap.Find(conefaceID);
                    if (!componentLoftsMap.IsBound(componentId)) {
                        componentLoftsMap.Bind(componentId, NCollection_List<TopoDS_Shape>());
                    }
                    componentLoftsMap(componentId).Append(sweepShape);
                }
            }

            processedFaces.insert(conefaceID);
        }
    }

    // 组件融合与替换（逻辑不变）
    std::cout << "\n=== 融合扫掠体/放样体到组件 ===\n";
    for (NCollection_DataMap<Standard_Integer, NCollection_List<TopoDS_Shape>>::Iterator it(componentLoftsMap);
        it.More(); it.Next()) {
        Standard_Integer componentId = it.Key();
        const TopoDS_Shape& targetComponent = ID_Component.Find(componentId);
        const NCollection_List<TopoDS_Shape>& shapes = it.Value();

        if (shapes.IsEmpty()) continue;

        // 合并组件内的所有扫掠体/放样体
        TopoDS_Shape combinedShape = shapes.First();
        for (NCollection_List<TopoDS_Shape>::Iterator shapeIt(shapes); shapeIt.More(); shapeIt.Next()) {
            if (shapeIt.Value().IsSame(combinedShape)) continue;

            BRepAlgoAPI_Fuse fuser(combinedShape, shapeIt.Value());
            if (fuser.IsDone()) {
                combinedShape = fuser.Shape();
            }
            else {
                std::cerr << "警告: 组件 " << componentId << " 融合失败\n";
            }
        }

        // 与原始组件融合
        BRepAlgoAPI_Fuse finalFuser(targetComponent, combinedShape);
        if (finalFuser.IsDone()) {
            componentReplacementMap.Bind(targetComponent, finalFuser.Shape());
        }
        else {
            std::cerr << "警告: 组件 " << componentId << " 最终融合失败\n";
        }
    }

    // 更新原始模型
    if (!componentReplacementMap.IsEmpty()) {
        BRepTools_ReShape reshapper;
        for (NCollection_DataMap<TopoDS_Shape, TopoDS_Shape>::Iterator it(componentReplacementMap);
            it.More(); it.Next()) {
            reshapper.Replace(it.Key(), it.Value());
        }
        originModel = reshapper.Apply(originModel);
    }

    // 输出最终模型
    std::string fusedFilename = std::string(filePath) + "fused_model.step";
    STEPControl_Writer writer;
    writer.Transfer(originModel, STEPControl_AsIs);
    if (writer.Write(fusedFilename.c_str()) != IFSelect_RetDone) {
        std::cerr << "错误: 最终模型导出失败\n";
    }
    else {
        std::cout << "最终模型已导出: " << fusedFilename << "\n";
    }

    std::cout << "\n=== 处理完成 ===\n";
    std::cout << "共处理 " << processedFaces.size() << " 个面\n";
}

#if 0
//增加了多种调试信息
void PerformAllFacesEx3(
    const std::vector<Standard_Integer>& faceIDs,
    std::vector<ResultAngle>& resultFaces,
    const NCollection_DataMap<Standard_Integer, ResultPair>& resultsParallel,
    const NCollection_DataMap<Standard_Integer, TopoDS_Face>& ID_FaceMap,
    const NCollection_DataMap<Standard_Integer, TopoDS_Face>& ID_coneFaceMap,
    const NCollection_DataMap<Standard_Integer, Standard_Integer>& faceID_ComponentIDMap,
    const NCollection_DataMap<Standard_Integer, TopoDS_Shape>& ID_Component,
    TopoDS_Shape& originModel,
    const char* filePath,
    bool isSeparate)
{
    // 辅助函数：保存形状到BREP文件
    auto SaveShapeToBRep = [&filePath](const TopoDS_Shape& shape, const std::string& prefix, int id1, int id2 = -1) {
        std::string filename = std::string(filePath) + prefix + "_" + std::to_string(id1);
        if (id2 != -1) filename += "_" + std::to_string(id2);
        filename += ".brep";
        if (!BRepTools::Write(shape, filename.c_str())) {
            std::cerr << "警告: 无法保存文件 " << filename << std::endl;
        }
        else {
            std::cout << "已保存: " << filename << std::endl;
        }
        };

    // 输入验证
    std::cout << "\n=== 开始处理 ===\n";
    std::cout << "共有 " << faceIDs.size() << " 个面需要处理\n";
    std::cout << "ID_FaceMap 包含 " << ID_FaceMap.Size() << " 个面\n";

    if (faceIDs.empty() || ID_FaceMap.IsEmpty()) {
        std::cerr << "错误: 输入数据无效 - ";
        if (faceIDs.empty()) std::cerr << "faceIDs为空 ";
        if (ID_FaceMap.IsEmpty()) std::cerr << "ID_FaceMap为空";
        std::cerr << std::endl;
        return;
    }

    // 记录每个面参与的所有配对
    std::unordered_map<Standard_Integer, std::vector<const ResultAngle*>> faceToAllPairs;
    for (const ResultAngle& angleData : resultFaces) {
        faceToAllPairs[angleData.face1ID].push_back(&angleData);
        faceToAllPairs[angleData.face2ID].push_back(&angleData);
    }
    std::cout << "已建立面配对关系\n";

    // 计算放样体体积的函数
    auto ComputeLoftVolume = [](const TopoDS_Shape& loftShape) -> double {
        try {
            GProp_GProps volumeProps;
            BRepGProp::VolumeProperties(loftShape, volumeProps);
            double vol = std::abs(volumeProps.Mass());
            std::cout << "[体积计算] 放样体体积: " << vol << std::endl;
            return vol;
        }
        catch (...) {
            std::cerr << "放样错误\n";
            return 0.0;
        }
        };

    // 计算边长的函数
    auto CalculateEdgeLength = [](const TopoDS_Edge& edge) -> double {
        try {
            Standard_Real first, last;
            Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);
            if (curve.IsNull()) {
                std::cerr << "[边长计算] 警告: 曲线为空\n";
                return 0.0;
            }

            GProp_GProps lengthProps;
            BRepGProp::LinearProperties(edge, lengthProps);
            double len = lengthProps.Mass();
            std::cout << "[边长计算] 边长度: " << len << std::endl;
            return len;
        }
        catch (...) {
            std::cerr << "[边长计算] 错误: 计算边长失败\n";
            return 0.0;
        }
        };

    /*已在外部实现
    // 检查并调整线框方向的函数
    auto CheckAndAlignWireDirection = [](const TopoDS_Wire& wire1, TopoDS_Wire& wire2) -> bool {
        std::cout << "[方向检查] 开始检查线框方向\n";
        // 简化的方向检查逻辑，实际应根据需要实现
        return Standard_True;
        };*/

        // 分类平面和锥形面
    std::vector<Standard_Integer> planarFaces, conicalFaces;
    //std::cout << "\n=== 面分类 ===\n";
    for (const auto& faceID : faceIDs) {
        if (!ID_FaceMap.IsBound(faceID)) {
            std::cerr << "警告: 面 " << faceID << " 不在缓存中\n";
            continue;
        }

        const TopoDS_Face& face = ID_FaceMap.Find(faceID);
        TopLoc_Location loc;
        Handle(Geom_Surface) surface = BRep_Tool::Surface(face, loc);

        if (surface->DynamicType() == STANDARD_TYPE(Geom_Plane)) {
            planarFaces.push_back(faceID);
        }
        else if (surface->DynamicType() == STANDARD_TYPE(Geom_ConicalSurface)) {
            conicalFaces.push_back(faceID);
        }
    }

    std::cout << "共处理 " << planarFaces.size() << " 个平面, "
        << conicalFaces.size() << " 个锥形面\n";

    if (planarFaces.empty() && conicalFaces.empty()) {
        std::cerr << "警告: 没有面需要处理\n";
        return;
    }

    // 计算模型边界框
    Bnd_Box modelBBox;
    BRepBndLib::Add(originModel, modelBBox);
    double expansionFactor = sqrt(modelBBox.SquareExtent()) * 1.0;
    if (expansionFactor < Precision::Confusion()) {
        expansionFactor = 100.0;
    }
    //std::cout << "\n模型边界信息:\n";
    //std::cout << "边界框对角线长度: " << sqrt(modelBBox.SquareExtent()) << "\n";
    //std::cout << "扩展因子: " << expansionFactor << std::endl;

    NCollection_DataMap<TopoDS_Shape, TopoDS_Shape> componentReplacementMap;
    NCollection_DataMap<Standard_Integer, NCollection_List<TopoDS_Shape>> componentLoftsMap;
    std::unordered_set<Standard_Integer> processedFaces;

    // 平面处理部分
    const size_t PLANAR_BATCH_SIZE = 50;
    std::cout << "\n=== 开始处理平面 ===\n";
    std::cout << "批处理大小: " << PLANAR_BATCH_SIZE << "\n";
    std::cout << "总平面数: " << planarFaces.size() << "\n";

    for (size_t batchStart = 0; batchStart < planarFaces.size(); batchStart += PLANAR_BATCH_SIZE) {
        size_t batchEnd = std::min(batchStart + PLANAR_BATCH_SIZE, planarFaces.size());
        std::cout << "\n处理批处理: " << batchStart << " 到 " << (batchEnd - 1) << "\n";

        for (size_t i = batchStart; i < batchEnd; ++i) {
            Standard_Integer faceID = planarFaces[i];
            std::cout << "\n处理面 " << faceID << " (" << (i + 1) << "/" << planarFaces.size() << ")\n";

            if (processedFaces.find(faceID) != processedFaces.end()) {
                std::cout << "面 " << faceID << " 已处理，跳过\n";
                continue;
            }

            bool isParallelCase = resultsParallel.IsBound(faceID);
            //std::cout << "平行情况: " << (isParallelCase ? "是" : "否") << "\n";
            Standard_Integer pairedFaceID = -1;

            if (isParallelCase) {
                // 平行面处理逻辑
                std::cout << "处理平行面情况\n";
                const ResultPair& pair = resultsParallel.Find(faceID);
                pairedFaceID = (pair.face1ID == faceID) ? pair.face2ID : pair.face1ID;
                std::cout << "配对面ID: " << pairedFaceID << "\n";

                if (!ID_FaceMap.IsBound(pairedFaceID)) {
                    std::cerr << "警告: 配对面ID " << pairedFaceID << " 未找到，跳过\n";
                    continue;
                }

                if (processedFaces.find(pairedFaceID) != processedFaces.end()) {
                    std::cout << "配对面 " << pairedFaceID << " 已处理，跳过\n";
                    continue;
                }

                const TopoDS_Face& face1 = ID_FaceMap.Find(faceID);
                const TopoDS_Face& face2 = ID_FaceMap.Find(pairedFaceID);

                // 修复线框
                std::cout << "修复线框...\n";
                TopoDS_Wire wire1, wire2;
                {
                    TopoDS_Wire outerWire = BRepTools::OuterWire(face1);
                    ShapeFix_Wire fixer;
                    fixer.Load(outerWire);
                    fixer.Perform();
                    wire1 = fixer.Wire();
                    std::cout << "面 " << faceID << " 线框修复完成\n";
                    SaveShapeToBRep(wire1, "fixed_wire_face", faceID); // 保存修复后的线框
                }
                {
                    TopoDS_Wire outerWire = BRepTools::OuterWire(face2);
                    ShapeFix_Wire fixer;
                    fixer.Load(outerWire);
                    fixer.Perform();
                    wire2 = fixer.Wire();
                    std::cout << "面 " << pairedFaceID << " 线框修复完成\n";
                    SaveShapeToBRep(wire2, "fixed_wire_face", pairedFaceID); // 保存修复后的线框
                }

                // 生成放样体
                std::cout << "生成放样体...\n";
                TopoDS_Shape loftShape;
                try {
                    BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
                    loftGenerator.AddWire(wire1);
                    loftGenerator.AddWire(wire2);
                    loftGenerator.SetMaxDegree(5);
                    loftGenerator.SetParType(Approx_ChordLength);
                    loftGenerator.CheckCompatibility(Standard_True);
                    loftGenerator.Build();

                    if (!loftGenerator.IsDone()) {
                        throw Standard_Failure("放样失败");
                    }
                    loftShape = loftGenerator.Shape();
                    std::cout << "放样体生成成功\n";
                    double vol = ComputeLoftVolume(loftShape);
                    std::cout << "放样体体积: " << vol << "\n";
                    SaveShapeToBRep(loftShape, "loft_parallel_face", faceID, pairedFaceID); // 保存放样体
                }
                catch (...) {
                    std::cerr << "警告: 平行面放样操作失败，跳过\n";
                    continue;
                }

                if (isSeparate) {
                    std::string stepFilename = std::string(filePath) +
                        "solid_" + std::to_string(faceID) + ".step";
                    std::cout << "导出STEP文件: " << stepFilename << "\n";
                    STEPControl_Writer stepWriter;
                    stepWriter.Transfer(loftShape, STEPControl_AsIs);
                    stepWriter.Write(stepFilename.c_str());
                }

                // 确定目标组件ID
                Standard_Integer targetComponentId = -1;
                if (faceID_ComponentIDMap.IsBound(faceID)) {
                    targetComponentId = faceID_ComponentIDMap.Find(faceID);
                }
                else if (faceID_ComponentIDMap.IsBound(pairedFaceID)) {
                    targetComponentId = faceID_ComponentIDMap.Find(pairedFaceID);
                }

                if (targetComponentId != -1) {
                    std::cout << "目标组件ID: " << targetComponentId << "\n";
                    if (!componentLoftsMap.IsBound(targetComponentId)) {
                        componentLoftsMap.Bind(targetComponentId, NCollection_List<TopoDS_Shape>());
                    }
                    componentLoftsMap(targetComponentId).Append(loftShape);
                    std::cout << "放样体添加到组件 " << targetComponentId << "\n";
                }

                processedFaces.insert(faceID);
                processedFaces.insert(pairedFaceID);
                //std::cout << "标记面 " << faceID << " 和 " << pairedFaceID << " 为已处理\n";
            }
            else {
                // 非平行面处理 - 新逻辑
                std::cout << "处理非平行面情况\n";
                auto it = faceToAllPairs.find(faceID);
                if (it == faceToAllPairs.end()) {
                    std::cerr << "警告: 面 " << faceID << " 没有相邻配对\n";
                    continue;
                }

                const std::vector<const ResultAngle*>& angleDatas = it->second;
                //std::cout << "找到 " << angleDatas.size() << " 个相邻配对\n";
                std::vector<std::pair<TopoDS_Shape, Standard_Integer>> allLofts;

                for (const ResultAngle* angleData : angleDatas) {
                    Standard_Integer adjacentFaceID = (angleData->face1ID == faceID) ?
                        angleData->face2ID : angleData->face1ID;
                    std::cout << "\n处理相邻面 " << adjacentFaceID << "\n";

                    if (processedFaces.find(adjacentFaceID) != processedFaces.end()) {
                        std::cout << "相邻面 " << adjacentFaceID << " 已处理，跳过\n";
                        continue;
                    }

                    if (!ID_FaceMap.IsBound(adjacentFaceID)) {
                        std::cerr << "警告: 面ID " << adjacentFaceID << " 未找到，跳过\n";
                        continue;
                    }

                    const TopoDS_Face& targetFace = ID_FaceMap.Find(faceID);
                    const TopoDS_Face& adjacentFace = ID_FaceMap.Find(adjacentFaceID);

                    // 查找共同边
                    std::cout << "查找共同边...\n";
                    TopoDS_Edge commonEdge;
                    {
                        TopTools_IndexedMapOfShape targetEdges, adjacentEdges;
                        TopExp::MapShapes(targetFace, TopAbs_EDGE, targetEdges);
                        TopExp::MapShapes(adjacentFace, TopAbs_EDGE, adjacentEdges);

                        for (int i = 1; i <= targetEdges.Size(); i++) {
                            if (adjacentEdges.Contains(targetEdges(i))) {
                                commonEdge = TopoDS::Edge(targetEdges(i));
                                break;
                            }
                        }
                    }

                    if (commonEdge.IsNull()) {
                        std::cerr << "警告: 面 " << faceID << " 和 " << adjacentFaceID << " 没有共同边，跳过\n";
                        continue;
                    }
                    std::cout << "找到共同边\n";

                    // 查找对面边
                    std::cout << "查找对面边...\n";
                    TopoDS_Edge oppositeEdge;
                    {
                        TopExp_Explorer vertexExp(commonEdge, TopAbs_VERTEX);
                        TopoDS_Vertex vertex1 = TopoDS::Vertex(vertexExp.Current());
                        vertexExp.Next();
                        TopoDS_Vertex vertex2 = TopoDS::Vertex(vertexExp.Current());

                        TopExp_Explorer edgeExp(targetFace, TopAbs_EDGE);
                        for (; edgeExp.More(); edgeExp.Next()) {
                            const TopoDS_Edge& currentEdge = TopoDS::Edge(edgeExp.Current());
                            if (currentEdge.IsSame(commonEdge)) continue;

                            bool isConnected = false;
                            TopExp_Explorer currentEdgeVertexExp(currentEdge, TopAbs_VERTEX);
                            for (; currentEdgeVertexExp.More(); currentEdgeVertexExp.Next()) {
                                const TopoDS_Vertex& currentVertex = TopoDS::Vertex(currentEdgeVertexExp.Current());
                                if (currentVertex.IsSame(vertex1) || currentVertex.IsSame(vertex2)) {
                                    isConnected = true;
                                    break;
                                }
                            }

                            if (!isConnected) {
                                oppositeEdge = currentEdge;
                                break;
                            }
                        }
                    }

                    if (oppositeEdge.IsNull()) {
                        std::cerr << "警告: 无法为面 " << faceID << " 找到对面边，跳过\n";
                        continue;
                    }
                    std::cout << "找到对面边\n";

                    // 查找投影面
                    std::cout << "查找投影面...\n";
                    TopoDS_Face projectionFace;
                    if (faceID_ComponentIDMap.IsBound(faceID)) {
                        Standard_Integer componentID = faceID_ComponentIDMap.Find(faceID);
                        const TopoDS_Shape& component = ID_Component.Find(componentID);

                        TopTools_IndexedMapOfShape componentFaces;
                        TopExp::MapShapes(component, TopAbs_FACE, componentFaces);

                        for (int i = 1; i <= componentFaces.Size(); i++) {
                            const TopoDS_Face& candidateFace = TopoDS::Face(componentFaces(i));
                            if (candidateFace.IsSame(targetFace)) continue;

                            TopTools_IndexedMapOfShape candidateEdges;
                            TopExp::MapShapes(candidateFace, TopAbs_EDGE, candidateEdges);

                            for (int j = 1; j <= candidateEdges.Size(); j++) {
                                if (candidateEdges(j).IsSame(oppositeEdge)) {
                                    projectionFace = candidateFace;
                                    break;
                                }
                            }
                            if (!projectionFace.IsNull()) break;
                        }
                    }

                    if (projectionFace.IsNull()) {
                        std::cerr << "警告: 无法为面 " << faceID << " 找到投影面，跳过\n";
                        continue;
                    }
                    std::cout << "找到投影面\n";
                    SaveShapeToBRep(projectionFace, "projection_face_with_opposite_edge", faceID); // 保存包含对面边的投影面

                    // 修复目标线框
                    std::cout << "修复目标线框...\n";
                    TopoDS_Wire targetWire;
                    {
                        TopoDS_Wire outerWire = BRepTools::OuterWire(targetFace);
                        ShapeFix_Wire targetFixer;
                        targetFixer.Load(outerWire);
                        targetFixer.FixConnected();
                        targetFixer.Perform();
                        targetWire = targetFixer.Wire();
                        //std::cout << "目标线框修复完成\n";
                        SaveShapeToBRep(targetWire, "fixed_wire_target_face", faceID); // 保存修复后的线框
                    }

                    Handle(Geom_Plane) projPlane = Handle(Geom_Plane)::DownCast(BRep_Tool::Surface(projectionFace));
                    if (projPlane.IsNull()) {
                        std::cerr << "警告: 投影面不是平面，跳过\n";
                        continue;
                    }
                    std::cout << "投影面验证为平面\n";

                    // 创建大平面
                    std::cout << "创建大平面...\n";
					cout << "expansionFactor:" << expansionFactor << endl;
                    BRepBuilderAPI_MakeFace largePlane;
                    TopoDS_Face largePlaneFace;
                    {
                        gp_Pln planeGeometry = projPlane->Pln();
                        gp_Pnt center = planeGeometry.Location();
                        gp_Pnt corner1 = center.Translated(gp_Vec(-expansionFactor, -expansionFactor, 0));
                        gp_Pnt corner2 = center.Translated(gp_Vec(expansionFactor*0.3, expansionFactor*0.3, 0));
                        largePlane = BRepBuilderAPI_MakeFace(planeGeometry, corner1.X(), corner2.X(), corner1.Y(), corner2.Y());
                        largePlaneFace = largePlane.Face();
                        std::cout << "大平面创建完成\n";
                        SaveShapeToBRep(largePlaneFace, "large_plane", faceID); // 保存大平面
                    }

                    // 生成投影线框
                    std::cout << "生成投影线框...\n";
                    TopoDS_Wire projectedWire;
                    try {
                        BRepProj_Projection projector(targetWire, largePlaneFace,
                            projPlane->Axis().Direction().Reversed());

                        BRepBuilderAPI_MakeWire wireMaker;
                        for (; projector.More(); projector.Next()) {
                            wireMaker.Add(projector.Current());
                        }
                        projectedWire = wireMaker.Wire();

                        ShapeFix_Wire projFixer;
                        projFixer.Load(projectedWire);
                        projFixer.FixConnected();
                        projFixer.Perform();
                        projectedWire = projFixer.Wire();
                        std::cout << "投影线框生成完成\n";
                        SaveShapeToBRep(projectedWire, "projected_wire", faceID); // 保存投影线框

                        if (!CheckAndAlignWireDirection(targetWire, projectedWire)) {
                            std::cerr << "警告: 无法校正线框方向，跳过\n";
                            continue;
                        }
                    }
                    catch (...) {
                        std::cerr << "警告: 投影线框生成失败，跳过\n";
                        continue;
                    }

                    // 生成放样体
                    std::cout << "尝试生成放样体...\n";
                    try {
                        TopoDS_Shape loftShape;
                        {
                            BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
                            loftGenerator.AddWire(targetWire);
                            loftGenerator.AddWire(projectedWire);
                            loftGenerator.SetMaxDegree(5);
                            loftGenerator.SetParType(Approx_ChordLength);
                            loftGenerator.CheckCompatibility(Standard_True);
                            loftGenerator.Build();

                            if (!loftGenerator.IsDone()) {
                                throw Standard_Failure("放样失败");
                            }
                            loftShape = loftGenerator.Shape();
                            std::cout << "放样体生成成功\n";
                        }

                        double currentVolume = ComputeLoftVolume(loftShape);
                        std::cout << "放样体体积: " << currentVolume << "\n";
                        std::cout << "面 " << faceID << " 和 " << adjacentFaceID
                            << " 之间的放样体体积: " << currentVolume << "\n";
                        SaveShapeToBRep(loftShape, "loft_candidate_face", faceID, adjacentFaceID); // 保存放样体

                        /*
                        // 保存临时BREP文件
                        if (isSeparate) {
                            std::string tempFilename = std::string(filePath) +
                                "temp_" + std::to_string(faceID) + "_" +
                                std::to_string(adjacentFaceID) + ".brep";
                            std::cout << "导出临时BREP文件: " << tempFilename << "\n";
                            BRepTools::Write(loftShape, tempFilename.c_str());
                        }*/

                        // 记录所有放样体
                        allLofts.emplace_back(loftShape, adjacentFaceID);
                        std::cout << "放样体添加到候选列表\n";
                    }
                    catch (...) {
                        std::cerr << "警告: 放样操作失败，跳过\n";
                    }
                }

                // 比较所有放样体体积并决定最终保存格式
                if (!allLofts.empty()) {
                    std::cout << "\n=== 放样体比较 ===\n";
                    //std::cout << "共有 " << allLofts.size() << " 个候选放样体\n";

                    // 计算所有放样体的体积
                    std::vector<std::pair<TopoDS_Shape, double>> loftVolumes;
                    for (auto& loftInfo : allLofts) {
                        double vol = ComputeLoftVolume(loftInfo.first);
                        loftVolumes.emplace_back(loftInfo.first, vol);
                    }

                    // 找出最大体积
                    auto maxLoftV = std::max_element(loftVolumes.begin(), loftVolumes.end(),
                        [](const auto& a, const auto& b) {
                            return a.second < b.second;
                        });

                    double maxVolume = maxLoftV->second;
                    //std::cout << "最大体积: " << maxVolume << "\n";


                    // 输出比较结果
                    std::cout << "\n=== 面 " << faceID << " 的体积比较 ===\n";
                    for (size_t i = 0; i < loftVolumes.size(); ++i) {
                        std::cout << "相邻面 " << allLofts[i].second
                            << " - 体积: " << loftVolumes[i].second
                            << (loftVolumes[i].second == maxVolume ? " (最大)" : "") << "\n";
                    }/**/

                    // 输出最终选择
                    auto maxLoftIt = std::max_element(allLofts.begin(), allLofts.end(),
                        [&ComputeLoftVolume](const auto& a, const auto& b) {
                            return ComputeLoftVolume(a.first) < ComputeLoftVolume(b.first);
                        });

                    std::cout << "\n选择面 " << maxLoftIt->second
                        << " 的放样体 (最大体积: " << maxVolume << ")\n";

                    // 保存最佳放样体为STEP
                    if (isSeparate) {
                        std::string stepFilename = std::string(filePath) +
                            "solid_" + std::to_string(faceID) + ".step";
                        std::cout << "导出最佳放样体STEP文件: " << stepFilename << "\n";
                        STEPControl_Writer stepWriter;
                        stepWriter.Transfer(maxLoftIt->first, STEPControl_AsIs);
                        stepWriter.Write(stepFilename.c_str());
                    }

                    /*
                    // 保存其他放样体为BREP
                    for (auto& loftInfo : allLofts) {
                        if (loftInfo.first.IsSame(maxLoftIt->first)) continue;

                        std::string brepFilename = std::string(filePath) +
                            "alt_" + std::to_string(faceID) + "_" +
                            std::to_string(loftInfo.second) + ".brep";
                        std::cout << "导出备选放样体BREP文件: " << brepFilename << "\n";
                        BRepTools::Write(loftInfo.first, brepFilename.c_str());
                    }*/

                    // 将最佳放样体加入组件
                    if (faceID_ComponentIDMap.IsBound(faceID)) {
                        Standard_Integer targetComponentId = faceID_ComponentIDMap.Find(faceID);
                        if (!componentLoftsMap.IsBound(targetComponentId)) {
                            componentLoftsMap.Bind(targetComponentId, NCollection_List<TopoDS_Shape>());
                        }
                        componentLoftsMap(targetComponentId).Append(maxLoftIt->first);
                        std::cout << "最佳放样体添加到组件 " << targetComponentId << "\n";
                    }

                    // 标记面为已处理
                    processedFaces.insert(faceID);
                    processedFaces.insert(maxLoftIt->second);
                    std::cout << "标记面 " << faceID << " 和 " << maxLoftIt->second << " 为已处理\n";
                }
                else {
                    std::cerr << "警告: 面 " << faceID << " 处理失败\n";
                }
            }
        }
    }

    // 锥形面处理部分
    const size_t CONICAL_BATCH_SIZE = 30;
    std::cout << "\n=== 开始处理锥形面 ===\n";
    //std::cout << "批处理大小: " << CONICAL_BATCH_SIZE << "\n";
    std::cout << "总锥形面数: " << conicalFaces.size() << "\n";

    for (size_t batchStart = 0; batchStart < conicalFaces.size(); batchStart += CONICAL_BATCH_SIZE) {
        size_t batchEnd = std::min(batchStart + CONICAL_BATCH_SIZE, conicalFaces.size());
        //std::cout << "\n处理批处理: " << batchStart << " 到 " << (batchEnd - 1) << "\n";

        for (size_t i = batchStart; i < batchEnd; ++i) {
            Standard_Integer conefaceID = conicalFaces[i];
            //std::cout << "\n处理锥形面 " << conefaceID << " (" << (i + 1) << "/" << conicalFaces.size() << ")\n";

            if (processedFaces.find(conefaceID) != processedFaces.end()) {
                //std::cout << "锥形面 " << conefaceID << " 已处理，跳过\n";
                continue;
            }

            if (!ID_coneFaceMap.IsBound(conefaceID)) {
                //std::cerr << "警告: 锥形面ID " << conefaceID << " 未找到，跳过\n";
                continue;
            }

            const TopoDS_Face& coneFace = ID_coneFaceMap.Find(conefaceID);
            Handle(Geom_Surface) surface = BRep_Tool::Surface(coneFace);

            if (!surface->IsKind(STANDARD_TYPE(Geom_ConicalSurface))) {
                //std::cerr << "警告: 面 " << conefaceID << " 不是锥形面，跳过\n";
                continue;
            }

            Handle(Geom_ConicalSurface) coneSurface = Handle(Geom_ConicalSurface)::DownCast(surface);
            gp_Dir axisDir = coneSurface->Axis().Direction();
            //std::cout << "锥形面轴方向: (" << axisDir.X() << ", " << axisDir.Y() << ", " << axisDir.Z() << ")\n";

            // 查找弧边
            //std::cout << "查找弧边...\n";
            std::vector<TopoDS_Edge> arcEdges;
            {
                TopExp_Explorer edgeExplorer(coneFace, TopAbs_EDGE);
                while (edgeExplorer.More()) {
                    const TopoDS_Edge& edge = TopoDS::Edge(edgeExplorer.Current());
                    Standard_Real first, last;
                    Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);
                    if (!curve.IsNull() && curve->IsKind(STANDARD_TYPE(Geom_Circle))) {
                        arcEdges.push_back(edge);
                    }
                    edgeExplorer.Next();
                }
            }

            if (arcEdges.empty()) {
                //std::cerr << "警告: 锥形面 " << conefaceID << " 没有弧边，跳过\n";
                continue;
            }
            //std::cout << "找到 " << arcEdges.size() << " 条弧边\n";

            // 修复目标线框
            //std::cout << "修复目标线框...\n";
            TopoDS_Wire targetWire;
            {
                TopoDS_Wire outerWire = BRepTools::OuterWire(coneFace);
                ShapeFix_Wire wireFixer;
                wireFixer.Load(outerWire);
                wireFixer.Perform();
                targetWire = wireFixer.Wire();
                //std::cout << "目标线框修复完成\n";
                SaveShapeToBRep(targetWire, "fixed_wire_cone_face", conefaceID); // 保存修复后的线框
            }

            // 确定投影平面
            //std::cout << "确定投影平面...\n";
            Handle(Geom_Plane) projPlane;
            if (arcEdges.size() == 2) {
                //std::cout << "两条弧边情况\n";
                double len1 = CalculateEdgeLength(arcEdges[0]);
                double len2 = CalculateEdgeLength(arcEdges[1]);
                //std::cout << "弧边长度: " << len1 << " 和 " << len2 << "\n";
                TopoDS_Edge shortArc = (len1 < len2) ? arcEdges[0] : arcEdges[1];

                Standard_Real arcFirst, arcLast;
                Handle(Geom_Curve) shortArcCurve = BRep_Tool::Curve(shortArc, arcFirst, arcLast);
                Handle(Geom_Circle) shortArcCircle = Handle(Geom_Circle)::DownCast(shortArcCurve);
                if (!shortArcCircle.IsNull()) {
                    projPlane = new Geom_Plane(shortArcCircle->Position());
                    //std::cout << "从短弧创建投影平面\n";
                }
            }
            else if (arcEdges.size() == 1) {
                //std::cout << "单条弧边情况\n";
                projPlane = new Geom_Plane(coneSurface->Apex(), axisDir.Reversed());
                //std::cout << "从顶点创建投影平面\n";
            }

            if (projPlane.IsNull()) {
                //std::cerr << "错误: 无法为锥形面 " << conefaceID << " 创建投影平面\n";
                continue;
            }
            //std::cout << "投影平面创建成功\n";

            // 创建大平面
            //std::cout << "创建大平面...\n";
            BRepBuilderAPI_MakeFace largePlane;
            TopoDS_Face largePlaneFace;
            {
                gp_Pln planeGeometry = projPlane->Pln();
                gp_Pnt center = planeGeometry.Location();
                double actualExpansion = (arcEdges.size() == 1) ? expansionFactor * 1.5 : expansionFactor;
                //std::cout << "实际扩展因子: " << actualExpansion << "\n";
                gp_Pnt corner1 = center.Translated(gp_Vec(-actualExpansion, -actualExpansion, 0));
                gp_Pnt corner2 = center.Translated(gp_Vec(actualExpansion, actualExpansion, 0));
                largePlane = BRepBuilderAPI_MakeFace(planeGeometry, corner1.X(), corner2.X(), corner1.Y(), corner2.Y());
                largePlaneFace = largePlane.Face();
                //std::cout << "大平面创建完成\n";
                SaveShapeToBRep(largePlaneFace, "large_plane_cone", conefaceID); // 保存大平面
            }

            // 生成投影线框
            //std::cout << "生成投影线框...\n";
            TopoDS_Wire projectedWire;
            try {
                gp_Dir projDir = (arcEdges.size() == 1) ?
                    axisDir.Reversed() :
                    projPlane->Axis().Direction().Reversed();
                //std::cout << "投影方向: (" << projDir.X() << ", " << projDir.Y() << ", " << projDir.Z() << ")\n";

                {
                    BRepProj_Projection projector(targetWire, largePlaneFace, projDir);
                    BRepBuilderAPI_MakeWire wireMaker;
                    for (; projector.More(); projector.Next()) {
                        wireMaker.Add(projector.Current());
                    }
                    projectedWire = wireMaker.Wire();
                }

                {
                    ShapeFix_Wire projFixer;
                    projFixer.Load(projectedWire);
                    projFixer.FixConnected();
                    projFixer.Perform();
                    projectedWire = projFixer.Wire();
                }
                //std::cout << "投影线框生成完成\n";
                SaveShapeToBRep(projectedWire, "projected_wire_cone", conefaceID); // 保存投影线框

                if (!CheckAndAlignWireDirection(targetWire, projectedWire)) {
                    //std::cerr << "警告: 无法对齐线框方向，跳过\n";
                    continue;
                }
            }
            catch (...) {
                //std::cerr << "警告: 投影线框生成失败，跳过\n";
                continue;
            }

            // 生成放样体
            //std::cout << "尝试生成放样体...\n";
            try {
                TopoDS_Shape loftShape;
                {
                    BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
                    loftGenerator.AddWire(targetWire);
                    loftGenerator.AddWire(projectedWire);

                    if (arcEdges.size() == 1) {
                        loftGenerator.SetMaxDegree(3);
                        //std::cout << "设置最大次数为3\n";
                    }
                    else {
                        loftGenerator.SetMaxDegree(5);
                        //std::cout << "设置最大次数为5\n";
                    }
                    loftGenerator.SetParType(Approx_ChordLength);

                    loftGenerator.Build();
                    if (!loftGenerator.IsDone()) {
                        throw Standard_Failure("放样失败");
                    }
                    loftShape = loftGenerator.Shape();
                    //std::cout << "放样体生成成功\n";
                }

                SaveShapeToBRep(loftShape, "loft_cone_face", conefaceID); // 保存放样体

                if (isSeparate) {
                    std::string filename = std::string(filePath) +
                        "solid_" + std::to_string(conefaceID) + ".step";
                    //std::cout << "导出STEP文件: " << filename << "\n";
                    STEPControl_Writer stepWriter;
                    stepWriter.Transfer(loftShape, STEPControl_AsIs);
                    stepWriter.Write(filename.c_str());
                }

                if (faceID_ComponentIDMap.IsBound(conefaceID)) {
                    Standard_Integer componentId = faceID_ComponentIDMap.Find(conefaceID);
                    if (!componentLoftsMap.IsBound(componentId)) {
                        componentLoftsMap.Bind(componentId, NCollection_List<TopoDS_Shape>());
                    }
                    componentLoftsMap(componentId).Append(loftShape);
                    //std::cout << "放样体添加到组件 " << componentId << "\n";
                }

                processedFaces.insert(conefaceID);
                //std::cout << "标记锥形面 " << conefaceID << " 为已处理\n";
            }
            catch (...) {
                std::cerr << "警告: 放样操作失败，跳过\n";
            }
        }
    }

    // 融合放样体到原始组件
    //std::cout << "\n=== 融合放样体到原始组件 ===\n";
    for (NCollection_DataMap<Standard_Integer, NCollection_List<TopoDS_Shape>>::Iterator it(componentLoftsMap);
        it.More(); it.Next()) {
        Standard_Integer componentId = it.Key();
        const TopoDS_Shape& targetComponent = ID_Component.Find(componentId);
        STEPControl_Writer p;

        // 1. 缝合曲面（解决轻微间隙导致的非封闭问题）
        BRepBuilderAPI_Sewing sewer;
        sewer.Add(targetComponent);
        sewer.Perform();
        TopoDS_Shape sewnShape = sewer.SewedShape();

        // 2. 用实体模式导出缝合后的模型
        p.Transfer(sewnShape, STEPControl_ManifoldSolidBrep);
        p.Write("pre_fuse_sewn.step");

        const NCollection_List<TopoDS_Shape>& loftShapes = it.Value();

        //std::cout << "处理组件 " << componentId << "，有 " << loftShapes.Size() << " 个放样体\n";

        if (loftShapes.IsEmpty()) {
            // std::cout << "组件 " << componentId << " 没有放样体，跳过\n";
            continue;
        }

        auto FixShape = [](const TopoDS_Shape& shape) -> TopoDS_Shape {
            ShapeFix_Shape fixer(shape);
            fixer.Perform();
            return fixer.Shape();
            };

        // 合并所有放样体
        //std::cout << "合并放样体...\n";
        TopoDS_Shape combinedLoft;
        if (!loftShapes.IsEmpty()) {
            combinedLoft = loftShapes.First();
            //std::cout << "初始放样体: " << combinedLoft.HashCode(INT_MAX) << "\n";

            int fusionCount = 0;
            for (NCollection_List<TopoDS_Shape>::Iterator loftIt(loftShapes); loftIt.More(); loftIt.Next()) {
                TopoDS_Shape shapeToFuse = FixShape(loftIt.Value());
                if (loftIt.Value().IsSame(combinedLoft)) {
                    //std::cout << "放样体 " << loftIt.Value().HashCode(INT_MAX)
                        //<< " 与当前合并体相同，跳过\n";

                    /*
                    // 保存当前融合结果到STEP文件
                    std::string stepFilename = std::string(filePath) +
                        "fusion_step_" + std::to_string(componentId) +
                        "_" + std::to_string(fusionCount) + ".step";

                    std::cout << "保存中间融合结果到: " << stepFilename << "\n";
                    STEPControl_Writer stepWriter;
                    stepWriter.Transfer(combinedLoft, STEPControl_AsIs);
                    if (stepWriter.Write(stepFilename.c_str()) != IFSelect_RetDone) {
                        std::cerr << "警告: 中间STEP文件保存失败\n";
                    }*/

                    continue;
                }

                //std::cout << "融合放样体 " << loftIt.Value().HashCode(INT_MAX)
                    //<< " 到 " << combinedLoft.HashCode(INT_MAX) << "\n";
                BRepAlgoAPI_Fuse fuser(combinedLoft, loftIt.Value());
                if (fuser.IsDone()) {
                    combinedLoft = fuser.Shape();
                    fusionCount++;
                    //std::cout << "融合成功 (" << fusionCount << ")\n";

                    /*
                    // 保存当前融合结果到STEP文件
                    std::string stepFilename = std::string(filePath) +
                        "fusion_step_" + std::to_string(componentId) +
                        "_" + std::to_string(fusionCount) + ".step";

                    std::cout << "保存中间融合结果到: " << stepFilename << "\n";
                    STEPControl_Writer stepWriter;
                    stepWriter.Transfer(combinedLoft, STEPControl_AsIs);
                    if (stepWriter.Write(stepFilename.c_str()) != IFSelect_RetDone) {
                        std::cerr << "警告: 中间STEP文件保存失败\n";
                    }
                    */

                }
                else {
                    //std::cerr << "警告: 融合操作失败\n";

                    // 将两个输入形状保存为一个复合形状
                    TopoDS_Compound failedCompound;
                    BRep_Builder builder;
                    builder.MakeCompound(failedCompound);
                    builder.Add(failedCompound, combinedLoft);
                    builder.Add(failedCompound, loftIt.Value());

                    /*
                   // 保存失败的输入形状以供调试
                   std::string failFilename = std::string(filePath) +
                       "fusion_failed_" + std::to_string(componentId) +
                       "_" + std::to_string(fusionCount) + ".step";

                   STEPControl_Writer failWriter;
                   failWriter.Transfer(failedCompound, STEPControl_AsIs);
                   if (failWriter.Write(failFilename.c_str()) != IFSelect_RetDone) {
                       std::cerr << "警告: 失败案例保存失败\n";
                   }
                   */
                }
            }
            //std::cout << "完成合并，共执行 " << fusionCount << " 次融合\n";
            SaveShapeToBRep(combinedLoft, "combined_lofts_component", componentId); // 保存合并后的放样体
        }

        STEPControl_Writer preFuseWriter;
        preFuseWriter.Transfer(targetComponent, STEPControl_ManifoldSolidBrep);
        preFuseWriter.Write("pre_fuse_component.step"); // 检查此文件是否有曲面

        ShapeFix_Shape fixer(targetComponent);
        fixer.SetPrecision(1e-6); // 设置修复精度
        fixer.Perform(); // 执行修复（包括面缝合、边对齐等）
        TopoDS_Shape fixedComponent = fixer.Shape();
        // 用修复后的模型导出STEP
        preFuseWriter.Transfer(fixedComponent, STEPControl_ManifoldSolidBrep);
        preFuseWriter.Write("pre_fuse_component1.step");

        SaveShapeToBRep(targetComponent, "qqq", 0);
        // 将合并后的放样体与原始组件融合
        //std::cout << "将合并放样体与组件融合...\n";
        TopoDS_Shape fusedShape;
        {

            BRepAlgoAPI_Fuse finalFuser(targetComponent, combinedLoft);
            /*
            std::string stepFilename = std::string(filePath) +
                "finalFuser_" + std::to_string(componentId) + ".step";

            //std::cout << "保存最终融合结果到: " << stepFilename << "\n";
            STEPControl_Writer stepWriter;
            stepWriter.Transfer(finalFuser, STEPControl_AsIs);
            if (stepWriter.Write(stepFilename.c_str()) != IFSelect_RetDone) {
                std::cerr << "警告: 最终STEP文件保存失败\n";
            }*/

            if (finalFuser.IsDone()) {
                fusedShape = finalFuser.Shape();
                componentReplacementMap.Bind(targetComponent, fusedShape);
                //std::cout << "组件 " << componentId << " 融合成功\n";
                SaveShapeToBRep(fusedShape, "fused_component", componentId); // 保存融合后的模型
            }
            else {
                //std::cerr << "警告: 组件 " << componentId << " 融合失败\n";
            }
        }
    }

    // 更新原始模型
    //std::cout << "\n=== 更新原始模型 ===\n";
    if (!componentReplacementMap.IsEmpty()) {
        //std::cout << "替换 " << componentReplacementMap.Size() << " 个组件\n";
        BRepTools_ReShape reshapper;
        for (NCollection_DataMap<TopoDS_Shape, TopoDS_Shape>::Iterator it(componentReplacementMap);
            it.More(); it.Next()) {
            reshapper.Replace(it.Key(), it.Value());
            //std::cout << "替换组件 " << it.Key().HashCode(INT_MAX) << "\n";
        }
        originModel = reshapper.Apply(originModel);
        //std::cout << "原始模型更新完成\n";
    }
    else {
        //std::cout << "没有组件需要替换\n";
    }

    // 输出最终模型
    //std::cout << "\n=== 输出最终模型 ===\n";
    std::string fusedFilename = std::string(filePath) + "fused_model.step";
    //std::cout << "导出STEP文件: " << fusedFilename << "\n";
    STEPControl_Writer writer;
    writer.Transfer(originModel, STEPControl_AsIs);
    if (writer.Write(fusedFilename.c_str()) != IFSelect_RetDone) {
        //std::cerr << "错误: 导出STEP文件失败\n";
    }
    else {
        //std::cout << "模型成功导出到: " << fusedFilename << "\n";
    }

    std::cout << "\n=== 处理完成 ===\n";
    std::cout << "共处理 " << processedFaces.size() << " 个面\n";
    std::cout << "平面处理: " << planarFaces.size() << " 个\n";
    std::cout << "锥形面处理: " << conicalFaces.size() << " 个\n";
}

// 参考ComputeEdgeSweepEx1，尝试加入形状命名管理的支持
void PerformAllFacesEx4(
    Handle(TDocStd_Document)& doc,  
    const std::vector<Standard_Integer>& faceIDs,
    std::vector<ResultAngle>& resultFaces,
    const NCollection_DataMap<Standard_Integer, ResultPair>& resultsParallel,
    const NCollection_DataMap<Standard_Integer, TopoDS_Face>& ID_FaceMap,
    const NCollection_DataMap<Standard_Integer, TopoDS_Face>& ID_coneFaceMap,
    const NCollection_DataMap<Standard_Integer, Standard_Integer>& faceID_ComponentIDMap,
    const NCollection_DataMap<Standard_Integer, TopoDS_Shape>& ID_Component,
    TopoDS_Shape& originModel,
    const char* filePath,
    bool isSeparate)
{
    // 输入验证：新增doc的空值检查（参考ComputeEdgeSweepEx1）
    std::cout << "\n=== 开始处理 ===\n";
    std::cout << "共有 " << faceIDs.size() << " 个面需要处理\n";
    std::cout << "ID_FaceMap 包含 " << ID_FaceMap.Size() << " 个面\n";

    if (doc.IsNull()) {
        std::cerr << "错误: 文档对象（doc）为空，无法进行形状命名管理\n";
        return;
    }
    if (faceIDs.empty() || ID_FaceMap.IsEmpty()) {
        std::cerr << "错误: 输入数据无效 - ";
        if (faceIDs.empty()) std::cerr << "faceIDs为空 ";
        if (ID_FaceMap.IsEmpty()) std::cerr << "ID_FaceMap为空";
        std::cerr << std::endl;
        return;
    }

    // 新增：获取形状工具（参考ComputeEdgeSweepEx1），用于查找形状对应的标签
    Handle(XCAFDoc_ShapeTool) shapeTool = XCAFDoc_DocumentTool::ShapeTool(doc->Main());
    TDF_Label rootLabel = shapeTool->BaseLabel();  // 根标签，用于默认场景

    // 记录每个面参与的所有配对（无修改）
    std::unordered_map<Standard_Integer, std::vector<const ResultAngle*>> faceToAllPairs;
    for (const ResultAngle& angleData : resultFaces) {
        faceToAllPairs[angleData.face1ID].push_back(&angleData);
        faceToAllPairs[angleData.face2ID].push_back(&angleData);
    }
    std::cout << "已建立面配对关系\n";

    // 计算放样体体积的函数（无修改）
    auto ComputeLoftVolume = [](const TopoDS_Shape& loftShape) -> double {
        try {
            GProp_GProps volumeProps;
            BRepGProp::VolumeProperties(loftShape, volumeProps);
            double vol = std::abs(volumeProps.Mass());
            std::cout << "[体积计算] 放样体体积: " << vol << std::endl;
            return vol;
        }
        catch (...) {
            std::cerr << "放样错误\n";
            return 0.0;
        }
        };

    // 计算边长的函数（无修改）
    auto CalculateEdgeLength = [](const TopoDS_Edge& edge) -> double {
        try {
            Standard_Real first, last;
            Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);
            if (curve.IsNull()) {
                std::cerr << "[边长计算] 警告: 曲线为空\n";
                return 0.0;
            }

            GProp_GProps lengthProps;
            BRepGProp::LinearProperties(edge, lengthProps);
            double len = lengthProps.Mass();
            std::cout << "[边长计算] 边长度: " << len << std::endl;
            return len;
        }
        catch (...) {
            std::cerr << "[边长计算] 错误: 计算边长失败\n";
            return 0.0;
        }
        };

    // 检查并调整线框方向的函数（外部实现，无修改）
    auto CheckAndAlignWireDirection = [](const TopoDS_Wire& wire1, TopoDS_Wire& wire2) -> bool {
        std::cout << "[方向检查] 开始检查线框方向\n";
        return Standard_True;
        };

    // 分类平面和锥形面（无修改）
    std::vector<Standard_Integer> planarFaces, conicalFaces;
    for (const auto& faceID : faceIDs) {
        if (!ID_FaceMap.IsBound(faceID)) {
            std::cerr << "警告: 面 " << faceID << " 不在缓存中\n";
            continue;
        }

        const TopoDS_Face& face = ID_FaceMap.Find(faceID);
        TopLoc_Location loc;
        Handle(Geom_Surface) surface = BRep_Tool::Surface(face, loc);

        if (surface->DynamicType() == STANDARD_TYPE(Geom_Plane)) {
            planarFaces.push_back(faceID);
        }
        else if (surface->DynamicType() == STANDARD_TYPE(Geom_ConicalSurface)) {
            conicalFaces.push_back(faceID);
        }
    }

    std::cout << "共处理 " << planarFaces.size() << " 个平面, "
        << conicalFaces.size() << " 个锥形面\n";

    if (planarFaces.empty() && conicalFaces.empty()) {
        std::cerr << "警告: 没有面需要处理\n";
        return;
    }

    // 计算模型边界框（无修改）
    Bnd_Box modelBBox;
    BRepBndLib::Add(originModel, modelBBox);
    double expansionFactor = sqrt(modelBBox.SquareExtent()) * 1.0;
    if (expansionFactor < Precision::Confusion()) {
        expansionFactor = 100.0;
    }

    NCollection_DataMap<TopoDS_Shape, TopoDS_Shape> componentReplacementMap;
    NCollection_DataMap<Standard_Integer, NCollection_List<TopoDS_Shape>> componentLoftsMap;
    std::unordered_set<Standard_Integer> processedFaces;

    // -------------------------- 平面处理部分 --------------------------
    const size_t PLANAR_BATCH_SIZE = 50;
    std::cout << "\n=== 开始处理平面 ===\n";
    std::cout << "批处理大小: " << PLANAR_BATCH_SIZE << "\n";
    std::cout << "总平面数: " << planarFaces.size() << "\n";

    for (size_t batchStart = 0; batchStart < planarFaces.size(); batchStart += PLANAR_BATCH_SIZE) {
        size_t batchEnd = std::min(batchStart + PLANAR_BATCH_SIZE, planarFaces.size());
        std::cout << "\n处理批处理: " << batchStart << " 到 " << (batchEnd - 1) << "\n";

        for (size_t i = batchStart; i < batchEnd; ++i) {
            Standard_Integer faceID = planarFaces[i];
            std::cout << "\n处理面 " << faceID << " (" << (i + 1) << "/" << planarFaces.size() << ")\n";

            if (processedFaces.find(faceID) != processedFaces.end()) {
                std::cout << "面 " << faceID << " 已处理，跳过\n";
                continue;
            }

            bool isParallelCase = resultsParallel.IsBound(faceID);
            Standard_Integer pairedFaceID = -1;

            if (isParallelCase) {
                // 平行面处理逻辑
                std::cout << "处理平行面情况\n";
                const ResultPair& pair = resultsParallel.Find(faceID);
                pairedFaceID = (pair.face1ID == faceID) ? pair.face2ID : pair.face1ID;
                std::cout << "配对面ID: " << pairedFaceID << "\n";

                if (!ID_FaceMap.IsBound(pairedFaceID)) {
                    std::cerr << "警告: 配对面ID " << pairedFaceID << " 未找到，跳过\n";
                    continue;
                }

                if (processedFaces.find(pairedFaceID) != processedFaces.end()) {
                    std::cout << "配对面 " << pairedFaceID << " 已处理，跳过\n";
                    continue;
                }

                const TopoDS_Face& face1 = ID_FaceMap.Find(faceID);
                const TopoDS_Face& face2 = ID_FaceMap.Find(pairedFaceID);

                // 修复线框
                std::cout << "修复线框...\n";
                TopoDS_Wire wire1, wire2;
                {
                    TopoDS_Wire outerWire = BRepTools::OuterWire(face1);
                    ShapeFix_Wire fixer;
                    fixer.Load(outerWire);
                    fixer.Perform();
                    wire1 = fixer.Wire();
                    std::cout << "面 " << faceID << " 线框修复完成\n";
                }
                {
                    TopoDS_Wire outerWire = BRepTools::OuterWire(face2);
                    ShapeFix_Wire fixer;
                    fixer.Load(outerWire);
                    fixer.Perform();
                    wire2 = fixer.Wire();
                    std::cout << "面 " << pairedFaceID << " 线框修复完成\n";
                }

                // 生成放样体
                std::cout << "生成放样体...\n";
                TopoDS_Shape loftShape;
                try {
                    BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
                    loftGenerator.AddWire(wire1);
                    loftGenerator.AddWire(wire2);
                    loftGenerator.SetMaxDegree(5);
                    loftGenerator.SetParType(Approx_ChordLength);
                    loftGenerator.CheckCompatibility(Standard_True);
                    loftGenerator.Build();

                    if (!loftGenerator.IsDone()) {
                        throw Standard_Failure("放样失败");
                    }
                    loftShape = loftGenerator.Shape();
                    std::cout << "放样体生成成功\n";
                    double vol = ComputeLoftVolume(loftShape);
                    std::cout << "放样体体积: " << vol << "\n";
                }
                catch (...) {
                    std::cerr << "警告: 平行面放样操作失败，跳过\n";
                    continue;
                }

                // 单独保存放样体（命名不变）
                if (isSeparate) {
                    std::string stepFilename = std::string(filePath) +
                        "solid_" + std::to_string(faceID) + ".step";
                    std::cout << "导出STEP文件: " << stepFilename << "\n";
                    STEPControl_Writer stepWriter;
                    stepWriter.Transfer(loftShape, STEPControl_AsIs);
                    stepWriter.Write(stepFilename.c_str());
                }

                // 确定目标组件ID并添加放样体
                Standard_Integer targetComponentId = -1;
                if (faceID_ComponentIDMap.IsBound(faceID)) {
                    targetComponentId = faceID_ComponentIDMap.Find(faceID);
                }
                else if (faceID_ComponentIDMap.IsBound(pairedFaceID)) {
                    targetComponentId = faceID_ComponentIDMap.Find(pairedFaceID);
                }

                if (targetComponentId != -1) {
                    std::cout << "目标组件ID: " << targetComponentId << "\n";
                    if (!componentLoftsMap.IsBound(targetComponentId)) {
                        componentLoftsMap.Bind(targetComponentId, NCollection_List<TopoDS_Shape>());
                    }
                    componentLoftsMap(targetComponentId).Append(loftShape);
                    std::cout << "放样体添加到组件 " << targetComponentId << "\n";
                }

                processedFaces.insert(faceID);
                processedFaces.insert(pairedFaceID);
            }
            else {
                // 非平行面处理
                std::cout << "处理非平行面情况\n";
                auto it = faceToAllPairs.find(faceID);
                if (it == faceToAllPairs.end()) {
                    std::cerr << "警告: 面 " << faceID << " 没有相邻配对\n";
                    continue;
                }

                const std::vector<const ResultAngle*>& angleDatas = it->second;
                std::vector<std::pair<TopoDS_Shape, Standard_Integer>> allLofts;

                for (const ResultAngle* angleData : angleDatas) {
                    Standard_Integer adjacentFaceID = (angleData->face1ID == faceID) ?
                        angleData->face2ID : angleData->face1ID;
                    std::cout << "\n处理相邻面 " << adjacentFaceID << "\n";

                    if (processedFaces.find(adjacentFaceID) != processedFaces.end()) {
                        std::cout << "相邻面 " << adjacentFaceID << " 已处理，跳过\n";
                        continue;
                    }

                    if (!ID_FaceMap.IsBound(adjacentFaceID)) {
                        std::cerr << "警告: 面ID " << adjacentFaceID << " 未找到，跳过\n";
                        continue;
                    }

                    const TopoDS_Face& targetFace = ID_FaceMap.Find(faceID);
                    const TopoDS_Face& adjacentFace = ID_FaceMap.Find(adjacentFaceID);

                    // 查找共同边
                    std::cout << "查找共同边...\n";
                    TopoDS_Edge commonEdge;
                    {
                        TopTools_IndexedMapOfShape targetEdges, adjacentEdges;
                        TopExp::MapShapes(targetFace, TopAbs_EDGE, targetEdges);
                        TopExp::MapShapes(adjacentFace, TopAbs_EDGE, adjacentEdges);

                        for (int i = 1; i <= targetEdges.Size(); i++) {
                            if (adjacentEdges.Contains(targetEdges(i))) {
                                commonEdge = TopoDS::Edge(targetEdges(i));
                                break;
                            }
                        }
                    }

                    if (commonEdge.IsNull()) {
                        std::cerr << "警告: 面 " << faceID << " 和 " << adjacentFaceID << " 没有共同边，跳过\n";
                        continue;
                    }
                    std::cout << "找到共同边\n";

                    // 查找对面边
                    std::cout << "查找对面边...\n";
                    TopoDS_Edge oppositeEdge;
                    {
                        TopExp_Explorer vertexExp(commonEdge, TopAbs_VERTEX);
                        TopoDS_Vertex vertex1 = TopoDS::Vertex(vertexExp.Current());
                        vertexExp.Next();
                        TopoDS_Vertex vertex2 = TopoDS::Vertex(vertexExp.Current());

                        TopExp_Explorer edgeExp(targetFace, TopAbs_EDGE);
                        for (; edgeExp.More(); edgeExp.Next()) {
                            const TopoDS_Edge& currentEdge = TopoDS::Edge(edgeExp.Current());
                            if (currentEdge.IsSame(commonEdge)) continue;

                            bool isConnected = false;
                            TopExp_Explorer currentEdgeVertexExp(currentEdge, TopAbs_VERTEX);
                            for (; currentEdgeVertexExp.More(); currentEdgeVertexExp.Next()) {
                                const TopoDS_Vertex& currentVertex = TopoDS::Vertex(currentEdgeVertexExp.Current());
                                if (currentVertex.IsSame(vertex1) || currentVertex.IsSame(vertex2)) {
                                    isConnected = true;
                                    break;
                                }
                            }

                            if (!isConnected) {
                                oppositeEdge = currentEdge;
                                break;
                            }
                        }
                    }

                    if (oppositeEdge.IsNull()) {
                        std::cerr << "警告: 无法为面 " << faceID << " 找到对面边，跳过\n";
                        continue;
                    }
                    std::cout << "找到对面边\n";

                    // 查找投影面
                    std::cout << "查找投影面...\n";
                    TopoDS_Face projectionFace;
                    if (faceID_ComponentIDMap.IsBound(faceID)) {
                        Standard_Integer componentID = faceID_ComponentIDMap.Find(faceID);
                        const TopoDS_Shape& component = ID_Component.Find(componentID);

                        TopTools_IndexedMapOfShape componentFaces;
                        TopExp::MapShapes(component, TopAbs_FACE, componentFaces);

                        for (int i = 1; i <= componentFaces.Size(); i++) {
                            const TopoDS_Face& candidateFace = TopoDS::Face(componentFaces(i));
                            if (candidateFace.IsSame(targetFace)) continue;

                            TopTools_IndexedMapOfShape candidateEdges;
                            TopExp::MapShapes(candidateFace, TopAbs_EDGE, candidateEdges);

                            for (int j = 1; j <= candidateEdges.Size(); j++) {
                                if (candidateEdges(j).IsSame(oppositeEdge)) {
                                    projectionFace = candidateFace;
                                    break;
                                }
                            }
                            if (!projectionFace.IsNull()) break;
                        }
                    }

                    if (projectionFace.IsNull()) {
                        std::cerr << "警告: 无法为面 " << faceID << " 找到投影面，跳过\n";
                        continue;
                    }
                    std::cout << "找到投影面\n";

                    // 修复目标线框
                    std::cout << "修复目标线框...\n";
                    TopoDS_Wire targetWire;
                    {
                        TopoDS_Wire outerWire = BRepTools::OuterWire(targetFace);
                        ShapeFix_Wire targetFixer;
                        targetFixer.Load(outerWire);
                        targetFixer.FixConnected();
                        targetFixer.Perform();
                        targetWire = targetFixer.Wire();
                    }

                    Handle(Geom_Plane) projPlane = Handle(Geom_Plane)::DownCast(BRep_Tool::Surface(projectionFace));
                    if (projPlane.IsNull()) {
                        std::cerr << "警告: 投影面不是平面，跳过\n";
                        continue;
                    }
                    std::cout << "投影面验证为平面\n";

                    // 创建大平面
                    std::cout << "创建大平面...\n";
                    BRepBuilderAPI_MakeFace largePlane;
                    {
                        gp_Pln planeGeometry = projPlane->Pln();
                        gp_Pnt center = planeGeometry.Location();
                        gp_Pnt corner1 = center.Translated(gp_Vec(-expansionFactor, -expansionFactor, 0));
                        gp_Pnt corner2 = center.Translated(gp_Vec(expansionFactor, expansionFactor, 0));
                        largePlane = BRepBuilderAPI_MakeFace(planeGeometry, corner1.X(), corner2.X(), corner1.Y(), corner2.Y());
                        std::cout << "大平面创建完成\n";
                    }

                    // 生成投影线框
                    std::cout << "生成投影线框...\n";
                    TopoDS_Wire projectedWire;
                    try {
                        BRepProj_Projection projector(targetWire, largePlane.Face(),
                            projPlane->Axis().Direction().Reversed());

                        BRepBuilderAPI_MakeWire wireMaker;
                        for (; projector.More(); projector.Next()) {
                            wireMaker.Add(projector.Current());
                        }
                        projectedWire = wireMaker.Wire();

                        ShapeFix_Wire projFixer;
                        projFixer.Load(projectedWire);
                        projFixer.FixConnected();
                        projFixer.Perform();
                        projectedWire = projFixer.Wire();
                        std::cout << "投影线框生成完成\n";

                        if (!CheckAndAlignWireDirection(targetWire, projectedWire)) {
                            std::cerr << "警告: 无法校正线框方向，跳过\n";
                            continue;
                        }
                    }
                    catch (...) {
                        std::cerr << "警告: 投影线框生成失败，跳过\n";
                        continue;
                    }

                    // 生成放样体
                    std::cout << "尝试生成放样体...\n";
                    try {
                        TopoDS_Shape loftShape;
                        {
                            BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
                            loftGenerator.AddWire(targetWire);
                            loftGenerator.AddWire(projectedWire);
                            loftGenerator.SetMaxDegree(5);
                            loftGenerator.SetParType(Approx_ChordLength);
                            loftGenerator.CheckCompatibility(Standard_True);
                            loftGenerator.Build();

                            if (!loftGenerator.IsDone()) {
                                throw Standard_Failure("放样失败");
                            }
                            loftShape = loftGenerator.Shape();
                            std::cout << "放样体生成成功\n";
                        }

                        double currentVolume = ComputeLoftVolume(loftShape);
                        std::cout << "放样体体积: " << currentVolume << "\n";
                        std::cout << "面 " << faceID << " 和 " << adjacentFaceID
                            << " 之间的放样体体积: " << currentVolume << "\n";

                        // 记录所有放样体
                        allLofts.emplace_back(loftShape, adjacentFaceID);
                        std::cout << "放样体添加到候选列表\n";
                    }
                    catch (...) {
                        std::cerr << "警告: 放样操作失败，跳过\n";
                    }
                }

                // 比较所有放样体体积并决定最终保存格式
                if (!allLofts.empty()) {
                    std::cout << "\n=== 放样体比较 ===\n";

                    // 计算所有放样体的体积
                    std::vector<std::pair<TopoDS_Shape, double>> loftVolumes;
                    for (auto& loftInfo : allLofts) {
                        double vol = ComputeLoftVolume(loftInfo.first);
                        loftVolumes.emplace_back(loftInfo.first, vol);
                    }

                    // 找出最大体积
                    auto maxLoftV = std::max_element(loftVolumes.begin(), loftVolumes.end(),
                        [](const auto& a, const auto& b) {
                            return a.second < b.second;
                        });

                    double maxVolume = maxLoftV->second;

                    // 输出比较结果
                    std::cout << "\n=== 面 " << faceID << " 的体积比较 ===\n";
                    for (size_t i = 0; i < loftVolumes.size(); ++i) {
                        std::cout << "相邻面 " << allLofts[i].second
                            << " - 体积: " << loftVolumes[i].second
                            << (loftVolumes[i].second == maxVolume ? " (最大)" : "") << "\n";
                    }

                    // 输出最终选择
                    auto maxLoftIt = std::max_element(allLofts.begin(), allLofts.end(),
                        [&ComputeLoftVolume](const auto& a, const auto& b) {
                            return ComputeLoftVolume(a.first) < ComputeLoftVolume(b.first);
                        });

                    std::cout << "\n选择面 " << maxLoftIt->second
                        << " 的放样体 (最大体积: " << maxVolume << ")\n";

                    // 保存最佳放样体为STEP（命名不变）
                    if (isSeparate) {
                        std::string stepFilename = std::string(filePath) +
                            "solid_" + std::to_string(faceID) + ".step";
                        std::cout << "导出最佳放样体STEP文件: " << stepFilename << "\n";
                        STEPControl_Writer stepWriter;
                        stepWriter.Transfer(maxLoftIt->first, STEPControl_AsIs);
                        stepWriter.Write(stepFilename.c_str());
                    }

                    // 将最佳放样体加入组件
                    if (faceID_ComponentIDMap.IsBound(faceID)) {
                        Standard_Integer targetComponentId = faceID_ComponentIDMap.Find(faceID);
                        if (!componentLoftsMap.IsBound(targetComponentId)) {
                            componentLoftsMap.Bind(targetComponentId, NCollection_List<TopoDS_Shape>());
                        }
                        componentLoftsMap(targetComponentId).Append(maxLoftIt->first);
                        std::cout << "最佳放样体添加到组件 " << targetComponentId << "\n";
                    }

                    // 标记面为已处理
                    processedFaces.insert(faceID);
                    processedFaces.insert(maxLoftIt->second);
                    std::cout << "标记面 " << faceID << " 和 " << maxLoftIt->second << " 为已处理\n";
                }
                else {
                    std::cerr << "警告: 面 " << faceID << " 处理失败\n";
                }
            }
        }
    }

    // -------------------------- 锥形面处理部分 --------------------------
    const size_t CONICAL_BATCH_SIZE = 30;
    std::cout << "\n=== 开始处理锥形面 ===\n";
    std::cout << "总锥形面数: " << conicalFaces.size() << "\n";

    for (size_t batchStart = 0; batchStart < conicalFaces.size(); batchStart += CONICAL_BATCH_SIZE) {
        size_t batchEnd = std::min(batchStart + CONICAL_BATCH_SIZE, conicalFaces.size());

        for (size_t i = batchStart; i < batchEnd; ++i) {
            Standard_Integer conefaceID = conicalFaces[i];

            if (processedFaces.find(conefaceID) != processedFaces.end()) {
                continue;
            }

            if (!ID_coneFaceMap.IsBound(conefaceID)) {
                continue;
            }

            const TopoDS_Face& coneFace = ID_coneFaceMap.Find(conefaceID);
            Handle(Geom_Surface) surface = BRep_Tool::Surface(coneFace);

            if (!surface->IsKind(STANDARD_TYPE(Geom_ConicalSurface))) {
                continue;
            }

            Handle(Geom_ConicalSurface) coneSurface = Handle(Geom_ConicalSurface)::DownCast(surface);
            gp_Dir axisDir = coneSurface->Axis().Direction();

            // 查找弧边
            std::vector<TopoDS_Edge> arcEdges;
            {
                TopExp_Explorer edgeExplorer(coneFace, TopAbs_EDGE);
                while (edgeExplorer.More()) {
                    const TopoDS_Edge& edge = TopoDS::Edge(edgeExplorer.Current());
                    Standard_Real first, last;
                    Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);
                    if (!curve.IsNull() && curve->IsKind(STANDARD_TYPE(Geom_Circle))) {
                        arcEdges.push_back(edge);
                    }
                    edgeExplorer.Next();
                }
            }

            if (arcEdges.empty()) {
                continue;
            }

            // 修复目标线框
            TopoDS_Wire targetWire;
            {
                TopoDS_Wire outerWire = BRepTools::OuterWire(coneFace);
                ShapeFix_Wire wireFixer;
                wireFixer.Load(outerWire);
                wireFixer.Perform();
                targetWire = wireFixer.Wire();
            }

            // 确定投影平面
            Handle(Geom_Plane) projPlane;
            if (arcEdges.size() == 2) {
                double len1 = CalculateEdgeLength(arcEdges[0]);
                double len2 = CalculateEdgeLength(arcEdges[1]);
                TopoDS_Edge shortArc = (len1 < len2) ? arcEdges[0] : arcEdges[1];

                Standard_Real arcFirst, arcLast;
                Handle(Geom_Curve) shortArcCurve = BRep_Tool::Curve(shortArc, arcFirst, arcLast);
                Handle(Geom_Circle) shortArcCircle = Handle(Geom_Circle)::DownCast(shortArcCurve);
                if (!shortArcCircle.IsNull()) {
                    projPlane = new Geom_Plane(shortArcCircle->Position());
                }
            }
            else if (arcEdges.size() == 1) {
                projPlane = new Geom_Plane(coneSurface->Apex(), axisDir.Reversed());
            }

            if (projPlane.IsNull()) {
                continue;
            }

            // 创建大平面
            BRepBuilderAPI_MakeFace largePlane;
            {
                gp_Pln planeGeometry = projPlane->Pln();
                gp_Pnt center = planeGeometry.Location();
                double actualExpansion = (arcEdges.size() == 1) ? expansionFactor * 1.5 : expansionFactor;
                gp_Pnt corner1 = center.Translated(gp_Vec(-actualExpansion, -actualExpansion, 0));
                gp_Pnt corner2 = center.Translated(gp_Vec(actualExpansion, actualExpansion, 0));
                largePlane = BRepBuilderAPI_MakeFace(planeGeometry, corner1.X(), corner2.X(), corner1.Y(), corner2.Y());
            }

            // 生成投影线框
            TopoDS_Wire projectedWire;
            try {
                gp_Dir projDir = (arcEdges.size() == 1) ?
                    axisDir.Reversed() :
                    projPlane->Axis().Direction().Reversed();

                {
                    BRepProj_Projection projector(targetWire, largePlane.Face(), projDir);
                    BRepBuilderAPI_MakeWire wireMaker;
                    for (; projector.More(); projector.Next()) {
                        wireMaker.Add(projector.Current());
                    }
                    projectedWire = wireMaker.Wire();
                }

                {
                    ShapeFix_Wire projFixer;
                    projFixer.Load(projectedWire);
                    projFixer.FixConnected();
                    projFixer.Perform();
                    projectedWire = projFixer.Wire();
                }

                if (!CheckAndAlignWireDirection(targetWire, projectedWire)) {
                    continue;
                }
            }
            catch (...) {
                continue;
            }

            // 生成放样体
            try {
                TopoDS_Shape loftShape;
                {
                    BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
                    loftGenerator.AddWire(targetWire);
                    loftGenerator.AddWire(projectedWire);

                    if (arcEdges.size() == 1) {
                        loftGenerator.SetMaxDegree(3);
                    }
                    else {
                        loftGenerator.SetMaxDegree(5);
                    }
                    loftGenerator.SetParType(Approx_ChordLength);

                    loftGenerator.Build();
                    if (!loftGenerator.IsDone()) {
                        throw Standard_Failure("放样失败");
                    }
                    loftShape = loftGenerator.Shape();
                }

                // 单独保存放样体（命名不变）
                if (isSeparate) {
                    std::string filename = std::string(filePath) +
                        "solid_" + std::to_string(conefaceID) + ".step";
                    STEPControl_Writer stepWriter;
                    stepWriter.Transfer(loftShape, STEPControl_AsIs);
                    stepWriter.Write(filename.c_str());
                }

                if (faceID_ComponentIDMap.IsBound(conefaceID)) {
                    Standard_Integer componentId = faceID_ComponentIDMap.Find(conefaceID);
                    if (!componentLoftsMap.IsBound(componentId)) {
                        componentLoftsMap.Bind(componentId, NCollection_List<TopoDS_Shape>());
                    }
                    componentLoftsMap(componentId).Append(loftShape);
                }

                processedFaces.insert(conefaceID);
            }
            catch (...) {
                std::cerr << "警告: 放样操作失败，跳过\n";
            }
        }
    }

    // 融合放样体到原始组件并保留命名
    for (NCollection_DataMap<Standard_Integer, NCollection_List<TopoDS_Shape>>::Iterator it(componentLoftsMap);
        it.More(); it.Next()) {
        Standard_Integer componentId = it.Key();
        const TopoDS_Shape& targetComponent = ID_Component.Find(componentId);
        const NCollection_List<TopoDS_Shape>& loftShapes = it.Value();

        if (loftShapes.IsEmpty()) {
            continue;
        }

        // 合并所有放样体
        TopoDS_Shape combinedLoft;
        if (!loftShapes.IsEmpty()) {
            combinedLoft = loftShapes.First();
            int fusionCount = 0;

            for (NCollection_List<TopoDS_Shape>::Iterator loftIt(loftShapes); loftIt.More(); loftIt.Next()) {
                if (loftIt.Value().IsSame(combinedLoft)) {
                    continue;
                }

                BRepAlgoAPI_Fuse fuser(combinedLoft, loftIt.Value());
                if (fuser.IsDone()) {
                    combinedLoft = fuser.Shape();
                    fusionCount++;
                }
                else {
                    std::cerr << "警告: 融合操作失败\n";
                }
            }
        }

        // 将合并后的放样体与原始组件融合
        BRepAlgoAPI_Fuse finalFuser(targetComponent, combinedLoft);
        if (finalFuser.IsDone()) {
            TopoDS_Shape finalFusedShape = finalFuser.Shape();

            // 关键：获取原组件名称并赋值给新组件
            TDF_Label originalLabel;
            if (shapeTool->FindShape(targetComponent, originalLabel) && !originalLabel.IsNull()) {
                // 查找原组件的名称属性
                Handle(TDataStd_Name) originalNameAttr;
                if (originalLabel.FindAttribute(TDataStd_Name::GetID(), originalNameAttr)) {
                    // 获取原始名称
                    TCollection_ExtendedString originalName = originalNameAttr->Get();

                    // 将新组件添加到文档并设置名称
                    TDF_Label newLabel = shapeTool->AddShape(finalFusedShape);
                    TDataStd_Name::Set(newLabel, originalName); // 这里是静态方法，正确用法

                    // 转换为UTF8 C字符串
                    Standard_PCharacter cStr; // 声明字符指针
                    originalName.ToUTF8CString(cStr); // 传入指针引用接收结果

                    std::cout << "组件 " << componentId << " 保留原始名称: " << cStr << "\n";
                }
            }

            componentReplacementMap.Bind(targetComponent, finalFusedShape);
        }
        else {
            std::cerr << "警告: 组件 " << componentId << " 融合失败\n";
        }
    }

    // 更新原始模型
    if (!componentReplacementMap.IsEmpty()) {
        BRepTools_ReShape reshapper;
        for (NCollection_DataMap<TopoDS_Shape, TopoDS_Shape>::Iterator it(componentReplacementMap);
            it.More(); it.Next()) {
            reshapper.Replace(it.Key(), it.Value());
        }
        originModel = reshapper.Apply(originModel);
    }

    // 输出最终模型
    std::string fusedFilename = std::string(filePath) + "fused_model.step";
    STEPControl_Writer writer;
    writer.Transfer(originModel, STEPControl_AsIs);
    if (writer.Write(fusedFilename.c_str()) != IFSelect_RetDone) {
        std::cerr << "错误: 导出STEP文件失败\n";
    }
    else {
        std::cout << "模型成功导出到: " << fusedFilename << "\n";
    }

    std::cout << "\n=== 处理完成 ===\n";
    std::cout << "共处理 " << processedFaces.size() << " 个面\n";
    std::cout << "平面处理: " << planarFaces.size() << " 个\n";
    std::cout << "锥形面处理: " << conicalFaces.size() << " 个\n";
}

// 新增：面朝向检测核心函数（返回错误面数量，打印详细日志）
int CheckFaceOrientation(const TopoDS_Shape& shape, const std::string& stageDesc, bool printNormal = false) {
    int errorCount = 0;
    int totalFaces = 0; // 新增：手动统计总面数
    std::cout << "\n=== Face Orientation Check (" << stageDesc << ") ===\n";

    TopExp_Explorer faceExp(shape, TopAbs_FACE);
    for (; faceExp.More(); faceExp.Next()) {
        totalFaces++; // Increment count for each face traversed
        const TopoDS_Face& face = TopoDS::Face(faceExp.Current());
        Standard_Integer faceHash = face.HashCode(INT_MAX);

        if (face.Orientation() == TopAbs_REVERSED) {
            //std::cerr << "Error: Face (Hash: " << faceHash << ") has abnormal orientation (inward)\n";
            errorCount++;
            continue;
        }

        if (printNormal) {
            Handle(Geom_Surface) surf = BRep_Tool::Surface(face);
            gp_Pnt faceCenter;
            try {
                Standard_Real uMin, uMax, vMin, vMax;
                BRepTools::UVBounds(face, uMin, uMax, vMin, vMax);
                Standard_Real uMid = (uMin + uMax) / 2.0;
                Standard_Real vMid = (vMin + vMax) / 2.0;
                faceCenter = surf->Value(uMid, vMid);

                GeomLProp_SLProps props(surf, uMid, vMid, 1, Precision::Confusion());
                if (props.IsNormalDefined()) {
                    gp_Dir normal = props.Normal();
                    //std::cout << "Face (Hash: " << faceHash << ") normal direction: ("
                        //<< normal.X() << ", " << normal.Y() << ", " << normal.Z() << ")\n";
                }
            }
            catch (...) {
                //std::cerr << "Warning: Failed to calculate normal for face (Hash: " << faceHash << "), skipping enhanced check\n";
            }
        }
    }

    if (errorCount == 0) {
        std::cout << "Check completed: No face orientation errors found (Total faces checked: " << totalFaces << ")\n";
    }
    else {
        std::cerr << "Check completed: Found " << errorCount << " face orientation errors (Total faces checked: " << totalFaces << ")\n";
    }
    return errorCount;
}

// 新增：可选的面朝向修复函数（若检测到错误，可自动修正）
TopoDS_Shape FixFaceOrientation(const TopoDS_Shape& shape) {
	std::cout << "excute FixFaceOrientation...\n";
    TopoDS_Shape fixedShape = shape;
    // 递归修正所有子面的朝向
    TopExp_Explorer faceExp(fixedShape, TopAbs_FACE);
    for (; faceExp.More(); faceExp.Next()) {
        TopoDS_Face& face = const_cast<TopoDS_Face&>(TopoDS::Face(faceExp.Current()));
        if (face.Orientation() == TopAbs_REVERSED) {
            face.Reverse(); // 反转朝内的面
            std::cout << "修复：面（哈希值: " << face.HashCode(INT_MAX) << "）已反转朝向\n";
        }
    }
    return fixedShape;
}

// 尝试增加面翻转修复
void PerformAllFacesEx5(
    const std::vector<Standard_Integer>& faceIDs,
    std::vector<ResultAngle>& resultFaces,
    const NCollection_DataMap<Standard_Integer, ResultPair>& resultsParallel,
    const NCollection_DataMap<Standard_Integer, TopoDS_Face>& ID_FaceMap,
    const NCollection_DataMap<Standard_Integer, TopoDS_Face>& ID_coneFaceMap,
    const NCollection_DataMap<Standard_Integer, Standard_Integer>& faceID_ComponentIDMap,
    const NCollection_DataMap<Standard_Integer, TopoDS_Shape>& ID_Component,
    TopoDS_Shape& originModel,
    const char* filePath,
    bool isSeparate)
{
    // 输入验证（原逻辑保留）
    std::cout << "\n=== 开始处理 ===\n";
    std::cout << "共有 " << faceIDs.size() << " 个面需要处理\n";
    std::cout << "ID_FaceMap 包含 " << ID_FaceMap.Size() << " 个面\n";

    if (faceIDs.empty() || ID_FaceMap.IsEmpty()) {
        std::cerr << "错误: 输入数据无效 - ";
        if (faceIDs.empty()) std::cerr << "faceIDs为空 ";
        if (ID_FaceMap.IsEmpty()) std::cerr << "ID_FaceMap为空";
        std::cerr << std::endl;
        return;
    }

    // 记录每个面参与的所有配对（原逻辑保留）
    std::unordered_map<Standard_Integer, std::vector<const ResultAngle*>> faceToAllPairs;
    for (const ResultAngle& angleData : resultFaces) {
        faceToAllPairs[angleData.face1ID].push_back(&angleData);
        faceToAllPairs[angleData.face2ID].push_back(&angleData);
    }
    std::cout << "已建立面配对关系\n";

    // 计算放样体体积的函数（原逻辑保留）
    auto ComputeLoftVolume = [](const TopoDS_Shape& loftShape) -> double {
        try {
            GProp_GProps volumeProps;
            BRepGProp::VolumeProperties(loftShape, volumeProps);
            double vol = std::abs(volumeProps.Mass());
            std::cout << "[体积计算] 放样体体积: " << vol << std::endl;
            return vol;
        }
        catch (...) {
            std::cerr << "放样错误\n";
            return 0.0;
        }
        };

    // 计算边长的函数（原逻辑保留）
    auto CalculateEdgeLength = [](const TopoDS_Edge& edge) -> double {
        try {
            Standard_Real first, last;
            Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);
            if (curve.IsNull()) {
                std::cerr << "[边长计算] 警告: 曲线为空\n";
                return 0.0;
            }

            GProp_GProps lengthProps;
            BRepGProp::LinearProperties(edge, lengthProps);
            double len = lengthProps.Mass();
            std::cout << "[边长计算] 边长度: " << len << std::endl;
            return len;
        }
        catch (...) {
            std::cerr << "[边长计算] 错误: 计算边长失败\n";
            return 0.0;
        }
        };

    // 分类平面和锥形面（原逻辑保留）
    std::vector<Standard_Integer> planarFaces, conicalFaces;
    for (const auto& faceID : faceIDs) {
        if (!ID_FaceMap.IsBound(faceID)) {
            std::cerr << "警告: 面 " << faceID << " 不在缓存中\n";
            continue;
        }

        const TopoDS_Face& face = ID_FaceMap.Find(faceID);
        TopLoc_Location loc;
        Handle(Geom_Surface) surface = BRep_Tool::Surface(face, loc);

        if (surface->DynamicType() == STANDARD_TYPE(Geom_Plane)) {
            planarFaces.push_back(faceID);
        }
        else if (surface->DynamicType() == STANDARD_TYPE(Geom_ConicalSurface)) {
            conicalFaces.push_back(faceID);
        }
    }

    std::cout << "共处理 " << planarFaces.size() << " 个平面, "
        << conicalFaces.size() << " 个锥形面\n";

    if (planarFaces.empty() && conicalFaces.empty()) {
        std::cerr << "警告: 没有面需要处理\n";
        return;
    }

    // 计算模型边界框（原逻辑保留）
    Bnd_Box modelBBox;
    BRepBndLib::Add(originModel, modelBBox);
    double expansionFactor = sqrt(modelBBox.SquareExtent()) * 1.0;
    if (expansionFactor < Precision::Confusion()) {
        expansionFactor = 100.0;
    }

    // 数据结构初始化（原逻辑保留）
    NCollection_DataMap<TopoDS_Shape, TopoDS_Shape> componentReplacementMap;
    NCollection_DataMap<Standard_Integer, NCollection_List<TopoDS_Shape>> componentLoftsMap;
    std::unordered_set<Standard_Integer> processedFaces;

    // --------------------------
    // 平面处理部分（原逻辑保留，新增放样体朝向检测）
    // --------------------------
    const size_t PLANAR_BATCH_SIZE = 50;
    std::cout << "\n=== 开始处理平面 ===\n";
    std::cout << "批处理大小: " << PLANAR_BATCH_SIZE << "\n";
    std::cout << "总平面数: " << planarFaces.size() << "\n";

    for (size_t batchStart = 0; batchStart < planarFaces.size(); batchStart += PLANAR_BATCH_SIZE) {
        size_t batchEnd = std::min(batchStart + PLANAR_BATCH_SIZE, planarFaces.size());
        std::cout << "\n处理批处理: " << batchStart << " 到 " << (batchEnd - 1) << "\n";

        for (size_t i = batchStart; i < batchEnd; ++i) {
            Standard_Integer faceID = planarFaces[i];
            std::cout << "\n处理面 " << faceID << " (" << (i + 1) << "/" << planarFaces.size() << ")\n";

            if (processedFaces.find(faceID) != processedFaces.end()) {
                std::cout << "面 " << faceID << " 已处理，跳过\n";
                continue;
            }

            bool isParallelCase = resultsParallel.IsBound(faceID);
            Standard_Integer pairedFaceID = -1;

            if (isParallelCase) {
                // 平行面处理逻辑（原逻辑保留）
                std::cout << "处理平行面情况\n";
                const ResultPair& pair = resultsParallel.Find(faceID);
                pairedFaceID = (pair.face1ID == faceID) ? pair.face2ID : pair.face1ID;
                std::cout << "配对面ID: " << pairedFaceID << "\n";

                if (!ID_FaceMap.IsBound(pairedFaceID)) {
                    std::cerr << "警告: 配对面ID " << pairedFaceID << " 未找到，跳过\n";
                    continue;
                }

                if (processedFaces.find(pairedFaceID) != processedFaces.end()) {
                    std::cout << "配对面 " << pairedFaceID << " 已处理，跳过\n";
                    continue;
                }

                const TopoDS_Face& face1 = ID_FaceMap.Find(faceID);
                const TopoDS_Face& face2 = ID_FaceMap.Find(pairedFaceID);

                // 修复线框（原逻辑保留）
                std::cout << "修复线框...\n";
                TopoDS_Wire wire1, wire2;
                {
                    TopoDS_Wire outerWire = BRepTools::OuterWire(face1);
                    ShapeFix_Wire fixer;
                    fixer.Load(outerWire);
                    fixer.Perform();
                    wire1 = fixer.Wire();
                    std::cout << "面 " << faceID << " 线框修复完成\n";
                }
                {
                    TopoDS_Wire outerWire = BRepTools::OuterWire(face2);
                    ShapeFix_Wire fixer;
                    fixer.Load(outerWire);
                    fixer.Perform();
                    wire2 = fixer.Wire();
                    std::cout << "面 " << pairedFaceID << " 线框修复完成\n";
                }

                // 生成放样体（原逻辑保留）
                std::cout << "生成放样体...\n";
                TopoDS_Shape loftShape;
                try {
                    BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
                    loftGenerator.AddWire(wire1);
                    loftGenerator.AddWire(wire2);
                    loftGenerator.SetMaxDegree(5);
                    loftGenerator.SetParType(Approx_ChordLength);
                    loftGenerator.CheckCompatibility(Standard_True);
                    loftGenerator.Build();

                    if (!loftGenerator.IsDone()) {
                        throw Standard_Failure("放样失败");
                    }
                    loftShape = loftGenerator.Shape();
                    std::cout << "放样体生成成功\n";
                    double vol = ComputeLoftVolume(loftShape);
                    std::cout << "放样体体积: " << vol << "\n";

                    // --------------------------
                    // 新增1：放样体生成后检测面朝向错误
                    // --------------------------
                    std::string stage = "Plane layout body (face ID: " + std::to_string(faceID) + ")";
                    int loftErrCount = CheckFaceOrientation(loftShape, stage);
                    // （可选）若需要自动修复，取消注释下方代码
                     if (loftErrCount > 0) {
                         loftShape = FixFaceOrientation(loftShape);
                         CheckFaceOrientation(loftShape, stage + "-After repair"); // 验证修复结果
                     }

                }
                catch (...) {
                    std::cerr << "警告: 平行面放样操作失败，跳过\n";
                    continue;
                }

                // 单独保存放样体（原逻辑保留）
                if (isSeparate) {
                    std::string stepFilename = std::string(filePath) +
                        "solid_" + std::to_string(faceID) + ".step";
                    std::cout << "导出STEP文件: " << stepFilename << "\n";
                    STEPControl_Writer stepWriter;
                    stepWriter.Transfer(loftShape, STEPControl_AsIs);
                    stepWriter.Write(stepFilename.c_str());
                }

                // 确定目标组件ID并添加放样体（原逻辑保留）
                Standard_Integer targetComponentId = -1;
                if (faceID_ComponentIDMap.IsBound(faceID)) {
                    targetComponentId = faceID_ComponentIDMap.Find(faceID);
                }
                else if (faceID_ComponentIDMap.IsBound(pairedFaceID)) {
                    targetComponentId = faceID_ComponentIDMap.Find(pairedFaceID);
                }

                if (targetComponentId != -1) {
                    std::cout << "目标组件ID: " << targetComponentId << "\n";
                    if (!componentLoftsMap.IsBound(targetComponentId)) {
                        componentLoftsMap.Bind(targetComponentId, NCollection_List<TopoDS_Shape>());
                    }
                    componentLoftsMap(targetComponentId).Append(loftShape);
                    std::cout << "放样体添加到组件 " << targetComponentId << "\n";
                }

                processedFaces.insert(faceID);
                processedFaces.insert(pairedFaceID);
            }
            else {
                // 非平行面处理逻辑（原逻辑保留）
                std::cout << "处理非平行面情况\n";
                auto it = faceToAllPairs.find(faceID);
                if (it == faceToAllPairs.end()) {
                    std::cerr << "警告: 面 " << faceID << " 没有相邻配对\n";
                    continue;
                }

                const std::vector<const ResultAngle*>& angleDatas = it->second;
                std::vector<std::pair<TopoDS_Shape, Standard_Integer>> allLofts;

                for (const ResultAngle* angleData : angleDatas) {
                    Standard_Integer adjacentFaceID = (angleData->face1ID == faceID) ?
                        angleData->face2ID : angleData->face1ID;
                    std::cout << "\n处理相邻面 " << adjacentFaceID << "\n";

                    if (processedFaces.find(adjacentFaceID) != processedFaces.end()) {
                        std::cout << "相邻面 " << adjacentFaceID << " 已处理，跳过\n";
                        continue;
                    }

                    if (!ID_FaceMap.IsBound(adjacentFaceID)) {
                        std::cerr << "警告: 面ID " << adjacentFaceID << " 未找到，跳过\n";
                        continue;
                    }

                    const TopoDS_Face& targetFace = ID_FaceMap.Find(faceID);
                    const TopoDS_Face& adjacentFace = ID_FaceMap.Find(adjacentFaceID);

                    // 查找共同边（原逻辑保留）
                    std::cout << "查找共同边...\n";
                    TopoDS_Edge commonEdge;
                    {
                        TopTools_IndexedMapOfShape targetEdges, adjacentEdges;
                        TopExp::MapShapes(targetFace, TopAbs_EDGE, targetEdges);
                        TopExp::MapShapes(adjacentFace, TopAbs_EDGE, adjacentEdges);

                        for (int i = 1; i <= targetEdges.Size(); i++) {
                            if (adjacentEdges.Contains(targetEdges(i))) {
                                commonEdge = TopoDS::Edge(targetEdges(i));
                                break;
                            }
                        }
                    }

                    if (commonEdge.IsNull()) {
                        std::cerr << "警告: 面 " << faceID << " 和 " << adjacentFaceID << " 没有共同边，跳过\n";
                        continue;
                    }
                    std::cout << "找到共同边\n";

                    // 查找对面边（原逻辑保留）
                    std::cout << "查找对面边...\n";
                    TopoDS_Edge oppositeEdge;
                    {
                        TopExp_Explorer vertexExp(commonEdge, TopAbs_VERTEX);
                        TopoDS_Vertex vertex1 = TopoDS::Vertex(vertexExp.Current());
                        vertexExp.Next();
                        TopoDS_Vertex vertex2 = TopoDS::Vertex(vertexExp.Current());

                        TopExp_Explorer edgeExp(targetFace, TopAbs_EDGE);
                        for (; edgeExp.More(); edgeExp.Next()) {
                            const TopoDS_Edge& currentEdge = TopoDS::Edge(edgeExp.Current());
                            if (currentEdge.IsSame(commonEdge)) continue;

                            bool isConnected = false;
                            TopExp_Explorer currentEdgeVertexExp(currentEdge, TopAbs_VERTEX);
                            for (; currentEdgeVertexExp.More(); currentEdgeVertexExp.Next()) {
                                const TopoDS_Vertex& currentVertex = TopoDS::Vertex(currentEdgeVertexExp.Current());
                                if (currentVertex.IsSame(vertex1) || currentVertex.IsSame(vertex2)) {
                                    isConnected = true;
                                    break;
                                }
                            }

                            if (!isConnected) {
                                oppositeEdge = currentEdge;
                                break;
                            }
                        }
                    }

                    if (oppositeEdge.IsNull()) {
                        std::cerr << "警告: 无法为面 " << faceID << " 找到对面边，跳过\n";
                        continue;
                    }
                    std::cout << "找到对面边\n";

                    // 查找投影面（原逻辑保留）
                    std::cout << "查找投影面...\n";
                    TopoDS_Face projectionFace;
                    if (faceID_ComponentIDMap.IsBound(faceID)) {
                        Standard_Integer componentID = faceID_ComponentIDMap.Find(faceID);
                        const TopoDS_Shape& component = ID_Component.Find(componentID);

                        TopTools_IndexedMapOfShape componentFaces;
                        TopExp::MapShapes(component, TopAbs_FACE, componentFaces);

                        for (int i = 1; i <= componentFaces.Size(); i++) {
                            const TopoDS_Face& candidateFace = TopoDS::Face(componentFaces(i));
                            if (candidateFace.IsSame(targetFace)) continue;

                            TopTools_IndexedMapOfShape candidateEdges;
                            TopExp::MapShapes(candidateFace, TopAbs_EDGE, candidateEdges);

                            for (int j = 1; j <= candidateEdges.Size(); j++) {
                                if (candidateEdges(j).IsSame(oppositeEdge)) {
                                    projectionFace = candidateFace;
                                    break;
                                }
                            }
                            if (!projectionFace.IsNull()) break;
                        }
                    }

                    if (projectionFace.IsNull()) {
                        std::cerr << "警告: 无法为面 " << faceID << " 找到投影面，跳过\n";
                        continue;
                    }
                    std::cout << "找到投影面\n";

                    // 修复目标线框（原逻辑保留）
                    std::cout << "修复目标线框...\n";
                    TopoDS_Wire targetWire;
                    {
                        TopoDS_Wire outerWire = BRepTools::OuterWire(targetFace);
                        ShapeFix_Wire targetFixer;
                        targetFixer.Load(outerWire);
                        targetFixer.FixConnected();
                        targetFixer.Perform();
                        targetWire = targetFixer.Wire();
                    }

                    Handle(Geom_Plane) projPlane = Handle(Geom_Plane)::DownCast(BRep_Tool::Surface(projectionFace));
                    if (projPlane.IsNull()) {
                        std::cerr << "警告: 投影面不是平面，跳过\n";
                        continue;
                    }
                    std::cout << "投影面验证为平面\n";

                    // 创建大平面（原逻辑保留）
                    std::cout << "创建大平面...\n";
                    BRepBuilderAPI_MakeFace largePlane;
                    {
                        gp_Pln planeGeometry = projPlane->Pln();
                        gp_Pnt center = planeGeometry.Location();
                        gp_Pnt corner1 = center.Translated(gp_Vec(-expansionFactor, -expansionFactor, 0));
                        gp_Pnt corner2 = center.Translated(gp_Vec(expansionFactor, expansionFactor, 0));
                        largePlane = BRepBuilderAPI_MakeFace(planeGeometry, corner1.X(), corner2.X(), corner1.Y(), corner2.Y());
                        std::cout << "大平面创建完成\n";
                    }

                    // 生成投影线框（原逻辑保留）
                    std::cout << "生成投影线框...\n";
                    TopoDS_Wire projectedWire;
                    try {
                        BRepProj_Projection projector(targetWire, largePlane.Face(),
                            projPlane->Axis().Direction().Reversed());

                        BRepBuilderAPI_MakeWire wireMaker;
                        for (; projector.More(); projector.Next()) {
                            wireMaker.Add(projector.Current());
                        }
                        projectedWire = wireMaker.Wire();

                        ShapeFix_Wire projFixer;
                        projFixer.Load(projectedWire);
                        projFixer.FixConnected();
                        projFixer.Perform();
                        projectedWire = projFixer.Wire();
                        std::cout << "投影线框生成完成\n";

                        if (!CheckAndAlignWireDirection(targetWire, projectedWire)) {
                            std::cerr << "警告: 无法校正线框方向，跳过\n";
                            continue;
                        }
                    }
                    catch (...) {
                        std::cerr << "警告: 投影线框生成失败，跳过\n";
                        continue;
                    }

                    // 生成放样体（原逻辑保留）
                    std::cout << "尝试生成放样体...\n";
                    try {
                        TopoDS_Shape loftShape;
                        {
                            BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
                            loftGenerator.AddWire(targetWire);
                            loftGenerator.AddWire(projectedWire);
                            loftGenerator.SetMaxDegree(5);
                            loftGenerator.SetParType(Approx_ChordLength);
                            loftGenerator.CheckCompatibility(Standard_True);
                            loftGenerator.Build();

                            if (!loftGenerator.IsDone()) {
                                throw Standard_Failure("放样失败");
                            }
                            loftShape = loftGenerator.Shape();
                            std::cout << "放样体生成成功\n";
                        }

                        double currentVolume = ComputeLoftVolume(loftShape);
                        std::cout << "放样体体积: " << currentVolume << "\n";
                        std::cout << "面 " << faceID << " 和 " << adjacentFaceID
                            << " 之间的放样体体积: " << currentVolume << "\n";

                        // --------------------------
                        // 新增2：非平行面放样体生成后检测面朝向错误
                        // --------------------------
                        std::string stage = "Non parallel plane layout body (face ID:" + std::to_string(faceID) + "-Adjacent face ID: " + std::to_string(adjacentFaceID) + ")";
                        int loftErrCount = CheckFaceOrientation(loftShape, stage);
                        // （可选）自动修复
                         if (loftErrCount > 0) {
                             loftShape = FixFaceOrientation(loftShape);
                             CheckFaceOrientation(loftShape, stage + "-After repair");
                         }

                        // 记录所有放样体（原逻辑保留）
                        allLofts.emplace_back(loftShape, adjacentFaceID);
                        std::cout << "放样体添加到候选列表\n";
                    }
                    catch (...) {
                        std::cerr << "警告: 放样操作失败，跳过\n";
                    }
                }

                // 比较所有放样体体积并选择最佳（原逻辑保留）
                if (!allLofts.empty()) {
                    std::cout << "\n=== 放样体比较 ===\n";

                    // 计算所有放样体的体积（原逻辑保留）
                    std::vector<std::pair<TopoDS_Shape, double>> loftVolumes;
                    for (auto& loftInfo : allLofts) {
                        double vol = ComputeLoftVolume(loftInfo.first);
                        loftVolumes.emplace_back(loftInfo.first, vol);
                    }

                    // 找出最大体积（原逻辑保留）
                    auto maxLoftV = std::max_element(loftVolumes.begin(), loftVolumes.end(),
                        [](const auto& a, const auto& b) {
                            return a.second < b.second;
                        });

                    double maxVolume = maxLoftV->second;

                    // 输出比较结果（原逻辑保留）
                    std::cout << "\n=== 面 " << faceID << " 的体积比较 ===\n";
                    for (size_t i = 0; i < loftVolumes.size(); ++i) {
                        std::cout << "相邻面 " << allLofts[i].second
                            << " - 体积: " << loftVolumes[i].second
                            << (loftVolumes[i].second == maxVolume ? " (最大)" : "") << "\n";
                    }

                    // 输出最终选择（原逻辑保留）
                    auto maxLoftIt = std::max_element(allLofts.begin(), allLofts.end(),
                        [&ComputeLoftVolume](const auto& a, const auto& b) {
                            return ComputeLoftVolume(a.first) < ComputeLoftVolume(b.first);
                        });

                    std::cout << "\n选择面 " << maxLoftIt->second
                        << " 的放样体 (最大体积: " << maxVolume << ")\n";

                    // 保存最佳放样体为STEP（原逻辑保留）
                    if (isSeparate) {
                        std::string stepFilename = std::string(filePath) +
                            "solid_" + std::to_string(faceID) + ".step";
                        std::cout << "导出最佳放样体STEP文件: " << stepFilename << "\n";
                        STEPControl_Writer stepWriter;
                        stepWriter.Transfer(maxLoftIt->first, STEPControl_AsIs);
                        stepWriter.Write(stepFilename.c_str());
                    }

                    // 将最佳放样体加入组件（原逻辑保留）
                    if (faceID_ComponentIDMap.IsBound(faceID)) {
                        Standard_Integer targetComponentId = faceID_ComponentIDMap.Find(faceID);
                        if (!componentLoftsMap.IsBound(targetComponentId)) {
                            componentLoftsMap.Bind(targetComponentId, NCollection_List<TopoDS_Shape>());
                        }
                        componentLoftsMap(targetComponentId).Append(maxLoftIt->first);
                        std::cout << "最佳放样体添加到组件 " << targetComponentId << "\n";
                    }

                    // 标记面为已处理（原逻辑保留）
                    processedFaces.insert(faceID);
                    processedFaces.insert(maxLoftIt->second);
                    std::cout << "标记面 " << faceID << " 和 " << maxLoftIt->second << " 为已处理\n";
                }
                else {
                    std::cerr << "警告: 面 " << faceID << " 处理失败\n";
                }
            }
        }
    }

    // --------------------------
    // 锥形面处理部分（原逻辑保留，新增放样体朝向检测）
    // --------------------------
    const size_t CONICAL_BATCH_SIZE = 30;
    std::cout << "\n=== 开始处理锥形面 ===\n";
    std::cout << "总锥形面数: " << conicalFaces.size() << "\n";

    for (size_t batchStart = 0; batchStart < conicalFaces.size(); batchStart += CONICAL_BATCH_SIZE) {
        size_t batchEnd = std::min(batchStart + CONICAL_BATCH_SIZE, conicalFaces.size());

        for (size_t i = batchStart; i < batchEnd; ++i) {
            Standard_Integer conefaceID = conicalFaces[i];

            if (processedFaces.find(conefaceID) != processedFaces.end()) {
                continue;
            }

            if (!ID_coneFaceMap.IsBound(conefaceID)) {
                continue;
            }

            const TopoDS_Face& coneFace = ID_coneFaceMap.Find(conefaceID);
            Handle(Geom_Surface) surface = BRep_Tool::Surface(coneFace);

            if (!surface->IsKind(STANDARD_TYPE(Geom_ConicalSurface))) {
                continue;
            }

            Handle(Geom_ConicalSurface) coneSurface = Handle(Geom_ConicalSurface)::DownCast(surface);
            gp_Dir axisDir = coneSurface->Axis().Direction();

            // 查找弧边（原逻辑保留）
            std::vector<TopoDS_Edge> arcEdges;
            {
                TopExp_Explorer edgeExplorer(coneFace, TopAbs_EDGE);
                while (edgeExplorer.More()) {
                    const TopoDS_Edge& edge = TopoDS::Edge(edgeExplorer.Current());
                    Standard_Real first, last;
                    Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);
                    if (!curve.IsNull() && curve->IsKind(STANDARD_TYPE(Geom_Circle))) {
                        arcEdges.push_back(edge);
                    }
                    edgeExplorer.Next();
                }
            }

            if (arcEdges.empty()) {
                continue;
            }

            // 修复目标线框（原逻辑保留）
            TopoDS_Wire targetWire;
            {
                TopoDS_Wire outerWire = BRepTools::OuterWire(coneFace);
                ShapeFix_Wire wireFixer;
                wireFixer.Load(outerWire);
                wireFixer.Perform();
                targetWire = wireFixer.Wire();
            }

            // 确定投影平面（原逻辑保留）
            Handle(Geom_Plane) projPlane;
            if (arcEdges.size() == 2) {
                double len1 = CalculateEdgeLength(arcEdges[0]);
                double len2 = CalculateEdgeLength(arcEdges[1]);
                TopoDS_Edge shortArc = (len1 < len2) ? arcEdges[0] : arcEdges[1];

                Standard_Real arcFirst, arcLast;
                Handle(Geom_Curve) shortArcCurve = BRep_Tool::Curve(shortArc, arcFirst, arcLast);
                Handle(Geom_Circle) shortArcCircle = Handle(Geom_Circle)::DownCast(shortArcCurve);
                if (!shortArcCircle.IsNull()) {
                    projPlane = new Geom_Plane(shortArcCircle->Position());
                }
            }
            else if (arcEdges.size() == 1) {
                projPlane = new Geom_Plane(coneSurface->Apex(), axisDir.Reversed());
            }

            if (projPlane.IsNull()) {
                continue;
            }

            // 创建大平面（原逻辑保留）
            BRepBuilderAPI_MakeFace largePlane;
            {
                gp_Pln planeGeometry = projPlane->Pln();
                gp_Pnt center = planeGeometry.Location();
                double actualExpansion = (arcEdges.size() == 1) ? expansionFactor * 1.5 : expansionFactor;
                gp_Pnt corner1 = center.Translated(gp_Vec(-actualExpansion, -actualExpansion, 0));
                gp_Pnt corner2 = center.Translated(gp_Vec(actualExpansion, actualExpansion, 0));
                largePlane = BRepBuilderAPI_MakeFace(planeGeometry, corner1.X(), corner2.X(), corner1.Y(), corner2.Y());
            }

            // 生成投影线框（原逻辑保留）
            TopoDS_Wire projectedWire;
            try {
                gp_Dir projDir = (arcEdges.size() == 1) ?
                    axisDir.Reversed() :
                    projPlane->Axis().Direction().Reversed();

                {
                    BRepProj_Projection projector(targetWire, largePlane.Face(), projDir);
                    BRepBuilderAPI_MakeWire wireMaker;
                    for (; projector.More(); projector.Next()) {
                        wireMaker.Add(projector.Current());
                    }
                    projectedWire = wireMaker.Wire();
                }

                {
                    ShapeFix_Wire projFixer;
                    projFixer.Load(projectedWire);
                    projFixer.FixConnected();
                    projFixer.Perform();
                    projectedWire = projFixer.Wire();
                }

                if (!CheckAndAlignWireDirection(targetWire, projectedWire)) {
                    continue;
                }
            }
            catch (...) {
                continue;
            }

            // 生成放样体（原逻辑保留）
            try {
                TopoDS_Shape loftShape;
                {
                    BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
                    loftGenerator.AddWire(targetWire);
                    loftGenerator.AddWire(projectedWire);

                    if (arcEdges.size() == 1) {
                        loftGenerator.SetMaxDegree(3);
                    }
                    else {
                        loftGenerator.SetMaxDegree(5);
                    }
                    loftGenerator.SetParType(Approx_ChordLength);

                    loftGenerator.Build();
                    if (!loftGenerator.IsDone()) {
                        throw Standard_Failure("放样失败");
                    }
                    loftShape = loftGenerator.Shape();
                }

                // --------------------------
                // 新增3：锥形面放样体生成后检测面朝向错误
                // --------------------------
                std::string stage = "Cone shaped surface layout body (surface ID: " + std::to_string(conefaceID) + ")";
                int loftErrCount = CheckFaceOrientation(loftShape, stage);
                // （可选）自动修复
                 if (loftErrCount > 0) {
                     loftShape = FixFaceOrientation(loftShape);
                     CheckFaceOrientation(loftShape, stage + "-After repair");
                 }

                // 单独保存放样体（原逻辑保留）
                if (isSeparate) {
                    std::string filename = std::string(filePath) +
                        "solid_" + std::to_string(conefaceID) + ".step";
                    STEPControl_Writer stepWriter;
                    stepWriter.Transfer(loftShape, STEPControl_AsIs);
                    stepWriter.Write(filename.c_str());
                }

                // 将放样体加入组件（原逻辑保留）
                if (faceID_ComponentIDMap.IsBound(conefaceID)) {
                    Standard_Integer componentId = faceID_ComponentIDMap.Find(conefaceID);
                    if (!componentLoftsMap.IsBound(componentId)) {
                        componentLoftsMap.Bind(componentId, NCollection_List<TopoDS_Shape>());
                    }
                    componentLoftsMap(componentId).Append(loftShape);
                }

                processedFaces.insert(conefaceID);
            }
            catch (...) {
                std::cerr << "警告: 锥形面放样操作失败，跳过\n";
            }
        }
    }

    // --------------------------
    // 融合放样体到原始组件（原逻辑保留，新增融合前/融合后检测）
    // --------------------------
    std::cout << "\n=== 融合放样体到原始组件 ===\n";
    for (NCollection_DataMap<Standard_Integer, NCollection_List<TopoDS_Shape>>::Iterator it(componentLoftsMap);
        it.More(); it.Next()) {
        Standard_Integer componentId = it.Key();
        const TopoDS_Shape& targetComponent = ID_Component.Find(componentId);
        const NCollection_List<TopoDS_Shape>& loftShapes = it.Value();

        if (loftShapes.IsEmpty()) {
            continue;
        }

        // 合并所有放样体（原逻辑保留）
        TopoDS_Shape combinedLoft;
        if (!loftShapes.IsEmpty()) {
            combinedLoft = loftShapes.First();

            int fusionCount = 0;
            for (NCollection_List<TopoDS_Shape>::Iterator loftIt(loftShapes); loftIt.More(); loftIt.Next()) {
                if (loftIt.Value().IsSame(combinedLoft)) {
                    continue;
                }

                BRepAlgoAPI_Fuse fuser(combinedLoft, loftIt.Value());
                if (fuser.IsDone()) {
                    combinedLoft = fuser.Shape();
                    fusionCount++;
                }
                else {
                    TopoDS_Compound failedCompound;
                    BRep_Builder builder;
                    builder.MakeCompound(failedCompound);
                    builder.Add(failedCompound, combinedLoft);
                    builder.Add(failedCompound, loftIt.Value());
                }
            }
        }

        // --------------------------
        // 新增4：融合前检测原始组件面朝向错误
        // --------------------------
        std::string preFuseStage = "Original component (ID: " + std::to_string(componentId) + ")-Before fusion";
        int preFuseErrCount = CheckFaceOrientation(targetComponent, preFuseStage);
        // （可选）修复原始组件
         if (preFuseErrCount > 0) {
             TopoDS_Shape fixedComponent = FixFaceOrientation(targetComponent);
             CheckFaceOrientation(fixedComponent, preFuseStage + "-After repair");
         }

        // 保存融合前组件STEP（原逻辑保留）
        STEPControl_Writer preFuseWriter;
        preFuseWriter.Transfer(targetComponent, STEPControl_AsIs);
        preFuseWriter.Write("pre_fuse_component.step");

        // 将合并后的放样体与原始组件融合（原逻辑保留）
        std::cout << "将合并放样体与组件融合...\n";
        TopoDS_Shape fusedShape;
        {
            BRepAlgoAPI_Fuse finalFuser(targetComponent, combinedLoft);
            if (finalFuser.IsDone()) {
                fusedShape = finalFuser.Shape();
                componentReplacementMap.Bind(targetComponent, fusedShape);
                std::cout << "组件 " << componentId << " 融合成功\n";

                // --------------------------
                // 新增5：融合后检测融合体面朝向错误
                // --------------------------
                std::string postFuseStage = "Component (ID: " + std::to_string(componentId) + ")-After fusion";
                int postFuseErrCount = CheckFaceOrientation(fusedShape, postFuseStage);
                // （可选）修复融合体
                 if (postFuseErrCount > 0) {
                    fusedShape = FixFaceOrientation(fusedShape);
                     CheckFaceOrientation(fusedShape, postFuseStage + "-After repair");
                     componentReplacementMap.Bind(targetComponent, fusedShape); // 更新修复后的融合体
                 }
            }
            else {
                std::cerr << "警告: 组件 " << componentId << " 融合失败\n";
                continue;
            }
        }
    }

    // 更新原始模型（原逻辑保留）
    std::cout << "\n=== 更新原始模型 ===\n";
    if (!componentReplacementMap.IsEmpty()) {
        BRepTools_ReShape reshapper;
        for (NCollection_DataMap<TopoDS_Shape, TopoDS_Shape>::Iterator it(componentReplacementMap);
            it.More(); it.Next()) {
            reshapper.Replace(it.Key(), it.Value());
        }
        originModel = reshapper.Apply(originModel);

        // --------------------------
        // 新增6：模型更新后（最终）检测面朝向错误
        // --------------------------
        int finalErrCount = CheckFaceOrientation(originModel, "Final update model");
        if (finalErrCount > 0) {
            std::cerr << "严重警告：最终模型存在 " << finalErrCount << " 个面朝向错误，可能导致STEP导出异常！\n";
        }
    }
    else {
        std::cout << "没有组件需要替换\n";
    }

    // 输出最终模型（原逻辑保留）
    std::cout << "\n=== 输出最终模型 ===\n";
    std::string fusedFilename = std::string(filePath) + "fused_model.step";
    STEPControl_Writer writer;
    writer.Transfer(originModel, STEPControl_AsIs);
    if (writer.Write(fusedFilename.c_str()) != IFSelect_RetDone) {
        std::cerr << "错误: 导出STEP文件失败\n";
    }
    else {
        std::cout << "模型成功导出到: " << fusedFilename << "\n";
    }

    std::cout << "\n=== 处理完成 ===\n";
    std::cout << "共处理 " << processedFaces.size() << " 个面\n";
    std::cout << "平面处理: " << planarFaces.size() << " 个\n";
    std::cout << "锥形面处理: " << conicalFaces.size() << " 个\n";
}


//尝试实时生成--失败
void PerformAllFacesEx4(
    const std::vector<Standard_Integer>& faceIDs,
    std::vector<ResultAngle>& resultFaces,
    const NCollection_DataMap<Standard_Integer, ResultPair>& resultsParallel,
    const NCollection_DataMap<Standard_Integer, TopoDS_Face>& ID_FaceMap,
    const NCollection_DataMap<Standard_Integer, TopoDS_Face>& ID_coneFaceMap,
    const NCollection_DataMap<Standard_Integer, Standard_Integer>& faceID_ComponentIDMap,
    const NCollection_DataMap<Standard_Integer, TopoDS_Shape>& ID_Component,
    TopoDS_Shape& originModel,
    const char* filePath,
    bool isSeparate)
{
    // 输入验证
    std::cout << "\n=== 开始处理 ===\n";
    std::cout << "共有 " << faceIDs.size() << " 个面需要处理\n";
    std::cout << "ID_FaceMap 包含 " << ID_FaceMap.Size() << " 个面\n";

    if (faceIDs.empty() || ID_FaceMap.IsEmpty()) {
        std::cerr << "错误: 输入数据无效 - ";
        if (faceIDs.empty()) std::cerr << "faceIDs为空 ";
        if (ID_FaceMap.IsEmpty()) std::cerr << "ID_FaceMap为空";
        std::cerr << std::endl;
        return;
    }

    // 记录每个面参与的所有配对
    std::unordered_map<Standard_Integer, std::vector<const ResultAngle*>> faceToAllPairs;
    for (const ResultAngle& angleData : resultFaces) {
        faceToAllPairs[angleData.face1ID].push_back(&angleData);
        faceToAllPairs[angleData.face2ID].push_back(&angleData);
    }
    std::cout << "已建立面配对关系\n";

    // 计算放样体体积的函数
    auto ComputeLoftVolume = [](const TopoDS_Shape& loftShape) -> double {
        try {
            GProp_GProps volumeProps;
            BRepGProp::VolumeProperties(loftShape, volumeProps);
            double vol = std::abs(volumeProps.Mass());
            std::cout << "[体积计算] 放样体体积: " << vol << std::endl;
            return vol;
        }
        catch (...) {
            std::cerr << "放样错误\n";
            return 0.0;
        }
        };

    // 计算边长的函数
    auto CalculateEdgeLength = [](const TopoDS_Edge& edge) -> double {
        try {
            Standard_Real first, last;
            Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);
            if (curve.IsNull()) {
                std::cerr << "[边长计算] 警告: 曲线为空\n";
                return 0.0;
            }

            GProp_GProps lengthProps;
            BRepGProp::LinearProperties(edge, lengthProps);
            double len = lengthProps.Mass();
            std::cout << "[边长计算] 边长度: " << len << std::endl;
            return len;
        }
        catch (...) {
            std::cerr << "[边长计算] 错误: 计算边长失败\n";
            return 0.0;
        }
        };

    /*已在外部实现
    // 检查并调整线框方向的函数
    auto CheckAndAlignWireDirection = [](const TopoDS_Wire& wire1, TopoDS_Wire& wire2) -> bool {
        std::cout << "[方向检查] 开始检查线框方向\n";
        // 简化的方向检查逻辑，实际应根据需要实现
        return Standard_True;
        };*/

        // 分类平面和锥形面
    std::vector<Standard_Integer> planarFaces, conicalFaces;
    //std::cout << "\n=== 面分类 ===\n";
    for (const auto& faceID : faceIDs) {
        if (!ID_FaceMap.IsBound(faceID)) {
            std::cerr << "警告: 面 " << faceID << " 不在缓存中\n";
            continue;
        }

        const TopoDS_Face& face = ID_FaceMap.Find(faceID);
        TopLoc_Location loc;
        Handle(Geom_Surface) surface = BRep_Tool::Surface(face, loc);

        if (surface->DynamicType() == STANDARD_TYPE(Geom_Plane)) {
            planarFaces.push_back(faceID);
        }
        else if (surface->DynamicType() == STANDARD_TYPE(Geom_ConicalSurface)) {
            conicalFaces.push_back(faceID);
        }
    }

    std::cout << "共处理 " << planarFaces.size() << " 个平面, "
        << conicalFaces.size() << " 个锥形面\n";

    if (planarFaces.empty() && conicalFaces.empty()) {
        std::cerr << "警告: 没有面需要处理\n";
        return;
    }

    // 计算模型边界框
    Bnd_Box modelBBox;
    BRepBndLib::Add(originModel, modelBBox);
    double expansionFactor = sqrt(modelBBox.SquareExtent()) * 1.0;
    if (expansionFactor < Precision::Confusion()) {
        expansionFactor = 100.0;
    }
    //std::cout << "\n模型边界信息:\n";
    //std::cout << "边界框对角线长度: " << sqrt(modelBBox.SquareExtent()) << "\n";
    //std::cout << "扩展因子: " << expansionFactor << std::endl;

    NCollection_DataMap<TopoDS_Shape, TopoDS_Shape> componentReplacementMap;
    NCollection_DataMap<Standard_Integer, NCollection_List<TopoDS_Shape>> componentLoftsMap;
    std::unordered_set<Standard_Integer> processedFaces;

    // 平面处理部分
    const size_t PLANAR_BATCH_SIZE = 50;
    std::cout << "\n=== 开始处理平面 ===\n";
    std::cout << "批处理大小: " << PLANAR_BATCH_SIZE << "\n";
    std::cout << "总平面数: " << planarFaces.size() << "\n";

    for (size_t batchStart = 0; batchStart < planarFaces.size(); batchStart += PLANAR_BATCH_SIZE) {
        size_t batchEnd = std::min(batchStart + PLANAR_BATCH_SIZE, planarFaces.size());
        std::cout << "\n处理批处理: " << batchStart << " 到 " << (batchEnd - 1) << "\n";

        for (size_t i = batchStart; i < batchEnd; ++i) {
            Standard_Integer faceID = planarFaces[i];
            std::cout << "\n处理面 " << faceID << " (" << (i + 1) << "/" << planarFaces.size() << ")\n";

            if (processedFaces.find(faceID) != processedFaces.end()) {
                std::cout << "面 " << faceID << " 已处理，跳过\n";
                continue;
            }

            bool isParallelCase = resultsParallel.IsBound(faceID);
            //std::cout << "平行情况: " << (isParallelCase ? "是" : "否") << "\n";
            Standard_Integer pairedFaceID = -1;

            if (isParallelCase) {
                // 平行面处理逻辑
                std::cout << "处理平行面情况\n";
                const ResultPair& pair = resultsParallel.Find(faceID);
                pairedFaceID = (pair.face1ID == faceID) ? pair.face2ID : pair.face1ID;
                std::cout << "配对面ID: " << pairedFaceID << "\n";

                if (!ID_FaceMap.IsBound(pairedFaceID)) {
                    std::cerr << "警告: 配对面ID " << pairedFaceID << " 未找到，跳过\n";
                    continue;
                }

                if (processedFaces.find(pairedFaceID) != processedFaces.end()) {
                    std::cout << "配对面 " << pairedFaceID << " 已处理，跳过\n";
                    continue;
                }

                const TopoDS_Face& face1 = ID_FaceMap.Find(faceID);
                const TopoDS_Face& face2 = ID_FaceMap.Find(pairedFaceID);

                // 修复线框
                std::cout << "修复线框...\n";
                TopoDS_Wire wire1, wire2;
                {
                    TopoDS_Wire outerWire = BRepTools::OuterWire(face1);
                    ShapeFix_Wire fixer;
                    fixer.Load(outerWire);
                    fixer.Perform();
                    wire1 = fixer.Wire();
                    std::cout << "面 " << faceID << " 线框修复完成\n";
                }
                {
                    TopoDS_Wire outerWire = BRepTools::OuterWire(face2);
                    ShapeFix_Wire fixer;
                    fixer.Load(outerWire);
                    fixer.Perform();
                    wire2 = fixer.Wire();
                    std::cout << "面 " << pairedFaceID << " 线框修复完成\n";
                }

                // 生成放样体
                std::cout << "生成放样体...\n";
                TopoDS_Shape loftShape;
                try {
                    BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
                    loftGenerator.AddWire(wire1);
                    loftGenerator.AddWire(wire2);
                    loftGenerator.SetMaxDegree(5);
                    loftGenerator.SetParType(Approx_ChordLength);
                    loftGenerator.CheckCompatibility(Standard_True);
                    loftGenerator.Build();

                    if (!loftGenerator.IsDone()) {
                        throw Standard_Failure("放样失败");
                    }
                    loftShape = loftGenerator.Shape();
                    std::cout << "放样体生成成功\n";
                    double vol = ComputeLoftVolume(loftShape);
                    std::cout << "放样体体积: " << vol << "\n";
                }
                catch (...) {
                    std::cerr << "警告: 平行面放样操作失败，跳过\n";
                    continue;
                }

                if (isSeparate) {
                    std::string stepFilename = std::string(filePath) +
                        "solid_" + std::to_string(faceID) + ".step";
                    std::cout << "导出STEP文件: " << stepFilename << "\n";
                    STEPControl_Writer stepWriter;
                    stepWriter.Transfer(loftShape, STEPControl_AsIs);
                    stepWriter.Write(stepFilename.c_str());
                }

                // 确定目标组件ID
                Standard_Integer targetComponentId = -1;
                if (faceID_ComponentIDMap.IsBound(faceID)) {
                    targetComponentId = faceID_ComponentIDMap.Find(faceID);
                }
                else if (faceID_ComponentIDMap.IsBound(pairedFaceID)) {
                    targetComponentId = faceID_ComponentIDMap.Find(pairedFaceID);
                }

                if (targetComponentId != -1) {
                    std::cout << "目标组件ID: " << targetComponentId << "\n";
                    if (!componentLoftsMap.IsBound(targetComponentId)) {
                        componentLoftsMap.Bind(targetComponentId, NCollection_List<TopoDS_Shape>());
                    }
                    componentLoftsMap(targetComponentId).Append(loftShape);
                    std::cout << "放样体添加到组件 " << targetComponentId << "\n";
                }

                processedFaces.insert(faceID);
                processedFaces.insert(pairedFaceID);
                //std::cout << "标记面 " << faceID << " 和 " << pairedFaceID << " 为已处理\n";
            }
            else {
                // 非平行面处理 - 新逻辑
                std::cout << "处理非平行面情况\n";
                auto it = faceToAllPairs.find(faceID);
                if (it == faceToAllPairs.end()) {
                    std::cerr << "警告: 面 " << faceID << " 没有相邻配对\n";
                    continue;
                }

                const std::vector<const ResultAngle*>& angleDatas = it->second;
                //std::cout << "找到 " << angleDatas.size() << " 个相邻配对\n";
                std::vector<std::pair<TopoDS_Shape, Standard_Integer>> allLofts;

                for (const ResultAngle* angleData : angleDatas) {
                    Standard_Integer adjacentFaceID = (angleData->face1ID == faceID) ?
                        angleData->face2ID : angleData->face1ID;
                    std::cout << "\n处理相邻面 " << adjacentFaceID << "\n";

                    if (processedFaces.find(adjacentFaceID) != processedFaces.end()) {
                        std::cout << "相邻面 " << adjacentFaceID << " 已处理，跳过\n";
                        continue;
                    }

                    if (!ID_FaceMap.IsBound(adjacentFaceID)) {
                        std::cerr << "警告: 面ID " << adjacentFaceID << " 未找到，跳过\n";
                        continue;
                    }

                    const TopoDS_Face& targetFace = ID_FaceMap.Find(faceID);
                    const TopoDS_Face& adjacentFace = ID_FaceMap.Find(adjacentFaceID);

                    // 查找共同边
                    std::cout << "查找共同边...\n";
                    TopoDS_Edge commonEdge;
                    {
                        TopTools_IndexedMapOfShape targetEdges, adjacentEdges;
                        TopExp::MapShapes(targetFace, TopAbs_EDGE, targetEdges);
                        TopExp::MapShapes(adjacentFace, TopAbs_EDGE, adjacentEdges);

                        for (int i = 1; i <= targetEdges.Size(); i++) {
                            if (adjacentEdges.Contains(targetEdges(i))) {
                                commonEdge = TopoDS::Edge(targetEdges(i));
                                break;
                            }
                        }
                    }

                    if (commonEdge.IsNull()) {
                        std::cerr << "警告: 面 " << faceID << " 和 " << adjacentFaceID << " 没有共同边，跳过\n";
                        continue;
                    }
                    std::cout << "找到共同边\n";

                    // 查找对面边
                    std::cout << "查找对面边...\n";
                    TopoDS_Edge oppositeEdge;
                    {
                        TopExp_Explorer vertexExp(commonEdge, TopAbs_VERTEX);
                        TopoDS_Vertex vertex1 = TopoDS::Vertex(vertexExp.Current());
                        vertexExp.Next();
                        TopoDS_Vertex vertex2 = TopoDS::Vertex(vertexExp.Current());

                        TopExp_Explorer edgeExp(targetFace, TopAbs_EDGE);
                        for (; edgeExp.More(); edgeExp.Next()) {
                            const TopoDS_Edge& currentEdge = TopoDS::Edge(edgeExp.Current());
                            if (currentEdge.IsSame(commonEdge)) continue;

                            bool isConnected = false;
                            TopExp_Explorer currentEdgeVertexExp(currentEdge, TopAbs_VERTEX);
                            for (; currentEdgeVertexExp.More(); currentEdgeVertexExp.Next()) {
                                const TopoDS_Vertex& currentVertex = TopoDS::Vertex(currentEdgeVertexExp.Current());
                                if (currentVertex.IsSame(vertex1) || currentVertex.IsSame(vertex2)) {
                                    isConnected = true;
                                    break;
                                }
                            }

                            if (!isConnected) {
                                oppositeEdge = currentEdge;
                                break;
                            }
                        }
                    }

                    if (oppositeEdge.IsNull()) {
                        std::cerr << "警告: 无法为面 " << faceID << " 找到对面边，跳过\n";
                        continue;
                    }
                    std::cout << "找到对面边\n";

                    // 查找投影面
                    std::cout << "查找投影面...\n";
                    TopoDS_Face projectionFace;
                    if (faceID_ComponentIDMap.IsBound(faceID)) {
                        Standard_Integer componentID = faceID_ComponentIDMap.Find(faceID);
                        const TopoDS_Shape& component = ID_Component.Find(componentID);

                        TopTools_IndexedMapOfShape componentFaces;
                        TopExp::MapShapes(component, TopAbs_FACE, componentFaces);

                        for (int i = 1; i <= componentFaces.Size(); i++) {
                            const TopoDS_Face& candidateFace = TopoDS::Face(componentFaces(i));
                            if (candidateFace.IsSame(targetFace)) continue;

                            TopTools_IndexedMapOfShape candidateEdges;
                            TopExp::MapShapes(candidateFace, TopAbs_EDGE, candidateEdges);
                            for (int j = 1; j <= candidateEdges.Size(); j++) {
                                if (candidateEdges(j).IsSame(oppositeEdge)) {
                                    projectionFace = candidateFace;
                                    break;
                                }
                            }
                            if (!projectionFace.IsNull()) break;
                        }
                    }

                    if (projectionFace.IsNull()) {
                        std::cerr << "警告: 无法为面 " << faceID << " 找到投影面，跳过\n";
                        continue;
                    }
                    std::cout << "找到投影面\n";

                    // 修复目标线框
                    std::cout << "修复目标线框...\n";
                    TopoDS_Wire targetWire;
                    {
                        TopoDS_Wire outerWire = BRepTools::OuterWire(targetFace);
                        ShapeFix_Wire targetFixer;
                        targetFixer.Load(outerWire);
                        targetFixer.FixConnected();
                        targetFixer.Perform();
                        targetWire = targetFixer.Wire();
                    }

                    Handle(Geom_Plane) projPlane = Handle(Geom_Plane)::DownCast(BRep_Tool::Surface(projectionFace));
                    if (projPlane.IsNull()) {
                        std::cerr << "警告: 投影面不是平面，跳过\n";
                        continue;
                    }
                    std::cout << "投影面验证为平面\n";

                    // 创建大平面
                    std::cout << "创建大平面...\n";
                    BRepBuilderAPI_MakeFace largePlane;
                    {
                        gp_Pln planeGeometry = projPlane->Pln();
                        gp_Pnt center = planeGeometry.Location();
                        gp_Pnt corner1 = center.Translated(gp_Vec(-expansionFactor, -expansionFactor, 0));
                        gp_Pnt corner2 = center.Translated(gp_Vec(expansionFactor, expansionFactor, 0));
                        largePlane = BRepBuilderAPI_MakeFace(planeGeometry, corner1.X(), corner2.X(), corner1.Y(), corner2.Y());
                        std::cout << "大平面创建完成\n";
                    }

                    // 生成投影线框
                    std::cout << "生成投影线框...\n";
                    TopoDS_Wire projectedWire;
                    try {
                        BRepProj_Projection projector(targetWire, largePlane.Face(),
                            projPlane->Axis().Direction().Reversed());

                        BRepBuilderAPI_MakeWire wireMaker;
                        for (; projector.More(); projector.Next()) {
                            wireMaker.Add(projector.Current());
                        }
                        projectedWire = wireMaker.Wire();

                        ShapeFix_Wire projFixer;
                        projFixer.Load(projectedWire);
                        projFixer.FixConnected();
                        projFixer.Perform();
                        projectedWire = projFixer.Wire();
                        std::cout << "投影线框生成完成\n";

                        if (!CheckAndAlignWireDirection(targetWire, projectedWire)) {
                            std::cerr << "警告: 无法校正线框方向，跳过\n";
                            continue;
                        }
                    }
                    catch (...) {
                        std::cerr << "警告: 投影线框生成失败，跳过\n";
                        continue;
                    }

                    // 生成放样体
                    std::cout << "尝试生成放样体...\n";
                    try {
                        TopoDS_Shape loftShape;
                        {
                            BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
                            loftGenerator.AddWire(targetWire);
                            loftGenerator.AddWire(projectedWire);
                            loftGenerator.SetMaxDegree(5);
                            loftGenerator.SetParType(Approx_ChordLength);
                            loftGenerator.CheckCompatibility(Standard_True);
                            loftGenerator.Build();

                            if (!loftGenerator.IsDone()) {
                                throw Standard_Failure("放样失败");
                            }
                            loftShape = loftGenerator.Shape();
                            std::cout << "放样体生成成功\n";
                        }

                        double currentVolume = ComputeLoftVolume(loftShape);
                        std::cout << "放样体体积: " << currentVolume << "\n";
                        std::cout << "面 " << faceID << " 和 " << adjacentFaceID
                            << " 之间的放样体体积: " << currentVolume << "\n";

                        // 记录所有放样体
                        allLofts.emplace_back(loftShape, adjacentFaceID);
                        std::cout << "放样体添加到候选列表\n";
                    }
                    catch (...) {
                        std::cerr << "警告: 放样操作失败，跳过\n";
                    }
                }

                // 比较所有放样体体积并决定最终保存格式
                if (!allLofts.empty()) {
                    std::cout << "\n=== 放样体比较 ===\n";

                    // 计算所有放样体的体积
                    std::vector<std::pair<TopoDS_Shape, double>> loftVolumes;
                    for (auto& loftInfo : allLofts) {
                        double vol = ComputeLoftVolume(loftInfo.first);
                        loftVolumes.emplace_back(loftInfo.first, vol);
                    }

                    // 找出最大体积
                    auto maxLoftV = std::max_element(loftVolumes.begin(), loftVolumes.end(),
                        [](const auto& a, const auto& b) {
                            return a.second < b.second;
                        });

                    double maxVolume = maxLoftV->second;

                    // 输出比较结果
                    std::cout << "\n=== 面 " << faceID << " 的体积比较 ===\n";
                    for (size_t i = 0; i < loftVolumes.size(); ++i) {
                        std::cout << "相邻面 " << allLofts[i].second
                            << " - 体积: " << loftVolumes[i].second
                            << (loftVolumes[i].second == maxVolume ? " (最大)" : "") << "\n";
                    }

                    // 输出最终选择
                    auto maxLoftIt = std::max_element(allLofts.begin(), allLofts.end(),
                        [&ComputeLoftVolume](const auto& a, const auto& b) {
                            return ComputeLoftVolume(a.first) < ComputeLoftVolume(b.first);
                        });

                    std::cout << "\n选择面 " << maxLoftIt->second
                        << " 的放样体 (最大体积: " << maxVolume << ")\n";

                    // 保存最佳放样体为STEP
                    if (isSeparate) {
                        std::string stepFilename = std::string(filePath) +
                            "solid_" + std::to_string(faceID) + ".step";
                        std::cout << "导出最佳放样体STEP文件: " << stepFilename << "\n";
                        STEPControl_Writer stepWriter;
                        stepWriter.Transfer(maxLoftIt->first, STEPControl_AsIs);
                        stepWriter.Write(stepFilename.c_str());
                    }

                    // 将最佳放样体加入组件
                    if (faceID_ComponentIDMap.IsBound(faceID)) {
                        Standard_Integer targetComponentId = faceID_ComponentIDMap.Find(faceID);
                        if (!componentLoftsMap.IsBound(targetComponentId)) {
                            componentLoftsMap.Bind(targetComponentId, NCollection_List<TopoDS_Shape>());
                        }
                        componentLoftsMap(targetComponentId).Append(maxLoftIt->first);
                        std::cout << "最佳放样体添加到组件 " << targetComponentId << "\n";
                    }

                    // 标记面为已处理
                    processedFaces.insert(faceID);
                    processedFaces.insert(maxLoftIt->second);
                    std::cout << "标记面 " << faceID << " 和 " << maxLoftIt->second << " 为已处理\n";
                }
                else {
                    std::cerr << "警告: 面 " << faceID << " 处理失败\n";
                }
            }
        }
    }

    // 锥形面处理部分
    const size_t CONICAL_BATCH_SIZE = 30;
    std::cout << "\n=== 开始处理锥形面 ===\n";
    std::cout << "总锥形面数: " << conicalFaces.size() << "\n";

    for (size_t batchStart = 0; batchStart < conicalFaces.size(); batchStart += CONICAL_BATCH_SIZE) {
        size_t batchEnd = std::min(batchStart + CONICAL_BATCH_SIZE, conicalFaces.size());

        for (size_t i = batchStart; i < batchEnd; ++i) {
            Standard_Integer conefaceID = conicalFaces[i];

            if (processedFaces.find(conefaceID) != processedFaces.end()) {
                continue;
            }

            if (!ID_coneFaceMap.IsBound(conefaceID)) {
                std::cerr << "警告: 锥形面ID " << conefaceID << " 未找到，跳过\n";
                continue;
            }

            const TopoDS_Face& coneFace = ID_coneFaceMap.Find(conefaceID);
            Handle(Geom_Surface) surface = BRep_Tool::Surface(coneFace);

            if (!surface->IsKind(STANDARD_TYPE(Geom_ConicalSurface))) {
                std::cerr << "警告: 面 " << conefaceID << " 不是锥形面，跳过\n";
                continue;
            }

            Handle(Geom_ConicalSurface) coneSurface = Handle(Geom_ConicalSurface)::DownCast(surface);
            gp_Dir axisDir = coneSurface->Axis().Direction();

            // 查找弧边
            std::vector<TopoDS_Edge> arcEdges;
            {
                TopExp_Explorer edgeExplorer(coneFace, TopAbs_EDGE);
                while (edgeExplorer.More()) {
                    const TopoDS_Edge& edge = TopoDS::Edge(edgeExplorer.Current());
                    Standard_Real first, last;
                    Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);
                    if (!curve.IsNull() && curve->IsKind(STANDARD_TYPE(Geom_Circle))) {
                        arcEdges.push_back(edge);
                    }
                    edgeExplorer.Next();
                }
            }

            if (arcEdges.empty()) {
                std::cerr << "警告: 锥形面 " << conefaceID << " 没有弧边，跳过\n";
                continue;
            }

            // 修复目标线框
            TopoDS_Wire targetWire;
            {
                TopoDS_Wire outerWire = BRepTools::OuterWire(coneFace);
                ShapeFix_Wire wireFixer;
                wireFixer.Load(outerWire);
                wireFixer.Perform();
                targetWire = wireFixer.Wire();
            }

            // 确定投影平面
            Handle(Geom_Plane) projPlane;
            if (arcEdges.size() == 2) {
                double len1 = CalculateEdgeLength(arcEdges[0]);
                double len2 = CalculateEdgeLength(arcEdges[1]);
                TopoDS_Edge shortArc = (len1 < len2) ? arcEdges[0] : arcEdges[1];

                Standard_Real arcFirst, arcLast;
                Handle(Geom_Curve) shortArcCurve = BRep_Tool::Curve(shortArc, arcFirst, arcLast);
                Handle(Geom_Circle) shortArcCircle = Handle(Geom_Circle)::DownCast(shortArcCurve);
                if (!shortArcCircle.IsNull()) {
                    projPlane = new Geom_Plane(shortArcCircle->Position());
                }
            }
            else if (arcEdges.size() == 1) {
                projPlane = new Geom_Plane(coneSurface->Apex(), axisDir.Reversed());
            }

            if (projPlane.IsNull()) {
                std::cerr << "错误: 无法为锥形面 " << conefaceID << " 创建投影平面\n";
                continue;
            }

            // 创建大平面
            BRepBuilderAPI_MakeFace largePlane;
            {
                gp_Pln planeGeometry = projPlane->Pln();
                gp_Pnt center = planeGeometry.Location();
                double actualExpansion = (arcEdges.size() == 1) ? expansionFactor * 1.5 : expansionFactor;
                gp_Pnt corner1 = center.Translated(gp_Vec(-actualExpansion, -actualExpansion, 0));
                gp_Pnt corner2 = center.Translated(gp_Vec(actualExpansion, actualExpansion, 0));
                largePlane = BRepBuilderAPI_MakeFace(planeGeometry, corner1.X(), corner2.X(), corner1.Y(), corner2.Y());
            }

            // 生成投影线框
            TopoDS_Wire projectedWire;
            try {
                gp_Dir projDir = (arcEdges.size() == 1) ?
                    axisDir.Reversed() :
                    projPlane->Axis().Direction().Reversed();

                {
                    BRepProj_Projection projector(targetWire, largePlane.Face(), projDir);
                    BRepBuilderAPI_MakeWire wireMaker;
                    for (; projector.More(); projector.Next()) {
                        wireMaker.Add(projector.Current());
                    }
                    projectedWire = wireMaker.Wire();
                }

                {
                    ShapeFix_Wire projFixer;
                    projFixer.Load(projectedWire);
                    projFixer.FixConnected();
                    projFixer.Perform();
                    projectedWire = projFixer.Wire();
                }

                if (!CheckAndAlignWireDirection(targetWire, projectedWire)) {
                    std::cerr << "警告: 无法对齐线框方向，跳过\n";
                    continue;
                }
            }
            catch (...) {
                std::cerr << "警告: 投影线框生成失败，跳过\n";
                continue;
            }

            // 生成放样体
            try {
                TopoDS_Shape loftShape;
                {
                    BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
                    loftGenerator.AddWire(targetWire);
                    loftGenerator.AddWire(projectedWire);

                    if (arcEdges.size() == 1) {
                        loftGenerator.SetMaxDegree(3);
                    }
                    else {
                        loftGenerator.SetMaxDegree(5);
                    }
                    loftGenerator.SetParType(Approx_ChordLength);
                    loftGenerator.Build();

                    if (!loftGenerator.IsDone()) {
                        throw Standard_Failure("放样失败");
                    }
                    loftShape = loftGenerator.Shape();
                }

                if (isSeparate) {
                    std::string filename = std::string(filePath) +
                        "solid_" + std::to_string(conefaceID) + ".step";
                    STEPControl_Writer stepWriter;
                    stepWriter.Transfer(loftShape, STEPControl_AsIs);
                    stepWriter.Write(filename.c_str());
                }

                if (faceID_ComponentIDMap.IsBound(conefaceID)) {
                    Standard_Integer componentId = faceID_ComponentIDMap.Find(conefaceID);
                    if (!componentLoftsMap.IsBound(componentId)) {
                        componentLoftsMap.Bind(componentId, NCollection_List<TopoDS_Shape>());
                    }
                    componentLoftsMap(componentId).Append(loftShape);
                }

                processedFaces.insert(conefaceID);
            }
            catch (...) {
                std::cerr << "警告: 放样操作失败，跳过\n";
            }
        }
    }

    /*
    // ========================= 核心改动：填充 faceFacepropertyMap =========================

    // 融合前遍历所有组件的放样体，填充容器
    std::cout << "\n=== 开始填充放样体面属性映射 ===\n";
    for (NCollection_DataMap<Standard_Integer, NCollection_List<TopoDS_Shape>>::Iterator compIt(componentLoftsMap); compIt.More(); compIt.Next()) {
        const NCollection_List<TopoDS_Shape>& loftShapes = compIt.Value();

        for (NCollection_List<TopoDS_Shape>::Iterator loftIt(loftShapes); loftIt.More(); loftIt.Next()) {
            const TopoDS_Shape& loftShape = loftIt.Value();

            // 遍历当前放样体的所有面（严格遵循你提供的填充方式）
            for (TopExp_Explorer faceExp(loftShape, TopAbs_FACE); faceExp.More(); faceExp.Next()) {
                const TopoDS_Face& objFace = TopoDS::Face(faceExp.Current());

                // 检查面是否已存在于映射中，存在则跳过
                FaceProperty* pFaceProp = g_modelIO.GetFaceFacepropertyMap().ChangeSeek(objFace);
                if (pFaceProp != NULL) {
                    std::cout << "面已存在于映射中，跳过（ID: " << pFaceProp->id << "）\n";
                    faceExp.Next();
                    continue;
                }

                // 初始化面属性
                FaceProperty faceProp;
                faceProp.faceObj = objFace;  // 存储面对象
                faceProp.id = gFaceId++;     // 分配唯一递增ID

                // 添加到映射
                g_modelIO.GetFaceFacepropertyMap().Add(objFace, faceProp);
                std::cout << "新增放样体面属性 - ID: " << faceProp.id << ", 面地址: " << &objFace << "\n";
            }
        }
    }
    std::cout << "===    放样体面属性映射填充完成，共记录 " << g_modelIO.GetFaceFacepropertyMap().Size() << " 个面 ===\n";
    */
    // 融合放样体到原始组件
    std::cout << "\n=== 融合放样体到原始组件 ===\n";
    for (NCollection_DataMap<Standard_Integer, NCollection_List<TopoDS_Shape>>::Iterator it(componentLoftsMap);
        it.More(); it.Next()) {
        Standard_Integer componentId = it.Key();
        const TopoDS_Shape& targetComponent = ID_Component.Find(componentId);
        const NCollection_List<TopoDS_Shape>& loftShapes = it.Value();

        std::cout << "处理组件 " << componentId << "，有 " << loftShapes.Size() << " 个放样体\n";

        if (loftShapes.IsEmpty()) {
            std::cout << "组件 " << componentId << " 没有放样体，跳过\n";
            continue;
        }

        // 合并所有放样体
        std::cout << "合并放样体...\n";
        TopoDS_Shape combinedLoft;
        if (!loftShapes.IsEmpty()) {
            combinedLoft = loftShapes.First();
            std::cout << "初始放样体: " << combinedLoft.HashCode(INT_MAX) << "\n";

            int fusionCount = 0;
            for (NCollection_List<TopoDS_Shape>::Iterator loftIt(loftShapes); loftIt.More(); loftIt.Next()) {
                if (loftIt.Value().IsSame(combinedLoft)) {
                    std::cout << "放样体 " << loftIt.Value().HashCode(INT_MAX) << " 与当前合并体相同，跳过\n";
                    continue;
                }

                std::cout << "融合放样体 " << loftIt.Value().HashCode(INT_MAX) << " 到 " << combinedLoft.HashCode(INT_MAX) << "\n";
                BRepAlgoAPI_Fuse fuser(combinedLoft, loftIt.Value());
                if (fuser.IsDone()) {
                    combinedLoft = fuser.Shape();
                    fusionCount++;
                    std::cout << "融合成功 (" << fusionCount << ")\n";
                }
                else {
                    std::cerr << "警告: 融合操作失败\n";

                    // 将两个输入形状保存为一个复合形状（用于调试）
                    TopoDS_Compound failedCompound;
                    BRep_Builder builder;
                    builder.MakeCompound(failedCompound);
                    builder.Add(failedCompound, combinedLoft);
                    builder.Add(failedCompound, loftIt.Value());

                    std::string failFilename = std::string(filePath) +
                        "fusion_failed_" + std::to_string(componentId) +
                        "_" + std::to_string(fusionCount) + ".step";

                    STEPControl_Writer failWriter;
                    failWriter.Transfer(failedCompound, STEPControl_AsIs);
                    if (failWriter.Write(failFilename.c_str()) != IFSelect_RetDone) {
                        std::cerr << "警告: 失败案例保存失败\n";
                    }
                }
            }
            std::cout << "完成合并，共执行 " << fusionCount << " 次融合\n";
        }

        // 保存融合前组件（用于调试）
        STEPControl_Writer preFuseWriter;
        preFuseWriter.Transfer(targetComponent, STEPControl_AsIs);
        preFuseWriter.Write(("pre_fuse_component_" + std::to_string(componentId) + ".step").c_str());

        // 将合并后的放样体与原始组件融合
        std::cout << "将合并放样体与组件 " << componentId << " 融合...\n";
        BRepAlgoAPI_Fuse finalFuser(targetComponent, combinedLoft);

        // 保存最终融合中间结果（用于调试）
        std::string finalFuseFilename = std::string(filePath) +
            "finalFuser_" + std::to_string(componentId) + ".step";
        STEPControl_Writer finalFuseWriter;
        finalFuseWriter.Transfer(finalFuser.Shape(), STEPControl_AsIs);
        if (finalFuseWriter.Write(finalFuseFilename.c_str()) != IFSelect_RetDone) {
            std::cerr << "警告: 最终融合中间文件保存失败\n";
        }

        if (finalFuser.IsDone()) {
            componentReplacementMap.Bind(targetComponent, finalFuser.Shape());
            std::cout << "组件 " << componentId << " 融合成功\n";
        }
        else {
            std::cerr << "警告: 组件 " << componentId << " 融合失败\n";
        }
    }

    // 更新原始模型
    std::cout << "\n=== 更新原始模型 ===\n";
    if (!componentReplacementMap.IsEmpty()) {
        std::cout << "替换 " << componentReplacementMap.Size() << " 个组件\n";
        BRepTools_ReShape reshapper;
        for (NCollection_DataMap<TopoDS_Shape, TopoDS_Shape>::Iterator it(componentReplacementMap);
            it.More(); it.Next()) {
            reshapper.Replace(it.Key(), it.Value());
            std::cout << "替换组件 " << it.Key().HashCode(INT_MAX) << "\n";
        }
        originModel = reshapper.Apply(originModel);
        std::cout << "原始模型更新完成\n";
    }
    else {
        std::cout << "没有组件需要替换\n";
    }

    // 输出最终模型
    std::cout << "\n=== 输出最终模型 ===\n";
    std::string fusedFilename = std::string(filePath) + "fused_model.step";
    std::cout << "导出STEP文件: " << fusedFilename << "\n";
    STEPControl_Writer writer;
    writer.Transfer(originModel, STEPControl_AsIs);
    if (writer.Write(fusedFilename.c_str()) != IFSelect_RetDone) {
        std::cerr << "错误: 导出STEP文件失败\n";
    }
    else {
        std::cout << "模型成功导出到: " << fusedFilename << "\n";
    }

    /*
    // 可选：输出 faceFacepropertyMap 统计信息
    std::cout << "\n=== 放样体面属性映射统计 ===\n";
    std::cout << "映射中记录的放样体面总数: " << g_modelIO.GetFaceFacepropertyMap().Size() << "\n";
    for (Standard_Integer i = 1; i <= g_modelIO.GetFaceFacepropertyMap().Size(); ++i) {
        const FaceProperty& prop = g_modelIO.GetFaceFacepropertyMap().FindFromIndex(i);
        std::cout << "索引 " << i << " - 面ID: " << prop.id << ", 面地址: " << &prop.faceObj << "\n";
    }*/

    std::cout << "\n=== 处理完成 ===\n";
    std::cout << "共处理 " << processedFaces.size() << " 个面\n";
    std::cout << "平面处理: " << planarFaces.size() << " 个\n";
    std::cout << "锥形面处理: " << conicalFaces.size() << " 个\n";
}

// 尝试保留组件名称--失败
bool IsCompoundEmpty(const TopoDS_Compound& compound) {
    TopExp_Explorer explorer(compound, TopAbs_SHAPE);
    return !explorer.More(); // 没有任何子形状则为空
}
void PerformAllFacesEx5(
    const std::vector<Standard_Integer>& faceIDs,
    std::vector<ResultAngle>& resultFaces,
    const NCollection_DataMap<Standard_Integer, ResultPair>& resultsParallel,
    const NCollection_DataMap<Standard_Integer, TopoDS_Face>& ID_FaceMap,
    const NCollection_DataMap<Standard_Integer, TopoDS_Face>& ID_coneFaceMap,
    const NCollection_DataMap<Standard_Integer, Standard_Integer>& faceID_ComponentIDMap,
    const NCollection_DataMap<Standard_Integer, TopoDS_Shape>& ID_Component,
    TopoDS_Shape& originModel,
    const char* filePath,
    bool isSeparate,
    Handle(TDocStd_Document)& doc // 外部传入文档，与 ComputeEdgeSweepEx1 一致用法
)
{
    // 1. 文档校验（完全仿照 ComputeEdgeSweepEx1：仅简单非空检查）
    if (doc.IsNull()) {
        std::cerr << "Error: The externally passed document is null!" << std::endl;
        return;
    }
    Handle(XCAFDoc_ShapeTool) shapeTool = XCAFDoc_DocumentTool::ShapeTool(doc->Main());

    // 2. 输入验证（仿照 ComputeEdgeSweepEx1：极简校验）
    if (faceIDs.empty() || ID_FaceMap.IsEmpty()) {
        std::cerr << "Error: Invalid input data (faceIDs are empty or ID_FaceMap is empty)" << std::endl;
        return;
    }

    // 3. 全局命名序号（完全仿照 ComputeEdgeSweepEx1：全局自增，简洁管理）
    static Standard_Integer loftCount = 0;
    static Standard_Integer fusedCount = 0;

    // 4. 建立面配对关系（原有核心逻辑保留，不额外封装）
    std::unordered_map<Standard_Integer, std::vector<const ResultAngle*>> faceToAllPairs;
    for (const ResultAngle& angleData : resultFaces) {
        faceToAllPairs[angleData.face1ID].push_back(&angleData);
        faceToAllPairs[angleData.face2ID].push_back(&angleData);
    }

    // 5. 工具函数（仿照 ComputeEdgeSweepEx1：内联lambda，无类封装）
    auto ComputeLoftVolume = [](const TopoDS_Shape& loftShape) -> double {
        try {
            GProp_GProps volumeProps;
            BRepGProp::VolumeProperties(loftShape, volumeProps);
            return std::abs(volumeProps.Mass());
        }
        catch (...) {
            std::cerr << "Warning: Volume calculation failed" << std::endl;
            return 0.0;
        }
        };

    auto CalculateEdgeLength = [](const TopoDS_Edge& edge) -> double {
        try {
            Standard_Real first, last;
            Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);
            if (curve.IsNull()) return 0.0;

            GProp_GProps lengthProps;
            BRepGProp::LinearProperties(edge, lengthProps);
            return lengthProps.Mass();
        }
        catch (...) {
            std::cerr << "Warning: Edge length calculation failed" << std::endl;
            return 0.0;
        }
        };

    // 6. 分类平面和锥形面（原有逻辑保留，无额外操作）
    std::vector<Standard_Integer> planarFaces, conicalFaces;
    for (const Standard_Integer& faceID : faceIDs) {
        if (!ID_FaceMap.IsBound(faceID)) {
            std::cerr << "Warning: Face ID " << faceID << " is not in ID_FaceMap, skipping" << std::endl;
            continue;
        }

        const TopoDS_Face& face = ID_FaceMap.Find(faceID);
        TopLoc_Location loc;
        Handle(Geom_Surface) surface = BRep_Tool::Surface(face, loc);

        if (surface->DynamicType() == STANDARD_TYPE(Geom_Plane)) {
            planarFaces.push_back(faceID);
        }
        else if (surface->DynamicType() == STANDARD_TYPE(Geom_ConicalSurface)) {
            conicalFaces.push_back(faceID);
        }
    }

    if (planarFaces.empty() && conicalFaces.empty()) {
        std::cerr << "Warning: No valid planar or conical faces, process terminated" << std::endl;
        return;
    }

    // 7. 计算模型边界框（原有逻辑保留，无额外扩展）
    Bnd_Box modelBBox;
    BRepBndLib::Add(originModel, modelBBox);
    double expansionFactor = sqrt(modelBBox.SquareExtent()) * 1.0;
    if (expansionFactor < Precision::Confusion()) {
        expansionFactor = 100.0;
    }

    // 8. 全局变量（仿照 ComputeEdgeSweepEx1：仅保留必要变量，无复杂映射）
    std::unordered_set<Standard_Integer> processedFaces;
    TopoDS_Compound allLoftsCompound; // 重命名：避免与局部变量冲突
    BRep_Builder compoundBuilder;
    compoundBuilder.MakeCompound(allLoftsCompound);

    // 9. 平面处理（核心逻辑保留，修复命名冲突）
    const size_t PLANAR_BATCH_SIZE = 50;
    for (size_t batchStart = 0; batchStart < planarFaces.size(); batchStart += PLANAR_BATCH_SIZE) {
        size_t batchEnd = std::min(batchStart + PLANAR_BATCH_SIZE, planarFaces.size());
        for (size_t i = batchStart; i < batchEnd; ++i) {
            Standard_Integer faceID = planarFaces[i];
            if (processedFaces.find(faceID) != processedFaces.end()) continue;

            bool isParallelCase = resultsParallel.IsBound(faceID);
            Standard_Integer pairedFaceID = -1;
            TopoDS_Shape currentLoft;

            if (isParallelCase) {
                // 平行面逻辑（核心不变，文档操作简化）
                const ResultPair& pair = resultsParallel.Find(faceID);
                pairedFaceID = (pair.face1ID == faceID) ? pair.face2ID : pair.face1ID;

                if (!ID_FaceMap.IsBound(pairedFaceID) || processedFaces.find(pairedFaceID) != processedFaces.end()) {
                    std::cerr << "Warning: Matching Face ID " << pairedFaceID << " is invalid or already processed, skipping" << std::endl;
                    continue;
                }

                const TopoDS_Face& face1 = ID_FaceMap.Find(faceID);
                const TopoDS_Face& face2 = ID_FaceMap.Find(pairedFaceID);

                // 修复线框（原有逻辑）
                TopoDS_Wire wire1, wire2;
                {
                    TopoDS_Wire outerWire = BRepTools::OuterWire(face1);
                    ShapeFix_Wire fixer;
                    fixer.Load(outerWire);
                    fixer.Perform();
                    wire1 = fixer.Wire();
                }
                {
                    TopoDS_Wire outerWire = BRepTools::OuterWire(face2);
                    ShapeFix_Wire fixer;
                    fixer.Load(outerWire);
                    fixer.Perform();
                    wire2 = fixer.Wire();
                }

                // 生成放样体（原有逻辑）
                try {
                    BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
                    loftGenerator.AddWire(wire1);
                    loftGenerator.AddWire(wire2);
                    loftGenerator.SetMaxDegree(5);
                    loftGenerator.SetParType(Approx_ChordLength);
                    loftGenerator.CheckCompatibility(Standard_True);
                    loftGenerator.Build();

                    if (!loftGenerator.IsDone()) throw Standard_Failure("Parallel plane lofting failed");
                    currentLoft = loftGenerator.Shape();
                }
                catch (...) {
                    std::cerr << "Warning: Lofting failed for face ID " << faceID << ", skipping" << std::endl;
                    continue;
                }

                // 命名逻辑（完全仿照 ComputeEdgeSweepEx1：AddShape+SetName，无复杂标签操作）
                std::string loftNameStr = "loft_parallel_" + std::to_string(loftCount++);
                TCollection_ExtendedString loftName(loftNameStr.c_str());
                TDF_Label loftLabel = shapeTool->AddShape(currentLoft, Standard_True, Standard_True); // 与 ComputeEdgeSweepEx1 一致：注册为顶层形状
                TDataStd_Name::Set(loftLabel, loftName);

                // 单独导出（仿照 ComputeEdgeSweepEx1：直接用 STEPControl_Writer 传递形状，无临时文档）
                if (isSeparate) {
                    std::string stepFilename = std::string(filePath) + loftNameStr + ".step";
                    STEPControl_Writer stepWriter;
                    stepWriter.Transfer(currentLoft, STEPControl_AsIs); // 直接传递形状，与 ComputeEdgeSweepEx1 一致
                    if (stepWriter.Write(stepFilename.c_str()) != IFSelect_RetDone) {
                        std::cerr << "Warning: Failed to export loft " << loftNameStr << std::endl;
                    }
                }

                // 汇总放样体（修复命名冲突：用 allLoftsCompound）
                compoundBuilder.Add(allLoftsCompound, currentLoft);

                processedFaces.insert(faceID);
                processedFaces.insert(pairedFaceID);
            }
            else {
                // 非平行面逻辑（核心不变，修复命名冲突：局部变量重命名为 candidateLofts）
                auto it = faceToAllPairs.find(faceID);
                if (it == faceToAllPairs.end()) {
                    std::cerr << "Warning: No adjacent pairs found for face ID " << faceID << ", skipping" << std::endl;
                    continue;
                }

                const std::vector<const ResultAngle*>& angleDatas = it->second;
                std::vector<std::pair<TopoDS_Shape, Standard_Integer>> candidateLofts; // 重命名：避免与全局 allLoftsCompound 冲突

                for (const ResultAngle* angleData : angleDatas) {
                    Standard_Integer adjacentFaceID = (angleData->face1ID == faceID) ? angleData->face2ID : angleData->face1ID;
                    if (processedFaces.find(adjacentFaceID) != processedFaces.end() || !ID_FaceMap.IsBound(adjacentFaceID)) {
                        continue;
                    }

                    const TopoDS_Face& targetFace = ID_FaceMap.Find(faceID);
                    const TopoDS_Face& adjacentFace = ID_FaceMap.Find(adjacentFaceID);

                    // 查找共同边、对面边、投影面（原有逻辑保留）
                    TopoDS_Edge commonEdge, oppositeEdge;
                    TopoDS_Face projectionFace;

                    // 查找共同边
                    {
                        TopTools_IndexedMapOfShape targetEdges, adjacentEdges;
                        TopExp::MapShapes(targetFace, TopAbs_EDGE, targetEdges);
                        TopExp::MapShapes(adjacentFace, TopAbs_EDGE, adjacentEdges);
                        for (int j = 1; j <= targetEdges.Size(); j++) {
                            if (adjacentEdges.Contains(targetEdges(j))) {
                                commonEdge = TopoDS::Edge(targetEdges(j));
                                break;
                            }
                        }
                    }
                    if (commonEdge.IsNull()) continue;

                    // 查找对面边
                    {
                        TopExp_Explorer vertexExp(commonEdge, TopAbs_VERTEX);
                        TopoDS_Vertex vertex1 = TopoDS::Vertex(vertexExp.Current());
                        vertexExp.Next();
                        TopoDS_Vertex vertex2 = TopoDS::Vertex(vertexExp.Current());

                        TopExp_Explorer edgeExp(targetFace, TopAbs_EDGE);
                        for (; edgeExp.More(); edgeExp.Next()) {
                            const TopoDS_Edge& currentEdge = TopoDS::Edge(edgeExp.Current());
                            if (currentEdge.IsSame(commonEdge)) continue;

                            bool isConnected = false;
                            TopExp_Explorer cvExp(currentEdge, TopAbs_VERTEX);
                            for (; cvExp.More(); cvExp.Next()) {
                                TopoDS_Vertex cv = TopoDS::Vertex(cvExp.Current());
                                if (cv.IsSame(vertex1) || cv.IsSame(vertex2)) {
                                    isConnected = true;
                                    break;
                                }
                            }
                            if (!isConnected) {
                                oppositeEdge = currentEdge;
                                break;
                            }
                        }
                    }
                    if (oppositeEdge.IsNull()) continue;

                    // 查找投影面
                    if (faceID_ComponentIDMap.IsBound(faceID)) {
                        Standard_Integer componentID = faceID_ComponentIDMap.Find(faceID);
                        if (ID_Component.IsBound(componentID)) {
                            const TopoDS_Shape& component = ID_Component.Find(componentID);
                            TopTools_IndexedMapOfShape componentFaces;
                            TopExp::MapShapes(component, TopAbs_FACE, componentFaces);
                            for (int j = 1; j <= componentFaces.Size(); j++) {
                                const TopoDS_Face& candidateFace = TopoDS::Face(componentFaces(j));
                                if (candidateFace.IsSame(targetFace)) continue;

                                TopTools_IndexedMapOfShape candidateEdges;
                                TopExp::MapShapes(candidateFace, TopAbs_EDGE, candidateEdges);
                                for (int k = 1; k <= candidateEdges.Size(); k++) {
                                    if (candidateEdges(k).IsSame(oppositeEdge)) {
                                        projectionFace = candidateFace;
                                        break;
                                    }
                                }
                                if (!projectionFace.IsNull()) break;
                            }
                        }
                    }
                    if (projectionFace.IsNull()) continue;

                    // 修复线框、生成投影线框（原有逻辑保留）
                    TopoDS_Wire targetWire, projectedWire;
                    {
                        TopoDS_Wire outerWire = BRepTools::OuterWire(targetFace);
                        ShapeFix_Wire targetFixer;
                        targetFixer.Load(outerWire);
                        targetFixer.FixConnected();
                        targetFixer.Perform();
                        targetWire = targetFixer.Wire();
                    }

                    Handle(Geom_Plane) projPlane = Handle(Geom_Plane)::DownCast(BRep_Tool::Surface(projectionFace));
                    if (projPlane.IsNull()) continue;

                    BRepBuilderAPI_MakeFace largePlane(projPlane->Pln(), -expansionFactor, expansionFactor, -expansionFactor, expansionFactor);
                    try {
                        BRepProj_Projection projector(targetWire, largePlane.Face(), projPlane->Axis().Direction().Reversed());
                        BRepBuilderAPI_MakeWire wireMaker;
                        for (; projector.More(); projector.Next()) {
                            wireMaker.Add(projector.Current());
                        }
                        projectedWire = wireMaker.Wire();

                        ShapeFix_Wire projFixer;
                        projFixer.Load(projectedWire);
                        projFixer.FixConnected();
                        projFixer.Perform();
                        projectedWire = projFixer.Wire();

                        if (!CheckAndAlignWireDirection(targetWire, projectedWire)) continue;
                    }
                    catch (...) {
                        continue;
                    }

                    // 生成放样体（原有逻辑）
                    TopoDS_Shape loftShape;
                    try {
                        BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
                        loftGenerator.AddWire(targetWire);
                        loftGenerator.AddWire(projectedWire);
                        loftGenerator.SetMaxDegree(5);
                        loftGenerator.SetParType(Approx_ChordLength);
                        loftGenerator.CheckCompatibility(Standard_True);
                        loftGenerator.Build();

                        if (!loftGenerator.IsDone()) throw Standard_Failure("Non-parallel plane lofting failed");
                        loftShape = loftGenerator.Shape();
                    }
                    catch (...) {
                        continue;
                    }

                    // 命名逻辑（与 ComputeEdgeSweepEx1 一致）
                    std::string loftNameStr = "loft_nonparallel_" + std::to_string(loftCount++);
                    TCollection_ExtendedString loftName(loftNameStr.c_str());
                    TDF_Label loftLabel = shapeTool->AddShape(loftShape, Standard_True, Standard_True);
                    TDataStd_Name::Set(loftLabel, loftName);

                    candidateLofts.emplace_back(loftShape, adjacentFaceID); // 修复：用局部变量 candidateLofts
                }

                // 选择最大体积放样体（原有逻辑，修复变量名）
                if (!candidateLofts.empty()) {
                    auto maxLoftIt = std::max_element(candidateLofts.begin(), candidateLofts.end(),
                        [&](const auto& a, const auto& b) {
                            return ComputeLoftVolume(a.first) < ComputeLoftVolume(b.first);
                        });

                    // 单独导出（仿照 ComputeEdgeSweepEx1：直接传递形状）
                    if (isSeparate) {
                        std::string loftNameStr = "loft_nonparallel_" + std::to_string(faceID);
                        std::string stepFilename = std::string(filePath) + loftNameStr + ".step";
                        STEPControl_Writer stepWriter;
                        stepWriter.Transfer(maxLoftIt->first, STEPControl_AsIs);
                        if (stepWriter.Write(stepFilename.c_str()) != IFSelect_RetDone) {
                            std::cerr << "Warning: Failed to export non-parallel plane loft " << loftNameStr << std::endl;
                        }
                    }

                    // 汇总放样体（修复命名冲突：用 allLoftsCompound）
                    compoundBuilder.Add(allLoftsCompound, maxLoftIt->first);

                    processedFaces.insert(faceID);
                    processedFaces.insert(maxLoftIt->second);
                }
            }
        }
    }

    // 10. 锥形面处理（核心逻辑保留，修复命名冲突）
    const size_t CONICAL_BATCH_SIZE = 30;
    for (size_t batchStart = 0; batchStart < conicalFaces.size(); batchStart += CONICAL_BATCH_SIZE) {
        size_t batchEnd = std::min(batchStart + CONICAL_BATCH_SIZE, conicalFaces.size());
        for (size_t i = batchStart; i < batchEnd; ++i) {
            Standard_Integer conefaceID = conicalFaces[i];
            if (processedFaces.find(conefaceID) != processedFaces.end() || !ID_coneFaceMap.IsBound(conefaceID)) {
                continue;
            }

            const TopoDS_Face& coneFace = ID_coneFaceMap.Find(conefaceID);
            Handle(Geom_Surface) surface = BRep_Tool::Surface(coneFace);
            if (!surface->IsKind(STANDARD_TYPE(Geom_ConicalSurface))) continue;

            Handle(Geom_ConicalSurface) coneSurface = Handle(Geom_ConicalSurface)::DownCast(surface);
            gp_Dir axisDir = coneSurface->Axis().Direction();

            // 查找弧边、修复线框、确定投影平面（原有逻辑保留）
            std::vector<TopoDS_Edge> arcEdges;
            {
                TopExp_Explorer edgeExplorer(coneFace, TopAbs_EDGE);
                while (edgeExplorer.More()) {
                    const TopoDS_Edge& edge = TopoDS::Edge(edgeExplorer.Current());
                    Standard_Real first, last;
                    Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);
                    if (!curve.IsNull() && curve->IsKind(STANDARD_TYPE(Geom_Circle))) {
                        arcEdges.push_back(edge);
                    }
                    edgeExplorer.Next();
                }
            }
            if (arcEdges.empty()) continue;

            TopoDS_Wire targetWire;
            {
                TopoDS_Wire outerWire = BRepTools::OuterWire(coneFace);
                ShapeFix_Wire wireFixer;
                wireFixer.Load(outerWire);
                wireFixer.Perform();
                targetWire = wireFixer.Wire();
            }

            Handle(Geom_Plane) projPlane;
            if (arcEdges.size() == 2) {
                double len1 = CalculateEdgeLength(arcEdges[0]);
                double len2 = CalculateEdgeLength(arcEdges[1]);
                TopoDS_Edge shortArc = (len1 < len2) ? arcEdges[0] : arcEdges[1];

                Standard_Real arcFirst, arcLast;
                Handle(Geom_Curve) shortArcCurve = BRep_Tool::Curve(shortArc, arcFirst, arcLast);
                Handle(Geom_Circle) shortArcCircle = Handle(Geom_Circle)::DownCast(shortArcCurve);
                if (!shortArcCircle.IsNull()) {
                    projPlane = new Geom_Plane(shortArcCircle->Position());
                }
            }
            else if (arcEdges.size() == 1) {
                projPlane = new Geom_Plane(coneSurface->Apex(), axisDir.Reversed());
            }
            if (projPlane.IsNull()) continue;

            // 创建大平面、生成投影线框（原有逻辑）
            BRepBuilderAPI_MakeFace largePlane(projPlane->Pln(), -expansionFactor * 1.5, expansionFactor * 1.5, -expansionFactor * 1.5, expansionFactor * 1.5);
            TopoDS_Wire projectedWire;
            try {
                gp_Dir projDir = (arcEdges.size() == 1) ? axisDir.Reversed() : projPlane->Axis().Direction().Reversed();
                BRepProj_Projection projector(targetWire, largePlane.Face(), projDir);
                BRepBuilderAPI_MakeWire wireMaker;
                for (; projector.More(); projector.Next()) {
                    wireMaker.Add(projector.Current());
                }
                projectedWire = wireMaker.Wire();

                ShapeFix_Wire projFixer;
                projFixer.Load(projectedWire);
                projFixer.FixConnected();
                projFixer.Perform();
                projectedWire = projFixer.Wire();

                if (!CheckAndAlignWireDirection(targetWire, projectedWire)) continue;
            }
            catch (...) {
                continue;
            }

            // 生成放样体（原有逻辑）
            TopoDS_Shape loftShape;
            try {
                BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
                loftGenerator.AddWire(targetWire);
                loftGenerator.AddWire(projectedWire);
                loftGenerator.SetMaxDegree(arcEdges.size() == 1 ? 3 : 5);
                loftGenerator.SetParType(Approx_ChordLength);
                loftGenerator.Build();

                if (!loftGenerator.IsDone()) throw Standard_Failure("Cone surface lofting failed");
                loftShape = loftGenerator.Shape();
            }
            catch (...) {
                std::cerr << "Warning: Lofting failed for cone face ID " << conefaceID << ", skipping" << std::endl;
                continue;
            }

            // 命名逻辑（与 ComputeEdgeSweepEx1 一致）
            std::string loftNameStr = "loft_cone_" + std::to_string(loftCount++);
            TCollection_ExtendedString loftName(loftNameStr.c_str());
            TDF_Label loftLabel = shapeTool->AddShape(loftShape, Standard_True, Standard_True);
            TDataStd_Name::Set(loftLabel, loftName);

            // 单独导出（仿照 ComputeEdgeSweepEx1）
            if (isSeparate) {
                std::string stepFilename = std::string(filePath) + loftNameStr + ".step";
                STEPControl_Writer stepWriter;
                stepWriter.Transfer(loftShape, STEPControl_AsIs);
                if (stepWriter.Write(stepFilename.c_str()) != IFSelect_RetDone) {
                    std::cerr << "Warning: Failed to export cone face loft " << loftNameStr << std::endl;
                }
            }

            // 汇总放样体（修复命名冲突：用 allLoftsCompound）
            compoundBuilder.Add(allLoftsCompound, loftShape);

            processedFaces.insert(conefaceID);
        }
    }

    // 11. 融合模型（修复：用自定义 IsCompoundEmpty 替代 BRepTools::IsEmpty）
    TopoDS_Shape finalModel = originModel;
    if (!allLoftsCompound.IsNull() && !IsCompoundEmpty(allLoftsCompound)) { // 低版本兼容
        BRepAlgoAPI_Fuse fuser(originModel, allLoftsCompound);
        if (fuser.IsDone()) {
            finalModel = fuser.Shape();
        }
        else {
            std::cerr << "Warning: Failed to fuse origin model with lofts, using origin model directly" << std::endl;
        }
    }

    // 最终模型命名（完全仿照 ComputeEdgeSweepEx1：绑定到文档根标签）
    std::string finalModelNameStr = "Final_Fused_Model_" + std::to_string(fusedCount++);
    TCollection_ExtendedString finalModelName(finalModelNameStr.c_str());
    TDF_Label finalLabel = shapeTool->AddShape(finalModel, Standard_True, Standard_True); // 与 ComputeEdgeSweepEx1 一致
    TDataStd_Name::Set(finalLabel, finalModelName);

    // 12. 导出最终模型（完全仿照 ComputeEdgeSweepEx1：直接传递最终模型，无文档传递）
    std::string fusedFilename = std::string(filePath) + finalModelNameStr + ".step";
    STEPControl_Writer writer;
    writer.Transfer(finalModel, STEPControl_AsIs); // 与 ComputeEdgeSweepEx1 一致：传递单个形状
    if (writer.Write(fusedFilename.c_str()) != IFSelect_RetDone) {
        std::cerr << "Error: Exporting the final fused model failed" << std::endl;
    }
    else {
        std::cout << "Success: Final fused model exported to " << fusedFilename << std::endl;
    }

    // 13. 更新原始模型（仿照 ComputeEdgeSweepEx1：直接赋值）
    originModel = finalModel;

    // 14. 输出统计信息（仿照 ComputeEdgeSweepEx1：简洁英文输出）
    std::cout << "\n=== Process Completed ===" << std::endl;
    std::cout << "Total processed faces: " << processedFaces.size() << std::endl;
    std::cout << "Total generated lofts: " << loftCount << std::endl;
    std::cout << "Total fused models: " << fusedCount << std::endl;
}
#endif

void PerformAllFacesEx3(
    const std::vector<Standard_Integer>& faceIDs,
    std::vector<ResultAngle>& resultFaces,
    const NCollection_DataMap<Standard_Integer, ResultPair>& resultsParallel,
    const NCollection_DataMap<Standard_Integer, TopoDS_Face>& ID_FaceMap,
    const NCollection_DataMap<Standard_Integer, TopoDS_Face>& ID_coneFaceMap,
    const NCollection_DataMap<Standard_Integer, Standard_Integer>& faceID_ComponentIDMap,
    const NCollection_DataMap<Standard_Integer, TopoDS_Shape>& ID_Component,
    TopoDS_Shape& originModel,
    const char* filePath,
    bool isSeparate)
{
    // 输入验证
    std::cout << "\n=== 开始处理 ===\n";
    std::cout << "共有 " << faceIDs.size() << " 个面需要处理\n";
    std::cout << "ID_FaceMap 包含 " << ID_FaceMap.Size() << " 个面\n";

    if (faceIDs.empty() || ID_FaceMap.IsEmpty()) {
        std::cerr << "错误: 输入数据无效 - ";
        if (faceIDs.empty()) std::cerr << "faceIDs为空 ";
        if (ID_FaceMap.IsEmpty()) std::cerr << "ID_FaceMap为空";
        std::cerr << std::endl;
        return;
    }

    // 记录每个面参与的所有配对
    std::unordered_map<Standard_Integer, std::vector<const ResultAngle*>> faceToAllPairs;
    for (const ResultAngle& angleData : resultFaces) {
        faceToAllPairs[angleData.face1ID].push_back(&angleData);
        faceToAllPairs[angleData.face2ID].push_back(&angleData);
    }
    std::cout << "已建立面配对关系\n";

    // 计算放样体体积的函数
    auto ComputeLoftVolume = [](const TopoDS_Shape& loftShape) -> double {
        try {
            GProp_GProps volumeProps;
            BRepGProp::VolumeProperties(loftShape, volumeProps);
            double vol = std::abs(volumeProps.Mass());
            std::cout << "[体积计算] 放样体体积: " << vol << std::endl;
            return vol;
        }
        catch (...) {
            std::cerr << "放样错误\n";
            return 0.0;
        }
        };

    // 计算边长的函数
    auto CalculateEdgeLength = [](const TopoDS_Edge& edge) -> double {
        try {
            Standard_Real first, last;
            Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);
            if (curve.IsNull()) {
                std::cerr << "[边长计算] 警告: 曲线为空\n";
                return 0.0;
            }

            GProp_GProps lengthProps;
            BRepGProp::LinearProperties(edge, lengthProps);
            double len = lengthProps.Mass();
            std::cout << "[边长计算] 边长度: " << len << std::endl;
            return len;
        }
        catch (...) {
            std::cerr << "[边长计算] 错误: 计算边长失败\n";
            return 0.0;
        }
        };

    /*已在外部实现
    // 检查并调整线框方向的函数
    auto CheckAndAlignWireDirection = [](const TopoDS_Wire& wire1, TopoDS_Wire& wire2) -> bool {
        std::cout << "[方向检查] 开始检查线框方向\n";
        // 简化的方向检查逻辑，实际应根据需要实现
        return Standard_True;
        };*/

        // 分类平面和锥形面
    std::vector<Standard_Integer> planarFaces, conicalFaces;
    //std::cout << "\n=== 面分类 ===\n";
    for (const auto& faceID : faceIDs) {
        if (!ID_FaceMap.IsBound(faceID)) {
            std::cerr << "警告: 面 " << faceID << " 不在缓存中\n";
            continue;
        }

        const TopoDS_Face& face = ID_FaceMap.Find(faceID);
        TopLoc_Location loc;
        Handle(Geom_Surface) surface = BRep_Tool::Surface(face, loc);

        if (surface->DynamicType() == STANDARD_TYPE(Geom_Plane)) {
            planarFaces.push_back(faceID);
        }
        else if (surface->DynamicType() == STANDARD_TYPE(Geom_ConicalSurface)) {
            conicalFaces.push_back(faceID);
        }
    }

    std::cout << "共处理 " << planarFaces.size() << " 个平面, "
        << conicalFaces.size() << " 个锥形面\n";

    if (planarFaces.empty() && conicalFaces.empty()) {
        std::cerr << "警告: 没有面需要处理\n";
        return;
    }

    // 计算模型边界框
    Bnd_Box modelBBox;
    BRepBndLib::Add(originModel, modelBBox);
    double expansionFactor = sqrt(modelBBox.SquareExtent()) * 1.0;
    if (expansionFactor < Precision::Confusion()) {
        expansionFactor = 100.0;
    }
    //std::cout << "\n模型边界信息:\n";
    //std::cout << "边界框对角线长度: " << sqrt(modelBBox.SquareExtent()) << "\n";
    //std::cout << "扩展因子: " << expansionFactor << std::endl;

    NCollection_DataMap<Standard_Integer, TopoDS_Shape> componentReplacementMap;
    NCollection_DataMap<Standard_Integer, NCollection_List<TopoDS_Shape>> componentLoftsMap;
    std::unordered_set<Standard_Integer> processedFaces;

    // 平面处理部分
    const size_t PLANAR_BATCH_SIZE = 50;
    std::cout << "\n=== 开始处理平面 ===\n";
    std::cout << "批处理大小: " << PLANAR_BATCH_SIZE << "\n";
    std::cout << "总平面数: " << planarFaces.size() << "\n";

    for (size_t batchStart = 0; batchStart < planarFaces.size(); batchStart += PLANAR_BATCH_SIZE) {
        size_t batchEnd = std::min(batchStart + PLANAR_BATCH_SIZE, planarFaces.size());
        std::cout << "\n处理批处理: " << batchStart << " 到 " << (batchEnd - 1) << "\n";

        for (size_t i = batchStart; i < batchEnd; ++i) {
            Standard_Integer faceID = planarFaces[i];
            std::cout << "\n处理面 " << faceID << " (" << (i + 1) << "/" << planarFaces.size() << ")\n";

            if (processedFaces.find(faceID) != processedFaces.end()) {
                std::cout << "面 " << faceID << " 已处理，跳过\n";
                continue;
            }

            bool isParallelCase = resultsParallel.IsBound(faceID);
            //std::cout << "平行情况: " << (isParallelCase ? "是" : "否") << "\n";
            Standard_Integer pairedFaceID = -1;

            if (isParallelCase) {
                // 平行面处理逻辑
                std::cout << "处理平行面情况\n";
                const ResultPair& pair = resultsParallel.Find(faceID);
                pairedFaceID = (pair.face1ID == faceID) ? pair.face2ID : pair.face1ID;
                std::cout << "配对面ID: " << pairedFaceID << "\n";

                if (!ID_FaceMap.IsBound(pairedFaceID)) {
                    std::cerr << "警告: 配对面ID " << pairedFaceID << " 未找到，跳过\n";
                    continue;
                }

                if (processedFaces.find(pairedFaceID) != processedFaces.end()) {
                    std::cout << "配对面 " << pairedFaceID << " 已处理，跳过\n";
                    continue;
                }

                const TopoDS_Face& face1 = ID_FaceMap.Find(faceID);
                const TopoDS_Face& face2 = ID_FaceMap.Find(pairedFaceID);

                // 修复线框
                std::cout << "修复线框...\n";
                TopoDS_Wire wire1, wire2;
                {
                    TopoDS_Wire outerWire = BRepTools::OuterWire(face1);
                    ShapeFix_Wire fixer;
                    fixer.Load(outerWire);
                    fixer.Perform();
                    wire1 = fixer.Wire();
                    std::cout << "面 " << faceID << " 线框修复完成\n";
                }
                {
                    TopoDS_Wire outerWire = BRepTools::OuterWire(face2);
                    ShapeFix_Wire fixer;
                    fixer.Load(outerWire);
                    fixer.Perform();
                    wire2 = fixer.Wire();
                    std::cout << "面 " << pairedFaceID << " 线框修复完成\n";
                }

                // 生成放样体
                std::cout << "生成放样体...\n";
                TopoDS_Shape loftShape;
                try {
                    BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
                    loftGenerator.AddWire(wire1);
                    loftGenerator.AddWire(wire2);
                    loftGenerator.SetMaxDegree(5);
                    loftGenerator.SetParType(Approx_ChordLength);
                    loftGenerator.CheckCompatibility(Standard_True);
                    loftGenerator.Build();

                    if (!loftGenerator.IsDone()) {
                        throw Standard_Failure("放样失败");
                    }
                    loftShape = loftGenerator.Shape();
                    std::cout << "放样体生成成功\n";
                    double vol = ComputeLoftVolume(loftShape);
                    std::cout << "放样体体积: " << vol << "\n";
                }
                catch (...) {
                    std::cerr << "警告: 平行面放样操作失败，跳过\n";
                    continue;
                }

                if (isSeparate) {
                    std::string stepFilename = std::string(filePath) +
                        "solid_" + std::to_string(faceID) + ".step";
                    std::cout << "导出STEP文件: " << stepFilename << "\n";
                    STEPControl_Writer stepWriter;
                    stepWriter.Transfer(loftShape, STEPControl_AsIs);
                    stepWriter.Write(stepFilename.c_str());
                }

                // 确定目标组件ID
                Standard_Integer targetComponentId = -1;
                if (faceID_ComponentIDMap.IsBound(faceID)) {
                    targetComponentId = faceID_ComponentIDMap.Find(faceID);
                }
                else if (faceID_ComponentIDMap.IsBound(pairedFaceID)) {
                    targetComponentId = faceID_ComponentIDMap.Find(pairedFaceID);
                }

                if (targetComponentId != -1) {
                    std::cout << "目标组件ID: " << targetComponentId << "\n";
                    if (!componentLoftsMap.IsBound(targetComponentId)) {
                        componentLoftsMap.Bind(targetComponentId, NCollection_List<TopoDS_Shape>());
                    }
                    componentLoftsMap(targetComponentId).Append(loftShape);
                    std::cout << "放样体添加到组件 " << targetComponentId << "\n";
                }

                processedFaces.insert(faceID);
                processedFaces.insert(pairedFaceID);
                //std::cout << "标记面 " << faceID << " 和 " << pairedFaceID << " 为已处理\n";
            }
            else {
                // 非平行面处理 - 新逻辑
                std::cout << "处理非平行面情况\n";
                auto it = faceToAllPairs.find(faceID);
                if (it == faceToAllPairs.end()) {
                    std::cerr << "警告: 面 " << faceID << " 没有相邻配对\n";
                    continue;
                }

                const std::vector<const ResultAngle*>& angleDatas = it->second;
                //std::cout << "找到 " << angleDatas.size() << " 个相邻配对\n";
                std::vector<std::pair<TopoDS_Shape, Standard_Integer>> allLofts;

                for (const ResultAngle* angleData : angleDatas) {
                    Standard_Integer adjacentFaceID = (angleData->face1ID == faceID) ?
                        angleData->face2ID : angleData->face1ID;
                    std::cout << "\n处理相邻面 " << adjacentFaceID << "\n";

                    if (processedFaces.find(adjacentFaceID) != processedFaces.end()) {
                        std::cout << "相邻面 " << adjacentFaceID << " 已处理，跳过\n";
                        continue;
                    }

                    if (!ID_FaceMap.IsBound(adjacentFaceID)) {
                        std::cerr << "警告: 面ID " << adjacentFaceID << " 未找到，跳过\n";
                        continue;
                    }

                    const TopoDS_Face& targetFace = ID_FaceMap.Find(faceID);
                    const TopoDS_Face& adjacentFace = ID_FaceMap.Find(adjacentFaceID);

                    // 查找共同边
                    std::cout << "查找共同边...\n";
                    TopoDS_Edge commonEdge;
                    {
                        TopTools_IndexedMapOfShape targetEdges, adjacentEdges;
                        TopExp::MapShapes(targetFace, TopAbs_EDGE, targetEdges);
                        TopExp::MapShapes(adjacentFace, TopAbs_EDGE, adjacentEdges);

                        for (int i = 1; i <= targetEdges.Size(); i++) {
                            if (adjacentEdges.Contains(targetEdges(i))) {
                                commonEdge = TopoDS::Edge(targetEdges(i));
                                break;
                            }
                        }
                    }

                    if (commonEdge.IsNull()) {
                        std::cerr << "警告: 面 " << faceID << " 和 " << adjacentFaceID << " 没有共同边，跳过\n";
                        continue;
                    }
                    std::cout << "找到共同边\n";

                    // 查找对面边
                    std::cout << "查找对面边...\n";
                    TopoDS_Edge oppositeEdge;
                    {
                        TopExp_Explorer vertexExp(commonEdge, TopAbs_VERTEX);
                        TopoDS_Vertex vertex1 = TopoDS::Vertex(vertexExp.Current());
                        vertexExp.Next();
                        TopoDS_Vertex vertex2 = TopoDS::Vertex(vertexExp.Current());

                        TopExp_Explorer edgeExp(targetFace, TopAbs_EDGE);
                        for (; edgeExp.More(); edgeExp.Next()) {
                            const TopoDS_Edge& currentEdge = TopoDS::Edge(edgeExp.Current());
                            if (currentEdge.IsSame(commonEdge)) continue;

                            bool isConnected = false;
                            TopExp_Explorer currentEdgeVertexExp(currentEdge, TopAbs_VERTEX);
                            for (; currentEdgeVertexExp.More(); currentEdgeVertexExp.Next()) {
                                const TopoDS_Vertex& currentVertex = TopoDS::Vertex(currentEdgeVertexExp.Current());
                                if (currentVertex.IsSame(vertex1) || currentVertex.IsSame(vertex2)) {
                                    isConnected = true;
                                    break;
                                }
                            }

                            if (!isConnected) {
                                oppositeEdge = currentEdge;
                                break;
                            }
                        }
                    }

                    if (oppositeEdge.IsNull()) {
                        std::cerr << "警告: 无法为面 " << faceID << " 找到对面边，跳过\n";
                        continue;
                    }
                    std::cout << "找到对面边\n";

                    // 查找投影面
                    std::cout << "查找投影面...\n";
                    TopoDS_Face projectionFace;
                    if (faceID_ComponentIDMap.IsBound(faceID)) {
                        Standard_Integer componentID = faceID_ComponentIDMap.Find(faceID);
                        const TopoDS_Shape& component = ID_Component.Find(componentID);

                        TopTools_IndexedMapOfShape componentFaces;
                        TopExp::MapShapes(component, TopAbs_FACE, componentFaces);

                        for (int i = 1; i <= componentFaces.Size(); i++) {
                            const TopoDS_Face& candidateFace = TopoDS::Face(componentFaces(i));
                            if (candidateFace.IsSame(targetFace)) continue;

                            TopTools_IndexedMapOfShape candidateEdges;
                            TopExp::MapShapes(candidateFace, TopAbs_EDGE, candidateEdges);

                            for (int j = 1; j <= candidateEdges.Size(); j++) {
                                if (candidateEdges(j).IsSame(oppositeEdge)) {
                                    projectionFace = candidateFace;
                                    break;
                                }
                            }
                            if (!projectionFace.IsNull()) break;
                        }
                    }

                    if (projectionFace.IsNull()) {
                        std::cerr << "警告: 无法为面 " << faceID << " 找到投影面，跳过\n";
                        continue;
                    }
                    std::cout << "找到投影面\n";

                    // 修复目标线框
                    std::cout << "修复目标线框...\n";
                    TopoDS_Wire targetWire;
                    {
                        TopoDS_Wire outerWire = BRepTools::OuterWire(targetFace);
                        ShapeFix_Wire targetFixer;
                        targetFixer.Load(outerWire);
                        targetFixer.FixConnected();
                        targetFixer.Perform();
                        targetWire = targetFixer.Wire();
                        //std::cout << "目标线框修复完成\n";
                    }

                    Handle(Geom_Plane) projPlane = Handle(Geom_Plane)::DownCast(BRep_Tool::Surface(projectionFace));
                    if (projPlane.IsNull()) {
                        std::cerr << "警告: 投影面不是平面，跳过\n";
                        continue;
                    }
                    std::cout << "投影面验证为平面\n";

                    // 创建大平面
                    std::cout << "创建大平面...\n";
                    BRepBuilderAPI_MakeFace largePlane;
                    {
                        gp_Pln planeGeometry = projPlane->Pln();
                        gp_Pnt center = planeGeometry.Location();
                        gp_Pnt corner1 = center.Translated(gp_Vec(-expansionFactor, -expansionFactor, 0));
                        gp_Pnt corner2 = center.Translated(gp_Vec(expansionFactor, expansionFactor, 0));
                        largePlane = BRepBuilderAPI_MakeFace(planeGeometry, corner1.X(), corner2.X(), corner1.Y(), corner2.Y());
                        std::cout << "大平面创建完成\n";
                    }

                    // 生成投影线框
                    std::cout << "生成投影线框...\n";
                    TopoDS_Wire projectedWire;
                    try {
                        BRepProj_Projection projector(targetWire, largePlane.Face(),
                            projPlane->Axis().Direction().Reversed());

                        BRepBuilderAPI_MakeWire wireMaker;
                        for (; projector.More(); projector.Next()) {
                            wireMaker.Add(projector.Current());
                        }
                        projectedWire = wireMaker.Wire();

                        ShapeFix_Wire projFixer;
                        projFixer.Load(projectedWire);
                        projFixer.FixConnected();
                        projFixer.Perform();
                        projectedWire = projFixer.Wire();
                        std::cout << "投影线框生成完成\n";

                        if (!CheckAndAlignWireDirection(targetWire, projectedWire)) {
                            std::cerr << "警告: 无法校正线框方向，跳过\n";
                            continue;
                        }
                    }
                    catch (...) {
                        std::cerr << "警告: 投影线框生成失败，跳过\n";
                        continue;
                    }

                    // 生成放样体
                    std::cout << "尝试生成放样体...\n";
                    try {
                        TopoDS_Shape loftShape;
                        {
                            BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
                            loftGenerator.AddWire(targetWire);
                            loftGenerator.AddWire(projectedWire);
                            loftGenerator.SetMaxDegree(5);
                            loftGenerator.SetParType(Approx_ChordLength);
                            loftGenerator.CheckCompatibility(Standard_True);
                            loftGenerator.Build();

                            if (!loftGenerator.IsDone()) {
                                throw Standard_Failure("放样失败");
                            }
                            loftShape = loftGenerator.Shape();
                            std::cout << "放样体生成成功\n";
                        }

                        double currentVolume = ComputeLoftVolume(loftShape);
                        std::cout << "放样体体积: " << currentVolume << "\n";
                        std::cout << "面 " << faceID << " 和 " << adjacentFaceID
                            << " 之间的放样体体积: " << currentVolume << "\n";

                        /*
                        // 保存临时BREP文件
                        if (isSeparate) {
                            std::string tempFilename = std::string(filePath) +
                                "temp_" + std::to_string(faceID) + "_" +
                                std::to_string(adjacentFaceID) + ".brep";
                            std::cout << "导出临时BREP文件: " << tempFilename << "\n";
                            BRepTools::Write(loftShape, tempFilename.c_str());
                        }*/

                        // 记录所有放样体
                        allLofts.emplace_back(loftShape, adjacentFaceID);
                        std::cout << "放样体添加到候选列表\n";
                    }
                    catch (...) {
                        std::cerr << "警告: 放样操作失败，跳过\n";
                    }
                }

                // 比较所有放样体体积并决定最终保存格式
                if (!allLofts.empty()) {
                    std::cout << "\n=== 放样体比较 ===\n";
                    //std::cout << "共有 " << allLofts.size() << " 个候选放样体\n";

                    // 计算所有放样体的体积
                    std::vector<std::pair<TopoDS_Shape, double>> loftVolumes;
                    for (auto& loftInfo : allLofts) {
                        double vol = ComputeLoftVolume(loftInfo.first);
                        loftVolumes.emplace_back(loftInfo.first, vol);
                    }

                    // 找出最大体积
                    auto maxLoftV = std::max_element(loftVolumes.begin(), loftVolumes.end(),
                        [](const auto& a, const auto& b) {
                            return a.second < b.second;
                        });

                    double maxVolume = maxLoftV->second;
                    //std::cout << "最大体积: " << maxVolume << "\n";


                    // 输出比较结果
                    std::cout << "\n=== 面 " << faceID << " 的体积比较 ===\n";
                    for (size_t i = 0; i < loftVolumes.size(); ++i) {
                        std::cout << "相邻面 " << allLofts[i].second
                            << " - 体积: " << loftVolumes[i].second
                            << (loftVolumes[i].second == maxVolume ? " (最大)" : "") << "\n";
                    }/**/

                    // 输出最终选择
                    auto maxLoftIt = std::max_element(allLofts.begin(), allLofts.end(),
                        [&ComputeLoftVolume](const auto& a, const auto& b) {
                            return ComputeLoftVolume(a.first) < ComputeLoftVolume(b.first);
                        });

                    std::cout << "\n选择面 " << maxLoftIt->second
                        << " 的放样体 (最大体积: " << maxVolume << ")\n";

                    // 保存最佳放样体为STEP
                    if (isSeparate) {
                        std::string stepFilename = std::string(filePath) +
                            "solid_" + std::to_string(faceID) + ".step";
                        std::cout << "导出最佳放样体STEP文件: " << stepFilename << "\n";
                        STEPControl_Writer stepWriter;
                        stepWriter.Transfer(maxLoftIt->first, STEPControl_AsIs);
                        stepWriter.Write(stepFilename.c_str());
                    }

                    /*
                    // 保存其他放样体为BREP
                    for (auto& loftInfo : allLofts) {
                        if (loftInfo.first.IsSame(maxLoftIt->first)) continue;

                        std::string brepFilename = std::string(filePath) +
                            "alt_" + std::to_string(faceID) + "_" +
                            std::to_string(loftInfo.second) + ".brep";
                        std::cout << "导出备选放样体BREP文件: " << brepFilename << "\n";
                        BRepTools::Write(loftInfo.first, brepFilename.c_str());
                    }*/

                    // 将最佳放样体加入组件
                    if (faceID_ComponentIDMap.IsBound(faceID)) {
                        Standard_Integer targetComponentId = faceID_ComponentIDMap.Find(faceID);
                        if (!componentLoftsMap.IsBound(targetComponentId)) {
                            componentLoftsMap.Bind(targetComponentId, NCollection_List<TopoDS_Shape>());
                        }
                        componentLoftsMap(targetComponentId).Append(maxLoftIt->first);
                        std::cout << "最佳放样体添加到组件 " << targetComponentId << "\n";
                    }

                    // 标记面为已处理
                    processedFaces.insert(faceID);
                    processedFaces.insert(maxLoftIt->second);
                    std::cout << "标记面 " << faceID << " 和 " << maxLoftIt->second << " 为已处理\n";
                }
                else {
                    std::cerr << "警告: 面 " << faceID << " 处理失败\n";
                }
            }
        }
    }

    // 锥形面处理部分
    const size_t CONICAL_BATCH_SIZE = 30;
    std::cout << "\n=== 开始处理锥形面 ===\n";
    //std::cout << "批处理大小: " << CONICAL_BATCH_SIZE << "\n";
    std::cout << "总锥形面数: " << conicalFaces.size() << "\n";

    for (size_t batchStart = 0; batchStart < conicalFaces.size(); batchStart += CONICAL_BATCH_SIZE) {
        size_t batchEnd = std::min(batchStart + CONICAL_BATCH_SIZE, conicalFaces.size());
        //std::cout << "\n处理批处理: " << batchStart << " 到 " << (batchEnd - 1) << "\n";

        for (size_t i = batchStart; i < batchEnd; ++i) {
            Standard_Integer conefaceID = conicalFaces[i];
            std::cout << "\n处理锥形面 " << conefaceID << " (" << (i + 1) << "/" << conicalFaces.size() << ")\n";

            if (processedFaces.find(conefaceID) != processedFaces.end()) {
                std::cout << "锥形面 " << conefaceID << " 已处理，跳过\n";
                continue;
            }

            if (!ID_coneFaceMap.IsBound(conefaceID)) {
                std::cerr << "警告: 锥形面ID " << conefaceID << " 未找到，跳过\n";
                continue;
            }

            const TopoDS_Face& coneFace = ID_coneFaceMap.Find(conefaceID);
            Handle(Geom_Surface) surface = BRep_Tool::Surface(coneFace);

            if (!surface->IsKind(STANDARD_TYPE(Geom_ConicalSurface))) {
                std::cerr << "警告: 面 " << conefaceID << " 不是锥形面，跳过\n";
                continue;
            }

            Handle(Geom_ConicalSurface) coneSurface = Handle(Geom_ConicalSurface)::DownCast(surface);
            gp_Dir axisDir = coneSurface->Axis().Direction();
            std::cout << "锥形面轴方向: (" << axisDir.X() << ", " << axisDir.Y() << ", " << axisDir.Z() << ")\n";

            // 查找弧边
            std::cout << "查找弧边...\n";
            std::vector<TopoDS_Edge> arcEdges;
            {
                TopExp_Explorer edgeExplorer(coneFace, TopAbs_EDGE);
                while (edgeExplorer.More()) {
                    const TopoDS_Edge& edge = TopoDS::Edge(edgeExplorer.Current());
                    Standard_Real first, last;
                    Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);
                    if (!curve.IsNull() && curve->IsKind(STANDARD_TYPE(Geom_Circle))) {
                        arcEdges.push_back(edge);
                    }
                    edgeExplorer.Next();
                }
            }

            if (arcEdges.empty()) {
                std::cerr << "警告: 锥形面 " << conefaceID << " 没有弧边，跳过\n";
                continue;
            }
            std::cout << "找到 " << arcEdges.size() << " 条弧边\n";

            // 修复目标线框
            std::cout << "修复目标线框...\n";
            TopoDS_Wire targetWire;
            {
                TopoDS_Wire outerWire = BRepTools::OuterWire(coneFace);
                ShapeFix_Wire wireFixer;
                wireFixer.Load(outerWire);
                wireFixer.Perform();
                targetWire = wireFixer.Wire();
                //std::cout << "目标线框修复完成\n";
            }

            // 确定投影平面
            std::cout << "确定投影平面...\n";
            Handle(Geom_Plane) projPlane;
            if (arcEdges.size() == 2) {
                std::cout << "两条弧边情况\n";
                double len1 = CalculateEdgeLength(arcEdges[0]);
                double len2 = CalculateEdgeLength(arcEdges[1]);
                std::cout << "弧边长度: " << len1 << " 和 " << len2 << "\n";
                TopoDS_Edge shortArc = (len1 < len2) ? arcEdges[0] : arcEdges[1];

                Standard_Real arcFirst, arcLast;
                Handle(Geom_Curve) shortArcCurve = BRep_Tool::Curve(shortArc, arcFirst, arcLast);
                Handle(Geom_Circle) shortArcCircle = Handle(Geom_Circle)::DownCast(shortArcCurve);
                if (!shortArcCircle.IsNull()) {
                    projPlane = new Geom_Plane(shortArcCircle->Position());
                    std::cout << "从短弧创建投影平面\n";
                }
            }
            else if (arcEdges.size() == 1) {
                std::cout << "单条弧边情况\n";
                projPlane = new Geom_Plane(coneSurface->Apex(), axisDir.Reversed());
                std::cout << "从顶点创建投影平面\n";
            }

            if (projPlane.IsNull()) {
                std::cerr << "错误: 无法为锥形面 " << conefaceID << " 创建投影平面\n";
                continue;
            }
            std::cout << "投影平面创建成功\n";

            // 创建大平面
            std::cout << "创建大平面...\n";
            BRepBuilderAPI_MakeFace largePlane;
            {
                gp_Pln planeGeometry = projPlane->Pln();
                gp_Pnt center = planeGeometry.Location();
                double actualExpansion = (arcEdges.size() == 1) ? expansionFactor * 1.5 : expansionFactor;
                std::cout << "实际扩展因子: " << actualExpansion << "\n";
                gp_Pnt corner1 = center.Translated(gp_Vec(-actualExpansion, -actualExpansion, 0));
                gp_Pnt corner2 = center.Translated(gp_Vec(actualExpansion, actualExpansion, 0));
                largePlane = BRepBuilderAPI_MakeFace(planeGeometry, corner1.X(), corner2.X(), corner1.Y(), corner2.Y());
                std::cout << "大平面创建完成\n";
            }

            // 生成投影线框
            std::cout << "生成投影线框...\n";
            TopoDS_Wire projectedWire;
            try {
                gp_Dir projDir = (arcEdges.size() == 1) ?
                    axisDir.Reversed() :
                    projPlane->Axis().Direction().Reversed();
                std::cout << "投影方向: (" << projDir.X() << ", " << projDir.Y() << ", " << projDir.Z() << ")\n";

                {
                    BRepProj_Projection projector(targetWire, largePlane.Face(), projDir);
                    BRepBuilderAPI_MakeWire wireMaker;
                    for (; projector.More(); projector.Next()) {
                        wireMaker.Add(projector.Current());
                    }
                    projectedWire = wireMaker.Wire();
                }

                {
                    ShapeFix_Wire projFixer;
                    projFixer.Load(projectedWire);
                    projFixer.FixConnected();
                    projFixer.Perform();
                    projectedWire = projFixer.Wire();
                }
                std::cout << "投影线框生成完成\n";

                if (!CheckAndAlignWireDirection(targetWire, projectedWire)) {
                    std::cerr << "警告: 无法对齐线框方向，跳过\n";
                    continue;
                }
            }
            catch (...) {
                std::cerr << "警告: 投影线框生成失败，跳过\n";
                continue;
            }

            // 生成放样体
            std::cout << "尝试生成放样体...\n";
            try {
                TopoDS_Shape loftShape;
                {
                    BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
                    loftGenerator.AddWire(targetWire);
                    loftGenerator.AddWire(projectedWire);

                    if (arcEdges.size() == 1) {
                        loftGenerator.SetMaxDegree(3);
                        std::cout << "设置最大次数为3\n";
                    }
                    else {
                        loftGenerator.SetMaxDegree(5);
                        std::cout << "设置最大次数为5\n";
                    }
                    loftGenerator.SetParType(Approx_ChordLength);

                    loftGenerator.Build();
                    if (!loftGenerator.IsDone()) {
                        throw Standard_Failure("放样失败");
                    }
                    loftShape = loftGenerator.Shape();
                    std::cout << "放样体生成成功\n";
                }

                if (isSeparate) {
                    std::string filename = std::string(filePath) +
                        "solid_" + std::to_string(conefaceID) + ".step";
                    std::cout << "导出STEP文件: " << filename << "\n";
                    STEPControl_Writer stepWriter;
                    stepWriter.Transfer(loftShape, STEPControl_AsIs);
                    stepWriter.Write(filename.c_str());
                }

                if (faceID_ComponentIDMap.IsBound(conefaceID)) {
                    Standard_Integer componentId = faceID_ComponentIDMap.Find(conefaceID);
                    if (!componentLoftsMap.IsBound(componentId)) {
                        componentLoftsMap.Bind(componentId, NCollection_List<TopoDS_Shape>());
                    }
                    componentLoftsMap(componentId).Append(loftShape);
                    std::cout << "放样体添加到组件 " << componentId << "\n";
                }

                processedFaces.insert(conefaceID);
                std::cout << "标记锥形面 " << conefaceID << " 为已处理\n";
            }
            catch (...) {
                std::cerr << "警告: 放样操作失败，跳过\n";
            }
        }
    }

    //// 融合放样体到原始组件
    ////std::cout << "\n=== 融合放样体到原始组件 ===\n";
    //for (NCollection_DataMap<Standard_Integer, NCollection_List<TopoDS_Shape>>::Iterator it(componentLoftsMap);
    //    it.More(); it.Next()) {
    //    Standard_Integer componentId = it.Key();
    //    const TopoDS_Shape& targetComponent = ID_Component.Find(componentId);
    //    const NCollection_List<TopoDS_Shape>& loftShapes = it.Value();

    //// 融合放样体到原始组件（新增体积验证）
    //std::cout << "\n=== Merging Loft Shapes into Original Components (with Volume Validation) ===" << std::endl;
    //for (NCollection_DataMap<Standard_Integer, NCollection_List<TopoDS_Shape>>::Iterator it(componentLoftsMap);
    //    it.More(); it.Next()) {
    //    Standard_Integer componentId = it.Key();
    //    const TopoDS_Shape& targetComponent = ID_Component.Find(componentId);
    //    const NCollection_List<TopoDS_Shape>& loftShapes = it.Value();

    // 融合放样体到原始组件（新增体积验证：逐个融合+实时验证）
    std::cout << "\n=== Merging Loft Shapes into Original Components (with Volume Validation) ===" << std::endl;
    std::cout << componentLoftsMap.Size() << std::endl;
    for (NCollection_DataMap<Standard_Integer, NCollection_List<TopoDS_Shape>>::Iterator it(componentLoftsMap);
        it.More(); it.Next()) {
        Standard_Integer componentId = it.Key();
        const TopoDS_Shape& originalComponent = ID_Component.Find(componentId); // 原始组件（仅作为初始值）
        const NCollection_List<TopoDS_Shape>& loftShapes = it.Value();

        std::cout << "\n==== Processing Component " << componentId << " ====" << std::endl;
        std::cout << "  Original Component: " << componentId << ", Number of Loft Shapes: " << loftShapes.Size() << std::endl;

        if (loftShapes.IsEmpty()) {
            std::cout << "  Component " << componentId << " has no loft shapes, skipping" << std::endl;
            continue;
        }

        // ========== 初始化：当前组件为原始组件 ==========
        TopoDS_Shape currentComponent = originalComponent;
        double currentComponentVol = CalculateShapeVolume(currentComponent);
        std::cout << "  Initial Original Component Volume (v1): " << currentComponentVol << std::endl;

        // ========== 遍历每个放样体，逐个与当前组件融合 ==========
        int loftIndex = 1;
        for (NCollection_List<TopoDS_Shape>::Iterator loftIt(loftShapes); loftIt.More(); loftIt.Next()) {
            const TopoDS_Shape& currentLoft = loftIt.Value();
            double loftVol = CalculateShapeVolume(currentLoft);
            std::cout << "\n  Processing Loft Shape " << loftIndex << "/" << loftShapes.Size() << std::endl;
            std::cout << "    Current Component Volume (v1): " << currentComponentVol << std::endl;
            std::cout << "    Current Loft Volume (v2): " << loftVol << std::endl;

            // 保存融合前的组件状态（验证失败时恢复）
            TopoDS_Shape componentBeforeFusion = currentComponent;
            double componentVolBeforeFusion = currentComponentVol;

            // ========== 融合当前放样体与当前组件 ==========
            BRepAlgoAPI_Fuse fuser(currentComponent, currentLoft);
            //failedLoftMap.Append(currentLoft);//D_E_B_U_G
            if (!fuser.IsDone()) {
                std::cerr << "  Warning: Failed to fuse Loft Shape " << loftIndex << " with component, skipping this loft" << std::endl;
                // 存入异常容器（TopTools_ListOfShape 直接 Append）
                failedLoftMap.Append(currentLoft);
                loftIndex++;
                continue;
            }

            // ========== 计算融合后体积并验证 ==========
            TopoDS_Shape fusedComponent = fuser.Shape();
            double fusedVol = CalculateShapeVolume(fusedComponent);
            std::cout << "    Fused Component Volume (v3): " << fusedVol << std::endl;

            // 验证：v3 ≈ v1 + v2
            double expectedVol = currentComponentVol + loftVol;
            bool isValidationPass = ValidateVolume(
                fusedVol,                  // 实际融合体积v3
                expectedVol,               // 预期体积v1+v2
                loftVol,                   // 当前放样体体积v2（用于计算衰减容忍值）
                "Loft Fusion - Step " + std::to_string(loftIndex),
                componentId
            );

            // ========== 验证结果处理 ==========
            if (!isValidationPass) {
                std::cerr << "  Warning: Volume validation failed for Loft Shape " << loftIndex
                    << ", skipping fusion of this loft" << std::endl;
                // 恢复融合前的组件状态
                currentComponent = componentBeforeFusion;
                currentComponentVol = componentVolBeforeFusion;
                // 存入异常容器（TopTools_ListOfShape 直接 Append）
                failedLoftMap.Append(currentLoft);
            }
            else {
                std::cout << "  Success: Loft Shape " << loftIndex << " fused to component (volume validation passed)" << std::endl;
                // 验证通过：更新当前组件为融合后结果
                currentComponent = fusedComponent;
                currentComponentVol = fusedVol;
            }

            loftIndex++;
        }

        // ========== 步骤4：最终组件处理 ==========
        std::cout << "\n  Final Component Volume after all valid lofts fused: " << currentComponentVol << std::endl;
        // 绑定最终组件（无论是否有失败放样体，都保存当前融合结果）
        componentReplacementMap.Bind(componentId, currentComponent);

        if (!componentReplacementMap.IsBound(componentId)) {
            std::cerr << "Error: Failed to bind fused component " << componentId << " to replacement map" << std::endl;
        }
        // 新增验证：融合后的组件是否为实体
        if (currentComponent.ShapeType() != TopAbs_SOLID) {
            std::cerr << "Warning: Fused component " << componentId << " is not a solid (type: " << currentComponent.ShapeType() << ")" << std::endl;
        }

        // ========== 打印异常放样体日志 ==========
        std::cout << "  Global failed loft shapes count: " << failedLoftMap.Size() << std::endl;
        std::cout << "  Component " << componentId << " fusion completed" << std::endl;
    }


    //    std::cout << "\n==== Processing Component " << componentId << " ====" << std::endl;
    //    std::cout << "  Original Component: " << componentId << ", Number of Loft Shapes: " << loftShapes.Size() << std::endl;

    //    if (loftShapes.IsEmpty()) {
    //        std::cout << "  Component " << componentId << " has no loft shapes, skipping" << std::endl;
    //        continue;
    //    }

    //    // ========== 步骤1：计算原始组件体积 v1 ==========
    //    double v1 = CalculateShapeVolume(targetComponent);
    //    std::cout << "  Original Component Volume (v1): " << v1 << std::endl;

    //    // ========== 步骤2：计算所有放样体体积和 v2 ==========
    //    double v2 = 0.0;
    //    std::vector<double> singleLoftVolumes;  // 记录单个放样体体积（用于日志）
    //    for (NCollection_List<TopoDS_Shape>::Iterator loftIt(loftShapes); loftIt.More(); loftIt.Next()) {
    //        double loftVol = CalculateShapeVolume(loftIt.Value());
    //        singleLoftVolumes.push_back(loftVol);
    //        v2 += loftVol;
    //    }
    //    std::cout << "  Sum of All Loft Volumes (v2): " << v2 << std::endl;
    //    // 打印单个放样体体积（可选）
    //    for (size_t i = 0; i < singleLoftVolumes.size(); ++i) {
    //        std::cout << "    Loft Shape " << (i + 1) << " Volume: " << singleLoftVolumes[i] << std::endl;
    //    }

    //    // ========== 步骤3：合并所有放样体，验证 v3 ≈ v2 ==========
    //    TopoDS_Shape combinedLoft;
    //    double v3 = 0.0;
    //    double fusedLoftVolSum = 0.0; // 已成功融合的放样体体积和
    //    if (!loftShapes.IsEmpty()) {
    //        combinedLoft = loftShapes.First();
    //        fusedLoftVolSum = CalculateShapeVolume(combinedLoft);
    //        std::cout << "  Initial Loft Shape 1 Volume: " << fusedLoftVolSum << std::endl;

    //        int fusionCount = 0;
    //        int loftIndex = 2; // 放样体索引（从第二个开始）
    //        for (NCollection_List<TopoDS_Shape>::Iterator loftIt(loftShapes); loftIt.More(); loftIt.Next()) {
    //            if (loftIt.Value().IsSame(combinedLoft)) {
    //                loftIndex++;
    //                continue;
    //            }

    //            std::cout << "  Fusing Loft Shape " << (fusionCount + 1) << "/" << (loftShapes.Size() - 1) << std::endl;
    //            double currentLoftVol = CalculateShapeVolume(loftIt.Value());
    //            std::cout << "    Loft Shape " << loftIndex << " Volume (to fuse): " << currentLoftVol << std::endl;

    //            // 保存融合前的状态（关键：避免依赖fuser的Shape1/Shape2）
    //            TopoDS_Shape combinedLoftBeforeFusion = combinedLoft;
    //            BRepAlgoAPI_Fuse fuser(combinedLoft, loftIt.Value());

    //            if (fuser.IsDone()) {
    //                combinedLoft = fuser.Shape();

    //                // 实时计算融合后体积
    //                double currentCombinedVol = CalculateShapeVolume(combinedLoft);
    //                std::cout << "    After Fusion Volume: " << currentCombinedVol << std::endl;

    //                // 增量验证
    //                double expectedCurrentVol = fusedLoftVolSum + currentLoftVol;
    //                bool isIncrementalPass = ValidateVolume(
    //                    currentCombinedVol,
    //                    expectedCurrentVol,
    //                    "Loft Merging (Incremental) - Step " + std::to_string(fusionCount + 1),
    //                    componentId
    //                );

    //                // 验证失败：恢复状态 + 保存异常放样体
    //                if (!isIncrementalPass) {
    //                    std::cerr << "  Warning: Incremental volume validation failed for Loft Shape " << loftIndex
    //                        << ", skipping fusion of this loft" << std::endl;

    //                    // ✅ 修正：恢复到融合前的状态（直接使用提前保存的副本）
    //                    combinedLoft = combinedLoftBeforeFusion;

    //                    // 存入异常容器
    //                    if (!failedLoftMap.IsBound(componentId)) {
    //                        failedLoftMap.Bind(componentId, NCollection_List<TopoDS_Shape>());
    //                    }
    //                    failedLoftMap.ChangeFind(componentId).Append(loftIt.Value());

    //                    // 修正v2
    //                    v2 -= currentLoftVol;
    //                    std::cout << "  Corrected Sum of Loft Volumes (v2): " << v2 << std::endl;
    //                    loftIndex++;
    //                    continue;
    //                }

    //                // 验证通过：更新状态
    //                fusionCount++;
    //                fusedLoftVolSum = currentCombinedVol;
    //            }
    //            else {
    //                // 融合失败：保存异常放样体
    //                std::cerr << "  Warning: Failed to fuse loft shape " << loftIndex << ", skipping this loft" << std::endl;
    //                double failedVol = CalculateShapeVolume(loftIt.Value());

    //                if (!failedLoftMap.IsBound(componentId)) {
    //                    failedLoftMap.Bind(componentId, NCollection_List<TopoDS_Shape>());
    //                }
    //                failedLoftMap.ChangeFind(componentId).Append(loftIt.Value());

    //                v2 -= failedVol;
    //                std::cout << "  Corrected Sum of Loft Volumes (v2): " << v2 << std::endl;
    //            }
    //            loftIndex++;
    //        }

    //        // 最终体积计算与验证
    //        v3 = CalculateShapeVolume(combinedLoft);
    //        std::cout << "  Merged Loft Volume (v3): " << v3 << std::endl;
    //        ValidateVolume(v3, v2, "Loft Merging (Final)", componentId);
    //    }

    //    // ========== 步骤4：融合到原始组件，验证 v4 ≈ v1 + v3 ==========
    //    double v4 = 0.0;
    //    TopoDS_Shape finalComponent;
    //    std::cout << "  Fusing merged loft into original component..." << std::endl;
    //    BRepAlgoAPI_Fuse finalFuser(targetComponent, combinedLoft);
    //    if (finalFuser.IsDone()) {
    //        finalComponent = finalFuser.Shape();
    //        v4 = CalculateShapeVolume(finalComponent);
    //        std::cout << "  Final Merged Component Volume (v4): " << v4 << std::endl;
    //        // 验证 v4 ≈ v1 + v3
    //        double expectedV4 = v1 + v3;
    //        ValidateVolume(v4, expectedV4, "Final Component Fusion", componentId);
    //        // 绑定融合后的组件（原逻辑保留）
    //        componentReplacementMap.Bind(componentId, finalComponent);
    //    }
    //    else {
    //        std::cerr << "  Error: Final fusion failed for Component " << componentId << "!" << std::endl;
    //        // 融合失败时仍绑定原始组件（避免空值）
    //        componentReplacementMap.Bind(componentId, targetComponent);
    //        // 验证标记为失败
    //        ValidateVolume(0.0, v1 + v3, "Final Component Fusion (Failed)", componentId);
    //    }

    //    std::cout << "  Component " << componentId << " fusion completed" << std::endl;
    //}

    //    //std::cout << "处理组件 " << componentId << "，有 " << loftShapes.Size() << " 个放样体\n";

    //    if (loftShapes.IsEmpty()) {
    //        // std::cout << "组件 " << componentId << " 没有放样体，跳过\n";
    //        continue;
    //    }

    //    /*
    //    auto FixShape = [](const TopoDS_Shape& shape) -> TopoDS_Shape {
    //        ShapeFix_Shape fixer(shape);
    //        fixer.Perform();
    //        return fixer.Shape();
    //        };*/

    //        // 合并所有放样体
    //        //std::cout << "合并放样体...\n";
    //    TopoDS_Shape combinedLoft;
    //    if (!loftShapes.IsEmpty()) {
    //        combinedLoft = loftShapes.First();
    //        //std::cout << "初始放样体: " << combinedLoft.HashCode(INT_MAX) << "\n";

    //        int fusionCount = 0;
    //        for (NCollection_List<TopoDS_Shape>::Iterator loftIt(loftShapes); loftIt.More(); loftIt.Next()) {
    //            //TopoDS_Shape shapeToFuse = FixShape(loftIt.Value());
    //            if (loftIt.Value().IsSame(combinedLoft)) {
    //                //std::cout << "放样体 " << loftIt.Value().HashCode(INT_MAX)
    //                    //<< " 与当前合并体相同，跳过\n";

    //                /*
    //                // 保存当前融合结果到STEP文件
    //                std::string stepFilename = std::string(filePath) +
    //                    "fusion_step_" + std::to_string(componentId) +
    //                    "_" + std::to_string(fusionCount) + ".step";

    //                std::cout << "保存中间融合结果到: " << stepFilename << "\n";
    //                STEPControl_Writer stepWriter;
    //                stepWriter.Transfer(combinedLoft, STEPControl_AsIs);
    //                if (stepWriter.Write(stepFilename.c_str()) != IFSelect_RetDone) {
    //                    std::cerr << "警告: 中间STEP文件保存失败\n";
    //                }*/

    //                continue;
    //            }

    //            //std::cout << "融合放样体 " << loftIt.Value().HashCode(INT_MAX)
    //                //<< " 到 " << combinedLoft.HashCode(INT_MAX) << "\n";
    //            BRepAlgoAPI_Fuse fuser(combinedLoft, loftIt.Value());
    //            if (fuser.IsDone()) {
    //                combinedLoft = fuser.Shape();
    //                fusionCount++;
    //                //std::cout << "融合成功 (" << fusionCount << ")\n";

    //                /*
    //                // 保存当前融合结果到STEP文件
    //                std::string stepFilename = std::string(filePath) +
    //                    "fusion_step_" + std::to_string(componentId) +
    //                    "_" + std::to_string(fusionCount) + ".step";

    //                std::cout << "保存中间融合结果到: " << stepFilename << "\n";
    //                STEPControl_Writer stepWriter;
    //                stepWriter.Transfer(combinedLoft, STEPControl_AsIs);
    //                if (stepWriter.Write(stepFilename.c_str()) != IFSelect_RetDone) {
    //                    std::cerr << "警告: 中间STEP文件保存失败\n";
    //                }
    //                */

    //            }
    //            else {
    //                //std::cerr << "警告: 融合操作失败\n";

    //                // 将两个输入形状保存为一个复合形状
    //                TopoDS_Compound failedCompound;
    //                BRep_Builder builder;
    //                builder.MakeCompound(failedCompound);
    //                builder.Add(failedCompound, combinedLoft);
    //                builder.Add(failedCompound, loftIt.Value());

    //                /*
    //               // 保存失败的输入形状以供调试
    //               std::string failFilename = std::string(filePath) +
    //                   "fusion_failed_" + std::to_string(componentId) +
    //                   "_" + std::to_string(fusionCount) + ".step";

    //               STEPControl_Writer failWriter;
    //               failWriter.Transfer(failedCompound, STEPControl_AsIs);
    //               if (failWriter.Write(failFilename.c_str()) != IFSelect_RetDone) {
    //                   std::cerr << "警告: 失败案例保存失败\n";
    //               }
    //               */
    //            }
    //        }
    //        //std::cout << "完成合并，共执行 " << fusionCount << " 次融合\n";
    //    }

    //    //STEPControl_Writer preFuseWriter;
    //    //preFuseWriter.Transfer(targetComponent, STEPControl_AsIs);
    //    //preFuseWriter.Write("pre_fuse_component.step"); // 检查此文件是否有曲面

    //    // 将合并后的放样体与原始组件融合
    //    //std::cout << "将合并放样体与组件融合...\n";
    //    {

    //        BRepAlgoAPI_Fuse finalFuser(targetComponent, combinedLoft);
    //        /*
    //        std::string stepFilename = std::string(filePath) +
    //            "finalFuser_" + std::to_string(componentId) + ".step";

    //        //std::cout << "保存最终融合结果到: " << stepFilename << "\n";
    //        STEPControl_Writer stepWriter;
    //        stepWriter.Transfer(finalFuser, STEPControl_AsIs);
    //        if (stepWriter.Write(stepFilename.c_str()) != IFSelect_RetDone) {
    //            std::cerr << "警告: 最终STEP文件保存失败\n";
    //        }*/

    //        if (finalFuser.IsDone()) {
    //            componentReplacementMap.Bind(componentId, finalFuser.Shape());
    //            //std::cout << "组件 " << componentId << " 融合成功\n";
    //        }
    //        else {
    //            //std::cerr << "警告: 组件 " << componentId << " 融合失败\n";
    //        }
    //    }
    //}

    /*
    // 更新原始模型
    //std::cout << "\n=== 更新原始模型 ===\n";
    if (!componentReplacementMap.IsEmpty()) {
        //std::cout << "替换 " << componentReplacementMap.Size() << " 个组件\n";
        BRepTools_ReShape reshapper;
        for (NCollection_DataMap<Standard_Integer, TopoDS_Shape>::Iterator it(componentReplacementMap);
            it.More(); it.Next()) {
            reshapper.Replace(ID_Component(it.Key()), it.Value());
            //std::cout << "替换组件 " << it.Key().HashCode(INT_MAX) << "\n";
        }
        originModel = reshapper.Apply(originModel);
        //std::cout << "原始模型更新完成\n";
    }
    else {
        //std::cout << "没有组件需要替换\n";
    }*/

    r.componentReplacementMap = componentReplacementMap;

    std::cout << "++++++++++++++++" <<r.componentReplacementMap.Size() << std::endl;

    std::cout << "\n=== 处理完成 ===\n";
    std::cout << "共处理 " << processedFaces.size() << " 个面\n";
    std::cout << "平面处理: " << planarFaces.size() << " 个\n";
    std::cout << "锥形面处理: " << conicalFaces.size() << " 个\n";
}

// 扩展因子计算函数（组件包围盒优先 + 固定值兜底）
double CalculateExpansionFactor(
    Standard_Integer faceID,
    const NCollection_DataMap<Standard_Integer, Standard_Integer>& faceID_ComponentIDMap,
    const NCollection_DataMap<Standard_Integer, TopoDS_Shape>& ID_Component,
    const NCollection_DataMap<Standard_Integer, TopoDS_Face>& ID_FaceMap)
{
    // 优先级1：组件包围盒
    if (faceID_ComponentIDMap.IsBound(faceID)) {
        Standard_Integer componentId = faceID_ComponentIDMap.Find(faceID);
        if (ID_Component.IsBound(componentId)) {
            const TopoDS_Shape& component = ID_Component.Find(componentId);
            Bnd_Box compBBox;
            BRepBndLib::Add(component, compBBox);

            double squareExtent = compBBox.SquareExtent();
            if (squareExtent > Precision::Confusion() * Precision::Confusion()) {
                double expansion = sqrt(squareExtent) * 1.0;
                std::cout << "[扩展因子] 面 " << faceID << " 采用组件 " << componentId
                    << " 尺度: " << expansion << std::endl;
                return expansion;
            }
            else {
                std::cerr << "[Expansion Factor] Component " << componentId << " The scale is too small, use a minimum value" << std::endl;
            }
        }
        else {
            std::cerr << "[Expansion factor] surface " << faceID << " component " << componentId << " not found, use fallback value" << std::endl;
        }
    }
    // 优先级2：当前面的包围盒（可选增强）
    else if (ID_FaceMap.IsBound(faceID)) {
        const TopoDS_Face& face = ID_FaceMap.Find(faceID);
        Bnd_Box faceBBox;
        BRepBndLib::Add(face, faceBBox);

        double squareExtent = faceBBox.SquareExtent();
        if (squareExtent > Precision::Confusion() * Precision::Confusion()) {
            double expansion = sqrt(squareExtent) * 2.0; // 面尺度的2倍足够投影
            std::cout << "[Expansion factor] surface " << faceID << " adopting its own scale: " << expansion << std::endl;
            return expansion;
        }
    }
    // 优先级3：固定兜底值
    else {
        std::cerr << "[Expansion factor] surface " << faceID << " no component mapping and face does not exist, use a fallback value" << std::endl;
    }

    return 100.0; // 兜底值，可根据业务调整
}

//删除了originModel
void PerformAllFacesEx4(
    const std::vector<Standard_Integer>& faceIDs,
    std::vector<ResultAngle>& resultFaces,
    const NCollection_DataMap<Standard_Integer, ResultPair>& resultsParallel,
    const NCollection_DataMap<Standard_Integer, TopoDS_Face>& ID_FaceMap,
    const NCollection_DataMap<Standard_Integer, TopoDS_Face>& ID_coneFaceMap,
    const NCollection_DataMap<Standard_Integer, Standard_Integer>& faceID_ComponentIDMap,
    NCollection_DataMap<Standard_Integer, TopoDS_Shape>& ID_Component, // 改为非const，用于更新
    const char* filePath,
    bool isSeparate)
{
    // 输入验证
    std::cout << "\n=== 开始处理 ===\n";
    std::cout << "共有 " << faceIDs.size() << " 个面需要处理\n";
    std::cout << "ID_FaceMap 包含 " << ID_FaceMap.Size() << " 个面\n";

    if (faceIDs.empty() || ID_FaceMap.IsEmpty()) {
        std::cerr << "错误: 输入数据无效 - ";
        if (faceIDs.empty()) std::cerr << "faceIDs为空 ";
        if (ID_FaceMap.IsEmpty()) std::cerr << "ID_FaceMap为空";
        std::cerr << std::endl;
        return;
    }

    // 记录每个面参与的所有配对
    std::unordered_map<Standard_Integer, std::vector<const ResultAngle*>> faceToAllPairs;
    for (const ResultAngle& angleData : resultFaces) {
        faceToAllPairs[angleData.face1ID].push_back(&angleData);
        faceToAllPairs[angleData.face2ID].push_back(&angleData);
    }
    std::cout << "已建立面配对关系\n";

    // 计算放样体体积的函数
    auto ComputeLoftVolume = [](const TopoDS_Shape& loftShape) -> double {
        try {
            GProp_GProps volumeProps;
            BRepGProp::VolumeProperties(loftShape, volumeProps);
            double vol = std::abs(volumeProps.Mass());
            std::cout << "[体积计算] 放样体体积: " << vol << std::endl;
            return vol;
        }
        catch (...) {
            std::cerr << "放样错误\n";
            return 0.0;
        }
        };

    // 计算边长的函数
    auto CalculateEdgeLength = [](const TopoDS_Edge& edge) -> double {
        try {
            Standard_Real first, last;
            Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);
            if (curve.IsNull()) {
                std::cerr << "[边长计算] 警告: 曲线为空\n";
                return 0.0;
            }

            GProp_GProps lengthProps;
            BRepGProp::LinearProperties(edge, lengthProps);
            double len = lengthProps.Mass();
            std::cout << "[边长计算] 边长度: " << len << std::endl;
            return len;
        }
        catch (...) {
            std::cerr << "[边长计算] 错误: 计算边长失败\n";
            return 0.0;
        }
        };

    // 分类平面和锥形面
    std::vector<Standard_Integer> planarFaces, conicalFaces;
    for (const auto& faceID : faceIDs) {
        if (!ID_FaceMap.IsBound(faceID)) {
            std::cerr << "警告: 面 " << faceID << " 不在缓存中\n";
            continue;
        }

        const TopoDS_Face& face = ID_FaceMap.Find(faceID);
        TopLoc_Location loc;
        Handle(Geom_Surface) surface = BRep_Tool::Surface(face, loc);

        if (surface->DynamicType() == STANDARD_TYPE(Geom_Plane)) {
            planarFaces.push_back(faceID);
        }
        else if (surface->DynamicType() == STANDARD_TYPE(Geom_ConicalSurface)) {
            conicalFaces.push_back(faceID);
        }
    }

    std::cout << "共处理 " << planarFaces.size() << " 个平面, "
        << conicalFaces.size() << " 个锥形面\n";

    if (planarFaces.empty() && conicalFaces.empty()) {
        std::cerr << "警告: 没有面需要处理\n";
        return;
    }

    NCollection_DataMap<Standard_Integer, NCollection_List<TopoDS_Shape>> componentLoftsMap;
    std::unordered_set<Standard_Integer> processedFaces;

    // 平面处理部分
    const size_t PLANAR_BATCH_SIZE = 50;
    std::cout << "\n=== 开始处理平面 ===\n";
    std::cout << "批处理大小: " << PLANAR_BATCH_SIZE << "\n";
    std::cout << "总平面数: " << planarFaces.size() << "\n";

    for (size_t batchStart = 0; batchStart < planarFaces.size(); batchStart += PLANAR_BATCH_SIZE) {
        size_t batchEnd = std::min(batchStart + PLANAR_BATCH_SIZE, planarFaces.size());
        std::cout << "\n处理批处理: " << batchStart << " 到 " << (batchEnd - 1) << "\n";

        for (size_t i = batchStart; i < batchEnd; ++i) {
            Standard_Integer faceID = planarFaces[i];
            std::cout << "\n处理面 " << faceID << " (" << (i + 1) << "/" << planarFaces.size() << ")\n";

            if (processedFaces.find(faceID) != processedFaces.end()) {
                std::cout << "面 " << faceID << " 已处理，跳过\n";
                continue;
            }

            bool isParallelCase = resultsParallel.IsBound(faceID);
            Standard_Integer pairedFaceID = -1;

            if (isParallelCase) {
                // 平行面处理逻辑
                std::cout << "处理平行面情况\n";
                const ResultPair& pair = resultsParallel.Find(faceID);
                pairedFaceID = (pair.face1ID == faceID) ? pair.face2ID : pair.face1ID;
                std::cout << "配对面ID: " << pairedFaceID << "\n";

                if (!ID_FaceMap.IsBound(pairedFaceID)) {
                    std::cerr << "警告: 配对面ID " << pairedFaceID << " 未找到，跳过\n";
                    continue;
                }

                if (processedFaces.find(pairedFaceID) != processedFaces.end()) {
                    std::cout << "配对面 " << pairedFaceID << " 已处理，跳过\n";
                    continue;
                }

                const TopoDS_Face& face1 = ID_FaceMap.Find(faceID);
                const TopoDS_Face& face2 = ID_FaceMap.Find(pairedFaceID);

                // 修复线框
                std::cout << "修复线框...\n";
                TopoDS_Wire wire1, wire2;
                {
                    TopoDS_Wire outerWire = BRepTools::OuterWire(face1);
                    ShapeFix_Wire fixer;
                    fixer.Load(outerWire);
                    fixer.Perform();
                    wire1 = fixer.Wire();
                    std::cout << "面 " << faceID << " 线框修复完成\n";
                }
                {
                    TopoDS_Wire outerWire = BRepTools::OuterWire(face2);
                    ShapeFix_Wire fixer;
                    fixer.Load(outerWire);
                    fixer.Perform();
                    wire2 = fixer.Wire();
                    std::cout << "面 " << pairedFaceID << " 线框修复完成\n";
                }

                // 生成放样体
                std::cout << "生成放样体...\n";
                TopoDS_Shape loftShape;
                try {
                    BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
                    loftGenerator.AddWire(wire1);
                    loftGenerator.AddWire(wire2);
                    loftGenerator.SetMaxDegree(5);
                    loftGenerator.SetParType(Approx_ChordLength);
                    loftGenerator.CheckCompatibility(Standard_True);
                    loftGenerator.Build();

                    if (!loftGenerator.IsDone()) {
                        throw Standard_Failure("放样失败");
                    }
                    loftShape = loftGenerator.Shape();
                    std::cout << "放样体生成成功\n";
                    double vol = ComputeLoftVolume(loftShape);
                    std::cout << "放样体体积: " << vol << "\n";
                }
                catch (...) {
                    std::cerr << "警告: 平行面放样操作失败，跳过\n";
                    continue;
                }

                if (isSeparate) {
                    std::string stepFilename = std::string(filePath) +
                        "solid_" + std::to_string(faceID) + ".step";
                    std::cout << "导出STEP文件: " << stepFilename << "\n";
                    STEPControl_Writer stepWriter;
                    stepWriter.Transfer(loftShape, STEPControl_AsIs);
                    stepWriter.Write(stepFilename.c_str());
                }

                // 确定目标组件ID
                Standard_Integer targetComponentId = -1;
                if (faceID_ComponentIDMap.IsBound(faceID)) {
                    targetComponentId = faceID_ComponentIDMap.Find(faceID);
                }
                else if (faceID_ComponentIDMap.IsBound(pairedFaceID)) {
                    targetComponentId = faceID_ComponentIDMap.Find(pairedFaceID);
                }

                if (targetComponentId != -1) {
                    std::cout << "目标组件ID: " << targetComponentId << "\n";
                    if (!componentLoftsMap.IsBound(targetComponentId)) {
                        componentLoftsMap.Bind(targetComponentId, NCollection_List<TopoDS_Shape>());
                    }
                    componentLoftsMap(targetComponentId).Append(loftShape);
                    std::cout << "放样体添加到组件 " << targetComponentId << "\n";
                }

                processedFaces.insert(faceID);
                processedFaces.insert(pairedFaceID);
            }
            else {
                // 非平行面处理 - 新逻辑
                std::cout << "处理非平行面情况\n";
                auto it = faceToAllPairs.find(faceID);
                if (it == faceToAllPairs.end()) {
                    std::cerr << "警告: 面 " << faceID << " 没有相邻配对\n";
                    continue;
                }

                const std::vector<const ResultAngle*>& angleDatas = it->second;
                std::vector<std::pair<TopoDS_Shape, Standard_Integer>> allLofts;

                for (const ResultAngle* angleData : angleDatas) {
                    Standard_Integer adjacentFaceID = (angleData->face1ID == faceID) ?
                        angleData->face2ID : angleData->face1ID;
                    std::cout << "\n处理相邻面 " << adjacentFaceID << "\n";

                    if (processedFaces.find(adjacentFaceID) != processedFaces.end()) {
                        std::cout << "相邻面 " << adjacentFaceID << " 已处理，跳过\n";
                        continue;
                    }

                    if (!ID_FaceMap.IsBound(adjacentFaceID)) {
                        std::cerr << "警告: 面ID " << adjacentFaceID << " 未找到，跳过\n";
                        continue;
                    }

                    const TopoDS_Face& targetFace = ID_FaceMap.Find(faceID);
                    const TopoDS_Face& adjacentFace = ID_FaceMap.Find(adjacentFaceID);

                    // 查找共同边
                    std::cout << "查找共同边...\n";
                    TopoDS_Edge commonEdge;
                    {
                        TopTools_IndexedMapOfShape targetEdges, adjacentEdges;
                        TopExp::MapShapes(targetFace, TopAbs_EDGE, targetEdges);
                        TopExp::MapShapes(adjacentFace, TopAbs_EDGE, adjacentEdges);

                        for (int i = 1; i <= targetEdges.Size(); i++) {
                            if (adjacentEdges.Contains(targetEdges(i))) {
                                commonEdge = TopoDS::Edge(targetEdges(i));
                                break;
                            }
                        }
                    }

                    if (commonEdge.IsNull()) {
                        std::cerr << "警告: 面 " << faceID << " 和 " << adjacentFaceID << " 没有共同边，跳过\n";
                        continue;
                    }
                    std::cout << "找到共同边\n";

                    // 查找对面边
                    std::cout << "查找对面边...\n";
                    TopoDS_Edge oppositeEdge;
                    {
                        TopExp_Explorer vertexExp(commonEdge, TopAbs_VERTEX);
                        TopoDS_Vertex vertex1 = TopoDS::Vertex(vertexExp.Current());
                        vertexExp.Next();
                        TopoDS_Vertex vertex2 = TopoDS::Vertex(vertexExp.Current());

                        TopExp_Explorer edgeExp(targetFace, TopAbs_EDGE);
                        for (; edgeExp.More(); edgeExp.Next()) {
                            const TopoDS_Edge& currentEdge = TopoDS::Edge(edgeExp.Current());
                            if (currentEdge.IsSame(commonEdge)) continue;

                            bool isConnected = false;
                            TopExp_Explorer currentEdgeVertexExp(currentEdge, TopAbs_VERTEX);
                            for (; currentEdgeVertexExp.More(); currentEdgeVertexExp.Next()) {
                                const TopoDS_Vertex& currentVertex = TopoDS::Vertex(currentEdgeVertexExp.Current());
                                if (currentVertex.IsSame(vertex1) || currentVertex.IsSame(vertex2)) {
                                    isConnected = true;
                                    break;
                                }
                            }

                            if (!isConnected) {
                                oppositeEdge = currentEdge;
                                break;
                            }
                        }
                    }

                    if (oppositeEdge.IsNull()) {
                        std::cerr << "警告: 无法为面 " << faceID << " 找到对面边，跳过\n";
                        continue;
                    }
                    std::cout << "找到对面边\n";

                    // 查找投影面
                    std::cout << "查找投影面...\n";
                    TopoDS_Face projectionFace;
                    if (faceID_ComponentIDMap.IsBound(faceID)) {
                        Standard_Integer componentID = faceID_ComponentIDMap.Find(faceID);
                        const TopoDS_Shape& component = ID_Component.Find(componentID);

                        TopTools_IndexedMapOfShape componentFaces;
                        TopExp::MapShapes(component, TopAbs_FACE, componentFaces);

                        for (int i = 1; i <= componentFaces.Size(); i++) {
                            const TopoDS_Face& candidateFace = TopoDS::Face(componentFaces(i));
                            if (candidateFace.IsSame(targetFace)) continue;

                            TopTools_IndexedMapOfShape candidateEdges;
                            TopExp::MapShapes(candidateFace, TopAbs_EDGE, candidateEdges);

                            for (int j = 1; j <= candidateEdges.Size(); j++) {
                                if (candidateEdges(j).IsSame(oppositeEdge)) {
                                    projectionFace = candidateFace;
                                    break;
                                }
                            }
                            if (!projectionFace.IsNull()) break;
                        }
                    }

                    if (projectionFace.IsNull()) {
                        std::cerr << "警告: 无法为面 " << faceID << " 找到投影面，跳过\n";
                        continue;
                    }
                    std::cout << "找到投影面\n";

                    // 修复目标线框
                    std::cout << "修复目标线框...\n";
                    TopoDS_Wire targetWire;
                    {
                        TopoDS_Wire outerWire = BRepTools::OuterWire(targetFace);
                        ShapeFix_Wire targetFixer;
                        targetFixer.Load(outerWire);
                        targetFixer.FixConnected();
                        targetFixer.Perform();
                        targetWire = targetFixer.Wire();
                    }

                    Handle(Geom_Plane) projPlane = Handle(Geom_Plane)::DownCast(BRep_Tool::Surface(projectionFace));
                    if (projPlane.IsNull()) {
                        std::cerr << "警告: 投影面不是平面，跳过\n";
                        continue;
                    }
                    std::cout << "投影面验证为平面\n";

                    // 创建大平面（使用组件级扩展因子）
                    std::cout << "创建大平面...\n";
                    BRepBuilderAPI_MakeFace largePlane;
                    {
                        double expansionFactor = CalculateExpansionFactor(faceID, faceID_ComponentIDMap, ID_Component, ID_FaceMap);
                        gp_Pln planeGeometry = projPlane->Pln();
                        gp_Pnt center = planeGeometry.Location();
                        gp_Pnt corner1 = center.Translated(gp_Vec(-expansionFactor, -expansionFactor, 0));
                        gp_Pnt corner2 = center.Translated(gp_Vec(expansionFactor, expansionFactor, 0));
                        largePlane = BRepBuilderAPI_MakeFace(planeGeometry, corner1.X(), corner2.X(), corner1.Y(), corner2.Y());
                        std::cout << "大平面创建完成（扩展因子: " << expansionFactor << "）\n";
                    }

                    // 生成投影线框
                    std::cout << "生成投影线框...\n";
                    TopoDS_Wire projectedWire;
                    try {
                        BRepProj_Projection projector(targetWire, largePlane.Face(),
                            projPlane->Axis().Direction().Reversed());

                        BRepBuilderAPI_MakeWire wireMaker;
                        for (; projector.More(); projector.Next()) {
                            wireMaker.Add(projector.Current());
                        }
                        projectedWire = wireMaker.Wire();

                        ShapeFix_Wire projFixer;
                        projFixer.Load(projectedWire);
                        projFixer.FixConnected();
                        projFixer.Perform();
                        projectedWire = projFixer.Wire();
                        std::cout << "投影线框生成完成\n";

                        if (!CheckAndAlignWireDirection(targetWire, projectedWire)) {
                            std::cerr << "警告: 无法校正线框方向，跳过\n";
                            continue;
                        }
                    }
                    catch (...) {
                        std::cerr << "警告: 投影线框生成失败，跳过\n";
                        continue;
                    }

                    // 生成放样体
                    std::cout << "尝试生成放样体...\n";
                    try {
                        TopoDS_Shape loftShape;
                        {
                            BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
                            loftGenerator.AddWire(targetWire);
                            loftGenerator.AddWire(projectedWire);
                            loftGenerator.SetMaxDegree(5);
                            loftGenerator.SetParType(Approx_ChordLength);
                            loftGenerator.CheckCompatibility(Standard_True);
                            loftGenerator.Build();

                            if (!loftGenerator.IsDone()) {
                                throw Standard_Failure("放样失败");
                            }
                            loftShape = loftGenerator.Shape();
                            std::cout << "放样体生成成功\n";
                        }

                        double currentVolume = ComputeLoftVolume(loftShape);
                        std::cout << "放样体体积: " << currentVolume << "\n";
                        std::cout << "面 " << faceID << " 和 " << adjacentFaceID
                            << " 之间的放样体体积: " << currentVolume << "\n";

                        // 记录所有放样体
                        allLofts.emplace_back(loftShape, adjacentFaceID);
                        std::cout << "放样体添加到候选列表\n";
                    }
                    catch (...) {
                        std::cerr << "警告: 放样操作失败，跳过\n";
                    }
                }

                // 比较所有放样体体积并决定最终保存格式
                if (!allLofts.empty()) {
                    std::cout << "\n=== 放样体比较 ===\n";

                    // 计算所有放样体的体积
                    std::vector<std::pair<TopoDS_Shape, double>> loftVolumes;
                    for (auto& loftInfo : allLofts) {
                        double vol = ComputeLoftVolume(loftInfo.first);
                        loftVolumes.emplace_back(loftInfo.first, vol);
                    }

                    // 找出最大体积
                    auto maxLoftV = std::max_element(loftVolumes.begin(), loftVolumes.end(),
                        [](const auto& a, const auto& b) {
                            return a.second < b.second;
                        });

                    double maxVolume = maxLoftV->second;

                    // 输出比较结果
                    std::cout << "\n=== 面 " << faceID << " 的体积比较 ===\n";
                    for (size_t i = 0; i < loftVolumes.size(); ++i) {
                        std::cout << "相邻面 " << allLofts[i].second
                            << " - 体积: " << loftVolumes[i].second
                            << (loftVolumes[i].second == maxVolume ? " (最大)" : "") << "\n";
                    }

                    // 输出最终选择
                    auto maxLoftIt = std::max_element(allLofts.begin(), allLofts.end(),
                        [&ComputeLoftVolume](const auto& a, const auto& b) {
                            return ComputeLoftVolume(a.first) < ComputeLoftVolume(b.first);
                        });

                    std::cout << "\n选择面 " << maxLoftIt->second
                        << " 的放样体 (最大体积: " << maxVolume << ")\n";

                    // 保存最佳放样体为STEP
                    if (isSeparate) {
                        std::string stepFilename = std::string(filePath) +
                            "solid_" + std::to_string(faceID) + ".step";
                        std::cout << "导出最佳放样体STEP文件: " << stepFilename << "\n";
                        STEPControl_Writer stepWriter;
                        stepWriter.Transfer(maxLoftIt->first, STEPControl_AsIs);
                        stepWriter.Write(stepFilename.c_str());
                    }

                    // 将最佳放样体加入组件
                    if (faceID_ComponentIDMap.IsBound(faceID)) {
                        Standard_Integer targetComponentId = faceID_ComponentIDMap.Find(faceID);
                        if (!componentLoftsMap.IsBound(targetComponentId)) {
                            componentLoftsMap.Bind(targetComponentId, NCollection_List<TopoDS_Shape>());
                        }
                        componentLoftsMap(targetComponentId).Append(maxLoftIt->first);
                        std::cout << "最佳放样体添加到组件 " << targetComponentId << "\n";
                    }

                    // 标记面为已处理
                    processedFaces.insert(faceID);
                    processedFaces.insert(maxLoftIt->second);
                    std::cout << "标记面 " << faceID << " 和 " << maxLoftIt->second << " 为已处理\n";
                }
                else {
                    std::cerr << "警告: 面 " << faceID << " 处理失败\n";
                }
            }
        }
    }

    // 锥形面处理部分
    const size_t CONICAL_BATCH_SIZE = 30;
    std::cout << "\n=== 开始处理锥形面 ===\n";
    std::cout << "总锥形面数: " << conicalFaces.size() << "\n";

    for (size_t batchStart = 0; batchStart < conicalFaces.size(); batchStart += CONICAL_BATCH_SIZE) {
        size_t batchEnd = std::min(batchStart + CONICAL_BATCH_SIZE, conicalFaces.size());

        for (size_t i = batchStart; i < batchEnd; ++i) {
            Standard_Integer conefaceID = conicalFaces[i];
            std::cout << "\n处理锥形面 " << conefaceID << " (" << (i + 1) << "/" << conicalFaces.size() << ")\n";

            if (processedFaces.find(conefaceID) != processedFaces.end()) {
                std::cout << "锥形面 " << conefaceID << " 已处理，跳过\n";
                continue;
            }

            if (!ID_coneFaceMap.IsBound(conefaceID)) {
                std::cerr << "警告: 锥形面ID " << conefaceID << " 未找到，跳过\n";
                continue;
            }

            const TopoDS_Face& coneFace = ID_coneFaceMap.Find(conefaceID);
            Handle(Geom_Surface) surface = BRep_Tool::Surface(coneFace);

            if (!surface->IsKind(STANDARD_TYPE(Geom_ConicalSurface))) {
                std::cerr << "警告: 面 " << conefaceID << " 不是锥形面，跳过\n";
                continue;
            }

            Handle(Geom_ConicalSurface) coneSurface = Handle(Geom_ConicalSurface)::DownCast(surface);
            gp_Dir axisDir = coneSurface->Axis().Direction();
            std::cout << "锥形面轴方向: (" << axisDir.X() << ", " << axisDir.Y() << ", " << axisDir.Z() << ")\n";

            // 查找弧边
            std::cout << "查找弧边...\n";
            std::vector<TopoDS_Edge> arcEdges;
            {
                TopExp_Explorer edgeExplorer(coneFace, TopAbs_EDGE);
                while (edgeExplorer.More()) {
                    const TopoDS_Edge& edge = TopoDS::Edge(edgeExplorer.Current());
                    Standard_Real first, last;
                    Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);
                    if (!curve.IsNull() && curve->IsKind(STANDARD_TYPE(Geom_Circle))) {
                        arcEdges.push_back(edge);
                    }
                    edgeExplorer.Next();
                }
            }

            if (arcEdges.empty()) {
                std::cerr << "警告: 锥形面 " << conefaceID << " 没有弧边，跳过\n";
                continue;
            }
            std::cout << "找到 " << arcEdges.size() << " 条弧边\n";

            // 修复目标线框
            std::cout << "修复目标线框...\n";
            TopoDS_Wire targetWire;
            {
                TopoDS_Wire outerWire = BRepTools::OuterWire(coneFace);
                ShapeFix_Wire wireFixer;
                wireFixer.Load(outerWire);
                wireFixer.Perform();
                targetWire = wireFixer.Wire();
            }

            // 确定投影平面
            std::cout << "确定投影平面...\n";
            Handle(Geom_Plane) projPlane;
            if (arcEdges.size() == 2) {
                std::cout << "两条弧边情况\n";
                double len1 = CalculateEdgeLength(arcEdges[0]);
                double len2 = CalculateEdgeLength(arcEdges[1]);
                std::cout << "弧边长度: " << len1 << " 和 " << len2 << "\n";
                TopoDS_Edge shortArc = (len1 < len2) ? arcEdges[0] : arcEdges[1];

                Standard_Real arcFirst, arcLast;
                Handle(Geom_Curve) shortArcCurve = BRep_Tool::Curve(shortArc, arcFirst, arcLast);
                Handle(Geom_Circle) shortArcCircle = Handle(Geom_Circle)::DownCast(shortArcCurve);
                if (!shortArcCircle.IsNull()) {
                    projPlane = new Geom_Plane(shortArcCircle->Position());
                    std::cout << "从短弧创建投影平面\n";
                }
            }
            else if (arcEdges.size() == 1) {
                std::cout << "单条弧边情况\n";
                projPlane = new Geom_Plane(coneSurface->Apex(), axisDir.Reversed());
                std::cout << "从顶点创建投影平面\n";
            }

            if (projPlane.IsNull()) {
                std::cerr << "错误: 无法为锥形面 " << conefaceID << " 创建投影平面\n";
                continue;
            }
            std::cout << "投影平面创建成功\n";

            // 创建大平面（使用组件级扩展因子）
            std::cout << "创建大平面...\n";
            BRepBuilderAPI_MakeFace largePlane;
            {
                double expansionFactor = CalculateExpansionFactor(conefaceID, faceID_ComponentIDMap, ID_Component, ID_FaceMap);
                gp_Pln planeGeometry = projPlane->Pln();
                gp_Pnt center = planeGeometry.Location();
                double actualExpansion = (arcEdges.size() == 1) ? expansionFactor * 1.5 : expansionFactor;
                actualExpansion *= ID_Component.Size();
                std::cout << "实际扩展因子: " << actualExpansion << "\n";
                gp_Pnt corner1 = center.Translated(gp_Vec(-actualExpansion, -actualExpansion, 0));
                gp_Pnt corner2 = center.Translated(gp_Vec(actualExpansion, actualExpansion, 0));
                largePlane = BRepBuilderAPI_MakeFace(planeGeometry, corner1.X(), corner2.X(), corner1.Y(), corner2.Y());
                std::cout << "大平面创建完成\n";
            }

            // 生成投影线框
            std::cout << "生成投影线框...\n";
            TopoDS_Wire projectedWire;
            try {
                gp_Dir projDir = (arcEdges.size() == 1) ?
                    axisDir.Reversed() :
                    projPlane->Axis().Direction().Reversed();
                std::cout << "投影方向: (" << projDir.X() << ", " << projDir.Y() << ", " << projDir.Z() << ")\n";

                {
                    BRepProj_Projection projector(targetWire, largePlane.Face(), projDir);
                    BRepBuilderAPI_MakeWire wireMaker;
                    for (; projector.More(); projector.Next()) {
                        wireMaker.Add(projector.Current());
                    }
                    projectedWire = wireMaker.Wire();
                }

                {
                    ShapeFix_Wire projFixer;
                    projFixer.Load(projectedWire);
                    projFixer.FixConnected();
                    projFixer.Perform();
                    projectedWire = projFixer.Wire();
                }
                std::cout << "投影线框生成完成\n";

                if (!CheckAndAlignWireDirection(targetWire, projectedWire)) {
                    std::cerr << "警告: 无法对齐线框方向，跳过\n";
                    continue;
                }
            }
            catch (...) {
                std::cerr << "警告: 投影线框生成失败，跳过\n";
                continue;
            }

            // 生成放样体
            std::cout << "尝试生成放样体...\n";
            try {
                TopoDS_Shape loftShape;
                {
                    BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
                    loftGenerator.AddWire(targetWire);
                    loftGenerator.AddWire(projectedWire);

                    if (arcEdges.size() == 1) {
                        loftGenerator.SetMaxDegree(3);
                        std::cout << "设置最大次数为3\n";
                    }
                    else {
                        loftGenerator.SetMaxDegree(5);
                        std::cout << "设置最大次数为5\n";
                    }
                    loftGenerator.SetParType(Approx_ChordLength);

                    loftGenerator.Build();
                    if (!loftGenerator.IsDone()) {
                        throw Standard_Failure("放样失败");
                    }
                    loftShape = loftGenerator.Shape();
                    std::cout << "放样体生成成功\n";
                }

                if (isSeparate) {
                    std::string filename = std::string(filePath) +
                        "solid_" + std::to_string(conefaceID) + ".step";
                    std::cout << "导出STEP文件: " << filename << "\n";
                    STEPControl_Writer stepWriter;
                    stepWriter.Transfer(loftShape, STEPControl_AsIs);
                    stepWriter.Write(filename.c_str());
                }

                if (faceID_ComponentIDMap.IsBound(conefaceID)) {
                    Standard_Integer componentId = faceID_ComponentIDMap.Find(conefaceID);
                    if (!componentLoftsMap.IsBound(componentId)) {
                        componentLoftsMap.Bind(componentId, NCollection_List<TopoDS_Shape>());
                    }
                    componentLoftsMap(componentId).Append(loftShape);
                    std::cout << "放样体添加到组件 " << componentId << "\n";
                }

                processedFaces.insert(conefaceID);
                std::cout << "标记锥形面 " << conefaceID << " 为已处理\n";
            }
            catch (...) {
                std::cerr << "警告: 放样操作失败，跳过\n";
            }
        }
    }

    // 融合放样体到原始组件（直接更新ID_Component）
    std::cout << "\n=== Merging Loft Shapes into Original Components (with Volume Validation) ===" << std::endl;
    std::cout << "待处理组件数: " << componentLoftsMap.Size() << std::endl;

    for (NCollection_DataMap<Standard_Integer, NCollection_List<TopoDS_Shape>>::Iterator it(componentLoftsMap);
        it.More(); it.Next()) {
        Standard_Integer componentId = it.Key();

        // 检查组件是否存在
        if (!ID_Component.IsBound(componentId)) {
            std::cerr << "警告: 组件 " << componentId << " 不存在，跳过融合" << std::endl;
            continue;
        }

        const NCollection_List<TopoDS_Shape>& loftShapes = it.Value();
        std::cout << "\n==== Processing Component " << componentId << " ====" << std::endl;
        std::cout << "  Original Component: " << componentId << ", Number of Loft Shapes: " << loftShapes.Size() << std::endl;

        if (loftShapes.IsEmpty()) {
            std::cout << "  Component " << componentId << " has no loft shapes， skipping" << std::endl;
            continue;
        }

        // 初始化：当前组件为原始组件
        TopoDS_Shape currentComponent = ID_Component.Find(componentId);
        double currentComponentVol = CalculateShapeVolume(currentComponent);
        std::cout << "  Initial Original Component Volume (v1): " << currentComponentVol << std::endl;

        // 遍历每个放样体，逐个与当前组件融合
        int loftIndex = 1;
        for (NCollection_List<TopoDS_Shape>::Iterator loftIt(loftShapes); loftIt.More(); loftIt.Next()) {
            const TopoDS_Shape& currentLoft = loftIt.Value();
            double loftVol = CalculateShapeVolume(currentLoft);
            std::cout << "\n  Processing Loft Shape " << loftIndex << "/" << loftShapes.Size() << std::endl;
            std::cout << "    Current Component Volume (v1): " << currentComponentVol << std::endl;
            std::cout << "    Current Loft Volume (v2): " << loftVol << std::endl;

            // 保存融合前的组件状态
            TopoDS_Shape componentBeforeFusion = currentComponent;
            double componentVolBeforeFusion = currentComponentVol;

            // 融合当前放样体与当前组件
            BRepAlgoAPI_Fuse fuser(currentComponent, currentLoft);
            if (!fuser.IsDone()) {
                std::cerr << "  Warning: Failed to fuse Loft Shape " << loftIndex << " with component， skipping this loft" << std::endl;
                failedLoftMap.Append(currentLoft);
                loftIndex++;
                continue;
            }

            // 计算融合后体积并验证
            TopoDS_Shape fusedComponent = fuser.Shape();
            double fusedVol = CalculateShapeVolume(fusedComponent);
            std::cout << "    Fused Component Volume (v3): " << fusedVol << std::endl;

            // 验证：v3 ≈ v1 + v2
            double expectedVol = currentComponentVol + loftVol;
            bool isValidationPass = ValidateVolume(
                fusedVol,
                expectedVol,
                loftVol,
                "Loft Fusion - Step " + std::to_string(loftIndex),
                componentId
            );

            // 验证结果处理
            if (!isValidationPass) {
                std::cerr << "  Warning: Volume validation failed for Loft Shape " << loftIndex
                    << "， skipping fusion of this loft" << std::endl;
                // 恢复融合前的组件状态
                currentComponent = componentBeforeFusion;
                currentComponentVol = componentVolBeforeFusion;
                // 存入异常容器
                failedLoftMap.Append(currentLoft);
            }
            else {
                std::cout << "  Success: Loft Shape " << loftIndex << " fused to component (volume validation passed)" << std::endl;
                // 验证通过：更新当前组件为融合后结果
                currentComponent = fusedComponent;
                currentComponentVol = fusedVol;
            }

            loftIndex++;
        }

        // 直接更新ID_Component中的组件映射（核心改动②）
        std::cout << "\n  Final Component Volume after all valid lofts fused: " << currentComponentVol << std::endl;

        // 移除旧映射，绑定新的融合后组件
        if (ID_Component.IsBound(componentId)) {
            ID_Component.UnBind(componentId);
        }
        ID_Component.Bind(componentId, currentComponent);

        BRepTools::Write(ID_Component.Find(componentId), ("test_" + std::to_string(componentId) + ".brep").c_str());
        BRepTools::Write(ID_Component.Find(6000001), ("test_" + std::to_string(6000001) + ".brep").c_str());
        //BRepTools::Write(ID_Component.Find(6000000), ("test_" + std::to_string(6000000) + ".brep").c_str());

        // 验证：融合后的组件是否为实体
        if (currentComponent.ShapeType() != TopAbs_SOLID) {
            std::cerr << "Warning: Fused component " << componentId << " is not a solid (type: " << currentComponent.ShapeType() << ")" << std::endl;
        }

        std::cout << "  Global failed loft shapes count: " << failedLoftMap.Size() << std::endl;
        std::cout << "  Component " << componentId << " fusion completed" << std::endl;
    }

    // 清理无用变量（原componentReplacementMap相关代码已删除）
    //r.componentReplacementMap.Clear(); // 若不需要可直接删除
    std::cout << "\n=== 处理完成 ===\n";
    std::cout << "共处理 " << processedFaces.size() << " 个面\n";
    std::cout << "平面处理: " << planarFaces.size() << " 个\n";
    std::cout << "锥形面处理: " << conicalFaces.size() << " 个\n";
}

// 辅助函数1：根据子节点ID查找其父节点（递归遍历JSON树）
const TreeNode* FindParentNode(const TreeNode& currentNode, int childId) {
    // 遍历当前节点的所有子节点
    for (const auto& child : currentNode.children) {
        if (child->id == childId) {
            // 找到子节点，返回当前节点作为父节点
            return &currentNode;
        }
        // 递归查找子节点的子节点
        const TreeNode* parent = FindParentNode(*child, childId);
        if (parent != nullptr) {
            return parent;
        }
    }
    // 未找到父节点
    return nullptr;
}

// 辅助函数2：根据ID查找节点（递归遍历JSON树）
const TreeNode* FindNodeById(const TreeNode& rootNode, int targetId) {
    if (rootNode.id == targetId) {
        return &rootNode;
    }
    for (const auto& child : rootNode.children) {
        const TreeNode* found = FindNodeById(*child, targetId);
        if (found != nullptr) {
            return found;
        }
    }
    return nullptr;
}

// 核心递归处理父节点的函数（适配无parent指针）
void ProcessParentComponent(
    int componentId,
    const TreeNode& rootNode,  // 传入根节点，用于查找父节点
    NCollection_DataMap<Standard_Integer, TopoDS_Shape>& ID_Component,
    TopTools_ListOfShape& failedLoftMap,
    double loftVolume) {

    // 1. 查找当前组件的父节点
    const TreeNode* parentNode = FindParentNode(rootNode, componentId);
    if (parentNode == nullptr) {
        std::cout << "  Component " << componentId << " 无父节点，停止递归" << std::endl;
        return;
    }
    int parentComponentId = parentNode->id;
    std::cout << "\n=== 递归处理父节点 " << parentComponentId << " ===" << std::endl;

    // 2. 检查父节点是否有几何形状
    if (!ID_Component.IsBound(parentComponentId)) {
        std::cerr << "  父节点 " << parentComponentId << " 无几何形状，跳过递归处理" << std::endl;
        return;
    }

    // 3. 获取父节点原始形状和当前子组件形状
    TopoDS_Shape parentShape = ID_Component.Find(parentComponentId);
    TopoDS_Shape childShape = ID_Component.Find(componentId);
    double parentVol = CalculateShapeVolume(parentShape);
    double childVol = CalculateShapeVolume(childShape);

    std::cout << "  父节点 " << parentComponentId << " 原始体积: " << parentVol << std::endl;
    std::cout << "  子组件 " << componentId << " 新增体积: " << loftVolume << std::endl;

    double fusedParentVol; 
    double expectedParentVol;

    // 4. 融合父节点与子组件（更新父节点几何）
    TopoDS_Shape fusedParentShape;
    if (parentShape.ShapeType() == TopAbs_COMPOUND) {
        // 父组件是装配体：添加子组件几何，而非融合（保留层级）
        BRep_Builder builder;
        TopoDS_Compound newCompound;
        builder.MakeCompound(newCompound);
        // 复制原有父组件的几何
        for (TopExp_Explorer exp(parentShape, TopAbs_SOLID); exp.More(); exp.Next()) {
            builder.Add(newCompound, exp.Current());
        }
        // 添加子组件几何（作为装配体的子零件）
        builder.Add(newCompound, childShape);
        fusedParentShape = newCompound;

        fusedParentVol = CalculateShapeVolume(fusedParentShape);
        expectedParentVol = parentVol + childVol;
    }
    else {
        // 父组件是实体：正常融合
        BRepAlgoAPI_Fuse parentFuser(parentShape, childShape);
        fusedParentShape = parentFuser.Shape();

        fusedParentVol = CalculateShapeVolume(fusedParentShape);
        expectedParentVol = parentVol + loftVolume;
    }

    std::cout << "  父节点融合后体积: " << fusedParentVol << " (预期: " << expectedParentVol << ")" << std::endl;

    bool isParentValidationPass = ValidateVolume(
        fusedParentVol,
        expectedParentVol,
        loftVolume,
        "Parent Component Fusion - ID: " + std::to_string(parentComponentId),
        parentComponentId
    );

    // 6. 验证结果处理
    if (!isParentValidationPass) {
        std::cerr << "  Warning: Parent Node " << parentComponentId << " Volume verification failed, skip update" << std::endl;
        failedLoftMap.Append(childShape);
        return;
    }

    // 7. 更新父节点几何
    ID_Component.UnBind(parentComponentId);
    ID_Component.Bind(parentComponentId, fusedParentShape);
    std::cout << "  Parent Node " << parentComponentId << " Geometry updated, new volume: " << fusedParentVol << std::endl;

    // 8. 递归处理祖父节点（将父节点作为新的子组件，继续查找其父节点）
    ProcessParentComponent(parentComponentId, rootNode, ID_Component, failedLoftMap, loftVolume);
}

void ProcessParentComponentEx(
    int componentId,
    const TreeNode& rootNode,
    NCollection_DataMap<Standard_Integer, TopoDS_Shape>& ID_Component,
    double inputLoftVolume, // 重命名：明确是输入的初始体积（仅用于日志）
    const TopTools_ListOfShape& loftShapes) {

    // 前置校验：空列表直接返回
    if (loftShapes.IsEmpty()) {
        std::cout << "  Component " << componentId << " 无待融合的放样体，跳过父节点处理" << std::endl;
        return;
    }

    // 1. 查找当前组件的父节点
    const TreeNode* parentNode = FindParentNode(rootNode, componentId);
    if (parentNode == nullptr) {
        std::cout << "  Component " << componentId << " 无父节点，停止递归" << std::endl;
        // 记录所有待融合放样体为失败
        for (TopTools_ListOfShape::Iterator it(loftShapes); it.More(); it.Next()) {
            //failedLoftMap.Append(it.Value());
        }
        return;
    }
    int parentComponentId = parentNode->id;
    std::cout << "\n=== 递归处理父节点 " << parentComponentId << "（层级融合放样形状）===" << std::endl;

    // 2. 检查父节点几何是否存在
    if (!ID_Component.IsBound(parentComponentId)) {
        std::cerr << "  父节点 " << parentComponentId << " 无几何形状，跳过递归处理" << std::endl;
        // 记录所有待融合放样体为失败
        for (TopTools_ListOfShape::Iterator it(loftShapes); it.More(); it.Next()) {
            //failedLoftMap.Append(it.Value());
        }
        return;
    }

    // 3. 获取父/子节点几何 + 基础体积
    TopoDS_Shape parentShape = ID_Component.Find(parentComponentId);
    TopoDS_Shape childShape = ID_Component.IsBound(componentId) ? ID_Component.Find(componentId) : TopoDS_Shape();

    double parentVol = CalculateShapeVolume(parentShape);
    double childVol = childShape.IsNull() ? 0.0 : CalculateShapeVolume(childShape);
    std::cout << "  父节点 " << parentComponentId << " 原始体积: " << parentVol << std::endl;
    std::cout << "  待融合放样形状数量: " << loftShapes.Extent() << std::endl;
    std::cout << "  子组件 " << componentId << " 体积: " << childVol << std::endl;
    std::cout << "  输入的初始放样体总容积: " << inputLoftVolume << std::endl;

    // ========== 核心修正1：精准计算「实际融合的放样体体积」 ==========
    // 初始化：成功融合的放样体列表+体积
    TopTools_ListOfShape successfulParentLofts;
    double actualFusedLoftVol = 0.0; // 仅统计成功融合的放样体体积（关键！）

    // 初始化融合后几何
    TopoDS_Shape fusedParentShape = parentShape;
    double fusedParentVol = parentVol;
    double expectedParentVol = parentVol + childVol; // 初始预期体积（不含放样体）
    // ==============================================================

    // 4. 层级融合逻辑：逐个融合+精准体积统计
    if (!loftShapes.IsEmpty()) {
        //if (parentShape.ShapeType() == TopAbs_COMPOUND) {
            /*
            // 场景1：父节点是装配体 → 逐个添加+体积累加
            std::cout << "TopAbs_COMPOUND" << std::endl;
            BRep_Builder builder;
            TopoDS_Compound newCompound;
            builder.MakeCompound(newCompound);

            // 步骤1：复制父装配体原有SOLID
            for (TopExp_Explorer exp(parentShape, TopAbs_SOLID); exp.More(); exp.Next()) {
                builder.Add(newCompound, exp.Current());
            }

            // 步骤2：逐个融合放样体（容错+体积精准统计）
            TopTools_ListOfShape tempFailedLofts;
            for (TopTools_ListOfShape::Iterator it(loftShapes); it.More(); it.Next()) {
                const TopoDS_Shape& loftShape = it.Value();
                if (loftShape.IsNull()) {
                    tempFailedLofts.Append(loftShape);
                    std::cerr << "Skip empty layout bodies" << std::endl;
                    continue;
                }

                // 计算当前放样体的实际体积
                double currentLoftVol = CalculateShapeVolume(loftShape);
                std::cout << "  处理单个放样体，体积: " << currentLoftVol << std::endl;

                try {
                    // 装配体添加放样体
                    builder.Add(newCompound, loftShape);
                    // 成功：记录列表+累加体积
                    successfulParentLofts.Append(loftShape);
                    actualFusedLoftVol += currentLoftVol;
                    std::cout << "  ✅ 父装配体成功添加该放样体，累计成功体积: " << actualFusedLoftVol << std::endl;
                }
                catch (...) {
                    // 失败：仅记录，不累加体积
                    tempFailedLofts.Append(loftShape);
                    std::cerr << "Father assembly failed to add the layout body, skip" << std::endl;
                    continue;
                }
            }

            
            // 步骤3：添加子组件
            if (!childShape.IsNull()) {
                builder.Add(newCompound, childShape);
            }

            // 更新融合后几何+体积
            fusedParentShape = newCompound;
            fusedParentVol = CalculateShapeVolume(fusedParentShape);

            // ========== 核心修正2：预期体积 = 父体积 + 成功放样体体积 + 子体积 ==========
            expectedParentVol = parentVol + actualFusedLoftVol;
            // ======================================================================

            // 收集当前失败的放样体
            for (TopTools_ListOfShape::Iterator it(tempFailedLofts); it.More(); it.Next()) {
                //failedLoftMap.Append(it.Value());
            }
            */
            //continue;
        //}
        //else {
            std::cout << "实体" << std::endl;
            // 场景2：父节点是实体 → 逐个布尔融合+体积累加
            TopoDS_Shape tempFusedShape = parentShape;
            TopTools_ListOfShape tempFailedLofts;

            for (TopTools_ListOfShape::Iterator it(loftShapes); it.More(); it.Next()) {
                const TopoDS_Shape& loftShape = it.Value();
                if (loftShape.IsNull()) {
                    tempFailedLofts.Append(loftShape);
                    std::cerr << " Skip empty layout bodies" << std::endl;
                    continue;
                }

                // 计算当前放样体的实际体积
                double currentLoftVol = CalculateShapeVolume(loftShape);
                std::cout << "  处理单个放样体，体积: " << currentLoftVol << std::endl;

                // 布尔融合
                BRepAlgoAPI_Fuse fuser(tempFusedShape, loftShape);
                if (!fuser.IsDone() || fuser.Shape().IsNull()) {
                    // 失败：记录+跳过
                    tempFailedLofts.Append(loftShape);
                    std::cerr << "  ❌ 父实体融合该放样体失败，跳过" << std::endl;
                    continue;
                }

                // 成功：更新几何+记录体积
                tempFusedShape = fuser.Shape();
                successfulParentLofts.Append(loftShape);
                actualFusedLoftVol += currentLoftVol;
                std::cout << "  ✅ 父实体成功融合该放样体，累计成功体积: " << actualFusedLoftVol << std::endl;
            }

            // 融合子组件
            if (!childShape.IsNull()) {
                BRepAlgoAPI_Fuse fuser(tempFusedShape, childShape);
                if (fuser.IsDone() && !fuser.Shape().IsNull()) {
                    tempFusedShape = fuser.Shape();
                }
            }

            // 更新融合后几何+体积
            fusedParentShape = tempFusedShape;
            fusedParentVol = CalculateShapeVolume(fusedParentShape);

            // ========== 核心修正2：预期体积精准计算 ==========
            expectedParentVol = parentVol + actualFusedLoftVol;
            // ===============================================

            // 收集当前失败的放样体
            for (TopTools_ListOfShape::Iterator it(tempFailedLofts); it.More(); it.Next()) {
                //failedLoftMap.Append(it.Value());
            }
      //  }
    }

    // 5. 体积验证（预期值与实际融合体积完全匹配）
    std::cout << "\n=== 体积验证 ===" << std::endl;
    std::cout << "  实际融合的放样体体积总和: " << actualFusedLoftVol << std::endl;
    std::cout << "  父节点融合后实际体积: " << fusedParentVol << std::endl;
    std::cout << "  父节点融合后预期体积: " << expectedParentVol << std::endl;

    bool isValidationPass = ValidateVolume(
        fusedParentVol,
        expectedParentVol,
        actualFusedLoftVol, // 传递实际融合的放样体体积（而非原始值）
        "Parent Component Fusion - ID: " + std::to_string(parentComponentId),
        parentComponentId
    );

    // 6. 验证失败处理
    if (!isValidationPass) {
        std::cerr << "  父节点 " << parentComponentId << " 体积验证失败，跳过更新+终止递归" << std::endl;
        // 仅记录当前成功融合的放样体为失败（回滚）
        for (TopTools_ListOfShape::Iterator it(successfulParentLofts); it.More(); it.Next()) {
            //failedLoftMap.Append(it.Value());
        }
        if (!childShape.IsNull()) {
            //failedLoftMap.Append(childShape);
        }
        return;
    }

    // 7. 更新ID_Component（验证通过）
    if (ID_Component.IsBound(parentComponentId)) {
        ID_Component.UnBind(parentComponentId);
    }
    ID_Component.Bind(parentComponentId, fusedParentShape);
    std::cout << "ID_Component updated: Parent node " << parentComponentId << "Bind new geometry (volume: " << fusedParentVol << ")" << std::endl;

    // 8. 递归处理祖父节点：传递「成功融合的放样体+实际体积」
    if (!successfulParentLofts.IsEmpty()) {
        std::cout << "  递归处理祖父节点，传递成功融合的放样体数量: " << successfulParentLofts.Extent() << "，体积: " << actualFusedLoftVol << std::endl;
        ProcessParentComponentEx(
            parentComponentId,
            rootNode,
            ID_Component,
            actualFusedLoftVol, // 传递实际融合的体积（关键！）
            successfulParentLofts // 仅传递成功的放样体
        );
    }
    else {
        std::cout << "  无成功融合的放样体，终止祖父节点递归" << std::endl;
    }
}

// ========== 主函数修改 ==========
void PerformAllFacesEx5(
    const std::vector<Standard_Integer>& faceIDs,
    std::vector<ResultAngle>& resultFaces,
    const NCollection_DataMap<Standard_Integer, ResultPair>& resultsParallel,
    const NCollection_DataMap<Standard_Integer, TopoDS_Face>& ID_FaceMap,
    const NCollection_DataMap<Standard_Integer, TopoDS_Face>& ID_coneFaceMap,
    const NCollection_DataMap<Standard_Integer, Standard_Integer>& faceID_ComponentIDMap,
    NCollection_DataMap<Standard_Integer, TopoDS_Shape>& ID_Component, // 改为非const，用于更新
    const char* filePath,
    bool isSeparate,
    const std::unique_ptr<TreeNode>& jsonRoot // 新增参数：JSON装配树根节点
) {
    // 输入验证
    std::cout << "\n=== 开始处理 ===\n";
    std::cout << "共有 " << faceIDs.size() << " 个面需要处理\n";
    std::cout << "ID_FaceMap 包含 " << ID_FaceMap.Size() << " 个面\n";

    if (faceIDs.empty() || ID_FaceMap.IsEmpty()) {
        std::cerr << "错误: 输入数据无效 - ";
        if (faceIDs.empty()) std::cerr << "faceIDs为空 ";
        if (ID_FaceMap.IsEmpty()) std::cerr << "ID_FaceMap为空";
        std::cerr << std::endl;
        return;
    }

    // 新增：验证jsonRoot有效性
    if (!jsonRoot) {
        std::cerr << "Warning: jsonRoot is empty, the recursive processing function of the parent node will be disabled" << std::endl;
    }

    // 记录每个面参与的所有配对
    std::unordered_map<Standard_Integer, std::vector<const ResultAngle*>> faceToAllPairs;
    for (const ResultAngle& angleData : resultFaces) {
        faceToAllPairs[angleData.face1ID].push_back(&angleData);
        faceToAllPairs[angleData.face2ID].push_back(&angleData);
    }
    std::cout << "已建立面配对关系\n";

    // 计算放样体体积的函数
    auto ComputeLoftVolume = [](const TopoDS_Shape& loftShape) -> double {
        try {
            GProp_GProps volumeProps;
            BRepGProp::VolumeProperties(loftShape, volumeProps);
            double vol = std::abs(volumeProps.Mass());
            std::cout << "[体积计算] 放样体体积: " << vol << std::endl;
            return vol;
        }
        catch (...) {
            std::cerr << "放样错误\n";
            return 0.0;
        }
        };

    // 计算边长的函数
    auto CalculateEdgeLength = [](const TopoDS_Edge& edge) -> double {
        try {
            Standard_Real first, last;
            Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);
            if (curve.IsNull()) {
                std::cerr << "[边长计算] 警告: 曲线为空\n";
                return 0.0;
            }

            GProp_GProps lengthProps;
            BRepGProp::LinearProperties(edge, lengthProps);
            double len = lengthProps.Mass();
            std::cout << "[边长计算] 边长度: " << len << std::endl;
            return len;
        }
        catch (...) {
            std::cerr << "[边长计算] 错误: 计算边长失败\n";
            return 0.0;
        }
        };

    // 分类平面和锥形面
    std::vector<Standard_Integer> planarFaces, conicalFaces;
    for (const auto& faceID : faceIDs) {
        if (!ID_FaceMap.IsBound(faceID)) {
            std::cerr << "警告: 面 " << faceID << " 不在缓存中\n";
            continue;
        }

        const TopoDS_Face& face = ID_FaceMap.Find(faceID);
        TopLoc_Location loc;
        Handle(Geom_Surface) surface = BRep_Tool::Surface(face, loc);

        if (surface->DynamicType() == STANDARD_TYPE(Geom_Plane)) {
            planarFaces.push_back(faceID);
        }
        else if (surface->DynamicType() == STANDARD_TYPE(Geom_ConicalSurface)) {
            conicalFaces.push_back(faceID);
        }
    }

    std::cout << "共处理 " << planarFaces.size() << " 个平面, "
        << conicalFaces.size() << " 个锥形面\n";

    if (planarFaces.empty() && conicalFaces.empty()) {
        std::cerr << "警告: 没有面需要处理\n";
        return;
    }

    NCollection_DataMap<Standard_Integer, NCollection_List<TopoDS_Shape>> componentLoftsMap;
    std::unordered_set<Standard_Integer> processedFaces;

    // 平面处理部分（原逻辑不变）
    const size_t PLANAR_BATCH_SIZE = 50;
    std::cout << "\n=== 开始处理平面 ===\n";
    std::cout << "批处理大小: " << PLANAR_BATCH_SIZE << "\n";
    std::cout << "总平面数: " << planarFaces.size() << "\n";

    for (size_t batchStart = 0; batchStart < planarFaces.size(); batchStart += PLANAR_BATCH_SIZE) {
        size_t batchEnd = std::min(batchStart + PLANAR_BATCH_SIZE, planarFaces.size());
        std::cout << "\n处理批处理: " << batchStart << " 到 " << (batchEnd - 1) << "\n";

        for (size_t i = batchStart; i < batchEnd; ++i) {
            Standard_Integer faceID = planarFaces[i];
            std::cout << "\n处理面 " << faceID << " (" << (i + 1) << "/" << planarFaces.size() << ")\n";

            if (processedFaces.find(faceID) != processedFaces.end()) {
                std::cout << "面 " << faceID << " 已处理，跳过\n";
                continue;
            }

            bool isParallelCase = resultsParallel.IsBound(faceID);
            Standard_Integer pairedFaceID = -1;

            if (isParallelCase) {
                // 平行面处理逻辑（原逻辑不变）
                std::cout << "处理平行面情况\n";
                const ResultPair& pair = resultsParallel.Find(faceID);
                pairedFaceID = (pair.face1ID == faceID) ? pair.face2ID : pair.face1ID;
                std::cout << "配对面ID: " << pairedFaceID << "\n";

                if (!ID_FaceMap.IsBound(pairedFaceID)) {
                    std::cerr << "警告: 配对面ID " << pairedFaceID << " 未找到，跳过\n";
                    continue;
                }

                if (processedFaces.find(pairedFaceID) != processedFaces.end()) {
                    std::cout << "配对面 " << pairedFaceID << " 已处理，跳过\n";
                    continue;
                }

                const TopoDS_Face& face1 = ID_FaceMap.Find(faceID);
                const TopoDS_Face& face2 = ID_FaceMap.Find(pairedFaceID);

                // 修复线框
                std::cout << "修复线框...\n";
                TopoDS_Wire wire1, wire2;
                {
                    TopoDS_Wire outerWire = BRepTools::OuterWire(face1);
                    ShapeFix_Wire fixer;
                    fixer.Load(outerWire);
                    fixer.Perform();
                    wire1 = fixer.Wire();
                    std::cout << "面 " << faceID << " 线框修复完成\n";
                }
                {
                    TopoDS_Wire outerWire = BRepTools::OuterWire(face2);
                    ShapeFix_Wire fixer;
                    fixer.Load(outerWire);
                    fixer.Perform();
                    wire2 = fixer.Wire();
                    std::cout << "面 " << pairedFaceID << " 线框修复完成\n";
                }

                // 生成放样体
                std::cout << "生成放样体...\n";
                TopoDS_Shape loftShape;
                try {
                    BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
                    loftGenerator.AddWire(wire1);
                    loftGenerator.AddWire(wire2);
                    loftGenerator.SetMaxDegree(5);
                    loftGenerator.SetParType(Approx_ChordLength);
                    loftGenerator.CheckCompatibility(Standard_True);
                    loftGenerator.Build();

                    if (!loftGenerator.IsDone()) {
                        throw Standard_Failure("放样失败");
                    }
                    loftShape = loftGenerator.Shape();
                    std::cout << "放样体生成成功\n";
                    double vol = ComputeLoftVolume(loftShape);
                    std::cout << "放样体体积: " << vol << "\n";
                }
                catch (...) {
                    std::cerr << "警告: 平行面放样操作失败，跳过\n";
                    continue;
                }

                if (isSeparate) {
                    std::string stepFilename = std::string(filePath) +
                        "solid_" + std::to_string(faceID) + ".step";
                    std::cout << "导出STEP文件: " << stepFilename << "\n";
                    STEPControl_Writer stepWriter;
                    stepWriter.Transfer(loftShape, STEPControl_AsIs);
                    stepWriter.Write(stepFilename.c_str());
                }

                // 确定目标组件ID
                Standard_Integer targetComponentId = -1;
                if (faceID_ComponentIDMap.IsBound(faceID)) {
                    targetComponentId = faceID_ComponentIDMap.Find(faceID);
                }
                else if (faceID_ComponentIDMap.IsBound(pairedFaceID)) {
                    targetComponentId = faceID_ComponentIDMap.Find(pairedFaceID);
                }

                if (targetComponentId != -1) {
                    std::cout << "目标组件ID: " << targetComponentId << "\n";
                    if (!componentLoftsMap.IsBound(targetComponentId)) {
                        componentLoftsMap.Bind(targetComponentId, NCollection_List<TopoDS_Shape>());
                    }
                    componentLoftsMap(targetComponentId).Append(loftShape);
                    std::cout << "放样体添加到组件 " << targetComponentId << "\n";
                }

                processedFaces.insert(faceID);
                processedFaces.insert(pairedFaceID);
            }
            else {
                // 非平行面处理逻辑（原逻辑不变）
                std::cout << "处理非平行面情况\n";
                auto it = faceToAllPairs.find(faceID);
                if (it == faceToAllPairs.end()) {
                    std::cerr << "警告: 面 " << faceID << " 没有相邻配对\n";
                    continue;
                }

                const std::vector<const ResultAngle*>& angleDatas = it->second;
                std::vector<std::pair<TopoDS_Shape, Standard_Integer>> allLofts;

                for (const ResultAngle* angleData : angleDatas) {
                    Standard_Integer adjacentFaceID = (angleData->face1ID == faceID) ?
                        angleData->face2ID : angleData->face1ID;
                    std::cout << "\n处理相邻面 " << adjacentFaceID << "\n";

                    if (processedFaces.find(adjacentFaceID) != processedFaces.end()) {
                        std::cout << "相邻面 " << adjacentFaceID << " 已处理，跳过\n";
                        continue;
                    }

                    if (!ID_FaceMap.IsBound(adjacentFaceID)) {
                        std::cerr << "警告: 面ID " << adjacentFaceID << " 未找到，跳过\n";
                        continue;
                    }

                    const TopoDS_Face& targetFace = ID_FaceMap.Find(faceID);
                    const TopoDS_Face& adjacentFace = ID_FaceMap.Find(adjacentFaceID);

                    // 查找共同边
                    std::cout << "查找共同边...\n";
                    TopoDS_Edge commonEdge;
                    {
                        TopTools_IndexedMapOfShape targetEdges, adjacentEdges;
                        TopExp::MapShapes(targetFace, TopAbs_EDGE, targetEdges);
                        TopExp::MapShapes(adjacentFace, TopAbs_EDGE, adjacentEdges);

                        for (int i = 1; i <= targetEdges.Size(); i++) {
                            if (adjacentEdges.Contains(targetEdges(i))) {
                                commonEdge = TopoDS::Edge(targetEdges(i));
                                break;
                            }
                        }
                    }

                    if (commonEdge.IsNull()) {
                        std::cerr << "警告: 面 " << faceID << " 和 " << adjacentFaceID << " 没有共同边，跳过\n";
                        continue;
                    }
                    std::cout << "找到共同边\n";

                    // 查找对面边
                    std::cout << "查找对面边...\n";
                    TopoDS_Edge oppositeEdge;
                    {
                        TopExp_Explorer vertexExp(commonEdge, TopAbs_VERTEX);
                        TopoDS_Vertex vertex1 = TopoDS::Vertex(vertexExp.Current());
                        vertexExp.Next();
                        TopoDS_Vertex vertex2 = TopoDS::Vertex(vertexExp.Current());

                        TopExp_Explorer edgeExp(targetFace, TopAbs_EDGE);
                        for (; edgeExp.More(); edgeExp.Next()) {
                            const TopoDS_Edge& currentEdge = TopoDS::Edge(edgeExp.Current());
                            if (currentEdge.IsSame(commonEdge)) continue;

                            bool isConnected = false;
                            TopExp_Explorer currentEdgeVertexExp(currentEdge, TopAbs_VERTEX);
                            for (; currentEdgeVertexExp.More(); currentEdgeVertexExp.Next()) {
                                const TopoDS_Vertex& currentVertex = TopoDS::Vertex(currentEdgeVertexExp.Current());
                                if (currentVertex.IsSame(vertex1) || currentVertex.IsSame(vertex2)) {
                                    isConnected = true;
                                    break;
                                }
                            }

                            if (!isConnected) {
                                oppositeEdge = currentEdge;
                                break;
                            }
                        }
                    }

                    if (oppositeEdge.IsNull()) {
                        std::cerr << "警告: 无法为面 " << faceID << " 找到对面边，跳过\n";
                        continue;
                    }
                    std::cout << "找到对面边\n";

                    // 查找投影面
                    std::cout << "查找投影面...\n";
                    TopoDS_Face projectionFace;
                    if (faceID_ComponentIDMap.IsBound(faceID)) {
                        Standard_Integer componentID = faceID_ComponentIDMap.Find(faceID);
                        const TopoDS_Shape& component = ID_Component.Find(componentID);

                        TopTools_IndexedMapOfShape componentFaces;
                        TopExp::MapShapes(component, TopAbs_FACE, componentFaces);

                        for (int i = 1; i <= componentFaces.Size(); i++) {
                            const TopoDS_Face& candidateFace = TopoDS::Face(componentFaces(i));
                            if (candidateFace.IsSame(targetFace)) continue;

                            TopTools_IndexedMapOfShape candidateEdges;
                            TopExp::MapShapes(candidateFace, TopAbs_EDGE, candidateEdges);

                            for (int j = 1; j <= candidateEdges.Size(); j++) {
                                if (candidateEdges(j).IsSame(oppositeEdge)) {
                                    projectionFace = candidateFace;
                                    break;
                                }
                            }
                            if (!projectionFace.IsNull()) break;
                        }
                    }

                    if (projectionFace.IsNull()) {
                        std::cerr << "警告: 无法为面 " << faceID << " 找到投影面，跳过\n";
                        continue;
                    }
                    std::cout << "找到投影面\n";

                    // 修复目标线框
                    std::cout << "修复目标线框...\n";
                    TopoDS_Wire targetWire;
                    {
                        TopoDS_Wire outerWire = BRepTools::OuterWire(targetFace);
                        ShapeFix_Wire targetFixer;
                        targetFixer.Load(outerWire);
                        targetFixer.FixConnected();
                        targetFixer.Perform();
                        targetWire = targetFixer.Wire();
                    }

                    Handle(Geom_Plane) projPlane = Handle(Geom_Plane)::DownCast(BRep_Tool::Surface(projectionFace));
                    if (projPlane.IsNull()) {
                        std::cerr << "警告: 投影面不是平面，跳过\n";
                        continue;
                    }
                    std::cout << "投影面验证为平面\n";

                    // 创建大平面（使用组件级扩展因子）
                    std::cout << "创建大平面...\n";
                    BRepBuilderAPI_MakeFace largePlane;
                    {
                        double expansionFactor = CalculateExpansionFactor(faceID, faceID_ComponentIDMap, ID_Component, ID_FaceMap);
                        expansionFactor *= ID_Component.Size();//重要
                        std::cout << "实际扩展因子: " << expansionFactor << "\n";
                        gp_Pln planeGeometry = projPlane->Pln();
                        gp_Pnt center = planeGeometry.Location();
                        gp_Pnt corner1 = center.Translated(gp_Vec(-expansionFactor, -expansionFactor, 0));
                        gp_Pnt corner2 = center.Translated(gp_Vec(expansionFactor, expansionFactor, 0));
                        largePlane = BRepBuilderAPI_MakeFace(planeGeometry, corner1.X(), corner2.X(), corner1.Y(), corner2.Y());
                        std::cout << "大平面创建完成（扩展因子: " << expansionFactor << "）\n";
                    }

                    // 生成投影线框
                    std::cout << "生成投影线框...\n";
                    TopoDS_Wire projectedWire;
                    try {
                        BRepProj_Projection projector(targetWire, largePlane.Face(),
                            projPlane->Axis().Direction().Reversed());

                        BRepBuilderAPI_MakeWire wireMaker;
                        for (; projector.More(); projector.Next()) {
                            wireMaker.Add(projector.Current());
                        }
                        projectedWire = wireMaker.Wire();

                        ShapeFix_Wire projFixer;
                        projFixer.Load(projectedWire);
                        projFixer.FixConnected();
                        projFixer.Perform();
                        projectedWire = projFixer.Wire();
                        std::cout << "投影线框生成完成\n";

                        if (!CheckAndAlignWireDirection(targetWire, projectedWire)) {
                            std::cerr << "警告: 无法校正线框方向，跳过\n";
                            continue;
                        }
                    }
                    catch (...) {
                        std::cerr << "警告: 投影线框生成失败，跳过\n";
                        continue;
                    }

                    // 生成放样体
                    std::cout << "尝试生成放样体...\n";
                    try {
                        TopoDS_Shape loftShape;
                        {
                            BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
                            loftGenerator.AddWire(targetWire);
                            loftGenerator.AddWire(projectedWire);
                            loftGenerator.SetMaxDegree(5);
                            loftGenerator.SetParType(Approx_ChordLength);
                            loftGenerator.CheckCompatibility(Standard_True);
                            loftGenerator.Build();

                            if (!loftGenerator.IsDone()) {
                                throw Standard_Failure("放样失败");
                            }
                            loftShape = loftGenerator.Shape();
                            std::cout << "放样体生成成功\n";
                        }

                        double currentVolume = ComputeLoftVolume(loftShape);
                        std::cout << "放样体体积: " << currentVolume << "\n";
                        std::cout << "面 " << faceID << " 和 " << adjacentFaceID
                            << " 之间的放样体体积: " << currentVolume << "\n";

                        // 记录所有放样体
                        allLofts.emplace_back(loftShape, adjacentFaceID);
                        std::cout << "放样体添加到候选列表\n";
                    }
                    catch (...) {
                        std::cerr << "警告: 放样操作失败，跳过\n";
                    }
                }

                // 比较所有放样体体积并决定最终保存格式
                if (!allLofts.empty()) {
                    std::cout << "\n=== 放样体比较 ===\n";

                    // 计算所有放样体的体积
                    std::vector<std::pair<TopoDS_Shape, double>> loftVolumes;
                    for (auto& loftInfo : allLofts) {
                        double vol = ComputeLoftVolume(loftInfo.first);
                        loftVolumes.emplace_back(loftInfo.first, vol);
                    }

                    // 找出最大体积
                    auto maxLoftV = std::max_element(loftVolumes.begin(), loftVolumes.end(),
                        [](const auto& a, const auto& b) {
                            return a.second < b.second;
                        });

                    double maxVolume = maxLoftV->second;

                    // 输出比较结果
                    std::cout << "\n=== 面 " << faceID << " 的体积比较 ===\n";
                    for (size_t i = 0; i < loftVolumes.size(); ++i) {
                        std::cout << "相邻面 " << allLofts[i].second
                            << " - 体积: " << loftVolumes[i].second
                            << (loftVolumes[i].second == maxVolume ? " (最大)" : "") << "\n";
                    }

                    // 输出最终选择
                    auto maxLoftIt = std::max_element(allLofts.begin(), allLofts.end(),
                        [&ComputeLoftVolume](const auto& a, const auto& b) {
                            return ComputeLoftVolume(a.first) < ComputeLoftVolume(b.first);
                        });

                    std::cout << "\n选择面 " << maxLoftIt->second
                        << " 的放样体 (最大体积: " << maxVolume << ")\n";

                    // 保存最佳放样体为STEP
                    if (isSeparate) {
                        std::string stepFilename = std::string(filePath) +
                            "solid_" + std::to_string(faceID) + ".step";
                        std::cout << "导出最佳放样体STEP文件: " << stepFilename << "\n";
                        STEPControl_Writer stepWriter;
                        stepWriter.Transfer(maxLoftIt->first, STEPControl_AsIs);
                        stepWriter.Write(stepFilename.c_str());
                    }

                    // 将最佳放样体加入组件
                    if (faceID_ComponentIDMap.IsBound(faceID)) {
                        Standard_Integer targetComponentId = faceID_ComponentIDMap.Find(faceID);
                        if (!componentLoftsMap.IsBound(targetComponentId)) {
                            componentLoftsMap.Bind(targetComponentId, NCollection_List<TopoDS_Shape>());
                        }
                        componentLoftsMap(targetComponentId).Append(maxLoftIt->first);
                        std::cout << "最佳放样体添加到组件 " << targetComponentId << "\n";
                    }

                    // 标记面为已处理
                    processedFaces.insert(faceID);
                    processedFaces.insert(maxLoftIt->second);
                    std::cout << "标记面 " << faceID << " 和 " << maxLoftIt->second << " 为已处理\n";
                }
                else {
                    std::cerr << "警告: 面 " << faceID << " 处理失败\n";
                }
            }
        }
    }

    // 锥形面处理部分（原逻辑不变）
    const size_t CONICAL_BATCH_SIZE = 30;
    std::cout << "\n=== 开始处理锥形面 ===\n";
    std::cout << "总锥形面数: " << conicalFaces.size() << "\n";

    for (size_t batchStart = 0; batchStart < conicalFaces.size(); batchStart += CONICAL_BATCH_SIZE) {
        size_t batchEnd = std::min(batchStart + CONICAL_BATCH_SIZE, conicalFaces.size());

        for (size_t i = batchStart; i < batchEnd; ++i) {
            Standard_Integer conefaceID = conicalFaces[i];
            std::cout << "\n处理锥形面 " << conefaceID << " (" << (i + 1) << "/" << conicalFaces.size() << ")\n";

            if (processedFaces.find(conefaceID) != processedFaces.end()) {
                std::cout << "锥形面 " << conefaceID << " 已处理，跳过\n";
                continue;
            }

            if (!ID_coneFaceMap.IsBound(conefaceID)) {
                std::cerr << "警告: 锥形面ID " << conefaceID << " 未找到，跳过\n";
                continue;
            }

            const TopoDS_Face& coneFace = ID_coneFaceMap.Find(conefaceID);
            Handle(Geom_Surface) surface = BRep_Tool::Surface(coneFace);

            if (!surface->IsKind(STANDARD_TYPE(Geom_ConicalSurface))) {
                std::cerr << "警告: 面 " << conefaceID << " 不是锥形面，跳过\n";
                continue;
            }

            Handle(Geom_ConicalSurface) coneSurface = Handle(Geom_ConicalSurface)::DownCast(surface);
            gp_Dir axisDir = coneSurface->Axis().Direction();
            std::cout << "锥形面轴方向: (" << axisDir.X() << ", " << axisDir.Y() << ", " << axisDir.Z() << ")\n";

            /*
            // 查找弧边
            std::cout << "查找弧边...\n";
            std::vector<TopoDS_Edge> arcEdges;
            {
                TopExp_Explorer edgeExplorer(coneFace, TopAbs_EDGE);
                while (edgeExplorer.More()) {
                    const TopoDS_Edge& edge = TopoDS::Edge(edgeExplorer.Current());
                    Standard_Real first, last;
                    Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);
                    if (!curve.IsNull() && curve->IsKind(STANDARD_TYPE(Geom_Circle))) {
                        arcEdges.push_back(edge);
                    }
                    edgeExplorer.Next();
                }
            }*/

            /**/
            std::cout << "新的查找弧边...\n";
            std::vector<TopoDS_Edge> arcEdges;
            {
                TopExp_Explorer edgeExplorer(coneFace, TopAbs_EDGE);
                // OCCT默认精度，用于过滤极短的无效边
                Standard_Real tol = Precision::Confusion();
                while (edgeExplorer.More()) {
                    const TopoDS_Edge& edge = TopoDS::Edge(edgeExplorer.Current());
                    Standard_Real first, last;
                    Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);

                    if (curve.IsNull()) {
                        edgeExplorer.Next();
                        continue;
                    }

                    // 解析TrimmedCurve的底层基准曲线（兼容修剪后的曲线）
                    Handle(Geom_Curve) realCurve = curve;
                    if (curve->IsKind(STANDARD_TYPE(Geom_TrimmedCurve))) {
                        Handle(Geom_TrimmedCurve) trimmedCurve = Handle(Geom_TrimmedCurve)::DownCast(curve);
                        realCurve = trimmedCurve->BasisCurve(); // 取底层原始曲线
                    }

                    // 核心修改：非直线边全部视为弧边（彻底对齐FaceAttribute1）
                    bool isArc = !realCurve->IsKind(STANDARD_TYPE(Geom_Line));

                    if (isArc) {
                        // 计算边的实际长度，过滤退化边（长度接近0的无效边）
                        BRepAdaptor_Curve adaptor(edge);
                        double edgeLen = GCPnts_AbscissaPoint::Length(adaptor, first, last, tol);
                        // 可根据需求调整阈值（比如tol*100，过滤极短的碎边）
                        if (edgeLen > tol) {
                            arcEdges.push_back(edge);
                            // 调试输出：查看每条弧边的类型和长度
                            std::cout << "Identified arc edge curve type:" << realCurve->DynamicType()->Name()
                                << "，长度：" << edgeLen << std::endl;
                        }
                    }
                    edgeExplorer.Next();
                }
            }

            if (arcEdges.empty()) {
                std::cerr << "警告: 锥形面 " << conefaceID << " 没有弧边，跳过\n";
                continue;
            }
            std::cout << "找到 " << arcEdges.size() << " 条弧边\n";

            // 修复目标线框
            std::cout << "修复目标线框...\n";
            TopoDS_Wire targetWire;
            {
                TopoDS_Wire outerWire = BRepTools::OuterWire(coneFace);
                ShapeFix_Wire wireFixer;
                wireFixer.Load(outerWire);
                wireFixer.Perform();
                targetWire = wireFixer.Wire();
            }

            // 确定投影平面
            std::cout << "确定投影平面...\n";
            Handle(Geom_Plane) projPlane;
            if (arcEdges.size() == 2) {
                std::cout << "两条弧边情况\n";
                double len1 = CalculateEdgeLength(arcEdges[0]);
                double len2 = CalculateEdgeLength(arcEdges[1]);
                std::cout << "弧边长度: " << len1 << " 和 " << len2 << "\n";
                TopoDS_Edge shortArc = (len1 < len2) ? arcEdges[0] : arcEdges[1];

                Standard_Real arcFirst, arcLast;
                Handle(Geom_Curve) shortArcCurve = BRep_Tool::Curve(shortArc, arcFirst, arcLast);
                Handle(Geom_Circle) shortArcCircle = Handle(Geom_Circle)::DownCast(shortArcCurve);
                if (!shortArcCircle.IsNull()) {
                    projPlane = new Geom_Plane(shortArcCircle->Position());
                    std::cout << "从短弧创建投影平面\n";
                }
            }
            else if (arcEdges.size() == 1) {
                std::cout << "单条弧边情况\n";
                projPlane = new Geom_Plane(coneSurface->Apex(), axisDir.Reversed());
                std::cout << "从顶点创建投影平面\n";
            }

            if (projPlane.IsNull()) {
                std::cerr << "错误: 无法为锥形面 " << conefaceID << " 创建投影平面\n";
                continue;
            }
            std::cout << "投影平面创建成功\n";

            // 创建大平面（使用组件级扩展因子）
            std::cout << "创建大平面...\n";
            BRepBuilderAPI_MakeFace largePlane;
            {
                double expansionFactor = CalculateExpansionFactor(conefaceID, faceID_ComponentIDMap, ID_Component, ID_FaceMap);
                gp_Pln planeGeometry = projPlane->Pln();
                gp_Pnt center = planeGeometry.Location();
                double actualExpansion = (arcEdges.size() == 1) ? expansionFactor * 1.5 : expansionFactor;
                actualExpansion *= ID_Component.Size();//重要
                std::cout << "实际扩展因子: " << actualExpansion << "\n";
                gp_Pnt corner1 = center.Translated(gp_Vec(-actualExpansion, -actualExpansion, 0));
                gp_Pnt corner2 = center.Translated(gp_Vec(actualExpansion, actualExpansion, 0));
                largePlane = BRepBuilderAPI_MakeFace(planeGeometry, corner1.X(), corner2.X(), corner1.Y(), corner2.Y());
                std::cout << "大平面创建完成\n";
                BRepTools::Write(largePlane, ("largePlane_" + std::to_string(conefaceID) + ".brep").c_str());
            }

            /**/
            // 生成投影线框
            std::cout << "生成投影线框...\n";
            TopoDS_Wire projectedWire;
            try {
                gp_Dir projDir = (arcEdges.size() == 1) ?
                    axisDir.Reversed() :
                    projPlane->Axis().Direction().Reversed();
                std::cout << "投影方向: (" << projDir.X() << ", " << projDir.Y() << ", " << projDir.Z() << ")\n";

                {
                    BRepProj_Projection projector(targetWire, largePlane.Face(), projDir);
                    BRepBuilderAPI_MakeWire wireMaker;
                    for (; projector.More(); projector.Next()) {
                        wireMaker.Add(projector.Current());
                    }
                    projectedWire = wireMaker.Wire();
                }

                {
                    ShapeFix_Wire projFixer;
                    projFixer.Load(projectedWire);
                    projFixer.FixConnected();
                    projFixer.Perform();
                    projectedWire = projFixer.Wire();
                }
                std::cout << "投影线框生成完成\n";
                BRepTools::Write(projectedWire, ("projectedWire_" + std::to_string(conefaceID) + ".brep").c_str());
                if (!CheckAndAlignWireDirection(targetWire, projectedWire)) {
                    std::cerr << "警告: 无法对齐线框方向，跳过\n";
                    continue;
                }
            }
            catch (...) {
                std::cerr << "警告: 投影线框生成失败，跳过\n";
                continue;
            }

            // 生成放样体
            std::cout << "尝试生成放样体...\n";
            try {
                TopoDS_Shape loftShape;
                {
                    BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
                    loftGenerator.AddWire(targetWire);
                    loftGenerator.AddWire(projectedWire);

                    if (arcEdges.size() == 1) {
                        loftGenerator.SetMaxDegree(3);
                        std::cout << "设置最大次数为3\n";
                    }
                    else {
                        loftGenerator.SetMaxDegree(5);
                        std::cout << "设置最大次数为5\n";
                    }
                    loftGenerator.SetParType(Approx_ChordLength);

                    loftGenerator.Build();
                    if (!loftGenerator.IsDone()) {
                        throw Standard_Failure("放样失败");
                    }
                    loftShape = loftGenerator.Shape();
                    std::cout << "放样体生成成功\n";
                }

                if (isSeparate) {
                    std::string filename = std::string(filePath) +
                        "solid_" + std::to_string(conefaceID) + ".step";
                    std::cout << "导出STEP文件: " << filename << "\n";
                    STEPControl_Writer stepWriter;
                    stepWriter.Transfer(loftShape, STEPControl_AsIs);
                    stepWriter.Write(filename.c_str());
                }

                if (faceID_ComponentIDMap.IsBound(conefaceID)) {
                    Standard_Integer componentId = faceID_ComponentIDMap.Find(conefaceID);
                    if (!componentLoftsMap.IsBound(componentId)) {
                        componentLoftsMap.Bind(componentId, NCollection_List<TopoDS_Shape>());
                    }
                    componentLoftsMap(componentId).Append(loftShape);
                    std::cout << "放样体添加到组件 " << componentId << "\n";
                }

                processedFaces.insert(conefaceID);
                std::cout << "标记锥形面 " << conefaceID << " 为已处理\n";
            }
            catch (...) {
                std::cerr << "警告: 放样操作失败，跳过\n";
            }
        }
    }

    // 融合放样体到原始组件（直接更新ID_Component）
    std::cout << "\n=== Merging Loft Shapes into Original Components (with Volume Validation) ===" << std::endl;
    std::cout << "待处理组件数: " << componentLoftsMap.Size() << std::endl;

    for (NCollection_DataMap<Standard_Integer, NCollection_List<TopoDS_Shape>>::Iterator it(componentLoftsMap);
        it.More(); it.Next()) {
        Standard_Integer componentId = it.Key();

        // 检查组件是否存在
        if (!ID_Component.IsBound(componentId)) {
            std::cerr << "警告: 组件 " << componentId << " 不存在，跳过融合" << std::endl;
            continue;
        }

        const NCollection_List<TopoDS_Shape>& loftShapes = it.Value();
        std::cout << "\n==== Processing Component " << componentId << " ====" << std::endl;
        std::cout << "  Original Component: " << componentId << ", Number of Loft Shapes: " << loftShapes.Size() << std::endl;

        if (loftShapes.IsEmpty()) {
            std::cout << "  Component " << componentId << " has no loft shapes， skipping" << std::endl;
            continue;
        }

        // 初始化：当前组件为原始组件
        TopoDS_Shape currentComponent = ID_Component.Find(componentId);
        double currentComponentVol = CalculateShapeVolume(currentComponent);
        std::cout << "  Initial Original Component Volume (v1): " << currentComponentVol << std::endl;

        // ========== 新增：记录成功融合的放样体 ==========
        NCollection_List<TopoDS_Shape> successfulLofts; // 仅存储验证通过的放样体
        // ===============================================

        // 遍历每个放样体，逐个与当前组件融合
        int loftIndex = 1;
        double all_loftVol = 0;
        for (NCollection_List<TopoDS_Shape>::Iterator loftIt(loftShapes); loftIt.More(); loftIt.Next()) {
            const TopoDS_Shape& currentLoft = loftIt.Value();
            double loftVol = CalculateShapeVolume(currentLoft);

            std::cout << "\n  Processing Loft Shape " << loftIndex << "/" << loftShapes.Size() << std::endl;
            std::cout << "    Current Component Volume (v1): " << currentComponentVol << std::endl;
            std::cout << "    Current Loft Volume (v2): " << loftVol << std::endl;

            // 保存融合前的组件状态
            TopoDS_Shape componentBeforeFusion = currentComponent;
            double componentVolBeforeFusion = currentComponentVol;

            // 融合当前放样体与当前组件
            BRepAlgoAPI_Fuse fuser(currentComponent, currentLoft);
            if (!fuser.IsDone()) {
                std::cerr << "  Warning: Failed to fuse Loft Shape " << loftIndex << " with component， skipping this loft" << std::endl;
                failedLoftMap.Append(currentLoft);
                loftIndex++;
                continue;
            }

            // 计算融合后体积并验证
            TopoDS_Shape fusedComponent = fuser.Shape();
            double fusedVol = CalculateShapeVolume(fusedComponent);
            std::cout << "    Fused Component Volume (v3): " << fusedVol << std::endl;

            // 验证：v3 ≈ v1 + v2
            double expectedVol = currentComponentVol + loftVol;
            bool isValidationPass = ValidateVolume(
                fusedVol,
                expectedVol,
                loftVol,
                "Loft Fusion - Step " + std::to_string(loftIndex),
                componentId
            );

            // 验证结果处理
            if (!isValidationPass) {
                std::cerr << "  Warning: Volume validation failed for Loft Shape " << loftIndex
                    << "， skipping fusion of this loft" << std::endl;
                // 恢复融合前的组件状态
                currentComponent = componentBeforeFusion;
                currentComponentVol = componentVolBeforeFusion;
                // 存入异常容器
                failedLoftMap.Append(currentLoft);
            }
            else {
                std::cout << "  Success: Loft Shape " << loftIndex << " fused to component (volume validation passed)" << std::endl;
                // 验证通过：更新当前组件为融合后结果
                currentComponent = fusedComponent;
                currentComponentVol = fusedVol;
                all_loftVol += loftVol;
                // ========== 关键：将成功的放样体加入列表 ==========
                successfulLofts.Append(currentLoft);
                // =================================================
            }

            loftIndex++;
        }

        // 直接更新ID_Component中的组件映射（核心改动②）
        std::cout << "\n  Final Component Volume after all valid lofts fused: " << currentComponentVol << std::endl;

        // 移除旧映射，绑定新的融合后组件
        if (ID_Component.IsBound(componentId)) {
            ID_Component.UnBind(componentId);
        }
        ID_Component.Bind(componentId, currentComponent);

        //BRepTools::Write(ID_Component.Find(componentId), ("test_" + std::to_string(componentId) + ".brep").c_str());
        //BRepTools::Write(ID_Component.Find(6000001), ("test_" + std::to_string(6000001) + ".brep").c_str());

        // 验证：融合后的组件是否为实体
        if (currentComponent.ShapeType() != TopAbs_SOLID) {
            std::cerr << "Warning: Fused component " << componentId << " is not a solid (type: " << currentComponent.ShapeType() << ")" << std::endl;
        }

        std::cout << "  Global failed loft shapes count: " << failedLoftMap.Size() << std::endl;
        std::cout << "  Component " << componentId << " fusion completed" << std::endl;

        /*
        // ======================== 修正：传入成功的放样体列表 ========================
        if (jsonRoot) {
            // 1. 先验证当前组件是否存在于JSON树中
            const TreeNode* componentNode = FindNodeById(*jsonRoot, componentId);
            if (componentNode != nullptr) {
                // 2. 传入successfulLofts（仅成功融合的放样体），而非原始loftShapes
                ProcessParentComponentEx(componentId, *jsonRoot, ID_Component, all_loftVol, successfulLofts);
            }
            else {
                std::cerr << "  Warning: Component " << componentId << " No corresponding node found in JSON tree, skip parent node processing" << std::endl;
            }
        }
        // ==========================================================================================
         */
    }

    // ======================== 新增：按JSON树层级组合Shape为COMPOUND ========================
    // 辅助函数：判断节点是否为底层Shape节点（Shape类型 + 无子Shape节点）
    auto isBottomShapeNode = [](const TreeNode& node) -> bool {
        if (node.type != "Shape") return false; // 非Shape节点排除
        // 检查所有子节点是否都不是Shape类型
        for (const auto& child : node.children) {
            if (child->type == "Shape") {
                return false;
            }
        }
        return true;
        };

    // 辅助函数：递归获取节点的所有Shape类型子节点（直接子节点）
    auto getDirectShapeChildren = [](const TreeNode& node) -> vector<const TreeNode*> {
        vector<const TreeNode*> shapeChildren;
        for (const auto& child : node.children) {
            if (child->type == "Shape") {
                shapeChildren.push_back(child.get());
            }
        }
        return shapeChildren;
        };

    // 辅助函数：获取树中所有节点，并按层级从高到低排序（底层优先）
    auto getAllNodesSortedByLevel = [](const TreeNode& root) -> vector<const TreeNode*> {
        vector<const TreeNode*> allNodes;
        // 广度优先遍历所有节点
        queue<const TreeNode*> nodeQueue;
        nodeQueue.push(&root);

        while (!nodeQueue.empty()) {
            const TreeNode* currNode = nodeQueue.front();
            nodeQueue.pop();
            allNodes.push_back(currNode);

            // 入队子节点
            for (const auto& child : currNode->children) {
                nodeQueue.push(child.get());
            }
        }

        // 按层级从高到低排序（底层先处理）
        sort(allNodes.begin(), allNodes.end(), [](const TreeNode* a, const TreeNode* b) {
            return a->level > b->level;
            });

        return allNodes;
        };

    // 核心：逐层组合Shape为COMPOUND
    if (jsonRoot) {
        //std::cout << "\n=== 开始按JSON树层级组合Shape为COMPOUND ===\n";

        // 1. 获取所有节点，按层级从高到低排序（先处理底层）
        vector<const TreeNode*> allNodes = getAllNodesSortedByLevel(*jsonRoot);

        // 2. 遍历所有节点，逐层组合
        for (const TreeNode* node : allNodes) {
            // 仅处理Shape类型节点，且不是底层Shape节点（底层无需组合）
            if (node->type != "Shape" || isBottomShapeNode(*node)) {
                continue;
            }

            //std::cout << "\n==== 处理装配节点 " << node->id << " (层级: " << node->level << ") ====\n";

            // 3. 获取该节点的所有直接Shape类型子节点
            vector<const TreeNode*> shapeChildren = getDirectShapeChildren(*node);
            if (shapeChildren.empty()) {
                //std::cout << "  节点 " << node->id << " 无Shape子节点，跳过组合" << std::endl;
                continue;
            }
            //std::cout << "  节点 " << node->id << " 包含 " << shapeChildren.size() << " 个Shape子节点" << std::endl;

            // 4. 收集子节点对应的几何形状（从ID_Component获取）
            BRep_Builder compoundBuilder;
            TopoDS_Compound assemblyCompound;
            compoundBuilder.MakeCompound(assemblyCompound);

            bool hasValidShape = false;
            for (const TreeNode* childNode : shapeChildren) {
                if (!ID_Component.IsBound(childNode->id)) {
                    //std::cerr << "  警告: 子节点 " << childNode->id << " 不在ID_Component中，跳过" << std::endl;
                    continue;
                }

                const TopoDS_Shape& childShape = ID_Component.Find(childNode->id);
                if (childShape.IsNull()) {
                    //std::cerr << "  警告: 子节点 " << childNode->id << " 对应的形状为空，跳过" << std::endl;
                    continue;
                }

                // 将子形状添加到COMPOUND中
                compoundBuilder.Add(assemblyCompound, childShape);
                hasValidShape = true;
                //std::cout << "  子节点 " << childNode->id << " 已添加到装配体" << std::endl;
            }

            // 5. 若有有效形状，更新ID_Component
            if (hasValidShape) {
                // 计算组合后装配体的体积（可选，用于验证）
                double compoundVol = CalculateShapeVolume(assemblyCompound);
                //std::cout << "  节点 " << node->id << " 组合后的装配体体积: " << compoundVol << std::endl;

                // 更新ID_Component：替换当前节点ID对应的形状为组合后的COMPOUND
                if (ID_Component.IsBound(node->id)) {
                    ID_Component.UnBind(node->id);
                }
                ID_Component.Bind(node->id, assemblyCompound);

                // 保存组合后的装配体到brep文件（可选，用于调试）
                BRepTools::Write(assemblyCompound, ("assembly_compound_" + std::to_string(node->id) + ".brep").c_str());
                //std::cout << "  节点 " << node->id << " 已更新为组合后的装配体（TopAbs_COMPOUND）" << std::endl;
            }
            else {
                //std::cerr << "  节点 " << node->id << " 无有效子形状，未生成装配体" << std::endl;
            }
        }

        // 输出最终结果
        std::cout << "\n=== 层级组合完成 ===\n";
        std::cout << "  ID_Component中包含的装配体/形状数量: " << ID_Component.Size() << std::endl;

        // 可选：验证根节点（若为Shape类型）的最终装配体
        if (jsonRoot->type == "Shape") {
            if (ID_Component.IsBound(jsonRoot->id)) {
                const TopoDS_Shape& rootShape = ID_Component.Find(jsonRoot->id);
                std::cout << "  根节点 " << jsonRoot->id << " 最终形状类型: " << rootShape.ShapeType() << std::endl;
                double rootVol = CalculateShapeVolume(rootShape);
                std::cout << "  根节点装配体总体积: " << rootVol << std::endl;
            }
        }
    }
    // ==========================================================================================
    

    // 清理无用变量（原componentReplacementMap相关代码已删除）
    std::cout << "\n=== 处理完成 ===\n";
    std::cout << "共处理 " << processedFaces.size() << " 个面\n";
    std::cout << "平面处理: " << planarFaces.size() << " 个\n";
    std::cout << "锥形面处理: " << conicalFaces.size() << " 个\n";
}

/*
// 为了在递归函数中方便使用，将 ID_Component 作为参数传入
void build_xcaf_tree(const TDF_Label& parentLabel,
    const TreeNode& treeNode,
    const NCollection_DataMap<Standard_Integer, TopoDS_Shape>& replacementMap,
    const NCollection_DataMap<Standard_Integer, TopoDS_Shape>& ID_Component, // <-- 增加了这个参数
    const Handle(XCAFDoc_ShapeTool)& shapeTool,
    const Handle(XCAFDoc_ColorTool)& colorTool)
{
    // 1. 创建当前节点的 TDF 标签
    TDF_Label currentLabel = parentLabel.FindChild(1, Standard_True);

    // 2. 设置节点名称
    TDataStd_Name::Set(currentLabel, treeNode.name.c_str());

    // 3. 处理几何形状
    TopoDS_Shape shapeToAdd;
    if (replacementMap.IsBound(treeNode.id)) {
        // 如果此节点ID在替换映射中存在，则使用新生成的几何体
        shapeToAdd = replacementMap.Find(treeNode.id);
        std::cout << "Node '" << treeNode.name << "' (ID: " << treeNode.id << ") will use REPLACEMENT shape." << std::endl;
    }
    else if (ID_Component.IsBound(treeNode.id)) {
        // 否则，如果ID在原始组件映射中存在，则使用原始几何体
        shapeToAdd = ID_Component.Find(treeNode.id);
        std::cout << "Node '" << treeNode.name << "' (ID: " << treeNode.id << ") will use ORIGINAL shape." << std::endl;
    }
    else {
        // 如果两者都不存在，则 shapeToAdd 将是空的
        // 对于纯粹的装配节点（没有几何的父节点），这是正常的
        std::cout << "Node '" << treeNode.name << "' (ID: " << treeNode.id << ") has NO ASSOCIATED SHAPE. It will be created as an empty assembly node." << std::endl;
    }

    if (!shapeToAdd.IsNull()) {
        // 将形状添加到 XCAF 文档中
        shapeTool->SetShape(currentLabel, shapeToAdd);

        // 4. 设置颜色 (示例)
        // 假设你的 TreeNode 结构体将来会扩展一个 color 成员
        // if (!treeNode.color.empty()) {
        //     Quantity_Color color;
        //     if (color.SetRGB(treeNode.color.c_str())) { // 假设颜色是 "#RRGGBB" 格式
        //         colorTool->SetColor(currentLabel, color, XCAFDoc_ColorGen); // 设置为通用颜色
        //     }
        // }
    }

    // 5. 递归处理子节点
    for (size_t i = 0; i < treeNode.children.size(); ++i) {
        build_xcaf_tree(currentLabel, *treeNode.children[i], replacementMap, ID_Component, shapeTool, colorTool);
    }
}

// 主导出函数
void ReconstructAndExportModel(const TreeNode& rootNode,
    const NCollection_DataMap<Standard_Integer, TopoDS_Shape>& componentReplacementMap,
    const NCollection_DataMap<Standard_Integer, TopoDS_Shape>& ID_Component,
    const std::string& outputFilePath)
{
    // 1. 创建一个新的 XCAF 文档
    Handle(TDocStd_Document) doc = new TDocStd_Document("XmlXCAF");
    Handle(XCAFDoc_ShapeTool) shapeTool = XCAFDoc_DocumentTool::ShapeTool(doc->Main());
    Handle(XCAFDoc_ColorTool) colorTool = XCAFDoc_DocumentTool::ColorTool(doc->Main());

    // 2. 从文档的主标签开始，递归构建 XCAF 文档结构
    std::cout << "\nReconstructing model tree in XCAF document..." << std::endl;
    build_xcaf_tree(doc->Main(), rootNode, componentReplacementMap, ID_Component, shapeTool, colorTool);

    // 3. 从文档的主标签中提取最终的装配形状
    std::cout << "Extracting final assembly shape from XCAF document..." << std::endl;
    TopoDS_Shape finalAssemblyShape;

    // 使用 XCAFDoc_ShapeTool::GetShape() 从主标签获取形状
    if (XCAFDoc_ShapeTool::GetShape(doc->Main(), finalAssemblyShape)) {
        std::cout << "Successfully extracted assembly shape from the document's main label." << std::endl;
    }
    else {
        std::cerr << "Error: Failed to extract the assembly shape from the document's main label." << std::endl;
        return;
    }

    // 4. 使用 STEPControl_Writer 导出这个形状
    STEPControl_Writer writer;

    // 将提取出的 TopoDS_Shape 传递给 Transfer
    IFSelect_ReturnStatus status = writer.Transfer(finalAssemblyShape, STEPControl_AsIs);

    if (status != IFSelect_RetDone) {
        std::cerr << "Error: Failed to transfer shape to STEP writer. Status: " << status << std::endl;
        return;
    }

    std::cout << "Shape transferred to STEP writer successfully." << std::endl;

    // 5. 写入 STEP 文件
    status = writer.Write(outputFilePath.c_str());

    if (status == IFSelect_RetDone) {
        std::cout << "Successfully exported model to STEP file: " << outputFilePath << std::endl;
    }
    else {
        std::cerr << "Error: Failed to write STEP file. Status: " << status << std::endl;
    }
}
*/

std::unique_ptr<TreeNode> parse_json_recursive(const Json::Value& json_value, int current_level) {
    // 检查传入的是否是一个对象
    if (!json_value.isObject()) {
        std::cerr << "Error: Expected a JSON object at level " << current_level << std::endl;
        return nullptr;
    }

    // 提取节点的基本属性
    // 使用 get 方法可以避免当键不存在时抛出异常，第二个参数是默认值
    int id = json_value.get("id", -1).asInt();
    std::string name = json_value.get("name", "Unnamed").asString();
    std::string type = json_value.get("type", "Unknown").asString();
    std::string color = json_value.get("color", "#FFFFFF").asString(); // 默认白色

    // 创建当前节点
    auto node = std::make_unique<TreeNode>(id, name, type, color, current_level);

    // 检查是否存在 "children" 键，并且其值是一个数组
    if (json_value.isMember("children") && json_value["children"].isArray()) {
        const Json::Value& children_array = json_value["children"];

        for (int i = 0; i < children_array.size(); ++i) {
            // 递归解析每个子节点
            std::unique_ptr<TreeNode> child_node = parse_json_recursive(children_array[i], current_level + 1);

            if (child_node) {
                // 将解析成功的子节点添加到当前节点的 children 列表中
                node->children.push_back(std::move(child_node));
            }
            else {
                std::cerr << "Warning: Failed to parse child node at index " << i << std::endl;
            }
        }
    }

    return node;
}

/**
 * @brief 解析JSON字符串，构建并返回一个TreeNode树的根节点。
 * @param json_string 包含树结构的JSON字符串。
 * @return 指向树的根节点的unique_ptr。如果解析失败（如JSON格式错误），则返回nullptr。
 */
std::unique_ptr<TreeNode> parse_json_to_tree(const std::string& json_string) {
    Json::Value root;
    Json::Reader reader;

    // 解析JSON字符串
    bool parsing_successful = reader.parse(json_string, root);
    if (!parsing_successful) {
        // 解析失败，输出错误信息
        std::cerr << "Error parsing JSON string: " << reader.getFormattedErrorMessages();
        return nullptr;
    }

    // 从根JSON对象开始递归解析，根节点层级设为0
    return parse_json_recursive(root, 0);
}

/**
 * @brief 递归地将 TreeNode 树的结构写入到文件中。
 * @param node 要写入的当前节点。
 * @param out_file 用于写入的文件流（通过引用传递）。
 * @param prefix 用于格式化输出的前缀字符串。
 */
void write_tree_to_file_recursive(const TreeNode* node, std::ofstream& out_file, const std::string& prefix) {
    if (!node || !out_file.is_open()) return;

    // 将当前节点的信息写入文件
    out_file << prefix
        << "ID: " << node->id
        << ", Name: " << node->name
        << ", Type: " << node->type
        << ", Color: " << node->color
        << ", Level: " << node->level
        << std::endl;

    // 遍历子节点
    for (size_t i = 0; i < node->children.size(); ++i) {
        // 构建子节点的前缀
        std::string new_prefix = prefix;
        if (i == node->children.size() - 1) {
            // 如果是最后一个子节点，前缀的分支部分用空格代替
            new_prefix += "    ";
        }
        else {
            // 如果不是最后一个子节点，前缀的分支部分需要画一条竖线
            new_prefix += "│   ";
        }

        // 递归写入子节点，每个子节点前添加 "└── "
        write_tree_to_file_recursive(node->children[i].get(), out_file, new_prefix + "└── ");
    }
}

/**
 * @brief 将 TreeNode 树的结构写入到指定的文件中。
 * @param root_node 树的根节点。
 * @param filename 输出文件的路径和名称。
 * @return 如果文件成功打开并开始写入，则返回 true；否则返回 false。
 */
bool write_tree_to_file(const TreeNode* root_node, const std::string& filename) {
    // 尝试打开文件，如果文件已存在则会覆盖
    std::ofstream out_file(filename, std::ios::out);
    if (!out_file.is_open()) {
        std::cerr << "Error: Unable to open file '" << filename << "' for writing." << std::endl;
        return false;
    }

    std::cout << "Writing tree structure to file: " << filename << std::endl;

    // 从根节点开始递归写入，根节点没有前缀
    write_tree_to_file_recursive(root_node, out_file, "");

    // 关闭文件
    out_file.close();

    std::cout << "Successfully wrote tree structure to file: " << filename << std::endl;
    return true;
}
/*
// 辅助函数：给组件设置名称（核心逻辑）
void SetComponentName(Handle(TDocStd_Document)& doc, const TopoDS_Shape& component, const TopoDS_Shape& originalComponent) {
    // 1. 优先从 m_shapeToBrepName 获取原组件名称（核心修复：确保绑定逻辑正确）
    std::string componentName;
    if (shapeToBrepName.Contains(originalComponent)) { // 用 IsBound 替代 Contains（NCollection_DataMap 标准接口）
        componentName = shapeToBrepName.FindFromKey(originalComponent); // Find 是 NCollection_DataMap 获取值的标准方法
        // 清理非法字符（避免命名失败）
        replace(componentName.begin(), componentName.end(), '/', '_');
        replace(componentName.begin(), componentName.end(), '\\', '_');
        replace(componentName.begin(), componentName.end(), ':', '_');
        replace(componentName.begin(), componentName.end(), '*', '_');
        replace(componentName.begin(), componentName.end(), '?', '_');
        replace(componentName.begin(), componentName.end(), '"', '_');
        replace(componentName.begin(), componentName.end(), '<', '_');
        replace(componentName.begin(), componentName.end(), '>', '_');
        replace(componentName.begin(), componentName.end(), '|', '_');
    }
    else {
        Standard_Integer shapeHash = originalComponent.HashCode(1000000); // 生成形状哈希值（第二个参数是哈希表大小）
        componentName = "Component_" + std::to_string(shapeHash); // 唯一名称，避免重复
    }

    // 3. 绑定名称到组件标签（原逻辑不变）
    Handle(XCAFDoc_ShapeTool) shapeTool = XCAFDoc_DocumentTool::ShapeTool(doc->Main());
    TDF_Label componentLabel = shapeTool->AddShape(component, Standard_False, Standard_False);

    if (!componentLabel.IsNull()) {
        try {
            TCollection_ExtendedString extName(componentName.c_str());
            Handle(TDataStd_Name) nameAttr = TDataStd_Name::Set(componentLabel, extName);
            std::cout << "[LOG] Successfully set component name: " << componentName << std::endl;
        }
        catch (Standard_Failure const& e) {
            std::cout << "[LOG] Error setting component name: " << e.GetMessageString() << " (Component name: " << componentName << ")" << std::endl;
        }
    }
    else {
        std::cout << "[LOG] Warning: Failed to create label for component (Name: " << componentName << ")" << std::endl;
    }
}

// 核心函数：PerformAllFacesEx6（最终修正版）
void PerformAllFacesEx6(
    Handle(TDocStd_Document)& doc,
    const std::vector<Standard_Integer>& faceIDs,
    std::vector<ResultAngle>& resultFaces,
    const NCollection_DataMap<Standard_Integer, ResultPair>& resultsParallel,
    const NCollection_DataMap<Standard_Integer, TopoDS_Face>& ID_FaceMap,
    const NCollection_DataMap<Standard_Integer, TopoDS_Face>& ID_coneFaceMap,
    const NCollection_DataMap<Standard_Integer, Standard_Integer>& faceID_ComponentIDMap,
    const NCollection_DataMap<Standard_Integer, TopoDS_Shape>& ID_Component,
    TopoDS_Shape& originModel,
    const char* filePath,
    bool isSeparate) {

    std::cout << "[LOG] PerformAllFacesEx6 function started" << std::endl;

    // 输入校验
    if (faceIDs.empty() || ID_FaceMap.IsEmpty()) {
        std::cout << "[LOG] Error: Invalid input data - faceIDs or ID_FaceMap is empty" << std::endl;
        return;
    }
    if (doc.IsNull()) {
        std::cout << "[LOG] Error: Document is null (required for naming)" << std::endl;
        return;
    }

    // 初始化 XCAF 工具（用于组件标签和命名）
    Handle(XCAFDoc_ShapeTool) shapeTool = XCAFDoc_DocumentTool::ShapeTool(doc->Main());
    TDF_Label rootLabel = shapeTool->BaseLabel();

    // 记录面配对关系（原逻辑不变）
    std::unordered_map<Standard_Integer, std::vector<const ResultAngle*>> faceToAllPairs;
    for (const ResultAngle& angleData : resultFaces) {
        faceToAllPairs[angleData.face1ID].push_back(&angleData);
        faceToAllPairs[angleData.face2ID].push_back(&angleData);
    }
    std::cout << "[LOG] Face pair relationship established" << std::endl;

    // 体积计算函数（原逻辑不变，日志改为控制台打印）
    auto ComputeLoftVolume = [](const TopoDS_Shape& loftShape) -> double {
        try {
            GProp_GProps volumeProps;
            BRepGProp::VolumeProperties(loftShape, volumeProps);
            double vol = abs(volumeProps.Mass());
            std::cout << "[LOG] [Volume Calculation] Loft volume: " << vol << std::endl;
            return vol;
        }
        catch (...) {
            std::cout << "[LOG] [Volume Calculation] Loft volume calculation error" << std::endl;
            return 0.0;
        }
        };

    // 边长度计算函数（原逻辑不变，日志改为控制台打印）
    auto CalculateEdgeLength = [](const TopoDS_Edge& edge) -> double {
        try {
            Standard_Real first, last;
            Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);
            if (curve.IsNull()) {
                std::cout << "[LOG] [Edge Length] Warning: Curve is null" << std::endl;
                return 0.0;
            }
            GProp_GProps lengthProps;
            BRepGProp::LinearProperties(edge, lengthProps);
            double len = lengthProps.Mass();
            std::cout << "[LOG] [Edge Length] Edge length: " << len << std::endl;
            return len;
        }
        catch (...) {
            std::cout << "[LOG] [Edge Length] Calculation error" << std::endl;
            return 0.0;
        }
        };

    // 分类平面/圆锥面（原逻辑不变）
    std::vector<Standard_Integer> planarFaces, conicalFaces;
    for (const auto& faceID : faceIDs) {
        if (!ID_FaceMap.IsBound(faceID)) {
            std::cout << "[LOG] Warning: Face " << faceID << " not in cache" << std::endl;
            continue;
        }
        const TopoDS_Face& face = ID_FaceMap.Find(faceID);
        TopLoc_Location loc;
        Handle(Geom_Surface) surface = BRep_Tool::Surface(face, loc);
        if (surface->DynamicType() == STANDARD_TYPE(Geom_Plane)) {
            planarFaces.push_back(faceID);
        }
        else if (surface->DynamicType() == STANDARD_TYPE(Geom_ConicalSurface)) {
            conicalFaces.push_back(faceID);
        }
    }
    std::cout << "[LOG] Processed " << planarFaces.size() << " planar faces, " << conicalFaces.size() << " conical faces" << std::endl;

    if (planarFaces.empty() && conicalFaces.empty()) {
        std::cout << "[LOG] Warning: No faces to process" << std::endl;
        return;
    }

    // 计算模型包围盒（原逻辑不变）
    Bnd_Box modelBBox;
    BRepBndLib::Add(originModel, modelBBox);
    double expansionFactor = sqrt(modelBBox.SquareExtent()) * 1.0;
    if (expansionFactor < Precision::Confusion()) {
        expansionFactor = 100.0;
    }

    // 关键容器：原组件 → 融合后组件（用于替换原模型）
    NCollection_DataMap<TopoDS_Shape, TopoDS_Shape> componentReplacementMap;
    // 组件ID → 该组件的所有放样体
    NCollection_DataMap<Standard_Integer, NCollection_List<TopoDS_Shape>> componentLoftsMap;
    // 已处理的面ID
    std::unordered_set<Standard_Integer> processedFaces;

    // --------------------------
    // 第一步：处理平面/圆锥面，生成放样体并绑定到对应组件
    // --------------------------
    // 平面处理（原逻辑不变，仅移除放样体命名）
    const size_t PLANAR_BATCH_SIZE = 50;
    std::cout << "\n[LOG] === Starting Planar Faces Processing ===" << std::endl;
    for (size_t batchStart = 0; batchStart < planarFaces.size(); batchStart += PLANAR_BATCH_SIZE) {
        size_t batchEnd = std::min(batchStart + PLANAR_BATCH_SIZE, planarFaces.size());
        std::cout << "[LOG] Processing batch: " << batchStart << " to " << (batchEnd - 1) << std::endl;

        for (size_t i = batchStart; i < batchEnd; ++i) {
            Standard_Integer faceID = planarFaces[i];
            if (processedFaces.count(faceID)) continue;

            bool isParallelCase = resultsParallel.IsBound(faceID);
            Standard_Integer pairedFaceID = -1;
            if (isParallelCase) {
                const ResultPair& pair = resultsParallel.Find(faceID);
                pairedFaceID = (pair.face1ID == faceID) ? pair.face2ID : pair.face1ID;
                if (!ID_FaceMap.IsBound(pairedFaceID) || processedFaces.count(pairedFaceID)) continue;

                const TopoDS_Face& face1 = ID_FaceMap.Find(faceID);
                const TopoDS_Face& face2 = ID_FaceMap.Find(pairedFaceID);

                // 修复线框（原逻辑不变）
                TopoDS_Wire wire1, wire2;
                {
                    TopoDS_Wire outerWire = BRepTools::OuterWire(face1);
                    ShapeFix_Wire fixer;
                    fixer.Load(outerWire);
                    fixer.Perform();
                    wire1 = fixer.Wire();
                }
                {
                    TopoDS_Wire outerWire = BRepTools::OuterWire(face2);
                    ShapeFix_Wire fixer;
                    fixer.Load(outerWire);
                    fixer.Perform();
                    wire2 = fixer.Wire();
                }

                // 生成放样体（原逻辑不变，无命名）
                TopoDS_Shape loftShape;
                try {
                    BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
                    loftGenerator.AddWire(wire1);
                    loftGenerator.AddWire(wire2);
                    loftGenerator.SetMaxDegree(5);
                    loftGenerator.SetParType(Approx_ChordLength);
                    loftGenerator.CheckCompatibility(Standard_True);
                    loftGenerator.Build();
                    if (!loftGenerator.IsDone()) throw Standard_Failure("Loft failed");
                    loftShape = loftGenerator.Shape();
                    std::cout << "[LOG] Parallel face loft generated (face " << faceID << " + " << pairedFaceID << ")" << std::endl;
                    ComputeLoftVolume(loftShape);
                }
                catch (...) {
                    std::cout << "[LOG] Warning: Parallel face loft failed (face " << faceID << ")" << std::endl;
                    continue;
                }

                // 绑定放样体到对应组件（原逻辑不变）
                Standard_Integer targetComponentId = -1;
                if (faceID_ComponentIDMap.IsBound(faceID)) targetComponentId = faceID_ComponentIDMap.Find(faceID);
                else if (faceID_ComponentIDMap.IsBound(pairedFaceID)) targetComponentId = faceID_ComponentIDMap.Find(pairedFaceID);

                if (targetComponentId != -1 && ID_Component.IsBound(targetComponentId)) {
                    if (!componentLoftsMap.IsBound(targetComponentId)) {
                        componentLoftsMap.Bind(targetComponentId, NCollection_List<TopoDS_Shape>());
                    }
                    componentLoftsMap(targetComponentId).Append(loftShape);
                }

                processedFaces.insert(faceID);
                processedFaces.insert(pairedFaceID);

                // 单独导出放样体（可选，无命名）
                if (isSeparate) {
                    std::string stepFilename = std::string(filePath) + "loft_planar_" + std::to_string(faceID) + ".step";
                    STEPControl_Writer stepWriter;
                    stepWriter.Transfer(loftShape, STEPControl_AsIs);
                    stepWriter.Write(stepFilename.c_str());
                    std::cout << "[LOG] Loft exported to: " << stepFilename << std::endl;
                }
            }
            else {
                // 非平行平面处理（原逻辑不变，无放样体命名）
                auto it = faceToAllPairs.find(faceID);
                if (it == faceToAllPairs.end()) continue;

                std::vector<std::pair<TopoDS_Shape, Standard_Integer>> allLofts;
                for (const ResultAngle* angleData : it->second) {
                    Standard_Integer adjacentFaceID = (angleData->face1ID == faceID) ? angleData->face2ID : angleData->face1ID;
                    if (processedFaces.count(adjacentFaceID) || !ID_FaceMap.IsBound(adjacentFaceID)) continue;

                    const TopoDS_Face& targetFace = ID_FaceMap.Find(faceID);
                    const TopoDS_Face& adjacentFace = ID_FaceMap.Find(adjacentFaceID);

                    // 找公共边、对边、投影面（原逻辑不变）
                    TopoDS_Edge commonEdge, oppositeEdge;
                    TopTools_IndexedMapOfShape targetEdges, adjacentEdges;
                    TopExp::MapShapes(targetFace, TopAbs_EDGE, targetEdges);
                    TopExp::MapShapes(adjacentFace, TopAbs_EDGE, adjacentEdges);
                    for (int j = 1; j <= targetEdges.Size(); j++) {
                        if (adjacentEdges.Contains(targetEdges(j))) {
                            commonEdge = TopoDS::Edge(targetEdges(j));
                            break;
                        }
                    }
                    if (commonEdge.IsNull()) continue;

                    // 找对边（原逻辑不变）
                    TopExp_Explorer vertexExp(commonEdge, TopAbs_VERTEX);
                    TopoDS_Vertex v1 = TopoDS::Vertex(vertexExp.Current());
                    vertexExp.Next();
                    TopoDS_Vertex v2 = TopoDS::Vertex(vertexExp.Current());
                    TopExp_Explorer edgeExp(targetFace, TopAbs_EDGE);
                    for (; edgeExp.More(); edgeExp.Next()) {
                        TopoDS_Edge e = TopoDS::Edge(edgeExp.Current());
                        if (e.IsSame(commonEdge)) continue;
                        bool connected = false;
                        TopExp_Explorer ve(e, TopAbs_VERTEX);
                        for (; ve.More(); ve.Next()) {
                            if (TopoDS::Vertex(ve.Current()).IsSame(v1) || TopoDS::Vertex(ve.Current()).IsSame(v2)) {
                                connected = true;
                                break;
                            }
                        }
                        if (!connected) {
                            oppositeEdge = e;
                            break;
                        }
                    }
                    if (oppositeEdge.IsNull()) continue;

                    // 找投影面（原逻辑不变）
                    TopoDS_Face projectionFace;
                    if (faceID_ComponentIDMap.IsBound(faceID)) {
                        Standard_Integer cid = faceID_ComponentIDMap.Find(faceID);
                        if (ID_Component.IsBound(cid)) {
                            TopoDS_Shape comp = ID_Component.Find(cid);
                            TopTools_IndexedMapOfShape compFaces;
                            TopExp::MapShapes(comp, TopAbs_FACE, compFaces);
                            for (int j = 1; j <= compFaces.Size(); j++) {
                                TopoDS_Face f = TopoDS::Face(compFaces(j));
                                if (f.IsSame(targetFace)) continue;
                                TopTools_IndexedMapOfShape fEdges;
                                TopExp::MapShapes(f, TopAbs_EDGE, fEdges);
                                for (int k = 1; k <= fEdges.Size(); k++) {
                                    if (fEdges(k).IsSame(oppositeEdge)) {
                                        projectionFace = f;
                                        break;
                                    }
                                }
                                if (!projectionFace.IsNull()) break;
                            }
                        }
                    }
                    if (projectionFace.IsNull()) continue;

                    // 修复线框 + 生成投影线框（原逻辑不变）
                    TopoDS_Wire targetWire;
                    {
                        TopoDS_Wire outerWire = BRepTools::OuterWire(targetFace);
                        ShapeFix_Wire fixer;
                        fixer.Load(outerWire);
                        fixer.FixConnected();
                        fixer.Perform();
                        targetWire = fixer.Wire();
                    }
                    Handle(Geom_Plane) projPlane = Handle(Geom_Plane)::DownCast(BRep_Tool::Surface(projectionFace));
                    if (projPlane.IsNull()) continue;

                    // 创建大平面（原逻辑不变）
                    BRepBuilderAPI_MakeFace largePlane;
                    gp_Pln planeGeo = projPlane->Pln();
                    gp_Pnt center = planeGeo.Location();
                    gp_Pnt c1 = center.Translated(gp_Vec(-expansionFactor, -expansionFactor, 0));
                    gp_Pnt c2 = center.Translated(gp_Vec(expansionFactor, expansionFactor, 0));
                    largePlane = BRepBuilderAPI_MakeFace(planeGeo, c1.X(), c2.X(), c1.Y(), c2.Y());

                    // 生成投影线框（原逻辑不变）
                    TopoDS_Wire projectedWire;
                    try {
                        BRepProj_Projection projector(targetWire, largePlane.Face(), projPlane->Axis().Direction().Reversed());
                        BRepBuilderAPI_MakeWire wireMaker;
                        for (; projector.More(); projector.Next()) wireMaker.Add(projector.Current());
                        projectedWire = wireMaker.Wire();
                        ShapeFix_Wire fixer;
                        fixer.Load(projectedWire);
                        fixer.FixConnected();
                        fixer.Perform();
                        projectedWire = fixer.Wire();
                        if (!CheckAndAlignWireDirection(targetWire, projectedWire)) continue;
                    }
                    catch (...) {
                        std::cout << "[LOG] Warning: Projected wire failed (face " << faceID << ")" << std::endl;
                        continue;
                    }

                    // 生成放样体（原逻辑不变，无命名）
                    try {
                        BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
                        loftGenerator.AddWire(targetWire);
                        loftGenerator.AddWire(projectedWire);
                        loftGenerator.SetMaxDegree(5);
                        loftGenerator.SetParType(Approx_ChordLength);
                        loftGenerator.CheckCompatibility(Standard_True);
                        loftGenerator.Build();
                        if (!loftGenerator.IsDone()) throw Standard_Failure("Loft failed");
                        TopoDS_Shape loftShape = loftGenerator.Shape();
                        allLofts.emplace_back(loftShape, adjacentFaceID);
                        std::cout << "[LOG] Candidate loft generated (face " << faceID << " + " << adjacentFaceID << ")" << std::endl;
                    }
                    catch (...) {
                        std::cout << "[LOG] Warning: Candidate loft failed (face " << faceID << ")" << std::endl;
                        continue;
                    }
                }

                // 选择最佳放样体（原逻辑不变）
                if (!allLofts.empty()) {
                    auto maxLoftIt = std::max_element(allLofts.begin(), allLofts.end(),
                        [&ComputeLoftVolume](const auto& a, const auto& b) {
                            return ComputeLoftVolume(a.first) < ComputeLoftVolume(b.first);
                        });
                    TopoDS_Shape bestLoft = maxLoftIt->first;
                    Standard_Integer bestAdjacentID = maxLoftIt->second;

                    // 绑定最佳放样体到对应组件
                    Standard_Integer targetComponentId = -1;
                    if (faceID_ComponentIDMap.IsBound(faceID)) targetComponentId = faceID_ComponentIDMap.Find(faceID);
                    else if (faceID_ComponentIDMap.IsBound(bestAdjacentID)) targetComponentId = faceID_ComponentIDMap.Find(bestAdjacentID);

                    if (targetComponentId != -1 && ID_Component.IsBound(targetComponentId)) {
                        if (!componentLoftsMap.IsBound(targetComponentId)) {
                            componentLoftsMap.Bind(targetComponentId, NCollection_List<TopoDS_Shape>());
                        }
                        componentLoftsMap(targetComponentId).Append(bestLoft);
                    }

                    processedFaces.insert(faceID);
                    processedFaces.insert(bestAdjacentID);

                    // 单独导出最佳放样体（可选，无命名）
                    if (isSeparate) {
                        std::string stepFilename = std::string(filePath) + "loft_planar_best_" + std::to_string(faceID) + ".step";
                        STEPControl_Writer stepWriter;
                        stepWriter.Transfer(bestLoft, STEPControl_AsIs);
                        stepWriter.Write(stepFilename.c_str());
                        std::cout << "[LOG] Best loft exported to: " << stepFilename << std::endl;
                    }
                }
            }
        }
    }

    // 圆锥面处理（原逻辑不变，无放样体命名）
    const size_t CONICAL_BATCH_SIZE = 30;
    std::cout << "\n[LOG] === Starting Conical Faces Processing ===" << std::endl;
    for (size_t batchStart = 0; batchStart < conicalFaces.size(); batchStart += CONICAL_BATCH_SIZE) {
        size_t batchEnd = std::min(batchStart + CONICAL_BATCH_SIZE, conicalFaces.size());
        for (size_t i = batchStart; i < batchEnd; ++i) {
            Standard_Integer conefaceID = conicalFaces[i];
            if (processedFaces.count(conefaceID) || !ID_coneFaceMap.IsBound(conefaceID)) continue;

            const TopoDS_Face& coneFace = ID_coneFaceMap.Find(conefaceID);
            Handle(Geom_ConicalSurface) coneSurface = Handle(Geom_ConicalSurface)::DownCast(BRep_Tool::Surface(coneFace));
            if (coneSurface.IsNull()) continue;

            // 找圆弧边（原逻辑不变）
            std::vector<TopoDS_Edge> arcEdges;
            TopExp_Explorer edgeExp(coneFace, TopAbs_EDGE);
            for (; edgeExp.More(); edgeExp.Next()) {
                TopoDS_Edge e = TopoDS::Edge(edgeExp.Current());
                Standard_Real f, l;
                Handle(Geom_Curve) curve = BRep_Tool::Curve(e, f, l);
                if (!curve.IsNull() && curve->IsKind(STANDARD_TYPE(Geom_Circle))) {
                    arcEdges.push_back(e);
                }
            }
            if (arcEdges.empty()) continue;

            // 修复线框（原逻辑不变）
            TopoDS_Wire targetWire;
            {
                TopoDS_Wire outerWire = BRepTools::OuterWire(coneFace);
                ShapeFix_Wire fixer;
                fixer.Load(outerWire);
                fixer.Perform();
                targetWire = fixer.Wire();
            }

            // 确定投影平面（原逻辑不变）
            Handle(Geom_Plane) projPlane;
            if (arcEdges.size() == 2) {
                double len1 = CalculateEdgeLength(arcEdges[0]);
                double len2 = CalculateEdgeLength(arcEdges[1]);
                TopoDS_Edge shortArc = (len1 < len2) ? arcEdges[0] : arcEdges[1];
                Standard_Real f, l;
                Handle(Geom_Circle) shortArcCircle = Handle(Geom_Circle)::DownCast(BRep_Tool::Curve(shortArc, f, l));
                if (!shortArcCircle.IsNull()) {
                    projPlane = new Geom_Plane(shortArcCircle->Position());
                }
            }
            else if (arcEdges.size() == 1) {
                projPlane = new Geom_Plane(coneSurface->Apex(), coneSurface->Axis().Direction().Reversed());
            }
            if (projPlane.IsNull()) continue;

            // 创建大平面 + 投影线框（原逻辑不变）
            BRepBuilderAPI_MakeFace largePlane;
            gp_Pln planeGeo = projPlane->Pln();
            gp_Pnt center = planeGeo.Location();
            double actualExpansion = (arcEdges.size() == 1) ? expansionFactor * 1.5 : expansionFactor;
            gp_Pnt c1 = center.Translated(gp_Vec(-actualExpansion, -actualExpansion, 0));
            gp_Pnt c2 = center.Translated(gp_Vec(actualExpansion, actualExpansion, 0));
            largePlane = BRepBuilderAPI_MakeFace(planeGeo, c1.X(), c2.X(), c1.Y(), c2.Y());

            TopoDS_Wire projectedWire;
            try {
                gp_Dir projDir = (arcEdges.size() == 1) ? coneSurface->Axis().Direction().Reversed() : projPlane->Axis().Direction().Reversed();
                BRepProj_Projection projector(targetWire, largePlane.Face(), projDir);
                BRepBuilderAPI_MakeWire wireMaker;
                for (; projector.More(); projector.Next()) wireMaker.Add(projector.Current());
                projectedWire = wireMaker.Wire();
                ShapeFix_Wire fixer;
                fixer.Load(projectedWire);
                fixer.FixConnected();
                fixer.Perform();
                projectedWire = fixer.Wire();
                if (!CheckAndAlignWireDirection(targetWire, projectedWire)) continue;
            }
            catch (...) {
                std::cout << "[LOG] Warning: Conical projected wire failed (face " << conefaceID << ")" << std::endl;
                continue;
            }

            // 生成放样体（原逻辑不变，无命名）
            try {
                BRepOffsetAPI_ThruSections loftGenerator(Standard_True, Standard_True);
                loftGenerator.AddWire(targetWire);
                loftGenerator.AddWire(projectedWire);
                loftGenerator.SetMaxDegree(arcEdges.size() == 1 ? 3 : 5);
                loftGenerator.SetParType(Approx_ChordLength);
                loftGenerator.Build();
                if (!loftGenerator.IsDone()) throw Standard_Failure("Loft failed");
                TopoDS_Shape loftShape = loftGenerator.Shape();
                std::cout << "[LOG] Conical loft generated (face " << conefaceID << ")" << std::endl;

                // 绑定放样体到对应组件
                Standard_Integer targetComponentId = -1;
                if (faceID_ComponentIDMap.IsBound(conefaceID)) targetComponentId = faceID_ComponentIDMap.Find(conefaceID);
                if (targetComponentId != -1 && ID_Component.IsBound(targetComponentId)) {
                    if (!componentLoftsMap.IsBound(targetComponentId)) {
                        componentLoftsMap.Bind(targetComponentId, NCollection_List<TopoDS_Shape>());
                    }
                    componentLoftsMap(targetComponentId).Append(loftShape);
                }

                processedFaces.insert(conefaceID);

                // 单独导出圆锥放样体（可选，无命名）
                if (isSeparate) {
                    std::string stepFilename = std::string(filePath) + "loft_conical_" + std::to_string(conefaceID) + ".step";
                    STEPControl_Writer stepWriter;
                    stepWriter.Transfer(loftShape, STEPControl_AsIs);
                    stepWriter.Write(stepFilename.c_str());
                    std::cout << "[LOG] Conical loft exported to: " << stepFilename << std::endl;
                }
            }
            catch (...) {
                std::cout << "[LOG] Warning: Conical loft failed (face " << conefaceID << ")" << std::endl;
                continue;
            }
        }
    }

    // --------------------------
    // 第二步：处理组件（融合/未融合），统一设置名称
    // --------------------------
    std::cout << "\n[LOG] === Starting Component Naming & Fusion ===" << std::endl;

    // 1. 处理需要融合的组件（放样体 + 原组件）
    for (NCollection_DataMap<Standard_Integer, NCollection_List<TopoDS_Shape>>::Iterator it(componentLoftsMap); it.More(); it.Next()) {
        Standard_Integer componentId = it.Key();
        if (!ID_Component.IsBound(componentId)) continue;

        const TopoDS_Shape& originalComponent = ID_Component.Find(componentId);
        const NCollection_List<TopoDS_Shape>& loftShapes = it.Value();

        // 合并该组件的所有放样体
        TopoDS_Shape combinedLoft = loftShapes.First();
        for (NCollection_List<TopoDS_Shape>::Iterator loftIt(loftShapes); loftIt.More(); loftIt.Next()) {
            if (loftIt.Value().IsSame(combinedLoft)) continue;
            BRepAlgoAPI_Fuse fuser(combinedLoft, loftIt.Value());
            if (fuser.IsDone()) {
                combinedLoft = fuser.Shape();
            }
            else {
                std::cout << "[LOG] Warning: Loft fusion failed for component " << componentId << std::endl;
            }
        }

        // 融合放样体与原组件（生成最终组件）
        BRepAlgoAPI_Fuse finalFuser(originalComponent, combinedLoft);
        if (finalFuser.IsDone()) {
            TopoDS_Shape fusedComponent = finalFuser.Shape();
            componentReplacementMap.Bind(originalComponent, fusedComponent);
            std::cout << "[LOG] Component " << componentId << " fused successfully" << std::endl;

            // 核心：给融合后的组件设置原组件名称（从 m_shapeToBrepName 获取）
            SetComponentName(doc, fusedComponent, originalComponent);

            // 单独导出融合后的组件（可选，文件名=原名称）
            if (isSeparate) {
                std::string compName = shapeToBrepName.Contains(originalComponent) ? shapeToBrepName.FindFromKey(originalComponent) : "component_" + std::to_string(componentId);
                replace(compName.begin(), compName.end(), '/', '_');
                std::string compFilename = std::string(filePath) + compName + ".step";
                STEPControl_Writer stepWriter;
                stepWriter.Transfer(fusedComponent, STEPControl_AsIs);
                stepWriter.Write(compFilename.c_str());
                std::cout << "[LOG] Fused component exported to: " << compFilename << std::endl;
            }
        }
        else {
            std::cout << "[LOG] Warning: Component " << componentId << " fusion failed, using original component" << std::endl;
            // 融合失败：给原组件设置名称
            SetComponentName(doc, originalComponent, originalComponent);
        }
    }

    // 2. 处理未融合的组件（无放样体，直接设置原名称）
    for (NCollection_DataMap<Standard_Integer, TopoDS_Shape>::Iterator it(ID_Component); it.More(); it.Next()) {
        Standard_Integer componentId = it.Key();
        const TopoDS_Shape& originalComponent = it.Value();

        // 跳过已处理（已融合）的组件
        if (componentReplacementMap.IsBound(originalComponent)) continue;

        // 给未融合的组件设置原名称
        std::cout << "[LOG] Processing unmodified component " << componentId << " (no fusion)" << std::endl;
        SetComponentName(doc, originalComponent, originalComponent);

        // 单独导出未融合组件（可选，文件名=原名称）
        if (isSeparate) {
            std::string compName = shapeToBrepName.Contains(originalComponent) ? shapeToBrepName.FindFromKey(originalComponent) : "component_" + std::to_string(componentId);
            replace(compName.begin(), compName.end(), '/', '_');
            std::string compFilename = std::string(filePath) + compName + ".step";
            STEPControl_Writer stepWriter;
            stepWriter.Transfer(originalComponent, STEPControl_AsIs);
            stepWriter.Write(compFilename.c_str());
            std::cout << "[LOG] Unmodified component exported to: " << compFilename << std::endl;
        }
    }

    // --------------------------
    // 第三步：更新原模型并导出（保留所有组件名称）
    // --------------------------
    // 替换原模型中的组件（融合后的组件替代原组件）
    if (!componentReplacementMap.IsEmpty()) {
        BRepTools_ReShape reshapper;
        for (NCollection_DataMap<TopoDS_Shape, TopoDS_Shape>::Iterator it(componentReplacementMap); it.More(); it.Next()) {
            reshapper.Replace(it.Key(), it.Value());
        }
        originModel = reshapper.Apply(originModel);
        std::cout << "[LOG] Original model updated with fused components" << std::endl;

        // 给更新后的整体模型设置名称（可选）
        std::string modelName = "Final_Assembled_Model";
        TDF_Label modelLabel = shapeTool->AddShape(originModel, Standard_True, Standard_False);
        if (!modelLabel.IsNull()) {
            try {
                TDataStd_Name::Set(modelLabel, TCollection_ExtendedString(modelName.c_str()));
                std::cout << "[LOG] Final model name set: " << modelName << std::endl;
            }
            catch (Standard_Failure const& e) {
                std::cout << "[LOG] Error setting final model name: " << e.GetMessageString() << std::endl;
            }
        }
    }

    // 导出最终模型（用 STEPCAFControl_Writer 保留所有组件名称）
    std::string fusedFilename = std::string(filePath) + "final_assembled_model.step";
    std::cout << "\n[LOG] === Exporting Final Assembled Model ===" << std::endl;
    std::cout << "[LOG] Export path: " << fusedFilename << std::endl;

    STEPCAFControl_Writer cafWriter;
    cafWriter.SetNameMode(true); // 启用名称导出（关键）
    cafWriter.Transfer(doc, STEPControl_AsIs); // 传输整个文档（含所有组件标签和名称）
    if (cafWriter.Write(fusedFilename.c_str()) == IFSelect_RetDone) {
        std::cout << "[LOG] Final model exported successfully (all component names retained)" << std::endl;
    }
    else {
        std::cout << "[LOG] Error: Failed to export final model" << std::endl;
    }

    // 输出统计信息
    std::cout << "\n[LOG] === Processing Completed ===" << std::endl;
    std::cout << "[LOG] Total faces processed: " << processedFaces.size() << std::endl;
    std::cout << "[LOG] Total components processed: " << ID_Component.Size() << std::endl;
    std::cout << "[LOG] Components fused: " << componentLoftsMap.Size() << std::endl;
    std::cout << "[LOG] Components unmodified: " << (ID_Component.Size() - componentLoftsMap.Size()) << std::endl;
}
*/
//////////////////////////////////////////////////////////////////////////////////////
// 纯 C++ 版本：已移除 JS 扩展参数/返回值封装。

// 调用填缝前保存状态
void SaveCurrentModelState(const TopoDS_Shape& originModel) {
    // 使用OpenCASCADE的复制工具进行深拷贝
    BRepBuilderAPI_Copy shapeCopier(originModel);
    if (!shapeCopier.IsDone()) {
        std::cerr << "警告：模型状态保存失败，无法复制拓扑形状\n";
        return;
    }
    // 获取复制后的形状并压入栈
    TopoDS_Shape modelCopy = shapeCopier.Shape();
    modelHistoryStack.push(modelCopy);
}

// 撤回上一次填缝的执行，恢复到执行前的状态
bool UndoLastOperation(TopoDS_Shape& originModel) {
    if (modelHistoryStack.empty()) {
        std::cerr << "无法撤回：没有历史状态记录\n";
        return false;
    }

    // 弹出最近一次保存的状态并覆盖当前模型
    originModel = modelHistoryStack.top();
    modelHistoryStack.pop();
    std::cout << "已撤回上一次操作\n";
    return true;
}

bool SetNameWithUTF8(TDF_Label label, const std::string& nameStr) {
    try {
        // 方法1: 直接尝试（OCCT可能内部处理UTF-8）
        TCollection_ExtendedString extName(nameStr.c_str());
        TDataStd_Name::Set(label, extName);
        return true;
    }
    catch (const Standard_Failure& fail) {
        //std::cerr << "名称设置失败: " << fail.GetMessageString() << std::endl;

        // 方法2: 使用AsciiString中转
        try {
            TCollection_AsciiString asciiName(nameStr.c_str());
            TCollection_ExtendedString extName(asciiName);
            TDataStd_Name::Set(label, extName);
            return true;
        }
        catch (...) {
            // 方法3: 只保留ASCII字符
            std::string safeName;
            for (char c : nameStr) {
                if (static_cast<unsigned char>(c) >= 32 && static_cast<unsigned char>(c) < 127) {
                    safeName += c;
                }
            }
            if (safeName.empty()) safeName = "Unnamed";

            TCollection_ExtendedString extName(safeName.c_str());
            TDataStd_Name::Set(label, extName);
            return true;
        }
    }
    catch (...) {
        return false;
    }
}

//bool BuildXCAFAssemblyStructure(
//    const TreeNode& node,
//    const NCollection_DataMap<Standard_Integer, TopoDS_Shape>& ID_Component,
//    const NCollection_DataMap<Standard_Integer, TopoDS_Shape>& componentReplacementMap,
//    Handle(XCAFDoc_ShapeTool) assemblyTool,
//    TDF_Label parentLabel,
//    int depth = 0) {
//
//    if (node.type == "Face") {
//        return true;
//    }
//
//    // 检查是否是Model节点（需要忽略）
//    bool isModelNode = node.id == 6000000;
//    if (isModelNode) {
//        //std::cout << std::string(depth * 2, ' ') << "忽略Model节点: " << node.name << std::endl;
//
//        // 直接处理Model的子节点
//        for (const auto& child : node.children) {
//            if (!BuildXCAFAssemblyStructure(*child, ID_Component, componentReplacementMap,
//                assemblyTool, parentLabel, depth)) {
//                return false;
//            }
//        }
//        return true;
//    }
//
//    // 查找形状
//    TopoDS_Shape currentShape;
//    bool hasShape = false;
//    if (componentReplacementMap.IsBound(node.id)) {
//        currentShape = componentReplacementMap.Find(node.id);
//
//        std::cout << "find in componentReplacementMap" << std::endl;
//        hasShape = true;
//    }
//    else if (ID_Component.IsBound(node.id)) {
//        currentShape = ID_Component.Find(node.id);
//        std::cout << "find in ID_Component" << std::endl;
//        hasShape = true;
//    }
//
//    STEPControl_Writer preFuseWriter;
//    preFuseWriter.Transfer(currentShape, STEPControl_AsIs);
//    preFuseWriter.Write(("currentShape" + std::to_string(node.id) + ".step").c_str());
//
//    /*
//    std::cout << std::string(depth * 2, ' ') << "处理节点: " << node.name
//        << " [有形状: " << (hasShape ? "是" : "否")
//        << ", 子节点数: " << node.children.size() << "]" << std::endl;
//        */
//
//    TDF_Label currentLabel;
//
//    if (hasShape && !currentShape.IsNull()) {
//        if (!node.children.empty()) {
//            currentLabel = assemblyTool->NewShape();
//            assemblyTool->SetShape(currentLabel, currentShape);
//
//            // 使用UTF-8设置名称
//            SetNameWithUTF8(currentLabel, node.name);
//            //std::cout << std::string(depth * 2, ' ') << "  -> 创建装配体: " << node.name << std::endl;
//        }
//        else {
//            currentLabel = assemblyTool->AddShape(currentShape, false);
//            SetNameWithUTF8(currentLabel, node.name);
//            //std::cout << std::string(depth * 2, ' ') << "  -> 创建零件: " << node.name << std::endl;
//        }
//    }
//    else if (!node.children.empty()) {
//        currentLabel = assemblyTool->NewShape();
//        SetNameWithUTF8(currentLabel, node.name);
//        //std::cout << std::string(depth * 2, ' ') << "  -> 创建空装配体: " << node.name << std::endl;
//    }
//
//    // 如果有有效标签且不是根标签，添加到父装配体
//    if (!currentLabel.IsNull() && !parentLabel.IsNull() && currentLabel != parentLabel) {
//        assemblyTool->AddComponent(parentLabel, currentLabel, TopLoc_Location());
//    }
//
//    // 递归处理子节点
//    TDF_Label targetLabel = !currentLabel.IsNull() ? currentLabel : parentLabel;
//    for (const auto& child : node.children) {
//        if (!BuildXCAFAssemblyStructure(*child, ID_Component, componentReplacementMap,
//            assemblyTool, targetLabel, depth + 1)) {
//            return false;
//        }
//    }
//
//    return true;
//}

// 新增：将异常放样体挂载到根节点下，命名为 failed_xx
// 修正：将 TopTools_ListOfShape 中的异常放样体挂载到根节点
bool AddFailedLoftsToRoot(
    Handle(XCAFDoc_ShapeTool) assemblyTool,
    const TDF_Label& rootLabel,
    const TopTools_ListOfShape& failedLoftMap) {

    // 1. 空列表判断：无异常放样体时直接返回
    if (failedLoftMap.IsEmpty()) {
        std::cout << "No failed loft shapes to mount" << std::endl;
        return true;
    }

    // 2. 打印待挂载的异常放样体总数（TopTools_ListOfShape用Size()统计数量）
    std::cout << "Starting to mount failed loft shapes to root node, total: " << failedLoftMap.Size() << " failed lofts" << std::endl;

    int globalIndex = 1; // 全局递增序号，用于命名 failed_1, failed_2...

    // 3. 遍历TopTools_ListOfShape（OCCT原生迭代器）
    TopTools_ListIteratorOfListOfShape loftIt(failedLoftMap);
    for (; loftIt.More(); loftIt.Next()) {
        // 获取当前异常放样体（TopTools迭代器用Value()获取元素）
        const TopoDS_Shape& failedLoft = loftIt.Value();

        // 跳过空形状：避免挂载无效的空放样体
        if (failedLoft.IsNull()) {
            std::cerr << "Warning: The " << globalIndex << "-th failed loft shape is null, skipped" << std::endl;
            globalIndex++;
            continue;
        }

        // 4. 创建新Label并绑定放样体（false表示作为独立零件，非装配体）
        TDF_Label failedLabel = assemblyTool->AddShape(failedLoft, false);

        // 5. 设置放样体名称：failed_xx（全局唯一）
        std::string loftName = "failed_" + std::to_string(globalIndex);
        SetNameWithUTF8(failedLabel, loftName); // 复用已有的UTF8命名函数
        std::cout << "Mounted failed loft: " << loftName << std::endl;

        // 6. 将异常放样体挂载到根节点（TopLoc_Location()表示默认位置：原点）
        if (!failedLabel.IsNull() && !rootLabel.IsNull()) {
            assemblyTool->AddComponent(rootLabel, failedLabel, TopLoc_Location());
        }

        globalIndex++; // 全局序号递增
    }

    // 7. 打印挂载完成日志（计算实际挂载数量）
    int actualMountedCount = globalIndex - 1;
    std::cout << "Failed loft shapes mounting completed, successfully mounted: " << actualMountedCount << " lofts" << std::endl;
    return true;
}


bool BuildXCAFAssemblyStructure(
    const TreeNode& node,
    const NCollection_DataMap<Standard_Integer, TopoDS_Shape>& ID_Component,
    Handle(XCAFDoc_ShapeTool) assemblyTool,
    TDF_Label parentLabel,
    int depth = 0) {

    if (node.type == "Face") {
        return true;
    }

     //检查是否是 Model 节点 (6000000)
    if (node.id == 6000000) {
        // 直接处理 Model 的子节点，父节点不变
        for (const auto& child : node.children) {
            if (!BuildXCAFAssemblyStructure(*child, ID_Component,
                assemblyTool, parentLabel, depth)) {
                return false;
            }
        }
        return true;
    }

     //检查是否是需要特殊处理的节点 (6000001)
    //if (node.id == 6000001) {
    //     //1. 创建一个临时的空装配体作为父节点
    //    TDF_Label tempParentLabel = assemblyTool->NewShape();

    //     //2. 递归处理所有子节点，但将它们挂载到临时父节点上
    //    for (const auto& child : node.children) {
    //        if (!BuildXCAFAssemblyStructure(*child, ID_Component,
    //            assemblyTool, tempParentLabel, depth)) {
    //            return false;
    //        }
    //    }

    //     //3. 创建最终的、以 6000001 节点名称命名的装配节点
    //    TDF_Label newAssemblyLabel = assemblyTool->NewShape();
    //    SetNameWithUTF8(newAssemblyLabel, node.name);

    //     //4. 获取临时父节点下的所有子组件
    //    TDF_LabelSequence childComponents;
    //    if (assemblyTool->GetComponents(tempParentLabel, childComponents)) {
    //         //5. 将这些子组件移动到新创建的装配节点下
    //        for (int i = 1; i <= childComponents.Length(); ++i) {
    //            TDF_Label childLabel = childComponents.Value(i);
    //            // 从临时父节点移除
    //            assemblyTool->RemoveComponent(childLabel);
    //            // 添加到新的父节点
    //            assemblyTool->AddComponent(newAssemblyLabel, childLabel, TopLoc_Location());
    //        }
    //    }

    //    // 6. 将新创建的装配节点挂载到原始的父节点上
    //    if (!newAssemblyLabel.IsNull() && !parentLabel.IsNull()) {
    //        assemblyTool->AddComponent(parentLabel, newAssemblyLabel, TopLoc_Location());
    //    }

    //    // 7. 临时父节点可以被丢弃，它完成了它的使命
    //    return true;
    //}

    if (node.id == 6000001) {
        // 1. 新增：读取6000001节点的几何形状
        TopoDS_Shape currentShape;
        bool hasShape = ID_Component.IsBound(node.id);
        if (hasShape) {
            currentShape = ID_Component.Find(node.id);
            //std::cout << "6000001节点绑定几何形状，ID: " << node.id << std::endl;
        }

        // 2. 创建临时父节点（原有逻辑）
        TDF_Label tempParentLabel = assemblyTool->NewShape();
        for (const auto& child : node.children) {
            BuildXCAFAssemblyStructure(*child, ID_Component, assemblyTool, tempParentLabel, depth);
        }

        // 3. 创建6000001的正式装配标签（修改：若有几何则绑定）
        TDF_Label newAssemblyLabel = assemblyTool->NewShape();
        SetNameWithUTF8(newAssemblyLabel, node.name);
        // 新增：绑定几何形状到6000001的装配标签
        if (hasShape && !currentShape.IsNull()) {
            assemblyTool->SetShape(newAssemblyLabel, currentShape);
        }

        // 4. 迁移子节点（原有逻辑）
        TDF_LabelSequence childComponents;
        if (assemblyTool->GetComponents(tempParentLabel, childComponents)) {
            for (int i = 1; i <= childComponents.Length(); ++i) {
                TDF_Label childLabel = childComponents.Value(i);
                assemblyTool->RemoveComponent(childLabel);
                assemblyTool->AddComponent(newAssemblyLabel, childLabel, TopLoc_Location());
            }
        }

        // 5. 挂载到原始父节点（原有逻辑）
        if (!newAssemblyLabel.IsNull() && !parentLabel.IsNull()) {
            assemblyTool->AddComponent(parentLabel, newAssemblyLabel, TopLoc_Location());
        }

        return true;
    }

    // --- 以下是处理常规节点的原始逻辑 ---

    // 查找形状
    TopoDS_Shape currentShape;
    bool hasShape = false;
    if (ID_Component.IsBound(node.id)) {
        currentShape = ID_Component.Find(node.id);
        //std::cout << "found in ID_Component , id: "<< node.id << std::endl;
        hasShape = true;
    }

    TDF_Label currentLabel;

    if (hasShape && !currentShape.IsNull()) {
        if (!node.children.empty()) {
            currentLabel = assemblyTool->NewShape();
            assemblyTool->SetShape(currentLabel, currentShape);
            SetNameWithUTF8(currentLabel, node.name);
        }
        else {
            currentLabel = assemblyTool->AddShape(currentShape, false);
            SetNameWithUTF8(currentLabel, node.name);
        }
    }
    else if (!node.children.empty()) {
        currentLabel = assemblyTool->NewShape();
        SetNameWithUTF8(currentLabel, node.name);
    }

    if (!currentLabel.IsNull() && !parentLabel.IsNull() && currentLabel != parentLabel) {
        assemblyTool->AddComponent(parentLabel, currentLabel, TopLoc_Location());
    }

    TDF_Label targetLabel = !currentLabel.IsNull() ? currentLabel : parentLabel;
    for (const auto& child : node.children) {
        if (!BuildXCAFAssemblyStructure(*child, ID_Component,
            assemblyTool, targetLabel, depth + 1)) {
            return false;
        }
    }

    return true;
}

bool BuildXCAFAssemblyStructureEx(
    const TreeNode& node,
    const NCollection_DataMap<Standard_Integer, TopoDS_Shape>& ID_Component, // 仅保留ID_Component
    Handle(XCAFDoc_ShapeTool) assemblyTool,
    TDF_Label parentLabel,
    int depth = 0) {

    // Face节点直接返回（无装配节点）
    if (node.type == "Face") {
        return true;
    }

    // 保留6000000（Model节点）的特殊处理：透传父节点处理子节点
    if (node.id == 6000000) {
        for (const auto& child : node.children) {
            if (!BuildXCAFAssemblyStructureEx(*child, ID_Component, assemblyTool, parentLabel, depth)) {
                return false;
            }
        }
        return true;
    }

    // --- 以下是常规节点处理逻辑（已删除6000001节点的特殊处理）---

    // 仅从ID_Component查找形状（移除componentReplacementMap逻辑）
    TopoDS_Shape currentShape;
    bool hasShape = false;
    if (ID_Component.IsBound(node.id)) {
        currentShape = ID_Component.Find(node.id);
        hasShape = true;
        std::cout << "Found shape in ID_Component for node id: " << node.id
            << (currentShape.IsNull() ? " (shape is null)" : "") << std::endl;

        // 空形状时输出BREP（便于调试）
        if (currentShape.IsNull()) {
            std::cerr << "Warning: Node " << node.id << " has null shape in ID_Component" << std::endl;
        }
        else {
            BRepTools::Write(currentShape, ("currentShape_" + std::to_string(node.id) + ".brep").c_str());
        }
    }
    else {
        std::cout << "Node id: " << node.id << " not found in ID_Component" << std::endl;
    }

    TDF_Label currentLabel;

    // 核心逻辑：无论形状是否为空，按节点类型创建对应Label
    if (hasShape) {
        if (!currentShape.IsNull()) {
            // 情况1：有有效形状
            if (!node.children.empty()) {
                // 有子节点 → 创建装配节点并绑定形状
                currentLabel = assemblyTool->NewShape();
                assemblyTool->SetShape(currentLabel, currentShape);
                SetNameWithUTF8(currentLabel, node.name);
                std::cout << "Created assembly node with shape for node: " << node.id << std::endl;
            }
            else {
                // 无子节点 → 创建独立零件节点
                currentLabel = assemblyTool->AddShape(currentShape, false);
                SetNameWithUTF8(currentLabel, node.name);
                std::cout << "Created part node with shape for node: " << node.id << std::endl;
            }
        }
        else {
            // 情况2：形状为空 → 强制创建空装配体节点（核心改动③）
            currentLabel = assemblyTool->NewShape();
            SetNameWithUTF8(currentLabel, node.name);
            std::cerr << "Created empty assembly node for node " << node.id << " (null shape)" << std::endl;
        }
    }
    else if (!node.children.empty()) {
        // 情况3：无形状但有子节点 → 创建空装配体节点
        currentLabel = assemblyTool->NewShape();
        SetNameWithUTF8(currentLabel, node.name);
        std::cout << "Created empty assembly node for node: " << node.id << " (no shape but has children)" << std::endl;
    }

    // 将当前节点挂载到父节点（避免自引用）
    if (!currentLabel.IsNull() && !parentLabel.IsNull() && currentLabel != parentLabel) {
        assemblyTool->AddComponent(parentLabel, currentLabel, TopLoc_Location());
        std::cout << "Mounted node " << node.id << " to parent node" << std::endl;
    }

    // 递归处理子节点
    TDF_Label targetLabel = !currentLabel.IsNull() ? currentLabel : parentLabel;
    for (const auto& child : node.children) {
        if (!BuildXCAFAssemblyStructureEx(*child, ID_Component, assemblyTool, targetLabel, depth + 1)) {
            return false;
        }
    }

    return true;
}

void ValidateAssemblyStructure(Handle(XCAFDoc_ShapeTool) assemblyTool) {
    //std::cout << "\n=== 详细装配结构验证 ===" << std::endl;

    // 获取所有形状
    TDF_LabelSequence allLabels;
    assemblyTool->GetShapes(allLabels);
    //std::cout << "总形状数量: " << allLabels.Length() << std::endl;

    // 统计装配体和零件
    int assemblyCount = 0;
    int partCount = 0;

    for (int i = 1; i <= allLabels.Length(); i++) {
        TDF_Label label = allLabels.Value(i);

        Handle(TDataStd_Name) name;
        std::string nameStr = "[未命名]";
        if (label.FindAttribute(TDataStd_Name::GetID(), name)) {
            // 正确转换 TCollection_ExtendedString 到 std::string
            TCollection_ExtendedString extStr = name->Get();
            char* cStr = new char[extStr.LengthOfCString() + 1];
            extStr.ToUTF8CString(cStr);
            nameStr = std::string(cStr);
            delete[] cStr;
        }

        if (assemblyTool->IsAssembly(label)) {
            assemblyCount++;
            TDF_LabelSequence components;
            if (assemblyTool->GetComponents(label, components)) {
                //std::cout << "装配体[" << i << "]: " << nameStr
                    //<< " 有 " << components.Length() << " 个子组件" << std::endl;

                // 打印子组件信息
                for (int j = 1; j <= components.Length(); j++) {
                    Handle(TDataStd_Name) compName;
                    std::string compNameStr = "[未命名]";
                    if (components.Value(j).FindAttribute(TDataStd_Name::GetID(), compName)) {
                        TCollection_ExtendedString compExtStr = compName->Get();
                        char* compCStr = new char[compExtStr.LengthOfCString() + 1];
                        compExtStr.ToUTF8CString(compCStr);
                        compNameStr = std::string(compCStr);
                        delete[] compCStr;
                    }
                    //std::cout << "  -> 子组件 " << j << ": " << compNameStr << std::endl;
                }
            }
            else {
                //std::cout << "装配体[" << i << "]: " << nameStr << " 无子组件" << std::endl;
            }
        }
        else {
            partCount++;
            //std::cout << "零件[" << i << "]: " << nameStr << std::endl;
        }
    }

    //std::cout << "装配体数量: " << assemblyCount << std::endl;
    //std::cout << "零件数量: " << partCount << std::endl;
}

void ValidateExportedSTEP(const std::string& filename) {
    //std::cout << "\n=== 验证导出的STEP文件 ===" << std::endl;

    // 检查文件大小
    std::ifstream file(filename, std::ios::binary | std::ios::ate);
    if (file.is_open()) {
        std::cout << "STEP文件大小: " << file.tellg() << " 字节" << std::endl;
        file.close();
    }

    // 重新读取STEP文件验证内容
    STEPControl_Reader reader;
    IFSelect_ReturnStatus status = reader.ReadFile(filename.c_str());
    if (status == IFSelect_RetDone) {
        //std::cout << "STEP文件读取成功" << std::endl;

        // 检查实体数量
        int nbRoots = reader.NbRootsForTransfer();
        //std::cout << "可传输的根实体数量: " << nbRoots << std::endl;

        // 检查装配结构
        reader.PrintCheckLoad(Standard_False, IFSelect_ItemsByEntity);
    }
    else {
        //std::cout << "警告: 无法读取STEP文件进行验证" << std::endl;
    }
}

//// 主函数：根据JSON树结构组织组件并导出STEP
//bool OrganizeAndExportAssemblyXCAF(
//    const std::unique_ptr<TreeNode>& jsonRoot,
//    const NCollection_DataMap<Standard_Integer, TopoDS_Shape>& ID_Component,
//    const NCollection_DataMap<Standard_Integer, TopoDS_Shape>& componentReplacementMap,
//    const std::string& filePath) {
//
//    if (!jsonRoot) {
//        std::cerr << "error json Null" << std::endl;
//        return false;
//    }
//
//    //std::cout << "开始使用XCAF文档组织装配结构..." << std::endl;
//
//    // 创建新的XCAF文档
//    Handle(TDocStd_Document) doc;
//    Handle(XCAFApp_Application) app = XCAFApp_Application::GetApplication();
//    app->NewDocument("MDTV-XCAF", doc);
//
//    if (doc.IsNull()) {
//        //std::cerr << "错误: 无法创建XCAF文档" << std::endl;
//        return false;
//    }
//
//    // 获取形状工具
//    Handle(XCAFDoc_ShapeTool) assemblyTool = XCAFDoc_DocumentTool::ShapeTool(doc->Main());
//    Handle(XCAFDoc_ColorTool) colorTool = XCAFDoc_DocumentTool::ColorTool(doc->Main());
//
//    // 构建XCAF装配结构
//    std::cout << "构建XCAF装配结构..." << std::endl;
//    if (!BuildXCAFAssemblyStructure(*jsonRoot, ID_Component, componentReplacementMap,
//        assemblyTool, TDF_Label(), 0)) {
//        //std::cerr << "错误: 构建XCAF装配结构失败" << std::endl;
//        return false;
//    }
//
//    // 验证装配结构
//    ValidateAssemblyStructure(assemblyTool);
//
//    // 导出STEP文件
//    std::string outputFilename = filePath + "organized_assembly_xcaf.step";
//    //std::cout << "使用STEPCAFControl_Writer导出到: " << outputFilename << std::endl;
//
//    // 设置STEP导出参数
//    Interface_Static::SetCVal("write.step.schema", "AP214");
//    Interface_Static::SetIVal("write.step.assembly", 1);
//    Interface_Static::SetCVal("write.step.unit", "MM");
//
//    // 关键：设置字符编码
//    Interface_Static::SetCVal("write.step.codepage", "UTF-8");
//    Interface_Static::SetIVal("write.step.product.name", 1);
//    Interface_Static::SetIVal("write.step.product.mode", 1);
//
//    // 尝试不同的编码设置
//    Interface_Static::SetCVal("write.step.name", "UTF-8");
//
//    STEPCAFControl_Writer writer;
//
//    // 设置writer的编码参数
//    writer.SetNameMode(Standard_True);  // 启用名称导出
//
//    // 传输整个文档
//    if (!writer.Transfer(doc, STEPControl_AsIs)) {
//        //std::cerr << "错误: 文档传输失败" << std::endl;
//        return false;
//    }
//
//    // 写入文件
//    IFSelect_ReturnStatus status = writer.Write(outputFilename.c_str());
//    if (status != IFSelect_RetDone) {
//        //std::cerr << "错误: STEP文件写入失败，状态: " << status << std::endl;
//        return false;
//    }
//
//    //std::cout << "装配体导出成功: " << outputFilename << std::endl;
//
//    // 验证导出的文件
//    //ValidateExportedSTEP(outputFilename);
//
//    return true;
//}

bool OrganizeAndExportAssemblyXCAF(
    const std::unique_ptr<TreeNode>& jsonRoot,
    const NCollection_DataMap<Standard_Integer, TopoDS_Shape>& ID_Component,
    const TopTools_ListOfShape& failedLoftMap, // 新增
    const std::string& filePath) {

    if (!jsonRoot) {
        std::cerr << "error json Null" << std::endl;
        return false;
    }

    std::cout << "开始使用XCAF文档组织装配结构..." << std::endl;

    // 创建新的XCAF文档
    Handle(TDocStd_Document) doc;
    Handle(XCAFApp_Application) app = XCAFApp_Application::GetApplication();
    app->NewDocument("MDTV-XCAF", doc);

    if (doc.IsNull()) {
        std::cerr << "错误: 无法创建XCAF文档" << std::endl;
        return false;
    }

    // 获取形状工具
    Handle(XCAFDoc_ShapeTool) assemblyTool = XCAFDoc_DocumentTool::ShapeTool(doc->Main());
    Handle(XCAFDoc_ColorTool) colorTool = XCAFDoc_DocumentTool::ColorTool(doc->Main());

    // 1. 构建原有装配结构
    std::cout << "构建XCAF装配结构..." << std::endl;
    if (!BuildXCAFAssemblyStructure(*jsonRoot, ID_Component,
        assemblyTool, TDF_Label(), 0)) {
        std::cerr << "错误: 构建XCAF装配结构失败" << std::endl;
        return false;
    }

    // 2. 新增：挂载异常放样体到根节点
    if (!AddFailedLoftsToRoot(assemblyTool, doc->Main(), failedLoftMap)) {
        std::cerr << "Warning: Mounting the abnormal layout body failed, but it does not affect the export of the main assembly" << std::endl;
    }

    // 验证装配结构
    //ValidateAssemblyStructure(assemblyTool);

    // 导出STEP文件（原有逻辑不变）
    std::string outputFilename = filePath + "fused_model.step";
    Interface_Static::SetCVal("write.step.schema", "AP214");
    Interface_Static::SetIVal("write.step.assembly", 1);
    Interface_Static::SetCVal("write.step.unit", "MM");
    Interface_Static::SetCVal("write.step.codepage", "UTF-8");
    Interface_Static::SetIVal("write.step.product.name", 1);
    Interface_Static::SetIVal("write.step.product.mode", 1);
    Interface_Static::SetCVal("write.step.name", "UTF-8");

    STEPCAFControl_Writer writer;
    writer.SetNameMode(Standard_True);
    if (!writer.Transfer(doc, STEPControl_AsIs)) {
        std::cerr << "错误: 文档传输失败" << std::endl;
        return false;
    }

    IFSelect_ReturnStatus status = writer.Write(outputFilename.c_str());
    if (status != IFSelect_RetDone) {
        std::cerr << "错误: STEP文件写入失败，状态: " << status << std::endl;
        return false;
    }

    std::cout << "装配体导出成功: " << outputFilename << std::endl;
    //ValidateExportedSTEP(outputFilename);

    return true;
}

bool OrganizeAndExportAssemblyXCAFEx(
    const std::unique_ptr<TreeNode>& jsonRoot,
    const NCollection_DataMap<Standard_Integer, TopoDS_Shape>& ID_Component, // 仅保留ID_Component
    const TopTools_ListOfShape& failedLoftMap,
    const std::string& filePath) {

    if (!jsonRoot) {
        std::cerr << "Error: jsonRoot is null" << std::endl;
        return false;
    }

    std::cout << "开始使用XCAF文档组织装配结构..." << std::endl;

    // 创建新的XCAF文档
    Handle(TDocStd_Document) doc;
    Handle(XCAFApp_Application) app = XCAFApp_Application::GetApplication();
    app->NewDocument("MDTV-XCAF", doc);

    if (doc.IsNull()) {
        std::cerr << "错误: 无法创建XCAF文档" << std::endl;
        return false;
    }

    // 获取形状工具
    Handle(XCAFDoc_ShapeTool) assemblyTool = XCAFDoc_DocumentTool::ShapeTool(doc->Main());
    Handle(XCAFDoc_ColorTool) colorTool = XCAFDoc_DocumentTool::ColorTool(doc->Main());

    // 1. 构建原有装配结构（仅传ID_Component）
    std::cout << "构建XCAF装配结构..." << std::endl;
    if (!BuildXCAFAssemblyStructureEx(*jsonRoot, ID_Component, assemblyTool, TDF_Label(), 0)) {
        std::cerr << "错误: 构建XCAF装配结构失败" << std::endl;
        return false;
    }

    // 2. 挂载异常放样体到根节点
    if (!AddFailedLoftsToRoot(assemblyTool, doc->Main(), failedLoftMap)) {
        std::cerr << "Warning: Mounting the abnormal layout body failed, but it does not affect the export of the main assembly" << std::endl;
    }

    // 验证装配结构
    ValidateAssemblyStructure(assemblyTool);

    // 导出STEP文件（原有逻辑不变）
    std::string outputFilename = filePath + "organized_assembly_xcaf.step";
    Interface_Static::SetCVal("write.step.schema", "AP214");
    Interface_Static::SetIVal("write.step.assembly", 1);
    Interface_Static::SetCVal("write.step.unit", "MM");
    Interface_Static::SetCVal("write.step.codepage", "UTF-8");
    Interface_Static::SetIVal("write.step.product.name", 1);
    Interface_Static::SetIVal("write.step.product.mode", 1);
    Interface_Static::SetCVal("write.step.name", "UTF-8");

    STEPCAFControl_Writer writer;
    writer.SetNameMode(Standard_True);
    if (!writer.Transfer(doc, STEPControl_AsIs)) {
        std::cerr << "错误: 文档传输失败" << std::endl;
        return false;
    }

    IFSelect_ReturnStatus status = writer.Write(outputFilename.c_str());
    if (status != IFSelect_RetDone) {
        std::cerr << "错误: STEP文件写入失败，状态: " << status << std::endl;
        return false;
    }

    std::cout << "装配体导出成功: " << outputFilename << std::endl;
    ValidateExportedSTEP(outputFilename);

    // 释放文档资源（优化）
    if (!doc.IsNull()) {
        app->Close(doc);
    }

    return true;
}

bool HasChildWithShapeType(const std::unique_ptr<TreeNode>& node) {
    if (!node || node->children.empty()) return false;

    // 遍历所有子节点（递归检查，包括子节点的子节点）
    for (const auto& child : node->children) {
        if (!child) continue;

        // 当前子节点Type=Shape，直接返回true
        if (child->type == "Shape") {
            return true;
        }

        // 递归检查子节点的子节点
        if (HasChildWithShapeType(child)) {
            return true;
        }
    }

    return false;
}

int SetShapeNodesWithShapeChildToNull(
    const std::unique_ptr<TreeNode>& jsonRoot,
    NCollection_DataMap<Standard_Integer, TopoDS_Shape>& ID_Component)
{
    // 输入校验
    if (!jsonRoot) {
        std::cerr << "Error: jsonRoot is null, cannot process ID_Component" << std::endl;
        return 0;
    }
    if (ID_Component.IsEmpty()) {
        std::cout << "Warning: ID_Component is empty, no components to process" << std::endl;
        return 0;
    }

    int modifiedCount = 0; // 记录修改的节点数量
    std::unordered_set<Standard_Integer> processedNodeIds; // 避免重复处理

    // 第一步：递归遍历JSON树，收集所有满足条件的节点ID
    std::unordered_set<Standard_Integer> targetNodeIds;
    std::function<void(const std::unique_ptr<TreeNode>&)> collectTargetNodes =
        [&](const std::unique_ptr<TreeNode>& node) {
        if (!node) return;

        // 检查当前节点是否满足条件：有子节点 + 子节点中包含Type=Shape的节点
        if (!node->children.empty() && HasChildWithShapeType(node)) {
            targetNodeIds.insert(node->id);
            std::cout << "Node " << node->id << " meets condition: has children and child with Type=Shape" << std::endl;
        }

        // 递归处理子节点
        for (const auto& child : node->children) {
            collectTargetNodes(child);
        }
        };

    // 执行收集逻辑
    collectTargetNodes(jsonRoot);
    std::cout << "Found " << targetNodeIds.size() << " nodes that meet the condition" << std::endl;

    // 第二步：遍历ID_Component，修改符合条件的节点Shape为空
    for (NCollection_DataMap<Standard_Integer, TopoDS_Shape>::Iterator it(ID_Component);
        it.More(); it.Next()) {
        Standard_Integer nodeId = it.Key();
        TopoDS_Shape& componentShape = ID_Component.ChangeFind(nodeId); // 获取可修改的Shape引用

        // 跳过已处理的节点，避免重复操作
        if (processedNodeIds.count(nodeId)) continue;
        processedNodeIds.insert(nodeId);

        // 检查当前节点ID是否在目标列表中
        if (targetNodeIds.count(nodeId)) {
            // 将Shape设为空（TopoDS_Shape默认构造即为空形状）
            componentShape = TopoDS_Shape();
            modifiedCount++;
            std::cout << "Modified node " << nodeId << " in ID_Component: set shape to null" << std::endl;
        }
    }

    // 输出最终统计
    std::cout << "Processing completed. Total nodes in ID_Component: " << ID_Component.Size()
        << ", Modified nodes: " << modifiedCount << std::endl;

    return modifiedCount;
}
/*
bool WriteShapeBrepMapToFile(ModelIO& modelIO, const std::string& outputFilePath) {
    //SetConsoleEncoding();

    // 直接通过 ModelIO 接口获取数据（无 std::map 转换，无冲突）
    Standard_Integer shapeCount = modelIO.GetShapeCount();
    std::map<Standard_Integer, std::string> stepIdToBrepName; // 仅用于临时存储名称（可选）

    // 验证缓存有效性
    if (shapeCount == 0) {
        std::cerr << "Error: No shapes cached. 缓存形状数=" << shapeCount << std::endl;
        return false;
    }

    // 打开输出文件
    std::ofstream outFile(outputFilePath, std::ios::out | std::ios::trunc);
    if (!outFile.is_open()) {
        std::cerr << "Error: Failed to open file - " << outputFilePath << std::endl;
        return false;
    }

    // 写入UTF-8 BOM + 文件头
    outFile << "\xEF\xBB\xBF";
    outFile << "=== Shape → STEP Entity ID → BREP Name Mapping ===" << std::endl;
    outFile << std::left
        << std::setw(20) << "Shape HashCode"
        << std::setw(18) << "STEP Entity ID"
        << "BREP Name" << std::endl;
    outFile << "------------------------------------------------------------" << std::endl;

    const Standard_Integer HASH_UPPER_BOUND = INT_MAX;
    // 直接遍历形状索引（OCCT 专用容器，无冲突）
    for (Standard_Integer idx = 1; idx <= shapeCount; idx++) {
        TopoDS_Shape shape = modelIO.GetShapeByIndex(idx);
        Standard_Integer stepId = modelIO.GetStepIdByShapeIndex(idx);
        std::string brepName = modelIO.GetBrepNameByStepId(stepId);

        if (!shape.IsNull() && stepId != -1) {
            Standard_Integer shapeHash = shape.HashCode(HASH_UPPER_BOUND);
            // 写入数据（格式化对齐）
            outFile << std::left
                << std::setw(20) << shapeHash
                << std::setw(18) << stepId
                << brepName << std::endl;
        }
    }

    // 写入统计信息
    outFile << "------------------------------------------------------------" << std::endl;
    outFile << "Total mapped shapes: " << shapeCount << std::endl;
    outFile << "Total BREP names (from Step ID mapping): " << modelIO.GetShapeCount() << std::endl; // 原有统计
    outFile << std::endl; // 空行分隔，格式更清晰

    // ======================================
    // 新增：遍历 m_shapeToBrepName 并写入文件
    // ======================================
    outFile << "=== 补充：TopoDS_Shape → BREP Name 直接映射（m_shapeToBrepName） ===" << std::endl;
    outFile << std::left
        << std::setw(20) << "Shape HashCode"
        << "BREP Name (from m_shapeToBrepName)" << std::endl;
    outFile << "------------------------------------------------------------" << std::endl;

    // 遍历 NCollection_IndexedDataMap（OCCT 容器遍历方式）
    Standard_Integer directMapCount = shapeToBrepName.Size();
    for (Standard_Integer i = 1; i <= directMapCount; ++i) {
        TopoDS_Shape shape = shapeToBrepName.FindKey(i); // 获取键（TopoDS_Shape）
        std::string brepName = shapeToBrepName.FindFromIndex(i); // 获取值（BREP名称）

        if (!shape.IsNull()) {
            Standard_Integer shapeHash = shape.HashCode(HASH_UPPER_BOUND);
            // 写入直接映射数据（格式化对齐，与上文风格一致）
            outFile << std::left
                << std::setw(20) << shapeHash
                << brepName << std::endl;
        }
    }

    // 新增映射的统计信息
    outFile << "------------------------------------------------------------" << std::endl;
    outFile << "Total direct mapped shapes (m_shapeToBrepName): " << directMapCount << std::endl;
    outFile << std::endl; // 空行分隔
    // ======================================
    // 新增结束
    // ======================================

    // ======================================
    // 追加：遍历 TopTools_ListOfShape components 并匹配 BREP 名称
    // ======================================
    outFile << "=== 追加：Components List → BREP Name 映射（from m_shapeToBrepName） ===" << std::endl;
    outFile << std::left
        << std::setw(20) << "Component HashCode"
        << "Component Index"
        << "BREP Name (from m_shapeToBrepName)" << std::endl;
    outFile << "------------------------------------------------------------" << std::endl;

    Standard_Integer componentIndex = 0;
    Standard_Integer matchedCount = 0; // 单独统计匹配数，避免使用this
    TopTools_ListIteratorOfListOfShape compIt(components); // TopTools_ListOfShape 遍历器
    for (; compIt.More(); compIt.Next()) {
        componentIndex++;
        TopoDS_Shape component = compIt.Value(); // 获取当前组件

        if (component.IsNull()) {
            outFile << std::left
                << std::setw(20) << "NULL_SHAPE"
                << std::setw(14) << componentIndex
                << "NULL_Component" << std::endl;
            continue;
        }

        // 计算组件哈希值（用于唯一标识）
        Standard_Integer compHash = component.HashCode(HASH_UPPER_BOUND);
        // 从 m_shapeToBrepName 查找对应 BREP 名称
        std::string compBrepName = "Unmatched_Component"; // 默认名称（未找到匹配时）
        if (shapeToBrepName.Contains(component)) { // 检查组件是否在映射中
            compBrepName = shapeToBrepName.FindFromKey(component); // 获取匹配的 BREP 名称
            matchedCount++; // 匹配成功，计数+1
        }

        // 写入组件数据（格式化对齐，与整体风格一致）
        outFile << std::left
            << std::setw(20) << compHash
            << std::setw(14) << componentIndex
            << compBrepName << std::endl;
    }

    // 组件列表的统计信息（使用提前统计的 matchedCount，无this）
    outFile << "------------------------------------------------------------" << std::endl;
    outFile << "Total components in list: " << componentIndex << std::endl;
    outFile << "Matched BREP names: " << matchedCount << std::endl;
    // ======================================
    // 追加结束
    // ======================================

    outFile.close();
    std::cout << "Success: Write " << shapeCount << " shapes + " << directMapCount << " direct mapped shapes + "
        << componentIndex << " components to " << outputFilePath << std::endl;
    return true;
}
*/
//////////////////////////////////////////////////////////////////////////////////////
// 纯 C++ 对外接口
//
// 说明：
// 1. 以下函数替代原来的脚本扩展封装。
// 2. 调用顺序通常为：ComputeInit(stepFile) -> ComputeAngle/ComputeDistance/FindParallelFaces/WhichIsCone -> PerformAll。
// 3. filePath 建议传输出目录路径，例如 "./result/"。

namespace CascadeFill {

static std::vector<Standard_Integer> ToStandardIds(const int* faceIDs, int idSize)
{
    if (idSize < 0) {
        throw std::invalid_argument("idSize must be >= 0");
    }
    if (idSize > 0 && faceIDs == nullptr) {
        throw std::invalid_argument("faceIDs is null while idSize > 0");
    }

    std::vector<Standard_Integer> ids;
    ids.reserve(static_cast<std::size_t>(idSize));
    for (int i = 0; i < idSize; ++i) {
        ids.push_back(static_cast<Standard_Integer>(faceIDs[i]));
    }
    return ids;
}

static std::vector<Standard_Integer> ToStandardIds(const std::vector<int>& faceIDs)
{
    std::vector<Standard_Integer> ids;
    ids.reserve(faceIDs.size());
    for (int id : faceIDs) {
        ids.push_back(static_cast<Standard_Integer>(id));
    }
    return ids;
}

void ComputeInit(const char* fileName)
{
    if (fileName == nullptr) {
        throw std::invalid_argument("fileName is null");
    }
    Initialize(fileName);
}

void PrintTime()
{
    printCurrentTime();
    // WriteShapeBrepMapToFile(g_modelIO, "Shape_BREP_Map.txt");
}

double ComputeFaceProperty(int faceID, int calcBranch, int typeBranch)
{
    const double result = FaceProperty1(faceID, ID_FaceMap, calcBranch, typeBranch);
    PrintFaceProperty(faceID, ID_FaceMap);
    return result;
}

double ComputePairDist(int ref1, int ref2)
{
    return ComputeFacePairDistance(ref1, ref2);
}

double ComputePairAngle(int ref1, int ref2)
{
    return ComputeFacePairAngle(ref1, ref2);
}

// 传入 -1 时只读取当前容差；传入其他值时设置容差，并返回设置后的当前容差。
double SetTolerance(double value)
{
    if (value != -1.0) {
        tor = value;
    }
    return tor;
}

void ComputeAngle(double minAngle, double maxAngle, const char* filePath)
{
    if (filePath == nullptr) {
        throw std::invalid_argument("filePath is null");
    }

    ComputeAngEx(
        minAngle,
        maxAngle,
        resultAngle,
        faces,
        face_IDMap,
        faceID_ComponentIDMap,
        filePath);
}

void ComputeDistance(double minDist, double maxDist, const char* filePath)
{
    if (filePath == nullptr) {
        throw std::invalid_argument("filePath is null");
    }

    ComputeDistEx(
        minDist,
        maxDist,
        resultDist,
        faces,
        face_IDMap,
        faceID_ComponentIDMap,
        filePath,
        true);
}

void FindParallelFaces(double minDist, double maxDist, const char* filePath)
{
    if (filePath == nullptr) {
        throw std::invalid_argument("filePath is null");
    }

    FindFacingParallelFacesEx2(
        tor,
        0.1,
        faces,
        resultParallelMap,
        face_IDMap,
        faceID_ComponentIDMap,
        ID_Component,
        filePath,
        minDist,
        maxDist);
}

void WhichIsCone(double minC, double maxC, const char* filePath)
{
    if (filePath == nullptr) {
        throw std::invalid_argument("filePath is null");
    }

    FindConeFacesSem(
        faces,
        face_IDMap,
        ID_coneFaceMap,
        filePath,
        minC,
        maxC);
}

void PerformParallel(const int* faceIDs, int idSize, const char* filePath, bool isSeparate)
{
    if (filePath == nullptr) {
        throw std::invalid_argument("filePath is null");
    }

    std::vector<Standard_Integer> IDs = ToStandardIds(faceIDs, idSize);

    // 原封装版本中这里的实际执行代码也是注释状态：
    // PerformStrictlyParallelEx2(IDs, resultParallelMap, ID_FaceMap, ID_Component,
    //     faceID_ComponentIDMap, originShape, filePath, isSeparate);
    (void)IDs;
    (void)isSeparate;
}

void PerformParallel(const std::vector<int>& faceIDs, const char* filePath, bool isSeparate)
{
    PerformParallel(faceIDs.data(), static_cast<int>(faceIDs.size()), filePath, isSeparate);
}

void PerformAll(const int* faceIDs, int idSize, const char* filePath, bool isSeparate)
{
    if (filePath == nullptr) {
        throw std::invalid_argument("filePath is null");
    }

    std::vector<Standard_Integer> IDs = ToStandardIds(faceIDs, idSize);

#if 1
    // SaveCurrentModelState(originShape);
    // PerformAllFacesEx3(IDs, resultAngle, resultParallelMap, ID_FaceMap, ID_coneFaceMap,
    //     faceID_ComponentIDMap, ID_Component, originShape, filePath, isSeparate);

    std::unique_ptr<TreeNode> root_node = parse_json_to_tree(json_data);

    PerformAllFacesEx5(
        IDs,
        resultAngle,
        resultParallelMap,
        ID_FaceMap,
        ID_coneFaceMap,
        faceID_ComponentIDMap,
        ID_Component,
        filePath,
        isSeparate,
        root_node);

    OrganizeAndExportAssemblyXCAF(
        root_node,
        ID_Component,
        failedLoftMap,
        filePath);

    std::cout << "0.4" << std::endl;
#endif
}

void PerformAll(const std::vector<int>& faceIDs, const char* filePath, bool isSeparate)
{
    PerformAll(faceIDs.data(), static_cast<int>(faceIDs.size()), filePath, isSeparate);
}

void Debug()
{
    DebugFile();
}

// 原封装版本 GetEntryEx 注释掉了返回逻辑。纯 C++ 版本直接返回全局 ModelIO 指针。
ModelIO* GetEntryEx()
{
    return &g_modelIO;
}

// 原封装版本 SetDb 只是把整数句柄转成 ModelIO&，没有实际赋值/初始化。
// 这里保留接口占位，避免破坏原调用流程；如果要切换数据库对象，需要确认 ModelIO 是否支持安全拷贝或引用绑定。
void SetDb(ModelIO* db)
{
    if (db == nullptr) {
        throw std::invalid_argument("db is null");
    }
    (void)db;
}

} // namespace CascadeFill

#ifdef CASCADE_FILL_STANDALONE_DEMO
int main(int argc, char** argv)
{
    if (argc < 3) {
        std::cerr << "Usage: " << argv[0] << " input.step output_dir" << std::endl;
        return 1;
    }

    try {
        CascadeFill::ComputeInit(argv[1]);
        CascadeFill::PrintTime();

        // 示例：如果你需要执行填缝，把 faceIds 改成实际面 ID。
        std::vector<int> faceIds;
        CascadeFill::ComputeAngle(0.0, 180.0, argv[2]);
        CascadeFill::ComputeDistance(0.0, 1000.0, argv[2]);
        CascadeFill::FindParallelFaces(0.0, 1000.0, argv[2]);
        CascadeFill::WhichIsCone(0.0, 180.0, argv[2]);
        CascadeFill::PerformAll(faceIds, argv[2], true);
    }
    catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return 2;
    }

    return 0;
}
#endif
