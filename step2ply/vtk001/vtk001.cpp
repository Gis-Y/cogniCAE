
#define _CRT_SECURE_NO_WARNINGS

#include <vtkAutoInit.h> 
VTK_MODULE_INIT(vtkRenderingOpenGL2);
VTK_MODULE_INIT(vtkInteractionStyle);

//#include <gts.h>

#include <vtkSmartPointer.h>
#include <vtkRenderer.h>
#include <vtkRenderWindow.h>
#include <vtkRenderWindowInteractor.h>
#include <vtkPolyDataMapper.h>
#include <vtkActor.h>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Shell.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <iomanip>  // 用于std::setprecision

#include <STEPControl_Controller.hxx> 
#include <STEPControl_Writer.hxx> 
#include <Interface_Static.hxx>
#include <STEPControl_Reader.hxx> 

#include <XSControl_WorkSession.hxx>
#include <XSControl_TransferReader.hxx>
#include <STEPConstruct_Styles.hxx>
#include <TColStd_HSequenceOfTransient.hxx>
#include <STEPConstruct.hxx>
#include <StepVisual_StyledItem.hxx>

#include <vtkPolyData.h>
#include <BRep_Tool.hxx>

#include <iostream>
#include <vtkSmartPointer.h>
#include <vtkRenderer.h>
#include <vtkRenderWindow.h>
#include <vtkRenderWindowInteractor.h>
#include <vtkPolyDataMapper.h>
#include <vtkActor.h>
#include <TopoDS_Shape.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRep_Builder.hxx>
#include <BRepTools.hxx>
#include <BRep_Tool.hxx>
#include <Poly_Triangulation.hxx>
#include <vtkTriangleFilter.h>
#include <vtkPolyDataNormals.h>
#include <vtkAppendPolyData.h>
#include <vtkCleanPolyData.h>
#include <vtkDoubleArray.h>
#include <vtkPolyData.h>
#include <vtkPointData.h>
#include <BRepAdaptor_Surface.hxx>
#include <vtkExtractEdges.h>
#include <vtkProperty.h>
#include <vtkKdTree.h>
#include <vtkFeatureEdges.h>

#include <Poly.hxx>
#include <Poly_Connect.hxx>
#include <Poly_Triangulation.hxx>
#include <gp_Pln.hxx>

#include <TopTools_ListOfShape.hxx>
#include <TopExp.hxx>
#include <TopoDS_Edge.hxx>
#include <BRepAdaptor_CompCurve.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <GCPnts_UniformAbscissa.hxx>

#include <GeomLib.hxx>
#include <GeomLib_Tool.hxx>

#include <unordered_set>
#include <set>
#include <string>
#include <algorithm>
#include <iomanip>
#include <limits>
#include <functional>
#include <fstream>

// 包围盒测试需要的额外头文件
#include <Standard.hxx>
#include <Standard_Real.hxx>
#include <Standard_Integer.hxx>
#include <Bnd_Box.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <STEPCAFControl_Reader.hxx>
#include <XCAFApp_Application.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <BinXCAFDrivers.hxx>
#include <TDocStd_Document.hxx>
#include <TDF_LabelSequence.hxx>

#include <vector>
#include <map>
using namespace std;


#include <iostream>
#include <cmath>

#include "../vtkTriangleAlgorithm.hxx"
#include "../vtk_occAdaptor.hxx"
#include "../cmdLineParser.hxx"
#include "../dcip_ply_io.hxx"

using namespace dcip_ply;

inline std::string generateSTLFilename(const std::string& plyFilename);
inline bool writeTrianglePartToSTL(const std::string& filename, const triangle_part_t& mesh);

extern int TransStep2PLYWrap(int argc, char** argv);

extern int testCase01();
extern int testCase02(const string& filename);
extern int RunTestCase();
//extern inline int TestReadPly();

// 包围盒检测函数
void analyzeSTEPStructure(const string& filename) {
    cout << "=== STEP File Structure Analysis ===" << endl;
    
    Handle(TDocStd_Document) doc;
    Handle(XCAFDoc_ShapeTool) ST;
    Handle(XCAFApp_Application) anApp = XCAFApp_Application::GetApplication();
    BinXCAFDrivers::DefineFormat(anApp);
    anApp->NewDocument("BinXCAF", doc);
    
    STEPCAFControl_Reader aStepReader;
    aStepReader.SetColorMode(true);
    aStepReader.SetNameMode(true);
    
    if (aStepReader.ReadFile(filename.c_str()) != IFSelect_RetDone) {
        cout << "Failed to read STEP file: " << filename << endl;
        return;
    }
    
    aStepReader.Transfer(doc);
    ST = XCAFDoc_DocumentTool::ShapeTool(doc->Main());
    
    // 分析标签层次结构
    TDF_LabelSequence freeShapes;
    ST->GetFreeShapes(freeShapes);
    cout << "Free shapes count: " << freeShapes.Length() << endl;
    
    TDF_LabelSequence allShapes;
    ST->GetShapes(allShapes);
    cout << "All shapes count: " << allShapes.Length() << endl;
    
    // 分析每个自由形状
    for (int i = 1; i <= freeShapes.Length(); ++i) {
        TDF_Label label = freeShapes.Value(i);
        TopoDS_Shape shape;
        ST->GetShape(label, shape);
        
        cout << "\n--- Free Shape " << i << " ---" << endl;
        cout << "Shape type: " << shape.ShapeType() << endl;
        
        // 检查是否有位置信息
        TopLoc_Location loc = ST->GetLocation(label);
        cout << "Has location: " << (!loc.IsIdentity() ? "YES" : "NO") << endl;
        if (!loc.IsIdentity()) {
            gp_Trsf trsf = loc.Transformation();
            cout << "Translation: (" << trsf.TranslationPart().X() << ", " 
                 << trsf.TranslationPart().Y() << ", " << trsf.TranslationPart().Z() << ")" << endl;
        }
        
        // 统计子形状
        int faceCount = 0, edgeCount = 0, vertexCount = 0;
        for (TopExp_Explorer exp(shape, TopAbs_FACE); exp.More(); exp.Next()) faceCount++;
        for (TopExp_Explorer exp(shape, TopAbs_EDGE); exp.More(); exp.Next()) edgeCount++;
        for (TopExp_Explorer exp(shape, TopAbs_VERTEX); exp.More(); exp.Next()) vertexCount++;
        
        cout << "Faces: " << faceCount << ", Edges: " << edgeCount << ", Vertices: " << vertexCount << endl;
        
        // 计算这个形状的包围盒
        Bnd_Box bbox;
        BRepBndLib::Add(shape, bbox);
        if (!bbox.IsVoid()) {
            Standard_Real x1, y1, z1, x2, y2, z2;
            bbox.Get(x1, y1, z1, x2, y2, z2);
            cout << "BBox: (" << x1 << "," << y1 << "," << z1 << ") to (" << x2 << "," << y2 << "," << z2 << ")" << endl;
        }
        
        // 检查是否为装配体
        if (ST->IsAssembly(label)) {
            cout << "This is an ASSEMBLY" << endl;
            TDF_LabelSequence components;
            ST->GetComponents(label, components);
            cout << "Components count: " << components.Length() << endl;
            
            for (int j = 1; j <= components.Length(); ++j) {
                TDF_Label compLabel = components.Value(j);
                TopoDS_Shape compShape;
                ST->GetShape(compLabel, compShape);
                
                TopLoc_Location compLoc = ST->GetLocation(compLabel);
                cout << "  Component " << j << " has location: " << (!compLoc.IsIdentity() ? "YES" : "NO") << endl;
                if (!compLoc.IsIdentity()) {
                    gp_Trsf trsf = compLoc.Transformation();
                    cout << "    Translation: (" << trsf.TranslationPart().X() << ", " 
                         << trsf.TranslationPart().Y() << ", " << trsf.TranslationPart().Z() << ")" << endl;
                    cout << "    Scale: " << trsf.ScaleFactor() << endl;
                }
                
                // 计算组件的包围盒
                Bnd_Box compBBox;
                BRepBndLib::Add(compShape, compBBox);
                if (!compBBox.IsVoid()) {
                    Standard_Real cx1, cy1, cz1, cx2, cy2, cz2;
                    compBBox.Get(cx1, cy1, cz1, cx2, cy2, cz2);
                    cout << "  Component " << j << " BBox (original): (" << cx1 << "," << cy1 << "," << cz1 
                         << ") to (" << cx2 << "," << cy2 << "," << cz2 << ")" << endl;
                    
                    // 计算应用变换后的包围盒
                    if (!compLoc.IsIdentity()) {
                        TopoDS_Shape transformedShape = compShape.Located(compLoc);
                        Bnd_Box transformedBBox;
                        BRepBndLib::Add(transformedShape, transformedBBox);
                        if (!transformedBBox.IsVoid()) {
                            Standard_Real tx1, ty1, tz1, tx2, ty2, tz2;
                            transformedBBox.Get(tx1, ty1, tz1, tx2, ty2, tz2);
                            cout << "  Component " << j << " BBox (transformed): (" << tx1 << "," << ty1 << "," << tz1 
                                 << ") to (" << tx2 << "," << ty2 << "," << tz2 << ")" << endl;
                        }
                    }
                }
            }
        }
    }
}

void printSTEPBoundingBox(const string& stepFile) {
    cout << "\n=== STEP File BoundingBox ===" << endl;
    
    Handle(TDocStd_Document) doc;
    Handle(XCAFDoc_ShapeTool) ST;
    
    Handle(XCAFApp_Application) anApp = XCAFApp_Application::GetApplication();
    BinXCAFDrivers::DefineFormat(anApp);
    anApp->NewDocument("BinXCAF", doc);
    
    STEPCAFControl_Reader aStepReader;
    aStepReader.SetColorMode(true);
    aStepReader.SetNameMode(true);
    
    IFSelect_ReturnStatus status = aStepReader.ReadFile(stepFile.c_str());
    if (status != IFSelect_RetDone) {
        cout << "Failed to read STEP file: " << stepFile << endl;
        return;
    }
    
    if (!aStepReader.Transfer(doc)) {
        cout << "Failed to transfer STEP data" << endl;
        return;
    }
    
    ST = XCAFDoc_DocumentTool::ShapeTool(doc->Main());
    TDF_LabelSequence Labels;
    ST->GetFreeShapes(Labels);
    
    // 改为直接计算顶点坐标，与PLY方法一致
    int shapeCount = 0;
    double xmin = numeric_limits<double>::max();
    double ymin = numeric_limits<double>::max();
    double zmin = numeric_limits<double>::max();
    double xmax = numeric_limits<double>::lowest();
    double ymax = numeric_limits<double>::lowest();
    double zmax = numeric_limits<double>::lowest();
    
    std::function<void(TDF_Label, TopLoc_Location)> calculateTransformedBBox = [&](TDF_Label label, TopLoc_Location accumulatedLoc) {
        TopoDS_Shape shape;
        ST->GetShape(label, shape);
        
        // 获取当前标签的变换
        TopLoc_Location currentLoc = ST->GetLocation(label);
        TopLoc_Location totalLoc = accumulatedLoc * currentLoc;
        
        if (ST->IsAssembly(label)) {
            // 如果是装配体，递归处理组件
            TDF_LabelSequence components;
            ST->GetComponents(label, components);
            for (int i = 1; i <= components.Length(); ++i) {
                calculateTransformedBBox(components.Value(i), totalLoc);
            }
        } else {
            // 如果是叶子节点（实际几何），直接处理顶点坐标
            shapeCount++;
            
            // 确保形状被三角化
            BRepTools::Clean(shape);
            BRepMesh_IncrementalMesh mesh(shape, 0.1, true, 0.5, true);
            mesh.Perform();
            
            // 遍历所有面，处理顶点坐标（与PLY生成逻辑一致）
            for (TopExp_Explorer faceExp(shape, TopAbs_FACE); faceExp.More(); faceExp.Next()) {
                const TopoDS_Face& face = TopoDS::Face(faceExp.Current());
                TopLoc_Location loc;
                Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(face, loc);
                
                if (!tri.IsNull()) {
                    TColgp_Array1OfPnt nodes = tri->Nodes();
                    
                    for (Standard_Integer i = 1; i <= tri->NbNodes(); i++) {
                        gp_Pnt vertex_original = nodes.Value(i);
                        gp_Pnt vertex = vertex_original;
                        
                        // 应用变换（与PLY生成逻辑完全一致）
                        if (!totalLoc.IsIdentity()) {
                            gp_Trsf transformation = totalLoc.Transformation();
                            vertex = vertex.Transformed(transformation);
                        } else if (!loc.IsIdentity()) {
                            vertex = vertex.Transformed(loc.Transformation());
                        }
                        
                        // 更新包围盒
                        xmin = min(xmin, vertex.X());
                        ymin = min(ymin, vertex.Y());
                        zmin = min(zmin, vertex.Z());
                        xmax = max(xmax, vertex.X());
                        ymax = max(ymax, vertex.Y());
                        zmax = max(zmax, vertex.Z());
                    }
                }
            }
            
            cout << "  Processed shape " << shapeCount << " with vertex-based calculation" << endl;
        }
    };
    
    // 处理所有自由形状
    for (int idx = 1; idx <= Labels.Length(); ++idx) {
        TDF_Label theLabel = Labels.ChangeValue(idx);
        calculateTransformedBBox(theLabel, TopLoc_Location());
    }
    
    if (shapeCount > 0 && xmin != numeric_limits<double>::max()) {
        cout << "STEP shapes count: " << shapeCount << endl;
        cout << "STEP labels count: " << Labels.Length() << endl;
        cout << fixed << setprecision(6);
        cout << "Min point: (" << xmin << ", " << ymin << ", " << zmin << ")" << endl;
        cout << "Max point: (" << xmax << ", " << ymax << ", " << zmax << ")" << endl;
        cout << "Size: " << (xmax-xmin) << " x " << (ymax-ymin) << " x " << (zmax-zmin) << endl;
        cout << "Volume: " << ((xmax-xmin) * (ymax-ymin) * (zmax-zmin)) << endl;
    } else {
        cout << "Invalid STEP bounding box" << endl;
    }
}

void printPLYBoundingBox(const string& plyFile) {
    cout << "\n=== PLY File BoundingBox ===" << endl;
    cout << "Reading PLY file: " << plyFile << endl;
    
    // 检查文件是否存在和大小
    ifstream file(plyFile, ios::binary | ios::ate);
    if (file.is_open()) {
        streamsize size = file.tellg();
        cout << "PLY file size: " << size << " bytes" << endl;
        file.close();
    }
    
    triangle_part_t mesh;
    if (!readPLYBinary(plyFile, mesh)) {
        cout << "Failed to read PLY file: " << plyFile << endl;
        return;
    }
    
    if (mesh.points.empty()) {
        cout << "PLY file has no points" << endl;
        return;
    }
    
    double xmin = numeric_limits<double>::max();
    double ymin = numeric_limits<double>::max();
    double zmin = numeric_limits<double>::max();
    double xmax = numeric_limits<double>::lowest();
    double ymax = numeric_limits<double>::lowest();
    double zmax = numeric_limits<double>::lowest();
    
    // 移除调试输出
    // cout << "First 5 vertices:" << endl;
    
    for (size_t i = 0; i < mesh.points.size(); i += 3) {
        double x = mesh.points[i];
        double y = mesh.points[i+1];
        double z = mesh.points[i+2];
        
        xmin = min(xmin, x);
        ymin = min(ymin, y);
        zmin = min(zmin, z);
        xmax = max(xmax, x);
        ymax = max(ymax, y);
        zmax = max(zmax, z);
    }
    
    cout << "PLY vertex count: " << (mesh.points.size() / 3) << endl;
    cout << "PLY triangle count: " << (mesh.triangles.size() / 3) << endl;
    cout << fixed << setprecision(6);
    cout << "Min point: (" << xmin << ", " << ymin << ", " << zmin << ")" << endl;
    cout << "Max point: (" << xmax << ", " << ymax << ", " << zmax << ")" << endl;
    cout << "Size: " << (xmax-xmin) << " x " << (ymax-ymin) << " x " << (zmax-zmin) << endl;
    cout << "Volume: " << ((xmax-xmin) * (ymax-ymin) * (zmax-zmin)) << endl;
}

void compareBoundingBoxes(const string& stepFile, const string& plyFile) {
    cout << string(80, '=') << endl;
    cout << "STEP vs PLY BoundingBox Comparison" << endl;
    cout << "STEP file: " << stepFile << endl;
    cout << "PLY file: " << plyFile << endl;
    cout << string(80, '=') << endl;
    
    // 进行详细的结构分析
    analyzeSTEPStructure(stepFile);
    cout << endl;
    
    printSTEPBoundingBox(stepFile);
    printPLYBoundingBox(plyFile);
    
    cout << "\n" << string(80, '-') << endl;
}

int main(int argc, char** argv)
{
    // 检查是否是包围盒比较模式
    if (argc >= 4 && string(argv[1]) == "--compare-bbox") {
        compareBoundingBoxes(argv[2], argv[3]);
        return 0;
    }
    
    if (argc >= 3 && string(argv[1]) == "--analyze-step") {
        analyzeSTEPStructure(argv[2]);
        return 0;
    }
    
    return TransStep2PLYWrap(argc, argv);
    // return RunTestCase();
}

////////////////////////////////////////////////////////////////////////////////////////////
// STEP --> PLY tool wrap 

inline int TestReadPly(const string& filename)
{
    clock_t begin = clock();

    dcip_ply::triangle_part_t mesh;
    dcip_ply::readPLYBinary(filename, mesh);

    clock_t end = clock();

    cout << "dcip_ply::readPLYBinary(\"" + filename + ", mesh\") time is " << (end - begin) / 1000. << "s" << endl;

    return 0;
}

inline bool transStepToPLY(const std::string& strFilepathStep, const std::string& strFilepathPly, bool bTestMode, bool alsoSTL = false);

int TransStep2PLYWrap(int argc, char** argv)
{
    std::string inputFile;
    std::string outputFile;
    bool isTestMode = false;
    bool alsoSTL = false;

    // 使用扩展的命令行参数处理
    if (!processCommandLineExtended(argc, argv, inputFile, outputFile, isTestMode, alsoSTL)) {
        return 1;
    }

    bool result = transStepToPLY(inputFile, outputFile, isTestMode, alsoSTL);
    if (result) {
        std::cout << "Conversion successful!" << std::endl;

        if (isTestMode) TestReadPly(outputFile);
    }
    else {
        std::cerr << "Conversion failed!" << std::endl;
    }

    return 0;
}

inline bool transStepToPLY(const std::string& strFilepathStep, const std::string& strFilepathPly, bool bTestMode, bool alsoSTL) {
    struct tmp_t {
    private:
        bool _test_mode;
    public:
        tmp_t(bool mode) : _test_mode(mode) {}
        ~tmp_t() {
            if (_test_mode) outputTimeInfo();
        }
    } tmp(bTestMode);

    clock_t start_time = clock(); auto outputTime = [&](auto msg) { outputTimeInfoItem(msg, start_time); };

    const auto& filename = strFilepathStep;

    map< const TopoDS_Face, vtkSmartPointer<vtkPolyData>> result;  double TOL = 0.0;
    ImportStepFileToVtkByOCC(filename, result, TOL,
        [&](auto filename) { if (bTestMode) cout << "Loading " << filename << " ... "; },
        [&]() { if (bTestMode) cout << "done." << endl; }, \
        [] { std::cerr << "Failed to read STEP file."; });

    outputTime("The time for loading the step file is ");

    vtkSmartPointer<vtkAppendPolyData> appendFilter = refineResultToVtkAppendFilter(result, TOL);
    //writeToNastran("d:/test-new", appendFilter->GetOutput());

    void extractDataFromVtkAppendPolyData(vtkAppendPolyData * appendPolyData, triangle_part_t & result);

    triangle_part_t mesh;
    extractDataFromVtkAppendPolyData(appendFilter, mesh);

    auto bWriteStatus = writePLYBinary(strFilepathPly, mesh);

    if (!bWriteStatus)
    {
        std::cout << "Failed to write PLY file." << std::endl;
        return false;
    }

    // 如果需要生成STL网格文件
    if (alsoSTL) {
        std::string stlFilename = generateSTLFilename(strFilepathPly);
        bool stlWriteStatus = writeTrianglePartToSTL(stlFilename, mesh);
        
        if (stlWriteStatus) {
            std::cout << "STL mesh file generated: " << stlFilename << std::endl;
            std::cout << "STL vertices: " << (mesh.points.size() / 3) << std::endl;
            std::cout << "STL triangles: " << (mesh.triangles.size() / 3) << std::endl;
        } else {
            std::cout << "Warning: Failed to write STL mesh file." << std::endl;
        }
    }

    if (!bTestMode) return true;

    // 创建映射器和演员
    vtkSmartPointer<vtkPolyDataMapper> mapper = vtkSmartPointer<vtkPolyDataMapper>::New();
    mapper->SetInputConnection(appendFilter->GetOutputPort());

    vtkSmartPointer<vtkActor> actor = vtkSmartPointer<vtkActor>::New();
    actor->SetMapper(mapper);
    actor->GetProperty()->SetRepresentationToWireframe();

    // 设置 VTK 渲染器
    vtkSmartPointer<vtkRenderer> renderer = vtkSmartPointer<vtkRenderer>::New();
    renderer->AddActor(actor);
    renderer->SetBackground(0.5, 0.5, 0.5);

    // 创建渲染窗口和交互器
    vtkSmartPointer<vtkRenderWindow> renderWindow = vtkSmartPointer<vtkRenderWindow>::New();
    renderWindow->AddRenderer(renderer);

    vtkSmartPointer<vtkRenderWindowInteractor> interactor = vtkSmartPointer<vtkRenderWindowInteractor>::New();
    interactor->SetRenderWindow(renderWindow);

    // 启动渲染循环
    interactor->Initialize();
    renderWindow->Render();
    interactor->Start();

    return true;
}

void extractDataFromVtkAppendPolyData(vtkAppendPolyData* appendPolyData, triangle_part_t& result) {
    vtkPolyData* output = appendPolyData->GetOutput();

    // 提取顶点信息
    vtkPoints* points = output->GetPoints();
    vtkIdType numPoints = points->GetNumberOfPoints();
    result.points.reserve(numPoints * 3);
    for (vtkIdType i = 0; i < numPoints; ++i) {
        double p[3];
        points->GetPoint(i, p);
        result.points.push_back(static_cast<float>(p[0]));
        result.points.push_back(static_cast<float>(p[1]));
        result.points.push_back(static_cast<float>(p[2]));
    }

    // 提取顶点法线信息（如果存在）
    vtkDataArray* normals = output->GetPointData()->GetNormals();
    if (normals) {
        result.vertexNormals.reserve(numPoints * 3);
        for (vtkIdType i = 0; i < numPoints; ++i) {
            double n[3];
            normals->GetTuple(i, n);
            result.vertexNormals.push_back(static_cast<float>(n[0]));
            result.vertexNormals.push_back(static_cast<float>(n[1]));
            result.vertexNormals.push_back(static_cast<float>(n[2]));
        }
    }

    // 提取三角片索引信息
    vtkCellArray* polys = output->GetPolys();
    vtkIdType nCells = polys->GetNumberOfCells();
    result.triangles.reserve(nCells * 3);

    for (vtkIdType i = 0; i < nCells; ++i) {
        vtkIdType npts;
        const vtkIdType* pts;
        polys->GetCellAtId(i, npts, pts);
        if (npts == 3) {
            for (int j = 0; j < 3; ++j) {
                result.triangles.push_back(pts[j]);
            }
        }
    }
}

// 生成STL文件名的辅助函数
inline std::string generateSTLFilename(const std::string& plyFilename) {
    size_t lastDot = plyFilename.find_last_of('.');
    std::string baseName = (lastDot != std::string::npos) ? 
                          plyFilename.substr(0, lastDot) : plyFilename;
    return baseName + "_mesh.stl";
}

// 从triangle_part_t直接生成STL文件
inline bool writeTrianglePartToSTL(const std::string& filename, const triangle_part_t& mesh) {
    std::ofstream outfile(filename);
    if (!outfile) return false;

    outfile << "solid EncryptedMesh" << std::endl;
    
    // 遍历所有三角形
    for (size_t i = 0; i < mesh.triangles.size(); i += 3) {
        int idx1 = mesh.triangles[i];
        int idx2 = mesh.triangles[i + 1];
        int idx3 = mesh.triangles[i + 2];
        
        // 获取三个顶点坐标
        float x1 = mesh.points[idx1 * 3], y1 = mesh.points[idx1 * 3 + 1], z1 = mesh.points[idx1 * 3 + 2];
        float x2 = mesh.points[idx2 * 3], y2 = mesh.points[idx2 * 3 + 1], z2 = mesh.points[idx2 * 3 + 2];
        float x3 = mesh.points[idx3 * 3], y3 = mesh.points[idx3 * 3 + 1], z3 = mesh.points[idx3 * 3 + 2];
        
        // 计算法向量
        float v1x = x2 - x1, v1y = y2 - y1, v1z = z2 - z1;
        float v2x = x3 - x1, v2y = y3 - y1, v2z = z3 - z1;
        float nx = v1y * v2z - v1z * v2y;
        float ny = v1z * v2x - v1x * v2z;
        float nz = v1x * v2y - v1y * v2x;
        
        // 归一化法向量
        float len = sqrt(nx*nx + ny*ny + nz*nz);
        if (len > 1e-10) {
            nx /= len; ny /= len; nz /= len;
        } else {
            nx = 0.0f; ny = 0.0f; nz = 1.0f;
        }
        
        outfile << "  facet normal " << std::fixed << std::setprecision(6) 
                << nx << " " << ny << " " << nz << std::endl;
        outfile << "    outer loop" << std::endl;
        outfile << "      vertex " << std::fixed << std::setprecision(6)
                << x1 << " " << y1 << " " << z1 << std::endl;
        outfile << "      vertex " << std::fixed << std::setprecision(6)
                << x2 << " " << y2 << " " << z2 << std::endl;
        outfile << "      vertex " << std::fixed << std::setprecision(6)
                << x3 << " " << y3 << " " << z3 << std::endl;
        outfile << "    endloop" << std::endl;
        outfile << "  endfacet" << std::endl;
    }
    
    outfile << "endsolid EncryptedMesh" << std::endl;
    outfile.close();
    return true;
}

////////////////////////////////////////////////////////////////////////////////////////////
// Test Cases

int RunTestCase()
{
    struct tmp_t {
        ~tmp_t() {
            outputTimeInfo();
        }
    } tmp;


    return testCase02("d:/test/fangzhuangliang.step");
    return testCase01();
}
int testCase01()
{
    vtkSmartPointer<vtkPoints> points = vtkSmartPointer<vtkPoints>::New();
    points->InsertNextPoint(0.0, 0.0, 0.0);
    points->InsertNextPoint(10.0, 0.0, 0.0);
    points->InsertNextPoint(0.0, 100.0, 0.0);

    // 创建三角形单元
    vtkSmartPointer<vtkCellArray> polys = vtkSmartPointer<vtkCellArray>::New();
    vtkIdType triangle[3] = { 0, 1, 2 };
    polys->InsertNextCell(3, triangle);

    // 创建 vtkPolyData
    vtkSmartPointer<vtkPolyData> polyData = vtkSmartPointer<vtkPolyData>::New();
    polyData->SetPoints(points);
    polyData->SetPolys(polys);

    //dvtkDiplayTrianglePolyData(polyData);

    polyData = refineVtkTrianglePolyDataByMidPointRule(polyData, 3);
    //writeToNastran("d:/test-new", polyData);

    // 设置映射器
    vtkSmartPointer<vtkPolyDataMapper> mapper = vtkSmartPointer<vtkPolyDataMapper>::New();
    mapper->SetInputData(polyData);

    // 设置演员
    vtkSmartPointer<vtkActor> actor = vtkSmartPointer<vtkActor>::New();
    actor->SetMapper(mapper);
    actor->GetProperty()->SetRepresentationToWireframe();

    // 设置渲染器
    vtkSmartPointer<vtkRenderer> renderer = vtkSmartPointer<vtkRenderer>::New();
    renderer->AddActor(actor);
    renderer->SetBackground(0.1, 0.2, 0.4); // 设置背景颜色

    // 设置渲染窗口
    vtkSmartPointer<vtkRenderWindow> renderWindow = vtkSmartPointer<vtkRenderWindow>::New();
    renderWindow->AddRenderer(renderer);
    renderWindow->SetSize(800, 600);

    // 设置交互器
    vtkSmartPointer<vtkRenderWindowInteractor> interactor = vtkSmartPointer<vtkRenderWindowInteractor>::New();
    interactor->SetRenderWindow(renderWindow);

    // 开始渲染
    renderWindow->Render();
    interactor->Start();

    //TDcipVtkResourceManager::Instance().Release();

    return 0;
}

int testCase02(const string& filename)
{
    clock_t start_time = clock(); auto outputTime = [&](auto msg) { outputTimeInfoItem(msg, start_time); };

    //auto filename = "d:/test/linkrods.step";
   //auto filename = "d:/test/fangzhuangliang.step";
   //auto filename = "d:/test/fanghe.step";
   //auto filename = "d:/test/20240904.step";

    map< const TopoDS_Face, vtkSmartPointer<vtkPolyData>> result;  double TOL = 0.0;
    ImportStepFileToVtkByOCC(filename, result, TOL, [](auto filename) { cout << "Loading " << filename << " ... "; }, [] { cout << "done." << endl; }, [] { std::cerr << "Failed to read STEP file."; });
    outputTime("The time for loading the step file is ");

    vtkSmartPointer<vtkAppendPolyData> appendFilter = refineResultToVtkAppendFilter(result, TOL);
    //writeToNastran("d:/test-new", appendFilter->GetOutput());

    // 创建映射器和演员
    vtkSmartPointer<vtkPolyDataMapper> mapper = vtkSmartPointer<vtkPolyDataMapper>::New();
    mapper->SetInputConnection(appendFilter->GetOutputPort());

    vtkSmartPointer<vtkActor> actor = vtkSmartPointer<vtkActor>::New();
    actor->SetMapper(mapper);
    //actor->GetProperty()->SetRepresentationToWireframe();

    // 设置 VTK 渲染器
    vtkSmartPointer<vtkRenderer> renderer = vtkSmartPointer<vtkRenderer>::New();
    renderer->AddActor(actor);
    renderer->SetBackground(0.5, 0.5, 0.5);

    // 创建渲染窗口和交互器
    vtkSmartPointer<vtkRenderWindow> renderWindow = vtkSmartPointer<vtkRenderWindow>::New();
    renderWindow->AddRenderer(renderer);

    vtkSmartPointer<vtkRenderWindowInteractor> interactor = vtkSmartPointer<vtkRenderWindowInteractor>::New();
    interactor->SetRenderWindow(renderWindow);

    // 启动渲染循环
    interactor->Initialize();
    renderWindow->Render();
    interactor->Start();

    return 0;
}


//#include <vtkAutoInit.h> 
//VTK_MODULE_INIT(vtkRenderingOpenGL2);
//VTK_MODULE_INIT(vtkInteractionStyle);
//VTK_MODULE_INIT(vtkRenderingFreeType)
//
//#include <vtkSmartPointer.h>
//#include <vtkDataSetReader.h>
//#include <vtkCellDataToPointData.h>
//#include <vtkDataSetMapper.h>
//#include <vtkActor.h>
//#include <vtkRenderWindow.h>
//#include <vtkRenderer.h>
//#include <vtkRenderWindowInteractor.h>
//#include <vtkPointData.h>
//#include <vtkDataArray.h>
//#include <vtkDataSet.h>
//
//#include <sstream>
//#include <vtkTextActor.h>
//#include <vtkTextProperty.h>
//
//int main(int argc, char* argv[]) {
//    const char* inputFileName = "d:/test/ADIGADataCollisonBeam60.vtk";
//
//    // 读取 VTK 文件
//    vtkSmartPointer<vtkDataSetReader> reader =
//        vtkSmartPointer<vtkDataSetReader>::New();
//    reader->SetFileName(inputFileName);
//    reader->Update();
//
//    // 将单元数据转换为点数据
//    vtkSmartPointer<vtkCellDataToPointData> cellToPoint =
//        vtkSmartPointer<vtkCellDataToPointData>::New();
//    cellToPoint->SetInputConnection(reader->GetOutputPort());
//    cellToPoint->Update();
//
//    // 获取转换后的数据集
//    vtkDataSet* outputDataSet = cellToPoint->GetOutput();
//
//    // 获取点数据
//    vtkPointData* pointData = outputDataSet->GetPointData();
//
//    // 查找名为 "sigma_xx" 的标量数据
//    vtkDataArray* sigmaXXArray = pointData->GetArray("sigma_xx");
//    if (!sigmaXXArray) {
//        std::cerr << "未找到名为 'sigma_xx' 的标量数据。" << std::endl;
//        return EXIT_FAILURE;
//    }
//
//    // 获取标量的最大最小值
//    double range[2];
//    sigmaXXArray->GetRange(range);
//    double minValue = range[0];
//    double maxValue = range[1];
//
//    // 创建映射器
//    vtkSmartPointer<vtkDataSetMapper> mapper =
//        vtkSmartPointer<vtkDataSetMapper>::New();
//    mapper->SetInputData(outputDataSet);
//    mapper->SetScalarModeToUsePointData();
//    mapper->SelectColorArray("sigma_xx");
//    mapper->ScalarVisibilityOn();
//
//    // 创建演员
//    vtkSmartPointer<vtkActor> actor =
//        vtkSmartPointer<vtkActor>::New();
//    actor->SetMapper(mapper);
//
//    // 创建渲染器
//    vtkSmartPointer<vtkRenderer> renderer =
//        vtkSmartPointer<vtkRenderer>::New();
//    renderer->AddActor(actor);
//    // 设置背景颜色为浅灰色
//    renderer->SetBackground(0.8, 0.8, 0.8);
//
//    // 创建文本演员显示最大最小值
//    std::ostringstream oss;
//    oss << "Min: " << minValue << "\nMax: " << maxValue;
//    vtkSmartPointer<vtkTextActor> textActor =
//        vtkSmartPointer<vtkTextActor>::New();
//    textActor->SetInput(oss.str().c_str());
//    vtkTextProperty* textProperty = textActor->GetTextProperty();
//    textProperty->SetFontSize(12);
//    textProperty->SetColor(0.0, 0.0, 0.0); // 黑色文本
//    textActor->SetPosition2(10, 10); // 设置文本位置
//    renderer->AddActor2D(textActor);
//
//    // 创建渲染窗口
//    vtkSmartPointer<vtkRenderWindow> renderWindow =
//        vtkSmartPointer<vtkRenderWindow>::New();
//    renderWindow->AddRenderer(renderer);
//
//    // 创建交互器
//    vtkSmartPointer<vtkRenderWindowInteractor> interactor =
//        vtkSmartPointer<vtkRenderWindowInteractor>::New();
//    interactor->SetRenderWindow(renderWindow);
//
//    // 启动渲染循环
//    interactor->Initialize();
//    renderWindow->Render();
//    interactor->Start();
//
//    return EXIT_SUCCESS;
//}