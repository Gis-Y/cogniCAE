#ifndef D5AE9C11040BE405DBF55535E26938C22
#define D5AE9C11040BE405DBF55535E26938C22

#include <vtkSmartPointer.h>
#include <vtkPolyData.h>
#include <vtkPoints.h>
#include <vtkCellArray.h>
#include <vtkTriangleFilter.h>
#include <vtkPolyDataNormals.h>
#include <vtkAppendPolyData.h>
#include <vtkCleanPolyData.h>
#include <vtkDoubleArray.h>
#include <vtkPolyData.h>
#include <vtkPointData.h>
#include <vtkExtractEdges.h>
#include <vtkProperty.h>
#include <vtkKdTree.h>
#include <vtkFeatureEdges.h>
#include <vtkPolyDataWriter.h>
#include <vtkStringOutputWindow.h>

#include <TopoDS.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Compound.hxx>

#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>

#include <TopTools_ListOfShape.hxx>

#include <BRepMesh_IncrementalMesh.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <BRepTools.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAdaptor_CompCurve.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepGProp.hxx>

#include <Interface_Static.hxx>
#include <STEPConstruct.hxx>
#include <STEPConstruct_Styles.hxx>
#include <STEPControl_Controller.hxx> 
#include <STEPControl_Writer.hxx> 
#include <STEPControl_Reader.hxx> 
#include <StepVisual_StyledItem.hxx>
#include <XSControl_WorkSession.hxx>
#include <XSControl_TransferReader.hxx>

#include <STEPCAFControl_Reader.hxx>
#include <STEPCAFControl_Writer.hxx>
#include <BinXCAFDrivers.hxx>
#include <XCAFApp_Application.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <TDocStd_Document.hxx>
#include <XCAFDoc_ShapeTool.hxx>

#include <TColStd_HSequenceOfTransient.hxx>

#include <Poly_Triangulation.hxx>
#include <Poly.hxx>
#include <Poly_Connect.hxx>
#include <Poly_Triangulation.hxx>
#include <gp_Pln.hxx>
#include <GCPnts_UniformAbscissa.hxx>

#include <GProp_GProps.hxx>

#include <GeomLib.hxx>
#include <GeomLib_Tool.hxx>

#include <iostream>
#include <set>
#include <vector>
#include <map>
#include <functional>

using namespace std;

#include "dcipPoint.hxx"

bool operator<(const TopoDS_Face& left, const TopoDS_Face& right)
{
    //return left.HashCode(INT_MAX) < right.HashCode(INT_MAX);
    return left.TShape() < right.TShape();
}

bool operator<(const gp_Pnt& left, const gp_Pnt& right)
{
    const Standard_Real aTol = Precision::Confusion();

    if (!(fabs(left.X() - right.X()) < aTol))
    {
        return left.X() < right.X();
    }
    else if (!(fabs(left.Y() - right.Y()) < aTol))
    {
        return left.Y() < right.Y();
    }
    else if ((!(fabs(left.Z() - right.Z()) < aTol)))
    {
        return false;
    }
    else
    {
        return left.Z() < right.Z();
    }

}

void writeToNastran(const char* filename, vtkSmartPointer<vtkPolyData> polyData)
{
    static int cnt = 0;
    cnt++;

    stringstream sstr;
    sstr << cnt;

    string str_fname;
    sstr >> str_fname;

    str_fname = string(filename) + str_fname + ".nas";

    FILE* fp = NULL;
    fopen_s(&fp, str_fname.c_str(), "w");

    // Write Nastran header
   // outputFile << "Nastran file generated from VTK PolyData" << std::endl;

    // Write GRID cards (points)
    vtkPoints* points = polyData->GetPoints();
    for (int i = 0; i < points->GetNumberOfPoints(); ++i)
    {
        double* coord = points->GetPoint(i);
        //outputFile << "GRID," << i + 1 << "," << i + 1 << "," << coord[0] << "," << coord[1] << "," << coord[2] << std::endl;
        fprintf(fp, "GRID   *%16d%16d%16f%16f N%-6d\n", i + 1, 0,
            coord[0], coord[1], i + 1);
        fprintf(fp, "*N%-6d%16f\n", i + 1, coord[2]);
    }

    // Write CTRIA3 cards (triangles)
    vtkCellArray* polys = polyData->GetPolys();
    //polys->InitTraversal();
    /*vtkIdType npts, *ptIds;*/
    vtkIdType cellId = 0;

    for (int i = 0; i < polys->GetNumberOfCells(); i++)
    {
        vtkIdType npts;
        const vtkIdType* pts;
        polys->GetCellAtId(i, npts, pts);

        //outputFile << "CTRIA3," << cellId << "," << pts[0] + 1 << "," << pts[1] + 1 << "," << pts[2] + 1 << std::endl;
        fprintf(fp, "CTRIA3  %8d%8d%8d%8d%8d\n",
            i + 1, 0, (int)pts[0] + 1,
            (int)pts[1] + 1, (int)pts[2] + 1);
    }

    fclose(fp);
    //outputFile.close();
}

inline void generateBorderPointIndexInfo(const set<Point>& border_pts, dcip_border_info_t& border_index_info)
{
    border_index_info.pts.clear();
    border_index_info.x_index.clear();
    border_index_info.y_index.clear();
    border_index_info.z_index.clear();

    int bid = 0;
    for (auto bpt : border_pts)
    {
        border_index_info.pts.push_back(bpt);

        border_index_info.x_index.insert({ bpt.x, bid });
        border_index_info.y_index.insert({ bpt.y, bid });
        border_index_info.z_index.insert({ bpt.z, bid });

        ++bid;
    }
}

void ComputeNormals(const TopoDS_Face& theFace,
    const Handle(Poly_Triangulation)& theTris,
    Poly_Connect& thePolyConnect, map<gp_Pnt, gp_Vec>& ret)
{
    if (theTris.IsNull() || theTris->HasNormals())
    {
        return;
    }

    // take in face the surface location
    const TopoDS_Face aZeroFace = TopoDS::Face(theFace.Located(TopLoc_Location()));
    Handle(Geom_Surface) aSurf = BRep_Tool::Surface(aZeroFace);
    Poly_Array1OfTriangle aTriangles = theTris->Triangles();
    if (!theTris->HasUVNodes() || aSurf.IsNull())
    {
        // compute normals by averaging triangulation normals sharing the same vertex
        Poly::ComputeNormals(theTris);
        return;
    }

    const Standard_Real aTol = Precision::Confusion();
    // Handle(TShort_HArray1OfShortReal) aNormals = new TShort_HArray1OfShortReal(1, theTris->NbNodes() * 3);
    const TColgp_Array1OfPnt2d& aNodesUV = theTris->UVNodes();
    Standard_Integer aTri[3];
    const TColgp_Array1OfPnt& aNodes = theTris->Nodes();
    gp_Dir aNorm;
    for (Standard_Integer aNodeIter = aNodes.Lower(); aNodeIter <= aNodes.Upper(); ++aNodeIter)
    {
        // try to retrieve normal from real surface first, when UV coordinates are available
        auto iNum = GeomLib::NormEstim(aSurf, aNodesUV.Value(aNodeIter), aTol, aNorm);
        if (iNum > 1)
        {
            if (thePolyConnect.Triangulation() != theTris)
            {
                thePolyConnect.Load(theTris);
            }

            // compute flat normals
            gp_XYZ eqPlan(0.0, 0.0, 0.0);
            for (thePolyConnect.Initialize(aNodeIter); thePolyConnect.More(); thePolyConnect.Next())
            {
                aTriangles(thePolyConnect.Value()).Get(aTri[0], aTri[1], aTri[2]);
                const gp_XYZ v1(aNodes(aTri[1]).Coord() - aNodes(aTri[0]).Coord());
                const gp_XYZ v2(aNodes(aTri[2]).Coord() - aNodes(aTri[1]).Coord());
                const gp_XYZ vv = v1 ^ v2;
                const Standard_Real aMod = vv.Modulus();
                if (aMod >= aTol)
                {
                    eqPlan += vv / aMod;
                }
            }
            const Standard_Real aModMax = eqPlan.Modulus();
            aNorm = (aModMax > aTol) ? gp_Dir(eqPlan) : gp::DZ();
        }

        gp_Vec nor;
        nor.SetX(aNorm.X());
        nor.SetY(aNorm.Y());
        nor.SetZ(aNorm.Z());

        auto node = aNodes[aNodeIter];
        ret[node] = nor;
    }
}


inline void exportOccShapeToVtkPolyData(const TopoDS_Shape& shape, map< const TopoDS_Face, vtkSmartPointer<vtkPolyData>>& ret/*, set<Point> &border_pts*/, double& min_side, double& max_side, double& area, const gp_Trsf* manualTransform = nullptr)
{
    auto distancePoints = [](const auto& p1, const auto& p2) {
        double dx = p2.X() - p1.X();
        double dy = p2.Y() - p1.Y();
        double dz = p2.Z() - p1.Z();

        return std::sqrt(dx * dx + dy * dy + dz * dz);
        };

    // 注意：不要在这里重新三角化！
    // 如果shape已经在ImportStepFileToVtkByOCC中被变换并三角化，
    // 这里重新三角化会覆盖变换结果
    // 如果需要三角化，已经在上层完成了

    // ʹ�� BRepBuilder �� BRepTools ����ȡ���

    TopoDS_Compound compound;
    BRep_Builder builder;
    builder.MakeCompound(compound);
    for (TopExp_Explorer exp(shape, TopAbs_SHELL); exp.More(); exp.Next())
    {
        builder.Add(compound, exp.Current());
    }

    int indexPoint = 0;
    int faceCount = 0;
    
    // 首先处理直接的面（不在SHELL中的）

    for (TopExp_Explorer faceExp(shape, TopAbs_FACE); faceExp.More(); faceExp.Next()) {
            const TopoDS_Face& face = TopoDS::Face(faceExp.Current());
            TopLoc_Location loc;
            Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(face, loc);
            faceCount++;
            
            // 处理面的调试信息已注释

            /* GProp_GProps properties;
             BRepGProp::SurfaceProperties(face, properties);

             double area1 = properties.Mass();

             area += area1;*/

             // ����ʧ�ܵ��������
            if (tri.IsNull())
            {
                //cout << "triFace is Null" << endl;
                //BRepMesh_IncrementalMesh(face, 0.02);
                IMeshTools_Parameters aMeshParams;
                BRepMesh_IncrementalMesh(face, aMeshParams);
                tri = BRep_Tool::Triangulation(face, loc);

                if (tri.IsNull())
                {
                    continue;
                }
            }

            Standard_Integer nTriangles = tri->NbTriangles();

            TColgp_Array1OfPnt nodes(1, tri->NbNodes());
            Poly_Array1OfTriangle triangles(1, tri->NbTriangles());

            std::map<gp_Pnt, gp_Vec> normals;

            auto poly_con = Poly_Connect();
            ComputeNormals(face, tri, poly_con, normals);

            vtkSmartPointer<vtkDoubleArray> vtkNormals = vtkSmartPointer<vtkDoubleArray>::New();
            vtkNormals->SetNumberOfComponents(3);
            vtkNormals->SetName("Normals");

            nodes = tri->Nodes();
            triangles = tri->Triangles();

            if (!(tri->NbTriangles() > 0)) continue;

            map<Point, int> map_pts;
            map<int, int>   map_nid;

            // ����������ת��Ϊ VTK ��������ݼ�
            vtkSmartPointer<vtkPoints> vtk_points_face = vtkSmartPointer<vtkPoints>::New();

            for (size_t i = 1; i <= tri->NbNodes(); i++)
            {
                gp_Pnt vertex_original = nodes.Value(static_cast<Standard_Integer>(i));
                gp_Pnt vertex = vertex_original;
                
                // 应用变换（手动变换优先，否则使用TopLoc_Location）
                if (manualTransform != nullptr) {
                    vertex = vertex.Transformed(*manualTransform);
                } else if (!loc.IsIdentity()) {
                    vertex = vertex.Transformed(loc.Transformation());
                }
                
                double coords[3] = { vertex.X(), vertex.Y(), vertex.Z() };

                Point pt = { vertex.X(), vertex.Y(), vertex.Z() };

                if (map_pts.find(pt) == map_pts.end())
                {

                    vtk_points_face->InsertNextPoint(coords);
                    int n = vtk_points_face->GetNumberOfPoints() - 1;
                    map_pts[pt] = n;
                    map_nid[(int)i] = n;

                    // 使用原始顶点查找法向量，不应用变换
                    auto nor = normals[vertex_original];
                    // nor = nor.Transformed(loc.Transformation());
                    vtkNormals->InsertTuple3(n, nor.X(), nor.Y(), nor.Z());
                }
                else
                {
                    int n = map_pts[pt];
                    map_nid[(int)i] = n;
                }

            }

            auto calcSideLen = [&](auto n1, auto n2)
                {
                    gp_Pnt vertex1 = nodes.Value(static_cast<Standard_Integer>(n1));
                    gp_Pnt vertex2 = nodes.Value(static_cast<Standard_Integer>(n2));
                    
                    // 不应用TopLoc_Location变换
                    // vertex1 = vertex1.Transformed(loc.Transformation());
                    // vertex2 = vertex2.Transformed(loc.Transformation());

                    double side_len = distancePoints(vertex1, vertex2);

                    if (max_side < side_len) max_side = side_len;
                    if (min_side > side_len) min_side = side_len;
                };

            auto triangleArea = [&](auto n1, auto n2, auto n3) {

                gp_Pnt p1 = nodes.Value(static_cast<Standard_Integer>(n1));
                gp_Pnt p2 = nodes.Value(static_cast<Standard_Integer>(n2));
                gp_Pnt p3 = nodes.Value(static_cast<Standard_Integer>(n3));
                
                // 不应用TopLoc_Location变换
                // p1 = p1.Transformed(loc.Transformation());
                // p2 = p2.Transformed(loc.Transformation());
                // p3 = p3.Transformed(loc.Transformation());

                Point v1 = { p2.X() - p1.X(), p2.Y() - p1.Y(), p2.Z() - p1.Z() };
                Point v2 = { p3.X() - p1.X(), p3.Y() - p1.Y(), p3.Z() - p1.Z() };

                Point cross = crossProduct(v1, v2);

                return 0.5 * std::sqrt(cross.x * cross.x + cross.y * cross.y + cross.z * cross.z);
                };

            //map<dvtk_line_t, vtkIdType> map_side_cnt;

            vtkSmartPointer<vtkCellArray> vtk_triangles_face = vtkSmartPointer<vtkCellArray>::New();
            for (int i = 1; i <= nTriangles; ++i) {
                const Poly_Triangle& triangle = tri->Triangle(i);

                Standard_Integer nVertexIndex1 = 0;
                Standard_Integer nVertexIndex2 = 0;
                Standard_Integer nVertexIndex3 = 0;

                triangle.Get(nVertexIndex1, nVertexIndex2, nVertexIndex3);

                calcSideLen(nVertexIndex1, nVertexIndex2);
                calcSideLen(nVertexIndex2, nVertexIndex3);
                calcSideLen(nVertexIndex1, nVertexIndex3);

                area += triangleArea(nVertexIndex1, nVertexIndex2, nVertexIndex3);

                auto n1 = map_nid[nVertexIndex1];
                auto n2 = map_nid[nVertexIndex2];
                auto n3 = map_nid[nVertexIndex3];

                vtkIdType triangleIndices[3] = { n1, n2, n3 };
                vtk_triangles_face->InsertNextCell(3, triangleIndices);

                /*auto &cnt1 = map_side_cnt[{n1, n2}]; cnt1++;
                auto &cnt2 = map_side_cnt[{n2, n3}]; cnt2++;
                auto &cnt3 = map_side_cnt[{n1, n3}]; cnt3++;*/
            }

            /*set<vtkIdType> bids;
            for (auto pair : map_side_cnt)
            {
                    if (pair.second == 1)
                    {
                            bids.insert(pair.first.n1);
                            bids.insert(pair.first.n2);
                    }
            }

            for (auto bid : bids)
            {
                    gp_Pnt vertex = nodes.Value(static_cast<Standard_Integer>(bid + 1));
                    border_pts.insert({ vertex.X(), vertex.Y(), vertex.Z() });
            }*/

            vtkSmartPointer<vtkPolyData> polyDataFace = vtkSmartPointer<vtkPolyData>::New();

            polyDataFace->SetPoints(vtk_points_face);
            polyDataFace->SetPolys(vtk_triangles_face);

            polyDataFace->GetPointData()->SetNormals(vtkNormals);

            //writeToNastran("d:/test", polyDataFace);

            ret[face] = polyDataFace;
        }
    }


#define USE_OCC_XCAF_STEP_READER
inline bool ImportStepFileToVtkByOCC(const string& filename, map< const TopoDS_Face, vtkSmartPointer<vtkPolyData>>& result, double& TOL)
{
#ifdef USE_OCC_XCAF_STEP_READER
    Handle(TDocStd_Document) doc;
    Handle(XCAFDoc_ShapeTool) ST;

    Handle(XCAFApp_Application) anApp = XCAFApp_Application::GetApplication();
    BinXCAFDrivers::DefineFormat(anApp);
    anApp->NewDocument("BinXCAF", doc);

    STEPCAFControl_Reader aStepReader;
    aStepReader.SetColorMode(true);
    aStepReader.SetNameMode(true);

    aStepReader.ReadFile(filename.c_str());

    aStepReader.Transfer(doc);

    ST = XCAFDoc_DocumentTool::ShapeTool(doc->Main());

    TDF_LabelSequence Labels;
    ST->GetFreeShapes(Labels);
    
    // 获取所有形状，不仅仅是自由形状
    TDF_LabelSequence AllLabels;
    ST->GetShapes(AllLabels);
    
    cout << "Free shapes: " << Labels.Length() << ", All shapes: " << AllLabels.Length() << endl;
    
    // 分析完成提示已注释

    double min_side = 1e10, max_side = -1e10, area = 0;
    // 递归处理装配体变换的函数
    std::function<void(TDF_Label, TopLoc_Location, int)> processShape = [&](TDF_Label label, TopLoc_Location accumulatedLoc, int depth) {
        TopoDS_Shape shape;
        ST->GetShape(label, shape);
        
        // 获取当前标签的变换
        TopLoc_Location currentLoc = ST->GetLocation(label);
        TopLoc_Location totalLoc = accumulatedLoc * currentLoc;
        
        // 调试信息（可选）
        // cout << string(depth * 2, ' ') << "Processing label at depth " << depth << endl;
        
        if (ST->IsAssembly(label)) {
            // 如果是装配体，递归处理组件
            TDF_LabelSequence components;
            ST->GetComponents(label, components);
            // cout << string(depth * 2, ' ') << "Assembly with " << components.Length() << " components, processing recursively" << endl;
            for (int i = 1; i <= components.Length(); ++i) {
                // cout << string(depth * 2, ' ') << "  Processing component " << i << "/" << components.Length() << endl;
                processShape(components.Value(i), totalLoc, depth + 1);
            }
        } else {
            // 如果是叶子节点（实际几何），应用累积变换并导出
            // 计算面的数量和包围盒
            int faceCount = 0;
            for (TopExp_Explorer faceExp(shape, TopAbs_FACE); faceExp.More(); faceExp.Next()) {
                faceCount++;
            }
            
            // 计算这个形状的包围盒
            Bnd_Box shapeBBox;
            BRepBndLib::Add(shape, shapeBBox);
            if (!shapeBBox.IsVoid()) {
                double xmin, ymin, zmin, xmax, ymax, zmax;
                shapeBBox.Get(xmin, ymin, zmin, xmax, ymax, zmax);
                
                // 只显示X轴最大值大于20的形状（调试用，已注释）
                // if (xmax > 20.0) {
                //     cout << string(depth * 2, ' ') << "Processing HIGH-X PART with " << faceCount << " faces, X-range: " << xmin << " to " << xmax << endl;
                // }
            }
            // 确保形状被三角化 - 优化网格质量参数
            BRepTools::Clean(shape);
            // 参数说明：
            // 参数1 (0.05): linearDeflection - 线性偏差，越小网格越密
            // 参数2 (false): isRelative - 不使用相对偏差
            // 参数3 (0.1): angularDeflection - 角度偏差(弧度)，越小三角形越均匀
            // 参数4 (true): isInParallel - 并行计算
            BRepMesh_IncrementalMesh mesh(shape, 0.1, false, 0.5, true);
            mesh.Perform();
            
            // 检查是否需要变换（调试信息已注释）
            // if (!totalLoc.IsIdentity()) {
            //     cout << string(depth * 2, ' ') << "    Will apply manual transform in export" << endl;
            // } else {
            //     cout << string(depth * 2, ' ') << "    No transform needed" << endl;
            // }
            // 导出前包围盒检查（调试用，已注释）
            // Bnd_Box preExportBBox;
            // BRepBndLib::Add(shape, preExportBBox);
            // if (!preExportBBox.IsVoid()) {
            //     double xmin, ymin, zmin, xmax, ymax, zmax;
            //     preExportBBox.Get(xmin, ymin, zmin, xmax, ymax, zmax);
            //     if (xmax > 20.0) {
            //         cout << string(depth * 2, ' ') << "  Before export: X-range " << xmin << " to " << xmax << endl;
            //     }
            // }
            
            size_t resultSizeBefore = result.size();
            if (!totalLoc.IsIdentity()) {
                gp_Trsf transformation = totalLoc.Transformation();
                exportOccShapeToVtkPolyData(shape, result, min_side, max_side, area, &transformation);
            } else {
                exportOccShapeToVtkPolyData(shape, result, min_side, max_side, area);
            }
            size_t resultSizeAfter = result.size();
            
            // 检查是否成功导出面（调试用，已注释）
            // if (resultSizeAfter == resultSizeBefore && faceCount > 0) {
            //     cout << string(depth * 2, ' ') << "  WARNING: No faces added to result for shape with " << faceCount << " faces!" << endl;
            // }
        }
    };

    // 处理自由形状（顶层装配体）
    for (int idx = 1; idx <= Labels.Length(); ++idx)
    {
        TDF_Label theLabel = Labels.ChangeValue(idx);
        processShape(theLabel, TopLoc_Location(), 0);
    }
    
    // 注意：不处理额外形状，因为递归处理自由形状已经覆盖了所有几何体
    // 处理额外形状会导致重复，造成PLY文件过大

    // 优化TOL计算，使三角形更均匀
    TOL = min_side;
    double side_suggest = sqrt(area / 300 / result.size()) * 1.519271;
    if (TOL < side_suggest)  TOL = side_suggest;
    // 调整为max_side/15，使大三角形被细分得更均匀
    if (TOL < max_side / 15)  TOL = max_side / 15;
    // 调整为2倍，减少过度细分
    if (TOL > side_suggest * 2) TOL = side_suggest * 2;

    cout << "TOL = " << TOL << " (optimized for uniform triangles)" << endl;
    cout << "Conversion successful!" << endl;
    return true;
#else
    STEPControl_Reader reader;
    IFSelect_ReturnStatus status = reader.ReadFile(filename.c_str());
    if (status != IFSelect_RetDone)
    {
        return false;
    }
    //reader.WS()->TransferRoots();
    reader.WS()->TransferReader()->TransientProcess()->SetTraceLevel(1);

    Standard_Boolean failsonly = Standard_False;
    reader.PrintCheckLoad(failsonly, IFSelect_ItemsByEntity);

    // Root transfers
    Standard_Integer nbr = reader.NbRootsForTransfer();

    reader.PrintCheckTransfer(failsonly, IFSelect_ItemsByEntity);

    for (Standard_Integer n = 1; n <= nbr; n++) {
        /*Standard_Boolean ok =*/ reader.TransferRoot(n);
    }

    // Collecting resulting entities
    Standard_Integer nbs = reader.NbShapes();
    if (nbs == 0) {
        return false;
    }

    //set<Point> border_pts;

    double min_side = 1e10, max_side = -1e10, area = 0;
    for (Standard_Integer i = 1; i <= nbs; i++) {
        auto shape = reader.Shape(i);
        //cout << "shape type is " << shape.ShapeType() << endl;
        exportOccShapeToVtkPolyData(shape, result/*, border_pts*/, min_side, max_side, area);
    }

    TOL = min_side;
    double side_suggest = sqrt(area / 300 / result.size()) * 1.519271;
    if (TOL < side_suggest)  TOL = side_suggest;
    if (TOL < max_side / 10)  TOL = max_side / 10;
    if (TOL > side_suggest * 3) TOL = side_suggest * 3;

    return true;
#endif
}

template<typename T1, typename T2, typename T3>
inline bool ImportStepFileToVtkByOCC(const string& filename, map< const TopoDS_Face, vtkSmartPointer<vtkPolyData>>& result, double& TOL, T1 init_cb, T2 success_cb, T3 fail_cb)
{
    init_cb(filename);
    auto bSuccess = ImportStepFileToVtkByOCC(filename, result, TOL);

    if (bSuccess) success_cb(); else fail_cb();

    return bSuccess;
}

inline vtkSmartPointer<vtkAppendPolyData> refineResultToVtkAppendFilter(map< const TopoDS_Face, vtkSmartPointer<vtkPolyData>>& result, double TOL)
{
    vtkSmartPointer<vtkAppendPolyData> appendFilter = vtkSmartPointer<vtkAppendPolyData>::New();
    for (auto item : result)
    {
        auto refined_poly = refineVtkTrianglePolyDataByMidPointRule(item.second, TOL);
        //auto refined_poly = item.second;

        appendFilter->AddInputData(refined_poly);
    }
    appendFilter->Update();

    // 合并重复顶点，清理网格拓扑，确保三角形共享边
    vtkSmartPointer<vtkCleanPolyData> cleanFilter = vtkSmartPointer<vtkCleanPolyData>::New();
    cleanFilter->SetInputConnection(appendFilter->GetOutputPort());
    cleanFilter->SetTolerance(0.0);  // 精确合并重复顶点
    cleanFilter->PointMergingOn();   // 启用顶点合并
    cleanFilter->ConvertLinesToPointsOff();
    cleanFilter->ConvertPolysToLinesOff();
    cleanFilter->ConvertStripsToPolysOff();
    cleanFilter->Update();
    
    // 将清理后的数据重新放入appendFilter返回
    vtkSmartPointer<vtkAppendPolyData> cleanedAppendFilter = vtkSmartPointer<vtkAppendPolyData>::New();
    cleanedAppendFilter->AddInputData(cleanFilter->GetOutput());
    cleanedAppendFilter->Update();

    return cleanedAppendFilter;
}

#endif // !D5AE9C11040BE405DBF55535E26938C22

