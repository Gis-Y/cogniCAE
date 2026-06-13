#include <vtkAutoInit.h> 
VTK_MODULE_INIT(vtkRenderingOpenGL2);
VTK_MODULE_INIT(vtkInteractionStyle);

#include <gts.h>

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

#include <vector>
#include <map>
using namespace std;


#include <iostream>
#include <cmath>

#include "../vtkTriangleAlgorithm.hxx"
#include "../vtk_occAdaptor.hxx"

// 判断一个点是否在一条边上
bool isPointOnEdge(GtsVertex* v1, GtsVertex* v2, GtsVertex* point) {
        Point a = { v1->p.x, v1->p.y, v1->p.z };
        Point b = { v2->p.x, v2->p.y, v2->p.z };

        Point p = { point->p.x, point->p.y, point->p.z };

        return isPointOnSegment(p, a, b);
}

bool operator<(const TopoDS_Face&left, const TopoDS_Face &right)
{
        return left.HashCode(INT_MAX) < right.HashCode(INT_MAX);
}

double distanceBetweenPoints(const gp_Pnt& p1, const gp_Pnt& p2) {
        double dx = p2.X() - p1.X();
        double dy = p2.Y() - p1.Y();
        double dz = p2.Z() - p1.Z();
        return std::sqrt(dx * dx + dy * dy + dz * dz);
}

struct PointHash {
        std::size_t operator()(const Point& p) const {
                std::size_t h1 = std::hash<double>()(p.x);
                std::size_t h2 = std::hash<double>()(p.y);
                std::size_t h3 = std::hash<double>()(p.z);
                return h1 ^ (h2 << 1) ^ (h3 << 2);
        }
};



//bool operator<(const Point &left, const Point &right)
//{
//        const Standard_Real aTol = Precision::Confusion();
//
//        if (!(fabs(left.x - right.x) < aTol))
//        {
//                return left.x < right.x;
//        }
//        else if (!(fabs(left.y - right.y) < aTol))
//        {
//                return left.y < right.y;
//        }
//        else if ((!(fabs(left.z - right.z) < aTol)))
//        {
//                return false;
//        }
//        else
//        {
//                return left.z < right.z;
//        }
//
//}

bool operator<(const gp_Pnt &left, const gp_Pnt &right)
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

void ComputeNormals(const TopoDS_Face &theFace,
        const Handle(Poly_Triangulation) & theTris,
        Poly_Connect &thePolyConnect, map<gp_Pnt, gp_Vec> &ret)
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
        const TColgp_Array1OfPnt2d &aNodesUV = theTris->UVNodes();
        Standard_Integer aTri[3];
        const TColgp_Array1OfPnt &aNodes = theTris->Nodes();
        gp_Dir aNorm;
        for (Standard_Integer aNodeIter = aNodes.Lower(); aNodeIter <= aNodes.Upper(); ++aNodeIter)
        {
                // try to retrieve normal from real surface first, when UV coordinates are available
                auto iNum = GeomLib::NormEstim(aSurf, aNodesUV.Value(aNodeIter), aTol, aNorm);
                if ( iNum > 1)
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

#include <vtkSmartPointer.h>
#include <vtkPolyData.h>
#include <vtkTriangle.h>
#include <gts.h>

// 将 VTK 的三角片转换为 GTS 表面
GtsSurface* vtkPolyDataToGtsSurface(vtkSmartPointer<vtkPolyData> polyData) {
        GtsSurface* surface = gts_surface_new(gts_surface_class(), gts_face_class(), gts_edge_class(), gts_vertex_class());

        auto points = polyData->GetPoints();
        auto cells = polyData->GetPolys();

        vector<GtsVertex*> vecGtsVertex;

        auto nlen = points->GetNumberOfPoints();
        for (auto i = 0; i < points->GetNumberOfPoints(); ++i)
        {
                auto vtk_vertex = points->GetPoint(i);
                auto gts_vertex = gts_vertex_new(gts_vertex_class(), vtk_vertex[0], vtk_vertex[1], vtk_vertex[2]);
                vecGtsVertex.push_back(gts_vertex);
        }

        auto len = cells->GetNumberOfCells();

        for (auto i = 0; i < cells->GetNumberOfCells(); ++i)
        {
                vtkIdType numPointsInCell;
                const vtkIdType* pointIDsInCell;
                cells->GetCellAtId(i, numPointsInCell, pointIDsInCell);

                if (3 != numPointsInCell)continue;

                auto n1 = pointIDsInCell[0];
                auto n2 = pointIDsInCell[1];
                auto n3 = pointIDsInCell[2];

                auto v1 = vecGtsVertex[n1];
                auto v2 = vecGtsVertex[n2];
                auto v3 = vecGtsVertex[n3];

                GtsEdge* e1 = gts_edge_new(gts_edge_class(), v1, v2);
                GtsEdge* e2 = gts_edge_new(gts_edge_class(), v2, v3);
                GtsEdge* e3 = gts_edge_new(gts_edge_class(), v3, v1);

                GtsFace* face = gts_face_new(gts_face_class(), e1, e2, e3);
                gts_surface_add_face(surface, face);
        }
       /* for (vtkIdType i = 0; i < polyData->GetNumberOfCells(); i++) {
                vtkCell* cell = polyData->GetCell(i);
                if (cell->GetCellType() == VTK_TRIANGLE) {
                        vtkTriangle* triangle = dynamic_cast<vtkTriangle*>(cell);
                        GtsVertex* v1 = gts_vertex_new(gts_vertex_class(), triangle->GetPoints()->GetPoint(0)[0], triangle->GetPoints()->GetPoint(0)[1], triangle->GetPoints()->GetPoint(0)[2]);
                        GtsVertex* v2 = gts_vertex_new(gts_vertex_class(), triangle->GetPoints()->GetPoint(1)[0], triangle->GetPoints()->GetPoint(1)[1], triangle->GetPoints()->GetPoint(1)[2]);
                        GtsVertex* v3 = gts_vertex_new(gts_vertex_class(), triangle->GetPoints()->GetPoint(2)[0], triangle->GetPoints()->GetPoint(2)[1], triangle->GetPoints()->GetPoint(2)[2]);
                        GtsEdge* e1 = gts_edge_new(gts_edge_class(), v1, v2);
                        GtsEdge* e2 = gts_edge_new(gts_edge_class(), v2, v3);
                        GtsEdge* e3 = gts_edge_new(gts_edge_class(), v3, v1);
                        GtsFace* face = gts_face_new(gts_face_class(), e1, e2, e3);
                        gts_surface_add_face(surface, face);
                }
        }*/
        return surface;
}

map<GtsVertex*, vtkIdType> map_gts_vertex_to_index;

// 将 GTS 表面转换回 VTK 的三角片
vtkSmartPointer<vtkPolyData> gtsSurfaceToVtkPolyData(GtsSurface* surface) {
        //vtkSmartPointer<vtkCellArray> polys = vtkSmartPointer<vtkCellArray>::New();
        /*vtkIdType triangle[3] = { 0, 1, 2 };
        polys->InsertNextCell(3, triangle);*/

        map_gts_vertex_to_index.clear();

        vector<double> raw_pts;
        vector<vtkIdType> raw_cells;

        auto len = gts_surface_vertex_number(surface);

        auto func_for_vertex = [](gpointer ptr_vertex, gpointer data) {
                GtsVertex *vertex = (GtsVertex*)ptr_vertex;
                auto x = vertex->p.x;
                auto y = vertex->p.y;
                auto z = vertex->p.z;

                double p[3] = { x, y, z };

                auto &points = *((vector<double>*)data);
                //points->InsertNextPoint(p);
                points.push_back(x);
                points.push_back(y);
                points.push_back(z);

                auto vid = map_gts_vertex_to_index.size();
                map_gts_vertex_to_index[vertex] = vid;

                return gint(0);
        };

        gts_surface_foreach_vertex(surface, (GtsFunc)func_for_vertex , &raw_pts);

        auto func_for_face = [](gpointer ptr_face, gpointer data)
        {
                GtsFace *face = (GtsFace*)ptr_face;
                
                GtsVertex* v1, *v2, *v3;
                gts_triangle_vertices(&face->triangle, &v1, &v2, &v3);

                auto n1 = map_gts_vertex_to_index[v1];
                auto n2 = map_gts_vertex_to_index[v2];
                auto n3 = map_gts_vertex_to_index[v3];

                auto &cells = *((vector<vtkIdType>*)data);
                
                cells.push_back(n1);
                cells.push_back(n2);
                cells.push_back(n3);
                /*vtkIdType triangle[3] = { n1, n2, n3 };
                cells->InsertNextCell(3, triangle);*/

                /*vtkTriangle* triangle = vtkTriangle::New();
                triangle->GetPointIds()->SetId(0, n1);
                triangle->GetPointIds()->SetId(1, n2);
                triangle->GetPointIds()->SetId(2, n3);
                cells->InsertNextCell(triangle);
                triangle->Delete();*/

                return 0;
        };

        gts_surface_foreach_face(surface, (GtsFunc)func_for_face, &raw_cells);
        
        vtkSmartPointer<vtkPoints> points = vtkSmartPointer<vtkPoints>::New();
        for (size_t i = 0; i < raw_pts.size() / 3; i++)
        {
                points->InsertNextPoint(raw_pts[i * 3 + 0], raw_pts[i * 3 + 1], raw_pts[i * 3 + 2]);
        }

        vtkSmartPointer<vtkCellArray> cells = vtkSmartPointer<vtkCellArray>::New();
        for (size_t i = 0; i < raw_cells.size() / 3; ++i)
        {
                vtkIdType triangle[3] = { raw_cells[i * 3 + 0], raw_cells[i * 3 + 1] , raw_cells[i * 3 + 2] };
                cells->InsertNextCell(3, triangle);
        }

        vtkSmartPointer<vtkPolyData> polyData = vtkSmartPointer<vtkPolyData>::New();
        polyData->SetPoints(points);
        polyData->SetPolys(cells);

        return polyData;
}

vtkSmartPointer<vtkPolyData> insertPointsOnEdgeIntoVtkPolyData(GtsSurface*& surface, std::vector<double> newPoints) {
        for (size_t i = 0; i < newPoints.size() / 3; i++)
        {
                GtsVertex* v = gts_vertex_new(gts_vertex_class(), newPoints[i * 3 + 0], newPoints[i * 3 + 1], newPoints[i * 3 + 2]);
                /*auto new_v = gts_delaunay_add_vertex(surface, v, NULL);

                if (NULL != new_v)
                {
                        gts_vertex_replace(v, new_v);
                }*/

                struct data_t {
                        GtsVertex *v;
                        GtsSurface *s;
                } data = { v, surface };

                auto func_for_edge = [](gpointer ptr_edge, gpointer data)
                {
                        GtsEdge *edge = (GtsEdge*)ptr_edge;
                        GtsVertex *p = ((data_t*)data)->v;
                        GtsSurface *s = ((data_t*)data)->s;

                        auto v1 = edge->segment.v1;
                        auto v2 = edge->segment.v2;
                        
                        if (isPointOnEdge(v1, v2, p))
                        {
                                GSList * i, *triangles;
                                //gdouble n1, n2, n3;
                               
                                triangles = gts_vertex_triangles(GTS_SEGMENT(edge)->v1, NULL);
                                triangles = gts_vertex_triangles(GTS_SEGMENT(edge)->v2, triangles);

                                i = triangles;
                                while (i) {
                                        /*if (GTS_IS_FACE(i->data)) {
                                                GtsTriangle *t = (GtsTriangle*)i->data;
                                                
                                        }*/
                                        GtsTriangle *t = (GtsTriangle*)i->data;
                                        


                                        i = i->next;
                                }

                                //gts_object_destroy(GTS_OBJECT(triangles));
                                g_slist_free(triangles);

                        }

                        return gint(0);
                };

                gts_surface_foreach_edge(surface, func_for_edge, &data);
        }

        return gtsSurfaceToVtkPolyData(surface);
}
//
// 将新点插入到 GTS 表面并返回新的 VTK 的三角片
vtkSmartPointer<vtkPolyData> insertPointsOnEdgeIntoVtkPolyData(vtkSmartPointer<vtkPolyData> originalPolyData, std::vector<double> newPoints) {
        GtsSurface* surface = vtkPolyDataToGtsSurface(originalPolyData);
        /*for (size_t i = 0; i < newPoints.size() / 3; i++)
        {
                GtsVertex* v = gts_vertex_new(gts_vertex_class(), newPoints[i * 3 + 0], newPoints[i * 3 + 1], newPoints[i * 3 + 2]);
                auto new_v = gts_delaunay_add_vertex(surface, v, NULL);
        }
        
        return gtsSurfaceToVtkPolyData(surface);*/
        return insertPointsOnEdgeIntoVtkPolyData(surface, newPoints);
}

// 计算两点之间的距离
double distance_between_tow_point(double x1, double y1, double z1, double x2, double y2, double z2) {
        double dx = x2 - x1;
        double dy = y2 - y1;
        double dz = z2 - z1;
        return std::sqrt(dx * dx + dy * dy + dz * dz);
}

double g_side_len = 0;

vtkSmartPointer<vtkPolyData> refineVtkPolyDataBySideLength_(vtkPolyData* originalPolyData, double side_len, bool &end) {
        GtsSurface* surface = vtkPolyDataToGtsSurface(originalPolyData);
        g_side_len = side_len;

        vector<double> new_pts;
        auto func_for_edge = [](gpointer ptr_edge, gpointer data)
        {
                GtsEdge *edge = (GtsEdge*)ptr_edge;
                vector<double> &new_pts = *((vector<double>*)data);

                auto v1 = edge->segment.v1;
                auto v2 = edge->segment.v2;

                auto dist = distance_between_tow_point(v1->p.x, v1->p.y, v1->p.z, v2->p.x, v2->p.y, v2->p.z);

                double x = (v1->p.x + v2->p.x) / 2.0;
                double y = (v1->p.y + v2->p.y) / 2.0;
                double z = (v1->p.z + v2->p.z) / 2.0;

                if (dist > g_side_len)
                {
                        new_pts.push_back(x);
                        new_pts.push_back(y);
                        new_pts.push_back(z);
                }

                return 0;
        };
        gts_surface_foreach_edge(surface, (GtsFunc)func_for_edge, &new_pts);

        end = (new_pts.size() == 0);
        auto ret = insertPointsOnEdgeIntoVtkPolyData(surface, new_pts);

        gts_object_destroy(GTS_OBJECT(surface));

        return ret;
}

vtkSmartPointer<vtkPolyData> refineVtkPolyDataBySideLength(vtkPolyData* originalPolyData, double side_len) {
       /* bool end = false;

        vtkSmartPointer<vtkPolyData> ret;
        auto input = originalPolyData;

        do {
                ret = refineVtkPolyDataBySideLength_(input, side_len, end);
                if (!end) input = ret;
        } while (!end);*/
        
        bool end = false;
        return refineVtkPolyDataBySideLength_(originalPolyData, side_len, end);
}

//// 将 VTK 的 PolyData 转换为 GTS 的表面
//GtsSurface* vtkPolyDataToGtsSurface(vtkPolyData* polyData) {
//        GtsSurface* surface = gts_surface_new(gts_surface_class(),
//                gts_face_class(),
//                gts_edge_class(),
//                gts_vertex_class());
//
//        vtkPoints* points = polyData->GetPoints();
//        vtkCellArray* polys = polyData->GetPolys();
//
//        for (vtkIdType i = 0; i < points->GetNumberOfPoints(); ++i) {
//                double* p = points->GetPoint(i);
//                GtsVertex* vertex = gts_vertex_new(gts_vertex_class(), p[0], p[1], p[2]);
//                gts_surface_add_vertex(surface, vertex);
//        }
//
//        vtkIdType npts;
//        vtkIdType* pts;
//        polys->InitTraversal();
//        while (polys->GetNextCell(npts, pts)) {
//                if (npts != 3) continue;
//                GtsVertex* v1 = gts_surface_vertex(surface, pts[0]);
//                GtsVertex* v2 = gts_surface_vertex(surface, pts[1]);
//                GtsVertex* v3 = gts_surface_vertex(surface, pts[2]);
//                GtsEdge* e1 = gts_edge_new(gts_edge_class(), v1, v2);
//                GtsEdge* e2 = gts_edge_new(gts_edge_class(), v2, v3);
//                GtsEdge* e3 = gts_edge_new(gts_edge_class(), v3, v1);
//                GtsFace* face = gts_face_new(gts_face_class(), e1, e2, e3);
//                gts_surface_add_face(surface, face);
//        }
//
//        return surface;
//}
//
//// 将 GTS 的表面转换回 VTK 的 PolyData
//void gtsSurfaceToVtkPolyData(GtsSurface* surface, vtkPolyData* polyData) {
//        vtkPoints* points = vtkPoints::New();
//        vtkCellArray* polys = vtkCellArray::New();
//
//        GtsVertex* vertex = surface->vertices;
//        while (vertex) {
//                points->InsertNextPoint(vertex->p.x, vertex->p.y, vertex->p.z);
//                vertex = vertex->next;
//        }
//
//        GtsFace* face = surface->faces;
//        while (face) {
//                vtkIdType triangle[3];
//                GtsVertex* v1 = face->e1->v1;
//                GtsVertex* v2 = face->e1->v2;
//                GtsVertex* v3 = face->e2->v2;
//                triangle[0] = points->FindPoint(v1->p.x, v1->p.y, v1->p.z);
//                triangle[1] = points->FindPoint(v2->p.x, v2->p.y, v2->p.z);
//                triangle[2] = points->FindPoint(v3->p.x, v3->p.y, v3->p.z);
//                polys->InsertNextCell(3, triangle);
//                face = face->next;
//        }
//
//        polyData->SetPoints(points);
//        polyData->SetPolys(polys);
//
//        points->Delete();
//        polys->Delete();
//}
//
//// 主函数，将新点插入三角形 PolyData
//void insertPointsIntoVTKPolyData(vtkPolyData* inputPolyData, vtkPoints* newPoints) {
//        GtsSurface* gtsSurface = vtkPolyDataToGtsSurface(inputPolyData);
//
//        for (vtkIdType i = 0; i < newPoints->GetNumberOfPoints(); ++i) {
//                double* p = newPoints->GetPoint(i);
//                GtsVertex* vertex = gts_vertex_new(gts_vertex_class(), p[0], p[1], p[2]);
//                gts_surface_add_vertex(gtsSurface, vertex);
//        }
//
//        vtkPolyData* outputPolyData = vtkPolyData::New();
//        gtsSurfaceToVtkPolyData(gtsSurface, outputPolyData);
//
//        inputPolyData->DeepCopy(outputPolyData);
//
//        outputPolyData->Delete();
//}

class VTKViewer {
public:

public:
        vtkSmartPointer<vtkPolyData> CollectShapInfo(const TopoDS_Shape& shape,
                map<const TopoDS_Face, vtkSmartPointer<vtkPolyData> > &map_face_to_border,
                set<Point> &global_bpts,
                map<const TopoDS_Face, vtkSmartPointer<vtkPolyData>> &map_face_to_polydata,
                double &min_side_len
        )
        {
                // 创建一个 VTK 多边形数据集
                vtkSmartPointer<vtkPolyData> polyData = vtkSmartPointer<vtkPolyData>::New();

                // 将 OCC 形状转换为三角网格
                //BRepMesh_IncrementalMesh mesh(shape, 0.001, true, 0.2, false);
                BRepMesh_IncrementalMesh mesh(shape, 0.01);
                BRepTools::Clean(shape);
                mesh.Perform();

                // 使用 BRepBuilder 和 BRepTools 来获取外壳
                TopoDS_Compound compound;
                BRep_Builder builder;
                builder.MakeCompound(compound);
                for (TopExp_Explorer exp(shape, TopAbs_SHELL); exp.More(); exp.Next())
                {
                        builder.Add(compound, exp.Current());
                }

                // 将三角网格转换为 VTK 多边形数据集
                vtkSmartPointer<vtkPoints> vtk_points = vtkSmartPointer<vtkPoints>::New();
                vtkSmartPointer<vtkCellArray> vtk_triangles = vtkSmartPointer<vtkCellArray>::New();

                int indexPoint = 0;
                for (TopExp_Explorer shellExp(compound, TopAbs_SHELL); shellExp.More(); shellExp.Next()) {
                        for (TopExp_Explorer faceExp(shellExp.Current(), TopAbs_FACE); faceExp.More(); faceExp.Next()) {
                                const TopoDS_Face& face = TopoDS::Face(faceExp.Current());
                                TopLoc_Location loc;
                                Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(face, loc);

                                // 划分失败的情况处理
                                if (tri.IsNull())
                                {
                                        //cout << "triFace is Null" << endl;
                                        BRepMesh_IncrementalMesh(face, 0.01);
                                        tri = BRep_Tool::Triangulation(face, loc);

                                        if (tri.IsNull())
                                        {
                                                continue;
                                        }
                                }

                                Standard_Integer nTriangles = tri->NbTriangles();

                                TColgp_Array1OfPnt nodes(1, tri->NbNodes());
                                Poly_Array1OfTriangle triangles(1, tri->NbTriangles());
                
                                nodes = tri->Nodes();
                                triangles = tri->Triangles();

                                if (!(tri->NbTriangles() > 0)) continue;

                                // 将三角网格转换为 VTK 多边形数据集
                                vtkSmartPointer<vtkPolyData> polyDataFace        = vtkSmartPointer<vtkPolyData>::New();
                                vtkSmartPointer<vtkPoints> vtk_points_face       = vtkSmartPointer<vtkPoints>::New();
                                vtkSmartPointer<vtkCellArray> vtk_triangles_face = vtkSmartPointer<vtkCellArray>::New();

                                map<int, int> nid_map;

                                for (size_t i = 1; i <= tri->NbNodes(); i++)
                                {
                                        gp_Pnt vertex = nodes.Value(static_cast<Standard_Integer>(i));
                                        double coords[3] = { vertex.X(), vertex.Y(), vertex.Z() };
                                        int index = static_cast<int>(vtk_points->InsertNextPoint(coords));

                                        vtk_points_face->InsertNextPoint(coords);

                                        nid_map[static_cast<int>(i)] = index;
                                }

                                for (int i = 1; i <= nTriangles; ++i) {
                                        const Poly_Triangle& triangle = tri->Triangle(i);

                                        Standard_Integer nVertexIndex1 = 0;
                                        Standard_Integer nVertexIndex2 = 0;
                                        Standard_Integer nVertexIndex3 = 0;

                                        triangle.Get(nVertexIndex1, nVertexIndex2, nVertexIndex3);

                                        auto pt1 = nodes.Value(nVertexIndex1);
                                        auto pt2 = nodes.Value(nVertexIndex2);
                                        auto pt3 = nodes.Value(nVertexIndex3);

                                        auto distance = distanceBetweenPoints(pt1, pt2);
                                        min_side_len = min_side_len < distance ? min_side_len : distance;

                                        distance = distanceBetweenPoints(pt3, pt2);
                                        min_side_len = min_side_len < distance ? min_side_len : distance;

                                        distance = distanceBetweenPoints(pt1, pt3);
                                        min_side_len = min_side_len < distance ? min_side_len : distance;

                                        auto nVertexIndex1_ = nid_map[nVertexIndex1];
                                        auto nVertexIndex2_ = nid_map[nVertexIndex2];
                                        auto nVertexIndex3_ = nid_map[nVertexIndex3];

                                        vtkIdType triangleIndices_[3] = { nVertexIndex1_ , nVertexIndex2_, nVertexIndex3_ };

                                        vtk_triangles->InsertNextCell(3, triangleIndices_);

                                        vtkIdType triangleIndices[3] = { nVertexIndex1 - 1, nVertexIndex2 - 1, nVertexIndex3 - 1 };
                                        vtk_triangles_face->InsertNextCell(3, triangleIndices);
                                }

                                polyDataFace->SetPoints(vtk_points_face);
                                polyDataFace->SetPolys(vtk_triangles_face);
                                
                                // 使用 vtkExtractEdges 提取边界
                                vtkSmartPointer<vtkFeatureEdges> featureEdges = vtkSmartPointer<vtkFeatureEdges>::New();
                                featureEdges->SetInputData(polyDataFace);
                                featureEdges->BoundaryEdgesOn();
                                featureEdges->NonManifoldEdgesOff();
                                featureEdges->FeatureEdgesOff();
                                featureEdges->Update();

                                //set<Point> bpts;
                                vtkSmartPointer<vtkPolyData> borderPolyData = featureEdges->GetOutput();
                                // 遍历vtkPolyData中的节点
                                for (vtkIdType i = 0; i < borderPolyData->GetPoints()->GetNumberOfPoints(); i++) {
                                        double p[3];
                                        borderPolyData->GetPoints()->GetPoint(i, p); 
                                        
                                        Point pt = { p[0], p[1], p[2] };
                                        global_bpts.insert(pt);
                                        //bpts.insert(pt);
                                }

                                //map_face_to_bpts[face] = bpts;
                                map_face_to_border[face] = borderPolyData;
                                map_face_to_polydata[face] = polyDataFace;
                        }
                }

                polyData->SetPoints(vtk_points);
                polyData->SetPolys(vtk_triangles);

                return polyData;
        }
public:
        vtkSmartPointer<vtkPolyData> ExportToVTKPolyData(const TopoDS_Shape& shape) {
                // 创建一个 VTK 多边形数据集
                vtkSmartPointer<vtkPolyData> polyData = vtkSmartPointer<vtkPolyData>::New();

                // 将 OCC 形状转换为三角网格
                //BRepMesh_IncrementalMesh mesh(shape, 0.001, true, 0.2, false);
                BRepMesh_IncrementalMesh mesh(shape, 0.01);
                BRepTools::Clean(shape);
                mesh.Perform();

                // 使用 BRepBuilder 和 BRepTools 来获取外壳
                TopoDS_Compound compound;
                BRep_Builder builder;
                builder.MakeCompound(compound);
                for (TopExp_Explorer exp(shape, TopAbs_SHELL); exp.More(); exp.Next()) 
                {
                        builder.Add(compound, exp.Current());
                }

                // 将三角网格转换为 VTK 多边形数据集
                vtkSmartPointer<vtkPoints> vtk_points = vtkSmartPointer<vtkPoints>::New();
                vtkSmartPointer<vtkCellArray> vtk_triangles = vtkSmartPointer<vtkCellArray>::New();

                //std::map<gp_Pnt, gp_Vec> map_pt_to_normal;

                std::map<gp_Pnt, gp_Vec> normals;

                // 从 OCC 获取法线并设置到 VTK 多边形数据集中
                // 设置法线
                vtkSmartPointer<vtkDoubleArray> vtkNormals = vtkSmartPointer<vtkDoubleArray>::New();
                vtkNormals->SetNumberOfComponents(3);
                vtkNormals->SetName("Normals");
                
                int indexPoint = 0;
                for (TopExp_Explorer shellExp(compound, TopAbs_SHELL); shellExp.More(); shellExp.Next()) {
                        for (TopExp_Explorer faceExp(shellExp.Current(), TopAbs_FACE); faceExp.More(); faceExp.Next()) {
                                const TopoDS_Face& face = TopoDS::Face(faceExp.Current());
                                TopLoc_Location loc;
                                Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(face, loc);
                                
                                // 划分失败的情况处理
                                if (tri.IsNull())
                                {
                                        //cout << "triFace is Null" << endl;
                                        BRepMesh_IncrementalMesh(face, 0.01);
                                        tri = BRep_Tool::Triangulation(face, loc);

                                        if (tri.IsNull())
                                        {
                                                //cout << "triFace is failed" << endl;
                                                //assert(false);
                                                continue;
                                        }
                                }

                                Standard_Integer nTriangles = tri->NbTriangles();

                                TColgp_Array1OfPnt nodes(1, tri->NbNodes());
                                Poly_Array1OfTriangle triangles(1, tri->NbTriangles());
                                auto poly_con = Poly_Connect();
                                ComputeNormals(face, tri, poly_con, normals);

                                nodes = tri->Nodes();
                                triangles = tri->Triangles();

                                if (!(tri->NbTriangles() > 0)) continue;

                                map<int, int> nid_map;

                                for (size_t i = 1; i <= tri->NbNodes(); i++)
                                {
                                        gp_Pnt vertex = nodes.Value(static_cast<Standard_Integer>(i));
                                        double coords[3] = { vertex.X(), vertex.Y(), vertex.Z() };
                                        int index = vtk_points->InsertNextPoint(coords);

                                        auto nor = normals[vertex];
                                        vtkNormals->InsertTuple3(index, nor.X(), nor.Y(), nor.Z());

                                        nid_map[static_cast<int>(i)] = index;
                                }

                                for (int i = 1; i <= nTriangles; ++i) {
                                        const Poly_Triangle& triangle = tri->Triangle(i);

                                        Standard_Integer nVertexIndex1 = 0;
                                        Standard_Integer nVertexIndex2 = 0;
                                        Standard_Integer nVertexIndex3 = 0;

                                        triangle.Get(nVertexIndex1, nVertexIndex2, nVertexIndex3);

                                        nVertexIndex1 = nid_map[nVertexIndex1];
                                        nVertexIndex2 = nid_map[nVertexIndex2];
                                        nVertexIndex3 = nid_map[nVertexIndex3];

                                        vtkIdType triangleIndices[3] = { nVertexIndex1 , nVertexIndex2, nVertexIndex3 };

                                        vtk_triangles->InsertNextCell(3, triangleIndices);
                                }
                        }
                }

                polyData->SetPoints(vtk_points);
                polyData->SetPolys(vtk_triangles);

                polyData->GetPointData()->SetNormals(vtkNormals);

                return polyData;
        }
};

// 遍历Face获取边
template<typename F>
void traverseEdgesInFace(const TopoDS_Face& face, F func) {
        for (TopExp_Explorer edgeExp(face, TopAbs_EDGE); edgeExp.More(); edgeExp.Next())
        {
                const TopoDS_Edge &objEdge = TopoDS::Edge(edgeExp.Current());

                func(objEdge);
        }
}

//// 假设已经有一个TopoDS_Face对象face
//template<typename F>
//void traverseEdgesInFace(const TopoDS_Face& face, F func) {
//        TopTools_ListOfShape edgeList;
//        TopExp::Edges(face, edgeList);
//
//        TopTools_ListIteratorOfListOfShape it(edgeList);
//        for (; it.More(); it.Next()) {
//                TopoDS_Edge edge = TopoDS::Edge(it.Value());
//                // 在这里可以对每个edge进行操作，例如输出edge的一些信息
//                //std::cout << "Traversed an edge in the face." << std::endl;
//                func(edge);
//        }
//}


int main()
{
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

                dvtkDiplayTrianglePolyData(polyData);

                vector<double> new_pt = {0.5, 5, 0.0, 0.5, 0.0, 0.0, 0.0, 5, 0.0 };

                clock_t timeStart = clock();
                polyData = refineVtkTrianglePolyDataByMidPointRule(polyData, 3);
                clock_t timeEnd = clock();

                cout << "time is " << (timeEnd - timeStart) / 1000.0 << "s" << endl;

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

                TDcipVtkResourceManager::Instance().Release();

                return 0;
        }
        
        // 从 STEP 文件读取模型
        TopTools_HSequenceOfShape modelShape;

        auto filename = "d:/test/linkrods.step";

        cout << "Loading " << filename << " ... ";
        STEPControl_Reader reader;
        IFSelect_ReturnStatus status = reader.ReadFile(filename);
        if (status != IFSelect_RetDone)
        {
                std::cerr << "Failed to read STEP file." << std::endl;
                return -1;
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

        // 将 OCC 模型转换为 VTK 可渲染的格式
        vtkSmartPointer<vtkAppendPolyData> appendFilter = vtkSmartPointer<vtkAppendPolyData>::New();
        for (Standard_Integer i = 1; i <= nbs; i++) {
                //modelShape.Append(reader.Shape(i));
                auto shape = reader.Shape(i);

                VTKViewer viewer;
                vtkSmartPointer<vtkPolyData> polyData = viewer.ExportToVTKPolyData(shape);
                appendFilter->AddInputData(polyData);

                //map<const TopoDS_Face, set<Point> > map_face_to_bpts;
                map<const TopoDS_Face, vtkSmartPointer<vtkPolyData>> map_face_to_polydata;
                map<const TopoDS_Face, vtkSmartPointer<vtkPolyData>> map_face_to_border;
                set<Point> global_bpts;
                double min_side_len = 1e30;

                vtkSmartPointer<vtkPolyData> polyData1 = viewer.CollectShapInfo(shape, map_face_to_border, global_bpts, map_face_to_polydata, min_side_len);

                vtkSmartPointer<vtkPoints> points = vtkSmartPointer<vtkPoints>::New();
                for (auto iter_gbpt = global_bpts.begin(); iter_gbpt != global_bpts.end(); ++iter_gbpt) 
                {
                        auto pt = *iter_gbpt;
                        points->InsertNextPoint(pt.x, pt.y, pt.z);
                }

                /*vtkSmartPointer<vtkPolyData> polydata = vtkSmartPointer<vtkPolyData>::New();
                polydata->SetPoints(points);*/

                vtkSmartPointer<vtkKdTree> kdTree = vtkSmartPointer<vtkKdTree>::New();
                kdTree->BuildLocatorFromPoints(points);
                /*kdTree->SetDataSet(polydata);
                kdTree->BuildLocator();*/

                auto tol_side = min_side_len / 20.0;

                for (auto iter_fpt = map_face_to_border.begin(); iter_fpt != map_face_to_border.end(); iter_fpt++)
                {
                        auto face = iter_fpt->first;
                        auto border = iter_fpt->second;
                        auto facePolyData = map_face_to_polydata[face];

                        set<Point> bpts;

                        for (int i = 0; i < border->GetPoints()->GetNumberOfPoints(); ++i)
                        {
                                double p[3];
                                border->GetPoints()->GetPoint(i, p);

                                Point pt = { p[0], p[1], p[2] };

                                bpts.insert(pt);
                        }
                        
                        set<Point> new_pts, target_bpts;
                        
                        set_difference(global_bpts.begin(), global_bpts.end(), bpts.begin(), bpts.end(), inserter(target_bpts, target_bpts.end()));

                        for (auto target_pt : target_bpts)
                        {
                                auto lines = border->GetLines();
                                for (vtkIdType cellId = 0; cellId < lines->GetNumberOfCells(); cellId++) {
                                        vtkIdType npts;
                                        const vtkIdType* pts;
                                        lines->GetCellAtId(cellId, npts, pts);
                                        // 这里npts是当前单元格中点的数量，pts是一个数组，包含了点的索引

                                        assert(2 == npts);
                                        double p[3];
                                        border->GetPoints()->GetPoint(pts[0], p);
                                        Point pt_start = { p[0], p[1], p[2] };

                                        border->GetPoints()->GetPoint(pts[1], p);
                                        Point pt_end = { p[0], p[1], p[2] };

                                        if (isPointOnSegment(target_pt, pt_start, pt_end))
                                        {
                                                new_pts.insert(target_pt);
                                                break;
                                        }
                                }
                        }

                        //traverseEdgesInFace(face, [&](auto edge) {
                        //        BRepBuilderAPI_MakeWire wireMaker;
                        //        wireMaker.Add(edge);

                        //        BRepAdaptor_CompCurve compCurve(wireMaker.Wire());
                        //        GCPnts_UniformAbscissa uniAbs;
                        //        uniAbs.Initialize(compCurve, tol_side, -1);
                        //        if (uniAbs.IsDone())
                        //        {
                        //                for (Standard_Integer i = 1; i <= uniAbs.NbPoints(); ++i)
                        //                {
                        //                        Standard_Real u = uniAbs.Parameter(i);
                        //                        gp_Pnt pnt;
                        //                        compCurve.D0(u, pnt);//获取每个离散点

                        //                        double dist = 0.0;
                        //                        vtkIdType pointIndex = kdTree->FindClosestPoint(pnt.X(), pnt.Y(), pnt.Z(), dist);

                        //                        if (dist < tol_side)
                        //                        {
                        //                                double* point = points->GetPoint(pointIndex);
                        //                                Point pt = { point[0], point[1], point[2] };

                        //                                res.insert(pt);
                        //                        }
                        //                        

                        //                        /*double coords[3] = { pnt.X(), pnt.Y(), pnt.Z() };

                        //                        vtkSmartPointer<vtkIdList> idList = vtkSmartPointer<vtkIdList>::New();
                        //                        kdTree->FindPointsWithinRadius(tol_side * 2, coords, idList);

                        //                        for (vtkIdType i = 0; i < idList->GetNumberOfIds(); i++) {
                        //                                vtkIdType pointIndex = idList->GetId(i);
                        //                                double* point = points->GetPoint(pointIndex);
                        //                                Point pt = { point[0], point[1], point[2] };

                        //                                res.insert(pt);
                        //                        }*/

                        //                }
                        //        }
                        //        //TopoDS_Compound discretizedEdges = DiscretizeEdge(edge, tol_side);

                        //        //// 可以遍历离散化后的结果进行进一步处理
                        //        //TopTools_IndexedMapOfShape map;
                        //        //TopExp::MapShapes(discretizedEdges, TopAbs_VERTEX, map);
                        //        //for (int i = 1; i <= map.Extent(); i++) {
                        //        //        const TopoDS_Vertex& vertex = TopoDS::Vertex(map(i));
                        //        //        gp_Pnt pnt = BRep_Tool::Pnt(vertex);

                        //        //        double coords[3] = {pnt.X(), pnt.Y(), pnt.Z()};

                        //        //        vtkSmartPointer<vtkIdList> idList = vtkSmartPointer<vtkIdList>::New();
                        //        //        kdTree->FindPointsWithinRadius(tol_side, coords, idList);

                        //        //        for (vtkIdType i = 0; i < idList->GetNumberOfIds(); i++) {
                        //        //                vtkIdType pointIndex = idList->GetId(i);
                        //        //                double* point = points->GetPoint(pointIndex);
                        //        //                Point pt = { point[0], point[1], point[2] };

                        //        //                res.insert(pt);
                        //        //        }
                        //        //}
                        //});

                        int b = 10;
                }

                int a = 10;
        }

        appendFilter->Update();

        cout << " Done." << endl;

        // 使用 vtkExtractEdges 提取边界
        vtkSmartPointer<vtkFeatureEdges> extractEdges = vtkSmartPointer<vtkFeatureEdges>::New();
        extractEdges->SetInputData(appendFilter->GetOutput());
        extractEdges->BoundaryEdgesOn();
        extractEdges->NonManifoldEdgesOff();
        extractEdges->FeatureEdgesOff();
        extractEdges->Update();

        // 创建映射器和演员
        vtkSmartPointer<vtkPolyDataMapper> mapper = vtkSmartPointer<vtkPolyDataMapper>::New();
        mapper->SetInputData(extractEdges->GetOutput());

        vtkSmartPointer<vtkActor> actor = vtkSmartPointer<vtkActor>::New();
        actor->SetMapper(mapper);
        actor->GetProperty()->SetColor(1.0, 0.0, 0.0); // 设置边界线颜色为红色


        vtkSmartPointer<vtkPolyDataMapper> mapper1 = vtkSmartPointer<vtkPolyDataMapper>::New();
        mapper1->SetInputConnection(appendFilter->GetOutputPort());
        
        vtkSmartPointer<vtkActor> actor1 = vtkSmartPointer<vtkActor>::New();
        actor1->SetMapper(mapper1);

        // 设置 VTK 渲染器
        vtkSmartPointer<vtkRenderer> renderer = vtkSmartPointer<vtkRenderer>::New();
        renderer->AddActor(actor);
        renderer->AddActor(actor1);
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

