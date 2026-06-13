#ifndef A0E24175DE83D488BA65C643254851B43
#define A0E24175DE83D488BA65C643254851B43

#include <vtkSmartPointer.h>
#include <vtkPolyData.h>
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

#include <iostream>
#include <set>
#include <vector>
#include <map>

using namespace std;

#include "dcipPoint.hxx"

struct dvtk_triangle_t {
        vtkIdType n1;
        vtkIdType n2;
        vtkIdType n3;
public:
        dvtk_triangle_t(vtkIdType vn1, vtkIdType vn2, vtkIdType vn3) : n1(vn1), n2(vn2), n3(vn3) {}
public:
        bool operator<(const dvtk_triangle_t &right) const
        {
                if (n1 != right.n1)
                {
                        return n1 < right.n1;
                }
                else if (n2 != right.n2)
                {
                        return n2 < right.n2;
                }
                else
                {
                        return n3 < right.n3;
                }
        }
};

struct dvtk_triangle_ex_t : public dvtk_triangle_t{
        vtkIdType *ptr_eid;
        dvtk_triangle_ex_t(vtkIdType vn1, vtkIdType vn2, vtkIdType vn3, vtkIdType *vptr_eid) : dvtk_triangle_t(vn1, vn2, vn3){
                ptr_eid = vptr_eid;
                *ptr_eid = MAXLONGLONG;
        }
        ~dvtk_triangle_ex_t()
        {
                //delete ptr_eid;
        }
};

struct dvtk_line_t {
        vtkIdType n1;
        vtkIdType n2;
        dvtk_line_t(vtkIdType vn1, vtkIdType vn2)
        {
                if (vn1 < vn2)
                {
                        n1 = vn1;
                        n2 = vn2;
                }
                else
                {
                        n1 = vn2;
                        n2 = vn1;
                }
        }
        bool operator<(const dvtk_line_t &right) const
        {
                if (n1 != right.n1)
                {
                        return n1 < right.n1;
                }
                else
                {
                        return n2 < right.n2;
                }
        }
};

struct dvtk_raw_triangle_context_t {
        vector<dvtk_triangle_ex_t>        triangles;
        vector<Point>                     points;
        set<dvtk_line_t>                  lines;
        set<dvtk_line_t>                  border_lines;
        map<Point, vtkIdType>             map_pt_to_nid;
        map<vtkIdType, set<vtkIdType*>>   map_nid_to_adjacent_eids;
        map<dvtk_line_t, set<vtkIdType*>> map_line_to_adjacent_eids;
public:
        void Clear() {
                triangles.clear();
                points.clear();
                lines.clear();
                border_lines.clear();
                map_pt_to_nid.clear();
                map_nid_to_adjacent_eids.clear();
                map_line_to_adjacent_eids.clear();
        }
};

struct dvtk_midpoint_info_t {
        Point pt;
        vtkIdType n1;
        vtkIdType n2;
};

bool operator<(const dvtk_midpoint_info_t& p1, const dvtk_midpoint_info_t& p2) {
        return p1.pt < p2.pt;
}

class TDcipVtkResourceManager {
        TDcipVtkResourceManager(){}
        vector<vtkIdType*>                eids_cache;
public:
        static TDcipVtkResourceManager &Instance() {
                static TDcipVtkResourceManager S_instance;
                return S_instance;
        }
public:
        void Manage(vtkIdType *resEid) { eids_cache.push_back(resEid); }
        void Release() {
                for (auto item : eids_cache) delete item;
                eids_cache.clear();
        }
};

inline void dvtkDiplayTrianglePolyData(vtkSmartPointer<vtkPolyData> polyData)
{
        cout << "====================================================================" << endl;
        vtkSmartPointer<vtkPoints> points = polyData->GetPoints();
        for (vtkIdType i = 0; i < points->GetNumberOfPoints(); i++)
        {
                double coords[3];
                points->GetPoint(i, coords);

                cout << setw(10) << coords[0] << "\t" << setw(10) << coords[1] << "\t" << setw(10) << coords[2] << endl;
        }
        cout << "--------------------------------------------------------------------" << endl;
        vtkSmartPointer<vtkCellArray> cells = polyData->GetPolys();
        for (vtkIdType i = 0; i < cells->GetNumberOfCells(); i++)
        {
                vtkIdType numPointsInCell;
                const vtkIdType* pointIDsInCell;
                cells->GetCellAtId(i, numPointsInCell, pointIDsInCell);

                assert(3 == numPointsInCell);

                vtkIdType n1 = pointIDsInCell[0];
                vtkIdType n2 = pointIDsInCell[1];
                vtkIdType n3 = pointIDsInCell[2];

                cout << setw(10) << n1 << "\t" << setw(10) << n2 << "\t" << setw(10) << n3 << endl;
        }

        cout << "====================================================================" << endl << endl;
}

inline map<Point, vtkIdType> dvtkGetMapFromPointToNid(vtkSmartPointer<vtkPoints> points)
{
        map<Point, vtkIdType> ret;

        vector<Point> tmp;

        for (vtkIdType nid = 0; nid < points->GetNumberOfPoints(); nid++)
        {
                auto vtk_pt = points->GetPoint(nid);
                Point raw_pt = { vtk_pt[0], vtk_pt[1], vtk_pt[2] };
                ret[raw_pt] = nid;
                tmp.push_back(raw_pt);
        }

        return ret;
}

inline map<vtkIdType, set<vtkIdType>> dvtkGetMapFromNidToAdjustEids(vtkSmartPointer<vtkCellArray> cells)
{
        map<vtkIdType, set<vtkIdType>> ret;

        for (vtkIdType eid = 0; eid < cells->GetNumberOfCells(); ++eid)
        {
                vtkIdType numPointsInCell;
                const vtkIdType* pointIDsInCell;
                cells->GetCellAtId(eid, numPointsInCell, pointIDsInCell);

                assert(3 == numPointsInCell);

                vtkIdType n1 = pointIDsInCell[0];
                vtkIdType n2 = pointIDsInCell[1];
                vtkIdType n3 = pointIDsInCell[2];

                ret[n1].insert(eid);
                ret[n2].insert(eid);
                ret[n3].insert(eid);
        }

        return ret;
}

vtkSmartPointer<vtkPolyData> dvtkGetLines(vtkSmartPointer<vtkPolyData> inputPolyData, bool bOnlyBorder = true)
{
        if (bOnlyBorder)
        {
                // 使用 vtkExtractEdges 提取边界
                vtkSmartPointer<vtkFeatureEdges> featureEdges = vtkSmartPointer<vtkFeatureEdges>::New();
                featureEdges->SetInputData(inputPolyData);
                featureEdges->BoundaryEdgesOn();
                featureEdges->NonManifoldEdgesOff();
                featureEdges->FeatureEdgesOff();
                featureEdges->Update();

                return featureEdges->GetOutput();
        }
        else
        {
                vtkSmartPointer<vtkExtractEdges> extractEdges = vtkSmartPointer<vtkExtractEdges>::New();
                extractEdges->SetInputData(inputPolyData);
                extractEdges->Update();

                return extractEdges->GetOutput();
        }
}

template<typename F>
void TravelRawPoints(const vector<double> &pts, F func)
{
        for (size_t nid_new_pt = 0; nid_new_pt < pts.size() / 3; nid_new_pt++)
        {
                Point pt = { pts[nid_new_pt * 3 + 0], pts[nid_new_pt * 3 + 1] , pts[nid_new_pt * 3 + 2] };
                func(pt);
        }
}

template<typename F>
void TravelVtkTriangle(vtkSmartPointer<vtkPolyData> trianglePolyData, F func)
{
        auto cells = trianglePolyData->GetPolys();
        
        for (vtkIdType index = 0; index < cells->GetNumberOfCells(); index++)
        {
                vtkIdType npts;
                const vtkIdType* pts;
                cells->GetCellAtId(index, npts, pts);
                // 这里npts是当前单元格中点的数量，pts是一个数组，包含了点的索引

                assert(3 == npts);
                
                auto bHit = func(pts[0], pts[1], pts[2], index);
                if (bHit) break;
        }
}

template<typename F>
void TravelVtkLines(vtkSmartPointer<vtkPolyData> linesPolyData, F func)
{
        auto lines = linesPolyData->GetLines();
        auto points = linesPolyData->GetPoints();

        for (vtkIdType beid = 0; beid < lines->GetNumberOfCells(); beid++)
        {
                vtkIdType npts;
                const vtkIdType* pts;
                lines->GetCellAtId(beid, npts, pts);
                // 这里npts是当前单元格中点的数量，pts是一个数组，包含了点的索引

                assert(2 == npts);
                double p[3];
                points->GetPoint(pts[0], p);
                Point pt_start = { p[0], p[1], p[2] };

                points->GetPoint(pts[1], p);
                Point pt_end = { p[0], p[1], p[2] };

                auto bHit = func(pt_start, pt_end);
                if (bHit) break;
        }
}

template<typename F>
void TravelRawPointOfLines(const vector<Point> &raw_pts, const set<dvtk_line_t> &lines, F func)
{
        for (auto line : lines)
        {
                auto pt1 = raw_pts[line.n1];
                auto pt2 = raw_pts[line.n2];

                auto bHit = func(pt1, pt2, line.n1, line.n2);
                if (bHit) break;
        }
}

template<typename F>
void TravelRawLines(const set<dvtk_line_t> &lines, F func)
{
        for (auto line : lines)
        {
                auto bHit = func(line.n1, line.n2);
                if (bHit) break;
        }
}

template<typename F>
void TravelVtkPoints(vtkSmartPointer<vtkPolyData> polyData, F func)
{
        auto points = polyData->GetPoints();

        for (auto nid = 0; nid < points->GetNumberOfPoints(); ++nid)
        {
                double p[3];
                points->GetPoint(nid, p);

                auto bHit = func(p, nid);
                if (bHit)break;
        }
}

template<typename F>
void TravelVtkLinesMatchPoint(vtkSmartPointer<vtkPolyData> linesPolyData, const Point &pt, F func)
{
        TravelVtkLines(linesPolyData, [&](auto a, auto b) {
                if (isPointOnSegment(pt, a, b)) {
                        func(pt, a, b);
                        return true;
                }

                return false;
        });
}

template<typename F>
void TravelRawLinesMatchPoint(const vector<Point> &raw_pts, const set<dvtk_line_t> &lines, const Point &pt, F func)
{
        TravelRawLines(lines, [&](auto n1, auto n2) {
                auto a = raw_pts[n1];
                auto b = raw_pts[n2];

                if (isPointOnSegment(pt, a, b)) {
                        func(pt, a, b, n1, n2);
                        return true;
                }

                return false;
        });
}

inline vtkSmartPointer<vtkPolyData> generateVtkPolyDataFromRawContext(dvtk_raw_triangle_context_t &context)
{
        vtkSmartPointer<vtkPoints> points_ret = vtkSmartPointer<vtkPoints>::New();

        for (auto pt : context.points)
        {
                points_ret->InsertNextPoint(pt.x, pt.y, pt.z);
        }
        
        vtkSmartPointer<vtkCellArray> cells_ret = vtkSmartPointer<vtkCellArray>::New();

        for (auto tri_ex : context.triangles)
        {
                vtkIdType triangle[3] = { tri_ex.n1, tri_ex.n2, tri_ex.n3 };
                cells_ret->InsertNextCell(3, triangle);
        }

        vtkSmartPointer<vtkPolyData> polyDataRet = vtkSmartPointer<vtkPolyData>::New();
        polyDataRet->SetPoints(points_ret);
        polyDataRet->SetPolys(cells_ret);

        return polyDataRet;
}

inline void generateRawContextFromVtkPolyData(vtkSmartPointer<vtkPolyData> polyData, dvtk_raw_triangle_context_t &ret, 
        double &side_max, 
        double &side_min,
        double &side_suggest)
{
        //dvtk_raw_triangle_context_t ret;
        ret.Clear();
        side_max = -1e10;
        side_min = 1e10;

        double total_area = 0.0;

        TravelVtkPoints(polyData, [&](auto p, auto index) {
                ret.points.push_back({ p[0], p[1], p[2] }); 
                ret.map_pt_to_nid[{ p[0], p[1], p[2] }] = index;

                return false;
        });

        set<dvtk_line_t> inner_lines;

        auto distancePoints = [](const Point& p1, const Point& p2) {
                double dx = p2.x - p1.x;
                double dy = p2.y - p1.y;
                double dz = p2.z - p1.z;

                return std::sqrt(dx * dx + dy * dy + dz * dz);
        };

        auto storeLine = [&](auto n1, auto n2)
        {
                if (ret.lines.find({ n1, n2 }) == ret.lines.end())
                {
                        ret.lines.insert({ n1, n2 });
                        
                        /*double side_len = distance_between_tow_point(ret.points[n1].x,
                                ret.points[n1].y,
                                ret.points[n1].z,
                                ret.points[n2].x,
                                ret.points[n2].y,
                                ret.points[n2].z);*/

                        double side_len = distancePoints(ret.points[n1], ret.points[n2]);

                        if (side_max < side_len) side_max = side_len;
                        if (side_min > side_len) side_min = side_len;
                }
                else
                {
                        inner_lines.insert({ n1, n2 });
                }
        };

        TravelVtkTriangle(polyData, [&](auto n1, auto n2, auto n3, auto index) {
                dvtk_triangle_ex_t tri(n1, n2, n3, new vtkIdType);
                TDcipVtkResourceManager::Instance().Manage(tri.ptr_eid);

                ret.triangles.push_back(tri); 

                total_area += triangleArea(ret.points[n1], ret.points[n2], ret.points[n3]);
                
                storeLine(n1, n2);
                storeLine(n2, n3);
                storeLine(n1, n3);

                dvtk_triangle_ex_t &last_tri = *ret.triangles.rbegin();
                *last_tri.ptr_eid = ret.triangles.size() - 1;

                ret.map_nid_to_adjacent_eids[n1].insert(last_tri.ptr_eid);
                ret.map_nid_to_adjacent_eids[n2].insert(last_tri.ptr_eid);
                ret.map_nid_to_adjacent_eids[n3].insert(last_tri.ptr_eid);

                ret.map_line_to_adjacent_eids[{n1, n2}].insert(last_tri.ptr_eid);
                ret.map_line_to_adjacent_eids[{n2, n3}].insert(last_tri.ptr_eid);
                ret.map_line_to_adjacent_eids[{n1, n3}].insert(last_tri.ptr_eid);

                return false;
        });

        set_difference(ret.lines.begin(), ret.lines.end(), inner_lines.begin(), inner_lines.end(), inserter(ret.border_lines, ret.border_lines.end()));

        side_suggest = sqrt(total_area / 300) * 1.519271;
}

// 计算向量的模
double vectorMagnitude(double v[3]) {
        return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

// 计算两个向量的点积
double dotProduct(double v1[3], double v2[3]) {
        return v1[0] * v2[0] + v1[1] * v2[1] + v1[2] * v2[2];
}

// 计算两个向量的夹角（以弧度为单位）
double angleBetweenVectors(double v1[3], double v2[3]) {
        double dotProd = dotProduct(v1, v2);
        double magV1 = vectorMagnitude(v1);
        double magV2 = vectorMagnitude(v2);
        return std::acos(dotProd / (magV1 * magV2));
}

// 计算三角形顶点内角
void calculateVtkTriangleAngles(vtkPolyData* polydata, vtkIdType id0, vtkIdType id1, vtkIdType id2, double &angle0, double &angle1, double &angle2) {
        vtkPoints* points = polydata->GetPoints();
        double p0[3], p1[3], p2[3];
        points->GetPoint(id0, p0);
        points->GetPoint(id1, p1);
        points->GetPoint(id2, p2);

        double v1[3] = { p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2] };
        double v2[3] = { p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2] };
        double v3[3] = { p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2] };
        double _v1[3] = { -v1[0], -v1[1], -v1[2] };
        double _v2[3] = { -v2[0], -v2[1], -v2[2] };
        double _v3[3] = { -v3[0], -v3[1], -v3[2] };

        angle0 = angleBetweenVectors(v1, v2);
        angle1 = angleBetweenVectors(_v1, v3);
        angle2 = angleBetweenVectors(_v2, _v3);

        angle0 = angle0 * 180.0 / 3.1415926;
        angle1 = angle1 * 180.0 / 3.1415926;
        angle2 = angle2 * 180.0 / 3.1415926;
}

// 计算三角形顶点内角
void calculateRawTriangleAngles(dvtk_raw_triangle_context_t &context, vtkIdType id0, vtkIdType id1, vtkIdType id2, double &angle0, double &angle1, double &angle2) {
        
        double p0[3] = { context.points[id0].x, context.points[id0].y, context.points[id0].z };
        double p1[3] = { context.points[id1].x, context.points[id1].y, context.points[id1].z };
        double p2[3] = { context.points[id2].x, context.points[id2].y, context.points[id2].z };
        
        double v1[3] = { p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2] };
        double v2[3] = { p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2] };
        double v3[3] = { p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2] };
        double _v1[3] = { -v1[0], -v1[1], -v1[2] };
        double _v2[3] = { -v2[0], -v2[1], -v2[2] };
        double _v3[3] = { -v3[0], -v3[1], -v3[2] };

        angle0 = angleBetweenVectors(v1, v2);
        angle1 = angleBetweenVectors(_v1, v3);
        angle2 = angleBetweenVectors(_v2, _v3);

        angle0 = angle0 * 180.0 / 3.1415926;
        angle1 = angle1 * 180.0 / 3.1415926;
        angle2 = angle2 * 180.0 / 3.1415926;
}

inline vector<dvtk_midpoint_info_t> generateMidPointInfoByRawPoint(dvtk_raw_triangle_context_t &context, const vector<double> &raw_pts, bool bOnlyBorder = false)
{
        vector<dvtk_midpoint_info_t> ret;
        TravelRawPoints(raw_pts, [&](auto pt) {
                TravelRawLinesMatchPoint(context.points, bOnlyBorder ? context.border_lines : context.lines, pt, [&](auto p, auto a, auto b, auto n1, auto n2) {
                        ret.push_back({ p, n1, n2 });
                });
        });

        return ret;
}

inline void insertPointsOnEdgeIntoRawContextInner(dvtk_raw_triangle_context_t &context, 
        const vector<dvtk_midpoint_info_t> &new_pts, 
        vector<dvtk_midpoint_info_t> &remain_pts,
        double min_side, 
        bool bOnlyBorder = true) //一条边上一次只插入一个点
{
        auto distancePoints = [](const Point& p1, const Point& p2) {
                double dx = p2.x - p1.x;
                double dy = p2.y - p1.y;
                double dz = p2.z - p1.z;

                return std::sqrt(dx * dx + dy * dy + dz * dz);
        };

        auto travelAdjustEid = [&](vtkIdType n1, vtkIdType n2, auto func)
        {
                struct ad_elem_info_t {
                        vtkIdType an1;
                        vtkIdType an2;
                        vtkIdType an3;
                        vtkIdType n3;
                        vtkIdType *ptr_ad_elem_id;
                };

                set<vtkIdType*> ad_elem_1_set = context.map_nid_to_adjacent_eids[n1];
                set<vtkIdType*> ad_elem_2_set = context.map_nid_to_adjacent_eids[n2];

                set<vtkIdType*> ad_elem_inter;
                set_intersection(ad_elem_1_set.begin(), ad_elem_1_set.end(), ad_elem_2_set.begin(), ad_elem_2_set.end(), inserter(ad_elem_inter, ad_elem_inter.end()));

                ad_elem_info_t aei_info[2];

                auto idx = 0;
                for (auto ptr_ad_elem_id : ad_elem_inter)
                {
                        auto ad_elem_id = *ptr_ad_elem_id;
                        auto &tri = context.triangles[ad_elem_id];

                        vtkIdType ad_n1 = tri.n1;
                        vtkIdType ad_n2 = tri.n2;
                        vtkIdType ad_n3 = tri.n3;

                        set<vtkIdType> s1 = { n1, n2 };
                        set<vtkIdType> s2 = { ad_n1, ad_n2, ad_n3 };

                        set<vtkIdType> res;
                        set_difference(s2.begin(), s2.end(), s1.begin(), s1.end(), inserter(res, res.end()));

                        vtkIdType n3 = *res.begin();

                        aei_info[idx] = { ad_n1, ad_n2, ad_n3, n3, ptr_ad_elem_id };

                        idx++;
                }

                func(aei_info, idx);
        };

        set<vtkIdType*> set_remove_eids_ptr;
        vector<dvtk_triangle_t> vec_append_elements;

        auto getRawPointById = [&](vtkIdType nid)
        {
                return context.points[nid];
        };

        auto travelMidPoints = [&](const vector<dvtk_midpoint_info_t> &new_pts, auto func)
        {
                for (auto midpt : new_pts)
                {
                        bool bHit = func(midpt.pt, midpt.n1, midpt.n2, midpt);
                        if (bHit) break;
                }
        };

        travelMidPoints(new_pts, [&](auto pt, auto n1, auto n2, auto midpt) {
                travelAdjustEid(n1, n2, [&](auto info, auto len) {
                        auto bRemain = false;
                        for (auto i = 0; i < len; ++i)
                        {
                                if (set_remove_eids_ptr.find(info[i].ptr_ad_elem_id) != set_remove_eids_ptr.end())
                                {
                                        bRemain = true;
                                        break;
                                }
                        }

                        if (bRemain)
                        {
                                remain_pts.push_back(midpt);

                                return;
                        }

                        //if (len == 2)
                        //{
                        //        int n3_1 = info[0].n3;
                        //        int n3_2 = info[1].n3;

                        //        double a1_1, a2_1, a3_1, a1_2, a2_2, a3_2;

                        //        calculateRawTriangleAngles(context, n1, n2, n3_1, a1_1, a2_1, a3_1);
                        //        calculateRawTriangleAngles(context, n1, n2, n3_2, a1_2, a2_2, a3_2);

                        //        if (distancePoints(pt, getRawPointById(n3_1)) < min_side ||
                        //                distancePoints(pt, getRawPointById(n3_2)) < min_side)
                        //        {
                        //                if ((a1_1 + a1_2 < 180.0) && (a2_1 + a2_2 < 180.0))
                        //                {
                        //                        set_remove_eids_ptr.insert(info[0].ptr_ad_elem_id);
                        //                        set_remove_eids_ptr.insert(info[1].ptr_ad_elem_id);

                        //                        // Warning: 没有处理法线一致性
                        //                        vec_append_elements.push_back({ n1, n3_1, n3_2 });
                        //                        vec_append_elements.push_back({ n2, n3_1, n3_2 });

                        //                        return;
                        //                }
                        //        }
                        //}

                        context.points.push_back(pt);
                        vtkIdType n = context.points.size() - 1;
                        context.map_pt_to_nid[pt] = n;

                        for (auto i = 0; i < len; ++i)
                        {
                                int n3 = info[i].n3;
                                int an1 = info[i].an1;
                                int an2 = info[i].an2;
                                int an3 = info[i].an3;

                                set_remove_eids_ptr.insert(info[i].ptr_ad_elem_id);
                                vec_append_elements.push_back({ n1, n, n3 });
                                vec_append_elements.push_back({ n, n2, n3 });
                        }
                });

                return false;
        });

        //update context
        set<vtkIdType> set_remove_eids;
        for (auto ptr_remove_eid : set_remove_eids_ptr)
        {
                auto remove_eid = *ptr_remove_eid;
                set_remove_eids.insert(remove_eid);

                int n1 = context.triangles[remove_eid].n1;
                int n2 = context.triangles[remove_eid].n2;
                int n3 = context.triangles[remove_eid].n3;

                auto iter1 = context.map_nid_to_adjacent_eids[n1].find(ptr_remove_eid);
                if (iter1 != context.map_nid_to_adjacent_eids[n1].end()) context.map_nid_to_adjacent_eids[n1].erase(iter1);

                auto iter2 = context.map_nid_to_adjacent_eids[n2].find(ptr_remove_eid);
                if (iter2 != context.map_nid_to_adjacent_eids[n2].end()) context.map_nid_to_adjacent_eids[n2].erase(iter2);

                auto iter3 = context.map_nid_to_adjacent_eids[n3].find(ptr_remove_eid);
                if (iter3 != context.map_nid_to_adjacent_eids[n3].end()) context.map_nid_to_adjacent_eids[n3].erase(iter3);

                auto &s1_ad_ptr_ad_eids = context.map_line_to_adjacent_eids[{n1, n2}];
                auto &s2_ad_ptr_ad_eids = context.map_line_to_adjacent_eids[{n2, n3}];
                auto &s3_ad_ptr_ad_eids = context.map_line_to_adjacent_eids[{n1, n3}];

                auto siter1 = s1_ad_ptr_ad_eids.find(ptr_remove_eid);
                if (siter1 != s1_ad_ptr_ad_eids.end()) s1_ad_ptr_ad_eids.erase(siter1);

                auto siter2 = s2_ad_ptr_ad_eids.find(ptr_remove_eid);
                if (siter2 != s2_ad_ptr_ad_eids.end()) s2_ad_ptr_ad_eids.erase(siter2);

                auto siter3 = s3_ad_ptr_ad_eids.find(ptr_remove_eid);
                if (siter3 != s3_ad_ptr_ad_eids.end()) s3_ad_ptr_ad_eids.erase(siter3);

                if (s1_ad_ptr_ad_eids.size() == 0)
                {
                        context.lines.erase(context.lines.find({ n1, n2 }));
                        context.map_line_to_adjacent_eids.erase(context.map_line_to_adjacent_eids.find({n1, n2}));
                }

                if (s2_ad_ptr_ad_eids.size() == 0)
                {
                        context.lines.erase(context.lines.find({ n2, n3 }));
                        context.map_line_to_adjacent_eids.erase(context.map_line_to_adjacent_eids.find({ n2, n3 }));
                }

                if (s3_ad_ptr_ad_eids.size() == 0)
                {
                        context.lines.erase(context.lines.find({ n1, n3 }));
                        context.map_line_to_adjacent_eids.erase(context.map_line_to_adjacent_eids.find({ n1, n3 }));
                }
        }

        for (auto iter = set_remove_eids.rbegin(); iter != set_remove_eids.rend(); ++iter)
        {
                auto remove_eid = *iter;
                context.triangles.erase(context.triangles.begin() + remove_eid);
        }

        for (auto &tri : vec_append_elements)
        {
                dvtk_triangle_ex_t tri_ex(tri.n1, tri.n2, tri.n3, new vtkIdType);
                TDcipVtkResourceManager::Instance().Manage(tri_ex.ptr_eid);

                context.triangles.push_back(tri_ex);

                context.lines.insert({ tri.n1, tri.n2 });
                context.lines.insert({ tri.n2, tri.n3 });
                context.lines.insert({ tri.n1, tri.n3 });

                dvtk_triangle_ex_t &last_tri = *context.triangles.rbegin();

                context.map_nid_to_adjacent_eids[tri.n1].insert(last_tri.ptr_eid);
                context.map_nid_to_adjacent_eids[tri.n2].insert(last_tri.ptr_eid);
                context.map_nid_to_adjacent_eids[tri.n3].insert(last_tri.ptr_eid);

                context.map_line_to_adjacent_eids[{tri.n1, tri.n2}].insert(last_tri.ptr_eid);
                context.map_line_to_adjacent_eids[{tri.n2, tri.n3}].insert(last_tri.ptr_eid);
                context.map_line_to_adjacent_eids[{tri.n1, tri.n3}].insert(last_tri.ptr_eid);
        }

        vtkIdType eid = 0;
        for (auto &tri_ex : context.triangles)
        {
                *tri_ex.ptr_eid = eid++;
        }

        context.border_lines.clear();
        TravelRawLines(context.lines, [&](auto n1, auto n2) {
                if (context.map_line_to_adjacent_eids[{n1, n2}].size() == 1)context.border_lines.insert({ n1, n2 }); 
                return false;
        });
}

inline void insertPointsOnEdgeIntoRawContext(dvtk_raw_triangle_context_t &context, 
        vector<dvtk_midpoint_info_t> new_pts, 
        double min_side, 
        bool bOnlyBorder = false)
{
        vector<dvtk_midpoint_info_t> remain_pts;

        bool debug_break = false;

        do
        {
                insertPointsOnEdgeIntoRawContextInner(context, new_pts, remain_pts, min_side, bOnlyBorder);
                if (remain_pts.size() == 0 || debug_break) break;
                new_pts = remain_pts;
                remain_pts.clear();
        } while (true);
}

inline multimap<double, dvtk_midpoint_info_t> dvtkExtractMidPointFromLineRawData(const vector<Point> &raw_pts, const set<dvtk_line_t> &raw_lines, double ref_dist = -1.0)
{
        auto distancePoints = [](const Point& p1, const Point& p2) {
                double dx = p2.x - p1.x;
                double dy = p2.y - p1.y;
                double dz = p2.z - p1.z;

                return std::sqrt(dx * dx + dy * dy + dz * dz);
        };

        auto midPoint = [](const Point& pt1, const Point& pt2) {
                return Point{ (pt1.x + pt2.x) / 2.0, (pt1.y + pt2.y) / 2.0, (pt1.z + pt2.z) / 2.0 };
        };

        multimap<double, dvtk_midpoint_info_t> ret;
        TravelRawPointOfLines(raw_pts,raw_lines, [&](auto a, auto b, auto n1, auto n2) {
                double dist = distancePoints(a, b);
                Point mid_pt = midPoint(a, b);

                //ret[dist] = mid_pt;
                if (ref_dist < dist)
                {
                        ret.insert({ dist, {mid_pt, n1, n2} });
                }

                return false;
        });

        return ret;
}

inline vector<dvtk_midpoint_info_t> extractMidPointFromPolyDataByMinSide(const dvtk_raw_triangle_context_t &context, double min_side, bool bExcludeBorder = false)
{
        auto edge_midpoint_map = dvtkExtractMidPointFromLineRawData(context.points, context.lines, min_side);

        set<dvtk_midpoint_info_t> border_midpoint_set;
        if (bExcludeBorder)
        {
                auto border_midpoint_map = dvtkExtractMidPointFromLineRawData(context.points, context.lines, min_side);
                transform(border_midpoint_map.begin(), border_midpoint_map.end(), inserter(border_midpoint_set, border_midpoint_set.end()), [&](auto item) {return item.second;});
        }

        auto checkKeepMidPoint = [&](const auto &pt)
        {
                return border_midpoint_set.find(pt) == border_midpoint_set.end();
        };

        vector<dvtk_midpoint_info_t> ret;
        ret.reserve(edge_midpoint_map.size() * 3);
        
        for_each(edge_midpoint_map.rbegin(), edge_midpoint_map.rend(), [&](auto item) {
                if (!checkKeepMidPoint(item.second)) return;

                ret.push_back(item.second);
        });

        return ret;
}

inline vector<dvtk_midpoint_info_t> extractMidPointFromPolyData(const dvtk_raw_triangle_context_t &context,  bool bExcludeBorder = false)
{
        return extractMidPointFromPolyDataByMinSide(context, -1, bExcludeBorder);
}

inline vtkSmartPointer<vtkPolyData> refineVtkTrianglePolyDataByMidPointRule(vtkSmartPointer<vtkPolyData> polyData, double TOL = -1)
{
        bool bBreak = false;

        dvtk_raw_triangle_context_t context;
        double side_max = 0, side_min = 0, side_suggest = 0;
        generateRawContextFromVtkPolyData(polyData, context, side_max, side_min, side_suggest);

        if (TOL == -1) TOL = side_min;
        if (TOL < side_suggest) TOL = side_suggest;
        if (TOL < side_max / 8) TOL = side_max / 10;

        int iter_num = log2(side_max / TOL) + 1;

        do
        {
                auto new_pts = extractMidPointFromPolyDataByMinSide(context, TOL, false);

                if (new_pts.size() == 0 || bBreak)break;

                insertPointsOnEdgeIntoRawContext(context, new_pts, TOL);

                iter_num--;
                if (iter_num == 0)break;
        } while (true);

        return generateVtkPolyDataFromRawContext(context);
}

#endif // !0E24175DE83D488BA65C643254851B43
