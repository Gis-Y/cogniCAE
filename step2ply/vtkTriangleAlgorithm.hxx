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

#define OUTPUT_TIME

#ifdef OUTPUT_TIME
map<string, double> g_time_map;
inline void outputTimeInfo()
{
        cout << endl;
        double total_time = 0.0;
        for (auto item : g_time_map) total_time += item.second;
        for (auto item : g_time_map) cout << item.first << "\t-\t" << item.second << "ms\t" << round(item.second * 100. / total_time * 1000) / 1000 << "%" << endl;
        cout << "-------------------------------------------------------------------" << endl;
        cout << "Total Time is " << round(total_time * 100) / 100 << "ms" << endl;
}
inline void outputTimeInfoItem(const string &msg, clock_t &start_time)
{
        clock_t end_time = clock();
        g_time_map[msg] += (end_time - start_time);

        start_time = end_time;
}
#else
inline void outputTimeInfo() {}
inline void outputTimeInfoItem(const string &msg, clock_t &start_time) {}
#endif // OUTPUT_TIME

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
        bool flag_removed;
        dvtk_triangle_ex_t(vtkIdType vn1, vtkIdType vn2, vtkIdType vn3, vtkIdType *vptr_eid) : dvtk_triangle_t(vn1, vn2, vn3), flag_removed(false){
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

struct dvtk_line_ex_t : public dvtk_line_t {
        vtkIdType *ptr_ad_eid1;
        vtkIdType *ptr_ad_eid2;
public:
        dvtk_line_ex_t(vtkIdType vn1, vtkIdType vn2) : dvtk_line_t(vn1, vn2), ptr_ad_eid1(NULL), ptr_ad_eid2(NULL){}
};

struct dvtk_raw_triangle_context_t {
        vector<dvtk_triangle_ex_t>           triangles;
        vector<Point>                        points;
        vector<Point>                        normals;
        set<dvtk_line_ex_t>                  lines;
        set<dvtk_line_ex_t>                  border_lines;
        set<dvtk_line_ex_t>                  inner_lines;
        //map<Point, vtkIdType>              map_pt_to_nid;
        //map<vtkIdType, set<vtkIdType*>>    map_nid_to_adjacent_eids;
        //map<dvtk_line_t, set<vtkIdType*>>  map_line_to_adjacent_eids;
public:
        void Clear() {
                triangles.clear();
                points.clear();
                lines.clear();
                border_lines.clear();
                //map_pt_to_nid.clear();
                //map_nid_to_adjacent_eids.clear();
                //map_line_to_adjacent_eids.clear();
        }
public:
        enum flag_t{
                BORDER_LINE = 0x01,
                INNER_LINE  = 0x02,
                ELEMENT_ID  = 0x04
        };
        void Clean(int flag)
        {
                if (flag&ELEMENT_ID)
                {
                        vtkIdType eid = 0;
                        for (auto &tri_ex : triangles)
                        {
                                *tri_ex.ptr_eid = eid++;
                        }
                }
                
                if (flag&BORDER_LINE || flag & INNER_LINE)
                {
                        border_lines.clear();
                        for_each(lines.begin(), lines.end(), [&](auto line) {
                                auto n1 = line.n1;
                                auto n2 = line.n2;

                                //if (map_line_to_adjacent_eids[{n1, n2}].size() == 1)border_lines.insert({ n1, n2 });
                                auto iter_s1 = lines.find({ n1, n2 });
                                auto &s1 = const_cast<dvtk_line_ex_t&>(*iter_s1);

                                int ad_elem_size = 0;
                                if (s1.ptr_ad_eid1) ad_elem_size++;
                                if (s1.ptr_ad_eid2) ad_elem_size++;
                                
                                if (ad_elem_size == 1)border_lines.insert(*iter_s1);
                        });
                }

                if (flag&INNER_LINE)
                {
                        inner_lines.clear();
                        set_difference(lines.begin(), lines.end(), border_lines.begin(), border_lines.end(), inserter(inner_lines, inner_lines.end()));
                }
        }
};

struct dvtk_midpoint_info_t {
        Point pt;
        vtkIdType n1;
        vtkIdType n2;
        bool recursion;
public:
        dvtk_midpoint_info_t(const Point &vpt, vtkIdType vn1, vtkIdType vn2, bool vrecursion = true) :
                n1(vn1), n2(vn2), pt(vpt), recursion(vrecursion)
        {
                //nothing.
        }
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
                // ʹ�� vtkExtractEdges ��ȡ�߽�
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
                // ����npts�ǵ�ǰ��Ԫ���е��������pts��һ�����飬�����˵������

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
                // ����npts�ǵ�ǰ��Ԫ���е��������pts��һ�����飬�����˵������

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
void TravelRawPointOfLines(const vector<Point> &raw_pts, const set<dvtk_line_ex_t> &lines, F func)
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
void TravelRawLines(const set<dvtk_line_ex_t> &lines, F func)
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
void TravelVtkNormals(vtkSmartPointer<vtkPolyData> polyData, F func)
{
        vtkSmartPointer<vtkDataArray> normals = polyData->GetPointData()->GetNormals();

        if (!normals) return;

        for (auto nid = 0; nid < normals->GetNumberOfTuples(); ++nid)
        {
                double nor[3];
                normals->GetTuple(nid, nor);

                auto bHit = func(nor, nid);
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
void TravelRawLinesMatchPoint(const vector<Point> &raw_pts, const set<dvtk_line_ex_t> &lines, const Point &pt, F func)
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
                if (tri_ex.flag_removed) continue;
                vtkIdType triangle[3] = { tri_ex.n1, tri_ex.n2, tri_ex.n3 };
                cells_ret->InsertNextCell(3, triangle);
        }

        vtkSmartPointer<vtkPolyData> polyDataRet = vtkSmartPointer<vtkPolyData>::New();
        polyDataRet->SetPoints(points_ret);
        polyDataRet->SetPolys(cells_ret);

        if (context.normals.size())
        {
                vtkSmartPointer<vtkDoubleArray> vtkNormals = vtkSmartPointer<vtkDoubleArray>::New();
                vtkNormals->SetNumberOfComponents(3);
                vtkNormals->SetName("Normals");

                auto idx = 0;
                for (auto nor : context.normals)
                {
                        vtkNormals->InsertTuple3(idx++, nor.x, nor.y, nor.z);
                }

                polyDataRet->GetPointData()->SetNormals(vtkNormals);
        }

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
                //ret.map_pt_to_nid[{ p[0], p[1], p[2] }] = index;

                return false;
        });

        TravelVtkNormals(polyData, [&](auto nor, auto index) {
                ret.normals.push_back({ nor[0], nor[1], nor[2] });

                return false;
        });

        auto inner_lines = ret.inner_lines;

        auto distancePoints = [](const Point& p1, const Point& p2) {
                double dx = p2.x - p1.x;
                double dy = p2.y - p1.y;
                double dz = p2.z - p1.z;

                return std::sqrt(dx * dx + dy * dy + dz * dz);
        };

        auto storeLine = [&](auto n1, auto n2)
        {
                auto iter = ret.lines.find({ n1, n2 });
                if (iter == ret.lines.end())
                {
                        ret.lines.insert({ n1, n2 });
                        
                        double side_len = distancePoints(ret.points[n1], ret.points[n2]);

                        if (side_max < side_len) side_max = side_len;
                        if (side_min > side_len) side_min = side_len;
                }
                //else
                //{
                //        inner_lines.insert(*iter/*{ n1, n2 }*/);
                //}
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

                //ret.map_nid_to_adjacent_eids[n1].insert(last_tri.ptr_eid);
                //ret.map_nid_to_adjacent_eids[n2].insert(last_tri.ptr_eid);
                //ret.map_nid_to_adjacent_eids[n3].insert(last_tri.ptr_eid);

                auto iter_s1 = ret.lines.find({ n1, n2 });
                auto iter_s2 = ret.lines.find({ n2, n3 });
                auto iter_s3 = ret.lines.find({ n1, n3 });

                auto &s1 = const_cast<dvtk_line_ex_t&>(*iter_s1);
                auto &s2 = const_cast<dvtk_line_ex_t&>(*iter_s2);
                auto &s3 = const_cast<dvtk_line_ex_t&>(*iter_s3);

                if (s1.ptr_ad_eid1 == NULL) s1.ptr_ad_eid1 = last_tri.ptr_eid; else s1.ptr_ad_eid2 = last_tri.ptr_eid;
                if (s2.ptr_ad_eid1 == NULL) s2.ptr_ad_eid1 = last_tri.ptr_eid; else s2.ptr_ad_eid2 = last_tri.ptr_eid;
                if (s3.ptr_ad_eid1 == NULL) s3.ptr_ad_eid1 = last_tri.ptr_eid; else s3.ptr_ad_eid2 = last_tri.ptr_eid;

                /*ret.map_line_to_adjacent_eids[{n1, n2}].insert(last_tri.ptr_eid);
                ret.map_line_to_adjacent_eids[{n2, n3}].insert(last_tri.ptr_eid);
                ret.map_line_to_adjacent_eids[{n1, n3}].insert(last_tri.ptr_eid);*/

                return false;
        });

        //set_difference(ret.lines.begin(), ret.lines.end(), inner_lines.begin(), inner_lines.end(), inserter(ret.border_lines, ret.border_lines.end()));
        ret.Clean(ret.BORDER_LINE|ret.INNER_LINE);

        side_suggest = sqrt(total_area / 300) * 1.519271;
}

// ����������ģ
double vectorMagnitude(double v[3]) {
        return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

// �������������ĵ��
double dotProduct(double v1[3], double v2[3]) {
        return v1[0] * v2[0] + v1[1] * v2[1] + v1[2] * v2[2];
}

// �������������ļнǣ��Ի���Ϊ��λ��
double angleBetweenVectors(double v1[3], double v2[3]) {
        double dotProd = dotProduct(v1, v2);
        double magV1 = vectorMagnitude(v1);
        double magV2 = vectorMagnitude(v2);
        return std::acos(dotProd / (magV1 * magV2));
}

// ���������ζ����ڽ�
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

// ���������ζ����ڽ�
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

//inline vector<dvtk_midpoint_info_t> generateMidPointInfoByRawPoint(dvtk_raw_triangle_context_t &context, const vector<double> &raw_pts, bool bOnlyBorder = false)
//{
//        vector<dvtk_midpoint_info_t> ret;
//        TravelRawPoints(raw_pts, [&](auto pt) {
//                TravelRawLinesMatchPoint(context.points, bOnlyBorder ? context.border_lines : context.lines, pt, [&](auto p, auto a, auto b, auto n1, auto n2) {
//                        ret.push_back({ p, n1, n2 });
//                });
//        });
//
//        return ret;
//}

inline void insertPointsOnEdgeIntoRawContext(dvtk_raw_triangle_context_t &context, 
        multimap<double, dvtk_midpoint_info_t> &new_pts,
        double TOL/*min_side*/, 
        bool bOnlyBorder = true) 
{
        if (new_pts.size() == 0) return;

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
                        vtkIdType n1;
                        vtkIdType n2;
                        vtkIdType n3;
                        vtkIdType *ptr_ad_elem_id;
                };

                //const set<vtkIdType*> &ad_elem_inter = context.map_line_to_adjacent_eids[{n1, n2}];

                if (context.lines.find({ n1, n2 }) == context.lines.end()) {
                         return;
                }
                const dvtk_line_ex_t &line = *context.lines.find({n1, n2});

                vtkIdType *ad_elem_inter[] = {line.ptr_ad_eid1, line.ptr_ad_eid2};

                ad_elem_info_t aei_info[2];

                auto idx = 0;
                for (auto ptr_ad_elem_id : ad_elem_inter)
                {
                        if (ptr_ad_elem_id == NULL) continue;
                        auto ad_elem_id = *ptr_ad_elem_id;
                        auto &tri = context.triangles[ad_elem_id];

                        vtkIdType ad_n1 = tri.n1;
                        vtkIdType ad_n2 = tri.n2;
                        vtkIdType ad_n3 = tri.n3;

                        bool bRevert = false;
                        if (n1 == ad_n1 && n2 == ad_n3) bRevert = true;
                        if (n1 == ad_n3 && n2 == ad_n2) bRevert = true;
                        if (n1 == ad_n2 && n2 == ad_n1) bRevert = true;

                        if (bRevert) { 
                                auto tmp = n1; n1 = n2; n2 = tmp; 
                        }
                        
                        vtkIdType n3 = -1;
                        if (n1 == ad_n1) { if (n2 == ad_n2) n3 = ad_n3; else n3 = ad_n2; }
                        if (n1 == ad_n2) { if (n2 == ad_n1) n3 = ad_n3; else n3 = ad_n1; }
                        if (n1 == ad_n3) { if (n2 == ad_n1) n3 = ad_n2; else n3 = ad_n1; }

                        /*double angle1 = 0, angle2 = 0, angle3 = 0;
                        calculateRawTriangleAngles(context, n1, n2, n3, angle1, angle2, angle3);

                        if (angle1 < 2.0) continue;
                        if (angle2 < 2.0) continue;
                        if (angle3 < 2.0) continue;*/
                        
                        aei_info[idx] = { ad_n1, ad_n2, ad_n3, n1, n2, n3, ptr_ad_elem_id };

                        idx++;
                }

                if(idx != 0)func(aei_info, idx);
        };

        auto getRawPointById = [&](vtkIdType nid)
        {
                return context.points[nid];
        };

        auto travelMidPoints = [&](const auto &new_pts, auto func)
        {
                for (auto iter = new_pts.rbegin(); iter != new_pts.rend(); ++iter)
                {
                        auto &midpt = iter->second;
                        func(midpt.pt, midpt.n1, midpt.n2, iter->first, midpt.recursion);
                }
        };

        set<vtkIdType> set_remove_eids;

        auto removeElementFromContext = [&](vtkIdType *ptr_remove_eid)
        {
                auto remove_eid = *ptr_remove_eid;
                //set_remove_eids.insert(remove_eid);

                context.triangles[remove_eid].flag_removed = true;

                int n1 = context.triangles[remove_eid].n1;
                int n2 = context.triangles[remove_eid].n2;
                int n3 = context.triangles[remove_eid].n3;

                //auto iter1 = context.map_nid_to_adjacent_eids[n1].find(ptr_remove_eid);
                //if (iter1 != context.map_nid_to_adjacent_eids[n1].end()) context.map_nid_to_adjacent_eids[n1].erase(iter1);

                //auto iter2 = context.map_nid_to_adjacent_eids[n2].find(ptr_remove_eid);
                //if (iter2 != context.map_nid_to_adjacent_eids[n2].end()) context.map_nid_to_adjacent_eids[n2].erase(iter2);

                //auto iter3 = context.map_nid_to_adjacent_eids[n3].find(ptr_remove_eid);
                //if (iter3 != context.map_nid_to_adjacent_eids[n3].end()) context.map_nid_to_adjacent_eids[n3].erase(iter3);

                auto iter_s1 = context.lines.find({ n1, n2 });
                auto iter_s2 = context.lines.find({ n2, n3 });
                auto iter_s3 = context.lines.find({ n1, n3 });

                auto &s1 = const_cast<dvtk_line_ex_t&>(*iter_s1);
                auto &s2 = const_cast<dvtk_line_ex_t&>(*iter_s2);
                auto &s3 = const_cast<dvtk_line_ex_t&>(*iter_s3);

                if (s1.ptr_ad_eid1 == ptr_remove_eid) s1.ptr_ad_eid1 = NULL;
                if (s1.ptr_ad_eid2 == ptr_remove_eid) s1.ptr_ad_eid2 = NULL;

                if (s2.ptr_ad_eid1 == ptr_remove_eid) s2.ptr_ad_eid1 = NULL;
                if (s2.ptr_ad_eid2 == ptr_remove_eid) s2.ptr_ad_eid2 = NULL;

                if (s3.ptr_ad_eid1 == ptr_remove_eid) s3.ptr_ad_eid1 = NULL;
                if (s3.ptr_ad_eid2 == ptr_remove_eid) s3.ptr_ad_eid2 = NULL;

                if (s1.ptr_ad_eid1 == NULL && s1.ptr_ad_eid2 == NULL) context.lines.erase(iter_s1);
                if (s2.ptr_ad_eid1 == NULL && s2.ptr_ad_eid2 == NULL) context.lines.erase(iter_s2);
                if (s3.ptr_ad_eid1 == NULL && s3.ptr_ad_eid2 == NULL) context.lines.erase(iter_s3);

               /* auto &s1_ad_ptr_ad_eids = context.map_line_to_adjacent_eids[{n1, n2}];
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
                        context.map_line_to_adjacent_eids.erase(context.map_line_to_adjacent_eids.find({ n1, n2 }));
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
                }*/
        };

        auto insertTriangleToContext = [&](const dvtk_triangle_t &triangle)
        {
                dvtk_triangle_ex_t tri_ex(triangle.n1, triangle.n2, triangle.n3, new vtkIdType);
                TDcipVtkResourceManager::Instance().Manage(tri_ex.ptr_eid);

                context.triangles.push_back(tri_ex);

                context.lines.insert({ triangle.n1, triangle.n2 });
                context.lines.insert({ triangle.n2, triangle.n3 });
                context.lines.insert({ triangle.n1, triangle.n3 });

                dvtk_triangle_ex_t &last_tri = *context.triangles.rbegin();
                *last_tri.ptr_eid = context.triangles.size() - 1;

                //context.map_nid_to_adjacent_eids[triangle.n1].insert(last_tri.ptr_eid);
                //context.map_nid_to_adjacent_eids[triangle.n2].insert(last_tri.ptr_eid);
                //context.map_nid_to_adjacent_eids[triangle.n3].insert(last_tri.ptr_eid);

                auto iter_s1 = context.lines.find({ triangle.n1, triangle.n2 });
                auto iter_s2 = context.lines.find({ triangle.n2, triangle.n3 });
                auto iter_s3 = context.lines.find({ triangle.n1, triangle.n3 });

                auto &s1 = const_cast<dvtk_line_ex_t&>(*iter_s1);
                auto &s2 = const_cast<dvtk_line_ex_t&>(*iter_s2);
                auto &s3 = const_cast<dvtk_line_ex_t&>(*iter_s3);

                if (s1.ptr_ad_eid1 == NULL) s1.ptr_ad_eid1 = last_tri.ptr_eid; else s1.ptr_ad_eid2 = last_tri.ptr_eid;
                if (s2.ptr_ad_eid1 == NULL) s2.ptr_ad_eid1 = last_tri.ptr_eid; else s2.ptr_ad_eid2 = last_tri.ptr_eid;
                if (s3.ptr_ad_eid1 == NULL) s3.ptr_ad_eid1 = last_tri.ptr_eid; else s3.ptr_ad_eid2 = last_tri.ptr_eid;

                //context.map_line_to_adjacent_eids[{triangle.n1, triangle.n2}].insert(last_tri.ptr_eid);
                //context.map_line_to_adjacent_eids[{triangle.n2, triangle.n3}].insert(last_tri.ptr_eid);
                //context.map_line_to_adjacent_eids[{triangle.n1, triangle.n3}].insert(last_tri.ptr_eid);
        };

        auto insertPointToContext = [&](const Point &pt)
        {
                context.points.push_back(pt);
                vtkIdType n = context.points.size() - 1;
                //context.map_pt_to_nid[pt] = n;

                return n;
        };

        auto insertNormalToContext = [&](const Point &pt)
        {
                context.normals.push_back(pt);
                vtkIdType n = context.normals.size() - 1;
                //context.map_pt_to_nid[pt] = n;

                return n;
        };

        auto cleanContext = [&]()
        {
                for_each(set_remove_eids.rbegin(), set_remove_eids.rend(), [&](auto eid) {
                        context.triangles.erase(context.triangles.begin() + eid);
                });
 
                context.Clean(/*context.BORDER_LINE|*/context.ELEMENT_ID/*|context.INNER_LINE*/);
        };

        auto midPoint = [](const Point& pt1, const Point& pt2) {
                return Point{ (pt1.x + pt2.x) / 2.0, (pt1.y + pt2.y) / 2.0, (pt1.z + pt2.z) / 2.0 };
        };

        auto normalize = [](const Point &nor)
        {
                double r = nor.x * nor.x + nor.y * nor.y + nor.z * nor.z;
                return Point{ nor.x / r, nor.y / r, nor.z / r };
        };

        travelMidPoints(new_pts, [&](auto pt, auto n1, auto n2, auto side_len, auto recursion) {
                travelAdjustEid(n1, n2, [&](auto info, auto size) {
                        int n = insertPointToContext(pt);

                        auto nn1 = info[0].n1;
                        auto nn2 = info[0].n2;

                        if (context.normals.size())
                        {
                                auto nor = midPoint(context.normals[nn1], context.normals[nn2]);
                                nor = normalize(nor);

                                insertNormalToContext(nor);
                        }

                        clock_t start_time = clock();
                        auto outputTime = [&](auto msg) { return;  outputTimeInfoItem(msg, start_time); };

                        removeElementFromContext(info[0].ptr_ad_elem_id);
                        insertTriangleToContext({ nn1, n, info[0].n3 });
                        insertTriangleToContext({ n, nn2, info[0].n3 });

                        outputTime("stage1 is ");

                        double semi_side_len = side_len / 2.0;

                        if (TOL < semi_side_len && recursion)
                        {
                                auto &pt1 = context.points[nn1];
                                auto &pt2 = context.points[nn2];

                                Point pt_one_forth = midPoint(pt1, pt);
                                
                                new_pts.insert({ semi_side_len, {pt_one_forth, nn1, n, true} });

                                Point pt_tree_forth = midPoint(pt, pt2);
                                new_pts.insert({ semi_side_len, {pt_tree_forth, n, nn2, true} });
                        }

                        outputTime("stage1.5 is ");

                        auto new_side_len = distancePoints(pt, context.points[info[0].n3]);
                        if (TOL < new_side_len && recursion)
                        {
                                auto semi_pt = midPoint(pt, context.points[info[0].n3]);
                                new_pts.insert({ new_side_len, {semi_pt, n, info[0].n3, true} });
                        }

                        outputTime("stage2 is ");

                        if (size == 1) return;

                        nn1 = info[1].n1;
                        nn2 = info[1].n2;

                        removeElementFromContext(info[1].ptr_ad_elem_id);
                        insertTriangleToContext({ nn1, n, info[1].n3 });
                        insertTriangleToContext({ n, nn2, info[1].n3 });

                        outputTime("stage3 is ");

                        new_side_len = distancePoints(pt, context.points[info[1].n3]);
                        if (TOL < new_side_len && recursion)
                        {
                                auto semi_pt = midPoint(pt, context.points[info[1].n3]);
                                new_pts.insert({ new_side_len, {semi_pt, n, info[1].n3, true} });
                        }

                        outputTime("stage4 is ");
                });
        });

        //cleanContext();
}

inline void dvtkExtractMidPointFromLineRawData(multimap<double, dvtk_midpoint_info_t> &ret, 
        const vector<Point> &raw_pts, 
        const set<dvtk_line_ex_t> &raw_lines, 
        double ref_dist = -1.0)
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

        ret.clear();
        TravelRawPointOfLines(raw_pts,raw_lines, [&](auto a, auto b, auto n1, auto n2) {
                double dist = distancePoints(a, b);
                Point mid_pt = midPoint(a, b);

                if (ref_dist < dist)
                {
                        ret.insert({ dist, {mid_pt, n1, n2, true} });
                }

                return false;
        });
}

inline void extractMidPointFromPolyDataByMinSide(multimap<double, dvtk_midpoint_info_t> &ret, 
        const dvtk_raw_triangle_context_t &context, 
        double min_side, 
        bool bExcludeBorder = false)
{
        auto &lines = bExcludeBorder ? context.inner_lines : context.lines;
        dvtkExtractMidPointFromLineRawData(ret, context.points, lines, min_side);
}

inline void extractBorderPointFromPolyData(multimap<double, dvtk_midpoint_info_t> &ret,
        const dvtk_raw_triangle_context_t &context,
        const dcip_border_info_t &border_info)
{
        auto distancePoints = [](const Point& p1, const Point& p2) {
                double dx = p2.x - p1.x;
                double dy = p2.y - p1.y;
                double dz = p2.z - p1.z;

                return std::sqrt(dx * dx + dy * dy + dz * dz);
        };

        TravelRawLines(context.border_lines, [&](auto n1, auto n2) {
                const auto &a = context.points[n1];
                const auto &b = context.points[n2];

                double side_len = distancePoints(a, b);

                auto xmin = min(a.x, b.x);
                auto xmax = max(a.x, b.x);

                auto xbegin = border_info.x_index.lower_bound(xmin);
                auto xend   = border_info.x_index.upper_bound(xmax);

                set<int> x_bids;
                transform(xbegin, xend, inserter(x_bids, x_bids.end()), [&](auto item) {
                        return item.second;
                });
                
                auto ymin = min(a.y, b.y);
                auto ymax = max(a.y, b.y);

                auto ybegin = border_info.y_index.lower_bound(ymin);
                auto yend   = border_info.y_index.upper_bound(ymax);

                set<int> y_bids;
                transform(ybegin, yend, inserter(y_bids, y_bids.end()), [&](auto item) {
                        return item.second;
                });
                
                auto zmin = min(a.z, b.z);
                auto zmax = max(a.z, b.z);

                auto zbegin = border_info.z_index.lower_bound(zmin);
                auto zend   = border_info.z_index.upper_bound(zmax);

                set<int> z_bids;
                transform(zbegin, zend, inserter(z_bids, z_bids.end()), [&](auto item) {
                        return item.second;
                });

                set<int> tmp;
                set_intersection(x_bids.begin(), x_bids.end(), y_bids.begin(), y_bids.end(), inserter(tmp, tmp.end()));

                set<int> target_bids;
                set_intersection(tmp.begin(), tmp.end(), z_bids.begin(), z_bids.end(), inserter(target_bids, target_bids.end()));

                for (auto bid : target_bids)
                {
                        const auto &pt = border_info.pts[bid];

                        if (isPointOnSegment(pt, a, b, false))
                        {
                                ret.insert({ side_len, {pt, n1, n2, false} });
                        }
                }
                
                return false;
        });
}

inline void extractMidPointFromPolyData(multimap<double, dvtk_midpoint_info_t> &ret,
        const dvtk_raw_triangle_context_t &context,  
        bool bExcludeBorder = false)
{
        return extractMidPointFromPolyDataByMinSide(ret, context, -1, bExcludeBorder);
}

inline vtkSmartPointer<vtkPolyData> refineVtkTrianglePolyDataByMidPointRule(vtkSmartPointer<vtkPolyData> polyData, /*dcip_border_info_t &border_info, */double TOL = -1)
{
#ifdef OUTPUT_TIME
        clock_t start_time = clock(); auto outputTime = [&](auto msg) { outputTimeInfoItem(msg, start_time); };
#else
        auto outputTime = [](auto msg) { /*nothing*/ };
#endif // OUTPUT_TIME

        
        bool bBreak = false;

        dvtk_raw_triangle_context_t context;
        double side_max = 0, side_min = 0, side_suggest = 0;
        generateRawContextFromVtkPolyData(polyData, context, side_max, side_min, side_suggest);
        outputTime("generateRawContextFromVtkPolyData");

        if (TOL == -1)
        {
                TOL = side_min;
                if (TOL < side_suggest)  TOL = side_suggest;
                if (TOL < side_max / 6)  TOL = side_max / 6;
                if (TOL > side_min * 50 && context.triangles.size() < 300) TOL = side_suggest;
        }

        char *szSTEP2PLY_SCALE = getenv("STEP2PLY_SCALE");

        double dStep2PlyScale = 1.0;

        if (szSTEP2PLY_SCALE != NULL)
        {
            stringstream sstr(szSTEP2PLY_SCALE);
            sstr >> dStep2PlyScale;
        }

        //cout << "dStep2PlyScale = " << dStep2PlyScale << endl;

        TOL /= dStep2PlyScale;

        static bool bOutput = false;

        if (!bOutput)
        {
            bOutput = true;
            cout << "TOL = " << TOL << endl;
        }
        
        multimap<double, dvtk_midpoint_info_t> new_pts;
        //extractBorderPointFromPolyData(new_pts, context, border_info);
        extractMidPointFromPolyDataByMinSide(new_pts, context, TOL, false);
        outputTime("extractMidPointFromPolyDataByMinSide");

        insertPointsOnEdgeIntoRawContext(context, new_pts, TOL);
        outputTime("insertPointsOnEdgeIntoRawContext");

        auto ret = generateVtkPolyDataFromRawContext(context);
        outputTime("generateVtkPolyDataFromRawContext");

        //cout << "--------------------------------------------------------------------------" << endl;

        TDcipVtkResourceManager::Instance().Release();

        return ret;
}

#endif // !0E24175DE83D488BA65C643254851B43
