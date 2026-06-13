#ifndef SHEETFLATTENPROCESS_H
#define SHEETFLATTENPROCESS_H

#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <GCPnts_QuasiUniformDeflection.hxx>
#include <GProp_GProps.hxx>
#include <BRepGProp.hxx>
#include <GeomLProp_SLProps.hxx>
#include <ProjLib.hxx>
#include <IntAna2d_AnaIntersection.hxx>
#include<TopExp.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <Quantity_Color.hxx>
#include <XCAFDoc_ColorType.hxx>
#include <XCAFDoc_ColorTool.hxx>
#include <BRep_Builder.hxx>
#include <GeomAPI_ExtremaCurveCurve.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <TopoDS_Shape.hxx>
#include <GeomAPI_PointsToBSpline.hxx>
#include <Geom_Circle.hxx>
#include <gp_Circ.hxx>
#include<GeomAPI_IntCS.hxx>
#include<gp_Dir.hxx>
#include<Geom_BSplineCurve.hxx>
#include <GeomLib.hxx>
#include <math_Gauss.hxx>
#include <ElCLib.hxx>
#include<Geom_Geometry.hxx>
#include <GeomAPI_ProjectPointOnCurve.hxx>
#include <TopTools_MapOfShape.hxx>
#include <Standard_Failure.hxx>


#include <Geom_Line.hxx>
#include <Geom_Circle.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <GeomAbs_CurveType.hxx>

#include <BRep_Tool.hxx>
#include <Geom_Curve.hxx>
#include <Geom_BSplineCurve.hxx>
#include <TColgp_Array1OfPnt.hxx>
#include <gp_Pnt.hxx>
#include <stdexcept>

#include <GeomConvert.hxx>
#include <GeomConvert_ApproxCurve.hxx>


#include "SheetFlattenEdgeData.h"
#include"UniversalOtherSizeCalculate.h"
#include"SheetFlattenFitting.h"

#include <algorithm>
#include <iostream>
#include <sstream>
#include <iomanip>
#include <limits>
#include <cmath>
#include <vector>
#include<map>
#include<set>
#include<unordered_set>
#include <queue> 

using namespace std;

enum Side { LEFT = 1, RIGHT = -1, ON_LINE = 0 };

struct moveData {
	int adjEdgeDataIndex;
	double distance = -1.;
	gp_Vec moveVec;
};

struct FaceLayoutRef {
	size_t groupIndex = 0;
	size_t edgeIndex = 0;
};

struct FaceLayoutItem {
	TopoDS_Face face;
	vector<FaceLayoutRef> refs;
	double minX = 0.0;
	double minY = 0.0;
	double maxX = 0.0;
	double maxY = 0.0;
	bool hasBounds = false;
};

struct FaceLayoutSegment {
	gp_Pnt p1;
	gp_Pnt p2;
	size_t faceIndex = 0;
};


class SheetFlattenProcess
{
public:
	SheetFlattenProcess();
	~SheetFlattenProcess();

private:
	//根据向量移动线段
	TopoDS_Edge translateEdge(const TopoDS_Edge& edge, const gp_Trsf& translation);

	//处理折弯
	void processBending();

	//添加要处理包角的边，调整图形排布
	void addWrapAngleAndLayout();

	// 最终排版避让：不同面的可见线段不应互相穿越
	void avoidCrossingBetweenFaces();

	//旋转边以对齐
	void rotateEdgeToAlign(SheetFlattenEdgeData* baseEdgeData, SheetFlattenEdgeData* tarEdgeData, vector<SheetFlattenEdgeData>& targetGroup);

	// 调整边的排布，使其对齐并优化位置
	bool adjustEdgePositions(vector<SheetFlattenEdgeData>& baseGroup, vector<SheetFlattenEdgeData>& tarGroup);

	//处理面上线段的关系（相交或不相交）
	void processSameFaceEdgeRelation();

	//判断线段是否重叠
	bool isOverlap(const TopoDS_Edge& edge1, const TopoDS_Edge& edge2);

	//找到线段的另一端
	gp_Pnt findOtherPoint(const TopoDS_Edge& theEdge, const gp_Pnt& thePoint);

	//找到一条线的所有交线
	void findAllIntersectingEdges();

	//计算出两条线段的中间线
	//暂时没用
	TopoDS_Edge midleLine(const TopoDS_Edge& edge1, const TopoDS_Edge& edge2);


	void FindEdgesOnBothSides(vector<SheetFlattenEdgeData>& edges, SheetFlattenEdgeData& baseEdge,
		std::vector<TopoDS_Edge>& leftEdges, std::vector<TopoDS_Edge>& rightEdges, std::vector<TopoDS_Edge>& colines, std::vector<TopoDS_Edge>& otherlines);
	void findEdgesOnRightAndColineSide(vector<SheetFlattenEdgeData>& edges, SheetFlattenEdgeData& baseEdge,
		std::vector<TopoDS_Edge>& rightEdges, std::vector<TopoDS_Edge>& colines, int side);

	//找到共线的边
	void findCollinearEdges(vector<SheetFlattenEdgeData>& edges, SheetFlattenEdgeData& baseEdge,
		std::vector<TopoDS_Edge>& colines, int side);


	//计算两面夹角
	bool CalculateAngleBetweenFaces(const vector<TopoDS_Face>& face, double& angle);
	bool CalculateAngleBetweenFaces(const TopoDS_Face& theBaseFace, const TopoDS_Face& theTarFace, double& angle);


	//移动边
	void moveEdges(vector<SheetFlattenEdgeData>& edges, SheetFlattenEdgeData& edge);
	void moveHemEdge(vector<SheetFlattenEdgeData>& edges, SheetFlattenEdgeData& edge);

	//处理重叠线
	//已经用不上了
	void processOverlap();

	//通过交点找交边
	TopoDS_Edge findAdjEdge(const TopoDS_Edge& baseEdge, const vector<TopoDS_Edge>& interEdges, const gp_Pnt& basePoint);

	//移动折弯线
	void moveBendingEdge(const vector<TopoDS_Edge>& theMoveEdge, const gp_Trsf& translation, const gp_Trsf& theTranslation_slot, vector<SheetFlattenEdgeData>& edges);

	//移动线条
	void moveOtherEdge(const vector<TopoDS_Edge>& theMoveEdge, const gp_Trsf& translation, bool theMove);

	//判断线段有没有相交并获取到相应的点坐标
	bool SegmentsOverlap(const TopoDS_Edge& edge1, const TopoDS_Edge& edge2, TopoDS_Edge& newEdge1, TopoDS_Edge& newEdge2,
		gp_Pnt& newPoint1, gp_Pnt& newPoint2, gp_Pnt& startPoint1, gp_Pnt& startPoint2, gp_Vec& directionVec1, gp_Vec& directionVec2);

	//向量误差处理
	void processFlotInVec(gp_Vec& normalVec);


	//计算移动方向
	gp_Vec CalMoveVector(const gp_Pnt& p1, const gp_Pnt& p2, const gp_Pnt& p);
	//根据线段、点、距离，计算平移矩阵
	void calTranslateOriention(const TopoDS_Edge& theEdge, const gp_Pnt& thePoint, gp_Trsf& theTranslation, const double theDistance);
	//计算平移矩阵
	void calTranslate(const double distance, gp_Trsf& translation, const double& angle);

	//根据面计算边的平移向量
	bool calculateEdgeVec(SheetFlattenEdgeData& theEdge, const TopoDS_Face& theFace, gp_Vec& theVec);

	//判断一个点在一条线的哪一侧
	int GetPointPositionRelativeToEdge(const gp_Pnt& baseStart, const gp_Pnt& baseEnd, const gp_Pnt& point, const double tolerance);

	//移动后判断新的线段关系
	void findAllReationNewEdge();

	//暂时没有，有了新方法延长直线到交点
	bool TrimEdgesAtIntersection1(TopoDS_Edge& theEdge1, TopoDS_Edge& theEdge2, gp_Pnt& theIntersection);//无用可以注释
	bool TrimEdgesAtIntersection(TopoDS_Edge& theEdge1, TopoDS_Edge& theEdge2, gp_Pnt& theIntersection);//无用可以注释

	//求点到直线的垂足
	gp_Pnt GetPerpendicularFootPoint(const gp_Pnt& point, const TopoDS_Edge& edge);


	bool quiryNewEdge_2d(const TopoDS_Edge& baseEdge, TopoDS_Edge& tarEdge);
	bool quiryNewEdge_2d(const TopoDS_Edge& baseEdge, vector<TopoDS_Edge>& tarEdge);

	//根据二维线段找到对应的指针
	bool quiryEdgeData(const TopoDS_Edge& baseEdge, SheetFlattenEdgeData*& data);
	//根据三维线段找到对应的指针
	bool quiry3dEdgeData(const TopoDS_Edge& baseEdge, SheetFlattenEdgeData*& data);


	//改变索引对应的线段
	void changeMapIdex(const TopoDS_Edge& baseEdge, const TopoDS_Edge& tarEdge);

	//处理包角
	void wrapAngle();
	TopoDS_Edge calRetractTranslate(SheetFlattenEdgeData& theEdge, const TopoDS_Face& theFace, const double theDistance, double theAngle);

	//处理折边进尺
	void makeLapelMap();
	void translateLapel(const double theDistance);

	//没用
	void processHem();

	//处理轮廓线
	void processOutline();

	//判断是否有相同的面
	bool isSameFace(const vector<TopoDS_Face>& theLeftFaces, const vector<TopoDS_Face>& theRightFaces);

	//判断两条边是否有相同的端点
	bool AreEdgesSameEndpoints(const TopoDS_Edge& edge1, const TopoDS_Edge& edge2);

	//判断并求出交点
	bool IsEdgesAtIntersection(TopoDS_Edge& edge1, TopoDS_Edge& edge2, gp_Pnt& intersection);//暂时没有用
	bool AreEdgesIntersecting(const TopoDS_Edge& edge1, const TopoDS_Edge& edge2, gp_Pnt& intersectionPoint);
	bool AreEdgesIntersecting(const TopoDS_Edge& edge1, const TopoDS_Edge& edge2, const double tolerance);

	bool AreEdgesIntersectingAndEndPoint(const TopoDS_Edge& edge1, const TopoDS_Edge& edge2, const gp_Pnt& intersectionPoint);


	//格式转换
	void ToInfo_DXF(const TopoDS_Edge& edge, const int& edgeType, const string& layer, const double rotateAngle);
	// 曲线实体导出失败时才退回 LINE 采样链
	void AddCurveAsPolyline(const TopoDS_Edge& edge, const string& layer);
	bool AddCurveAsSpline(const TopoDS_Edge& edge, const string& layer);


	//找到一条线对应的面，判断这个面的所有边界线在基准线的哪一侧
	int findSameFaceEdgeSide(SheetFlattenEdgeData& baseEdge, const SheetFlattenEdgeData& tarEdge);
	bool areSameSide(SheetFlattenEdgeData& baseEdge, vector<SheetFlattenEdgeData>& tarEdge);


	void findNewEdge(const TopoDS_Edge& baseEdge, TopoDS_Edge& tarEdge);
	void findOldEdge(const TopoDS_Edge& baseEdge, TopoDS_Edge& tarEdge);

	//处理重叠的线段，按要求生成新的线段
	void CreateOverlapeEdge(const gp_Pnt& Hem1AndHem1_1Point, const gp_Pnt& Hem2AndHem2_1Point,
		const gp_Pnt& midEdgePoint, double length, TopoDS_Edge& hemNewEdge1, TopoDS_Edge& hemNewEdge2, TopoDS_Edge& line2);

	//找到折弯方向的向量
	void findStandardEdge();

	void openAngle();
	bool ExtractEdgeInfo(const TopoDS_Edge& edge, point_t& startPoint, point_t& endPoint, point_t& centerPoint, Standard_Real& radius,
		Standard_Real& startAngle, Standard_Real& endAngle, const int& edgeType, const double rotateAngle);

	// 为一条折弯边生成虚线条目和文字标注条目
	void AddBendAnnotation(const TopoDS_Edge& edge, const SheetFlattenEdgeData& item);

	// 根据最终几何数据计算所有尺寸标注（总长/总宽/折弯段长/弧半径/弧长）
	// 需在最后一次 check() 后调用，此时 m_line/m_bendLine/m_circleArc 已是最终状态
	void ComputeDimensions();

public:
	void check();
	void generate();
	void setEdgeData(const vector<vector<SheetFlattenEdgeData>>& EdgeData);
	void setOldEdgeIndex(const multimap<TopoDS_Edge, pair<int, int>>& index);
	void set3dEdgeIndex(const multimap<TopoDS_Edge, pair<int, int>>& mapindex);
	void setResultFilePath(const string& path) { m_sResultFilePath = path; }
	//void getRefDir(const TopoDS_Edge& edge);
public:
	TopTools_IndexedMapOfShape faceMap;
	vector<vector<SheetFlattenEdgeData>> m_EdgeData;
	map<int, vector<moveData>> m_adjGroupIndex;
	multimap<TopoDS_Edge, pair<int, int>> m_oldEdgeIndex;
	multimap<TopoDS_Edge, pair<int, int>> m_3dEdgeIndex;
	map<TopoDS_Edge, vector<TopoDS_Face> > m_MapEdgeAdjFaces;

	gp_Dir m_refDir;
	gp_Vec m_baseVec;//移动方向  放
	TopoDS_Edge m_standardEdge;
	bool m_isNegativeBend;
	vector<TopoDS_Edge> m_outlindeEdges;
	std::vector<std::tuple<point_t, point_t, std::string>> m_line;
	std::vector<std::tuple<point_t, double, std::string>> m_circle;
	std::vector< std::tuple< point_t, double, double, double, std::string > > m_circleArc;
	std::vector< std::tuple< point_t, point_t, double, double, double, std::string > > m_ellipse;
	std::vector< std::tuple< int, int, int, int, int, vector<double>, vector<point_t>, std::string > > m_spline;
	// 折弯线（虚线）和折弯角度文字标注，由 check() 填充，generate() 末尾写入 DXF
	std::vector<BendLineEntry> m_bendLine;
	std::vector<TextEntry>     m_text;
	// 尺寸标注，由 ComputeDimensions() 填充
	std::vector<DimLinearEntry> m_dimLinear;
	std::vector<DimRadialEntry> m_dimRadial;
	bool m_bSolt = false;
	string m_sResultFilePath;

	double  m_ratio;
	point_t m_PointM;
	vector<double> m_knots;             // 节点数组
	vector<point_t> m_controlPoints;     // 控制点数组
	int m_flags;
	int m_degree;
	int m_nKnots;
	int m_nControl;
	int m_nFit;
};

SheetFlattenProcess::SheetFlattenProcess()
{
}

SheetFlattenProcess::~SheetFlattenProcess()
{
}
// 结构体存储椭圆参数
struct EllipseParams {
	gp_Pnt center;   // 椭圆中心点
	gp_Vec majorAxis; // 主轴终点向量
	double ratio;    // 轴比（短轴 / 长轴）
	double startAngle; // 起始角（弧度）
	double endAngle;   // 终止角（弧度）
	double a;
	double b;
};
EllipseParams FitEllipseFromPoints(const std::vector<gp_Pnt>& points);


// 圆弧拟合结构体
struct CircleParams {
	gp_Pnt center;     // 圆心
	double radius;     // 半径
	double startAngle; // 起始角
	double endAngle;   // 终止角
};

void addShapes(BRep_Builder& builder, TopoDS_Compound& compound)
{
	// 结束递归的空函数（什么都不做）
}

template<typename First, typename... Rest>
void addShapes(BRep_Builder& builder, TopoDS_Compound& compound, const First& first, const Rest&... rest)
{
	builder.Add(compound, first);
	addShapes(builder, compound, rest...);
}

template<typename... Shapes>
void checkShape(const Shapes&... shapes)
{
	TopoDS_Compound aCompound;
	BRep_Builder aBuilder;
	aBuilder.MakeCompound(aCompound);

	// 调用上面的递归添加函数
	addShapes(aBuilder, aCompound, shapes...);

#ifdef SHEETFLATTEN_DEBUG_EXPORT
	FlattenFace::BuildDocStd(aCompound);
#endif
}

TopoDS_Edge MakeEllipseArc1(const EllipseParams& p)
{
	// 1) 构造椭圆坐标系 Axis2：
	//    原点在 p.center，法线沿 +Z，X 方向沿长轴方向
	gp_Pnt center = p.center;
	gp_Dir normal(0, 0, 1);
	// majorAxis 是 gp_Vec，从 center 指向长轴终点
	gp_Dir xDir(p.majorAxis);
	gp_Ax2 axis2(center, normal, xDir);

	// 2) 用坐标系和 a,b 构造 Geom_Ellipse
	Handle(Geom_Ellipse) geomEllipse =
		new Geom_Ellipse(axis2, p.a, p.b);

	// 3) 生成弧：参数范围 [startAngle, endAngle]
	TopoDS_Edge edge =
		BRepBuilderAPI_MakeEdge(geomEllipse, p.startAngle, p.endAngle);

	return edge;
}



// 最小二乘法拟合圆
CircleParams FitCircleFromPoints(const std::vector<gp_Pnt>& points) {
	using namespace Eigen;

	int N = points.size();
	if (N < 3) throw std::runtime_error("至少需要 3 个点进行圆拟合");

	double sumX = 0, sumY = 0, sumX2 = 0, sumY2 = 0, sumXY = 0;
	double sumX3 = 0, sumY3 = 0, sumX1Y2 = 0, sumX2Y1 = 0;

	// 计算矩阵的各项元素
	for (const auto& p : points) {
		double x = p.X(), y = p.Y();
		double x2 = x * x, y2 = y * y;

		sumX += x;
		sumY += y;
		sumX2 += x2;
		sumY2 += y2;
		sumXY += x * y;
		sumX3 += x * x2;
		sumY3 += y * y2;
		sumX1Y2 += x * y2;
		sumX2Y1 += x2 * y;
	}

	Matrix3d A;
	Vector3d b;

	A << sumX2, sumXY, sumX,
		sumXY, sumY2, sumY,
		sumX, sumY, N;

	b << -(sumX3 + sumX1Y2),
		-(sumX2Y1 + sumY3),
		-(sumX2 + sumY2);

	// 求解方程 Ax = b
	Vector3d X = A.colPivHouseholderQr().solve(b);
	double a = X(0), b_ = X(1), c = X(2);

	// 计算圆心 & 半径
	double cx = -a / 2;
	double cy = -b_ / 2;
	double radius = sqrt(cx * cx + cy * cy - c);

	gp_Pnt center(cx, cy, 0);

	// 计算起始角 & 终止角
	double startAngle = atan2(points.front().Y() - cy, points.front().X() - cx);
	double endAngle = atan2(points.back().Y() - cy, points.back().X() - cx);

	return { center, radius, startAngle, endAngle };
}




void SheetFlattenProcess::changeMapIdex(const TopoDS_Edge& oldEdge, const TopoDS_Edge& newEdge)
{
	auto it = m_oldEdgeIndex.find(oldEdge); // 找到键为 2 的元素
	if (it != m_oldEdgeIndex.end()) {
		//m_oldEdgeIndex[newEdge] = it->second; // 插入新键值对，值保持不变
		m_oldEdgeIndex.erase(it);       // 删除旧键值对
	}
}

//计算折弯距离
double BendingSizeCalculate(const double angle, const double SheetThickness)
{
	double Result = 0;
	if (angle > 180)
	{
		std::map<double, double> NegativeBendingChangerules = {
			{0.5, 0}, {0.6, 0.3}, {0.8, 0.5}, {1, 0.8}, {1.2, 1}, {1.5, 1}, {2, 5},
			{2.5, 2.0}, {3, 2.5}, {4, 3.0}, {5, 4.0}, {6, 5.0}, {8, 6.5}, {10, 8.0}, {12, 9.5}
		};
		double ThisCaseBendingSize_90 = 0;
		auto it = NegativeBendingChangerules.find(SheetThickness);
		if (it != NegativeBendingChangerules.end())
		{
			ThisCaseBendingSize_90 = it->second;
		}
		else
		{
			ThisCaseBendingSize_90 = 0;
		}

		double K1Temp = class_OtherSizeCalculate.PositiveK1(ThisCaseBendingSize_90, angle);
		Result = class_OtherSizeCalculate.NnegativeK2(SheetThickness, angle, K1Temp);
	}
	else if (angle <= 180)
	{

		std::map<double, double> PositiveBendingChangerules = {
			{0.5, 0}, {0.6, 0.3}, {0.8, 0.5}, {1, 0.8}, {1.2, 1}, {1.5, 1}, {2, 5},
			{2.5, 2.0}, {3, 2.5}, {4, 3.0}, {5, 4.0}, {6, 5.0}, {8, 6.5}, {10, 8.0}, {12, 9.5}
		};
		double ThisCaseBendingSize_90 = 0;

		auto it = PositiveBendingChangerules.find(SheetThickness);
		if (it != PositiveBendingChangerules.end())
		{
			ThisCaseBendingSize_90 = it->second;
		}
		else
		{
			ThisCaseBendingSize_90 = 0;
		}

		Result = class_OtherSizeCalculate.PositiveK1(ThisCaseBendingSize_90, angle);
	}

	return std::abs(Result);
}


double SolttingSizeCalculate(const double angle, const double sheetThinkness)
{
	double Result = 0;
	if (angle > 180)
	{
		Result = 0;
	}
	else if (angle <= 180)
	{

		if (sheetThinkness < 1.2)
		{

			std::map<double, double> PositiveBendingChangerules = {
				{0.5, 0}, {0.6, 0.3}, {0.8, 0.5}, {1, 0.8}, {1.2, 1}, {1.5, 1}, {2, 5},
				{2.5, 2.0}, {3, 2.5}, {4, 3.0}, {5, 4.0}, {6, 5.0}, {8, 6.5}, {10, 8.0}, {12, 9.5}
			};
			double ThisCaseBendingSize_90 = 0;

			auto it = PositiveBendingChangerules.find(sheetThinkness);
			if (it != PositiveBendingChangerules.end())
			{
				ThisCaseBendingSize_90 = it->second;
			}
			else
			{
				ThisCaseBendingSize_90 = 0;
			}

			Result = std::abs(std::round(ThisCaseBendingSize_90 * (1 / std::tan(angle / 2 * M_PI / 180)) * 10) / 10);
		}
		else
		{
			Result = std::abs(std::round(1 * (1 / std::tan(angle / 2 * M_PI / 180)) * 10) / 10);
		}
	}
	return Result;
}

bool AreEdgesParallel(const TopoDS_Edge& edge1, const TopoDS_Edge& edge2, double tolerance = Precision::Confusion()) {
	// 获取两条边的几何曲线
	Standard_Real f1, l1, f2, l2;
	Handle(Geom_Curve) curve1 = BRep_Tool::Curve(edge1, f1, l1);
	Handle(Geom_Curve) curve2 = BRep_Tool::Curve(edge2, f2, l2);

	if (curve1.IsNull() || curve2.IsNull()) {
		// 如果任何一条边没有几何曲线，返回 false
		return false;
	}

	// 计算两条边的方向向量
	gp_Vec dir1, dir2;
	gp_Pnt p1_start, p1_end, p2_start, p2_end;

	curve1->D0(f1, p1_start);
	curve1->D0(l1, p1_end);
	dir1 = gp_Vec(p1_start, p1_end);

	curve2->D0(f2, p2_start);
	curve2->D0(l2, p2_end);
	dir2 = gp_Vec(p2_start, p2_end);

	// 归一化方向向量
	if (dir1.Magnitude() < tolerance || dir2.Magnitude() < tolerance) {
		// 如果某条边的长度接近于零，认为不平行
		return false;
	}

	dir1.Normalize();
	dir2.Normalize();

	// 检查向量是否平行（点积的绝对值接近1）
	double dotProduct = Abs(dir1.Dot(dir2));
	return Abs(dotProduct - 1.0) < tolerance;
}
// 判断两条线段是否近乎平行
bool areEdgesNearlyParallel(const TopoDS_Edge& edge1, const TopoDS_Edge& edge2, double angleThresholdDegrees) {
	// 提取边的端点
	Standard_Real f1, l1, f2, l2;
	Handle(Geom_Curve) curve1 = BRep_Tool::Curve(edge1, f1, l1);
	Handle(Geom_Curve) curve2 = BRep_Tool::Curve(edge2, f2, l2);

	if (curve1.IsNull() || curve2.IsNull()) {
		std::cerr << "无法提取曲线，检查输入的边是否有效。" << std::endl;
		return false;
	}

	// 获取两条边的起点和终点
	gp_Pnt p1Start, p1End, p2Start, p2End;
	curve1->D0(f1, p1Start);
	curve1->D0(l1, p1End);
	curve2->D0(f2, p2Start);
	curve2->D0(l2, p2End);

	// 计算方向向量
	gp_Vec vec1(p1Start, p1End);
	gp_Vec vec2(p2Start, p2End);

	// 检查向量长度是否有效
	if (vec1.Magnitude() < 1e-7 || vec2.Magnitude() < 1e-7) {
		return false;
	}

	// 计算点积和余弦值
	Standard_Real dotProduct = vec1.Dot(vec2);
	Standard_Real cosTheta = dotProduct / (vec1.Magnitude() * vec2.Magnitude());

	// 余弦的绝对值接近1表示近乎平行（夹角接近0或180度）
	double cosThreshold = std::cos(angleThresholdDegrees * (M_PI / 180.0));

	bool data = std::abs(cosTheta) >= cosThreshold;
	return std::abs(cosTheta) >= cosThreshold;
}


void mergeEdges(const TopoDS_Edge& edge1, const TopoDS_Edge& edge2, TopoDS_Edge& newEdge) {
	// 获取两条边的几何曲线
	Standard_Real f1, l1, f2, l2;
	Handle(Geom_Curve) curve1 = BRep_Tool::Curve(edge1, f1, l1);
	Handle(Geom_Curve) curve2 = BRep_Tool::Curve(edge2, f2, l2);

	if (curve1.IsNull() || curve2.IsNull()) {
		// 如果任何一条边没有几何曲线，返回 false
		return;
	}

	// 计算两条边的方向向量
	gp_Pnt start1, end1, start2, end2;
	gp_Pnt p1_start, p1_end, p2_start, p2_end;

	curve1->D0(f1, start1);
	curve1->D0(l1, end1);


	curve2->D0(f2, start2);
	curve2->D0(l2, end2);


	// 找到四个点中距离最远的两个点
	std::vector<gp_Pnt> points = { start1, end1, start2, end2 };

	gp_Pnt newStart = points[0];
	gp_Pnt newEnd = points[0];
	Standard_Real maxDistance = 0.0;

	// 遍历所有点对，找到距离最大的点对
	for (size_t i = 0; i < points.size(); ++i) {
		for (size_t j = i + 1; j < points.size(); ++j) {
			Standard_Real distance = points[i].Distance(points[j]);
			if (distance > maxDistance) {
				maxDistance = distance;
				newStart = points[i];
				newEnd = points[j];
			}
		}
	}

	// 使用最小和最大端点构造新的线段
	newEdge = BRepBuilderAPI_MakeEdge(newStart, newEnd);

}

bool CreateOverlapeEdge1(TopoDS_Edge& edge1, TopoDS_Edge& edge2, gp_Pnt& intersectionPoint)
{
	// 创建求交对象
	Standard_Real baseFirst, baseLast, tarFirst, tarLast;
	Handle(Geom_Curve) curve1 = BRep_Tool::Curve(edge1, baseFirst, baseLast);
	Handle(Geom_Curve) curve2 = BRep_Tool::Curve(edge2, tarFirst, tarLast);

	GeomAPI_ExtremaCurveCurve extrema(curve1, curve2);

	if (extrema.NbExtrema() == 0) {
		return false;
	}

	// 遍历找到最近点对
	for (int i = 1; i <= extrema.NbExtrema(); ++i) {


		try {
			Standard_Real distance = extrema.Distance(i);

			// 检查距离是否在容差范围内
			if (distance < Precision::Confusion()) {
				gp_Pnt interPoint1, interPoint2;
				extrema.Points(i, interPoint1, interPoint2);

				// 记录交点
				//intersectionPoint = interPoint1;
				Standard_Real param1, param2;
				extrema.Parameters(i, param1, param2);

				if (fabs(param1 - baseFirst) > fabs(param1 - baseLast))
				{
					edge1 = BRepBuilderAPI_MakeEdge(interPoint1, intersectionPoint);
					//edge1 = BRepBuilderAPI_MakeEdge(curve1, baseFirst, param1).Edge();
				}
				else
				{
					edge1 = BRepBuilderAPI_MakeEdge(interPoint1, intersectionPoint);
					//edge1 = BRepBuilderAPI_MakeEdge(curve1, baseLast, param1).Edge();
				}


				// 延长直线

				if (fabs(param2 - tarFirst) > fabs(param2 - tarLast))
				{
					edge2 = BRepBuilderAPI_MakeEdge(curve2, tarFirst, param2).Edge();
				}
				else
				{
					edge2 = BRepBuilderAPI_MakeEdge(curve2, tarLast, param2).Edge();
				}

				return true;
			}
		}
		catch (Standard_Failure& err)
		{
			std::cerr << "Error while checking intersection: " << err.GetMessageString() << std::endl;
			return false;
		}
	}

	return false;
}


bool FindIntersectionAndExtend(TopoDS_Edge& edge1, TopoDS_Edge& edge2, const gp_Pnt& intersection1, const gp_Pnt& intersection2, gp_Pnt& intersectionPoint) {
	// 提取几何曲线及其参数范围
	Standard_Real baseFirst, baseLast, tarFirst, tarLast;
	Handle(Geom_Curve) curve1 = BRep_Tool::Curve(edge1, baseFirst, baseLast);
	Handle(Geom_Curve) curve2 = BRep_Tool::Curve(edge2, tarFirst, tarLast);

	if (curve1.IsNull() || curve2.IsNull()) {
		std::cerr << "Error: Input edges have no geometric curve." << std::endl;
		return false;
	}

	// 创建极值计算对象（限定在边的参数范围内）
	GeomAPI_ExtremaCurveCurve extrema(curve1, curve2);

	if (extrema.NbExtrema() == 0) {
		return false;
	}

	// 用于存储交点及其参数
	gp_Pnt p1, p2;
	Standard_Real param1, param2;
	std::vector<gp_Pnt> intersectionPoints;
	std::vector<Standard_Real> params1, params2;
	int minIndex = 0;

	// 遍历所有极值点
	for (int i = 1; i <= extrema.NbExtrema(); ++i) {
		try {
			// 获取交点和参数
			extrema.Points(i, p1, p2);
			extrema.Parameters(i, param1, param2);

			// 检查距离是否在容差范围内
			if (extrema.Distance(i) > 1e-2) continue;

			// 记录交点和参数
			intersectionPoints.push_back(gp_Pnt((p1.XYZ() + p2.XYZ()) / 2));  // 取两点的平均
			params1.push_back(param1);
			params2.push_back(param2);

		}
		catch (Standard_Failure& err) {
			std::cerr << "Error during intersection processing: " << err.GetMessageString() << std::endl;
			return false;
		}
	}

	if (intersectionPoints.empty()) {
		checkShape(edge1, edge2);
		return false;
	}

	// 找到离两条边最近的交点
	gp_Pnt closestIntersection = intersectionPoints[0];
	Standard_Real minDistance = (fabs(params1[0] - baseFirst) < fabs(params1[0] - baseLast) ? fabs(params1[0] - baseFirst) : fabs(params1[0] - baseLast));

	for (size_t i = 1; i < intersectionPoints.size(); ++i) {
		gp_Pnt currentIntersection = intersectionPoints[i];
		Standard_Real currentDistance = (fabs(params1[i] - baseFirst) < fabs(params1[i] - baseLast) ? fabs(params1[i] - baseFirst) : fabs(params1[i] - baseLast));

		if (currentDistance < minDistance) {
			closestIntersection = currentIntersection;
			minDistance = currentDistance;
			minIndex = i;
		}
	}

	intersectionPoint = closestIntersection;

	// 获取交点对应的参数
	Standard_Real param1AtIntersection = params1[minIndex];
	Standard_Real param2AtIntersection = params2[minIndex];

	//---------------- 处理 edge1 -----------------
	Standard_Real newStart1, newEnd1;
	gp_Pnt testPoint;
	if (intersection1.IsEqual(testPoint, 1e-6))
	{
		if (param1AtIntersection <= baseFirst) {
			newStart1 = param1AtIntersection;  // 向左延长
			newEnd1 = baseLast;
		}
		else if (param1AtIntersection >= baseLast) {
			newStart1 = baseFirst;  // 向右延长
			newEnd1 = param1AtIntersection;
		}
		else {
			// 交点在原边内部：截断到交点（保留较长部分）
			if ((param1AtIntersection - baseFirst) > (baseLast - param1AtIntersection)) {
				newStart1 = baseFirst;
				newEnd1 = param1AtIntersection;
			}
			else {
				newStart1 = param1AtIntersection;
				newEnd1 = baseLast;
			}
		}
	}
	else
	{
		GeomAPI_ProjectPointOnCurve projector(intersection1, curve1, baseFirst, baseLast);

		if (projector.NbPoints() == 0) {
			throw std::runtime_error("Point cannot be projected onto the curve.");
		}

		// 取最近的投影点对应的参数
		Standard_Real param = projector.LowerDistanceParameter();
		newStart1 = param1AtIntersection;
		newEnd1 = param;

	}
	// 确保参数递增
	if (newStart1 > newEnd1) std::swap(newStart1, newEnd1);

	// 重建 edge1
	BRepBuilderAPI_MakeEdge edgeMaker1(curve1, newStart1, newEnd1);
	if (!edgeMaker1.IsDone()) {
		std::cerr << "Failed to rebuild edge1." << std::endl;
		return false;
	}
	edge1 = edgeMaker1.Edge();

	//---------------- 处理 edge2 -----------------
	Standard_Real newStart2, newEnd2;
	if (intersection2.IsEqual(testPoint, 1e-6))
	{
		if (param2AtIntersection <= tarFirst) {
			newStart2 = param2AtIntersection;
			newEnd2 = tarLast;
		}
		else if (param2AtIntersection >= tarLast) {
			newStart2 = tarFirst;
			newEnd2 = param2AtIntersection;
		}
		else {
			if ((param2AtIntersection - tarFirst) > (tarLast - param2AtIntersection)) {
				newStart2 = tarFirst;
				newEnd2 = param2AtIntersection;
			}
			else {
				newStart2 = param2AtIntersection;
				newEnd2 = tarLast;
			}
		}
	}
	else
	{
		GeomAPI_ProjectPointOnCurve projector(intersection2, curve2, tarFirst, tarLast);

		if (projector.NbPoints() == 0) {
			throw std::runtime_error("Point cannot be projected onto the curve.");
		}

		// 取最近的投影点对应的参数
		Standard_Real param = projector.LowerDistanceParameter();
		newStart2 = param2AtIntersection;
		newEnd2 = param;
	}

	if (newStart2 > newEnd2) std::swap(newStart2, newEnd2);

	BRepBuilderAPI_MakeEdge edgeMaker2(curve2, newStart2, newEnd2);
	if (!edgeMaker2.IsDone()) {
		std::cerr << "Failed to rebuild edge2." << std::endl;
		return false;
	}
	edge2 = edgeMaker2.Edge();

	return true;
}


bool FindIntersectionAndExtend(TopoDS_Edge& edge1, TopoDS_Edge& edge2, gp_Pnt& intersectionPoint) {
	// 提取几何曲线及其参数范围
	Standard_Real baseFirst, baseLast, tarFirst, tarLast;
	Handle(Geom_Curve) curve1 = BRep_Tool::Curve(edge1, baseFirst, baseLast);
	Handle(Geom_Curve) curve2 = BRep_Tool::Curve(edge2, tarFirst, tarLast);

	if (curve1.IsNull() || curve2.IsNull()) {
		std::cerr << "Error: Input edges have no geometric curve." << std::endl;
		return false;
	}

	// 创建极值计算对象（限定在边的参数范围内）
	GeomAPI_ExtremaCurveCurve extrema(curve1, curve2);

	if (extrema.NbExtrema() == 0) {
		return false;
	}

	// 用于存储交点及其参数
	gp_Pnt p1, p2;
	Standard_Real param1, param2;
	std::vector<gp_Pnt> intersectionPoints;
	std::vector<Standard_Real> params1, params2;
	int minIndex = 0;

	// 遍历所有极值点
	for (int i = 1; i <= extrema.NbExtrema(); ++i) {
		try {
			// 获取交点和参数
			extrema.Points(i, p1, p2);
			extrema.Parameters(i, param1, param2);

			// 检查距离是否在容差范围内
			if (extrema.Distance(i) > 1e-1) continue;

			// 记录交点和参数
			intersectionPoints.push_back(gp_Pnt((p1.XYZ() + p2.XYZ()) / 2));  // 取两点的平均
			params1.push_back(param1);
			params2.push_back(param2);

		}
		catch (Standard_Failure& err) {
			std::cerr << "Error during intersection processing: " << err.GetMessageString() << std::endl;
			return false;
		}
	}

	if (intersectionPoints.empty()) {
		return false;
	}

	// 找到离两条边最近的交点
	gp_Pnt closestIntersection = intersectionPoints[0];
	Standard_Real minDistance = (fabs(params1[0] - baseFirst) < fabs(params1[0] - baseLast) ? fabs(params1[0] - baseFirst) : fabs(params1[0] - baseLast));

	for (size_t i = 1; i < intersectionPoints.size(); ++i) {
		gp_Pnt currentIntersection = intersectionPoints[i];
		Standard_Real currentDistance = (fabs(params1[i] - baseFirst) < fabs(params1[i] - baseLast) ? fabs(params1[i] - baseFirst) : fabs(params1[i] - baseLast));

		if (currentDistance < minDistance) {
			closestIntersection = currentIntersection;
			minDistance = currentDistance;
			minIndex = i;
		}
	}

	intersectionPoint = closestIntersection;

	// 获取交点对应的参数
	Standard_Real param1AtIntersection = params1[minIndex];
	Standard_Real param2AtIntersection = params2[minIndex];

	//---------------- 处理 edge1 -----------------
	Standard_Real newStart1, newEnd1;
	if (param1AtIntersection <= baseFirst) {
		newStart1 = param1AtIntersection;  // 向左延长
		newEnd1 = baseLast;
	}
	else if (param1AtIntersection >= baseLast) {
		newStart1 = baseFirst;  // 向右延长
		newEnd1 = param1AtIntersection;
	}
	else {
		// 交点在原边内部：截断到交点（保留较长部分）
		if ((param1AtIntersection - baseFirst) > (baseLast - param1AtIntersection)) {
			newStart1 = baseFirst;
			newEnd1 = param1AtIntersection;
		}
		else {
			newStart1 = param1AtIntersection;
			newEnd1 = baseLast;
		}
	}

	// 确保参数递增
	if (newStart1 > newEnd1) std::swap(newStart1, newEnd1);

	// 重建 edge1
	BRepBuilderAPI_MakeEdge edgeMaker1(curve1, newStart1, newEnd1);
	if (!edgeMaker1.IsDone()) {
		std::cerr << "Failed to rebuild edge1." << std::endl;
		return false;
	}
	edge1 = edgeMaker1.Edge();

	//---------------- 处理 edge2 -----------------
	Standard_Real newStart2, newEnd2;
	if (param2AtIntersection <= tarFirst) {
		newStart2 = param2AtIntersection;
		newEnd2 = tarLast;
	}
	else if (param2AtIntersection >= tarLast) {
		newStart2 = tarFirst;
		newEnd2 = param2AtIntersection;
	}
	else {
		if ((param2AtIntersection - tarFirst) > (tarLast - param2AtIntersection)) {
			newStart2 = tarFirst;
			newEnd2 = param2AtIntersection;
		}
		else {
			newStart2 = param2AtIntersection;
			newEnd2 = tarLast;
		}
	}

	if (newStart2 > newEnd2) std::swap(newStart2, newEnd2);

	BRepBuilderAPI_MakeEdge edgeMaker2(curve2, newStart2, newEnd2);
	if (!edgeMaker2.IsDone()) {
		std::cerr << "Failed to rebuild edge2." << std::endl;
		return false;
	}
	edge2 = edgeMaker2.Edge();

	return true;
}


bool FindIntersectionAndExtend1(TopoDS_Edge& edge1, TopoDS_Edge& edge2, gp_Pnt& intersectionPoint) {
	// 提取几何曲线及其参数范围
	Standard_Real baseFirst, baseLast, tarFirst, tarLast;
	Handle(Geom_Curve) curve1 = BRep_Tool::Curve(edge1, baseFirst, baseLast);
	Handle(Geom_Curve) curve2 = BRep_Tool::Curve(edge2, tarFirst, tarLast);

	if (curve1.IsNull() || curve2.IsNull()) {
		std::cerr << "Error: Input edges have no geometric curve." << std::endl;
		return false;
	}

	// 创建极值计算对象（限定在边的参数范围内）
	GeomAPI_ExtremaCurveCurve extrema(curve1, curve2, baseFirst, baseLast, tarFirst, tarLast);

	if (extrema.NbExtrema() == 0) {
		return false;
	}

	// 遍历所有极值点
	for (int i = 1; i <= extrema.NbExtrema(); ++i) {
		try {
			// 检查距离是否在容差范围内
			if (extrema.Distance(i) > Precision::Confusion()) continue;

			// 获取交点和参数
			gp_Pnt p1, p2;
			extrema.Points(i, p1, p2);
			Standard_Real param1, param2;
			extrema.Parameters(i, param1, param2);

			// 记录交点（取两点的平均以减少误差）
			intersectionPoint = gp_Pnt((p1.XYZ() + p2.XYZ()) / 2);

			//---------------- 处理 edge1 -----------------
			// 判断参数是否在原始范围内（允许容差）
			bool isParam1Inside = (param1 >= baseFirst - Precision::PConfusion() && param1 <= baseLast + Precision::PConfusion());

			// 根据交点位置调整参数范围
			Standard_Real newStart1, newEnd1;
			if (param1 <= baseFirst) {
				newStart1 = param1; // 向左延长
				newEnd1 = baseLast;
			}
			else if (param1 >= baseLast) {
				newStart1 = baseFirst; // 向右延长
				newEnd1 = param1;
			}
			else {
				// 交点在原边内部：截断到交点（保留较长部分）
				if ((param1 - baseFirst) > (baseLast - param1)) {
					newStart1 = baseFirst;
					newEnd1 = param1;
				}
				else {
					newStart1 = param1;
					newEnd1 = baseLast;
				}
			}

			// 确保参数递增
			if (newStart1 > newEnd1) std::swap(newStart1, newEnd1);

			// 重建 edge1
			BRepBuilderAPI_MakeEdge edgeMaker1(curve1, newStart1, newEnd1);
			if (!edgeMaker1.IsDone()) {
				std::cerr << "Failed to rebuild edge1." << std::endl;
				return false;
			}
			edge1 = edgeMaker1.Edge();

			//---------------- 处理 edge2 -----------------
			// 同理处理 edge2
			Standard_Real newStart2, newEnd2;
			if (param2 <= tarFirst) {
				newStart2 = param2;
				newEnd2 = tarLast;
			}
			else if (param2 >= tarLast) {
				newStart2 = tarFirst;
				newEnd2 = param2;
			}
			else {
				if ((param2 - tarFirst) > (tarLast - param2)) {
					newStart2 = tarFirst;
					newEnd2 = param2;
				}
				else {
					newStart2 = param2;
					newEnd2 = tarLast;
				}
			}

			if (newStart2 > newEnd2) std::swap(newStart2, newEnd2);

			BRepBuilderAPI_MakeEdge edgeMaker2(curve2, newStart2, newEnd2);
			if (!edgeMaker2.IsDone()) {
				std::cerr << "Failed to rebuild edge2." << std::endl;
				return false;
			}
			edge2 = edgeMaker2.Edge();

			return true;

		}
		catch (Standard_Failure& err) {
			std::cerr << "Error during intersection processing: " << err.GetMessageString() << std::endl;
			return false;
		}
	}

	return false;
}


bool FindIntersectionAndExtend2(TopoDS_Edge& edge1, TopoDS_Edge& edge2, gp_Pnt& intersectionPoint)
{
	// 创建求交对象
	Standard_Real baseFirst, baseLast, tarFirst, tarLast;
	Handle(Geom_Curve) curve1 = BRep_Tool::Curve(edge1, baseFirst, baseLast);
	Handle(Geom_Curve) curve2 = BRep_Tool::Curve(edge2, tarFirst, tarLast);

	GeomAPI_ExtremaCurveCurve extrema(curve1, curve2);

	if (extrema.NbExtrema() == 0) {
		return false;
	}

	// 遍历找到最近点对
	for (int i = 1; i <= extrema.NbExtrema(); ++i) {


		try {
			Standard_Real distance = extrema.Distance(i);

			// 检查距离是否在容差范围内
			if (distance < Precision::Confusion()) {
				gp_Pnt interPoint1, interPoint2;
				extrema.Points(i, interPoint1, interPoint2);

				// 记录交点
				intersectionPoint = interPoint1;
				Standard_Real param1, param2;
				extrema.Parameters(i, param1, param2);

				if (fabs(param1 - baseFirst) > fabs(param1 - baseLast))
				{
					edge1 = BRepBuilderAPI_MakeEdge(curve1, baseFirst, param1).Edge();
				}
				else
				{
					edge1 = BRepBuilderAPI_MakeEdge(curve1, baseLast, param1).Edge();
				}


				// 延长直线

				if (fabs(param2 - tarFirst) > fabs(param2 - tarLast))
				{
					edge2 = BRepBuilderAPI_MakeEdge(curve2, tarFirst, param2).Edge();
				}
				else
				{
					edge2 = BRepBuilderAPI_MakeEdge(curve2, tarLast, param2).Edge();
				}

				return true;
			}
		}
		catch (Standard_Failure& err)
		{
			std::cerr << "Error while checking intersection: " << err.GetMessageString() << std::endl;
			return false;
		}
	}

	return false;
}


//判断直线相交，并求交点
bool AreIntersection(TopoDS_Edge& edge1, TopoDS_Edge& edge2, gp_Pnt& intersectionPoint)
{
	TopoDS_Vertex v1_1 = TopExp::FirstVertex(edge1);
	TopoDS_Vertex v1_2 = TopExp::LastVertex(edge1);
	gp_Pnt p1_1 = BRep_Tool::Pnt(v1_1);
	gp_Pnt p1_2 = BRep_Tool::Pnt(v1_2);

	// 获取第二条线段的起点和终点
	TopoDS_Vertex v2_1 = TopExp::FirstVertex(edge2);
	TopoDS_Vertex v2_2 = TopExp::LastVertex(edge2);
	gp_Pnt p2_1 = BRep_Tool::Pnt(v2_1);
	gp_Pnt p2_2 = BRep_Tool::Pnt(v2_2);
	// 计算两条线段的方向向量
	gp_Vec d1(p1_1, p1_2); // 第一条线段的方向向量
	gp_Vec d2(p2_1, p2_2); // 第二条线段的方向向量

	gp_Vec crossProduct = d1.Crossed(d2);

	// 判断是否平行
	if (crossProduct.SquareMagnitude() < 1e-12) {
		return false; // 平行，无交点
	}
	gp_Vec p1p3(p1_1, p2_1);
	// 计算 t 和 u
	double t = (p1p3.Crossed(d2)).Dot(crossProduct) / crossProduct.SquareMagnitude();
	double u = (p1p3.Crossed(d1)).Dot(crossProduct) / crossProduct.SquareMagnitude();

	// 计算交点坐标
	intersectionPoint = p1_1.Translated(t * d1);
	return true;
}


// 投影到 XY 平面
gp_Pnt2d ProjectToXY(const gp_Pnt& point3D) {
	return gp_Pnt2d(point3D.X(), point3D.Y());
}

// 转换函数
Handle(TColgp_HArray1OfPnt2d) ConvertToPnt2dArray(const TColgp_Array1OfPnt& points3D) {
	if (points3D.IsEmpty()) {
		return new TColgp_HArray1OfPnt2d(1, 0); // 返回空数组
	}

	Standard_Integer lower = points3D.Lower();
	Standard_Integer upper = points3D.Upper();
	Handle(TColgp_HArray1OfPnt2d) points2D = new TColgp_HArray1OfPnt2d(lower, upper);

	for (Standard_Integer i = lower; i <= upper; ++i) {
		gp_Pnt point3D = points3D.Value(i);
		points2D->SetValue(i, ProjectToXY(point3D));
	}

	return points2D;
}


// 从两个边生成中间线
TopoDS_Edge ComputeMiddleEdge(const TopoDS_Edge& edge1, const TopoDS_Edge& edge2) {
	// 提取两条边的几何曲线和参数范围
	Standard_Real f1, l1, f2, l2;
	Handle(Geom_Curve) curve1 = BRep_Tool::Curve(edge1, f1, l1);
	Handle(Geom_Curve) curve2 = BRep_Tool::Curve(edge2, f2, l2);

	if (curve1.IsNull() || curve2.IsNull()) {
		throw std::invalid_argument("One or both edges have invalid curves.");
	}

	// 取两条曲线的最小公共参数范围
	Standard_Real f = std::max(f1, f2);
	Standard_Real l = std::min(l1, l2);

	if (f >= l) {
		throw std::invalid_argument("The edges do not overlap in parameter space.");
	}

	// 采样曲线点，计算中间点
	const int numSamples = 50; // 采样点数
	TColgp_Array1OfPnt middlePoints(1, numSamples);
	for (int i = 0; i < numSamples; ++i) {
		Standard_Real param = f + i * (l - f) / (numSamples - 1);
		gp_Pnt p1, p2;
		curve1->D0(param, p1);
		curve2->D0(param, p2);

		// 计算中间点
		gp_Pnt midPoint(
			(p1.X() + p2.X()) / 2.0,
			(p1.Y() + p2.Y()) / 2.0,
			(p1.Z() + p2.Z()) / 2.0
		);
		middlePoints.SetValue(i + 1, midPoint);
	}

	// 用中间点生成 B-spline 曲线
	GeomAPI_PointsToBSpline bsplineBuilder(middlePoints);
	Handle(Geom_BSplineCurve) middleCurve = bsplineBuilder.Curve();

	// 用 B-spline 曲线生成边
	return BRepBuilderAPI_MakeEdge(middleCurve).Edge();
}
// 转换TColgp_Array1OfPnt到std::vector<point_t>
std::vector<point_t> ConvertToVector(const TColgp_Array1OfPnt& controlPoints) {
	std::vector<point_t> pointsVector;

	// 遍历TColgp_Array1OfPnt中的每个点
	for (int i = controlPoints.Lower(); i <= controlPoints.Upper(); ++i) {
		const gp_Pnt& pnt = controlPoints.Value(i);
		// 提取x, y, z坐标并构造point_t对象
		pointsVector.push_back(point_t(pnt.X(), pnt.Y(), pnt.Z()));
	}

	return pointsVector;
}


bool IsPointOnCurve2d1(const gp_Pnt2d& pt, const Handle(Geom2d_Curve)& curve)
{
	Geom2dAPI_ProjectPointOnCurve projectTooler(pt, curve);

	double dis;

	try
	{
		dis = projectTooler.LowerDistance();
	}
	catch (StdFail_NotDone)
	{
		cout << "StdFail_NotDone" << endl;
		return false;
	}
	return true;

	//gp_Pnt2d npt = projectTooler.NearestPoint();
	//npt.DumpJson(cout);
	//cout << endl;
	//cout << dis << endl;

	if (dis > 1e-3)
	{
		return false;
	}
	else
	{
		return true;
	}
}
// 提取圆弧的关键信息
bool SheetFlattenProcess::ExtractEdgeInfo(const TopoDS_Edge& edge, point_t& startPoint, point_t& endPoint, point_t& centerPoint, Standard_Real& radius,
	Standard_Real& startAngle, Standard_Real& endAngle, const int& edgeType, const double rotateAngle) {
	// 提取几何曲线
	Standard_Real first, last;
	gp_Pnt start, end, center;
	TopLoc_Location location;

	TopoDS_Vertex v1 = TopExp::FirstVertex(edge);
	TopoDS_Vertex v2 = TopExp::LastVertex(edge);
	start = BRep_Tool::Pnt(v1);
	end = BRep_Tool::Pnt(v2);
	Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, location, first, last);

	if (curve.IsNull()) {
		std::cerr << "Failed to extract curve from edge." << std::endl;
		return false;
	}

	// 检查几何曲线的类型
	if (edgeType == LineCurve) {

		point_t tempStart(start.X(), start.Y());
		startPoint = tempStart;

		point_t tempend(end.X(), end.Y());
		endPoint = tempend;

	}
	else if (edgeType == CircleCurve) {//curve->IsKind(STANDARD_TYPE(Geom_Circle))
		// 应用几何变换到曲线
		if (!location.IsIdentity()) {
			Handle(Geom_Geometry) transformedGeom = curve->Transformed(location.Transformation());
			curve = Handle(Geom_Curve)::DownCast(transformedGeom);
		}

		Handle(Geom_Circle) circle;
		Handle(Geom_TrimmedCurve) trimmedCurve = Handle(Geom_TrimmedCurve)::DownCast(curve);

		// 处理修剪曲线的情况
		if (!trimmedCurve.IsNull()) {
			// 验证基础曲线是否为圆
			if (!trimmedCurve->BasisCurve()->IsKind(STANDARD_TYPE(Geom_Circle))) {
				std::cerr << "Error: Trimmed curve basis is not a circle." << std::endl;
				return false;
			}
			circle = Handle(Geom_Circle)::DownCast(trimmedCurve->BasisCurve());
		}
		// 处理非修剪曲线的情况
		else if (curve->IsKind(STANDARD_TYPE(Geom_Circle))) {
			circle = Handle(Geom_Circle)::DownCast(curve);
		}
		else {
			std::cerr << "Error: Edge is not a circle or circular arc." << std::endl;
			return false;
		}

		// 计算变换后圆弧的起始和终止点
		gp_Pnt startPnt, endPnt;
		curve->D0(first, startPnt);
		curve->D0(last, endPnt);

		// 获取圆几何数据
		const gp_Circ& circ = circle->Circ();
		const gp_Pnt& center = circ.Location();
		centerPoint = point_t(center.X(), center.Y()); // 假设point_t为二维点类型
		radius = circ.Radius();



		// 计算圆上的角度参数（弧度）
		startAngle = ElCLib::Parameter(circ, startPnt);
		endAngle = ElCLib::Parameter(circ, endPnt);

		startAngle += rotateAngle;
		endAngle += rotateAngle;


		// 处理角度方向性：根据边缘方向调整角度顺序
		if (edge.Orientation() == TopAbs_REVERSED) {
			std::swap(startAngle, endAngle);
		}

		// 归一化到[0, 2π)
		startAngle = fmod(startAngle, 2 * M_PI);
		endAngle = fmod(endAngle, 2 * M_PI);
		if (startAngle < 0) startAngle += 2 * M_PI;
		if (endAngle < 0) endAngle += 2 * M_PI;

		// 转换为角度制（可选）
		const bool useDegrees = true; // 根据需求配置
		if (useDegrees) {
			startAngle *= (180.0 / M_PI);
			endAngle *= (180.0 / M_PI);
		}

	}
	else if (edgeType == EclipseCurve)
	{
		// 如果曲线是裁剪曲线，则获取其基础曲线和参数范围
		/*
		Handle(Geom_TrimmedCurve) trimmed = Handle(Geom_TrimmedCurve)::DownCast(curve);
		if (!trimmed.IsNull()) {
			curve = trimmed->BasisCurve();
			startAngle = trimmed->FirstParameter();
			endAngle = trimmed->LastParameter();
		}
		else {
			// 如果没有裁剪，则直接使用提取的参数范围作为起始和终止角度
			startAngle = first;
			endAngle = last;
		}

		// 尝试将曲线转换为椭圆
		Handle(Geom_Ellipse) geomEllipse = Handle(Geom_Ellipse)::DownCast(curve);
		if (geomEllipse.IsNull()) {
			return false;
		}

		// 获取椭圆参数对象
		gp_Elips ellipse = geomEllipse->Elips();

		// 中心点
		center = ellipse.Location();
		point_t tempCenter(center.X(), center.Y());
		centerPoint = tempCenter;

		// 椭圆长轴和短轴
		double majorRadius = ellipse.MajorRadius();
		double minorRadius = ellipse.MinorRadius();
		// 轴比（短轴/长轴）
		m_ratio = minorRadius / majorRadius;

		// 以椭圆的 X 方向为长轴方向，计算长轴端点
		gp_Dir majorDir = ellipse.Position().XDirection();
		m_PointM = point_t(center.X() + majorRadius * majorDir.X(),
			center.Y() + majorRadius * majorDir.Y(),
			center.Z() + majorRadius * majorDir.Z());
		*/

		// 2) 如果是 TrimmedCurve，则取它的 BasisCurve
		Handle(Geom_Ellipse) ell = Handle(Geom_Ellipse)::DownCast(curve);
		if (ell.IsNull()) {
			Handle(Geom_TrimmedCurve) tc = Handle(Geom_TrimmedCurve)::DownCast(curve);
			if (tc.IsNull()) {
				return false;
			}
			ell = Handle(Geom_Ellipse)::DownCast(tc->BasisCurve());
			if (ell.IsNull()) {
				return false;
			}
			// 注意：BRep_Tool::Curve 已经给出了 TrimmedCurve 的 f,l
		}
		startAngle = first;
		endAngle = last;
		// 3) 从 Geom_Ellipse 中提取几何参数
		gp_Ax2   ax2 = ell->Position();        // 坐标系
		center = ax2.Location();         // 中心
		point_t tempCenter(center.X(), center.Y());
		centerPoint = tempCenter;
		double   a = ell->MajorRadius();    // 半长轴
		double   b = ell->MinorRadius();    // 半短轴
		m_ratio = b / a;
		gp_Dir   xDir = ax2.XDirection();      // 主轴方向（单位向量）
		gp_Vec   majorAxis = gp_Vec(xDir) * a;
		m_PointM = point_t(majorAxis.X(), majorAxis.Y(), majorAxis.Z());
	}
	else if (curve->IsKind(STANDARD_TYPE(Geom_BSplineCurve)) || edgeType == DiscreteLine) {

		/*
		Handle(Geom_BSplineCurve) bsplineCurve = Handle(Geom_BSplineCurve)::DownCast(curve);
		if(!bsplineCurve.IsNull())
		{

			// 获取B-Spline曲线的控制点
			TColgp_Array1OfPnt controlPoints = bsplineCurve->Poles();
			int nbPoles = bsplineCurve->NbPoles();
			Handle(TColgp_HArray1OfPnt2d) controlPoints2D = ConvertToPnt2dArray(controlPoints);
			SheetFlattenFitting SheetFlattenFitt;
			EclipseFitting eclipseFitting(controlPoints2D);

			// 计算首尾点
			gp_Pnt p1 = controlPoints.First();
			gp_Pnt p2 = controlPoints.Last();

			gp_Vec vec(p1, p2);
			// 计算点到直线的误差，如果误差很小，则认为是直线
			bool isLine = true;
			for (int i = controlPoints.Lower(); i <= controlPoints.Upper(); i++) {
				gp_Pnt pt = controlPoints.Value(i);

				if (gp_Lin(p1, vec).Distance(pt) > 1) {
					isLine = false;
					break;
				}
			}

			if (isLine) {
				point_t tempStart(p1.X(), p1.Y());
				startPoint = tempStart;
				point_t tempend(p2.X(), p2.Y());
				endPoint = tempend;
				return true;
			}

			std::vector<gp_Pnt> points;

			for (int i = controlPoints.Lower(); i <= controlPoints.Upper(); ++i) {
				const gp_Pnt& pnt = controlPoints.Value(i);
				// 提取x, y, z坐标并构造point_t对象
				points.push_back(pnt);
			}

			EllipseParams data = FitEllipseFromPoints(points);


			point_t tempPoint(data.center.X(), data.center.Y());
			centerPoint = tempPoint;
			point_t tempPoint1(data.majorAxis.X(), data.majorAxis.Y());
			m_PointM = tempPoint1;
			startAngle = data.startAngle;
			endAngle = data.endAngle;
			m_ratio = data.ratio;

			gp_Dir2d theV(p1.X() - data.center.X(), p1.Y() - data.center.Y());

			gp_Pnt2d center2d(data.center.X(),data.center.Y());
			gp_Ax2d theXAxis(center2d, theV);
			gp_Elips2d L(theXAxis, data.a, data.b);
			// 计算椭圆方向
			gp_Dir2d theV2(points.back().X() - data.center.X(), points.back().Y() - data.center.Y());
			double angle = fabs(theV2.Angle(gp_Dir2d(data.majorAxis.X(), data.majorAxis.Y())));

			// 创建椭圆弧
			Handle(Geom2d_Ellipse) C = new Geom2d_Ellipse(L);
			Handle(Geom2d_Curve) gemoCurveTrim = new Geom2d_TrimmedCurve(C, 0, angle);

			// 判断点是否在拟合的椭圆弧上，并调整起始角和终止角
			if (!IsPointOnCurve2d1(controlPoints2D->Value(2), gemoCurveTrim))
			{
				swap(startAngle, endAngle);
			}
			else
			{
				int a = 0;
				//swap(startAngle, endAngle);
			}


			return false;

		}

		return false;  // 不是椭圆或椭圆弧*/


		// 如果曲线是裁剪曲线，则获取其基础曲线和参数范围
		Handle(Geom_TrimmedCurve) trimmed = Handle(Geom_TrimmedCurve)::DownCast(curve);
		if (!trimmed.IsNull()) {
			curve = trimmed->BasisCurve();
			startAngle = trimmed->FirstParameter();
			endAngle = trimmed->LastParameter();
		}
		else {
			// 如果没有裁剪，则直接使用提取的参数范围作为起始和终止角度
			startAngle = first;
			endAngle = last;
		}

		// 尝试将曲线转换为椭圆
		Handle(Geom_Ellipse) geomEllipse = Handle(Geom_Ellipse)::DownCast(curve);
		if (geomEllipse.IsNull()) {
			return false;
		}

		// 获取椭圆参数对象
		gp_Elips ellipse = geomEllipse->Elips();

		// 中心点
		center = ellipse.Location();
		point_t tempCenter(center.X(), center.Y());
		centerPoint = tempCenter;

		// 椭圆长轴和短轴
		double majorRadius = ellipse.MajorRadius();
		double minorRadius = ellipse.MinorRadius();
		// 轴比（短轴/长轴）
		m_ratio = minorRadius / majorRadius;

		// 以椭圆的 X 方向为长轴方向，计算长轴端点
		gp_Dir majorDir = ellipse.Position().XDirection();
		m_PointM = point_t(center.X() + majorRadius * majorDir.X(),
			center.Y() + majorRadius * majorDir.Y(),
			center.Z() + majorRadius * majorDir.Z());

	}
	else if (curve->IsKind(STANDARD_TYPE(Geom_TrimmedCurve))) {
		return false;
	}
	else {
		return false;
	}



	return true;
}


bool ExtractLineInfo(const TopoDS_Edge& edge, gp_Pnt& startPoint, gp_Pnt& endPoint)
{
	TopoDS_Vertex v1 = TopExp::FirstVertex(edge);
	TopoDS_Vertex v2 = TopExp::LastVertex(edge);
	startPoint = BRep_Tool::Pnt(v1);
	endPoint = BRep_Tool::Pnt(v2);

	return true;
}



//TopoDS_Edge SheetFlattenProcess::translateEdge(const TopoDS_Edge& edge, const gp_Trsf& translation) {
//	// 获取边的几何曲线
//	Standard_Real first, last;
//	Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);
//
//	if (curve.IsNull()) {
//		std::cerr << "Error: The edge does not have a valid curve." << std::endl;
//		return TopoDS_Edge(); // 返回空的 Edge
//	}
//
//	try {
//		// 对曲线应用平移
//		Handle(Geom_Curve) movedCurve = Handle(Geom_Curve)::DownCast(curve->Transformed(translation));
//
//		if (movedCurve.IsNull()) {
//			std::cerr << "Error: Transformation failed on curve." << std::endl;
//			return TopoDS_Edge(); // 返回空的 Edge
//		}
//
//		// 构造一个新的边，保持原始参数
//		TopoDS_Edge movedEdge = BRepBuilderAPI_MakeEdge(movedCurve, first, last);
//		return movedEdge;
//	}
//	catch (const Standard_Failure& e) {
//		std::cerr << "Exception occurred: " << e.GetMessageString() << std::endl;
//		return TopoDS_Edge(); // 返回空的 Edge
//	}
//}

TopoDS_Edge SheetFlattenProcess::translateEdge(const TopoDS_Edge& edge, const gp_Trsf& translation) {
	// 使用 BRepBuilderAPI_Transform 对边进行变换
	BRepBuilderAPI_Transform transformer(edge, translation);
	TopoDS_Shape transformedShape = transformer.Shape();
	TopoDS_Edge transformedEdge = TopoDS::Edge(transformedShape);

	// 获取原始边的参数范围
	Standard_Real first, last;
	Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);

	// 获取变换后的曲线
	Handle(Geom_Curve) transformedCurve = BRep_Tool::Curve(transformedEdge, first, last);

	// 重新构造边，指定参数范围
	TopoDS_Edge newEdge = BRepBuilderAPI_MakeEdge(transformedCurve, first, last);
	return newEdge;
}





bool SheetFlattenProcess::quiryEdgeData(const TopoDS_Edge& baseEdge, SheetFlattenEdgeData*& data)
{
	if (m_oldEdgeIndex.find(baseEdge) != m_oldEdgeIndex.end())
	{
		data = &m_EdgeData[m_oldEdgeIndex.find(baseEdge)->second.first][m_oldEdgeIndex.find(baseEdge)->second.second];
		return true;
	}
	return false;
}

bool SheetFlattenProcess::quiry3dEdgeData(const TopoDS_Edge& baseEdge, SheetFlattenEdgeData*& data)
{
	if (m_3dEdgeIndex.find(baseEdge) != m_3dEdgeIndex.end())
	{
		data = &m_EdgeData[m_3dEdgeIndex.find(baseEdge)->second.first][m_3dEdgeIndex.find(baseEdge)->second.second];
		return true;
	}
	return false;
}

//void SetEdgeColor(const TDF_Label& shapeLabel, const Quantity_Color& color) {
//	Handle(XCAFDoc_ColorTool) colorTool = XCAFDoc_DocumentTool::ColorTool(shapeLabel);
//	if (!colorTool.IsNull()) {
//		// 使用XCAFDoc_ColorType::XCAFDoc_ColorCurves设定边的颜色
//		colorTool->SetColor(shapeLabel, color, XCAFDoc_ColorType::XCAFDoc_ColorCurv);
//	}
//}
void SheetFlattenProcess::setEdgeData(const vector<vector<SheetFlattenEdgeData>>& EdgeData)
{
	m_EdgeData = EdgeData;
}
void SheetFlattenProcess::setOldEdgeIndex(const multimap<TopoDS_Edge, pair<int, int>>& mapindex)
{
	m_oldEdgeIndex = mapindex;
}
void SheetFlattenProcess::set3dEdgeIndex(const multimap<TopoDS_Edge, pair<int, int>>& mapindex)
{
	m_3dEdgeIndex = mapindex;
}
void SheetFlattenProcess::calTranslateOriention(const TopoDS_Edge& theEdge, const gp_Pnt& thePoint, gp_Trsf& theTranslation, const double theDistance)
{
	// 获取边的两个端点
	TopoDS_Vertex v1 = TopExp::FirstVertex(theEdge);
	TopoDS_Vertex v2 = TopExp::LastVertex(theEdge);
	gp_Pnt p1 = BRep_Tool::Pnt(v1);
	gp_Pnt p2 = BRep_Tool::Pnt(v2);

	// 计算 thePoint 到 p1 和 p2 的距离
	double distToP1 = thePoint.Distance(p1);
	double distToP2 = thePoint.Distance(p2);

	// 选择与 thePoint 距离较远的端点
	gp_Vec normalVec;
	if (distToP1 > distToP2)
	{
		// 如果 p1 距离 thePoint 较远
		normalVec = gp_Vec(thePoint, p1); // 计算 thePoint 到 p1 的向量
	}
	else
	{
		// 如果 p2 距离 thePoint 较远
		normalVec = gp_Vec(thePoint, p2); // 计算 thePoint 到 p2 的向量
	}

	// 正常化向量
	processFlotInVec(normalVec);
	gp_Vec translationVec = normalVec.Normalized() * theDistance;  // 按照给定的距离进行平移

	theTranslation.SetTranslation(translationVec);  // 设置平移矩阵

	return;
}


//求一个给定的点沿直线移动一定距离，生成的另一个点坐标
void calTranslatePoint(const TopoDS_Edge& theEdge, const gp_Pnt& thePoint, gp_Pnt& targetPoint, const double theDistance)
{
	// 获取边的两个端点
	TopoDS_Vertex v1 = TopExp::FirstVertex(theEdge);
	TopoDS_Vertex v2 = TopExp::LastVertex(theEdge);
	gp_Pnt p1 = BRep_Tool::Pnt(v1);
	gp_Pnt p2 = BRep_Tool::Pnt(v2);

	// 计算 thePoint 到 p1 和 p2 的距离
	double distToP1 = thePoint.Distance(p1);
	double distToP2 = thePoint.Distance(p2);

	// 选择与 thePoint 距离较远的端点
	gp_Vec normalVec;
	if (distToP1 > distToP2)
	{
		// 如果 p1 距离 thePoint 较远，计算向量 thePoint -> p1
		normalVec = gp_Vec(thePoint, p1);
	}
	else
	{
		// 如果 p2 距离 thePoint 较远，计算向量 thePoint -> p2
		normalVec = gp_Vec(thePoint, p2);
	}

	// 正常化向量
	normalVec.Normalize();

	// 计算目标点坐标
	targetPoint = thePoint.Translated(normalVec * theDistance);  // 将目标点平移指定距离

	return;
}


void calNearPoint(const TopoDS_Edge& theEdge, const gp_Pnt& thePoint, gp_Pnt& targetPoint)
{
	// 获取边的两个端点
	TopoDS_Vertex v1 = TopExp::FirstVertex(theEdge);
	TopoDS_Vertex v2 = TopExp::LastVertex(theEdge);
	gp_Pnt p1 = BRep_Tool::Pnt(v1);
	gp_Pnt p2 = BRep_Tool::Pnt(v2);

	// 计算 thePoint 到 p1 和 p2 的距离
	double distToP1 = thePoint.Distance(p1);
	double distToP2 = thePoint.Distance(p2);

	// 选择与 thePoint 距离较远的端点
	gp_Vec normalVec;
	if (distToP1 > distToP2)
	{
		targetPoint = p2;
	}
	else
	{
		targetPoint = p1;
	}


	return;
}


//根据两个点计算平移矩阵
gp_Trsf CalculateTranslationMatrix(const gp_Pnt& P1, const gp_Pnt& P2)
{
	// 计算平移向量 (P2 - P1)
	gp_Vec translationVec(P1, P2);

	// 创建平移矩阵
	gp_Trsf translationMatrix;
	translationMatrix.SetTranslation(translationVec);

	return translationMatrix;
}


//找到线段的另一端
gp_Pnt SheetFlattenProcess::findOtherPoint(const TopoDS_Edge& theEdge, const gp_Pnt& thePoint)
{
	TopoDS_Vertex v1 = TopExp::FirstVertex(theEdge);
	TopoDS_Vertex v2 = TopExp::LastVertex(theEdge);
	gp_Pnt p1 = BRep_Tool::Pnt(v1);
	gp_Pnt p2 = BRep_Tool::Pnt(v2);

	if (p1.IsEqual(thePoint, 1.))
	{
		return p2;
	}
	else
	{
		return p1;
	}
}
bool SheetFlattenProcess::quiryNewEdge_2d(const TopoDS_Edge& baseEdge, TopoDS_Edge& tarEdge)
{
	int i = 0, j = 0;
	if (m_oldEdgeIndex.find(baseEdge) != m_oldEdgeIndex.end())
	{
		i = m_oldEdgeIndex.find(baseEdge)->second.first;
		j = m_oldEdgeIndex.find(baseEdge)->second.second;
		if (m_EdgeData[i][j].getEdge_New2D(tarEdge))
		{
			return true;
		}
		else {
			return false;
		}
	}
	return false;
}

bool SheetFlattenProcess::quiryNewEdge_2d(const TopoDS_Edge& baseEdge, vector<TopoDS_Edge>& tarEdge)
{
	int i = 0, j = 0;
	if (m_oldEdgeIndex.find(baseEdge) != m_oldEdgeIndex.end())
	{
		i = m_oldEdgeIndex.find(baseEdge)->second.first;
		j = m_oldEdgeIndex.find(baseEdge)->second.second;
		if (m_EdgeData[i][j].getVectorEdge_New2D(tarEdge))
		{
			return true;
		}
		else {
			return false;
		}
	}
	return false;
}

gp_Pnt ComputeMidpoint(const gp_Pnt& point1, const gp_Pnt& point2) {
	// 计算两个点的中点
	double midX = (point1.X() + point2.X()) / 2.0;
	double midY = (point1.Y() + point2.Y()) / 2.0;
	double midZ = (point1.Z() + point2.Z()) / 2.0;

	// 返回新的中点
	return gp_Pnt(midX, midY, midZ);
}

// 构造两条线
void SheetFlattenProcess::CreateOverlapeEdge(const gp_Pnt& Hem1AndHem1_1Point, const gp_Pnt& Hem2AndHem2_1Point,
	const gp_Pnt& midEdgePoint, double length, TopoDS_Edge& hemNewEdge1, TopoDS_Edge& hemNewEdge2, TopoDS_Edge& line2) {


	gp_Vec directionVec(Hem1AndHem1_1Point, Hem2AndHem2_1Point);


	// 标准化方向向量
	directionVec.Normalize();

	// 根据长度的一半计算偏移
	double halfLength = length / 2.0;
	gp_Vec offsetVec = directionVec * halfLength;

	// 计算第二条线的起点和终点
	gp_Pnt startPoint = midEdgePoint.Translated(-offsetVec); // 起点
	gp_Pnt endPoint = midEdgePoint.Translated(offsetVec);   // 终点

	// 构造第二条线
	line2 = BRepBuilderAPI_MakeEdge(startPoint, endPoint);

	gp_Vec perpendicularVec = CalMoveVector(startPoint, endPoint, Hem1AndHem1_1Point);
	perpendicularVec.Normalize();
	offsetVec = perpendicularVec * halfLength;
	//gp_Pnt hemNewEdge1startPoint = endPoint.Translated(-offsetVec); // 起点
	gp_Pnt hemNewEdge1endPoint = endPoint.Translated(offsetVec);   // 终点
	hemNewEdge1 = BRepBuilderAPI_MakeEdge(endPoint, hemNewEdge1endPoint).Edge();

	//gp_Pnt hemNewEdge2startPoint = startPoint.Translated(-offsetVec); // 起点
	gp_Pnt hemNewEdge2endPoint = startPoint.Translated(offsetVec);   // 终点
	hemNewEdge2 = BRepBuilderAPI_MakeEdge(startPoint, hemNewEdge2endPoint).Edge();


}


void SheetFlattenProcess::translateLapel(const double theDistance)
{
	vector<TopoDS_Edge> aHemEdges;
	TopoDS_Edge translatedHemEdge1, translatedHemEdge2;
	TopoDS_Edge hemIndexOldEdge1, hemIndexOldEdge2, hemInterOldEdge1_1, hemInterOldEdge1_2, hemInterOldEdge2_1, hemInterOldEdge2_2;
	TopoDS_Edge hemNewMidEdge, hemNewEdge1, hemNewEdge2, hemInterNewEdge1_1, hemInterNewEdge1_2, hemInterNewEdge2_1, hemInterNewEdge2_2;
	SheetFlattenEdgeData* pHemEdge1 = nullptr, * pHemEdge2 = nullptr, * pHemEdge1_1 = nullptr, * pHemEdge1_2 = nullptr, * pHemEdge2_1 = nullptr, * pHemEdge2_2 = nullptr, * pMidEdge = nullptr;
	vector<TopoDS_Edge> hemSameFaceInterEdges1, hemSameFaceInterEdges2, hemAllInterEdge1, hemAllInterEdge2, midEdges;
	gp_Pnt hem1Hem2InterPoint, otherPoint1, otherPoint2, tempPoint;
	gp_Pnt midAndHem1_2InterPoint, midAndHem2_2InterPoint, midPoint, tarPoint, midAndHem1Point, midAndHem2Point;
	gp_Trsf translation;

	//重合时用数据
	gp_Pnt Hem1AndHem1_1Point, Hem2AndHem2_1Point, midEdgePoint;
	gp_Pnt aInterPoint;

	for (auto& elem : m_EdgeData)
	{
		for (auto& item : elem)
		{
			if (!item.getVector_LapelEdges(aHemEdges))
			{
				continue;
			}

			for (int i = 0; i < aHemEdges.size();)
			{
				int base, tar;
				base = i++;
				tar = i++;
				hemNewMidEdge = item.getVectorEdge_New2D()[0];

				quiryEdgeData(aHemEdges[base], pHemEdge1);
				quiryEdgeData(aHemEdges[tar], pHemEdge2);
				hemNewEdge1 = pHemEdge1->getEdge_New2D();
				hemNewEdge2 = pHemEdge2->getEdge_New2D();
				pHemEdge1->getVector_sameFace_interseEdge_2d(hemSameFaceInterEdges1);
				pHemEdge2->getVector_sameFace_interseEdge_2d(hemSameFaceInterEdges2);
				if (pHemEdge1->isOverlapeEdge() || pHemEdge2->isOverlapeEdge())
				{
					continue;
				}
				if (!AreEdgesIntersecting(aHemEdges[base], aHemEdges[tar], hem1Hem2InterPoint))
				{
					continue;
				}

				otherPoint1 = findOtherPoint(aHemEdges[base], hem1Hem2InterPoint);
				otherPoint2 = findOtherPoint(aHemEdges[tar], hem1Hem2InterPoint);


				hemInterOldEdge1_1 = findAdjEdge(aHemEdges[base], hemSameFaceInterEdges1, otherPoint1);//老二维
				hemInterOldEdge2_1 = findAdjEdge(aHemEdges[tar], hemSameFaceInterEdges2, otherPoint2);
				quiryEdgeData(hemInterOldEdge1_1, pHemEdge1_1);
				quiryEdgeData(hemInterOldEdge2_1, pHemEdge2_1);
				hemInterNewEdge1_1 = pHemEdge1_1->getEdge_New2D();
				hemInterNewEdge2_1 = pHemEdge2_1->getEdge_New2D();


				hemInterOldEdge1_2 = findAdjEdge(aHemEdges[base], hemSameFaceInterEdges1, hem1Hem2InterPoint);//老二维
				hemInterOldEdge2_2 = findAdjEdge(aHemEdges[tar], hemSameFaceInterEdges2, hem1Hem2InterPoint);
				quiryEdgeData(hemInterOldEdge1_2, pHemEdge1_2);
				quiryEdgeData(hemInterOldEdge2_2, pHemEdge2_2);

				if (elem[pHemEdge1_2->getSame3DEdgeIndex()].getVectorEdge_New2D().size() >= 2)
				{
					pHemEdge1_2 = &elem[pHemEdge1_2->getSame3DEdgeIndex()];
				}
				if (elem[pHemEdge2_2->getSame3DEdgeIndex()].getVectorEdge_New2D().size() >= 2)
				{
					pHemEdge2_2 = &elem[pHemEdge2_2->getSame3DEdgeIndex()];
				}
				hemInterNewEdge1_2 = pHemEdge1_2->getVectorEdge_New2D()[0];
				hemInterNewEdge2_2 = pHemEdge2_2->getVectorEdge_New2D()[0];

				vector<TopoDS_Edge> aEdges;
				AreIntersection(hemNewMidEdge, hemInterNewEdge1_2, midAndHem1_2InterPoint);
				AreIntersection(hemNewMidEdge, hemInterNewEdge2_2, midAndHem2_2InterPoint);


				if (AreEdgesIntersecting(hemInterNewEdge1_1, hemInterNewEdge2_1, tempPoint))
				{

					item.setOverlapeEdge(true);
					if (!AreEdgesIntersecting(hemInterNewEdge1_1, hemNewEdge1, Hem1AndHem1_1Point) || !AreEdgesIntersecting(hemInterNewEdge2_1, hemNewEdge2, Hem2AndHem2_1Point))
					{
						continue;
					}

					gp_Pnt otherPoint1_1, otherPoint2_1;
					otherPoint1_1 = findOtherPoint(hemInterNewEdge1_1, Hem1AndHem1_1Point);
					otherPoint2_1 = findOtherPoint(hemInterNewEdge2_1, Hem2AndHem2_1Point);
					calNearPoint(hemNewMidEdge, midAndHem1_2InterPoint, midEdgePoint);
					TopoDS_Edge Edge, newhem1, newhem2;
					CreateOverlapeEdge(Hem1AndHem1_1Point, Hem2AndHem2_1Point, midEdgePoint, 2, newhem1, newhem2, Edge);
					m_outlindeEdges.emplace_back(Edge);

					CreateOverlapeEdge1(hemInterNewEdge1_1, newhem1, otherPoint1_1);
					CreateOverlapeEdge1(hemInterNewEdge2_1, newhem2, otherPoint2_1);
					//FindIntersectionAndExtend(hemInterNewEdge1_1, newhem1, aInterPoint);
					//FindIntersectionAndExtend(hemInterNewEdge2_1, newhem2, aInterPoint);

					if (pHemEdge1->isOverlapeEdge())
					{
						aEdges.clear();
						pHemEdge1->getVectorEdge_New2D(aEdges);
						aEdges[aEdges.size() - 1] = newhem1;
						pHemEdge1->setVectorEdge_New2D(aEdges);

					}
					else
					{
						pHemEdge1->insertEdgeTo_new2d(newhem1);
					}
					if (pHemEdge2->isOverlapeEdge())
					{
						aEdges.clear();
						pHemEdge2->getVectorEdge_New2D(aEdges);
						aEdges[aEdges.size() - 1] = newhem2;
						pHemEdge2->setVectorEdge_New2D(aEdges);

					}
					else
					{
						pHemEdge2->insertEdgeTo_new2d(newhem2);
					}
					//pHemEdge1->insertEdgeTo_new2d(newhem1);
					//pHemEdge2->insertEdgeTo_new2d(newhem2);
					pHemEdge1->setOverlapeEdge(true);
					pHemEdge2->setOverlapeEdge(true);



					if (pHemEdge1_1->isOverlapeEdge())
					{

						aEdges.clear();
						pHemEdge1_1->getVectorEdge_New2D(aEdges);
						aEdges[aEdges.size() - 1] = hemInterNewEdge1_1;
						pHemEdge1_1->setVectorEdge_New2D(aEdges);

					}
					else
					{
						pHemEdge1_1->insertEdgeTo_new2d(hemInterNewEdge1_1);
					}
					if (pHemEdge2_1->isOverlapeEdge())
					{
						aEdges.clear();
						pHemEdge2_1->getVectorEdge_New2D(aEdges);
						aEdges[aEdges.size() - 1] = hemInterNewEdge2_1;
						pHemEdge2_1->setVectorEdge_New2D(aEdges);

					}
					else
					{
						pHemEdge2_1->insertEdgeTo_new2d(hemInterNewEdge2_1);
					}
					//pHemEdge1_1->insertEdgeTo_new2d(hemInterNewEdge1_1);
					//pHemEdge2_1->insertEdgeTo_new2d(hemInterNewEdge2_1);
					pHemEdge1_1->setOverlapeEdge(true);
					pHemEdge2_1->setOverlapeEdge(true);
					//check();
					continue;

				}


				midPoint = ComputeMidpoint(midAndHem1_2InterPoint, midAndHem1_2InterPoint);
				calTranslatePoint(hemNewMidEdge, midPoint, tarPoint, theDistance);

				AreIntersection(hemNewEdge1, hemNewMidEdge, midAndHem1Point);
				AreIntersection(hemNewEdge2, hemNewMidEdge, midAndHem2Point);
				gp_Trsf translation1 = CalculateTranslationMatrix(midAndHem1Point, tarPoint);
				gp_Trsf translation2 = CalculateTranslationMatrix(midAndHem2Point, tarPoint);

				translatedHemEdge1 = translateEdge(hemNewEdge1, translation1);
				translatedHemEdge2 = translateEdge(hemNewEdge2, translation2);

				FindIntersectionAndExtend(translatedHemEdge1, translatedHemEdge2, aInterPoint);
				FindIntersectionAndExtend(translatedHemEdge1, hemInterNewEdge1_1, aInterPoint);
				FindIntersectionAndExtend(translatedHemEdge2, hemInterNewEdge2_1, aInterPoint);

				pHemEdge1->insertEdgeTo_new2d(translatedHemEdge1);
				pHemEdge2->insertEdgeTo_new2d(translatedHemEdge2);


				if (pHemEdge1_1->getVectorEdge_New2D(aEdges))
				{
					if (aEdges.size() > 1)
					{
						aEdges[aEdges.size() - 1] = hemInterNewEdge1_1;
						pHemEdge1_1->setVectorEdge_New2D(aEdges);

					}
					else
					{
						pHemEdge1_1->insertEdgeTo_new2d(hemInterNewEdge1_1);
					}
				}

				if (pHemEdge2_1->getVectorEdge_New2D(aEdges))
				{
					if (aEdges.size() > 1)
					{
						aEdges[aEdges.size() - 1] = hemInterNewEdge2_1;
						pHemEdge2_1->setVectorEdge_New2D(aEdges);

					}
					else
					{
						pHemEdge2_1->insertEdgeTo_new2d(hemInterNewEdge2_1);
					}
				}

				pHemEdge1 = nullptr;
				pHemEdge2 = nullptr;
				pHemEdge1_1 = nullptr;
				pHemEdge1_2 = nullptr;
				pHemEdge2_1 = nullptr;
				pHemEdge2_2 = nullptr;
				pMidEdge = nullptr;
				//check();



			}


		}
	}
}



bool SheetFlattenProcess::isSameFace(const vector<TopoDS_Face>& theLeftFaces, const vector<TopoDS_Face>& theRightFaces)
{
	// 使用 unordered_set 以提高查找效率
	TopTools_MapOfShape leftFacesSet;   // OCC 原生 shape 哈希集合，替代 unordered_set<TopoDS_Face>

	// 将左边的所有面存入 set
	for (const auto& leftFace : theLeftFaces)
	{
		leftFacesSet.Add(leftFace);
	}

	// 检查右边的每个面是否在左边的面集合中存在
	for (const auto& rightFace : theRightFaces)
	{
		if (leftFacesSet.Contains(rightFace)) {
			return true; // 找到相同的面
		}
	}

	return false;
}

std::vector<TopoDS_Edge> FindDistinctEdges(
	const std::vector<TopoDS_Edge>& hemAllInterEdge1,
	const std::vector<TopoDS_Edge>& hemSameFaceInterEdges1,
	const std::vector<TopoDS_Edge>& hemSameFaceInterEdges2)
{
	// 将两个比较的集合合并到一个 set 中
	std::set<TopoDS_Edge> comparisonEdges(hemSameFaceInterEdges1.begin(), hemSameFaceInterEdges1.end());
	comparisonEdges.insert(hemSameFaceInterEdges2.begin(), hemSameFaceInterEdges2.end());

	// 存放结果的向量
	std::vector<TopoDS_Edge> distinctEdges;

	// 遍历 hemAllInterEdge1，检查是否在 comparisonEdges 中
	for (const auto& edge : hemAllInterEdge1) {
		if (comparisonEdges.find(edge) == comparisonEdges.end()) {
			// 如果不在集合中，则加入结果
			distinctEdges.push_back(edge);
		}
	}

	return distinctEdges;
}

void SheetFlattenProcess::processHem()
{
	TopoDS_Edge aBaseEdge, aBaseEdge3d, aLeftEdge, aRightEdge;
	vector<TopoDS_Face> aLeftFaces, aRightFaces, aBaseFaces;
	vector<TopoDS_Edge> aVectorResult;
	vector<TopoDS_Edge> aLapelEdges;
	set<TopoDS_Edge> aFinishEdges;
	TopoDS_Edge hemIndexOldEdge1, hemIndexOldEdge2, hemInterOldEdge1_1, hemInterOldEdge1_2, hemInterOldEdge2_1, hemInterOldEdge2_2;
	SheetFlattenEdgeData* pHemEdge1 = nullptr, * pHemEdge2 = nullptr, * pHemEdge1_1 = nullptr, * pHemEdge1_2 = nullptr, * pHemEdge2_1 = nullptr, * pHemEdge2_2 = nullptr, * pMidEdge = nullptr;
	vector<TopoDS_Edge> hemSameFaceInterEdges1, hemSameFaceInterEdges2, hemAllInterEdge1, hemAllInterEdge2, midEdges;
	gp_Pnt hem1Hem2InterPoint, otherPoint1, otherPoint2;





	for (auto& elem : m_EdgeData)
	{
		for (auto& it : elem)
		{

			if (it.getHemFlag() == 0 && it.isHemEdge())
			{
				SheetFlattenEdgeData hemEdgeData2 = elem[it.getSame3DEdgeIndex()], * pEdgeData = nullptr;
				it.getVector_sameFace_interseEdge_2d(hemSameFaceInterEdges1);
				hemAllInterEdge1 = it.getVector_AllInterseEdge_2d();
				hemIndexOldEdge1 = it.getEdge_Index2D();
				hemIndexOldEdge2 = hemEdgeData2.getEdge_Index2D();
				AreEdgesIntersecting(hemIndexOldEdge1, hemIndexOldEdge2, hem1Hem2InterPoint);
				quiryEdgeData(hemIndexOldEdge1, pHemEdge1);
				quiryEdgeData(hemIndexOldEdge2, pHemEdge2);


				//第一条折边线相关信息
				otherPoint1 = findOtherPoint(hemIndexOldEdge1, hem1Hem2InterPoint);
				hemInterOldEdge1_2 = findAdjEdge(hemIndexOldEdge1, hemSameFaceInterEdges1, hem1Hem2InterPoint);
				hemInterOldEdge1_1 = findAdjEdge(hemIndexOldEdge1, hemSameFaceInterEdges1, otherPoint1);
				quiryEdgeData(hemInterOldEdge1_2, pHemEdge1_2);
				quiryEdgeData(hemInterOldEdge1_1, pHemEdge1_1);
				hemSameFaceInterEdges1.emplace_back(elem[pHemEdge1_2->getSame3DEdgeIndex()].getEdge_Index2D());

				//第二条折边线相关信息
				otherPoint2 = findOtherPoint(hemIndexOldEdge2, hem1Hem2InterPoint);
				hemInterOldEdge2_2 = findAdjEdge(hemIndexOldEdge2, hemSameFaceInterEdges2, hem1Hem2InterPoint);
				hemInterOldEdge2_1 = findAdjEdge(hemIndexOldEdge1, hemSameFaceInterEdges2, otherPoint2);
				quiryEdgeData(hemInterOldEdge2_2, pHemEdge2_2);
				quiryEdgeData(hemInterOldEdge2_1, pHemEdge2_1);
				hemSameFaceInterEdges2.emplace_back(elem[pHemEdge2_2->getSame3DEdgeIndex()].getEdge_Index2D());

				//确定移动方向的线
				midEdges = FindDistinctEdges(hemAllInterEdge1, hemSameFaceInterEdges1, hemSameFaceInterEdges2);
				for (auto& elem : midEdges)
				{
					quiryEdgeData(elem, pEdgeData);
					if (pMidEdge->getVectorEdge_New2D().size() >= 2)
					{
						pMidEdge = pEdgeData;
					}
				}

			}

		}
	}
}

void SheetFlattenProcess::makeLapelMap()
{
	TopoDS_Edge aBaseEdge, aBaseEdge3d, aLeftEdge, aRightEdge, aLeftIndexEdge, aRightIndexEdge;
	vector<TopoDS_Face> aLeftFaces, aRightFaces, aBaseFaces;
	vector<TopoDS_Edge> aVectorResult;//交线集合
	vector<TopoDS_Edge> aLapelEdges;
	set<TopoDS_Edge> aFinishEdges;
	for (auto& elem : m_EdgeData)
	{
		for (auto& it : elem)
		{
			if (it.getVectorEdge_New2D().size() >= 2)
			{
				aBaseEdge = it.getEdge_3d();
				aVectorResult = it.getVector_AllInterseEdge_2d();
				aBaseFaces = it.getVector_face();
				//if (findMap_EdgeAndVector_ToVector(m_MapInterseLines, aBaseEdge, aVectorResult))
				{
					for (int i = 0; i < aVectorResult.size(); i++)
					{
						SheetFlattenEdgeData* pLeftEdgedata = nullptr, * pRightEdgedata = nullptr;
						quiryEdgeData(aVectorResult[i], pLeftEdgedata);
						if (!pLeftEdgedata->isHemEdge())
						{
							//continue;
						}
						aLeftEdge = pLeftEdgedata->getEdge_3d();
						aLeftFaces = pLeftEdgedata->getVector_face();
						aLeftIndexEdge = pLeftEdgedata->getEdge_Index2D();
						//findMap_EdgeAndEdge_ToEdge(m_TwoToThreeEdge, aVectorResult[i], aLeftEdge);
						for (int j = 0; j < aVectorResult.size(); j++)
						{
							if (j != i && aFinishEdges.find(aVectorResult[i]) == aFinishEdges.end())
							{
								quiryEdgeData(aVectorResult[j], pRightEdgedata);

								if (!pRightEdgedata->isHemEdge())
								{
									//continue;
								}
								aRightEdge = pRightEdgedata->getEdge_3d();
								aRightFaces = pRightEdgedata->getVector_face();
								aRightIndexEdge = pRightEdgedata->getEdge_Index2D();
								if (AreEdgesSameEndpoints(aLeftIndexEdge, aRightIndexEdge))
								{
									continue;
								}
								if (AreEdgesSameEndpoints(aLeftEdge, aRightEdge))
								{
									if (!isSameFace(aBaseFaces, aLeftFaces))
									{
										if (!isSameFace(aBaseFaces, aRightFaces))
										{
											pLeftEdgedata->setSelfIndex(pRightEdgedata->getSelfIndex());
											aFinishEdges.insert(aVectorResult[i]);
											aFinishEdges.insert(aVectorResult[j]);
											/*aLapelEdges.emplace_back(aVectorResult[i]);
											aLapelEdges.emplace_back(aVectorResult[j]);
											it.setVector_LapelEdges(aLapelEdges);*/
											it.insertVector_LapelEdges(aVectorResult[i]);
											it.insertVector_LapelEdges(aVectorResult[j]);

											//m_MapLapelEdges[aBaseEdge] = aLapelEdges;
											aLapelEdges.clear();
										}
									}
								}
							}
						}
					}
				}
			}
		}
	}

}

//求交点坐标
bool SheetFlattenProcess::IsEdgesAtIntersection(TopoDS_Edge& edge1, TopoDS_Edge& edge2, gp_Pnt& intersection) {
	// 获取第一条线段的起点和终点
	TopoDS_Vertex v1_1 = TopExp::FirstVertex(edge1);
	TopoDS_Vertex v1_2 = TopExp::LastVertex(edge1);
	gp_Pnt p1_1 = BRep_Tool::Pnt(v1_1);
	gp_Pnt p1_2 = BRep_Tool::Pnt(v1_2);

	// 获取第二条线段的起点和终点
	TopoDS_Vertex v2_1 = TopExp::FirstVertex(edge2);
	TopoDS_Vertex v2_2 = TopExp::LastVertex(edge2);
	gp_Pnt p2_1 = BRep_Tool::Pnt(v2_1);
	gp_Pnt p2_2 = BRep_Tool::Pnt(v2_2);
	// 计算两条线段的方向向量
	gp_Vec d1(p1_1, p1_2); // 第一条线段的方向向量
	gp_Vec d2(p2_1, p2_2); // 第二条线段的方向向量

	gp_Vec crossProduct = d1.Crossed(d2);

	// 判断是否平行
	if (crossProduct.SquareMagnitude() < 1e-12) {
		return false; // 平行，无交点
	}
	gp_Vec p1p3(p1_1, p2_1);
	// 计算 t 和 u
	double t = (p1p3.Crossed(d2)).Dot(crossProduct) / crossProduct.SquareMagnitude();
	double u = (p1p3.Crossed(d1)).Dot(crossProduct) / crossProduct.SquareMagnitude();

	// 计算交点坐标
	intersection = p1_1.Translated(t * d1);
	return true;
}
void SheetFlattenProcess::processFlotInVec(gp_Vec& normalVec)
{
	if (normalVec.X() != 0. && (normalVec.Y() / normalVec.X() > 500 || normalVec.Y() / normalVec.X() < -500))
	{
		normalVec.SetX(0.);
	}
	if (normalVec.Y() != 0. && (normalVec.X() / normalVec.Y() > 500 || normalVec.X() / normalVec.Y() < -500))
	{
		normalVec.SetY(0.);
	}
}
bool SheetFlattenProcess::isOverlap(const TopoDS_Edge& edge1, const TopoDS_Edge& edge2)
{
	gp_Pnt basePoint;
	// 获取线段1的端点
	TopoDS_Vertex v1_1 = TopExp::FirstVertex(edge1);
	TopoDS_Vertex v1_2 = TopExp::LastVertex(edge1);
	gp_Pnt p1_1 = BRep_Tool::Pnt(v1_1);
	gp_Pnt p1_2 = BRep_Tool::Pnt(v1_2);

	// 获取线段2的端点
	TopoDS_Vertex v2_1 = TopExp::FirstVertex(edge2);
	TopoDS_Vertex v2_2 = TopExp::LastVertex(edge2);
	gp_Pnt p2_1 = BRep_Tool::Pnt(v2_1);
	gp_Pnt p2_2 = BRep_Tool::Pnt(v2_2);

	// 计算方向向量
	gp_Vec d1(p1_1, p1_2);
	gp_Vec d2(p2_1, p2_2);

	// 判断方向向量是否共线 (叉积是否接近零)
	gp_Vec crossProduct = d1.Crossed(d2);
	if (crossProduct.SquareMagnitude() > 1e-6) {
		// 如果叉积不为零，说明不共线
		return false;
	}

	// 检查是否在同一直线上，可以比较两个点的方向向量
	gp_Vec dir1(p1_1, p2_1);
	gp_Vec dir2(p1_1, p2_2);
	if (std::abs(dir1.Crossed(d1).SquareMagnitude()) > 1e-6) {
		return false; // 不在同一直线
	}
	if (d1.Dot(d2) > 0)
	{
		if (d1.Dot(dir1) > 0)
		{
			basePoint = p1_1;
		}
		else
		{
			basePoint = p2_1;
		}
	}
	else {
		if (d1.Dot(dir2) > 0)
		{
			basePoint = p1_1;
		}
		else
		{
			basePoint = p2_2;
		}
	}
	// 将四个端点存储在数组中
	std::vector<gp_Pnt> points = { p1_1, p1_2, p2_1, p2_2 };
	gp_Pnt aPoint1;
	bool aIsInter = false;
	// 按照在线段方向上投影的距离排序
	std::sort(points.begin(), points.end(), [&](const gp_Pnt& a, const gp_Pnt& b) {
		return a.Distance(basePoint) < b.Distance(basePoint);
		});
	if (basePoint.IsEqual(p1_1, 1e-6))
	{
		if (!points[1].IsEqual(p1_2, 1e-6))
		{
			aIsInter = true;
		}
	}
	if (basePoint.IsEqual(p2_1, 1e-6))
	{
		if (!points[1].IsEqual(p2_2, 1e-6))
		{
			aIsInter = true;
		}
	}
	if (basePoint.IsEqual(p2_2, 1e-6))
	{
		if (!points[1].IsEqual(p2_1, 1e-6))
		{
			aIsInter = true;
		}
	}
	if (!points[1].IsEqual(points[2], 1e-6) && aIsInter)
	{
		return true;
	}
	return false;
}
bool SheetFlattenProcess::SegmentsOverlap(const TopoDS_Edge& edge1, const TopoDS_Edge& edge2, TopoDS_Edge& newEdge1, TopoDS_Edge& newEdge2,
	gp_Pnt& newPoint1, gp_Pnt& newPoint2, gp_Pnt& startPoint1, gp_Pnt& startPoint2, gp_Vec& directionVec1, gp_Vec& directionVec2) {
	gp_Pnt basePoint;
	if (AreEdgesSameEndpoints(edge1, edge2))
	{
		return false;
	}
	// 获取线段1的端点
	TopoDS_Vertex v1_1 = TopExp::FirstVertex(edge1);
	TopoDS_Vertex v1_2 = TopExp::LastVertex(edge1);
	gp_Pnt p1_1 = BRep_Tool::Pnt(v1_1);
	gp_Pnt p1_2 = BRep_Tool::Pnt(v1_2);

	// 获取线段2的端点
	TopoDS_Vertex v2_1 = TopExp::FirstVertex(edge2);
	TopoDS_Vertex v2_2 = TopExp::LastVertex(edge2);
	gp_Pnt p2_1 = BRep_Tool::Pnt(v2_1);
	gp_Pnt p2_2 = BRep_Tool::Pnt(v2_2);

	// 计算方向向量
	gp_Vec d1(p1_1, p1_2);
	gp_Vec d2(p2_1, p2_2);

	// 判断方向向量是否共线 (叉积是否接近零)
	gp_Vec crossProduct = d1.Crossed(d2);
	if (crossProduct.SquareMagnitude() > 1e-6) {
		// 如果叉积不为零，说明不共线
		return false;
	}
	// 检查是否在同一直线上，可以比较两个点的方向向量
	gp_Vec dir1(p1_1, p2_1);
	gp_Vec dir2(p1_1, p2_2);
	if (std::abs(dir1.Crossed(d1).SquareMagnitude()) > 1e-3) {
		return false; // 不在同一直线
	}
	if (d1.Dot(d2) > 0)
	{
		if (d1.Dot(dir1) > 0)
		{
			basePoint = p1_1;
		}
		else
		{
			basePoint = p2_1;
		}
	}
	else {
		if (d1.Dot(dir2) > 0)
		{
			basePoint = p1_1;
		}
		else
		{
			basePoint = p2_2;
		}
	}
	// 将四个端点存储在数组中
	std::vector<gp_Pnt> points = { p1_1, p1_2, p2_1, p2_2 };
	gp_Pnt aPoint1;
	bool aIsInter = false;
	// 按照在线段方向上投影的距离排序
	std::sort(points.begin(), points.end(), [&](const gp_Pnt& a, const gp_Pnt& b) {
		return a.Distance(basePoint) < b.Distance(basePoint);
		});
	if (basePoint.IsEqual(p1_1, 1e-6))
	{
		if (!points[1].IsEqual(p1_2, 1e-6))
		{
			aIsInter = true;
		}
	}
	if (basePoint.IsEqual(p2_1, 1e-6))
	{
		if (!points[1].IsEqual(p2_2, 1e-6))
		{
			aIsInter = true;
		}
	}
	if (basePoint.IsEqual(p2_2, 1e-6))
	{
		if (!points[1].IsEqual(p2_1, 1e-6))
		{
			aIsInter = true;
		}
	}
	if (!points[1].IsEqual(points[2], 1e-6) && aIsInter)
	{
		TopoDS_Edge tempEdge1, teedge2;
		if (points[0].IsEqual(p1_1, 1e-6) || points[0].IsEqual(p1_2, 1e-6))
		{
			newPoint1 = points[1];
			newPoint2 = points[2];
			startPoint1 = points[3];
			startPoint2 = points[0];
			//newEdge1 = BRepBuilderAPI_MakeEdge(points[0], points[2]);
			newEdge1 = BRepBuilderAPI_MakeEdge(points[0], points[1]);
			// 创建从 p1 到 p2 的向量
			gp_Vec aDirectionVec(points[1], points[3]);
			processFlotInVec(aDirectionVec);
			aDirectionVec.Normalize();
			directionVec1 = aDirectionVec;

			//newEdge2 = BRepBuilderAPI_MakeEdge(points[1], points[3]);
			newEdge2 = BRepBuilderAPI_MakeEdge(points[2], points[3]);
			gp_Vec aDirectionVec1(points[2], points[0]);
			processFlotInVec(aDirectionVec1);
			aDirectionVec1.Normalize();
			directionVec2 = aDirectionVec1;
		}
		else
		{
			newPoint2 = points[1];
			newPoint1 = points[2];
			startPoint2 = points[3];
			startPoint1 = points[0];
			//newEdge2 = BRepBuilderAPI_MakeEdge(points[0], points[2]);
			newEdge2 = BRepBuilderAPI_MakeEdge(points[0], points[1]);
			gp_Vec aDirectionVec1(points[1], points[3]);
			processFlotInVec(aDirectionVec1);
			aDirectionVec1.Normalize();
			directionVec2 = aDirectionVec1;


			newEdge1 = BRepBuilderAPI_MakeEdge(points[2], points[3]);
			//newEdge1 = BRepBuilderAPI_MakeEdge(points[1], points[3]);
			gp_Vec aDirectionVec(points[2], points[0]);
			processFlotInVec(aDirectionVec);
			aDirectionVec.Normalize();
			directionVec1 = aDirectionVec;
		}
		return true;
	}
	return false;
}

void SheetFlattenProcess::findNewEdge(const TopoDS_Edge& baseEdge, TopoDS_Edge& tarEdge)
{
	SheetFlattenEdgeData* pEdgeData = nullptr;
	quiryEdgeData(baseEdge, pEdgeData);
	if (pEdgeData != nullptr)
	{
		tarEdge = pEdgeData->getEdge_Old2D();
	}
	return;
}

void SheetFlattenProcess::findOldEdge(const TopoDS_Edge& baseEdge, TopoDS_Edge& tarEdge)
{
	SheetFlattenEdgeData* pEdgeData = nullptr;
	quiryEdgeData(baseEdge, pEdgeData);
	if (pEdgeData != nullptr)
	{
		tarEdge = pEdgeData->getEdge_New2D();
	}
	return;
}
//通过交点找交边
TopoDS_Edge SheetFlattenProcess::findAdjEdge(const TopoDS_Edge& baseEdge, const vector<TopoDS_Edge>& interEdges, const gp_Pnt& basePoint)
{
	TopoDS_Edge Edge;

	for (auto& it : interEdges)
	{

		//FindOldEdge(it, Edge);
		// 获取边的两个端点
		TopoDS_Vertex v1 = TopExp::FirstVertex(it);
		TopoDS_Vertex v2 = TopExp::LastVertex(it);

		// 提取端点坐标
		gp_Pnt p1 = BRep_Tool::Pnt(v1);
		gp_Pnt p2 = BRep_Tool::Pnt(v2);
		if (basePoint.IsEqual(p1, 1e-1) || basePoint.IsEqual(p2, 1e-1))
		{
			Edge = it;
			return Edge;
		}
	}
	return Edge;

}

// 函数：求点到直线的垂足交点
gp_Pnt SheetFlattenProcess::GetPerpendicularFootPoint(const gp_Pnt& point, const TopoDS_Edge& edge)
{
	// 获取直线的两个端点
	TopoDS_Vertex v1 = TopExp::FirstVertex(edge);
	TopoDS_Vertex v2 = TopExp::LastVertex(edge);
	gp_Pnt p1 = BRep_Tool::Pnt(v1);
	gp_Pnt p2 = BRep_Tool::Pnt(v2);

	// 计算直线的方向向量
	gp_Vec lineVec(p1, p2);

	// 计算点 P 到直线上的投影
	gp_Vec p1ToPoint(p1, point);  // 计算 P1 到点的向量
	double projectionLength = p1ToPoint.Dot(lineVec) / lineVec.SquareMagnitude();

	// 根据投影长度计算垂足点坐标
	gp_Vec projectionVec = lineVec.Scaled(projectionLength);  // 计算投影向量
	gp_Pnt intersectionPoint = p1.Translated(projectionVec);  // 投影点就是垂足

	return intersectionPoint;
}
void SheetFlattenProcess::processOverlap()
{
	TopoDS_Edge tempEdge1, tempEdge2, oldTarEdge1_2d, oldTarEdge2_2d, oldIndexTarEdge1_2d, oldIndexTarEdge2_2d, newTarEdge1, newTarEdge2;
	gp_Vec aDirvec1, aDirvec2;
	gp_Pnt aInterPoint1, aInterPoint2, aStartPoint1, aStartPoint2, aNewPoint1, aNewPoint2;
	for (auto& elem : m_EdgeData)
	{
		for (auto& it : elem)
		{
			for (auto& item : elem)
			{
				TopoDS_Edge new1, new2;
				new1 = it.getEdge_New2D();
				new2 = item.getEdge_New2D();
				//it.getEdge_New2D(new1);
				//item.getEdge_New2D(new2);
				if (new1 != new2)
				{

					if (SegmentsOverlap(new1, new2, tempEdge1, tempEdge2, aInterPoint1, aInterPoint2, aStartPoint1, aStartPoint2, aDirvec1, aDirvec2))
					{
						TopoDS_Edge old2d1, old2d2;
						//old2d1 = it.getEdge_Old2D();
						oldIndexTarEdge1_2d = findAdjEdge(it.getEdge_Old2D(), it.getVector_AllInterseEdge_2d(), aInterPoint2);//交线里找
						oldIndexTarEdge2_2d = findAdjEdge(item.getEdge_Old2D(), item.getVector_AllInterseEdge_2d(), aInterPoint1);
						SheetFlattenEdgeData* aEdgedata1 = nullptr, * aEdgedata2 = nullptr;
						if (quiryEdgeData(oldIndexTarEdge1_2d, aEdgedata1))
						{
							aEdgedata1->setOverlapeEdge(true);
						}
						if (quiryEdgeData(oldIndexTarEdge2_2d, aEdgedata2))
						{
							aEdgedata2->setOverlapeEdge(true);
						}
						//m_overlapEdges.insert(oldTarEdge1_2d);
						//m_overlapEdges.insert(oldTarEdge2_2d);

						gp_Pnt aPoint1, aPoint2;
						findOldEdge(oldIndexTarEdge2_2d, oldTarEdge2_2d);
						findOldEdge(oldIndexTarEdge1_2d, oldTarEdge1_2d);
						AreEdgesIntersecting(oldTarEdge1_2d, oldTarEdge2_2d, aPoint1);//找到交点
						aPoint2 = aPoint1;
						// 缩放单位向量，根据给定的距离生成位移向量

						double distance = 3.;
						gp_Vec displacement1 = aDirvec1.Scaled(distance);
						// 将初始点 p1 沿着方向向量移动，生成新的点
						aPoint1 = aPoint1.Translated(displacement1);//移动后的交点
						gp_Pnt vecticalPoint1 = GetPerpendicularFootPoint(aPoint1, tempEdge1);//垂线交点
						newTarEdge1 = BRepBuilderAPI_MakeEdge(aPoint1, vecticalPoint1);
						tempEdge1 = BRepBuilderAPI_MakeEdge(aStartPoint1, vecticalPoint1);


						gp_Vec displacement2 = aDirvec2.Scaled(distance);
						// 将初始点 p1 沿着方向向量移动，生成新的点
						aPoint2 = aPoint2.Translated(displacement2);
						gp_Pnt vecticalPoint2 = GetPerpendicularFootPoint(aPoint2, tempEdge2);
						newTarEdge2 = BRepBuilderAPI_MakeEdge(aPoint2, vecticalPoint2);
						tempEdge2 = BRepBuilderAPI_MakeEdge(vecticalPoint2, aStartPoint2);


						aEdgedata1->setOverLapEdge_Point(aPoint1);
						aEdgedata2->setOverLapEdge_Point(aPoint2);


						vector<TopoDS_Edge> aEdges;
						aEdges.emplace_back(tempEdge2);
						it.setVectorEdge_New2D(aEdges);
						//m_oldMapNewEdge[it.second] = aEdges;
						aEdges.clear();


						aEdges.emplace_back(tempEdge1);
						item.setVectorEdge_New2D(aEdges);
						//m_oldMapNewEdge[item.second] = aEdges;
						aEdges.clear();

						aEdges.emplace_back(newTarEdge1);
						aEdgedata1->setVectorEdge_New2D(aEdges);
						//m_oldMapNewEdge[oldTarEdge1_2d] = aEdges;
						aEdges.clear();

						aEdges.emplace_back(newTarEdge2);
						aEdgedata2->setVectorEdge_New2D(aEdges);
						//m_oldMapNewEdge[oldTarEdge2_2d] = aEdges;
						aEdges.clear();
						check();
					}
				}
			}
		}
	}




}

int SheetFlattenProcess::GetPointPositionRelativeToEdge(const gp_Pnt& baseStart, const gp_Pnt& baseEnd, const gp_Pnt& point, const double tolerance) {
	// 计算基准边的方向向量
	gp_Vec baseVec(baseStart, baseEnd);
	// 计算从基准边起点到当前点的向量
	gp_Vec vecToPoint(baseStart, point);

	// 计算基准线的长度
	double baseLength = baseVec.Magnitude();
	if (baseLength < 1e-1) {
		return ON_LINE;  // 基准边长度过小，视为点在线上
	}

	// 计算点到基准线的投影
	double projectionLength = vecToPoint * baseVec / baseLength;

	// 计算点到基准线的垂直距离
	gp_Vec projectedVec = baseVec * (projectionLength / baseLength);  // 投影的基准向量
	gp_Vec perpendicularVec = vecToPoint - projectedVec;  // 垂直向量

	// 判断点到基准线的垂直距离是否小于容差，若是则认为点在线上
	if (perpendicularVec.Magnitude() <= tolerance) {
		return ON_LINE;
	}

	// 计算叉积的Z分量（判断点在基准边的哪一侧）
	double crossProductZ = (baseVec ^ vecToPoint).Z();
	if (crossProductZ > tolerance) {
		return LEFT;
	}
	else if (crossProductZ < -tolerance) {
		return RIGHT;
	}

	return ON_LINE;  // 默认返回在线上
}



//计算移动方向
gp_Vec SheetFlattenProcess::CalMoveVector(const gp_Pnt& p1, const gp_Pnt& p2, const gp_Pnt& p) {
	gp_Vec lineVec(p1, p2); // 从 p1 到 p2 的向量

	gp_Vec perpendicularVec = gp_Vec(0, 0, 1) ^ lineVec; // 计算垂直于lineVec的向量，这里假设lineVec不在Z轴方向

	gp_Vec pointVec(p2, p); // 从 p2 到 p 的向量

	if (pointVec.Dot(perpendicularVec) < 0) {
		perpendicularVec *= -1; // 确保垂直向量指向点 p
	}
	processFlotInVec(perpendicularVec);
	perpendicularVec.Normalize();

	return perpendicularVec; // 返回单位向量
}

bool SheetFlattenProcess::areSameSide(SheetFlattenEdgeData& baseEdge, vector<SheetFlattenEdgeData>& tarEdge)
{
	int right = 0, left = 0;
	TopoDS_Edge aBaseEdge = baseEdge.getEdge_Old2D(), aTarEdge;
	//baseEdge.getVectorEdge_New2D(aBaseEdge);
	TopoDS_Vertex v1 = TopExp::FirstVertex(aBaseEdge);  // 获取起点
	TopoDS_Vertex v2 = TopExp::LastVertex(aBaseEdge);   // 获取终点

	gp_Pnt baseStart = BRep_Tool::Pnt(v1);  // 获取起点坐标
	gp_Pnt baseEnd = BRep_Tool::Pnt(v2);

	for (auto& elem : tarEdge)
	{
		if (&elem == &baseEdge)
		{
			continue;
		}
		aTarEdge = elem.getEdge_Old2D();
		TopoDS_Vertex w1 = TopExp::FirstVertex(aTarEdge);  // 获取起点
		TopoDS_Vertex w2 = TopExp::LastVertex(aTarEdge);
		gp_Pnt startPnt = BRep_Tool::Pnt(w1);
		gp_Pnt endPnt = BRep_Tool::Pnt(w2);
		int sideStart = GetPointPositionRelativeToEdge(baseStart, baseEnd, startPnt, 5.);
		int sideEnd = GetPointPositionRelativeToEdge(baseStart, baseEnd, endPnt, 5.);

		if (sideStart > 0)
		{
			right++;
		}
		else if (sideStart < 0)
		{
			left++;
		}
		if (sideEnd > 0)
		{
			right++;
		}
		else if (sideEnd < 0)
		{
			left++;
		}
	}
	if (right == 0 || left == 0)
	{
		return true;
	}
	else
	{
		return false;
	}
}

int SheetFlattenProcess::findSameFaceEdgeSide(SheetFlattenEdgeData& baseEdge, const SheetFlattenEdgeData& tarEdge)
{
	int right = 0, left = 0, otherline = 0;
	TopoDS_Edge aBaseEdge = baseEdge.getEdge_New2D(), aTarEdge;
	//baseEdge.getVectorEdge_New2D(aBaseEdge);
	TopoDS_Vertex v1 = TopExp::FirstVertex(aBaseEdge);  // 获取起点
	TopoDS_Vertex v2 = TopExp::LastVertex(aBaseEdge);   // 获取终点

	gp_Pnt baseStart = BRep_Tool::Pnt(v1);  // 获取起点坐标
	gp_Pnt baseEnd = BRep_Tool::Pnt(v2);
	set<TopoDS_Edge> sameFaceEdges;
	tarEdge.getSet_sameFaceEdges_2d(sameFaceEdges);
	for (auto& elem : sameFaceEdges)
	{
		SheetFlattenEdgeData* elemEdge = nullptr;
		quiryEdgeData(elem, elemEdge);
		if (elemEdge == nullptr)
		{
			continue;
		}
		if (elemEdge == &baseEdge)
		{
			continue;
		}
		aTarEdge = elemEdge->getEdge_New2D();

		TopoDS_Vertex w1 = TopExp::FirstVertex(aTarEdge);  // 获取起点
		TopoDS_Vertex w2 = TopExp::LastVertex(aTarEdge);
		gp_Pnt startPnt = BRep_Tool::Pnt(w1);
		gp_Pnt endPnt = BRep_Tool::Pnt(w2);
		int sideStart = GetPointPositionRelativeToEdge(baseStart, baseEnd, startPnt, 5.);
		int sideEnd = GetPointPositionRelativeToEdge(baseStart, baseEnd, endPnt, 5.);

		if (sideStart > 0)
		{
			right++;
		}
		else if (sideStart < 0)
		{
			left++;
		}
		if (sideEnd > 0)
		{
			right++;
		}
		else if (sideEnd < 0)
		{
			left++;
		}

	}
	// 比较三个计数的大小，并返回结果
	if (right >= left && right >= otherline) {
		return 1;  // right 最大
	}
	else if (left >= right && left >= otherline) {
		return -1;  // left 最大
	}
	else {
		return 3;  // otherline 最大
	}

}

// 函数：找到位于基准线两侧的所有边
void SheetFlattenProcess::FindEdgesOnBothSides(vector<SheetFlattenEdgeData>& edges, SheetFlattenEdgeData& baseEdge,
	std::vector<TopoDS_Edge>& leftEdges, std::vector<TopoDS_Edge>& rightEdges, std::vector<TopoDS_Edge>& colines, std::vector<TopoDS_Edge>& otherlines) {
	// 获取基准边的起点和终点
	//TopoDS_Edge aBaseEdge = baseEdge.getEdge_Old2D();
	TopoDS_Edge aBaseEdge = baseEdge.getEdge_New2D();
	//colines.emplace_back(baseEdge.getEdge_Index2D());

	TopoDS_Vertex v1 = TopExp::FirstVertex(aBaseEdge);  // 获取起点
	TopoDS_Vertex v2 = TopExp::LastVertex(aBaseEdge);   // 获取终点

	gp_Pnt baseStart = BRep_Tool::Pnt(v1);  // 获取起点坐标
	gp_Pnt baseEnd = BRep_Tool::Pnt(v2);

	// 遍历模型中的所有边
	for (auto& item : edges) {

		TopoDS_Edge currentEdge = item.getEdge_New2D();
		//TopoDS_Edge currentEdge = item.getEdge_Old2D();//旧二维
		//item.getEdge_New2D(currentEdge);
		TopoDS_Vertex w1 = TopExp::FirstVertex(currentEdge);  // 获取起点
		TopoDS_Vertex w2 = TopExp::LastVertex(currentEdge);
		gp_Pnt startPnt = BRep_Tool::Pnt(w1);
		gp_Pnt endPnt = BRep_Tool::Pnt(w2);

		// 判断当前边的两个端点分别在基准边的哪一侧
		int sideStart = GetPointPositionRelativeToEdge(baseStart, baseEnd, startPnt, 1e-3);
		int sideEnd = GetPointPositionRelativeToEdge(baseStart, baseEnd, endPnt, 1e-3);
		if (sideStart > 0 && sideEnd > 0)
		{
			gp_Vec vec1 = CalMoveVector(baseStart, baseEnd, startPnt);
			gp_Vec vec2 = CalMoveVector(baseStart, baseEnd, endPnt);
			if (vec1.IsEqual(vec2, 1e-4, 1e-4))
			{
				m_baseVec = CalMoveVector(baseStart, baseEnd, startPnt);
			}
		}
		sideStart = GetPointPositionRelativeToEdge(baseStart, baseEnd, startPnt, 1e-3);
		sideEnd = GetPointPositionRelativeToEdge(baseStart, baseEnd, endPnt, 1e-3);

		if (sideStart == 0 && sideEnd == 0)
		{
			if (item.isFinish())
			{
				continue;
			}
			colines.push_back(item.getEdge_Index2D());
			continue;
		}

		int sideType = findSameFaceEdgeSide(baseEdge, item);
		if (sideType == 0)
		{
			rightEdges.push_back(item.getEdge_Index2D());
		}
		else if (sideType == 1)
		{
			leftEdges.push_back(item.getEdge_Index2D());
		}
		else if (sideType == 2)
		{
			colines.push_back(item.getEdge_Index2D());
		}
		else {
			otherlines.push_back(item.getEdge_Index2D());
		}

	}
}




bool SheetFlattenProcess::calculateEdgeVec(SheetFlattenEdgeData& theEdge, const TopoDS_Face& theFace, gp_Vec& theVec)
{
	TopoDS_Edge a2dBaseEdge = theEdge.getEdge_Old2D();
	TopoDS_Edge a3DBaseEdge = theEdge.getEdge_3d();
	gp_Vec normalVec;
	vector<int> result;
	gp_Pnt pointLeft, pointRight;

	gp_Pnt baseStart = BRep_Tool::Pnt(TopExp::FirstVertex(a2dBaseEdge));
	gp_Pnt baseEnd = BRep_Tool::Pnt(TopExp::LastVertex(a2dBaseEdge));

	for (TopExp_Explorer explorer(theFace, TopAbs_EDGE); explorer.More(); explorer.Next()) {
		const TopoDS_Edge& currentEdge = TopoDS::Edge(explorer.Current());

		SheetFlattenEdgeData* pCurrentEdgedata;
		if (!quiry3dEdgeData(currentEdge, pCurrentEdgedata)) continue;

		TopoDS_Edge a2dTarEdge = pCurrentEdgedata->getEdge_Old2D();
		TopoDS_Edge a3DTarEdge = pCurrentEdgedata->getEdge_3d();
		if (a3DBaseEdge.IsSame(a3DTarEdge)) continue;

		gp_Pnt startPnt = BRep_Tool::Pnt(TopExp::FirstVertex(a2dTarEdge));
		gp_Pnt endPnt = BRep_Tool::Pnt(TopExp::LastVertex(a2dTarEdge));

		int sideStart = GetPointPositionRelativeToEdge(baseStart, baseEnd, startPnt, 1.);
		int sideEnd = GetPointPositionRelativeToEdge(baseStart, baseEnd, endPnt, 1.);

		if (sideStart != 0 || sideEnd != 0) {
			if (result.empty()) {
				normalVec = CalMoveVector(baseStart, baseEnd, (sideStart != 0) ? startPnt : endPnt);
			}
			if (sideStart != 0) result.emplace_back(sideStart);
			if (sideEnd != 0) result.emplace_back(sideEnd);
		}
	}

	theVec = normalVec;

	if (result.empty()) return false; // 避免空 vector 调用

	int firstValue = result[0];
	for (size_t i = 1; i < result.size(); ++i) {
		if (result[i] != firstValue) return false;
	}
	return true;
}

//包角时朝着向量方向移动边,裁剪边
TopoDS_Edge SheetFlattenProcess::calRetractTranslate(SheetFlattenEdgeData& theEdge, const TopoDS_Face& theFace, const double theDistance, double theAngle) {
	// 1. 获取边的两个端点
	gp_Trsf translation;
	TopoDS_Edge a2dBaseEdge, a2dTarEdge, a2dNewEdge, a2dInterEdge;
	TopoDS_Edge newEdge;
	gp_Pnt p1, p2, intersection;
	bool isReduct = true;
	a2dBaseEdge = theEdge.getEdge_Old2D();
	theEdge.getEdge_New2D(a2dNewEdge);
	TopoDS_Vertex w1 = TopExp::FirstVertex(a2dNewEdge);  // 获取起点
	TopoDS_Vertex w2 = TopExp::LastVertex(a2dNewEdge);   // 获取终点

	p1 = BRep_Tool::Pnt(w1);  // 获取起点坐标
	p2 = BRep_Tool::Pnt(w2);

	TopoDS_Vertex v1 = TopExp::FirstVertex(a2dBaseEdge);  // 获取起点
	TopoDS_Vertex v2 = TopExp::LastVertex(a2dBaseEdge);   // 获取终点

	gp_Pnt baseStart = BRep_Tool::Pnt(v1);  // 获取起点坐标
	gp_Pnt baseEnd = BRep_Tool::Pnt(v2);  // 获取终点坐标


	gp_Vec normalVec;

	for (TopExp_Explorer explorer(theFace, TopAbs_EDGE); explorer.More(); explorer.Next()) {
		const TopoDS_Edge& currentEdge = TopoDS::Edge(explorer.Current());
		SheetFlattenEdgeData* pCurrentEdgedata;
		quiry3dEdgeData(currentEdge, pCurrentEdgedata);
		a2dTarEdge = pCurrentEdgedata->getEdge_Old2D();
		if (a2dBaseEdge == a2dTarEdge)
		{
			continue;
		}

		TopoDS_Vertex w1 = TopExp::FirstVertex(a2dTarEdge);  // 获取起点
		TopoDS_Vertex w2 = TopExp::LastVertex(a2dTarEdge);
		gp_Pnt startPnt = BRep_Tool::Pnt(w1);
		gp_Pnt endPnt = BRep_Tool::Pnt(w2);

		// 判断当前边的两个端点分别在基准边的哪一侧
		int sideStart = GetPointPositionRelativeToEdge(baseStart, baseEnd, startPnt, 1e-3);
		int sideEnd = GetPointPositionRelativeToEdge(baseStart, baseEnd, endPnt, 1e-3);
		if (sideStart != 0)
		{
			normalVec = CalMoveVector(baseStart, baseEnd, startPnt);
		}
		if (sideEnd != 0)
		{
			normalVec = CalMoveVector(baseStart, baseEnd, endPnt);
		}

	}

	if (theAngle < M_PI)
	{
		normalVec = -normalVec;
		isReduct = false;
	}
	//标记
	processFlotInVec(normalVec);
	// 4. 创建平移变换矩阵
	//gp_Vec translationVec = normalVec.Normalized() * distance;  // 法向量单位化并乘以平移距离
	gp_Vec translationVec = normalVec.Normalized() * theDistance;


	translation.SetTranslation(translationVec);  // 设置平移矩阵

	newEdge = translateEdge(a2dNewEdge, translation);
	// 5. 对边的两个端点应用平移
	//p1.Transform(translation);  // 移动起点
	//p2.Transform(translation);  // 移动终点

	// 6. 使用移动后的点构造新的边
	//newEdge = BRepBuilderAPI_MakeEdge(p1, p2);
	if (fabs(M_PI - theAngle) <= 1e-6 || fabs(theAngle) <= 1e-6)
	{
		return newEdge;
	}
	if (theAngle >= M_PI / 2 && theAngle <= M_PI)
	{
		return newEdge;
	}
	set<TopoDS_Edge> aInterEdges;
	if (theEdge.getSet_sameFaceEdges_2d(aInterEdges))
	{
		for (auto& elem : aInterEdges)
		{
			gp_Pnt intersection;
			if (theEdge.getEdge_Index2D() == elem || !AreEdgesIntersecting(theEdge.getEdge_Index2D(), elem, intersection))
			{
				continue;
			}
			SheetFlattenEdgeData* pEdgedata;
			quiryEdgeData(elem, pEdgedata);
			vector<TopoDS_Edge> aBaseEdges, aTarEdges;
			//if (pEdgedata->getVectorEdge_New2D(aEdges))
			{
				if (!pEdgedata->getVectorEdge_New2D(aBaseEdges))
				{
					pEdgedata->setVectorEdge_New2D(aBaseEdges);
				}
				if (!theEdge.getVectorEdge_New2D(aTarEdges))
				{
					theEdge.setVectorEdge_New2D(aTarEdges);
				}
				//pEdgedata->getVector_WrapAngleEdges(aBaseEdges);
				if (pEdgedata->isBendEdge())
				{
					if (theEdge.isAddWrapAngleEdge())
					{
						aTarEdges[aTarEdges.size() - 1] = newEdge;
						theEdge.setVectorEdge_New2D(aTarEdges);
					}
					else
					{
						theEdge.insertEdgeTo_new2d(newEdge);
						theEdge.setAddWrapAngleEdge(true);
					}
				}
				else
				{
					a2dInterEdge = aBaseEdges.back();
					//TrimEdgesAtIntersection1(newEdge, a2dInterEdge, intersection);
					FindIntersectionAndExtend(newEdge, a2dInterEdge, intersection);

					if (pEdgedata->isAddWrapAngleEdge())
					{
						aBaseEdges[aBaseEdges.size() - 1] = a2dInterEdge;
						pEdgedata->setVectorEdge_New2D(aBaseEdges);
					}
					else
					{
						pEdgedata->insertEdgeTo_new2d(a2dInterEdge);
						pEdgedata->setAddWrapAngleEdge(true);
					}
					//aBaseEdges[aBaseEdges.size() - 1] = a2dInterEdge;
					//pEdgedata->setVector_WrapAngleEdges(aBaseEdges);
					if (theEdge.isAddWrapAngleEdge())
					{
						aTarEdges[aTarEdges.size() - 1] = newEdge;
						theEdge.setVectorEdge_New2D(aTarEdges);
					}
					else
					{
						theEdge.insertEdgeTo_new2d(newEdge);
						theEdge.setAddWrapAngleEdge(true);
					}
				}


			}
		}
	}
	//theEdge.insertEdgeTo_new2d(newEdge);
	return newEdge;  // 返回新的边


}

//朝着向量方向移动边
void SheetFlattenProcess::calTranslate(const double distance, gp_Trsf& translation, const double& angle) {
	gp_Vec vec = m_baseVec;
	//gp_Vec translationVec = normalVec.Normalized() * distance;  // 法向量单位化并乘以平移距离
	if (angle > M_PI)
	{
		vec = -m_baseVec;
	}
	gp_Vec translationVec = vec.Normalized() * distance;
	translation.SetTranslation(translationVec);  // 设置平移矩阵
	return; // 返回新的边
}

//计算中间线
TopoDS_Edge SheetFlattenProcess::midleLine(const TopoDS_Edge& edge1, const TopoDS_Edge& edge2)
{
	// 获取第一条边的两个端点
	TopoDS_Vertex v1 = TopExp::FirstVertex(edge1);  // 获取起点
	TopoDS_Vertex v2 = TopExp::LastVertex(edge1);
	gp_Pnt startPnt1 = BRep_Tool::Pnt(v1);
	gp_Pnt endPnt1 = BRep_Tool::Pnt(v2);

	// 获取第二条边的两个端点
	v1 = TopExp::FirstVertex(edge2);
	v2 = TopExp::LastVertex(edge2);
	gp_Pnt startPnt2 = BRep_Tool::Pnt(v1);
	gp_Pnt endPnt2 = BRep_Tool::Pnt(v2);

	// 计算起点的中点
	gp_Pnt midStart((startPnt1.X() + startPnt2.X()) / 2.0,
		(startPnt1.Y() + startPnt2.Y()) / 2.0,
		(startPnt1.Z() + startPnt2.Z()) / 2.0);

	// 计算终点的中点
	gp_Pnt midEnd((endPnt1.X() + endPnt2.X()) / 2.0,
		(endPnt1.Y() + endPnt2.Y()) / 2.0,
		(endPnt1.Z() + endPnt2.Z()) / 2.0);

	// 构建中间线
	TopoDS_Edge middleEdge = BRepBuilderAPI_MakeEdge(midStart, midEnd);

	return middleEdge;

}
//延长到交点，交点在任意处
bool SheetFlattenProcess::TrimEdgesAtIntersection1(TopoDS_Edge& theEdge1, TopoDS_Edge& theEdge2, gp_Pnt& theIntersection) {
	// 获取第一条线段的起点和终点
	TopoDS_Vertex v1_1 = TopExp::FirstVertex(theEdge1);
	TopoDS_Vertex v1_2 = TopExp::LastVertex(theEdge1);
	gp_Pnt p1_1 = BRep_Tool::Pnt(v1_1);
	gp_Pnt p1_2 = BRep_Tool::Pnt(v1_2);

	// 获取第二条线段的起点和终点
	TopoDS_Vertex v2_1 = TopExp::FirstVertex(theEdge2);
	TopoDS_Vertex v2_2 = TopExp::LastVertex(theEdge2);
	gp_Pnt p2_1 = BRep_Tool::Pnt(v2_1);
	gp_Pnt p2_2 = BRep_Tool::Pnt(v2_2);
	// 计算两条线段的方向向量
	gp_Vec d1(p1_1, p1_2); // 第一条线段的方向向量
	gp_Vec d2(p2_1, p2_2); // 第二条线段的方向向量

	gp_Vec crossProduct = d1.Crossed(d2);

	// 判断是否平行
	if (crossProduct.SquareMagnitude() < 1e-12) {
		return false; // 平行，无交点
	}
	gp_Vec p1p3(p1_1, p2_1);
	// 计算 t 和 u
	double t = (p1p3.Crossed(d2)).Dot(crossProduct) / crossProduct.SquareMagnitude();
	double u = (p1p3.Crossed(d1)).Dot(crossProduct) / crossProduct.SquareMagnitude();

	// 计算交点坐标
	theIntersection = p1_1.Translated(t * d1);

	//if (theIntersection.IsEqual(p1_1, 1e-6) || theIntersection.IsEqual(p1_2, 1e-6))
	{
		// 根据距离裁剪每条线段的起点或终点，使它们在交点处相接
		if (p1_1.Distance(theIntersection) < p1_2.Distance(theIntersection)) {
			theEdge1 = BRepBuilderAPI_MakeEdge(p1_2, theIntersection);
		}
		else {
			theEdge1 = BRepBuilderAPI_MakeEdge(theIntersection, p1_1);
		}

		if (p2_1.Distance(theIntersection) < p2_2.Distance(theIntersection)) {
			theEdge2 = BRepBuilderAPI_MakeEdge(p2_2, theIntersection);
		}
		else {
			theEdge2 = BRepBuilderAPI_MakeEdge(theIntersection, p2_1);
		}
	}
	return true;
}

//延长到交点，交点在base线段上
bool SheetFlattenProcess::TrimEdgesAtIntersection(TopoDS_Edge& theEdge1, TopoDS_Edge& theEdge2, gp_Pnt& theIntersection) {
	// 获取第一条线段的起点和终点
	TopoDS_Vertex v1_1 = TopExp::FirstVertex(theEdge1);
	TopoDS_Vertex v1_2 = TopExp::LastVertex(theEdge1);
	gp_Pnt p1_1 = BRep_Tool::Pnt(v1_1);
	gp_Pnt p1_2 = BRep_Tool::Pnt(v1_2);

	// 获取第二条线段的起点和终点
	TopoDS_Vertex v2_1 = TopExp::FirstVertex(theEdge2);
	TopoDS_Vertex v2_2 = TopExp::LastVertex(theEdge2);
	gp_Pnt p2_1 = BRep_Tool::Pnt(v2_1);
	gp_Pnt p2_2 = BRep_Tool::Pnt(v2_2);
	// 计算两条线段的方向向量
	gp_Vec d1(p1_1, p1_2); // 第一条线段的方向向量
	gp_Vec d2(p2_1, p2_2); // 第二条线段的方向向量

	gp_Vec crossProduct = d1.Crossed(d2);

	// 判断是否平行
	if (crossProduct.SquareMagnitude() < 1e-12) {
		return false; // 平行，无交点
	}
	gp_Vec p1p3(p1_1, p2_1);
	// 计算 t 和 u
	double t = (p1p3.Crossed(d2)).Dot(crossProduct) / crossProduct.SquareMagnitude();
	double u = (p1p3.Crossed(d1)).Dot(crossProduct) / crossProduct.SquareMagnitude();

	// 计算交点坐标
	theIntersection = p1_1.Translated(t * d1);

	if (theIntersection.IsEqual(p1_1, 1e-6) || theIntersection.IsEqual(p1_2, 1e-6))
	{
		// 根据距离裁剪每条线段的起点或终点，使它们在交点处相接
		if (p1_1.Distance(theIntersection) < p1_2.Distance(theIntersection)) {
			theEdge1 = BRepBuilderAPI_MakeEdge(p1_2, theIntersection);
		}
		else {
			theEdge1 = BRepBuilderAPI_MakeEdge(theIntersection, p1_1);
		}

		if (p2_1.Distance(theIntersection) < p2_2.Distance(theIntersection)) {
			theEdge2 = BRepBuilderAPI_MakeEdge(p2_2, theIntersection);
		}
		else {
			theEdge2 = BRepBuilderAPI_MakeEdge(theIntersection, p2_1);
		}
	}
	return true;
}
bool SheetFlattenProcess::AreEdgesIntersectingAndEndPoint(const TopoDS_Edge& edge1, const TopoDS_Edge& edge2, const gp_Pnt& intersectionPoint)
{
	TopoDS_Vertex v1_1 = TopExp::FirstVertex(edge1);
	TopoDS_Vertex v1_2 = TopExp::LastVertex(edge1);
	gp_Pnt p1_1 = BRep_Tool::Pnt(v1_1);
	gp_Pnt p1_2 = BRep_Tool::Pnt(v1_2);

	// 获取第二条线段的起点和终点
	TopoDS_Vertex v2_1 = TopExp::FirstVertex(edge2);
	TopoDS_Vertex v2_2 = TopExp::LastVertex(edge2);
	gp_Pnt p2_1 = BRep_Tool::Pnt(v2_1);
	gp_Pnt p2_2 = BRep_Tool::Pnt(v2_2);

	if ((intersectionPoint.IsEqual(p1_1, 1e-1) || intersectionPoint.IsEqual(p1_2, 1e-1))
		&& (intersectionPoint.IsEqual(p2_1, 1e-1) || intersectionPoint.IsEqual(p2_2, 1e-1)))
	{
		return true;
	}
	return false;
}


bool AreEdgesIntersectingAndEndPoint1(const TopoDS_Edge& edge1, const TopoDS_Edge& edge2, const gp_Pnt& intersectionPoint)
{
	TopoDS_Vertex v1_1 = TopExp::FirstVertex(edge1);
	TopoDS_Vertex v1_2 = TopExp::LastVertex(edge1);
	gp_Pnt p1_1 = BRep_Tool::Pnt(v1_1);
	gp_Pnt p1_2 = BRep_Tool::Pnt(v1_2);

	// 获取第二条线段的起点和终点
	TopoDS_Vertex v2_1 = TopExp::FirstVertex(edge2);
	TopoDS_Vertex v2_2 = TopExp::LastVertex(edge2);
	gp_Pnt p2_1 = BRep_Tool::Pnt(v2_1);
	gp_Pnt p2_2 = BRep_Tool::Pnt(v2_2);

	if ((intersectionPoint.IsEqual(p1_1, 1e-1) || intersectionPoint.IsEqual(p1_2, 1e-1))
		|| (intersectionPoint.IsEqual(p2_1, 1e-1) || intersectionPoint.IsEqual(p2_2, 1e-1)))
	{
		return true;
	}
	return false;
}

bool SheetFlattenProcess::AreEdgesIntersecting(const TopoDS_Edge& edge1, const TopoDS_Edge& edge2, const double tolerance)
{
	BRepExtrema_DistShapeShape extrema(edge1, edge2);

	if (!extrema.IsDone()) {
		std::cerr << "Distance computation failed." << std::endl;
		return false;
	}

	// 检查最小距离是否小于容差
	if (extrema.Value() > tolerance) {
		return false; // 两条边不相交
	}

	return true;
}



bool SheetFlattenProcess::AreEdgesIntersecting(const TopoDS_Edge& edge1, const TopoDS_Edge& edge2, gp_Pnt& intersectionPoint) {
	// 使用 BRepExtrema_DistShapeShape 计算最小距离
	BRepExtrema_DistShapeShape extrema(edge1, edge2);

	if (!extrema.IsDone()) {
		std::cerr << "Distance computation failed." << std::endl;
		return false;
	}

	// 检查最小距离是否小于容差
	if (extrema.Value() > 1e-2) {
		return false; // 两条边不相交
	}

	// 获取最近点
	intersectionPoint = extrema.PointOnShape1(1);
	return true;
}


// 判断两个线段是否相交
bool AreEdgesIntersecting1(const TopoDS_Edge& edge1, const TopoDS_Edge& edge2, gp_Pnt& intersectionPoint) {
	// 提取曲线和参数范围
	Standard_Real f1, l1, f2, l2;
	Handle(Geom_Curve) curve1 = BRep_Tool::Curve(edge1, f1, l1);
	Handle(Geom_Curve) curve2 = BRep_Tool::Curve(edge2, f2, l2);


	// 获取第一条线段的起点和终点
	TopoDS_Vertex v1_1 = TopExp::FirstVertex(edge1);
	TopoDS_Vertex v1_2 = TopExp::LastVertex(edge1);
	gp_Pnt p1_1 = BRep_Tool::Pnt(v1_1);
	gp_Pnt p1_2 = BRep_Tool::Pnt(v1_2);

	// 获取第二条线段的起点和终点
	TopoDS_Vertex v2_1 = TopExp::FirstVertex(edge2);
	TopoDS_Vertex v2_2 = TopExp::LastVertex(edge2);
	gp_Pnt p2_1 = BRep_Tool::Pnt(v2_1);
	gp_Pnt p2_2 = BRep_Tool::Pnt(v2_2);

	if (curve1.IsNull() || curve2.IsNull()) {
		std::cerr << "One or both edges have invalid curves." << std::endl;
		return false;
	}


	// 使用 GeomAPI_ExtremaCurveCurve 获取最近点对
	GeomAPI_ExtremaCurveCurve extrema(curve1, curve2);
	if (extrema.NbExtrema() == 0) {
		return false; // 没有交点
	}

	Standard_Real tolerance = Precision::Confusion();

	for (int i = 1; i <= extrema.NbExtrema(); ++i) {
		try {
			// 判断最近点对的距离是否接近 0
			if (extrema.Distance(i) < tolerance) {
				gp_Pnt p1, p2;
				extrema.Points(i, p1, p2);

				// 检查交点是否在两条线段的参数范围内
				Standard_Real param1, param2;
				extrema.Parameters(i, param1, param2);

				if (param1 >= f1 - 1e-7 && param1 <= l1 + 1e-7 && param2 >= f2 - 1e-7 && param2 <= l2 + 1e-7) {
					intersectionPoint = p1; // 确认交点
					return true;
				}
			}
		}
		catch (Standard_Failure& err) {
			std::cerr << "Error while checking intersection: " << err.GetMessageString() << std::endl;
			return false;
		}
	}

	return false; // 没有交点
}



void SheetFlattenProcess::processSameFaceEdgeRelation()
{
	vector<TopoDS_Edge> intersectionLines, unintersectionLines;
	set<TopoDS_Edge> lines;
	for (auto& elem : m_EdgeData)
	{
		for (auto& item : elem)
		{
			auto faces = item.getVector_face();
			for (auto& it : faces)
			{


				for (TopExp_Explorer edgeExplorer(it, TopAbs_EDGE); edgeExplorer.More(); edgeExplorer.Next())
				{

					TopoDS_Edge otherEdge = TopoDS::Edge(edgeExplorer.Current());//三维的线
					if (otherEdge != item.getEdge_3d())
					{
						gp_Pnt intersection1;
						SheetFlattenEdgeData* pEdgedata;
						quiry3dEdgeData(otherEdge, pEdgedata);
						TopoDS_Edge twoEdge = pEdgedata->getEdge_Index2D();
						if (twoEdge == item.getEdge_Index2D())
						{
							continue;
						}
						if (AreEdgesIntersecting(twoEdge, item.getEdge_Index2D(), 1e-2))/*AreEdgesIntersecting(twoEdge, ThreeToTwoEdge.find(edge)->second)*/
						{
							intersectionLines.emplace_back(pEdgedata->getEdge_Index2D());
						}
						else {
							unintersectionLines.emplace_back(pEdgedata->getEdge_Index2D());
						}
						lines.insert(pEdgedata->getEdge_Index2D());
					}
				}

			}
			item.setVector_sameFace_interseEdge_2d(intersectionLines);
			item.setVector_sameFaceEdge_uninterseEdge_2d(unintersectionLines);
			item.setVector_sameFaceEdge_2d(lines);
			intersectionLines.clear();
			unintersectionLines.clear();
			lines.clear();

		}
	}
}

void SheetFlattenProcess::findAllIntersectingEdges()
{
	vector<TopoDS_Edge> interseEdges;
	for (auto& elem : m_EdgeData)
	{
		for (auto& base : elem)
		{
			TopoDS_Edge baseEdge = base.getEdge_Index2D();
			for (auto& tar : elem)
			{
				TopoDS_Edge tarEdge = tar.getEdge_Index2D();
				if (baseEdge != tarEdge)
				{
					if (AreEdgesIntersecting(baseEdge, tarEdge, 1e-2))
					{
						interseEdges.push_back(tar.getEdge_Index2D());

					}
				}
			}
			base.setVector_interseEdge_2d(interseEdges);
			interseEdges.clear();
		}
	}
}
void SheetFlattenProcess::findAllReationNewEdge()
{
	TopoDS_Edge baseEdge, tarEdge;
	vector<TopoDS_Edge> interseEdges;
	gp_Pnt insterPoint;
	for (auto& elem : m_EdgeData)
	{
		for (auto& base : elem)
		{
			vector<TopoDS_Edge> baseEdges;
			base.getVectorEdge_New2D(baseEdges);
			base.getEdge_New2D(baseEdge);
			for (auto& tar : elem)
			{
				tar.getEdge_New2D(tarEdge);
				vector<TopoDS_Edge> tarEdges;
				tar.getVectorEdge_New2D(tarEdges);

				if (baseEdge != tarEdge)
				{
					if (AreEdgesIntersecting(baseEdge, tarEdge, insterPoint) && !isOverlap(baseEdge, tarEdge))
					{
						interseEdges.push_back(tar.getEdge_Index2D());
					}
				}
			}
			base.setVector_interseEdge_new2d(interseEdges);
			interseEdges.clear();
		}
	}
}


// 函数计算两面夹角
bool SheetFlattenProcess::CalculateAngleBetweenFaces(const TopoDS_Face& theBaseFace, const TopoDS_Face& theTarFace, double& angle) {

	Handle(Geom_Surface) surface1 = BRep_Tool::Surface(theBaseFace);
	Handle(Geom_Surface) surface2 = BRep_Tool::Surface(theTarFace);
	// 假设 surface1 和 surface2 是 Geom_Surface 类型的两个平面
	GeomLProp_SLProps props1(surface1, 0.5, 0.5, 1, Precision::Confusion());
	GeomLProp_SLProps props2(surface2, 0.5, 0.5, 1, Precision::Confusion());

	// 获取两个平面的法线向量
	gp_Dir normal1 = props1.Normal();
	gp_Dir normal2 = props2.Normal();
	if (normal1.IsEqual(normal2, 1e-6))
	{
		angle = M_PI;
		return true;
	}
	gp_Dir crossNormal = normal1.Crossed(normal2);
	if (gp_Vec(crossNormal).Magnitude() < gp::Resolution())
	{
		return false;
	}
	// 计算夹角（弧度）
	angle = normal1.Angle(normal2);

	// 判断两个Face是正折还是反折

	// 计算形心，创建投影平面plane
	GProp_GProps gpropsBase;
	BRepGProp::SurfaceProperties(theBaseFace, gpropsBase);
	gp_Pnt centerBase = gpropsBase.CentreOfMass();

	GProp_GProps gpropsTarget;
	BRepGProp::SurfaceProperties(theTarFace, gpropsTarget);
	gp_Pnt centerTarget = gpropsTarget.CentreOfMass();

	gp_Pln plane(centerBase, crossNormal);

	//按照法线方向将形心平移，定义一个新的点
	// 设定平移距离
	Standard_Real distance = 100.0;

	gp_Vec transVecBase = distance * gp_Vec(normal1);
	gp_Pnt centerBaseTrs = centerBase.Translated(transVecBase);

	gp_Vec transVecTarget = distance * gp_Vec(normal2);
	gp_Pnt centerTargetTrs = centerTarget.Translated(transVecTarget);

	//将四个点投影到plane上
	gp_Pnt2d centerBasePrj = ProjLib::Project(plane, centerBase);
	gp_Pnt2d centerBaseTrsPrj = ProjLib::Project(plane, centerBaseTrs);
	gp_Pnt2d centerTargetPrj = ProjLib::Project(plane, centerTarget);
	gp_Pnt2d centerTargetTrsPrj = ProjLib::Project(plane, centerTargetTrs);

	gp_Lin2d lineBasePrj(centerBasePrj, gp_Vec2d(centerBasePrj, centerBaseTrsPrj));
	gp_Lin2d lineTargetPrj(centerTargetPrj, gp_Vec2d(centerTargetPrj, centerTargetTrsPrj));

	IntAna2d_AnaIntersection Int2d(lineBasePrj, lineTargetPrj);
	if (!Int2d.IsDone())
	{
		return false;
	}

	int nbpts = Int2d.NbPoints();

	gp_Pnt2d intersectionPnt(Int2d.Point(1).Value());

	gp_Vec2d vecBase2d(centerBasePrj, centerBaseTrsPrj);
	gp_Vec2d vecInt2d(centerBasePrj, intersectionPnt);

	double angle2d = vecBase2d.Angle(vecInt2d);

	if (fabs(angle2d) > 1e-4)
	{
		angle = angle + M_PI;
		//angle = angle * 180.0 / M_PI + 180;
	}

	//cout << angle * 180.0 / M_PI << endl;

	return true;
}
// 函数计算两面夹角
bool SheetFlattenProcess::CalculateAngleBetweenFaces(const vector<TopoDS_Face>& face, double& angle) {

	Handle(Geom_Surface) surface1 = BRep_Tool::Surface(face[0]);
	Handle(Geom_Surface) surface2 = BRep_Tool::Surface(face[1]);
	// 假设 surface1 和 surface2 是 Geom_Surface 类型的两个平面
	GeomLProp_SLProps props1(surface1, 0.5, 0.5, 1, Precision::Confusion());
	GeomLProp_SLProps props2(surface2, 0.5, 0.5, 1, Precision::Confusion());

	// 获取两个平面的法线向量
	gp_Dir normal1 = props1.Normal();
	gp_Dir normal2 = props2.Normal();
	gp_Dir crossNormal = normal1.Crossed(normal2);
	if (gp_Vec(crossNormal).Magnitude() < gp::Resolution())
	{
		return false;
	}
	// 计算夹角（弧度）
	angle = normal1.Angle(normal2);

	// 判断两个Face是正折还是反折

	// 计算形心，创建投影平面plane
	GProp_GProps gpropsBase;
	BRepGProp::SurfaceProperties(face[0], gpropsBase);
	gp_Pnt centerBase = gpropsBase.CentreOfMass();

	GProp_GProps gpropsTarget;
	BRepGProp::SurfaceProperties(face[1], gpropsTarget);
	gp_Pnt centerTarget = gpropsTarget.CentreOfMass();

	gp_Pln plane(centerBase, crossNormal);

	//按照法线方向将形心平移，定义一个新的点
	// 设定平移距离
	Standard_Real distance = 100.0;

	gp_Vec transVecBase = distance * gp_Vec(normal1);
	gp_Pnt centerBaseTrs = centerBase.Translated(transVecBase);

	gp_Vec transVecTarget = distance * gp_Vec(normal2);
	gp_Pnt centerTargetTrs = centerTarget.Translated(transVecTarget);

	//将四个点投影到plane上
	gp_Pnt2d centerBasePrj = ProjLib::Project(plane, centerBase);
	gp_Pnt2d centerBaseTrsPrj = ProjLib::Project(plane, centerBaseTrs);
	gp_Pnt2d centerTargetPrj = ProjLib::Project(plane, centerTarget);
	gp_Pnt2d centerTargetTrsPrj = ProjLib::Project(plane, centerTargetTrs);

	gp_Lin2d lineBasePrj(centerBasePrj, gp_Vec2d(centerBasePrj, centerBaseTrsPrj));
	gp_Lin2d lineTargetPrj(centerTargetPrj, gp_Vec2d(centerTargetPrj, centerTargetTrsPrj));

	IntAna2d_AnaIntersection Int2d(lineBasePrj, lineTargetPrj);
	if (!Int2d.IsDone())
	{
		return false;
	}

	int nbpts = Int2d.NbPoints();

	gp_Pnt2d intersectionPnt(Int2d.Point(1).Value());

	gp_Vec2d vecBase2d(centerBasePrj, centerBaseTrsPrj);
	gp_Vec2d vecInt2d(centerBasePrj, intersectionPnt);

	double angle2d = vecBase2d.Angle(vecInt2d);

	if (fabs(angle2d) > 1e-4)
	{
		angle = angle + M_PI;
		//angle = angle * 180.0 / M_PI + 180;
	}

	//cout << angle * 180.0 / M_PI << endl;

	return true;
}
void SheetFlattenProcess::wrapAngle()
{
	double angle;
	double distance = 0.5;
	for (auto& elem : m_EdgeData)
	{

		for (auto& item : elem)
		{

			for (auto& it : elem)
			{
				if (item.isProcessWrapAngle() || it.isProcessWrapAngle())
				{
					continue;
				}
				if (item.isBendEdge() || it.isBendEdge())continue;
				if (it.getEdge_Index2D() != item.getEdge_Index2D())
				{
					if (AreEdgesSameEndpoints(it.getEdge_3d(), item.getEdge_3d()))
					{
						if (AreEdgesSameEndpoints(it.getEdge_Index2D(), item.getEdge_Index2D()))
						{
							continue;
						}
						TopoDS_Face aBaseFaces, aBaseTarFaces;
						aBaseFaces = item.getface();
						aBaseTarFaces = it.getface();
						//if (aBaseFaces.size() < 2 && aBaseTarFaces.size() < 2)
						{
							CalculateAngleBetweenFaces(aBaseFaces, aBaseTarFaces, angle);
							item.setAngle(angle);
							item.setProcessWrapAngle(true);
							it.setProcessWrapAngle(true);
							if (it.isHemEdge())
							{
								it.setWrapAngle(true);
							}
							else
							{
								item.setWrapAngle(true);
							}
							it.setAngle(angle);
							//calRetractTranslate(it, aBaseTarFaces[0], distance, angle);
						}
					}
				}
			}

			if (item.isWrapAngle())
			{
				angle = item.getAngle();
				TopoDS_Face face = item.getface();

				calRetractTranslate(item, face, distance, angle);
				//check();
			}

		}
	}
}
bool ConstructEdgesFromPoints(const TopoDS_Edge& edge1, const TopoDS_Edge& edge2,
	TopoDS_Edge& newEdge1, TopoDS_Edge& newEdge2) {
	// 提取 edge1 的起点和终点
	TopoDS_Vertex startVertex1 = TopExp::FirstVertex(edge1);
	TopoDS_Vertex endVertex1 = TopExp::LastVertex(edge1);

	gp_Pnt startPoint1 = BRep_Tool::Pnt(startVertex1);
	gp_Pnt endPoint1 = BRep_Tool::Pnt(endVertex1);

	// 提取 edge2 的起点和终点
	TopoDS_Vertex startVertex2 = TopExp::FirstVertex(edge2);
	TopoDS_Vertex endVertex2 = TopExp::LastVertex(edge2);

	gp_Pnt startPoint2 = BRep_Tool::Pnt(startVertex2);
	gp_Pnt endPoint2 = BRep_Tool::Pnt(endVertex2);

	// 构造新的边
	try {
		newEdge1 = BRepBuilderAPI_MakeEdge(startPoint1, startPoint2).Edge();
		newEdge2 = BRepBuilderAPI_MakeEdge(endPoint1, endPoint2).Edge();
	}
	catch (Standard_Failure& e) {
		std::cerr << "Error creating edges: " << e.GetMessageString() << std::endl;
		return false;
	}

	return true;
}


// 函数：构造从两条线段中找到距离最近端点的新线段
TopoDS_Edge CreateEdgeFromClosestEndpoints(const TopoDS_Edge& edge1, const TopoDS_Edge& edge2) {
	// 获取 edge1 的端点
	TopoDS_Vertex v1_start = TopExp::FirstVertex(edge1);
	TopoDS_Vertex v1_end = TopExp::LastVertex(edge1);

	gp_Pnt p1_start = BRep_Tool::Pnt(v1_start);
	gp_Pnt p1_end = BRep_Tool::Pnt(v1_end);

	// 获取 edge2 的端点
	TopoDS_Vertex v2_start = TopExp::FirstVertex(edge2);
	TopoDS_Vertex v2_end = TopExp::LastVertex(edge2);

	gp_Pnt p2_start = BRep_Tool::Pnt(v2_start);
	gp_Pnt p2_end = BRep_Tool::Pnt(v2_end);

	// 存储所有端点对和距离
	struct PointPair {
		gp_Pnt p1;
		gp_Pnt p2;
		double distance;
	};

	PointPair pointPairs[4] = {
		{p1_start, p2_start, p1_start.Distance(p2_start)},
		{p1_start, p2_end, p1_start.Distance(p2_end)},
		{p1_end, p2_start, p1_end.Distance(p2_start)},
		{p1_end, p2_end, p1_end.Distance(p2_end)}
	};

	// 找到距离最近的一对点
	PointPair* closestPair = &pointPairs[0];
	for (int i = 1; i < 4; ++i) {
		if (pointPairs[i].distance < closestPair->distance) {
			closestPair = &pointPairs[i];
		}
	}
	TopoDS_Edge newEdge;

	if (closestPair->p1.IsEqual(closestPair->p2, 1e-2))
	{
		return newEdge;
	}
	// 构造连接最近点对的线段
	newEdge = BRepBuilderAPI_MakeEdge(closestPair->p1, closestPair->p2);


	return newEdge;
}

void SheetFlattenProcess::processOutline()
{
	for (auto& elem : m_EdgeData)
	{
		for (auto& item : elem)
		{
			int index = item.getSame3DEdgeIndex();
			bool isBend = false;
			if (!(index == -1))
			{
				isBend = elem[index].isBendEdge();
			}

			if (item.isOverlapeEdge())
			{
				//判断是不是折弯线
				if (!item.isBendEdge() && !isBend)
				{
					if (!item.isOutline())
					{
						TopoDS_Edge tempEdge;
						item.getEdge_New2D(tempEdge);
						item.setOutline(true);
						item.setOutlineEdge(tempEdge);
					}
				}

			}
			else {
				if (!item.isBendEdge() && !isBend)
				{

					TopoDS_Edge aBaseEdge;
					if (item.isOutline())
					{
						aBaseEdge = item.getOutlineEdge();
					}
					else {
						item.getEdge_New2D(aBaseEdge);
						item.setOutline(true);
						item.setOutlineEdge(aBaseEdge);
					}
					vector<TopoDS_Edge> aTarVectorEdges = item.getVector_AllInterseEdge_2d();

					if (aTarVectorEdges.size() > 0)
					{
						for (auto& tarElem : aTarVectorEdges)
						{
							TopoDS_Edge aTarEdge;
							SheetFlattenEdgeData* pTarEdgadata = nullptr;
							quiryEdgeData(tarElem, pTarEdgadata);
							if (pTarEdgadata->isOverlapeEdge())
							{
								continue;
							}



							int index = pTarEdgadata->getSame3DEdgeIndex();
							bool isBend = false;
							if (!(index == -1))
							{
								isBend = elem[index].isBendEdge();
							}
							if (!pTarEdgadata->isBendEdge() && !isBend)
							{
								if (pTarEdgadata->isOutline())
								{
									aTarEdge = pTarEdgadata->getOutlineEdge();
								}
								else {
									pTarEdgadata->getEdge_New2D(aTarEdge);
								}
								gp_Pnt intersection;
								//TrimEdgesAtIntersection1(aBaseEdge, aTarEdge, intersection);
								if (aBaseEdge.IsSame(aTarEdge))
								{
									continue;
								}
								if (areEdgesNearlyParallel(aBaseEdge, aTarEdge, 5.))
								{
									TopoDS_Edge newEdge = CreateEdgeFromClosestEndpoints(aBaseEdge, aTarEdge);
									if (!newEdge.IsNull())
									{
										m_outlindeEdges.emplace_back(newEdge);
									}
								}
								else
								{
									gp_Pnt intersection;
									if (!AreEdgesIntersecting(aBaseEdge, aTarEdge, intersection) ||
										(AreEdgesIntersecting(aBaseEdge, aTarEdge, intersection) && !AreEdgesIntersectingAndEndPoint(aBaseEdge, aTarEdge, intersection)))
									{
										gp_Pnt intersection1 = item.getOutlineIntercetion();
										gp_Pnt intersection2 = pTarEdgadata->getOutlineIntercetion();
										FindIntersectionAndExtend(aBaseEdge, aTarEdge, intersection1, intersection2, intersection);




										//FindIntersectionAndExtend(aBaseEdge, aTarEdge, intersection);
										item.setOutlineIntercetion(intersection);
										pTarEdgadata->setOutlineIntercetion(intersection);
									}
									item.setOutline(true);
									pTarEdgadata->setOutline(true);
									item.setOutlineEdge(aBaseEdge);
									pTarEdgadata->setOutlineEdge(aTarEdge);
								}
							}


						}
					}
				}
			}
		}
	}
}

// 最小二乘法拟合椭圆
EllipseParams FitEllipseFromPoints(const std::vector<gp_Pnt>& points) {
	using namespace Eigen;

	int N1 = points.size();
	//if (N1 < 5) throw std::runtime_error("至少需要5个点进行椭圆拟合");
	double A, B, C, D, E;
	A = 0.00, B = 0.00, C = 0.00, D = 0.00, E = 0.00;
	double x2y2 = 0.0, x1y3 = 0.0, x2y1 = 0.0, x1y2 = 0.0, x1y1 = 0.0, yyy4 = 0.0, yyy3 = 0.0, yyy2 = 0.0, xxx2 = 0.0, xxx1 = 0.0, yyy1 = 0.0, x3y1 = 0.0, xxx3 = 0.0, N = 0.0;
	//for (int i = 0; i < 6; i++)
	for (int i = 0; i < points.size(); i++)
	{
		double xi = points[i].X(), yi = points[i].Y();

		x2y2 += xi * xi * yi * yi;
		x1y3 += xi * yi * yi * yi;
		x2y1 += xi * xi * yi;
		x1y2 += xi * yi * yi;
		x1y1 += xi * yi;
		yyy4 += yi * yi * yi * yi;
		yyy3 += yi * yi * yi;
		yyy2 += yi * yi;
		xxx2 += xi * xi;
		xxx1 += xi;
		yyy1 += yi;
		x3y1 += xi * xi * xi * yi;
		xxx3 += xi * xi * xi;
	}

	N = double(points.size());

	Matrix<double, 5, 5> M1;
	M1 << x2y2, x1y3, x2y1, x1y2, x1y1, x1y3, yyy4, x1y2, yyy3, yyy2, x2y1, x1y2, xxx2, x1y1, xxx1, x1y2, yyy3, x1y1, yyy2, yyy1, x1y1, yyy2, xxx1, yyy1, N;

	VectorXd M2(5);
	M2 << x3y1, x2y2, xxx3, x2y1, xxx2;

	M2 = -M2;

	VectorXd X(5);

	// X = (M1.transpose() * M1).inverse() * M1.transpose() * M2; // 这个公式虽然与下面公式等价，但是由于计算的是病态矩阵，计算时出错

	X = M1.inverse() * M2;


	A = X(0);
	B = X(1);
	C = X(2);
	D = X(3);
	E = X(4);

	///求拟合结果重要参数

	// 计算椭圆长短轴
	double Xp = (A * D - 2 * B * C) / (A * A - 4 * B);
	double Yp = (A * C - 2 * D) / (A * A - 4 * B);
	double theta_r = 0.5 * atan(A / (B - 1));

	double Xc, Yc, theta;
	Xc = -Xp;
	Yc = -Yp;
	theta = -theta_r;

	double numerator = Xp * Xp + A * Xp * Yp + B * Yp * Yp - E;
	if (numerator < 0) numerator = 0;

	double denom_a = cos(theta_r) * cos(theta_r) - A * sin(theta_r) * cos(theta_r) + B * sin(theta_r) * sin(theta_r);
	double denom_b = sin(theta_r) * sin(theta_r) + A * sin(theta_r) * cos(theta_r) + B * cos(theta_r) * cos(theta_r);

	if (fabs(denom_a) < 1e-10) denom_a = (denom_a > 0) ? 1e-10 : -1e-10;
	if (fabs(denom_b) < 1e-10) denom_b = (denom_b > 0) ? 1e-10 : -1e-10;

	double a, b;
	a = sqrt(numerator / denom_a);
	b = sqrt(numerator / denom_b);

	double ratio = b / a; // 轴比
	// 计算主轴终点
	gp_Vec majorAxis(a * cos(theta), a * sin(theta), 0);
	// 计算起始角 & 终止角
	double startAngle = atan2(points.front().Y() - Yc, points.front().X() - Xc);
	double endAngle = atan2(points.back().Y() - Yc, points.back().X() - Xc);

	// **使用参数方程法计算起始角和终止角**
	auto ComputeEllipseAngle = [&](const gp_Pnt& P) -> double {
		double dx = P.X() - Xc;
		double dy = P.Y() - Yc;
		return atan2(
			(dy * cos(theta) - dx * sin(theta)) / b,
			(dx * cos(theta) + dy * sin(theta)) / a
		);
		};
	startAngle = ComputeEllipseAngle(points.front());
	endAngle = ComputeEllipseAngle(points.back());


	return { gp_Pnt(Xc, Yc, 0), majorAxis, ratio, startAngle, endAngle,a,b };

}





void SheetFlattenProcess::AddCurveAsPolyline(const TopoDS_Edge& edge, const string& layer)
{
	if (edge.IsNull()) {
		return;
	}

	auto addCurveFallback = [&]()
	{
		vector<gp_Pnt> points;
		auto appendPoint = [&](const gp_Pnt& point)
		{
			if (points.empty() || points.back().Distance(point) > Precision::Confusion()) {
				points.emplace_back(point);
			}
		};

		try {
			BRepAdaptor_Curve fallbackAdaptor(edge);
			const Standard_Real fallbackFirst = fallbackAdaptor.FirstParameter();
			const Standard_Real fallbackLast = fallbackAdaptor.LastParameter();
			if (std::isfinite(fallbackFirst) && std::isfinite(fallbackLast) &&
				std::abs(fallbackLast - fallbackFirst) > Precision::PConfusion()) {
				appendPoint(fallbackAdaptor.Value(fallbackFirst));

				GCPnts_QuasiUniformDeflection sampler;
				sampler.Initialize(fallbackAdaptor, 0.01);
				for (Standard_Integer i = 1; i <= sampler.NbPoints(); ++i) {
					appendPoint(fallbackAdaptor.Value(sampler.Parameter(i)));
				}

				appendPoint(fallbackAdaptor.Value(fallbackLast));
			}
		}
		catch (const Standard_Failure&) {
			points.clear();
		}

		if (points.size() < 2) {
			TopoDS_Vertex v1 = TopExp::FirstVertex(edge);
			TopoDS_Vertex v2 = TopExp::LastVertex(edge);
			if (!v1.IsNull() && !v2.IsNull()) {
				appendPoint(BRep_Tool::Pnt(v1));
				appendPoint(BRep_Tool::Pnt(v2));
			}
		}

		for (size_t i = 1; i < points.size(); ++i) {
			if (points[i - 1].Distance(points[i]) > Precision::Confusion()) {
				m_line.emplace_back(
					point_t(points[i - 1].X(), points[i - 1].Y()),
					point_t(points[i].X(), points[i].Y()),
					layer);
			}
		}
	};

	try {
		BRepAdaptor_Curve adaptor(edge);
		const Standard_Real first = adaptor.FirstParameter();
		const Standard_Real last = adaptor.LastParameter();
		if (!std::isfinite(first) || !std::isfinite(last) ||
			std::abs(last - first) <= Precision::PConfusion()) {
			addCurveFallback();
			return;
		}

		const GeomAbs_CurveType curveType = adaptor.GetType();
		const gp_Pnt startPnt = adaptor.Value(first);
		const gp_Pnt endPnt = adaptor.Value(last);

		if (curveType == GeomAbs_Line) {
			if (startPnt.Distance(endPnt) > Precision::Confusion()) {
				m_line.emplace_back(
					point_t(startPnt.X(), startPnt.Y()),
					point_t(endPnt.X(), endPnt.Y()),
					layer);
			}
			return;
		}

		if (curveType == GeomAbs_Circle) {
			const gp_Circ circ = adaptor.Circle();
			double startAngle = ElCLib::Parameter(circ, startPnt);
			double endAngle = ElCLib::Parameter(circ, endPnt);
			if (edge.Orientation() == TopAbs_REVERSED) {
				std::swap(startAngle, endAngle);
			}
			startAngle = fmod(startAngle, 2 * M_PI);
			endAngle = fmod(endAngle, 2 * M_PI);
			if (startAngle < 0) startAngle += 2 * M_PI;
			if (endAngle < 0) endAngle += 2 * M_PI;
			m_circleArc.emplace_back(
				point_t(circ.Location().X(), circ.Location().Y()),
				circ.Radius(),
				startAngle * 180.0 / M_PI,
				endAngle * 180.0 / M_PI,
				layer);
			return;
		}

		if (curveType == GeomAbs_Ellipse) {
			const gp_Elips ellipse = adaptor.Ellipse();
			double startAngle = first;
			double endAngle = last;
			if (edge.Orientation() == TopAbs_REVERSED) {
				std::swap(startAngle, endAngle);
			}
			const double majorRadius = ellipse.MajorRadius();
			const double minorRadius = ellipse.MinorRadius();
			if (majorRadius > Precision::Confusion() && minorRadius > Precision::Confusion()) {
				const gp_Vec majorAxis = gp_Vec(ellipse.Position().XDirection()) * majorRadius;
				m_ellipse.emplace_back(
					point_t(ellipse.Location().X(), ellipse.Location().Y()),
					point_t(majorAxis.X(), majorAxis.Y(), majorAxis.Z()),
					minorRadius / majorRadius,
					startAngle,
					endAngle,
					layer);
				return;
			}
		}

		// Keep the fitted B-spline internally, but export a continuous LINE chain.
		// Several downstream DXF viewers used by the application do not render
		// SPLINE entities reliably, which made valid curved edges appear missing.
		addCurveFallback();
	}
	catch (const Standard_Failure& e) {
		std::cerr << "Failed to export curve edge: " << e.GetMessageString() << std::endl;
		addCurveFallback();
	}
	catch (const std::exception& e) {
		std::cerr << "Failed to export curve edge: " << e.what() << std::endl;
		addCurveFallback();
	}
}

bool SheetFlattenProcess::AddCurveAsSpline(const TopoDS_Edge& edge, const string& layer)
{
	if (edge.IsNull()) {
		return false;
	}

	try {
		Standard_Real first = 0.0, last = 0.0;
		TopLoc_Location location;
		Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, location, first, last);
		if (curve.IsNull() || !std::isfinite(first) || !std::isfinite(last) ||
			std::abs(last - first) <= Precision::PConfusion()) {
			return false;
		}

		if (!location.IsIdentity()) {
			Handle(Geom_Geometry) transformed = curve->Transformed(location.Transformation());
			curve = Handle(Geom_Curve)::DownCast(transformed);
			if (curve.IsNull()) {
				return false;
			}
		}

		Handle(Geom_BSplineCurve) bspline = Handle(Geom_BSplineCurve)::DownCast(curve);
		if (bspline.IsNull()) {
			Handle(Geom_TrimmedCurve) trimmed = Handle(Geom_TrimmedCurve)::DownCast(curve);
			if (!trimmed.IsNull()) {
				bspline = Handle(Geom_BSplineCurve)::DownCast(trimmed->BasisCurve());
			}
		}
		if (bspline.IsNull() || bspline->IsRational()) {
			return false;
		}

		Handle(Geom_BSplineCurve) exportSpline =
			Handle(Geom_BSplineCurve)::DownCast(bspline->Copy());
		if (exportSpline.IsNull()) {
			return false;
		}

		const double tol = Precision::PConfusion();
		const double firstParam = exportSpline->FirstParameter();
		const double lastParam = exportSpline->LastParameter();
		if (first > firstParam + tol || last < lastParam - tol) {
			exportSpline->Segment(first, last);
		}

		vector<double> knots;
		for (Standard_Integer i = 1; i <= exportSpline->NbKnots(); ++i) {
			const double knot = exportSpline->Knot(i);
			const Standard_Integer multiplicity = exportSpline->Multiplicity(i);
			for (Standard_Integer repeat = 0; repeat < multiplicity; ++repeat) {
				knots.emplace_back(knot);
			}
		}

		vector<point_t> controlPoints;
		controlPoints.reserve(exportSpline->NbPoles());
		for (Standard_Integer i = 1; i <= exportSpline->NbPoles(); ++i) {
			const gp_Pnt pole = exportSpline->Pole(i);
			controlPoints.emplace_back(pole.X(), pole.Y(), pole.Z());
		}

		if (knots.empty() || controlPoints.size() < 2) {
			return false;
		}

		int flags = 8; // planar spline
		if (exportSpline->IsClosed()) {
			flags |= 1;
		}
		if (exportSpline->IsPeriodic()) {
			flags |= 2;
		}

		m_spline.emplace_back(
			static_cast<int>(exportSpline->Degree()),
			static_cast<int>(knots.size()),
			static_cast<int>(controlPoints.size()),
			0,
			flags,
			knots,
			controlPoints,
			layer);
		return true;
	}
	catch (const Standard_Failure& e) {
		std::cerr << "Failed to export B-spline edge: " << e.GetMessageString() << std::endl;
		return false;
	}
}

void SheetFlattenProcess::ToInfo_DXF(const TopoDS_Edge& edge, const int& edgeType, const string& layer, const double rotateAngle)
{
	if (edge.IsNull()) {
		return;
	}

	if (edgeType == DiscreteLine) {
		AddCurveAsPolyline(edge, layer);
		return;
	}
	if (edgeType == BSplineCurve) {
		if (!AddCurveAsSpline(edge, layer)) {
			AddCurveAsPolyline(edge, layer);
		}
		return;
	}
	point_t startPoint, endPoint, center;
	Standard_Real radius = 0.0, startAngle = 0.0, endAngle = 0.0;
	bool falg = ExtractEdgeInfo(edge, startPoint, endPoint, center, radius, startAngle, endAngle, edgeType, rotateAngle);
	if (edgeType == LineCurve)
	{
		if (falg) {
			m_line.emplace_back(startPoint, endPoint, layer);
		}
		else {
			AddCurveAsPolyline(edge, layer);
		}
	}
	else if (edgeType == CircleCurve)
	{
		if (falg) {
			m_circleArc.emplace_back(center, radius, startAngle, endAngle, layer);
		}
		else {
			AddCurveAsPolyline(edge, layer);
		}
	}
	else if (edgeType == EclipseCurve)
	{
		if (falg)
		{
			m_ellipse.emplace_back(center, m_PointM, m_ratio, startAngle, endAngle, layer);
		}
		else
		{
			AddCurveAsPolyline(edge, layer);
		}
	}
	else
	{
		AddCurveAsPolyline(edge, layer);
	}
}

void SheetFlattenProcess::check()
{
	TopoDS_Compound aCompound;
	BRep_Builder aBuilder;
	aBuilder.MakeCompound(aCompound);
	BRepBuilderAPI_MakeWire wireBuilder;
	int edgeType = -1;
	m_line.clear();
	m_circle.clear();
	m_circleArc.clear();
	m_spline.clear();
	m_ellipse.clear();
	m_bendLine.clear();   // 折弯线虚线，每次 check() 重建
	m_text.clear();       // 折弯角度文字标注，每次 check() 重建
	for (auto& elem : m_outlindeEdges)
	{
		ToInfo_DXF(elem, 0, "外轮廓线", 0);
		aBuilder.Add(aCompound, elem);
	}
	for (auto& elem : m_EdgeData)
	{
		for (auto& item : elem)
		{
			/*set<TopoDS_Edge> sameFaceEdges;
			item.getSet_sameFaceEdges_2d(sameFaceEdges);
			for (auto& iiii : sameFaceEdges)
			{
				SheetFlattenEdgeData* elemEdge = nullptr;
				quiryEdgeData(iiii, elemEdge);
				int i = 0;
			}*/
			TopoDS_Edge edge;
			vector<TopoDS_Edge> aEdges;
			edgeType = item.GetCurveType();
			//if (item.getOverlapeOutlineEdge(edge))
			//{
			//	if (edge.IsNull()) {
			//		std::cerr << "Invalid edge detected!" << std::endl;
			//	}
			//	ToInfo_DXF(edge, startPoint, endPoint, center, radius, startAngle, endAngle, edgeType, "外轮廓线");
			//	aBuilder.Add(aCompound, edge);
			//	//wireBuilder.Add(edge);
			//}
			if (item.isOutline())
			{
				edge = item.getOutlineEdge();
				if (edge.IsNull()) {
					std::cerr << "Invalid edge detected!" << std::endl;
				}
				ToInfo_DXF(edge, edgeType, "外轮廓线", item.getRotateAngle());
				aBuilder.Add(aCompound, edge);
				//wireBuilder.Add(edge);
			}
			if (item.getVectorEdge_New2D(aEdges))
			{
				int j = 0;
				if (item.isAddWrapAngleEdge())
				{
					j = aEdges.size() - 1;
				}
				else
				{
					j = aEdges.size();
				}
				for (int i = 0; i < aEdges.size(); i++)
				{
					if (i == 0)
					{
						if (item.isHaveMidEdge())
						{
							// aEdges[0] = ComputeMiddleEdge(原始折弯边, 移动后轮廓边)
							// 这条几何中线就是折弯线的标注位置，用虚线+角度文字代替原来的"辅助线"
							AddBendAnnotation(aEdges[i], item);
						}
						else
						{
							// 普通展开边保持 "0" 图层（绿色），非轮廓线
							ToInfo_DXF(aEdges[i], edgeType, "0", item.getRotateAngle());
						}
					}
					else
					{
						ToInfo_DXF(aEdges[i], edgeType, "0", item.getRotateAngle());
					}
					aBuilder.Add(aCompound, aEdges[i]);
				}
				//for (auto& it : aEdges)
				//{
				//	//ToInfo_DXF(it, startPoint, endPoint, center, radius, startAngle, endAngle, edgeType, "0");
				//	aBuilder.Add(aCompound, it);
				//	//wireBuilder.Add(it);
				//
				//}
			}
			else
			{
				// getVectorEdge_New2D 返回 false：边尚未经过 processBending 处理，
				// 位置未到位，不适合添加折弯标注，按普通边输出（"0" 图层，绿色）
				for (auto& it : aEdges)
				{
					ToInfo_DXF(it, edgeType, "0", item.getRotateAngle());
					aBuilder.Add(aCompound, it);
				}
			}
		}
		//FlattenFace::BuildDocStd(aCompound);
		if (wireBuilder.IsDone())
		{
			//TopoDS_Wire wire = wireBuilder.Wire();
			//aBuilder.Add(aCompound, wire);
		}
		//wireBuilder = BRepBuilderAPI_MakeWire();
	}
#ifdef SHEETFLATTEN_DEBUG_EXPORT
	FlattenFace::BuildDocStd(aCompound);
#endif
}

// 为一条折弯边生成虚线条目（m_bendLine）和角度文字标注（m_text）
// 折弯角度 = 180° - 两面法向量夹角(deg)，方向 = isNegativeBend() → ↓，否则 → ↑
void SheetFlattenProcess::AddBendAnnotation(const TopoDS_Edge& edge, const SheetFlattenEdgeData& item)
{
	// midEdge 是 B-spline 曲线，不能用 FirstVertex/LastVertex 取几何端点，
	// 必须通过曲线参数取实际起终点坐标
	Standard_Real first, last;
	Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);
	if (curve.IsNull()) return;

	gp_Pnt p1, p2;
	curve->D0(first, p1);
	curve->D0(last, p2);

	point_t sp(p1.X(), p1.Y());
	point_t ep(p2.X(), p2.Y());

	// 将折弯线写入 m_bendLine，SaveDxf 里用 DASHED 线型写出
	m_bendLine.emplace_back(sp, ep, "折弯线");

	// ── 文字公共参数 ──────────────────────────────────────────────────
	const double textHeight = 2.5;
	double dx = p2.X() - p1.X();
	double dy = p2.Y() - p1.Y();
	double len = sqrt(dx * dx + dy * dy);
	if (len < 1e-9) return;

	// 折弯线法向（逆时针旋转 90°）
	double nx = -dy / len * textHeight * 1.5;
	double ny = dx / len * textHeight * 1.5;
	// 折弯线文字旋转角
	double rotRad = atan2(dy, dx);
	if (rotRad < -M_PI * 0.5) rotRad += M_PI;
	if (rotRad > M_PI * 0.5) rotRad -= M_PI;

	// ── P1: 折弯角度 + 方向（折弯线上方） ───────────────────────────
	double angleRad = item.getAngle();
	if (angleRad > M_PI) angleRad = 2.0 * M_PI - angleRad;
	int bendDeg = (int)round(180.0 - angleRad * 180.0 / M_PI);
	if (bendDeg < 0)   bendDeg = 0;
	if (bendDeg > 180) bendDeg = 180;

	// DXF Unicode 转义：\U+2193=↓，\U+2191=↑；%%d=度符号
	const std::string dir = item.isNegativeBend() ? "\\U+53CD\\U+6298" /* 反折 */ : "\\U+6B63\\U+6298" /* 正折 */;
	std::string angleTxt = std::to_string(bendDeg) + "%%d " + dir;

	point_t abovePos(p1.X() + dx * 0.5 + nx,
		p1.Y() + dy * 0.5 + ny);
	m_text.emplace_back(abovePos, angleTxt, textHeight, rotRad, "折弯线");

	// ── P3: 折弯线长度（折弯线下方）─────────────────────────────────
	// 原来从 midEdge B-spline 端点距离计算长度，误差大：
	//   midEdge = ComputeMiddleEdge(原始折弯边, 移动后边)，是两者的几何中线，
	//   其端点距离 ≠ 实际折弯段长度。
	// 修正：用 getEdge_Index2D() 取原始 2D 折弯边，用 BRepGProp 计算真实长度。
	double bendLen = 0.0;
	{
		TopoDS_Edge idxEdge = item.getEdge_Index2D();
		if (!idxEdge.IsNull()) {
			GProp_GProps props;
			BRepGProp::LinearProperties(idxEdge, props);
			bendLen = props.Mass();
		}
	}
	std::ostringstream lenOss;
	lenOss << std::fixed << std::setprecision(1) << bendLen;

	point_t belowPos(p1.X() + dx * 0.5 - nx,
		p1.Y() + dy * 0.5 - ny);
	m_text.emplace_back(belowPos, lenOss.str(), textHeight, rotRad, "折弯线");
}

// 根据最终几何数据计算所有尺寸标注，在 generate() 最后一次 check() 之后调用
void SheetFlattenProcess::ComputeDimensions()
{
	m_dimLinear.clear();
	m_dimRadial.clear();

	const double dimOffset = 6.0;
	const double dimSpacing = 7.0;
	const double textHeight = 2.5;
	const std::string& dimLayer = "尺寸标注";

	// ── ① 包围盒 ────────────────────────────────────────────────────
	// m_line：所有直线段（CUT 轮廓 + 其他），已完整覆盖零件边界
	// m_circleArc：用 center ± radius 计算实际弧范围
	// m_bendLine：折弯参考线在零件内部，不扩大包围盒，无需遍历
	double xmin = std::numeric_limits<double>::max();
	double xmax = std::numeric_limits<double>::lowest();
	double ymin = std::numeric_limits<double>::max();
	double ymax = std::numeric_limits<double>::lowest();

	auto expand = [&](double x, double y) {
		xmin = std::min(xmin, x); xmax = std::max(xmax, x);
		ymin = std::min(ymin, y); ymax = std::max(ymax, y);
		};
	for (const auto& l : m_line) {
		expand(std::get<0>(l).x, std::get<0>(l).y);
		expand(std::get<1>(l).x, std::get<1>(l).y);
	}
	for (const auto& arc : m_circleArc) {
		const point_t& c = std::get<0>(arc);
		double r = std::get<1>(arc);
		expand(c.x - r, c.y - r);
		expand(c.x + r, c.y + r);
	}
	if (xmin > xmax || ymin > ymax) return;

	// ── P2: 外轮廓关键折角点坐标 (X,Y)───────────────────────────────
	// 只在真正的折角点（相邻两段边方向夹角 > 15°）写坐标，避免直线段端点刷屏
	{
		// 收集 "外轮廓线" 图层所有线段端点，记录每个端点连接的单位方向向量
		std::map<std::pair<int, int>, std::vector<std::pair<double, double>>> ptDirs;
		std::map<std::pair<int, int>, point_t> ptCoords;

		auto ptKey = [](const point_t& p) -> std::pair<int, int> {
			return { (int)std::round(p.x * 100), (int)std::round(p.y * 100) };
			};

		for (const auto& l : m_line) {
			if (std::get<2>(l) != "外轮廓线") continue;
			const point_t& p1 = std::get<0>(l);
			const point_t& p2 = std::get<1>(l);
			double dx = p2.x - p1.x, dy = p2.y - p1.y;
			double len = std::sqrt(dx * dx + dy * dy);
			if (len < 1e-9) continue;
			double ux = dx / len, uy = dy / len;
			auto k1 = ptKey(p1), k2 = ptKey(p2);
			ptCoords[k1] = p1; ptCoords[k2] = p2;
			ptDirs[k1].emplace_back(ux, uy);  // p1 处，方向朝 p2
			ptDirs[k2].emplace_back(-ux, -uy);  // p2 处，方向朝 p1
		}

		const double coordTextH = textHeight * 0.8;
		const double cornerThreshDeg = 15.0;
		const double cosThresh = std::cos(cornerThreshDeg * M_PI / 180.0);
		const double textOffset = coordTextH * 2.5;

		for (const auto& kv : ptDirs) {
			const auto& dirs = kv.second;
			if (dirs.size() < 2) continue; // 悬空端点，跳过

			// 找所有方向对中夹角最大的那对（余弦最小）
			double minCos = 1.0;
			for (size_t a = 0; a < dirs.size(); ++a)
				for (size_t b = a + 1; b < dirs.size(); ++b)
					minCos = std::min(minCos,
						dirs[a].first * dirs[b].first + dirs[a].second * dirs[b].second);

			// 余弦 > cosThresh → 夹角 < 15°，直线延伸，不是折角，跳过
			if (minCos > cosThresh) continue;

			const point_t& p = ptCoords[kv.first];

			// 偏移方向：所有连接方向的反向合向量（指向外侧，远离零件）
			double ox = 0, oy = 0;
			for (const auto& d : dirs) { ox -= d.first; oy -= d.second; }
			double ol = std::sqrt(ox * ox + oy * oy);
			if (ol < 1e-9) { ox = 0; oy = 1; }
			else { ox /= ol; oy /= ol; }

			std::ostringstream oss;
			oss << "(" << std::fixed << std::setprecision(1) << p.x
				<< "," << std::setprecision(1) << p.y << ")";

			m_text.emplace_back(
				point_t(p.x + ox * textOffset, p.y + oy * textOffset),
				oss.str(), coordTextH, 0.0, "尺寸标注");
		}
	}

	// ── ② 折弯段长度标注（水平方向，在图形下方第一层）──────────────
	// 收集折弯线中点 X，排序去重后与包围盒左右边界合并，形成分段点列
	std::vector<double> segXs;
	for (const auto& b : m_bendLine) {
		double mx = (std::get<0>(b).x + std::get<1>(b).x) / 2.0;
		segXs.push_back(mx);
	}
	std::sort(segXs.begin(), segXs.end());
	// 相距 < 0.5 视为同一折弯线，去重
	segXs.erase(
		std::unique(segXs.begin(), segXs.end(),
			[](double a, double b) { return std::fabs(a - b) < 0.5; }),
		segXs.end());

	std::vector<double> allXs;
	allXs.push_back(xmin);
	for (double x : segXs)
		if (x > xmin + 0.5 && x < xmax - 0.5) // 过滤贴近边界的
			allXs.push_back(x);
	allXs.push_back(xmax);

	double segDimY = ymin - dimOffset; // 折弯段标注线 Y 坐标
	for (size_t i = 0; i + 1 < allXs.size(); ++i) {
		double x1 = allXs[i], x2 = allXs[i + 1];
		if (std::fabs(x2 - x1) < 0.1) continue;
		m_dimLinear.emplace_back(
			point_t(x1, ymin), point_t(x2, ymin),
			segDimY, 0.0, dimLayer);
	}

	// ── ③ 总宽标注（水平，在折弯段标注再下方一层）───────────────────
	// 若只有一个折弯段（等于总宽），则跳过避免重复
	if (allXs.size() > 2) {
		double totalWidthDimY = segDimY - dimSpacing;
		m_dimLinear.emplace_back(
			point_t(xmin, ymin), point_t(xmax, ymin),
			totalWidthDimY, 0.0, dimLayer);
	}

	// ── ④ 总高标注（垂直，在图形右侧）──────────────────────────────
	double totalHeightDimX = xmax + dimOffset;
	m_dimLinear.emplace_back(
		point_t(xmax, ymin), point_t(xmax, ymax),
		totalHeightDimX, 90.0, dimLayer);

	// ── ⑤ 圆弧：半径标注 + 弧长文字 ─────────────────────────────────
	// m_circleArc: tuple<center, radius, startAngle_deg, endAngle_deg, layer>
	for (const auto& arc : m_circleArc) {
		const point_t& center = std::get<0>(arc);
		double radius = std::get<1>(arc);
		double startDeg = std::get<2>(arc);
		double endDeg = std::get<3>(arc);
		if (radius < 1e-9) continue;

		// 引线箭头落在弧的中点（起止角平均值处）
		double midAngleDeg = (startDeg + endDeg) / 2.0;
		double midAngleRad = midAngleDeg * M_PI / 180.0;
		point_t ptOnArc(center.x + radius * std::cos(midAngleRad),
			center.y + radius * std::sin(midAngleRad));

		// 半径标注
		m_dimRadial.emplace_back(center, ptOnArc, radius, dimLayer);

		// 弧长 = R × |角度跨度(rad)|
		double spanRad = std::fabs(endDeg - startDeg) * M_PI / 180.0;
		double arcLen = radius * spanRad;

		// 弧长文字放在弧的外侧
		point_t textPos(center.x + (radius + textHeight * 3.0) * std::cos(midAngleRad),
			center.y + (radius + textHeight * 3.0) * std::sin(midAngleRad));
		std::ostringstream oss;
		oss << std::fixed << std::setprecision(1) << arcLen;
		m_text.emplace_back(textPos, "L=" + oss.str(), textHeight, 0.0, dimLayer);
	}
}


double CalculateEdgeDistance(const TopoDS_Edge& edge1, const TopoDS_Edge& edge2) {
	// 提取两条边的几何曲线
	TopoDS_Vertex v1_1 = TopExp::FirstVertex(edge1);
	TopoDS_Vertex v1_2 = TopExp::LastVertex(edge1);
	gp_Pnt p1_1 = BRep_Tool::Pnt(v1_1);
	gp_Pnt p1_2 = BRep_Tool::Pnt(v1_2);

	// 获取第二条边的两个端点
	TopoDS_Vertex v2_1 = TopExp::FirstVertex(edge2);
	TopoDS_Vertex v2_2 = TopExp::LastVertex(edge2);
	gp_Pnt p2_1 = BRep_Tool::Pnt(v2_1);
	gp_Pnt p2_2 = BRep_Tool::Pnt(v2_2);

	gp_Vec base(p1_1, p1_2);
	gp_Vec tar(p1_1, p2_1);
	gp_Vec tar1(p1_1, p2_2);


	gp_Vec crossProduct = tar.Crossed(base);
	double distance = crossProduct.Magnitude() / base.Magnitude();

	gp_Vec crossProduct1 = tar1.Crossed(base);
	double distance1 = crossProduct1.Magnitude() / base.Magnitude();

	if (distance > distance1)
	{
		return distance1;
	}
	return distance;
}

// 方法二：基于单位向量判断方向一致
bool AreVectorsSameDirectionNormalized(const gp_Vec& vec1, const gp_Vec& vec2) {
	gp_Vec normVec1 = vec1.Normalized();
	gp_Vec normVec2 = vec2.Normalized();
	double diff = (normVec1 - normVec2).Magnitude();
	return diff < 1e-6; // 使用小误差值判断相等
}



// 计算两条线段的顺时针夹角
double CalculateEdgeClockwiseAngle(const TopoDS_Edge& edge1, const TopoDS_Edge& edge2, const gp_Dir& referenceAxis) {
	// 计算两线段的方向向量

	TopoDS_Vertex v1_1 = TopExp::FirstVertex(edge1);
	TopoDS_Vertex v1_2 = TopExp::LastVertex(edge1);
	gp_Pnt p1 = BRep_Tool::Pnt(v1_1);
	gp_Pnt p2 = BRep_Tool::Pnt(v1_2);

	// 获取第二条边的两个端点
	TopoDS_Vertex v2_1 = TopExp::FirstVertex(edge2);
	TopoDS_Vertex v2_2 = TopExp::LastVertex(edge2);
	gp_Pnt q1 = BRep_Tool::Pnt(v2_1);
	gp_Pnt q2 = BRep_Tool::Pnt(v2_2);

	gp_Vec vec1(p1, p2);
	gp_Vec vec2(q1, q2);

	// 计算标准夹角
	double dotProduct = vec1 * vec2;
	double magnitudeProduct = vec1.Magnitude() * vec2.Magnitude();
	double angle = acos(dotProduct / magnitudeProduct); // 返回值在 [0, π]

	// 使用叉乘判断方向
	gp_Vec crossProduct = vec1.Crossed(vec2); // vec1 × vec2
	double direction = crossProduct * gp_Vec(referenceAxis); // 点积判断方向

	// 如果方向为负，则夹角是顺时针，否则是逆时针
	if (direction < 0) {
		angle = 2 * M_PI - angle; // 转为顺时针方向
	}

	return angle; // 返回值范围 [0, 2π]
}



// 计算两个向量之间的顺时针夹角（以轴为参考）
double CalculateClockwiseAngle(const gp_Vec& vec1, const gp_Vec& vec2, const gp_Dir& referenceAxis) {
	// 计算标准夹角
	double dotProduct = vec1 * vec2;
	double magnitudeProduct = vec1.Magnitude() * vec2.Magnitude();
	//double angle = acos(dotProduct / magnitudeProduct); // 返回值在 [0, π]
	double angle = std::atan2(vec1.Crossed(vec2).Magnitude(), vec1.Dot(vec2));
	double baseAngle = angle;
	// 使用叉乘判断方向
	gp_Vec crossProduct = vec1.Crossed(vec2); // vec1 × vec2
	double direction = crossProduct * gp_Vec(referenceAxis); // 点积判断方向

	// 如果方向为负，则夹角是顺时针，否则是逆时针
	if (direction < 0) {
		angle = 2 * M_PI - angle; // 转为顺时针方向
	}
	if (fabs(angle - M_PI) < 1e-2)
	{
		return 0.;
	}
	else if (fabs(angle - 0.) < 1e-2)
	{
		return M_PI;
	}
	else if (angle > M_PI)
	{
		angle = 3 * M_PI - angle;
	}
	else if (angle < M_PI)
	{
		angle = M_PI - angle;
	}

	return angle; // 返回值范围 [0, 2π]
}

// 将一条线以原点为中心旋转一定角度
TopoDS_Edge RotateEdge(const TopoDS_Edge& edge, double angleInDegrees) {
	// 将角度从度转换为弧度
	double angleInRadians = angleInDegrees;// * M_PI / 180.0;

	// 定义旋转轴（以原点为中心，沿 Z 轴旋转）
	gp_Ax1 rotationAxis(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1));

	// 创建旋转变换
	gp_Trsf rotationTransform;
	rotationTransform.SetRotation(rotationAxis, angleInRadians);

	// 应用变换到边
	BRepBuilderAPI_Transform transformer(edge, rotationTransform);
	return TopoDS::Edge(transformer.Shape());
}




// 平移第二条 Edge 到第一条 Edge 的位置，并使其完全重合
bool AlignEdges(const TopoDS_Edge& edge1, const TopoDS_Edge& edge2, gp_Trsf& trsf) {
	// 提取第一条 Edge 的起点和终点
	Standard_Real firstParam1, lastParam1;
	Handle(Geom_Curve) curve1 = BRep_Tool::Curve(edge1, firstParam1, lastParam1);
	if (curve1.IsNull()) return false; // 如果曲线为空，返回 false
	gp_Pnt startPnt1, endPnt1;
	curve1->D0(firstParam1, startPnt1);
	curve1->D0(lastParam1, endPnt1);

	// 提取第二条 Edge 的起点和终点
	Standard_Real firstParam2, lastParam2;
	Handle(Geom_Curve) curve2 = BRep_Tool::Curve(edge2, firstParam2, lastParam2);
	if (curve2.IsNull()) return false; // 如果曲线为空，返回 false
	gp_Pnt startPnt2, endPnt2;
	curve2->D0(firstParam2, startPnt2);
	curve2->D0(lastParam2, endPnt2);

	// 计算两条线段的方向向量并归一化
	gp_Vec dir1(startPnt1, endPnt1);
	gp_Vec dir2(startPnt2, endPnt2);

	if (dir1.Magnitude() == 0 || dir2.Magnitude() == 0) return false; // 避免零长度线段
	dir1.Normalize();
	dir2.Normalize();

	// 计算起点的平移向量
	gp_Vec translationVector(startPnt2, startPnt1);
	// 计算方向向量的点积，判断是否反向
	Standard_Real dotProduct = dir1 * dir2;
	if (std::abs(dotProduct - 1.0) > 0.2) {
		// 如果方向相反，则旋转第二条线段
		//gp_Ax1 rotationAxis(startPnt2, gp_Vec(0, 0, 1)); // 使用一个固定的旋转轴
		//gp_Trsf rotation;
		//rotation.SetRotation(rotationAxis, M_PI); // 旋转180度
		//curve2->Transform(rotation);
		//dir2 = dir2.Reversed();
		gp_Vec translationVector1(startPnt2, endPnt1);
		translationVector = translationVector1;
	}

	// 再次检查方向是否一致
	//if (dir1 * dir2 < 0.999) return false; // 如果方向仍不一致，返回 false



	// 构建平移变换
	trsf.SetTranslation(translationVector);

	// 合并旋转和平移变换
	/*gp_Trsf combinedTransform = trsf;
	if (dotProduct < 0.999) {
		combinedTransform.Multiply(trsf);
	}*/

	//trsf = combinedTransform;

	return true;
}


// 平移第二条 Edge 到第一条 Edge 的位置
bool AlignEdges1(const TopoDS_Edge& edge1, const TopoDS_Edge& edge2, gp_Trsf& trsf) {
	// 提取第一条 Edge 的起点和终点
	Standard_Real firstParam1, lastParam1;
	Handle(Geom_Curve) curve1 = BRep_Tool::Curve(edge1, firstParam1, lastParam1);
	if (curve1.IsNull()) return false; // 如果曲线为空，返回 false
	gp_Pnt startPnt1, endPnt1;
	curve1->D0(firstParam1, startPnt1);
	curve1->D0(lastParam1, endPnt1);

	// 提取第二条 Edge 的起点和终点
	Standard_Real firstParam2, lastParam2;
	Handle(Geom_Curve) curve2 = BRep_Tool::Curve(edge2, firstParam2, lastParam2);
	if (curve2.IsNull()) return false; // 如果曲线为空，返回 false
	gp_Pnt startPnt2, endPnt2;
	curve2->D0(firstParam2, startPnt2);
	curve2->D0(lastParam2, endPnt2);

	// 计算两条线段的方向向量并归一化
	gp_Vec dir1(startPnt1, endPnt1);
	gp_Vec dir2(startPnt2, endPnt2);

	if (dir1.Magnitude() == 0 || dir2.Magnitude() == 0) return false; // 避免零长度线段
	dir1.Normalize();
	dir2.Normalize();


	gp_Vec translationVector;


	// 计算点积判断方向是否一致
	Standard_Real dotProduct = dir1 * dir2;
	if (dotProduct > 0.999)
	{
		gp_Vec tempRanslationVector(startPnt2, startPnt1);
		translationVector = tempRanslationVector;
	}
	else
	{
		gp_Vec tempRanslationVector(endPnt2, startPnt1);
		translationVector = tempRanslationVector;
	}
	// 构建平移变换
	trsf.SetTranslation(translationVector);


	return true;
}

bool SheetFlattenProcess::adjustEdgePositions(vector<SheetFlattenEdgeData>& baseGroup, vector<SheetFlattenEdgeData>& targetGroup)
{
	gp_Vec moveVec;

	for (auto& base : baseGroup) {
		for (auto& target : targetGroup) {
			if (target.isTypesetting() || base.isTypesetting()) continue;
			if (!AreEdgesSameEndpoints(base.getEdge_3d(), target.getEdge_3d())) continue;
			if (base.getEdge_Index2D().IsSame(target.getEdge_Index2D())) continue;
			if (!areSameSide(base, baseGroup) || !areSameSide(target, targetGroup)) continue;
			rotateEdgeToAlign(&base, &target, targetGroup);
			base.setTypesetting(true);
			target.setTypesetting(true);
			check();
			gp_Trsf translation;
			if (!AlignEdges(base.getEdge_Old2D(), target.getEdge_Old2D(), translation)) {
				continue;
			}

			for (auto& elem : targetGroup) {
				TopoDS_Edge newEdge = translateEdge(elem.getEdge_Old2D(), translation);
				elem.setEdge_Old2D(newEdge);
			}
			check();


			TopoDS_Edge oldBase, oldTarget;
			oldBase = base.getEdge_Old2D();
			oldTarget = target.getEdge_Old2D();
			double distance = 5;
			double totalDistance = distance;

			calculateEdgeVec(target, target.getface(), moveVec);
			gp_Vec translationVec = moveVec * distance;
			gp_Trsf aTranslation;
			aTranslation.SetTranslation(translationVec);

			while (AreEdgesIntersecting(oldBase, oldTarget, 1e-2))
			{
				oldTarget = translateEdge(oldTarget, aTranslation);
				totalDistance += distance;
				translationVec = moveVec * distance;
				aTranslation.SetTranslation(translationVec);
			}

			translationVec = moveVec * totalDistance;
			aTranslation.SetTranslation(translationVec);
			for (auto& elem : targetGroup) {
				TopoDS_Edge newEdge = translateEdge(elem.getEdge_Old2D(), aTranslation);
				elem.setEdge_Old2D(newEdge);
			}


			TopoDS_Compound aCompound;
			BRep_Builder aBuilder;
			aBuilder.MakeCompound(aCompound);
			for (auto& elem : targetGroup)
			{
				aBuilder.Add(aCompound, elem.getEdge_Old2D());
			}
			for (auto& elem : baseGroup)
			{
				aBuilder.Add(aCompound, elem.getEdge_Old2D());
			}

#ifdef SHEETFLATTEN_DEBUG_EXPORT
			FlattenFace::BuildDocStd(aCompound);
#endif
			// 检测并处理交叉情况
			gp_Pnt intersection;
			for (auto& base1 : baseGroup) {
				for (auto& target1 : targetGroup) {
					TopoDS_Edge baseEdge = base1.getEdge_Old2D();
					TopoDS_Edge tarEdge = target1.getEdge_Old2D();

					if (!AreEdgesParallel(baseEdge, tarEdge)) {
						if (AreEdgesIntersecting(baseEdge, tarEdge, intersection)) {
							if (!adjustEdgePositions(baseGroup, targetGroup)) {
								return false;
							}
						}
					}
				}
			}
			check();
			return true; // 当前对齐成功
		}
	}
	return false; // 没有任何排版成功
}


void SheetFlattenProcess::rotateEdgeToAlign(SheetFlattenEdgeData* baseEdgeData, SheetFlattenEdgeData* tarEdgeData, vector<SheetFlattenEdgeData>& targetGroup)
{
	gp_Dir standard(0, 0, 1);
	gp_Vec baseVec, tarVec;

	// 计算基准边和目标边的方向向量
	calculateEdgeVec(*baseEdgeData, baseEdgeData->getface(), baseVec);
	calculateEdgeVec(*tarEdgeData, tarEdgeData->getface(), tarVec);

	// 计算旋转角度
	double angle = CalculateClockwiseAngle(baseVec, tarVec, standard);

	// 如果角度接近 0，则不需要旋转
	if (fabs(angle) <= 1e-2) return;

	// 定义旋转轴（以原点为中心，沿 Z 轴旋转）
	gp_Ax1 rotationAxis(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1));

	// 计算旋转变换矩阵
	gp_Trsf rotation;
	rotation.SetRotation(rotationAxis, angle);

	// 应用旋转变换到所有目标边
	for (auto& elem : targetGroup) {
		TopoDS_Edge newEdge = translateEdge(elem.getEdge_New2D(), rotation);
		elem.setEdge_Old2D(newEdge);
		elem.setRotateAngle(angle);
	}
}



void SheetFlattenProcess::addWrapAngleAndLayout()
{
	/********************* ❶  重新排列组的处理顺序 ************************/
	// 先收集所有组指针，并根据组内是否含 SplitEdge 做两段式分发
	std::vector<std::vector<SheetFlattenEdgeData>*> splitGroups;
	std::vector<std::vector<SheetFlattenEdgeData>*> normalGroups;

	for (auto& group : m_EdgeData)
	{
		bool hasSplit = std::any_of(group.begin(), group.end(),
			[](const SheetFlattenEdgeData& e) { return e.isSplitEdge(); });
		(hasSplit ? splitGroups : normalGroups).push_back(&group);
	}

	// 按“Split 组 → 普通组”的次序拼接
	std::vector<std::vector<SheetFlattenEdgeData>*> orderedGroups;
	orderedGroups.reserve(m_EdgeData.size());
	orderedGroups.insert(orderedGroups.end(), splitGroups.begin(), splitGroups.end());
	orderedGroups.insert(orderedGroups.end(), normalGroups.begin(), normalGroups.end());

	/********************* ❷  原有主循环，改为遍历 orderedGroups **********/
	std::unordered_set<std::vector<SheetFlattenEdgeData>*> processedGroups;
	std::queue<std::vector<SheetFlattenEdgeData>*>          queueGroup;
	int numProcess = 0;

	for (size_t idx = 0; idx < orderedGroups.size(); ++idx)
	{
		// 若队列被动态插入，则优先取队列（维持旧逻辑）
		std::vector<SheetFlattenEdgeData>* pBaseGroup =
			queueGroup.empty() ? orderedGroups[idx] : queueGroup.front();

		if (!queueGroup.empty())
		{
			queueGroup.pop();
			--idx;                   // 保持 idx 指向当前位置
		}

		if (processedGroups.count(pBaseGroup))  continue;   // 已处理 → 跳过

		/********************* ❸  组内遍历：SplitEdge 优先 **************/
		// 先处理 SplitEdge，再处理普通边，两次循环即可
		auto handleEdges = [&](bool wantSplit)
			{
				for (auto& base : *pBaseGroup)
				{
					if (base.isProcessWrapAngle()) continue;
					if (base.isSplitEdge() != wantSplit) continue;  // 按需跳过

					for (auto& targetGroup : m_EdgeData)
					{
						if (&targetGroup == pBaseGroup ||
							processedGroups.count(&targetGroup))   continue;

						// 若该 targetGroup 已经在队列里，避免重复
						bool inQueue = false;
						{
							std::queue<std::vector<SheetFlattenEdgeData>*> tmp = queueGroup;
							while (!tmp.empty() && !inQueue)
							{
								if (tmp.front() == &targetGroup) inQueue = true;
								tmp.pop();
							}
						}
						if (inQueue) continue;

						bool hasProcessedPair = false;  // 标记是否成功处理边对

						// *** 组内再 SplitEdge 优先 ***
						for (auto& target : targetGroup)
						{
							if (target.isProcessWrapAngle() ||
								!AreEdgesSameEndpoints(base.getEdge_3d(), target.getEdge_3d()) ||
								(target.isSplitEdge() != wantSplit))     // Split 匹配
								continue;

							// 计算夹角
							double faceAngle = 0.0;
							CalculateAngleBetweenFaces(base.getface(), target.getface(), faceAngle);

							// 更新属性
							base.setAngle(faceAngle);
							base.setProcessWrapAngle(true);

							target.setProcessWrapAngle(true);
							target.setWrapAngle(true);
							target.setAngle(faceAngle);

							hasProcessedPair = true;
						}

						// 成功匹配且排版成功 → 入队
						if (hasProcessedPair &&
							adjustEdgePositions(*pBaseGroup, targetGroup))
						{
							processedGroups.insert(pBaseGroup);
							queueGroup.push(&targetGroup);
							++numProcess;
						}
					}
				}
			};

		handleEdges(true);   // ① 先处理 SplitEdge
		handleEdges(false);  // ② 再处理普通边
	}
}








void SheetFlattenProcess::processBending() {
	// 遍历每组数据
	for (auto& baseGroup : m_EdgeData)
	{
		// 移动尚未完成的边
		for (auto& edge : baseGroup)
		{
			if (!edge.isBendEdge() || edge.getVector_face().size() < 2 || fabs(edge.getAngle() - 0) < 1e-6)
			{
				continue;
			}
			if (!edge.isFinish())
			{
				if (edge.isHemEdge())
				{
					moveHemEdge(baseGroup, edge);
				}
				else
				{
					moveEdges(baseGroup, edge);
				}
				//check();
			}
		}
	}
}

void SheetFlattenProcess::findStandardEdge()
{

	vector<TopoDS_Edge> interseEdges;
	gp_Pnt interPoint;
	for (auto& elem : m_EdgeData)
	{
		for (auto& base : elem)
		{
			if (base.isBendEdge() && !base.isHemEdge())
			{
				if (!elem[base.getSame3DEdgeIndex()].isHemEdge())
				{
					m_standardEdge = base.getEdge_Old2D();
					return;
				}
			}
		}
	}
	return;

}

// 计算给定点到边的最近端点
gp_Pnt FindClosestEndpointToPoint(const gp_Pnt& point, const TopoDS_Edge& edge) {
	// 提取边的几何曲线
	Standard_Real firstParam, lastParam;
	Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, firstParam, lastParam);
	if (curve.IsNull()) {
		std::cerr << "Error: Edge has no geometry." << std::endl;
		return gp_Pnt();  // 返回空点
	}

	// 获取边的起点和终点
	gp_Pnt startPoint, endPoint;
	curve->D0(firstParam, startPoint);
	curve->D0(lastParam, endPoint);

	// 计算给定点到起点的距离
	gp_Vec vecToStart(startPoint, point);
	Standard_Real distanceToStart = vecToStart.Magnitude();

	// 计算给定点到终点的距离
	gp_Vec vecToEnd(endPoint, point);
	Standard_Real distanceToEnd = vecToEnd.Magnitude();

	// 返回距离更近的端点
	if (distanceToStart < distanceToEnd) {
		return startPoint;
	}
	else {
		return endPoint;
	}
}

gp_Pnt FindPointInDirection(const gp_Pnt& p1, const gp_Pnt& p2, Standard_Real distance) {
	// 计算从 p1 到 p2 的方向向量
	gp_Vec dir(p1, p2);

	// 归一化方向向量
	dir.Normalize();

	// 计算目标点 p3，p1 + 方向向量 * 距离
	gp_Pnt p3 = p2.Translated(dir * distance);

	return p3;
}

gp_Pnt FindPointInDirection1(const gp_Pnt& p1, const gp_Pnt& p2, Standard_Real distance) {
	// 计算从 p1 到 p2 的方向向量
	gp_Vec dir(p1, p2);

	// 归一化方向向量
	dir.Normalize();

	// 计算目标点 p3，p1 + 方向向量 * 距离
	gp_Pnt p3 = p1.Translated(dir * distance);

	return p3;
}

// 计算两条边之间的角度
bool CalculateAngleBetweenEdges(const TopoDS_Edge& edge1, const TopoDS_Edge& edge2, double theAngle) {
	// 提取第一条边的曲线
	Standard_Real firstParam1, lastParam1;
	Handle(Geom_Curve) curve1 = BRep_Tool::Curve(edge1, firstParam1, lastParam1);
	if (curve1.IsNull()) {
		std::cerr << "Error: The first edge does not have a valid geometric curve." << std::endl;
		return false; // 返回无效角度
	}

	// 提取第二条边的曲线
	Standard_Real firstParam2, lastParam2;
	Handle(Geom_Curve) curve2 = BRep_Tool::Curve(edge2, firstParam2, lastParam2);
	if (curve2.IsNull()) {
		std::cerr << "Error: The second edge does not have a valid geometric curve." << std::endl;
		return false; // 返回无效角度
	}

	// 获取第一条边的起点和终点
	gp_Pnt startPnt1, endPnt1;
	curve1->D0(firstParam1, startPnt1);
	curve1->D0(lastParam1, endPnt1);

	// 获取第二条边的起点和终点
	gp_Pnt startPnt2, endPnt2;
	curve2->D0(firstParam2, startPnt2);
	curve2->D0(lastParam2, endPnt2);

	// 计算两条边的方向向量
	gp_Vec dir1(startPnt1, endPnt1);
	gp_Vec dir2(startPnt2, endPnt2);

	// 计算两向量的点积
	Standard_Real dotProduct = dir1 * dir2;

	// 计算两向量的模长
	Standard_Real magnitude1 = dir1.Magnitude();
	Standard_Real magnitude2 = dir2.Magnitude();

	// 计算夹角的余弦值
	Standard_Real cosTheta = dotProduct / (magnitude1 * magnitude2);

	// 夹角的角度（以度为单位）
	Standard_Real angle = std::acos(cosTheta) * 180.0 / M_PI;

	if (fabs(theAngle - angle) < 10)
	{
		return true;
	}
	return false; // 返回角度
}

void SheetFlattenProcess::openAngle()
{
	for (auto& elem : m_EdgeData)
	{
		for (int i = 0; i < elem.size(); i++)
		{
			SheetFlattenEdgeData& baseData = elem[i];
			if (baseData.isOverlapeEdge())continue;
			for (int j = i + 1; j < elem.size(); j++)
			{
				SheetFlattenEdgeData& tarData = elem[j];
				if (tarData.isOverlapeEdge())continue;
				TopoDS_Edge baseEdge = baseData.getEdge_New2D(), tarEdge = tarData.getEdge_New2D();
				TopoDS_Edge baseIndex = baseData.getEdge_Index2D(), tarIndex = tarData.getEdge_Index2D();
				gp_Pnt intersection, unEdgeIntersection;
				if (AreEdgesIntersecting(baseIndex, tarIndex, intersection) && !AreEdgesIntersectingAndEndPoint1(baseIndex, tarIndex, intersection))
				{
					if (!AreEdgesIntersecting(baseEdge, tarEdge, intersection) || AreEdgesIntersectingAndEndPoint1(baseEdge, tarEdge, intersection)) continue;
					if (!CalculateAngleBetweenEdges(baseEdge, tarEdge, 90)) continue;
					set<TopoDS_Edge> baseSameEdge, tarSameEdge;
					SheetFlattenEdgeData* pBaseUnintersectData = nullptr, * pTarUnintersectData = nullptr;
					baseData.getSet_sameFaceEdges_2d(baseSameEdge);
					tarData.getSet_sameFaceEdges_2d(tarSameEdge);
					for (auto& elem1 : baseSameEdge)
					{

						if (!baseIndex.IsSame(elem1) && !AreEdgesIntersecting(baseIndex, elem1, 1e-1))
						{
							quiryEdgeData(elem1, pBaseUnintersectData);
							int index1 = pBaseUnintersectData->getSame3DEdgeIndex();
							pBaseUnintersectData = &elem[index1];
						}
					}
					for (auto& elem2 : tarSameEdge)
					{

						if (!tarIndex.IsSame(elem2) && !AreEdgesIntersecting(tarIndex, elem2, 1e-1))
						{
							quiryEdgeData(elem2, pTarUnintersectData);
							int index1 = pTarUnintersectData->getSame3DEdgeIndex();
							pTarUnintersectData = &elem[index1];
						}
					}
					TopoDS_Edge baseUnintersectEdge = pBaseUnintersectData->getEdge_New2D();
					TopoDS_Edge tarUnintersectEdge = pTarUnintersectData->getEdge_New2D();
					gp_Pnt basePoint;
					gp_Pnt basePoint1 = FindClosestEndpointToPoint(intersection, baseEdge);
					AreEdgesIntersecting(baseEdge, tarUnintersectEdge, basePoint1);
					AreEdgesIntersecting(baseUnintersectEdge, tarUnintersectEdge, unEdgeIntersection);
					for (auto& elem1 : baseSameEdge)
					{
						SheetFlattenEdgeData* ptempt = nullptr;
						quiryEdgeData(elem1, ptempt);
						if (!baseIndex.IsSame(elem1) && AreEdgesIntersecting(baseIndex, elem1, 1e-1))
						{
							TopoDS_Edge base = ptempt->getEdge_New2D();
							TopoDS_Vertex v1 = TopExp::FirstVertex(base);
							TopoDS_Vertex v2 = TopExp::LastVertex(base);

							// 提取端点坐标
							gp_Pnt p1 = BRep_Tool::Pnt(v1);
							gp_Pnt p2 = BRep_Tool::Pnt(v2);
							if (basePoint1.IsEqual(p1, 1e-1) || basePoint1.IsEqual(p2, 1e-1))
							{

								ptempt->setBendEdge(true);
								ptempt->setOverlapeEdge(true);
							}
						}
					}
					gp_Pnt basePoint2 = FindPointInDirection(basePoint1, intersection, 1);
					gp_Pnt basePoint3 = GetPerpendicularFootPoint(basePoint2, baseUnintersectEdge);//垂足
					TopoDS_Edge baseNewEdge = BRepBuilderAPI_MakeEdge(basePoint2, basePoint3);
					//FindIntersectionAndExtend(baseNewEdge, baseEdge, basePoint);
					m_outlindeEdges.emplace_back(baseNewEdge);
					gp_Pnt basePoint4 = findOtherPoint(baseEdge, basePoint1);
					m_outlindeEdges.emplace_back(BRepBuilderAPI_MakeEdge(basePoint2, basePoint4));





					m_outlindeEdges.emplace_back(BRepBuilderAPI_MakeEdge(basePoint3, unEdgeIntersection));
					//baseData.insertEdgeTo_new2d(BRepBuilderAPI_MakeEdge(basePoint3, unEdgeIntersection));



					//gp_Pnt tarPoint1 = FindClosestEndpointToPoint(intersection, tarEdge);
					gp_Pnt tarPoint1;
					AreEdgesIntersecting(tarEdge, baseUnintersectEdge, tarPoint1);
					for (auto& elem2 : tarSameEdge)
					{
						SheetFlattenEdgeData* ptempt = nullptr;
						quiryEdgeData(elem2, ptempt);
						if (!baseIndex.IsSame(elem2) && AreEdgesIntersecting(baseIndex, elem2, 1e-1))
						{
							TopoDS_Edge base = ptempt->getEdge_New2D();
							TopoDS_Vertex v1 = TopExp::FirstVertex(base);
							TopoDS_Vertex v2 = TopExp::LastVertex(base);

							// 提取端点坐标
							gp_Pnt p1 = BRep_Tool::Pnt(v1);
							gp_Pnt p2 = BRep_Tool::Pnt(v2);
							if (tarPoint1.IsEqual(p1, 1e-1) || tarPoint1.IsEqual(p2, 1e-1))
							{

								ptempt->setBendEdge(true);
								ptempt->setOverlapeEdge(true);
							}
						}
					}
					gp_Pnt tarPoint2 = FindPointInDirection1(tarPoint1, intersection, 1);
					gp_Pnt tarPoint3 = GetPerpendicularFootPoint(tarPoint2, tarUnintersectEdge);//垂足
					TopoDS_Edge tarNewEdge = BRepBuilderAPI_MakeEdge(tarPoint2, tarPoint3);
					m_outlindeEdges.emplace_back(tarNewEdge);
					gp_Pnt temptIntersection;
					AreEdgesIntersecting(baseUnintersectEdge, tarEdge, temptIntersection);
					gp_Pnt tarPoint4 = findOtherPoint(tarEdge, temptIntersection);
					m_outlindeEdges.emplace_back(BRepBuilderAPI_MakeEdge(tarPoint2, tarPoint4));
					//tarData.insertEdgeTo_new2d(BRepBuilderAPI_MakeEdge(tarPoint2, tarPoint4));




					m_outlindeEdges.emplace_back(BRepBuilderAPI_MakeEdge(tarPoint3, unEdgeIntersection));

					baseData.setBendEdge(true);
					tarData.setBendEdge(true);
					baseData.setOverlapeEdge(true);
					tarData.setOverlapeEdge(true);

					check();

				}
			}
		}
	}
}

void SheetFlattenProcess::avoidCrossingBetweenFaces()
{
	auto sampleEdge = [](const TopoDS_Edge& edge, vector<gp_Pnt>& points)
		{
			points.clear();
			if (edge.IsNull())
			{
				return;
			}

			try
			{
				Standard_Real first = 0.0, last = 0.0;
				Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);
				if (curve.IsNull() || !std::isfinite(first) || !std::isfinite(last) ||
					fabs(last - first) <= Precision::PConfusion())
				{
					TopoDS_Vertex v1 = TopExp::FirstVertex(edge);
					TopoDS_Vertex v2 = TopExp::LastVertex(edge);
					if (!v1.IsNull() && !v2.IsNull())
					{
						points.emplace_back(BRep_Tool::Pnt(v1));
						points.emplace_back(BRep_Tool::Pnt(v2));
					}
					return;
				}

				GProp_GProps props;
				BRepGProp::LinearProperties(edge, props);
				const double length = props.Mass();
				const int segmentCount = std::max(1, std::min(64, static_cast<int>(std::ceil(length / 40.0))));
				for (int i = 0; i <= segmentCount; ++i)
				{
					const Standard_Real t = first + (last - first) * static_cast<double>(i) / segmentCount;
					gp_Pnt point;
					curve->D0(t, point);
					if (points.empty() || points.back().Distance(point) > Precision::Confusion())
					{
						points.emplace_back(point);
					}
				}
			}
			catch (const Standard_Failure&)
			{
				points.clear();
			}
		};

	auto expandBounds = [](FaceLayoutItem& item, const gp_Pnt& point)
		{
			if (!item.hasBounds)
			{
				item.minX = item.maxX = point.X();
				item.minY = item.maxY = point.Y();
				item.hasBounds = true;
				return;
			}
			item.minX = std::min(item.minX, point.X());
			item.minY = std::min(item.minY, point.Y());
			item.maxX = std::max(item.maxX, point.X());
			item.maxY = std::max(item.maxY, point.Y());
		};

	auto collectFaces = [&]()
		{
			vector<FaceLayoutItem> faces;
			map<TopoDS_Face, size_t> faceIndex;
			for (size_t groupIndex = 0; groupIndex < m_EdgeData.size(); ++groupIndex)
			{
				for (size_t edgeIndex = 0; edgeIndex < m_EdgeData[groupIndex].size(); ++edgeIndex)
				{
					const TopoDS_Face& face = m_EdgeData[groupIndex][edgeIndex].getface();
					if (face.IsNull())
					{
						continue;
					}
					auto it = faceIndex.find(face);
					if (it == faceIndex.end())
					{
						const size_t newIndex = faces.size();
						faceIndex.emplace(face, newIndex);
						FaceLayoutItem item;
						item.face = face;
						faces.emplace_back(item);
						it = faceIndex.find(face);
					}
					faces[it->second].refs.push_back({ groupIndex, edgeIndex });
				}
			}
			return faces;
		};

	auto rebuildGeometry = [&](vector<FaceLayoutItem>& faces, vector<FaceLayoutSegment>& segments)
		{
			segments.clear();
			auto addEdgeGeometry = [&](FaceLayoutItem& face, size_t faceIndex, const TopoDS_Edge& edge)
				{
					vector<gp_Pnt> points;
					sampleEdge(edge, points);
					for (const gp_Pnt& point : points)
					{
						expandBounds(face, point);
					}
					for (size_t i = 1; i < points.size(); ++i)
					{
						if (points[i - 1].Distance(points[i]) <= Precision::Confusion())
						{
							continue;
						}
						segments.push_back({ points[i - 1], points[i], faceIndex });
					}
				};
			for (size_t faceIndex = 0; faceIndex < faces.size(); ++faceIndex)
			{
				FaceLayoutItem& face = faces[faceIndex];
				face.hasBounds = false;
				for (const FaceLayoutRef& ref : face.refs)
				{
					SheetFlattenEdgeData& data = m_EdgeData[ref.groupIndex][ref.edgeIndex];
					vector<TopoDS_Edge> edges;
					data.getVectorEdge_New2D(edges);
					for (size_t edgeIndex = 0; edgeIndex < edges.size(); ++edgeIndex)
					{
						if (data.isHaveMidEdge() && edgeIndex == 0)
						{
							continue;
						}
						addEdgeGeometry(face, faceIndex, edges[edgeIndex]);
					}
				}
			}
		};

	auto centerOf = [](const FaceLayoutItem& item)
		{
			return gp_Pnt((item.minX + item.maxX) * 0.5, (item.minY + item.maxY) * 0.5, 0.0);
		};

	auto diagonalOf = [](const FaceLayoutItem& item)
		{
			const double dx = item.maxX - item.minX;
			const double dy = item.maxY - item.minY;
			return std::sqrt(dx * dx + dy * dy);
		};

	auto areaOf = [](const FaceLayoutItem& item)
		{
			return std::max(0.0, item.maxX - item.minX) * std::max(0.0, item.maxY - item.minY);
		};

	auto segmentsProperlyCross = [](const FaceLayoutSegment& a, const FaceLayoutSegment& b)
		{
			const double endpointTol = 1e-2;
			auto dist2 = [](const gp_Pnt& p, const gp_Pnt& q)
				{
					const double dx = p.X() - q.X();
					const double dy = p.Y() - q.Y();
					return dx * dx + dy * dy;
				};
			const double endpointTol2 = endpointTol * endpointTol;
			if (dist2(a.p1, b.p1) <= endpointTol2 || dist2(a.p1, b.p2) <= endpointTol2 ||
				dist2(a.p2, b.p1) <= endpointTol2 || dist2(a.p2, b.p2) <= endpointTol2)
			{
				return false;
			}

			const double minAx = std::min(a.p1.X(), a.p2.X());
			const double maxAx = std::max(a.p1.X(), a.p2.X());
			const double minAy = std::min(a.p1.Y(), a.p2.Y());
			const double maxAy = std::max(a.p1.Y(), a.p2.Y());
			const double minBx = std::min(b.p1.X(), b.p2.X());
			const double maxBx = std::max(b.p1.X(), b.p2.X());
			const double minBy = std::min(b.p1.Y(), b.p2.Y());
			const double maxBy = std::max(b.p1.Y(), b.p2.Y());
			if (maxAx < minBx || maxBx < minAx || maxAy < minBy || maxBy < minAy)
			{
				return false;
			}

			auto orient = [](const gp_Pnt& p, const gp_Pnt& q, const gp_Pnt& r)
				{
					return (q.X() - p.X()) * (r.Y() - p.Y()) -
						(q.Y() - p.Y()) * (r.X() - p.X());
				};
			const double o1 = orient(a.p1, a.p2, b.p1);
			const double o2 = orient(a.p1, a.p2, b.p2);
			const double o3 = orient(b.p1, b.p2, a.p1);
			const double o4 = orient(b.p1, b.p2, a.p2);
			const double scale =
				std::max(dist2(a.p1, a.p2), dist2(b.p1, b.p2));
			const double eps = std::max(1e-7, scale * 1e-9);
			return ((o1 > eps && o2 < -eps) || (o1 < -eps && o2 > eps)) &&
				((o3 > eps && o4 < -eps) || (o3 < -eps && o4 > eps));
		};

	auto translateFace = [&](const FaceLayoutItem& face, const gp_Vec& moveVec)
		{
			gp_Trsf trsf;
			trsf.SetTranslation(moveVec);
			for (const FaceLayoutRef& ref : face.refs)
			{
				SheetFlattenEdgeData& data = m_EdgeData[ref.groupIndex][ref.edgeIndex];
				vector<TopoDS_Edge> edges;
				const bool hasMovedEdges = data.getVectorEdge_New2D(edges);
				if (hasMovedEdges)
				{
					vector<TopoDS_Edge> movedEdges;
					movedEdges.reserve(edges.size());
					for (const TopoDS_Edge& edge : edges)
					{
						movedEdges.emplace_back(translateEdge(edge, trsf));
					}
					data.setVectorEdge_New2D(movedEdges);
				}
				else
				{
					data.setEdge_Old2D(translateEdge(data.getEdge_Old2D(), trsf));
				}
				if (data.isOutline())
				{
					data.setOutlineEdge(translateEdge(data.getOutlineEdge(), trsf));
				}
			}
		};

	auto facesAreConnectedByUnsplitEdge = [&](const FaceLayoutItem& left, const FaceLayoutItem& right)
		{
			for (const FaceLayoutRef& leftRef : left.refs)
			{
				SheetFlattenEdgeData& leftData = m_EdgeData[leftRef.groupIndex][leftRef.edgeIndex];
				const TopoDS_Edge& leftEdge = leftData.getEdge_3d();
				for (const FaceLayoutRef& rightRef : right.refs)
				{
					SheetFlattenEdgeData& rightData = m_EdgeData[rightRef.groupIndex][rightRef.edgeIndex];
					const TopoDS_Edge& rightEdge = rightData.getEdge_3d();
					if (!leftEdge.IsNull() && !rightEdge.IsNull() && leftEdge.IsSame(rightEdge))
					{
						return !leftData.isSplitEdge() && !rightData.isSplitEdge();
					}
				}
			}
			return false;
		};

	auto layoutItemsShareOriginalEdge = [&](const FaceLayoutItem& left, const FaceLayoutItem& right)
		{
			for (const FaceLayoutRef& leftRef : left.refs)
			{
				const TopoDS_Edge& leftEdge =
					m_EdgeData[leftRef.groupIndex][leftRef.edgeIndex].getEdge_3d();
				for (const FaceLayoutRef& rightRef : right.refs)
				{
					const TopoDS_Edge& rightEdge =
						m_EdgeData[rightRef.groupIndex][rightRef.edgeIndex].getEdge_3d();
					if (!leftEdge.IsNull() && !rightEdge.IsNull() && leftEdge.IsSame(rightEdge))
					{
						return true;
					}
				}
			}
			return false;
		};

	vector<FaceLayoutItem> faces = collectFaces();
	if (faces.size() < 2)
	{
		return;
	}

	auto buildFaceComponents = [&](const vector<FaceLayoutItem>& sourceFaces)
		{
			vector<int> parent(sourceFaces.size());
			for (size_t i = 0; i < parent.size(); ++i)
			{
				parent[i] = static_cast<int>(i);
			}

			auto findRoot = [&parent](int node)
			{
				while (parent[node] != node)
				{
					parent[node] = parent[parent[node]];
					node = parent[node];
				}
				return node;
			};

			auto unite = [&parent, &findRoot](int left, int right)
			{
				const int leftRoot = findRoot(left);
				const int rightRoot = findRoot(right);
				if (leftRoot == rightRoot)
				{
					return;
				}
				parent[rightRoot] = leftRoot;
			};

			for (size_t i = 0; i < sourceFaces.size(); ++i)
			{
				for (size_t j = i + 1; j < sourceFaces.size(); ++j)
				{
					if (facesAreConnectedByUnsplitEdge(sourceFaces[i], sourceFaces[j]))
					{
						unite(static_cast<int>(i), static_cast<int>(j));
					}
				}
			}

			vector<FaceLayoutItem> components;
			map<int, size_t> rootToComponent;
			for (size_t i = 0; i < sourceFaces.size(); ++i)
			{
				const int root = findRoot(static_cast<int>(i));
				auto it = rootToComponent.find(root);
				if (it == rootToComponent.end())
				{
					const size_t componentIndex = components.size();
					rootToComponent[root] = componentIndex;
					FaceLayoutItem item;
					item.face = sourceFaces[i].face;
					components.emplace_back(item);
					it = rootToComponent.find(root);
				}
				FaceLayoutItem& component = components[it->second];
				component.refs.insert(component.refs.end(),
					sourceFaces[i].refs.begin(), sourceFaces[i].refs.end());
			}
			return components;
		};

	vector<FaceLayoutItem> layoutItems = buildFaceComponents(faces);
	if (layoutItems.size() < 2)
	{
		return;
	}

	const int maxIterations = 80;
	for (int iteration = 0; iteration < maxIterations; ++iteration)
	{
		vector<FaceLayoutSegment> segments;
		rebuildGeometry(layoutItems, segments);

		bool moved = false;
		for (size_t i = 0; i < segments.size() && !moved; ++i)
		{
			for (size_t j = i + 1; j < segments.size() && !moved; ++j)
			{
				if (segments[i].faceIndex == segments[j].faceIndex)
				{
					continue;
				}
				if (!layoutItems[segments[i].faceIndex].hasBounds || !layoutItems[segments[j].faceIndex].hasBounds)
				{
					continue;
				}
				if (layoutItemsShareOriginalEdge(
					layoutItems[segments[i].faceIndex],
					layoutItems[segments[j].faceIndex]))
				{
					continue;
				}
				if (!segmentsProperlyCross(segments[i], segments[j]))
				{
					continue;
				}

				const size_t faceA = segments[i].faceIndex;
				const size_t faceB = segments[j].faceIndex;
				const double areaA = areaOf(layoutItems[faceA]);
				const double areaB = areaOf(layoutItems[faceB]);
				const size_t moveIndex = areaA <= areaB ? faceA : faceB;
				const size_t fixedIndex = moveIndex == faceA ? faceB : faceA;

				const double gap = 20.0;
				double moveY = layoutItems[fixedIndex].minY - gap - layoutItems[moveIndex].maxY;
				if (moveY > -gap)
				{
					moveY = -gap;
				}

				translateFace(layoutItems[moveIndex], gp_Vec(0.0, moveY, 0.0));
				moved = true;
			}
		}

		if (!moved)
		{
			return;
		}
	}
}

void SheetFlattenProcess::generate()
{
	// 最终 DXF 路径：由 setResultFilePath() 配置；未设置时退回默认路径
	const string dxfPath = m_sResultFilePath.empty()
		? "output.dxf"
		: m_sResultFilePath;

	m_outlindeEdges.clear();

	check();
	SaveDxfFile saveFile1;
	saveFile1.SaveDxf(m_line, m_circle, m_circleArc, m_ellipse, m_spline, dxfPath);
	addWrapAngleAndLayout();
	check();
	saveFile1.SaveDxf(m_line, m_circle, m_circleArc, m_ellipse, m_spline, dxfPath);
	findStandardEdge();
	findAllIntersectingEdges();
	processSameFaceEdgeRelation();
	findAllReationNewEdge();
	check();
	saveFile1.SaveDxf(m_line, m_circle, m_circleArc, m_ellipse, m_spline, dxfPath);
	processBending();
	check();


	makeLapelMap();//折边
	translateLapel(1.);
	check();
	//processHem();
	check();
	wrapAngle();
	set<TopoDS_Edge> FinishEdges;
	check();

	openAngle();
	check();
	processOutline();
	check();
	// 最终几何已确定，计算所有尺寸标注（总长宽、折弯段长、弧半径/弧长）
	ComputeDimensions();
	SaveDxfFile saveFile;
	// 最终输出：折弯线（虚线）、角度文字、尺寸标注一并写入 DXF
	saveFile.SaveDxf(m_line, m_circle, m_circleArc, m_ellipse, m_spline,
		dxfPath,
		m_bendLine, m_text,
		m_dimLinear, m_dimRadial);

}

bool AreVectorsNearlyParallel(const gp_Vec& vec1, const gp_Vec& vec2, double angleThresholdDegrees) {
	// 将阈值角度从度数转换为弧度
	double angleThresholdRadians = angleThresholdDegrees * M_PI / 180.0;

	// 计算向量的点积和模
	double dotProduct = vec1.Dot(vec2);
	double magnitudeProduct = vec1.Magnitude() * vec2.Magnitude();

	// 检查零向量情况
	if (magnitudeProduct < 1e-7) {
		return false; // 零向量无法比较方向
	}

	// 计算 cos(theta)
	double cosTheta = dotProduct / magnitudeProduct;

	// 判断是否基本同向
	return cosTheta > std::cos(angleThresholdRadians);
}



void SheetFlattenProcess::moveOtherEdge(const vector<TopoDS_Edge>& theMoveEdge, const gp_Trsf& translation, bool theMove)
{
	if (!theMove) {
		// 如果不需要移动，直接设置原始边并返回
		for (const auto& edge : theMoveEdge) {
			SheetFlattenEdgeData* edgeData = nullptr;
			quiryEdgeData(edge, edgeData);
			edgeData->setVectorEdge_New2D({ edge });
		}
		return;
	}

	for (const auto& edge : theMoveEdge) {
		SheetFlattenEdgeData* edgeData = nullptr;
		quiryEdgeData(edge, edgeData);

		vector<TopoDS_Edge> tempEdges;
		edgeData->getVectorEdge_New2D(tempEdges);

		if (edgeData->isOverlapeEdge()) {
			if (!edgeData->isFirstMoveOverlapeEdge()) {
				// 第一次移动重叠边
				edgeData->setFirstMoveOverlapeEdge(true);
				gp_Pnt overPoint = edgeData->getOverLapEdge_Point();
				gp_Pnt otherPoint = findOtherPoint(edgeData->getEdge_New2D(), overPoint);
				gp_Pnt oldOtherPoint = otherPoint;

				otherPoint.Transform(translation);
				gp_Vec baseVec(otherPoint, overPoint);
				gp_Vec tarVec(oldOtherPoint, otherPoint);

				if (AreVectorsNearlyParallel(baseVec, tarVec, 1.)) {
					tempEdges = { BRepBuilderAPI_MakeEdge(overPoint, otherPoint) };
				}
				else {
					edgeData->setFirstMoveOverlapeEdge(false);
					overPoint.Transform(translation);
					tempEdges = { BRepBuilderAPI_MakeEdge(overPoint, otherPoint) };
					edgeData->setOverLapEdge_Point(overPoint);
				}
			}
			else {
				// 非第一次移动重叠边
				gp_Pnt basePoint = edgeData->getOverLapEdge_Point();
				basePoint.Transform(translation);
				edgeData->setOverLapEdge_Point(basePoint);

				vector<TopoDS_Edge> newEdges;
				for (const auto& elem : tempEdges) {
					newEdges.emplace_back(translateEdge(elem, translation));
				}
				tempEdges = std::move(newEdges);
			}
		}
		else {
			// 移动非重叠边
			vector<TopoDS_Edge> newEdges;
			for (const auto& elem : tempEdges) {
				newEdges.emplace_back(translateEdge(elem, translation));
			}
			tempEdges = std::move(newEdges);
		}

		edgeData->setVectorEdge_New2D(tempEdges);
	}
}

void SheetFlattenProcess::moveBendingEdge(const vector<TopoDS_Edge>& theMoveEdge, const gp_Trsf& theTranslation, const gp_Trsf& theTranslation_slot, vector<SheetFlattenEdgeData>& edges)
{

	vector<TopoDS_Edge> aEdges;
	aEdges.reserve(theMoveEdge.size() * 2); // 预分配内存

	for (const auto& edge : theMoveEdge) // 遍历共线的线
	{
		SheetFlattenEdgeData* edgeData;
		quiryEdgeData(edge, edgeData);

		edgeData->setFinish(true);
		edgeData->setHaveMidEdge(true);
		edges[edgeData->getSame3DEdgeIndex()].setFinish(true);

		if (!edgeData->isBendEdge()) {
			continue; // 如果不是弯曲边，跳过后续处理
		}

		if (m_isNegativeBend) {
			edgeData->setNegativeBend(true);
		}
		edgeData->setBendEdge(true);

		TopoDS_Edge tempEdge;
		edgeData->getEdge_New2D(tempEdge);

		TopoDS_Edge newEdge;
		if (edgeData->isSoltEdge()) {
			newEdge = translateEdge(tempEdge, theTranslation_slot);
			m_bSolt = true;
		}
		else {
			newEdge = translateEdge(tempEdge, theTranslation);
		}

		TopoDS_Edge midEdge = ComputeMiddleEdge(tempEdge, newEdge);
		aEdges.emplace_back(midEdge);
		aEdges.emplace_back(newEdge);

		edgeData->setVectorEdge_New2D(aEdges);
		aEdges.clear(); // 清空以备下次使用
	}
}

void SheetFlattenProcess::moveHemEdge(vector<SheetFlattenEdgeData>& edges, SheetFlattenEdgeData& edge)
{
	int sideFlag = 0;
	vector<TopoDS_Edge> aEdges;

	TopoDS_Edge Same3DEdge = edges[edge.getSame3DEdgeIndex()].getEdge_New2D();

	gp_Trsf translation, translation_slot;
	Standard_Real angle = edge.getAngle();


	set<TopoDS_Edge> sameFaceEdges;
	edge.getSet_sameFaceEdges_2d(sameFaceEdges);

	TopoDS_Edge aBaseEdge = edge.getEdge_New2D();

	TopoDS_Vertex v1 = TopExp::FirstVertex(aBaseEdge);  // 获取起点
	TopoDS_Vertex v2 = TopExp::LastVertex(aBaseEdge);   // 获取终点

	gp_Pnt baseStart = BRep_Tool::Pnt(v1);  // 获取起点坐标
	gp_Pnt baseEnd = BRep_Tool::Pnt(v2);




	for (auto& elem : sameFaceEdges)
	{
		SheetFlattenEdgeData* elemEdge = nullptr;
		quiryEdgeData(elem, elemEdge);
		if (elemEdge == &edge)
		{
			continue;
		}
		if (!elemEdge->isHemEdge())
		{
			edges[edge.getSame3DEdgeIndex()].setFinish(false);
			return;
		}
		TopoDS_Edge currentEdge = elemEdge->getEdge_New2D();

		TopoDS_Vertex w1 = TopExp::FirstVertex(currentEdge);  // 获取起点
		TopoDS_Vertex w2 = TopExp::LastVertex(currentEdge);
		gp_Pnt startPnt = BRep_Tool::Pnt(w1);
		gp_Pnt endPnt = BRep_Tool::Pnt(w2);

		// 判断当前边的两个端点分别在基准边的哪一侧
		int sideStart = GetPointPositionRelativeToEdge(baseStart, baseEnd, startPnt, 1e-3);
		int sideEnd = GetPointPositionRelativeToEdge(baseStart, baseEnd, endPnt, 1e-3);
		if (sideStart != ON_LINE && sideEnd != ON_LINE)
		{
			sideFlag = sideStart;
			gp_Vec vec1 = CalMoveVector(baseStart, baseEnd, startPnt);
			gp_Vec vec2 = CalMoveVector(baseStart, baseEnd, endPnt);
			if (vec1.IsEqual(vec2, 1e-4, 1e-4))
			{
				m_baseVec = CalMoveVector(baseStart, baseEnd, startPnt);
			}
		}

	}

	vector<TopoDS_Edge> rightEdges;
	vector<TopoDS_Edge> colines;

	colines.emplace_back(edge.getEdge_Index2D());
	findCollinearEdges(edges, edge, colines, sideFlag);
	for (auto const& elem : colines)
	{
		SheetFlattenEdgeData* pEdgeData = nullptr;
		quiryEdgeData(elem, pEdgeData);
		if (!pEdgeData->isHemEdge())
		{
			moveEdges(edges, edge);
			return;
		}
	}
	edge.setFinish(true);
	edges[edge.getSame3DEdgeIndex()].setFinish(true);

	if (!m_standardEdge.IsNull())
	{
		if (!areEdgesNearlyParallel(aBaseEdge, m_standardEdge, 30.))
		{

			if (angle <= M_PI)
			{
				m_baseVec = -m_baseVec;
			}
		}
	}


	edge.setHaveMidEdge(true);
	double tempAngle = angle * 180 / M_PI;
	double sheetThickness = 2.;
	double moveBendDis = BendingSizeCalculate(tempAngle, sheetThickness);
	double moveSoltDis = SolttingSizeCalculate(tempAngle, sheetThickness);
	calTranslate(moveSoltDis, translation_slot, angle);
	calTranslate(moveBendDis, translation, angle);//确定移动方向和角度

	if (angle > M_PI)
	{
		m_isNegativeBend = false;
	}
	else
	{
		m_isNegativeBend = true;
	}

	if (edge.isSoltEdge())
	{
		if (edge.isBendEdge())
		{
			if (m_isNegativeBend)
			{
				edge.setNegativeBend(true);
			}
			TopoDS_Edge newedge = translateEdge(aBaseEdge, translation_slot);
			TopoDS_Edge midedge = ComputeMiddleEdge(Same3DEdge, newedge);
			aEdges.emplace_back(midedge);
			aEdges.emplace_back(newedge);
			edge.setVectorEdge_New2D(aEdges);
			aEdges.clear();
		}

	}
	else
	{
		if (edge.isBendEdge())
		{
			if (m_isNegativeBend)
			{
				edge.setNegativeBend(true);
			}


			TopoDS_Edge newedge = translateEdge(aBaseEdge, translation);
			TopoDS_Edge midedge = ComputeMiddleEdge(Same3DEdge, newedge);
			aEdges.emplace_back(midedge);
			aEdges.emplace_back(newedge);
			edge.setVectorEdge_New2D(aEdges);
			aEdges.clear();
		}
	}

	for (auto& elem : sameFaceEdges)
	{

		SheetFlattenEdgeData* elemEdge = nullptr;
		quiryEdgeData(elem, elemEdge);
		if (elemEdge == &edge)
		{
			continue;
		}
		TopoDS_Edge currentEdge = elemEdge->getEdge_New2D();

		if (edge.isSoltEdge())
		{

			TopoDS_Edge newedge = translateEdge(currentEdge, translation_slot);
			aEdges.emplace_back(newedge);
			elemEdge->setVectorEdge_New2D(aEdges);
			aEdges.clear();

		}
		else
		{

			TopoDS_Edge newedge = translateEdge(currentEdge, translation);
			aEdges.emplace_back(newedge);
			elemEdge->setVectorEdge_New2D(aEdges);
			aEdges.clear();

		}



	}
	//check();


}



void SheetFlattenProcess::findCollinearEdges(vector<SheetFlattenEdgeData>& edges, SheetFlattenEdgeData& baseEdge,
	std::vector<TopoDS_Edge>& colines, int side) {
	// 获取基准边的起点和终点
	//TopoDS_Edge aBaseEdge = baseEdge.getEdge_Old2D();
	TopoDS_Edge aBaseEdge = baseEdge.getEdge_New2D();
	//colines.emplace_back(baseEdge.getEdge_Index2D());

	TopoDS_Vertex v1 = TopExp::FirstVertex(aBaseEdge);  // 获取起点
	TopoDS_Vertex v2 = TopExp::LastVertex(aBaseEdge);   // 获取终点

	gp_Pnt baseStart = BRep_Tool::Pnt(v1);  // 获取起点坐标
	gp_Pnt baseEnd = BRep_Tool::Pnt(v2);

	// 遍历模型中的所有边
	for (auto& item : edges) {

		TopoDS_Edge currentEdge = item.getEdge_New2D();
		TopoDS_Vertex w1 = TopExp::FirstVertex(currentEdge);  // 获取起点
		TopoDS_Vertex w2 = TopExp::LastVertex(currentEdge);
		gp_Pnt startPnt = BRep_Tool::Pnt(w1);
		gp_Pnt endPnt = BRep_Tool::Pnt(w2);


		int sideStart = GetPointPositionRelativeToEdge(baseStart, baseEnd, startPnt, 5.);
		int sideEnd = GetPointPositionRelativeToEdge(baseStart, baseEnd, endPnt, 5.);
		int sideType = findSameFaceEdgeSide(baseEdge, item);
		if (sideStart == ON_LINE && sideEnd == ON_LINE)
		{

			if (item.isFinish())
			{
				continue;
			}
			if (side == sideType && item.isBendEdge())
			{
				colines.push_back(item.getEdge_Index2D());
			}
			continue;
		}

	}
}



void SheetFlattenProcess::findEdgesOnRightAndColineSide(vector<SheetFlattenEdgeData>& edges, SheetFlattenEdgeData& baseEdge,
	std::vector<TopoDS_Edge>& rightEdges, std::vector<TopoDS_Edge>& colines, int side) {
	// 获取基准边的起点和终点
	//TopoDS_Edge aBaseEdge = baseEdge.getEdge_Old2D();
	TopoDS_Edge aBaseEdge = baseEdge.getEdge_New2D();
	//colines.emplace_back(baseEdge.getEdge_Index2D());

	TopoDS_Vertex v1 = TopExp::FirstVertex(aBaseEdge);  // 获取起点
	TopoDS_Vertex v2 = TopExp::LastVertex(aBaseEdge);   // 获取终点

	gp_Pnt baseStart = BRep_Tool::Pnt(v1);  // 获取起点坐标
	gp_Pnt baseEnd = BRep_Tool::Pnt(v2);

	// 遍历模型中的所有边
	for (auto& item : edges) {

		TopoDS_Edge currentEdge = item.getEdge_New2D();
		//TopoDS_Edge currentEdge = item.getEdge_Old2D();//旧二维
		//item.getEdge_New2D(currentEdge);
		TopoDS_Vertex w1 = TopExp::FirstVertex(currentEdge);  // 获取起点
		TopoDS_Vertex w2 = TopExp::LastVertex(currentEdge);
		gp_Pnt startPnt = BRep_Tool::Pnt(w1);
		gp_Pnt endPnt = BRep_Tool::Pnt(w2);


		int sideStart = GetPointPositionRelativeToEdge(baseStart, baseEnd, startPnt, 5.);
		int sideEnd = GetPointPositionRelativeToEdge(baseStart, baseEnd, endPnt, 5.);
		int sideType = findSameFaceEdgeSide(baseEdge, item);
		if (sideStart == 0 && sideEnd == 0)
		{

			if (item.isFinish())
			{
				continue;
			}
			if (side == sideType)
			{
				if (!item.isBendEdge())
				{
					rightEdges.emplace_back(item.getEdge_Index2D());
				}
				else
				{
					colines.push_back(item.getEdge_Index2D());
				}
				if (item.getSame3DEdgeIndex() != -1)
				{
					edges[item.getSame3DEdgeIndex()].setFinish(true);
				}
			}
			item.setFinish(true);
			continue;
		}

		if (sideType == side)
		{
			rightEdges.push_back(item.getEdge_Index2D());
		}
	}
}

void SheetFlattenProcess::moveEdges(vector<SheetFlattenEdgeData>& edges, SheetFlattenEdgeData& edge)
{
	int sideFlag = 0;
	if (!edge.isBendEdge())
	{
		return;
	}
	vector<TopoDS_Edge> aEdges;
	edge.setFinish(true);
	edges[edge.getSame3DEdgeIndex()].setFinish(true);
	TopoDS_Edge Same3DEdge = edges[edge.getSame3DEdgeIndex()].getEdge_New2D();

	gp_Trsf translation, translation_slot;
	Standard_Real angle = edge.getAngle();


	set<TopoDS_Edge> sameFaceEdges;
	edge.getSet_sameFaceEdges_2d(sameFaceEdges);

	TopoDS_Edge aBaseEdge = edge.getEdge_New2D();

	TopoDS_Vertex v1 = TopExp::FirstVertex(aBaseEdge);  // 获取起点
	TopoDS_Vertex v2 = TopExp::LastVertex(aBaseEdge);   // 获取终点

	gp_Pnt baseStart = BRep_Tool::Pnt(v1);  // 获取起点坐标
	gp_Pnt baseEnd = BRep_Tool::Pnt(v2);




	for (auto& elem : sameFaceEdges)
	{
		SheetFlattenEdgeData* elemEdge = nullptr;
		quiryEdgeData(elem, elemEdge);
		if (elemEdge == &edge)
		{
			continue;
		}
		TopoDS_Edge currentEdge = elemEdge->getEdge_New2D();
		//TopoDS_Edge currentEdge = item.getEdge_Old2D();//旧二维
		//item.getEdge_New2D(currentEdge);
		TopoDS_Vertex w1 = TopExp::FirstVertex(currentEdge);  // 获取起点
		TopoDS_Vertex w2 = TopExp::LastVertex(currentEdge);
		gp_Pnt startPnt = BRep_Tool::Pnt(w1);
		gp_Pnt endPnt = BRep_Tool::Pnt(w2);

		// 判断当前边的两个端点分别在基准边的哪一侧
		int sideStart = GetPointPositionRelativeToEdge(baseStart, baseEnd, startPnt, 1e-3);
		int sideEnd = GetPointPositionRelativeToEdge(baseStart, baseEnd, endPnt, 1e-3);
		if (sideStart != 0 && sideEnd != 0)
		{
			sideFlag = sideStart;
			gp_Vec vec1 = CalMoveVector(baseStart, baseEnd, startPnt);
			gp_Vec vec2 = CalMoveVector(baseStart, baseEnd, endPnt);
			if (vec1.IsEqual(vec2, 1e-4, 1e-4))
			{
				m_baseVec = CalMoveVector(baseStart, baseEnd, startPnt);
			}
		}

	}

	double tempAngle = angle * 180 / M_PI;
	double moveBendDis = BendingSizeCalculate(tempAngle, 2.);
	double moveSoltDis = SolttingSizeCalculate(tempAngle, 2.);
	calTranslate(moveSoltDis, translation_slot, angle);
	calTranslate(moveBendDis, translation, angle);//确定移动方向和角度

	//double moveDis = 2.;
	//calTranslate(moveDis, translation_slot, angle);
	//calTranslate(moveDis, translation, angle);//确定移动方向和角度
	if (angle > M_PI)
	{
		m_isNegativeBend = false;
	}
	else
	{
		m_isNegativeBend = true;
	}




	vector<TopoDS_Edge> leftEdges;
	vector<TopoDS_Edge> rightEdges;
	vector<TopoDS_Edge> colines;
	vector<TopoDS_Edge> otherlines;
	vector<TopoDS_Face> faces;

	colines.emplace_back(edge.getEdge_Index2D());
	{


		findEdgesOnRightAndColineSide(edges, edge, rightEdges, colines, sideFlag);//所有容器装的都是旧二维,朝里挪


		moveBendingEdge(colines, translation, translation_slot, edges);
		if (m_bSolt)
		{
			translation = translation_slot;
			m_bSolt = false;
		}
		moveOtherEdge(rightEdges, translation, true);

	}





}

//端点是否相同
bool SheetFlattenProcess::AreEdgesSameEndpoints(const TopoDS_Edge& edge1, const TopoDS_Edge& edge2) {
	// 获取第一条边的两个端点
	gp_Pnt p1_1 = BRep_Tool::Pnt(TopExp::FirstVertex(edge1));
	gp_Pnt p1_2 = BRep_Tool::Pnt(TopExp::LastVertex(edge1));

	// 获取第二条边的两个端点
	gp_Pnt p2_1 = BRep_Tool::Pnt(TopExp::FirstVertex(edge2));
	gp_Pnt p2_2 = BRep_Tool::Pnt(TopExp::LastVertex(edge2));

	// 判断两条边的端点是否相同（无论顺序）
	return (p1_1.IsEqual(p2_1, Precision::Confusion()) && p1_2.IsEqual(p2_2, Precision::Confusion())) ||
		(p1_1.IsEqual(p2_2, Precision::Confusion()) && p1_2.IsEqual(p2_1, Precision::Confusion()));
}

#endif
