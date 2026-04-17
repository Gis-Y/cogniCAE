#pragma once
#include <BRepBuilderAPI_MakeEdge.hxx>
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


#include <Geom_Line.hxx>
#include <Geom_Circle.hxx>
#include <Geom_TrimmedCurve.hxx>

#include <BRep_Tool.hxx>
#include <Geom_Curve.hxx>
#include <Geom_BSplineCurve.hxx>
#include <TColgp_Array1OfPnt.hxx>
#include <gp_Pnt.hxx>
#include <stdexcept>

#include"DxfRead/DxfCoreData.hxx"
using namespace dxf::core;


#include <algorithm>
#include <iostream>
#include <vector>
#include<map>
#include<set>
#include<unordered_set>
#include <queue> 

enum CurveType {
	LineCurve,
	CircleCurve,
	EclipseCurve,
	BSplineCurve,
	DiscreteLine
};


class ExtractEdgeInfo {

public:
	ExtractEdgeInfo(const TopoDS_Edge& edge);
	~ExtractEdgeInfo() {}
private:
	point_t startPoint;
	point_t endPoint;
	point_t centerPoint;
	Standard_Real radius;
	Standard_Real startAngle;
	Standard_Real endAngle;
	// 修复：显式初始化 edgeType，避免未初始化参与条件判断（UB）。
	// 构造函数只接收 edge，edgeType 从不被外部赋值，
	// 原代码中 || edgeType == LineCurve 等条件均为死条件，一并删除。
	int edgeType = -1;


	std::vector<double> knots;             // 节点数组
	std::vector<point_t> controlPoints;     // 控制点数组
	std::vector<point_t> fitPoints;         // 拟合点数组
	std::vector<double> weights;           // 控制点权重（若是加权 B-Spline）
};


// 提取边的关键几何信息
ExtractEdgeInfo::ExtractEdgeInfo(const TopoDS_Edge& edge) {
	Standard_Real first, last;
	gp_Pnt start, end, center;
	Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);

	if (curve.IsNull()) {
		std::cerr << "Failed to extract curve from edge." << std::endl;
		return;
	}

	// 仅依赖 IsKind 判断曲线类型，去掉原来的 || edgeType == xxx 死条件（UB）
	if (curve->IsKind(STANDARD_TYPE(Geom_Line))) {
		TopoDS_Vertex v1 = TopExp::FirstVertex(edge);
		TopoDS_Vertex v2 = TopExp::LastVertex(edge);
		start = BRep_Tool::Pnt(v1);
		startPoint = point_t(start.X(), start.Y());
		end = BRep_Tool::Pnt(v2);
		endPoint = point_t(end.X(), end.Y());
	}
	else if (curve->IsKind(STANDARD_TYPE(Geom_Circle))) {
		Handle(Geom_TrimmedCurve) trimmedCurve = Handle(Geom_TrimmedCurve)::DownCast(curve);
		Handle(Geom_Circle) circle;

		if (!trimmedCurve.IsNull()) {
			circle = Handle(Geom_Circle)::DownCast(trimmedCurve->BasisCurve());
		}
		else {
			circle = Handle(Geom_Circle)::DownCast(curve);
		}

		if (circle.IsNull()) {
			std::cerr << "The edge is not a circular arc." << std::endl;
			return;
		}

		gp_Circ circ = circle->Circ();
		center = circ.Location();
		centerPoint = point_t(center.X(), center.Y());
		radius = circ.Radius();

		gp_Dir xDir = circ.XAxis().Direction();
		gp_Dir yDir = circ.YAxis().Direction();

		gp_Pnt startPnt, endPnt;
		if (!trimmedCurve.IsNull()) {
			trimmedCurve->D0(first, startPnt);
			trimmedCurve->D0(last, endPnt);
		}
		else {
			curve->D0(first, startPnt);
			curve->D0(last, endPnt);
		}

		gp_Vec startVec(center, startPnt);
		gp_Vec endVec(center, endPnt);

		startAngle = atan2(startVec.Dot(yDir), startVec.Dot(xDir));
		endAngle = atan2(endVec.Dot(yDir), endVec.Dot(xDir));

		if (startAngle < 0) startAngle += 2 * M_PI;
		if (endAngle < 0) endAngle += 2 * M_PI;

		startAngle = startAngle * 180.0 / M_PI;
		endAngle = endAngle * 180.0 / M_PI;
	}
	else if (curve->IsKind(STANDARD_TYPE(Geom_BSplineCurve))) {
		Handle(Geom_BSplineCurve) bsplineCurve = Handle(Geom_BSplineCurve)::DownCast(curve);
		if (!bsplineCurve.IsNull())
		{
			TColgp_Array1OfPnt poles = bsplineCurve->Poles();
			Standard_Integer numPoles = poles.Length();
			Standard_Real uFirst = bsplineCurve->FirstParameter();
			Standard_Real uLast = bsplineCurve->LastParameter();
			return;
		}
		return;
	}
	else if (curve->IsKind(STANDARD_TYPE(Geom_TrimmedCurve))) {
		return;
	}
	else {
		return;
	}
}