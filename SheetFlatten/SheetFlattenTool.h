#pragma once

#include <BRep_Tool.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_Curve.hxx>
#include <Geom_Line.hxx>
#include <Precision.hxx>
#include <TopoDS_Edge.hxx>
#include <TColgp_Array1OfPnt.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

#include <iostream>

namespace {

inline bool ArePolesCollinear(const TColgp_Array1OfPnt& controlPoints, double tolerance)
{
	const int lower = controlPoints.Lower();
	const int upper = controlPoints.Upper();
	if (upper - lower + 1 < 2) {
		return false;
	}

	int refIndex = lower + 1;
	while (refIndex <= upper &&
		controlPoints(lower).Distance(controlPoints(refIndex)) <= Precision::Confusion()) {
		++refIndex;
	}
	if (refIndex > upper) {
		return false;
	}

	gp_Vec refVec(controlPoints(lower), controlPoints(refIndex));
	if (refVec.Magnitude() <= Precision::Confusion()) {
		return false;
	}

	for (int i = refIndex + 1; i <= upper; ++i) {
		gp_Vec vec(controlPoints(lower), controlPoints(i));
		if (vec.Magnitude() <= Precision::Confusion()) {
			continue;
		}
		if (vec.Angle(refVec) > tolerance) {
			return false;
		}
	}
	return true;
}

} // namespace

inline bool IsEdgeLine(const TopoDS_Edge& edge)
{
	Standard_Real first = 0.0, last = 0.0;
	Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);

	if (curve.IsNull()) {
		std::cerr << "Error: The edge does not have a valid curve." << std::endl;
		return false;
	}

	if (curve->IsKind(STANDARD_TYPE(Geom_Line))) {
		return true;
	}

	if (curve->IsKind(STANDARD_TYPE(Geom_BSplineCurve))) {
		Handle(Geom_BSplineCurve) bsplineCurve = Handle(Geom_BSplineCurve)::DownCast(curve);
		if (bsplineCurve.IsNull()) {
			return false;
		}
		return ArePolesCollinear(bsplineCurve->Poles(), 1e-6);
	}

	if (curve->IsKind(STANDARD_TYPE(Geom_BezierCurve))) {
		Handle(Geom_BezierCurve) bezierCurve = Handle(Geom_BezierCurve)::DownCast(curve);
		if (bezierCurve.IsNull()) {
			return false;
		}
		return ArePolesCollinear(bezierCurve->Poles(), Precision::Angular());
	}

	return false;
}
