#pragma once



#include <Geom_BezierCurve.hxx>
#include <Geom_Circle.hxx>
#include <gp_Circ.hxx>
#include <Geom_Line.hxx>
#include <Geom_Circle.hxx>
#include <Geom_TrimmedCurve.hxx>

#include <BRep_Tool.hxx>
#include <Geom_Curve.hxx>
#include <Geom_BSplineCurve.hxx>
#include <TColgp_Array1OfPnt.hxx>
#include <gp_Pnt.hxx>
#include <stdexcept>

bool IsEdgeLine(const TopoDS_Edge& edge) {
	// ��ȡ�ߵļ�������
	Standard_Real first, last;
	Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);

	// ��������Ƿ�Ϊ��
	if (curve.IsNull()) {
		std::cerr << "Error: The edge does not have a valid curve." << std::endl;
		return false;
	}

	// �ж������Ƿ�Ϊ Geom_Line ����
	if (curve->IsKind(STANDARD_TYPE(Geom_Line))) {
		return true;  // ��������ֱ��
	}

	// �ж������Ƿ�Ϊ Geom_BSplineCurve ����
	if (curve->IsKind(STANDARD_TYPE(Geom_BSplineCurve))) {
		Handle(Geom_BSplineCurve) bsplineCurve = Handle(Geom_BSplineCurve)::DownCast(curve);

		// ��ȡ���Ƶ�
		TColgp_Array1OfPnt controlPoints = bsplineCurve->Poles();

		// �����Ƶ��Ƿ���
		if (controlPoints.Upper() < 2) {
			return false; // ����2�����Ƶ㣬�޷��ж��Ƿ�Ϊֱ��
		}

		gp_Vec dir(controlPoints(1), controlPoints(2));  // �����һ���͵ڶ������Ƶ�֮��ķ�������

		// ����������п��Ƶ㣬�����Ƿ��뷽����������
		for (int i = 3; i <= controlPoints.Upper(); ++i) {
			gp_Vec vec(controlPoints(1), controlPoints(i));  // �����һ�����Ƶ㵽��ǰ���Ƶ������
			if (vec.Angle(dir) > 1e-6) {
				return false;  // ��������в����ߵĿ��Ƶ㣬����false
			}
		}
		return true; // ���п��Ƶ㹲�ߣ�������Ϊ��ֱ��
	}

	// �ж������Ƿ�Ϊ Geom_BezierCurve ����
	if (curve->IsKind(STANDARD_TYPE(Geom_BezierCurve))) {
		Handle(Geom_BezierCurve) bezierCurve = Handle(Geom_BezierCurve)::DownCast(curve);

		// ��ȡ���Ƶ�
		TColgp_Array1OfPnt controlPoints = bezierCurve->Poles();

		// ������Ƶ�����2����ֱ�ӷ��� false
		if (controlPoints.Upper() < 2) {
			return false;
		}

		gp_Vec dir(controlPoints(1), controlPoints(2));  // �����һ���͵ڶ������Ƶ�֮��ķ�������

		// ����������п��Ƶ㣬�����Ƿ��뷽����������
		for (int i = 3; i <= controlPoints.Upper(); ++i) {
			gp_Vec vec(controlPoints(1), controlPoints(i));  // �����һ�����Ƶ㵽��ǰ���Ƶ������
			if (vec.Angle(dir) > Precision::Angular()) {
				return false;  // ��������в����ߵĿ��Ƶ㣬���� false
			}
		}
		return true; // ���п��Ƶ㹲�ߣ�������Ϊ��ֱ��
	}

	// ������������͵����ߣ��򷵻� false
	return false;
}