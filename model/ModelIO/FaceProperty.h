
/*******************************************************************************

����˵��

Poly_Connect_ex.h��
	����ļ��Ļ����ļ���Opencascade��Poly_Connect.hxx
	���ڵ���Poly_Connect����㷨��ʱ������ֳ���ִ����ϣ�polyedge�ͷŴ����Bug��
	�����ԭ���Ļ��������¶��ļ������˱༭��ʵ��Poly_Connect.hxx�ļ��а����ͷ�polyedge����
	���ǣ�ע�͵��ˣ���˽�������´򿪣�

���㷨��ע�͵��ComputeNormals()������ͨ���������ڵ�Ԫ��ƽ�����߷�����ķ��ߣ���׼ȷ
�����ComputeNormals()������ͨ��OCC�ڲ����������ڼ��Σ����������ϵ�ķ��߷���

*******************************************************************************/

#pragma once

#include <string>
#include <vector>
#include <algorithm>
#include <TopoDS_Face.hxx>
#include <TColgp_Array1OfPnt.hxx>
#include <TopLoc_Location.hxx>
#include <Poly_Array1OfTriangle.hxx>
#include <Poly_Triangle.hxx>
#include <Quantity_Color.hxx>
#include <TDF_Label.hxx>
#include <TCollection_AsciiString.hxx>
#include <TDF_Tool.hxx>
#include <BRep_Tool.hxx>
#include <TopoDS.hxx>
#include <Geom_Surface.hxx>
#include <gp_Trsf.hxx>

#include "Poly_Connect_ex.h"

using namespace std;

enum EdgeType
{
	FreeEdge,		// Single Edge in Ansa
	InnerEdge,		// Double Edge in Ansa
	ShareEdge		// Triple Edge in Ansa
};

struct EdgeProperty
{
	EdgeType edgeType;
	int id;
	vector<int> edges;
};

inline bool operator<(const EdgeProperty& p1, const EdgeProperty& p2)
{
	if (p1.edges < p2.edges)
	{
		return true;
	}
	else
	{
		return false;
	}
}

class FaceProperty
{
public:
	FaceProperty()
	{
		red = 0;
		green = 0;
		blue = 255;
		colorPriority = 0;
		hasColor = false;   // ← 新增：默认未着色
		label = "Null";
		name = "NoName";
	}

	bool hasColor;          // ← 新增
	int colorPriority;
	int red;
	int green;
	int blue;

	int id;

	//int faceId;
	////int alpha;
	//int sid;

	//int hashCode;

	TopoDS_Face faceObj;

	//unsigned long long faceAddress;

	string label;
	string name;

	// �������¹����ڵ㵥Ԫ���ߵ����ݽṹ��������ʹ��OCC�е����е����ݣ�ԭ���ǹ��������ݿ���ֱ�����뵽OpenGL��
	// ����DCiP�н�����Ⱦʱ��һ����Ҫ������ͬ��vector�����ܰѽ�����ݵ���Ⱦ����
	vector<double> points;
	vector<double> normals;
	vector<int> elements;
	vector<EdgeProperty> edgeProperties;
public:
	void BuildPoints(const TColgp_Array1OfPnt &aNodes, const TopLoc_Location &location)
	{
		const bool isIdentity = location.IsIdentity();
		const gp_Trsf& transform = location.Transformation();
		const Standard_Integer lower = aNodes.Lower();
		const Standard_Integer upper = aNodes.Upper();
		size_t out = points.size();
		points.resize(out + static_cast<size_t>(upper - lower + 1) * 3);

		for (Standard_Integer i = lower; i <= upper; ++i)
		{
			gp_Pnt vertex = aNodes.Value(i);
			if (!isIdentity)
			{
				vertex.Transform(transform);
			}

			points[out++] = vertex.X();
			points[out++] = vertex.Y();
			points[out++] = vertex.Z();
		}
	}

	void BuildElements(const Poly_Array1OfTriangle &aTri)
	{
		const Standard_Integer lower = aTri.Lower();
		const Standard_Integer upper = aTri.Upper();
		size_t out = elements.size();
		elements.resize(out + static_cast<size_t>(upper - lower + 1) * 3);

		for (Standard_Integer i = lower; i <= upper; ++i)
		{
			Standard_Integer nVertexIndex1 = 0;
			Standard_Integer nVertexIndex2 = 0;
			Standard_Integer nVertexIndex3 = 0;

			const Poly_Triangle& aTriangle = aTri.Value(i);
			aTriangle.Get(nVertexIndex1, nVertexIndex2, nVertexIndex3);

			// -1��Ϊ�˴�1��ʼ��Ϊ0��ʼ
			elements[out++] = nVertexIndex1 - 1;
			elements[out++] = nVertexIndex2 - 1;
			elements[out++] = nVertexIndex3 - 1;
		}
	}

	void SetColor(const Quantity_Color& aColor, int priority = 1)
	{
		if (hasColor && priority < colorPriority)
		{
			return;
		}

		Standard_Real r = 0.0;
		Standard_Real g = 0.0;
		Standard_Real b = 0.0;
		aColor.Values(r, g, b, Quantity_TOC_RGB);
		red = static_cast<int>(std::clamp(r, 0.0, 1.0) * 255.0 + 0.5);
		green = static_cast<int>(std::clamp(g, 0.0, 1.0) * 255.0 + 0.5);
		blue = static_cast<int>(std::clamp(b, 0.0, 1.0) * 255.0 + 0.5);
		colorPriority = priority;
		hasColor = true;   // ← 新增
	}

	void SetFaceLabel(const TDF_Label& _label)
	{
		TCollection_AsciiString entry;
		TDF_Tool::Entry(_label, entry);
		label = entry.ToCString();
	}
	//*
	//OCC��ȡ�ڵ㷨�ߣ�����ȷ
	void ComputeNormals()
	{
		TopLoc_Location location;
		Handle(Poly_Triangulation) theTris = BRep_Tool::Triangulation(faceObj, location);

		if (theTris.IsNull())
		{
			return;
		}

		if (!theTris->HasNormals()) {
			Poly::ComputeNormals(theTris);
		}

		if (theTris->HasNormals()) {
			normals = POLY_TRIGULATION_NORMALS(theTris);
			return;
		}

#if 0
		// take in face the surface location
		const TopoDS_Face aZeroFace =
			TopoDS::Face(faceObj.Located(TopLoc_Location()));
		Handle(Geom_Surface) aSurf = BRep_Tool::Surface(aZeroFace);
		const Poly_Array1OfTriangle &aTriangles = POLY_TRIGULATION_TRIANGLES(theTris);
		if (!theTris->HasUVNodes() || aSurf.IsNull()) {
			// compute normals by averaging triangulation normals sharing
			// the same vertex
			Poly::ComputeNormals(theTris);
			return;
		}

		const Standard_Real aTol = Precision::Confusion();
		//const TColgp_Array1OfPnt2d &aNodesUV = theTris->UVNodes();
		const TColgp_Array1OfPnt2d &aNodesUV = POLY_TRIGULATION_UVNODES(theTris);
		//const TColgp_Array1OfPnt &aNodes = theTris->Nodes();
		const TColgp_Array1OfPnt &aNodes = POLY_TRIGULATION_NODES(theTris);
		gp_Dir aNorm;

		for (Standard_Integer aNodeIter = aNodes.Lower(); aNodeIter <= aNodes.Upper(); ++aNodeIter)
		{
			if (GeomLib::NormEstim(aSurf, aNodesUV.Value(aNodeIter), aTol, aNorm) > 1)
			{
				Poly_Connect_Ex thePolyConnect;
				thePolyConnect.Load(theTris);

				// compute flat normals
				gp_XYZ eqPlan(0.0, 0.0, 0.0);
				Standard_Integer aTri[3];
				for (thePolyConnect.Initialize(aNodeIter); thePolyConnect.More(); thePolyConnect.Next())
				{
					aTriangles(thePolyConnect.Value()).Get(aTri[0], aTri[1], aTri[2]);
					const gp_XYZ v1(aNodes(aTri[1]).Coord() - aNodes(aTri[0]).Coord());
					const gp_XYZ v2(aNodes(aTri[2]).Coord() - aNodes(aTri[1]).Coord());
					const gp_XYZ vv = v1 ^ v2;
					const Standard_Real aMod = vv.Modulus();
					if (aMod >= aTol) {
						eqPlan += vv / aMod;
					}
				}
				const Standard_Real aModMax = eqPlan.Modulus();
				aNorm = (aModMax > aTol) ? gp_Dir(eqPlan) : gp::DZ();
			}

			normals.push_back(aNorm.X());
			normals.push_back(aNorm.Y());
			normals.push_back(aNorm.Z());
		}

#endif
	}
	//*/
	/*
	// ƽ�����߷�����ڵ㷨��
	void ComputeNormals()
	{
		normals.resize(points.size());

		for (unsigned int i = 0, il = elements.size(); i < il; i += 3) {

			// elements��1��ʼ��������0������-1
			int vA = elements[i + 0];
			int vB = elements[i + 1];
			int vC = elements[i + 2];

			if (vA == 0 || vB == 0 || vC == 0)
			{
				int a = 1;
			}

			gp_Vec pA(points[vA * 3], points[vA * 3 + 1], points[vA * 3 + 2]);
			gp_Vec pB(points[vB * 3], points[vB * 3 + 1], points[vB * 3 + 2]);
			gp_Vec pC(points[vC * 3], points[vC * 3 + 1], points[vC * 3 + 2]);

			gp_Vec cb = pC - pB;
			gp_Vec ab = pA - pB;
			cb = cb ^ ab;

			gp_Vec nA(normals[vA * 3], normals[vA * 3 + 1], normals[vA * 3 + 2]);
			gp_Vec nB(normals[vB * 3], normals[vB * 3 + 1], normals[vB * 3 + 2]);
			gp_Vec nC(normals[vC * 3], normals[vC * 3 + 1], normals[vC * 3 + 2]);

			nA = nA + cb;
			nB = nB + cb;
			nC = nC + cb;

			normals[vA * 3] = nA.X();
			normals[vA * 3 + 1] = nA.Y();
			normals[vA * 3 + 2] = nA.Z();

			normals[vB * 3] = nB.X();
			normals[vB * 3 + 1] = nB.Y();
			normals[vB * 3 + 2] = nB.Z();

			normals[vC * 3] = nC.X();
			normals[vC * 3 + 1] = nC.Y();
			normals[vC * 3 + 2] = nC.Z();
		}

		for (unsigned int i = 0, il = normals.size(); i < il; i += 3) {
			gp_XYZ _nor(normals[i], normals[i + 1], normals[i + 2]);

			const Standard_Real aModMax = _nor.Modulus();
			gp_Dir aNorm = (aModMax > 1e-6) ? gp_Dir(_nor) : gp::DZ();

			normals[i] = aNorm.X();
			normals[i + 1] = aNorm.Y();
			normals[i + 2] = aNorm.Z();
		}
	}
	*/
	void Dump()
	{
		cout << "Face Property: " << endl;
		cout << "Color Red  : " << red << endl;
		cout << "Color Green: " << green << endl;
		cout << "Color Blue : " << blue << endl;
		cout << "id   : " << id << endl;
		cout << "points size: " << points.size() << endl;
		cout << "elems  size: " << elements.size() << endl;
		cout << endl;
	}

};
