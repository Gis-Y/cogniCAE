#ifndef SHEETFLATTENCORE_H
#define SHEETFLATTENCORE_H

#include <GeomAbs_SurfaceType.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <Geom_BSplineSurface.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
//#include <GeomConvert_SurfToAnaSurf.hxx>
//#include <GeomConvert_CurveToAnaCurve.hxx>
#include <Geom_Plane.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
#include <BRepGProp.hxx>
#include <GeomLib.hxx>
#include <GeomAPI.hxx>
#include <TopoDS.hxx>
#include <GeomLib_IsPlanarSurface.hxx>
#include <gp_Vec.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepIntCurveSurface_Inter.hxx>
#include <IntTools_EdgeEdge.hxx>
#include <GeomLProp_SLProps.hxx>
#include <ProjLib.hxx>
#include <IntAna2d_AnaIntersection.hxx>
#include <Geom_Ellipse.hxx>
#include <GCPnts_UniformAbscissa.hxx>
#include <Geom_BezierCurve.hxx>
#include"SheetFlattenTool.h"

#include "private/ModelIO/ModelIO.h"
#include "tcl_5.0.6/tree.h"
#include "SheetFlattenBase.h"
#include "SheetFlattenFitting.h"
#include"SheetFlattenEdgeData.h"
#include"SheetFlattenProcess.h"

#include <iostream>
#include <cmath>
#include <limits>
#include <numeric>
#include <vector>
using namespace std;
using namespace tcl;


class SheetFlattenCore
{
public:
	SheetFlattenCore()
	{
		aMeshParams.Deflection = 0.02;
		aMeshParams.Angle = 0.1;
		aMeshParams.Relative = Standard_True;
		aMeshParams.InParallel = Standard_True;
		aMeshParams.MinSize = Precision::Confusion();
		aMeshParams.InternalVerticesMode = Standard_True;
		aMeshParams.ControlSurfaceDeflection = Standard_True;
		aMeshParams.MeshAlgo = IMeshTools_MeshAlgoType_Delabella;

		//CurveDeflection = 0.001;
		//AngularDeflection = 1 / M_PI_4;

		faceid = 0;
		refId = 0;
	}
public:
	bool Read(const string& filePath);
	void setdoc(const Handle(TDocStd_Document)& document);
	int Perform();

	double GetFacesAngle(const TopoDS_Edge& edge);
	void setSoltEdges(const set<TopoDS_Edge>& edges);
	void setSplitEdges(const set<TopoDS_Edge>& edges);
	void setSoltListId(const vector<Standard_Integer>& data);
	void setSplitListId(const vector<Standard_Integer>& data);

	// 设置调试输出目录，结尾需包含路径分隔符，如 "D:\\output\\"
	// 不设置时默认为当前工作目录
	void setOutputDir(const string& dir) { m_sOutputDir = dir; }

	// 设置最终 DXF 输出路径，如 "D:\\result.dxf"
	// 会在 Perform() 内传给 SheetFlattenProcess，generate() 最终写入时使用
	void setDxfPath(const string& path) { m_sDxfPath = path; }

private:

	void BuildEdgeAdjFacesMap(const TopoDS_Shape& objShape);
	void BuildFacesAngleMap();
	bool BuildFlattenTree(const TopoDS_Shape& objShape);
	void BuildAutoSplitTree(const TopoDS_Shape& objShape);
	void process();
	bool isFacePlane(const TopoDS_Face& face);
	void BuildFlattenTreeNode(tree<FlattenFaceNode>::iterator it);
	void Jigsaw(tree<FlattenFaceNode>::iterator fatherIt);
	void Fitting(tree<FlattenFaceNode>::iterator it);

	void DumpTree(tree<FlattenFaceNode>::pre_order_iterator it);
	void DumpTree(tree<FlattenFaceNode>::level_order_iterator it);
	void DumpTree(tree<FlattenFaceNode>::iterator it);

	bool CalculateAngleBetweenFaces(const TopoDS_Face& faceBase, const TopoDS_Face& faceTarget, double& angle);
	//gp_Pnt ProjectPointToPlane(const gp_Pnt& point, const gp_Pln& plane);

private:
	Handle(TDocStd_Document) doc;
	TopoDS_Compound aCompound;
	BRep_Builder aBuilder;
	IMeshTools_Parameters aMeshParams;

	FlattenFaceNode rootNode;		// 这里定义这个变量是为了对应指定基准面展开时，交互定义
	vector<FlattenFaceNode> m_vector_rootNodes;
	tree< FlattenFaceNode> shapeTree;
	vector< tree< FlattenFaceNode>> m_vector_shapTrees;
	vector<FlattenFace> aFlattenFaces;

	FlattenFace m_flat;
	TopTools_IndexedMapOfShape faceMap;
	multimap<TopoDS_Edge, pair<int, int>> m_EdgeToEdgeDataIndex;
	multimap<TopoDS_Edge, pair<int, int>> m_3dEdgeToEdgeDataIndex;

private:
	SheetFlattenProcess  m_process;
	map<TopoDS_Edge, pair<TopoDS_Edge, CurveType>> m_m3dTo2d;
	//unordered_multimap< TopoDS_Edge, tuple<TopoDS_Edge, CurveType, set<TopoDS_Edge>,bool>> m_3D_2D_2Ds;
	vector< tuple<TopoDS_Edge, TopoDS_Edge, CurveType, set<TopoDS_Edge>, bool>> m_3D_2D_2Ds;
	std::vector<TopoDS_Edge> m_insertionOrder; // 记录插入顺序
	vector<vector<SheetFlattenEdgeData>> m_vEdgeDatas;
	vector<SheetFlattenEdgeData> m_EdgeDatas;
	SheetFlattenEdgeData m_EdgeData;
private:
	vector<Standard_Integer> m_SoltListId;
	vector<Standard_Integer> m_SplitListId;
	set<TopoDS_Edge> m_userSplitEdges;
	set<TopoDS_Edge> m_setSplitEdges;
	set<TopoDS_Edge> m_setTreeEdges;
	set<TopoDS_Edge> m_setSoltEdges;
	map<TopoDS_Edge, set<TopoDS_Face> > mapEdgeAdjFaces;
	map<TopoDS_Edge, pair<TopoDS_Face, int>> m_mapEdge_Faces;
	map<TopoDS_Edge, TopoDS_Face> m_mapEdge_Face;
	vector<tuple<TopoDS_Edge, TopoDS_Face>> m_VectorEdge_Face;
	map<TopoDS_Edge, double> mapFacesAngle;
	set<TopoDS_Face> finishedFaces;
	vector<TopoDS_Face> m_vector_AllFaces;
	int faceid;
	int refId;
	// 调试文件统一输出目录，由 setOutputDir() 配置，默认为当前目录
	string m_sOutputDir;
	// 最终 DXF 输出路径，由 setDxfPath() 配置，传给 m_process.setResultFilePath()
	string m_sDxfPath;

};

void SheetFlattenCore::setSoltListId(const vector<Standard_Integer>& data)
{
	m_SoltListId = data;
}

void SheetFlattenCore::setSplitListId(const vector<Standard_Integer>& data)
{
	m_SplitListId = data;
}


inline bool SheetFlattenCore::Read(const string& filePath)
{
	sf::ModelIO* modelIO = new sf::ModelIO();
	if (modelIO->Read(filePath))
	{
		doc = modelIO->GetDoc();
		delete modelIO;
		return true;
	}
	else
	{
		delete modelIO;
		return false;
	}
}

void SheetFlattenCore::setdoc(const Handle(TDocStd_Document)& document)
{
	doc = document;
}

void SheetFlattenCore::setSoltEdges(const set<TopoDS_Edge>& edges)
{
	m_setSoltEdges = edges;
}

void SheetFlattenCore::setSplitEdges(const set<TopoDS_Edge>& edges)
{
	m_userSplitEdges = edges;
	m_setSplitEdges = edges;
}

inline int SheetFlattenCore::Perform()
{
	Handle(XCAFDoc_ShapeTool)ST = XCAFDoc_DocumentTool::ShapeTool(doc->Main());

	TDF_LabelSequence Labels;
	ST->GetFreeShapes(Labels);

	aBuilder.MakeCompound(aCompound);

	for (int idx = 1; idx <= Labels.Length(); ++idx)
	{
		TDF_Label theLabel = Labels.ChangeValue(idx);
		TopoDS_Shape objShape;
		ST->GetShape(theLabel, objShape);

		// The unfolded boundary is reconstructed from triangulation nodes. Reuse of
		// a coarse relative mesh makes large-radius curves visibly drift.
		BRepTools::Clean(objShape);
		BRepMesh_IncrementalMesh(objShape, aMeshParams);

		// 每个 Label 对应一个独立的 shape，处理前必须重置所有 per-shape 状态。
		// 这些成员变量只对当前 shape 有意义，若不清空会导致：
		//   - mapEdgeAdjFaces：前一 shape 的面混入当前 shape 的边邻接关系
		//   - mapFacesAngle：旧角度数据污染当前 shape 的折弯判断
		//   - finishedFaces：前一 shape 的面被误判为"已处理"，跳过合法子节点
		//   - faceMap：数据串扰
		// 注：m_insertionOrder 在 process() 内的树循环中按树清理，不需要在此处清理
		finishedFaces.clear();
		mapEdgeAdjFaces.clear();
		mapFacesAngle.clear();
		m_setSplitEdges = m_userSplitEdges;
		m_setTreeEdges.clear();
		faceMap.Clear();          // TopTools_IndexedMapOfShape 用 Clear()

		BuildEdgeAdjFacesMap(objShape);
		BuildFacesAngleMap();
		BuildAutoSplitTree(objShape);

		if (!BuildFlattenTree(objShape))
		{
			return 1;	// 没有root face
		}
		else {
			process();
		}
	}

	// 将 DXF 路径传给 process，generate() 内使用；未设置时 process 内默认为 "output.dxf"
	if (!m_sDxfPath.empty())
		m_process.setResultFilePath(m_sDxfPath);
	m_process.generate();
	return 0;
}
inline double SheetFlattenCore::GetFacesAngle(const TopoDS_Edge& edge)
{
	return mapFacesAngle[edge];
}
inline void SheetFlattenCore::BuildEdgeAdjFacesMap(const TopoDS_Shape& objShape)
{
	for (TopExp_Explorer faceExp(objShape, TopAbs_FACE); faceExp.More(); faceExp.Next())
	{
		//faceMap.Add(faceExp.Current());
		const TopoDS_Face& objFace = TopoDS::Face(faceExp.Current());
		// m_vector_AllFaces 已不再使用（原用于 BuildFlattenTree 终止条件，
		// 现已改为直接遍历 objShape 中的面做判断，见 BuildFlattenTree）。
		for (TopExp_Explorer edgeExp(objFace, TopAbs_EDGE); edgeExp.More(); edgeExp.Next())
		{
			faceMap.Add(edgeExp.Current());
			const TopoDS_Edge& objEdge = TopoDS::Edge(edgeExp.Current());
			set<TopoDS_Face> aFaces;
			if (mapEdgeAdjFaces.find(objEdge) != mapEdgeAdjFaces.end())
			{
				mapEdgeAdjFaces[objEdge].insert(objFace);
			}
			else
			{
				//set<TopoDS_Face> aFaces;
				aFaces.insert(objFace);
				mapEdgeAdjFaces[objEdge] = aFaces;
			}
		}
	}
}
inline void SheetFlattenCore::BuildFacesAngleMap()
{
	for (auto item : mapEdgeAdjFaces)
	{
		if (item.second.size() != 2)
		{
			continue;
		}
		double angle;

		set<TopoDS_Face>::iterator iter = item.second.begin();

		TopoDS_Face faceBase = *iter;
		iter++;

		TopoDS_Face faceTarget = *iter;

		if (CalculateAngleBetweenFaces(faceBase, faceTarget, angle))
		{
			mapFacesAngle.insert(make_pair(item.first, angle));
		}
	}
}
// 函数计算两面夹角
inline bool SheetFlattenCore::CalculateAngleBetweenFaces(const TopoDS_Face& faceBase, const TopoDS_Face& faceTarget, double& angle)
{
	// 计算面积是为了调试时用面积区分面
	//GProp_GProps System;
	//BRepGProp::SurfaceProperties(faceBase, System);
	//double faceBaseArea = System.Mass();
	//BRepGProp::SurfaceProperties(faceTarget, System);
	//double faceTargetArea = System.Mass();

	//cout << "Area: " << faceBaseArea << "  " << faceTargetArea << endl;

	// 获取第一个面的法向量
	Handle(Geom_Surface) surfaceBase = BRep_Tool::Surface(faceBase);
	GeomLProp_SLProps propsBase(surfaceBase, 0.5, 0.5, 1, Precision::Confusion());
	if (!propsBase.IsNormalDefined()) {
		std::cerr << "法向量未定义" << std::endl;
		return false;
	}

	gp_Dir normalBase = propsBase.Normal();
	normalBase = -normalBase;

	// 获取第二个面的法向量
	Handle(Geom_Surface) surfaceTarget = BRep_Tool::Surface(faceTarget);
	GeomLProp_SLProps propsTarget(surfaceTarget, 0.5, 0.5, 1, Precision::Confusion());
	if (!propsTarget.IsNormalDefined()) {
		std::cerr << "法向量未定义" << std::endl;
		return false;
	}
	gp_Dir normalTarget = propsTarget.Normal();
	normalTarget = -normalTarget;
	if (normalTarget.IsEqual(normalBase, 1e-6))
	{
		angle = 0.;
		return true;
	}
	gp_Dir crossNormal = normalBase.Crossed(normalTarget);
	if (gp_Vec(crossNormal).Magnitude() < gp::Resolution())
	{
		return false;
	}

	// 计算夹角（弧度）
	angle = normalBase.Angle(normalTarget);

	// 判断两个Face是正折还是反折

	// 计算形心，创建投影平面plane
	GProp_GProps gpropsBase;
	BRepGProp::SurfaceProperties(faceBase, gpropsBase);
	gp_Pnt centerBase = gpropsBase.CentreOfMass();

	GProp_GProps gpropsTarget;
	BRepGProp::SurfaceProperties(faceTarget, gpropsTarget);
	gp_Pnt centerTarget = gpropsTarget.CentreOfMass();

	gp_Pln plane(centerBase, crossNormal);

	//按照法线方向将形心平移，定义一个新的点
	// 设定平移距离
	Standard_Real distance = 100.0;

	gp_Vec transVecBase = distance * gp_Vec(normalBase);
	gp_Pnt centerBaseTrs = centerBase.Translated(transVecBase);

	gp_Vec transVecTarget = distance * gp_Vec(normalTarget);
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

	if (fabs(angle2d) < 1e-6)
	{
		angle = angle + M_PI;
		//angle = angle * 180.0 / M_PI + 180;
	}

	//cout << angle * 180.0 / M_PI << endl;

	return true;
}
//端点是否相同
bool AreEdgesSameEndpoints(const TopoDS_Edge& edge1, const TopoDS_Edge& edge2) {
	// 获取第一条边的两个端点
	TopoDS_Vertex v1_1 = TopExp::FirstVertex(edge1);
	TopoDS_Vertex v1_2 = TopExp::LastVertex(edge1);
	gp_Pnt p1_1 = BRep_Tool::Pnt(v1_1);
	gp_Pnt p1_2 = BRep_Tool::Pnt(v1_2);

	// 获取第二条边的两个端点
	TopoDS_Vertex v2_1 = TopExp::FirstVertex(edge2);
	TopoDS_Vertex v2_2 = TopExp::LastVertex(edge2);
	gp_Pnt p2_1 = BRep_Tool::Pnt(v2_1);
	gp_Pnt p2_2 = BRep_Tool::Pnt(v2_2);

	// 判断两条边的端点是否相同（无论顺序）
	bool test = p1_1.IsEqual(p2_2, Precision::Confusion());
	bool test1 = p1_2.IsEqual(p2_1, Precision::Confusion());
	bool sameStartEnd = p1_1.IsEqual(p2_1, 1.e-4) && p1_2.IsEqual(p2_2, 1.e-4);
	bool sameEndStart = p1_1.IsEqual(p2_2, 1.e-4) && p1_2.IsEqual(p2_1, 1.e-4);

	return sameStartEnd || sameEndStart;
}

void FindMatchingFirstElements(const vector<tuple<TopoDS_Edge, TopoDS_Edge, CurveType, set<TopoDS_Edge>, bool>>& m_3D_2D_2Ds, const TopoDS_Edge& targetEdge, vector<int>& indices) {



	for (size_t i = 0; i < m_3D_2D_2Ds.size(); ++i) {
		TopoDS_Edge baseEdge = get<0>(m_3D_2D_2Ds[i]);
		if (baseEdge.TShape() == targetEdge.TShape() && baseEdge.Location().IsEqual(targetEdge.Location())) { // 比较 tuple 的第一个元素
			indices.push_back(i);
		}
	}
	return;


}



void SheetFlattenCore::process()
{
	int i = -1, j = -1;
	for (auto& elem : m_vector_shapTrees)
	{
		++i;
		bool flagSame = false;
		int flagtime = 1;//第几次访问
		Jigsaw(elem.begin());

		Fitting(elem.begin());
		// 修复：原来用 map<TopoDS_Edge, TopoDS_Edge> 记录 3D→2D 映射，
		// 当同一条3D边对应多条2D边（翻边/Hem）时，operator[] 会覆盖旧值，
		// 导致第三次访问时 m_EdgeToEdgeDataIndex 二次查找拿到错误索引。
		// 改为 map<TopoDS_Edge, vector<int>> 直接记录所有出现过的 j 索引，
		// 追加而不覆盖，setSame3DEdgeIndex 的互相引用始终基于第一次出现的索引。
		map<TopoDS_Edge, vector<int>> finish3D_2D;
		for (auto& elem : m_3D_2D_2Ds)
		{
			++j;
			flagSame = false;
			vector<int> indices;
			FindMatchingFirstElements(m_3D_2D_2Ds, std::get<0>(elem), indices);
			size_t count = indices.size();

			auto it3d = finish3D_2D.find(std::get<0>(elem));
			if (it3d != finish3D_2D.end())
			{
				// 取第一次出现时的 j 索引，直接从 vector 中读取，无需二次查找
				int firstJ = it3d->second[0];
				m_EdgeData.setSame3DEdgeIndex(firstJ);
				m_EdgeDatas[firstJ].setSame3DEdgeIndex(j);

				if (count == 2) {
					const TopoDS_Edge& edge1 = std::get<1>(m_3D_2D_2Ds[indices[0]]);
					const TopoDS_Edge& edge2 = std::get<1>(m_3D_2D_2Ds[indices[1]]);
					if (!AreEdgesSameEndpoints(edge1, edge2)) {
						m_EdgeData.setHemFlag(0);
						m_EdgeData.setFinish(true);
					}
					else
					{
						flagSame = true;
					}
				}
			}



			m_EdgeData.setSelfIndex(j);
			m_EdgeData.setEdge_3d(std::get<0>(elem));
			m_EdgeData.setHemEdge(std::get<4>(elem));
			m_EdgeData.setface(std::get<1>(m_VectorEdge_Face[j]));
			if (mapEdgeAdjFaces.find(std::get<0>(elem)) != mapEdgeAdjFaces.end())
			{
				vector<TopoDS_Face> aFaces(mapEdgeAdjFaces.find(std::get<0>(elem))->second.begin(), mapEdgeAdjFaces.find(std::get<0>(elem))->second.end());
				if (aFaces.size() >= 2 && flagSame)
				{
					m_EdgeData.setBendEdge(true);
				}
				m_EdgeData.setVector_face(aFaces);
			}

			if (mapFacesAngle.find(std::get<0>(elem)) != mapFacesAngle.end())
			{
				double angle = mapFacesAngle.find(std::get<0>(elem))->second;
				m_EdgeData.setAngle(angle);
				if (angle < M_PI)
				{
					m_EdgeData.setNegativeBend(true);
				}
			}
			if (m_setSoltEdges.find(std::get<0>(elem)) != m_setSoltEdges.end())
			{
				m_EdgeData.setSoltEdge(true);
			}
			if (m_setSplitEdges.find(std::get<0>(elem)) != m_setSplitEdges.end())
			{

				m_EdgeData.setSplitEdge(true);
				m_EdgeData.setBendEdge(false);
			}
			m_EdgeData.setSet_sameFaceEdges_2d(std::get<3>(elem));
			m_EdgeData.setEdge_Index2D(std::get<1>(elem));
			m_EdgeData.SetCurveType(std::get<2>(elem));
			if (std::get<2>(elem) != LineCurve)
			{
				m_EdgeData.setBendEdge(false);
			}
			m_EdgeDatas.emplace_back(m_EdgeData);
			m_EdgeData.clear();
			m_EdgeToEdgeDataIndex.emplace(std::get<1>(elem), make_pair(i, j));
			m_3dEdgeToEdgeDataIndex.emplace(std::get<0>(elem), make_pair(i, j));
			// 追加当前 j 到列表，不覆盖，保留所有出现过的索引
			finish3D_2D[std::get<0>(elem)].push_back(j);
		}

		j = -1;
		m_vEdgeDatas.emplace_back(m_EdgeDatas);
		m_EdgeDatas.clear();
		m_3D_2D_2Ds.clear();
		m_VectorEdge_Face.clear();
		m_insertionOrder.clear();  // 与 m_3D_2D_2Ds 同步清理，每棵树独立记录插入顺序
	}
	m_process.set3dEdgeIndex(m_3dEdgeToEdgeDataIndex);
	m_process.setEdgeData(m_vEdgeDatas);
	m_process.setOldEdgeIndex(m_EdgeToEdgeDataIndex);
	SaveDxfFile saveFile;
	//saveFile.SaveDxf(m_flat.ai, m_flat.ai1, m_flat.ai2, "D:\\1_work\\test.dxf");

	// 修复：处理完当前 shape 的所有树后，清空树列表。
	// m_vector_shapTrees 和 m_vector_rootNodes 只在本次 process() 中有意义，
	// 数据已转存至 m_vEdgeDatas。若不清空，下一个 Label 调用 process() 时
	// 会重新遍历这些旧树，导致 m_vEdgeDatas 出现重复数据。
	m_vector_shapTrees.clear();
	m_vector_rootNodes.clear();
}

inline bool SheetFlattenCore::BuildFlattenTree(const TopoDS_Shape& objShape)
{
	cout << "BuildFlattenTree..." << endl;

	// 修复：不再依赖全局累积的 m_vector_AllFaces 做终止判断。
	// 改为直接遍历当前 objShape 的所有面，检查是否仍有未处理的面。
	// 原来的 m_vector_AllFaces 是跨多个 Label/Shape 累积添加的，
	// 与 finishedFaces 做大小比较在多体/多Label场景下语义错误。
	bool hasUnfinishedFace = false;
	for (TopExp_Explorer faceExp(objShape, TopAbs_FACE); faceExp.More(); faceExp.Next())
	{
		const TopoDS_Face& objFace = TopoDS::Face(faceExp.Current());
		if (finishedFaces.find(objFace) == finishedFaces.end())
		{
			hasUnfinishedFace = true;
			break;
		}
	}

	if (hasUnfinishedFace)
	{
		FlattenFaceNode aRootNode;
		tree<FlattenFaceNode> aShapeTree;
		m_vector_shapTrees.emplace_back(aShapeTree);
		m_vector_rootNodes.emplace_back(aRootNode);
		tree<FlattenFaceNode>& aShapeTree_ref = m_vector_shapTrees.back();
		FlattenFaceNode& aRootNode_ref = m_vector_rootNodes.back();

		// 如果没有指定root face，则找出面积最大的平面
		if (aRootNode_ref.isNull())
		{
			// 找到面积最大的平面作为root face
			double area = -1e6;
			TopoDS_Face maxAreaFace;
			for (TopExp_Explorer faceExp(objShape, TopAbs_FACE); faceExp.More(); faceExp.Next())
			{
				const TopoDS_Face& objFace = TopoDS::Face(faceExp.Current());
				if (finishedFaces.find(objFace) != finishedFaces.end())
				{
					continue;
				}
				/*if (!isFacePlane(objFace))
				{
					continue;
				}*/

				// 定义变量来存储属性
				GProp_GProps props;
				// 计算面的属性
				BRepGProp::SurfaceProperties(objFace, props);
				// 获取面的面积

				if (fabs(props.Mass()) > area)
				{
					maxAreaFace = objFace;
					area = fabs(props.Mass());
				}
			}

			aRootNode_ref.flattenFace.Init(maxAreaFace);
		}

		// 如果没有平面
		if (aRootNode_ref.isNull())
		{
			return false;
		}
		else
		{
			aRootNode_ref.flattenFace.OneStepFlattenFace();

			//rootNode.flattenFace.DumpNasEx("F:\\FaceInit_" + to_string(faceid) + ".nas", 0);

			string nasFile = m_sOutputDir + "FaceOnestep_" + to_string(faceid++) + ".nas";

			//rootNode.flattenFace.DumpNasEx(nasFile, 1);
		}

		aRootNode_ref.id = ++refId;
		tree<FlattenFaceNode>::iterator it = aShapeTree_ref.insert(aRootNode_ref);
		finishedFaces.insert(aRootNode_ref.flattenFace.face);

		BuildFlattenTreeNode(it);
		BuildFlattenTree(objShape);  // 递归处理同一 shape 内剩余的不连通区域

	}
	/*int i = -1, j = -1;
	for(auto elem :m_vector_shapTrees)
	{
		++i;
		Jigsaw(elem.begin());

		Fitting(elem.begin());
		for (auto elem : m_m3dTo2d)
		{
			++j;
			m_EdgeData.setEdge_3d(elem.first);
			if (mapEdgeAdjFaces.find(elem.first) != mapEdgeAdjFaces.end())
			{
				vector<TopoDS_Face> aFaces(mapEdgeAdjFaces.find(elem.first)->second.begin(), mapEdgeAdjFaces.find(elem.first)->second.end());
				m_EdgeData.setVector_face(aFaces);
			}
			if (mapFacesAngle.find(elem.first) != mapFacesAngle.end())
			{
				double angle = mapFacesAngle.find(elem.first)->second;
				m_EdgeData.setAngle(angle);
				if (angle < M_PI)
				{
					m_EdgeData.setPositiveBend(true);
				}
			}
			if (mapFacesAngle.find(elem.first) != mapFacesAngle.end())
			{
				m_EdgeData.setAngle(mapFacesAngle.find(elem.first)->second);
			}
			if (m_mapSoltEdges.find(elem.first) != m_mapSoltEdges.end())
			{
				m_EdgeData.setSoltEdge(true);
			}
			if (m_mapSplitEdges.find(elem.first) != m_mapSplitEdges.end())
			{
				m_EdgeData.setSplitEdge(true);
			}
			m_EdgeData.setEdge_Index2D(elem.second);
			m_EdgeDatas.emplace_back(m_EdgeData);
			m_EdgeData.clear();
			m_EdgeToEdgeDataIndex[elem.second] = make_pair(i, j);
			m_3dEdgeToEdgeDataIndex[elem.first] = make_pair(i, j);
		}
		j = -1;
		m_vEdgeDatas.emplace_back(m_EdgeDatas);
		m_EdgeDatas.clear();
		m_m3dTo2d.clear();
	}

	m_process.setEdgeData(m_vEdgeDatas);
	m_process.setOldEdgeIndex(m_EdgeToEdgeDataIndex);
	SaveDxfFile saveFile;
	saveFile.SaveDxf(m_flat.ai, m_flat.ai1, m_flat.ai2, "D:\\1_work\\test.dxf");*/
	// 如果没有指定root face，则找出面积最大的平面
	/*
	if (rootNode.isNull())
	{
		// 找到面积最大的平面作为root face
		double area = -1e6;
		TopoDS_Face maxAreaFace;
		for (TopExp_Explorer faceExp(objShape, TopAbs_FACE); faceExp.More(); faceExp.Next())
		{
			const TopoDS_Face& objFace = TopoDS::Face(faceExp.Current());

			if (!isFacePlane(objFace))
			{
				continue;
			}

			// 定义变量来存储属性
			GProp_GProps props;
			// 计算面的属性
			BRepGProp::SurfaceProperties(objFace, props);
			// 获取面的面积

			if (fabs(props.Mass()) > area)
			{
				maxAreaFace = objFace;
				area = fabs(props.Mass());
			}
		}

		rootNode.flattenFace.Init(maxAreaFace);
	}

	// 如果没有平面
	if (rootNode.isNull())
	{
		return false;
	}
	else
	{
		rootNode.flattenFace.OneStepFlattenFace();

		//rootNode.flattenFace.DumpNasEx("F:\\FaceInit_" + to_string(faceid) + ".nas", 0);

		string nasFile = "E:\\FaceOnestep_" + to_string(faceid++) + ".nas";

		//rootNode.flattenFace.DumpNasEx(nasFile, 1);
	}

	rootNode.id = ++refId;
	tree<FlattenFaceNode>::iterator it = shapeTree.insert(rootNode);
	finishedFaces.insert(rootNode.flattenFace.face);

	BuildFlattenTreeNode(it);

	//cout << "finishedFaces hash: " << endl;
	//for (set<TopoDS_Face>::iterator iter = finishedFaces.begin(); iter != finishedFaces.end(); iter++)
	//{
	//	cout << hash<TopoDS_Face>{}(*iter) << endl;
	//}

	//for (typename tree<FlattenFaceNode>::pre_order_iterator pit = shapeTree.pre_order_begin(); pit != shapeTree.pre_order_end(); pit++)
	//{
	//	cout << pit.node()->get()->id << endl;
	//}

	Jigsaw(it);

	Fitting(it);
	*/
	return true;
}

// 判断是否为直线
bool IsLine(const std::vector<gp_Pnt>& points) {
	if (points.size() < 2) return false;

	size_t refIndex = 1;
	while (refIndex < points.size() &&
		points[0].Distance(points[refIndex]) <= Precision::Confusion()) {
		++refIndex;
	}
	if (refIndex >= points.size()) return false;

	// 以第一个有效点和第二个有效点确定参考直线方向
	gp_Vec refVec(points[0], points[refIndex]);
	refVec.Normalize();

	for (size_t i = refIndex + 1; i < points.size(); ++i) {
		gp_Vec currentVec(points[0], points[i]);
		if (currentVec.Magnitude() <= Precision::Confusion()) {
			continue;
		}
		currentVec.Normalize();

		// 检查当前向量是否与参考向量平行
		if (!refVec.IsParallel(currentVec, Precision::Angular())) {
			return false; // 不平行则不是直线
		}
	}
	return true;
}

bool CheckEdgeType(const TopoDS_Edge& edge) {
	// 将边适配为几何曲线
	BRepAdaptor_Curve adaptor(edge);
	Standard_Real first = adaptor.FirstParameter();
	Standard_Real last = adaptor.LastParameter();

	// 离散化点数
	const int numPoints = 10;
	std::vector<gp_Pnt> points;

	// 按参数均匀离散点
	for (int i = 0; i <= numPoints; ++i) {
		Standard_Real t = first + (last - first) * i / numPoints;
		gp_Pnt p;
		adaptor.D0(t, p);  // 计算曲线 t 参数处的点
		points.push_back(p);
	}

	// 判断是否为直线
	return IsLine(points);

}

double EdgeLength(const TopoDS_Edge& edge) {
	GProp_GProps props;
	BRepGProp::LinearProperties(edge, props);
	return props.Mass();  // Mass() 返回线段的长度
}

inline double AutoTreeEdgeDeviationRatio(const TopoDS_Edge& edge)
{
	if (IsEdgeLine(edge))
	{
		return 0.0;
	}

	try
	{
		BRepAdaptor_Curve adaptor(edge);
		const Standard_Real first = adaptor.FirstParameter();
		const Standard_Real last = adaptor.LastParameter();
		if (!std::isfinite(first) || !std::isfinite(last) ||
			fabs(last - first) <= Precision::PConfusion())
		{
			return std::numeric_limits<double>::infinity();
		}

		gp_Pnt start, end;
		adaptor.D0(first, start);
		adaptor.D0(last, end);
		gp_Vec chord(start, end);
		const double chordLength = chord.Magnitude();
		if (chordLength <= Precision::Confusion())
		{
			return std::numeric_limits<double>::infinity();
		}

		double maxDeviation = 0.0;
		const int sampleCount = 16;
		for (int i = 1; i < sampleCount; ++i)
		{
			const Standard_Real t = first + (last - first) * static_cast<double>(i) / sampleCount;
			gp_Pnt point;
			adaptor.D0(t, point);
			gp_Vec startToPoint(start, point);
			const double deviation = startToPoint.Crossed(chord).Magnitude() / chordLength;
			maxDeviation = std::max(maxDeviation, deviation);
		}

		return maxDeviation / chordLength;
	}
	catch (...)
	{
		return std::numeric_limits<double>::infinity();
	}
}

inline bool IsAutoTreeCandidateEdge(const TopoDS_Edge& edge)
{
	return AutoTreeEdgeDeviationRatio(edge) <= 0.05;
}

inline void SheetFlattenCore::BuildAutoSplitTree(const TopoDS_Shape& objShape)
{
	struct EdgeCandidate
	{
		TopoDS_Edge edge;
		int faceA = -1;
		int faceB = -1;
		double length = 0.0;
		double deviationRatio = 0.0;
		double anchorArea = 0.0;
		double faceAngle = 0.0;
	};

	vector<TopoDS_Face> faces;
	vector<double> faceAreas;
	map<TopoDS_Face, int> faceIndex;
	for (TopExp_Explorer faceExp(objShape, TopAbs_FACE); faceExp.More(); faceExp.Next())
	{
		const TopoDS_Face& face = TopoDS::Face(faceExp.Current());
		faceIndex[face] = static_cast<int>(faces.size());
		faces.emplace_back(face);
		GProp_GProps props;
		BRepGProp::SurfaceProperties(face, props);
		faceAreas.emplace_back(fabs(props.Mass()));
	}

	vector<EdgeCandidate> candidates;
	for (const auto& item : mapEdgeAdjFaces)
	{
		const TopoDS_Edge& edge = item.first;
		if (item.second.size() != 2)
		{
			continue;
		}
		if (m_setSplitEdges.find(edge) != m_setSplitEdges.end())
		{
			continue;
		}

		auto faceIt = item.second.begin();
		const TopoDS_Face faceA = *faceIt++;
		const TopoDS_Face faceB = *faceIt;
		auto idxA = faceIndex.find(faceA);
		auto idxB = faceIndex.find(faceB);
		if (idxA == faceIndex.end() || idxB == faceIndex.end())
		{
			continue;
		}

		const double length = EdgeLength(edge);
		if (!std::isfinite(length) || length <= Precision::Confusion())
		{
			m_setSplitEdges.insert(edge);
			continue;
		}
		const double deviationRatio = AutoTreeEdgeDeviationRatio(edge);
		if (deviationRatio > 0.05)
		{
			m_setSplitEdges.insert(edge);
			continue;
		}

		const double anchorArea = std::max(faceAreas[idxA->second], faceAreas[idxB->second]);
		const auto angleIt = mapFacesAngle.find(edge);
		const double faceAngle = angleIt == mapFacesAngle.end()
			? std::numeric_limits<double>::infinity()
			: angleIt->second;
		candidates.push_back({ edge, idxA->second, idxB->second, length, deviationRatio, anchorArea, faceAngle });
	}

	auto shortEdgePriority = [](const EdgeCandidate& edge)
		{
			const bool isStraight = edge.deviationRatio <= Precision::Confusion();
			const bool isPositiveBend = edge.faceAngle < M_PI;
			if (isStraight && isPositiveBend)
			{
				return 0;
			}
			if (isStraight)
			{
				return 1;
			}
			if (isPositiveBend)
			{
				return 2;
			}
			return 3;
		};

	std::stable_sort(candidates.begin(), candidates.end(),
		[&shortEdgePriority](const EdgeCandidate& a, const EdgeCandidate& b)
		{
			if (a.length <= 100.0 && b.length <= 100.0)
			{
				const int priorityA = shortEdgePriority(a);
				const int priorityB = shortEdgePriority(b);
				if (priorityA != priorityB)
				{
					return priorityA < priorityB;
				}
			}
			constexpr double lengthTieTolerance = 1e-2;
			if (fabs(a.length - b.length) > lengthTieTolerance)
			{
				return a.length > b.length;
			}
			if (fabs(a.deviationRatio - b.deviationRatio) > Precision::Confusion())
			{
				return a.deviationRatio < b.deviationRatio;
			}
			if (fabs(a.anchorArea - b.anchorArea) > Precision::Confusion())
			{
				return a.anchorArea > b.anchorArea;
			}
			const int minFaceA = std::min(a.faceA, a.faceB);
			const int minFaceB = std::min(b.faceA, b.faceB);
			if (minFaceA != minFaceB)
			{
				return minFaceA < minFaceB;
			}
			return std::max(a.faceA, a.faceB) < std::max(b.faceA, b.faceB);
		});

	vector<int> parent(faces.size());
	vector<int> rank(faces.size(), 0);
	std::iota(parent.begin(), parent.end(), 0);

	auto findRoot = [&parent](int node)
	{
		while (parent[node] != node)
		{
			parent[node] = parent[parent[node]];
			node = parent[node];
		}
		return node;
	};

	auto unite = [&parent, &rank, &findRoot](int a, int b)
	{
		int rootA = findRoot(a);
		int rootB = findRoot(b);
		if (rootA == rootB)
		{
			return false;
		}
		if (rank[rootA] < rank[rootB])
		{
			std::swap(rootA, rootB);
		}
		parent[rootB] = rootA;
		if (rank[rootA] == rank[rootB])
		{
			++rank[rootA];
		}
		return true;
	};

	for (const auto& candidate : candidates)
	{
		if (unite(candidate.faceA, candidate.faceB))
		{
			m_setTreeEdges.insert(candidate.edge);
		}
		else
		{
			m_setSplitEdges.insert(candidate.edge);
		}
	}
}

inline void SheetFlattenCore::BuildFlattenTreeNode(tree<FlattenFaceNode>::iterator it)
{
	vector<tree<FlattenFaceNode>::iterator> firstRound;
	vector<std::tuple<TopoDS_Face, double, TopoDS_Edge>> faceAreaPairs;

	for (TopExp_Explorer edgeExp(it.node()->get()->flattenFace.face, TopAbs_EDGE); edgeExp.More(); edgeExp.Next())
	{
		const TopoDS_Edge& objEdge = TopoDS::Edge(edgeExp.Current());
		const auto adjIt = mapEdgeAdjFaces.find(objEdge);
		if (adjIt == mapEdgeAdjFaces.end() || adjIt->second.size() <= 1)
		{
			continue;
		}

		// The flatten tree keeps the longest shared edges connected. Shared edges
		// outside that tree are cycle cuts and must be exported as split edges.
		if (m_setTreeEdges.find(objEdge) == m_setTreeEdges.end())
		{
			m_setSplitEdges.insert(objEdge);
			continue;
		}

		for (set<TopoDS_Face>::iterator faceIt = adjIt->second.begin(); faceIt != adjIt->second.end(); faceIt++)
		{
			// 一个边只包含两个相邻面所以，只需要判断是否是已展开的面即可，不许对比是不是与faceIt相同
			if (finishedFaces.find(*faceIt) != finishedFaces.end())
			{
				continue;
			}

			// 定义变量来存储属性
			GProp_GProps props;
			// 计算面的属性
			BRepGProp::SurfaceProperties(*faceIt, props);
			// 获取面的面积
			double faceArea = fabs(props.Mass());
			faceAreaPairs.emplace_back(*faceIt, faceArea, objEdge);
			finishedFaces.insert(*faceIt);
		}
	}
	// 按照面积降序排序
	std::sort(faceAreaPairs.begin(), faceAreaPairs.end(), [](const auto& a, const auto& b) {
		return std::get<1>(a) > std::get<1>(b); // 按面积排序
		});

	for (auto const& elem : faceAreaPairs)
	{
		const TopoDS_Face& face = std::get<0>(elem);
		const TopoDS_Edge& edge = std::get<2>(elem);
		FlattenFaceNode _node;
		_node.flattenFace.Init(face);
		_node.edge = edge;

		//_node.flattenFace.DumpNasEx("F:\\FaceInit_" + to_string(faceid) + ".nas", 0);
		_node.flattenFace.OneStepFlattenFace();
		string nasFile = m_sOutputDir + "FaceOnestep_" + to_string(faceid++) + ".nas";
		//_node.flattenFace.DumpNasEx(nasFile, 1);
		_node.id = ++refId;

		tree<FlattenFaceNode>::iterator child_it = it.node()->insert(_node);
		firstRound.push_back(child_it);
	}


	if (firstRound.size() < 1)
	{
		it.node()->get()->flattenFace.m_bIsLeafNode = true;
	}
	for (int i = 0; i < firstRound.size(); i++)
	{
		BuildFlattenTreeNode(firstRound[i]);
	}
}
//inline void SheetFlattenCore::Jigsaw(tree<FlattenFaceNode>* faceNode)
inline void SheetFlattenCore::Jigsaw(tree<FlattenFaceNode>::iterator fatherIt)
{

	faceid = 0;

	// 遍历子节点
	typename tree<FlattenFaceNode>::level_order_iterator lit = fatherIt.node()->level_order_begin();
	lit.node()->get()->flattenFace.Transform2ZPlane();
	//lit.node()->get()->flattenFace.DumpNasEx("F:\\Face2ZPlane_" + to_string(faceid) + ".nas", 2);
	//lit.node()->get()->flattenFace.DumpNasEx("E:\\FaceJigsaw_" + to_string(faceid++) + ".nas", 3);
	lit++;
	for (; lit != fatherIt.node()->level_order_end(); lit++)
	{
		FlattenFaceNode* fatherFlattenNode = lit.node()->parent()->get();
		fatherFlattenNode->ParseNode(lit.node()->get()->edge);
		lit.node()->get()->flattenFace.Transform2ZPlane(lit.node()->get()->edge, fatherFlattenNode->StartNode(), fatherFlattenNode->EndNode(), fatherFlattenNode->GetPlaneOrientation());
		//lit.node()->get()->flattenFace.DumpNasEx("F:\\Face2ZPlane_" + to_string(faceid) + ".nas", 2);

		lit.node()->get()->flattenFace.Jigsaw(fatherFlattenNode->StartNode2D(), fatherFlattenNode->EndNode2D());

		string nasFile = m_sOutputDir + "FaceJigsaw_" + to_string(faceid++) + ".nas";

		//lit.node()->get()->flattenFace.DumpNasEx(nasFile, 3);
	}
}

inline void SheetFlattenCore::Fitting(tree<FlattenFaceNode>::iterator it)
{
	TopoDS_Compound aCompound;
	FlattenFace flat;
	BRep_Builder aBuilder;
	aBuilder.MakeCompound(aCompound);

	for (typename tree<FlattenFaceNode>::level_order_iterator lit = it.node()->level_order_begin(); lit != it.node()->level_order_end(); lit++)
	{
		cout << "CreateOutline" << endl;

		// 修复：m_3D_2D_2Ds 与 m_VectorEdge_Face 必须下标严格对齐。
		// CreateOutline 内部对部分边执行 continue 跳过，跳过的边不会加入
		// m_3D_2D_2Ds。若用 flattenFace.edges 全量遍历填充 m_VectorEdge_Face，
		// 两容器长度不一致，process() 中用同一个 j 索引两者时会错位甚至越界。
		// 解决：记录调用前后 m_3D_2D_2Ds 的大小差，只为实际新增的条目填充 face。
		const size_t prevSize = m_3D_2D_2Ds.size();

		lit.node()->get()->flattenFace.CreateOutline(aCompound, m_flat, m_insertionOrder, m_3D_2D_2Ds);

		const TopoDS_Face& currentFace = lit.node()->get()->flattenFace.face;
		for (size_t k = prevSize; k < m_3D_2D_2Ds.size(); ++k)
		{
			m_VectorEdge_Face.emplace_back(make_tuple(std::get<0>(m_3D_2D_2Ds[k]), currentFace));
		}
	}

	//FlattenFace::BuildDocStd(aCompound);
}

inline bool SheetFlattenCore::isFacePlane(const TopoDS_Face& face)
{
	// 获取面的几何表示
	const Handle(Geom_Surface)& surface = BRep_Tool::Surface(face);
	// 使用GeomLib_IsPlanarSurface来判断是否是平面
	GeomLib_IsPlanarSurface ISPlanarSurface(surface);

	if (ISPlanarSurface.IsPlanar()) {
		// 如果是平面，则P是该平面的一点，N是法向量，Dist是原点距离平面的距离
		return true;
	}
	return false;
}
inline void SheetFlattenCore::DumpTree(tree<FlattenFaceNode>::iterator it)
{
	cout << "DumpTree id: " << it.node()->get()->id << endl;

	it.node()->get()->InitHash();
	cout << "edge: " << endl << it.node()->get()->edgeHash << endl;
	cout << "edge address: " << &(it.node()->get()->edge) << endl;
	cout << "face: " << endl << it.node()->get()->faceHash << endl;

	cout << "Face Edge: " << endl;

	for (int i = 0; i < it.node()->get()->faceEdgeHash.size(); i++)
	{
		cout << it.node()->get()->faceEdgeHash[i] << endl;
	}

	cout << endl;

}

inline void SheetFlattenCore::DumpTree(tree<FlattenFaceNode>::pre_order_iterator it)
{
	cout << "DumpTree id: " << it.node()->get()->id << endl;;

	it.node()->get()->InitHash();
	cout << "edge: " << endl << it.node()->get()->edgeHash << endl;
	cout << "edge address: " << &(it.node()->get()->edge) << endl;
	cout << "face: " << endl << it.node()->get()->faceHash << endl;

	cout << "Face Edge: " << endl;

	for (int i = 0; i < it.node()->get()->faceEdgeHash.size(); i++)
	{
		cout << it.node()->get()->faceEdgeHash[i] << endl;
	}

	cout << endl;
}

inline void SheetFlattenCore::DumpTree(tree<FlattenFaceNode>::level_order_iterator it)
{
	cout << "DumpTree id: " << it.node()->get()->id << endl;;

	it.node()->get()->InitHash();
	cout << "edge: " << endl << it.node()->get()->edgeHash << endl;
	cout << "edge address: " << &(it.node()->get()->edge) << endl;
	cout << "face: " << endl << it.node()->get()->faceHash << endl;

	cout << "Face Edge: " << endl;

	for (int i = 0; i < it.node()->get()->faceEdgeHash.size(); i++)
	{
		cout << it.node()->get()->faceEdgeHash[i] << endl;
	}

	cout << endl;
}



#endif
