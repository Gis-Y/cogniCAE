
/*******************************************************************************

�����ļ�˵����
1. RandomColorGenerator.h��
	����HSVɫ��ģʽ�����һ����ɫ�����������˵�һЩ���ʺ���ʾģ�͵���ɫ�����紿ɫ��
	���⣬���ɵ�������ɫ���Ҳ�ϴ󣬱�����ɫ��������

2. tcl_5.0.6
	���ṹ�Ŀ⣬���ڰ汾�Ƚ��ϣ�����DCiP����ʱ����һЩ����ʹ���
	һ���Ǽ̳�binary_function���ִ����������ֱ��ע�͵��
	һ����һЩallocate�ڴ�ľ��棬����ͨ�������ķ�ʽ����
	_SILENCE_CXX17_OLD_ALLOCATOR_MEMBERS_DEPRECATION_WARNING

һЩ����˵����
1. GetFaceMap����ȡhashcode��TopoDS_Face��ӳ��
2. GetJson����ȡ������ʾ���νṹ��Json����
3. CreateBrepById������id��ȡ��Face������Brep
4. CreateCenterById������id��ȡ��Face���������ĵ�

*******************************************************************************/

#ifndef BASEIO_H
#define BASEIO_H

#ifdef new
#undef new
#endif // new


#include <vector>
#include <map>
#include <string>
#include <iostream>
#include <fstream>
#include <random>
#include <set>
#include <unordered_set>
#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <assert.h>

#include <QDebug>
#include <QElapsedTimer>
#include <QString>

#include <BRepLProp_SLProps.hxx>
#include <NCollection_IndexedDataMap.hxx>
#include <NCollection_Map.hxx>
#include <TDF_ChildIterator.hxx>
#include <TDocStd_Document.hxx>
#include <TopExp.hxx>
#include <TopoDS.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <XCAFDoc_ColorTool.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <Quantity_Color.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <TopoDS_Shape.hxx>
#include <Quantity_NameOfColor.hxx>
#include <TDF_Tool.hxx>
#include <TDataStd_Integer.hxx>
#include <TopoDS_TShape.hxx>
#include <IMeshTools_Parameters.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <TColStd_HSequenceOfExtendedString.hxx>
#include <XCAFDoc_LayerTool.hxx>
#include <XCAFDoc_VisMaterialTool.hxx>
#include <XCAFPrs_IndexedDataMapOfShapeStyle.hxx>
#include <TopLoc_IndexedMapOfLocation.hxx>
#include <TNaming_NamedShape.hxx>
#include <TDataStd_Name.hxx>
#include <XCAFDoc_GraphNode.hxx>
#include <XCAFPrs_Style.hxx>
#include <XCAFPrs.hxx>
#include <NCollection_Sequence.hxx>
#include <Poly_Connect.hxx>
#include <Poly.hxx>
#include <TDocStd_Document.hxx>
#include <STEPCAFControl_Reader.hxx>
#include <GeomLib.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <ShapeAnalysis.hxx>
#include <ShapeFix_Wire.hxx>
#include <ShapeFix_Shape.hxx>
#include <BRepGProp_Face.hxx>
#include <BRepBndLib.hxx>
#include <Bnd_Box.hxx>
#include <gp_Pnt.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Edge.hxx>
#include <IGESCAFControl_Writer.hxx>
#include <TopTools_DataMapOfShapeShape.hxx>
#include <GProp_GProps.hxx>
#include <BRepGProp.hxx>
#include <BRepTools.hxx>
#include <TopExp_Explorer.hxx>
#include <Geom_Plane.hxx>//new add
#include <Bnd_OBB.hxx>//new add


#include "occ_compatible.h"
#include "tcl_5.0.6/tree.h"
#include "jsoncpp/json/json.h"
//#include"jsoncpp/jsoncpp.cpp"
#include "RandomColorGenerator.h"
#include "FaceProperty.h"
#include "TreeLabel.h"
#include "GeoAPIUtil.h"
#include "util/ScopeExit.h"


using namespace std;
using namespace tcl;
using namespace Json;

class CompareLess {
public:
	bool operator()(const TreeLabel& lhs, const TreeLabel& rhs) const {
		return lhs.id < rhs.id;
	}
};

typedef tree<TreeLabel, CompareLess> CTree;
//typedef tree<TreeLabel> CTree;


class BaseIO
{
public:
	BaseIO()
	{
		aMeshParams.Deflection = 0.02;		//For Fine Model: 0.02
		aMeshParams.Angle = 0.5;
		aMeshParams.Relative = Standard_True;
		aMeshParams.InParallel = Standard_True;
		//aMeshParams.MinSize = Precision::Confusion();
		aMeshParams.InternalVerticesMode = Standard_True;
		aMeshParams.ControlSurfaceDeflection = Standard_True;

		defaultCurveColor.SetValues(1.0, 1.0, 1.0, 1.0);
		defaultSurfColor.SetValues(static_cast<float>(0.64), static_cast<float>(0.64), static_cast<float>(1.0), static_cast<float>(1.0));

		sewFlag = false;	

		faceStartId = 1000000;
		componentStartId = 6000000;
		edgeStartId = 10000000;
	}
	~BaseIO() {}

	void Perform();

	void GetFaceMap(NCollection_IndexedDataMap<int, FaceProperty> &_faceMap);
	const NCollection_IndexedDataMap<int, FaceProperty>& GetFaceMapRef() const;
	bool GetFaceArea(const int &_id, double &area);
	bool CalculateBoundingCircleArea(const int& _id, double& area);
	
	void SetSewModel(const bool &flag);
	void CreateBrepById(const vector<int>& _hashCode, const string &filePath);
	void CreateCenterById(const int &_id, double &x, double &y, double &z);
	void GetNormalById(const int &_id, double &nx, double &ny, double &nz);
	bool CreateStpById(const int &_id, const string &filePath);
	inline void GetEdgeMap(map<int, TopoDS_Edge>& edges);
	inline void GetDocument(Handle(TDocStd_Document)& document);
	NCollection_IndexedDataMap<TopoDS_Face, vector<int>> getFaceEdgeMap();
	NCollection_IndexedDataMap<TopoDS_Shape, std::string> getShapeNameMap();
	NCollection_IndexedDataMap<TopoDS_Shape, std::string> getShapeNameMap1();
	NCollection_Map<TopoDS_Shape, TopTools_ShapeMapHasher> getShapes();

	string GetJson(bool faceFlag = true);
	CTree& GetTreeRef();
    //string GetJsonEx(bool faceFlag, vector<int>& faces, vector<int>& components, NCollection_DataMap<Standard_Integer, Standard_Integer>& faceID_ComponentIDMap);
	string jsonPath;

	//void GetFaceEdgeMap(NCollection_IndexedDataMap<int, NCollection_Vector<int>>& m) { m = faceEdgeMap; }//new add
protected:
	typedef NCollection_IndexedDataMap<TopoDS_Shape, CTree *, TopTools_ShapeMapHasher> IndexedDataMapOfShapeTreeNode;
	typedef NCollection_IndexedDataMap<TopoDS_Shape, CTree *, TopTools_ShapeMapHasher>::Iterator DataMapIteratorOfIndexedDataMapOfShapeTreeNode;
	typedef NCollection_IndexedDataMap<TopoDS_Face, FaceProperty, TopTools_ShapeMapHasher> IndexedDataMapOfFaceProperty;
	typedef NCollection_IndexedDataMap<TopoDS_Edge, int, TopTools_ShapeMapHasher> IndexedDataMapOfEdgeId;
	typedef NCollection_IndexedDataMap<TopoDS_Shape, int, TopTools_ShapeMapHasher> IndexedDataMapOfShapeId;
	typedef NCollection_IndexedDataMap<TopoDS_Shape, Quantity_ColorRGBA, TopTools_ShapeMapHasher> IndexedDataMapOfShapeColor;
	struct StepSolidInfo
	{
		string name;
		bool hasColor = false;
		Quantity_ColorRGBA color;
	};
	NCollection_IndexedDataMap<TopoDS_Face, vector<int>> faceEdgeMap;//new add
	NCollection_IndexedDataMap<TopoDS_Shape, std::string> shapeNameMap;//new add
	NCollection_IndexedDataMap<TopoDS_Shape, std::string> shapeNameMap1;

	int faceStartId;
	int componentStartId;
	int edgeStartId;
	int gFaceId;
	int gEdgeId;
	int gComponentId;

	bool sewFlag;	

	Handle(TDocStd_Document) doc;
	Handle(XCAFDoc_ShapeTool) ST;
	Handle(XCAFDoc_ColorTool) CT;

	IMeshTools_Parameters aMeshParams;
	Quantity_ColorRGBA defaultCurveColor;
	Quantity_ColorRGBA defaultSurfColor;
	CTree modelTree;

	RandomColorGenerator colorGen;

	map<Standard_Integer, set<Standard_Integer> > mapEdgeType;
	vector<unsigned char> edgeFaceUseCount;
	XCAFPrs_IndexedDataMapOfShapeStyle aSettings;
	IndexedDataMapOfFaceProperty faceFacepropertyMap;
	IndexedDataMapOfEdgeId edgeIdMap;
	IndexedDataMapOfShapeId shapeIdMap;
	IndexedDataMapOfShapeColor labelShapeColorMap;
	qint64 buildFaceDataTriangulationMs = 0;
	qint64 buildFaceDataColorMs = 0;
	qint64 buildFaceDataPointsMs = 0;
	qint64 buildFaceDataElementsMs = 0;
	qint64 buildFaceDataNormalsMs = 0;
	qint64 buildFaceDataEdgesMs = 0;
	qint64 buildFaceDataInsertNodeMs = 0;
	int buildFaceDataCalls = 0;
	int buildFaceDataFaces = 0;
	int buildFaceDataSkippedGeometry = 0;
	int buildFaceDataEdgeProps = 0;

	NCollection_IndexedDataMap<int, FaceProperty> idFacePropertyMap;
	NCollection_IndexedDataMap<int, TopoDS_Edge> idEdgeMap;
	NCollection_IndexedDataMap<int, TopoDS_Shape> idShapeMap;
	NCollection_Map<TopoDS_Shape, TopTools_ShapeMapHasher> parseComponentCodes;
	vector<string> stepSolidNames;
	vector<StepSolidInfo> stepSolidInfos;
	size_t stepSolidNameCursor = 0;
	map<string, vector<string>> stepSolidNamesByRepName;
	map<string, vector<StepSolidInfo>> stepSolidInfosByRepName;

	TopoDS_Shape SewModel(const TopoDS_Shape& objShape);
	void ClearStepSolidNames();
	void LoadStepSolidNames(const string& fileName);
	string NextStepSolidName(const TopoDS_Shape& fallbackShape);
	StepSolidInfo NextStepSolidInfo(const TopoDS_Shape& fallbackShape);
	StepSolidInfo MakeStepSolidInfo(int solidEntityId,
		const map<int, string>& solidNameByEntity,
		const map<int, Quantity_ColorRGBA>& solidColorByEntity);
	bool ReadStepColorRgb(const string& record, Quantity_ColorRGBA& color);
	bool ResolveStepEntityColor(int entityId,
		const map<int, vector<int>>& refsByEntity,
		const map<int, Quantity_ColorRGBA>& colorByEntity,
		Quantity_ColorRGBA& color);
	int StepHexValue(char ch);
	void AppendUtf8CodePoint(string& text, unsigned int codePoint);
	string DecodeStepString(const string& value);
	bool ReadStepQuotedString(const string& text, size_t& pos, string& value);
	vector<int> ExtractStepRefs(const string& text, size_t pos = 0);
	TCollection_ExtendedString GetLabelName(const TDF_Label &label);
	string GetLabelNameUtf8(const TDF_Label& label);
	bool IsAutoOccurrenceName(const string& name);
	bool IsGenericShapeName(const string& name);
	bool HasFaces(const TopoDS_Shape& shape);
	bool IsTreeSubshapeCandidate(const TDF_Label& label, const TopoDS_Shape& shape);
	bool HasStepSolidNamesForNode(const string& nodeName);
	bool AddSolidNameTreeNodes(const TopoDS_Shape& shape, const XCAFPrs_Style& style,
		XCAFPrs_IndexedDataMapOfShapeStyle& settings,
		IndexedDataMapOfShapeTreeNode& shapeTreeNodeMapping,
		CTree::iterator parentIter,
		int level);
	string GetPreferredNodeName(const TDF_Label& occurrenceLabel, const TDF_Label& referredLabel, const TopoDS_Shape& fallbackShape);
	void DefineDataId();
	void GetEdgeType(const TopoDS_Shape &objShape);
	TopoDS_Face FixFace(const TopoDS_Face& face);
	void fillStyleColors(XCAFPrs_Style& theStyle, const Handle(XCAFDoc_ColorTool)& theTool,	const TDF_Label& theLabel);
	void BindStylePreservingColor(XCAFPrs_IndexedDataMapOfShapeStyle& theSettings, const TopoDS_Shape& theShape, const XCAFPrs_Style& theStyle);
	int ColorPriorityForShape(const TopoDS_Shape& shape);
	bool TryGetDirectXcafColor(const TopoDS_Shape& shape, Quantity_ColorRGBA& color);
	bool TryGetXcafColor(const TopoDS_Shape& shape, Quantity_ColorRGBA& color);
	void MergeOfficialStyleColors(const TDF_Label& label, const TopLoc_Location& loc, XCAFPrs_IndexedDataMapOfShapeStyle& settings);
	Standard_Boolean getShapesOfSHUO(TopLoc_IndexedMapOfLocation& theaPrevLocMap, const Handle(XCAFDoc_ShapeTool)& theSTool, const TDF_Label& theSHUOlab, TopTools_SequenceOfShape& theSHUOShapeSeq);
	void CollectStyleSettings(const TDF_Label& theLabel, const TopLoc_Location& theLoc,	XCAFPrs_IndexedDataMapOfShapeStyle& theSettings,
		IndexedDataMapOfShapeTreeNode& aShapeTreeNodeMapping, CTree::iterator iter,	const Quantity_ColorRGBA& theLayerColor = Quantity_ColorRGBA(Quantity_NOC_WHITE), int level = 1);
	void BuildFaceData(const TopoDS_Shape& shape, const XCAFPrs_Style& style, CTree* treeNode);
	void Node2Json(CTree* node, Json::Value &jsonNode, bool faceFlag);
	bool compareJsonValue(const Json::Value& a, const Json::Value& b);
	void sortJsonArrays(Json::Value& node);
	void displayJsonTree(const Json::Value& node, int indent = 0);
	void sortFaceId(Json::Value& node);
	void SetStartId(const int &faceStartId, const int &componentStartId, const int &edgeStartId);
	void GetTree(CTree& Tree);
	string rgbToHex(int r, int g, int b);

	//template <typename T>
	//void coutRed(const T &str)
	//{
	//	HANDLE hConsole = GetStdHandle(STD_OUTPUT_HANDLE);
	//	SetConsoleTextAttribute(hConsole, FOREGROUND_RED); // ����������ɫΪ��ɫ
	//	std::cout << str << std::endl;
	//	SetConsoleTextAttribute(hConsole, FOREGROUND_RED | FOREGROUND_GREEN | FOREGROUND_BLUE); // ����ΪĬ����ɫ
	//}

#ifdef OCCTEST
public:
	void Render();
	void SetAISInteractiveContext(Handle(AIS_InteractiveContext) _myAISContext);
	Handle(AIS_InteractiveContext) myAISContext;
#endif
};


inline NCollection_IndexedDataMap<TopoDS_Face, vector<int>> BaseIO::getFaceEdgeMap()
{
	return faceEdgeMap;
}
inline NCollection_IndexedDataMap<TopoDS_Shape, std::string> BaseIO::getShapeNameMap()
{
	return shapeNameMap;
}
inline NCollection_IndexedDataMap<TopoDS_Shape, std::string> BaseIO::getShapeNameMap1()
{
	return shapeNameMap1;
}
inline NCollection_Map<TopoDS_Shape, TopTools_ShapeMapHasher> BaseIO::getShapes()
{
	return parseComponentCodes;
}
inline void BaseIO::SetStartId(const int &faceStartId, const int &componentStartId, const int &edgeStartId)
{
	this->faceStartId = faceStartId;
	this->componentStartId = componentStartId;
	this->edgeStartId = edgeStartId;
}
inline bool BaseIO::GetFaceArea(const int& _id, double& area)
{
	FaceProperty faceProp;
	if (idFacePropertyMap.FindFromKey(_id, faceProp))
	{
		if (faceProp.faceObj.IsNull())
			return false;

		GProp_GProps props;
		BRepGProp::SurfaceProperties(faceProp.faceObj, props);

		area = props.Mass();   // Mass = Area
		return true;
	}
	return false;
}
inline bool BaseIO::CalculateBoundingCircleArea(const int& _id, double& area)
{
	std::cout << "调用了CalculateBoundingCircleArea" << std::endl;
	FaceProperty faceProp;

	if (!idFacePropertyMap.FindFromKey(_id, faceProp))
	{
		return false;  // 找不到对应的面
	}

	if (faceProp.faceObj.IsNull())
	{
		return false;  // 面对象为空
	}

	// 获取面的几何曲面
	Handle(Geom_Surface) surface = BRep_Tool::Surface(faceProp.faceObj);

	if (surface.IsNull())
	{
		return false;  // 曲面为空
	}

	// 判断是否是平面
	if (surface->DynamicType() == STANDARD_TYPE(Geom_Plane))
	{
		// 平面：计算外接圆面积

		// 获取平面几何
		Handle(Geom_Plane) plane = Handle(Geom_Plane)::DownCast(surface);

		// 获取平面的UV边界
		Standard_Real umin, umax, vmin, vmax;
		BRepTools::UVBounds(faceProp.faceObj, umin, umax, vmin, vmax);

		// 计算平面的4个角点
		gp_Pnt p1 = plane->Value(umin, vmin);
		gp_Pnt p2 = plane->Value(umax, vmin);
		gp_Pnt p3 = plane->Value(umax, vmax);
		gp_Pnt p4 = plane->Value(umin, vmax);

		// 计算平面的中心点
		gp_Pnt center = plane->Value((umin + umax) / 2, (vmin + vmax) / 2);

		// 计算到4个角点的最大距离（外接圆半径）
		double maxDist = 0.0;
		double dist;

		dist = p1.Distance(center);
		if (dist > maxDist) maxDist = dist;

		dist = p2.Distance(center);
		if (dist > maxDist) maxDist = dist;

		dist = p3.Distance(center);
		if (dist > maxDist) maxDist = dist;

		dist = p4.Distance(center);
		if (dist > maxDist) maxDist = dist;

		// 计算外接圆面积
		area = M_PI * maxDist * maxDist;
		std::cout << "计算平面外接圆面积---" << "面积为：" << area << std::endl;
		return true;
	}
	else
	{
		// 曲面：计算外接球对应的圆面积
		
		Bnd_Box bbox;
		BRepBndLib::Add(faceProp.faceObj, bbox);

		if (bbox.IsVoid())
		{
			return false;
		}

		// 获取包围盒的最小和最大点
		double xmin, ymin, zmin, xmax, ymax, zmax;
		bbox.Get(xmin, ymin, zmin, xmax, ymax, zmax);

		// 计算包围盒对角线长度（外接球直径）
		double dx = xmax - xmin;
		double dy = ymax - ymin;
		double dz = zmax - zmin;
		double diameter = sqrt(dx * dx + dy * dy + dz * dz);

		// 外接球直径对应的圆面积
		double radius = diameter / 2.0;
		area = M_PI * radius * radius;

		std::cout << "计算曲面外接球面积---" << "面积为：" << area << std::endl;
		return true;
	}
}
inline void BaseIO::SetSewModel(const bool& flag)
{
	sewFlag = flag;
}

inline void BaseIO::Perform()
{
	QElapsedTimer totalTimer;
	totalTimer.start();
	auto totalLog = util::MakeScopeExit([&] {
		qInfo().noquote()
			<< QString("[ImportTiming] BaseIO::Perform detail total: %1 ms faces=%2 edges=%3")
			.arg(totalTimer.elapsed())
			.arg(idFacePropertyMap.Size())
			.arg(idEdgeMap.Size());
	});

	colorGen.ResetRef();
	stepSolidNameCursor = 0;

	// �������¸�ֵ�������л��������¶���ʱ��id������ۼ�
	gFaceId = faceStartId;
	gEdgeId = edgeStartId;
	gComponentId = componentStartId;

	ST = XCAFDoc_DocumentTool::ShapeTool(doc->Main());
	CT = XCAFDoc_DocumentTool::ColorTool(doc->Main());

	TDF_LabelSequence Labels;
	{
		QElapsedTimer timer;
		timer.start();
		auto log = util::MakeScopeExit([&] {
			qInfo().noquote()
				<< QString("[ImportTiming] BaseIO::Perform::GetFreeShapes: %1 ms freeShapes=%2")
				.arg(timer.elapsed())
				.arg(Labels.Length());
		});
		ST->GetFreeShapes(Labels);
	}
	modelTree.clear();
	idFacePropertyMap.Clear();
	idEdgeMap.Clear();
	idShapeMap.Clear();
	faceEdgeMap.Clear();
	shapeNameMap.Clear();
	shapeNameMap1.Clear();
	labelShapeColorMap.Clear();
	edgeFaceUseCount.clear();
	mapEdgeType.clear();
	parseComponentCodes.Clear();


	int faceCount = 0;
	{
		QElapsedTimer timer;
		timer.start();
		auto log = util::MakeScopeExit([&] {
			qInfo().noquote()
				<< QString("[ImportTiming] BaseIO::Perform::CountFaces: %1 ms faces=%2")
				.arg(timer.elapsed())
				.arg(faceCount);
		});

	//����ģ�Ͱ���face��Ŀ��ȷ��ģ�͵Ĵ�С
	for (int idx = 1; idx <= Labels.Length(); ++idx)
	{
		TDF_Label theLabel = Labels.ChangeValue(idx);
		TopoDS_Shape objShape;
		ST->GetShape(theLabel, objShape);

		// ����һ��TopExp_Explorer�������ڱ�����״�е���
		TopExp_Explorer explorer(objShape, TopAbs_FACE);
		// �����и��������Ա�����ʱ��
		while (explorer.More()) {
			// ���������1
			faceCount++;
			// �ƶ�����һ����
			explorer.Next();
		}
	}
	}

	//���ģ����Խ�С�����Բ��ýϸߵľ���
	if (faceCount < 50)
	{
		aMeshParams.Deflection = 0.005;
	}
	else if (faceCount < 100)
	{
		aMeshParams.Deflection = 0.01;
	}
	else if (faceCount < 200)
	{
		aMeshParams.Deflection = 0.02;
	}

	cout << "Total Face Count:" << faceCount << endl;
	{
		QElapsedTimer timer;
		timer.start();
		auto log = util::MakeScopeExit([&] {
			qInfo().noquote()
				<< QString("[ImportTiming] BaseIO::Perform::Mesh: %1 ms").arg(timer.elapsed());
		});

	// ��������
	for (int idx = 1; idx <= Labels.Length(); ++idx)
	{
		TDF_Label theLabel = Labels.ChangeValue(idx);
		TopoDS_Shape objShape;
		ST->GetShape(theLabel, objShape);

		if (objShape.IsNull())
		{
			continue;
		}

		if (sewFlag)
		{
			SewModel(objShape);
		}

		BRepTools::Clean(objShape);
		BRepMesh_IncrementalMesh(objShape, aMeshParams);
	}

	}

	{
		QElapsedTimer timer;
		timer.start();
		auto log = util::MakeScopeExit([&] {
			qInfo().noquote()
				<< QString("[ImportTiming] BaseIO::Perform::DefineDataId: %1 ms faces=%2 edges=%3")
				.arg(timer.elapsed())
				.arg(faceFacepropertyMap.Size())
				.arg(idEdgeMap.Size());
		});
		DefineDataId();
	}


	modelTree.get()->id = componentStartId;

	qint64 edgeTypeMs = 0;
	qint64 collectStyleMs = 0;
	qint64 mergeColorMs = 0;
	qint64 buildFaceDataMs = 0;
	buildFaceDataTriangulationMs = 0;
	buildFaceDataColorMs = 0;
	buildFaceDataPointsMs = 0;
	buildFaceDataElementsMs = 0;
	buildFaceDataNormalsMs = 0;
	buildFaceDataEdgesMs = 0;
	buildFaceDataInsertNodeMs = 0;
	buildFaceDataCalls = 0;
	buildFaceDataFaces = 0;
	buildFaceDataSkippedGeometry = 0;
	buildFaceDataEdgeProps = 0;
	{
		QElapsedTimer timer;
		timer.start();
		auto log = util::MakeScopeExit([&] {
			qInfo().noquote()
				<< QString("[ImportTiming] BaseIO::Perform::BuildModelTreeAndFaceData: %1 ms").arg(timer.elapsed());
		});


	// �������е�Free Label������Tree
	for (int idx = 1; idx <= Labels.Length(); ++idx)
	{
		TDF_Label theLabel = Labels.ChangeValue(idx);
		TopoDS_Shape objShape;
		ST->GetShape(theLabel, objShape);

		if (objShape.IsNull())
		{
			continue;
		}

		TreeLabel _treeLabel(theLabel, objShape, TreeShape, 1);
		_treeLabel.id = ++gComponentId;
		_treeLabel.Name = GetPreferredNodeName(theLabel, TDF_Label(), objShape);
		idShapeMap.Add(_treeLabel.id, objShape);
		shapeIdMap.Add(objShape, _treeLabel.id);
		CTree::iterator it = modelTree.insert(_treeLabel);

		TopLoc_Location aLoc;

		{
			QElapsedTimer timer;
			timer.start();
			GetEdgeType(objShape);
			edgeTypeMs += timer.elapsed();
		}

		IndexedDataMapOfShapeTreeNode aShapeTreeNodeMapping;
		{
			QElapsedTimer timer;
			timer.start();
			CollectStyleSettings(theLabel, aLoc, aSettings, aShapeTreeNodeMapping, it, Quantity_ColorRGBA(Quantity_NOC_WHITE), 1);
			collectStyleMs += timer.elapsed();
		}
		{
			QElapsedTimer timer;
			timer.start();
			MergeOfficialStyleColors(theLabel, aLoc, aSettings);
			mergeColorMs += timer.elapsed();
		}



		//for (Standard_Integer anIter = 1; anIter <= aSettings.Extent(); ++anIter)
		for (Standard_Integer anIter = aSettings.Extent(); anIter >= 1; --anIter)
		{
			QElapsedTimer timer;
			timer.start();
			BuildFaceData(aSettings.FindKey(anIter), aSettings.FindFromIndex(anIter), *(aShapeTreeNodeMapping.Seek(aSettings.FindKey(anIter))));
			buildFaceDataMs += timer.elapsed();
		}	

		aSettings.Clear();
		aShapeTreeNodeMapping.Clear();		
	}

	}

	qInfo().noquote()
		<< QString("[ImportTiming] BaseIO::Perform::GetEdgeType cumulative: %1 ms").arg(edgeTypeMs);
	qInfo().noquote()
		<< QString("[ImportTiming] BaseIO::Perform::CollectStyleSettings cumulative: %1 ms").arg(collectStyleMs);
	qInfo().noquote()
		<< QString("[ImportTiming] BaseIO::Perform::MergeOfficialStyleColors cumulative: %1 ms").arg(mergeColorMs);
	qInfo().noquote()
		<< QString("[ImportTiming] BaseIO::Perform::BuildFaceData cumulative: %1 ms").arg(buildFaceDataMs);
	qInfo().noquote()
		<< QString("[ImportTiming] BaseIO::BuildFaceData detail: calls=%1 faces=%2 skippedGeometry=%3 edgeProps=%4 tri=%5 ms color=%6 ms points=%7 ms elements=%8 ms normals=%9 ms edges=%10 ms insertNode=%11 ms")
		.arg(buildFaceDataCalls)
		.arg(buildFaceDataFaces)
		.arg(buildFaceDataSkippedGeometry)
		.arg(buildFaceDataEdgeProps)
		.arg(buildFaceDataTriangulationMs / 1000000.0, 0, 'f', 2)
		.arg(buildFaceDataColorMs / 1000000.0, 0, 'f', 2)
		.arg(buildFaceDataPointsMs / 1000000.0, 0, 'f', 2)
		.arg(buildFaceDataElementsMs / 1000000.0, 0, 'f', 2)
		.arg(buildFaceDataNormalsMs / 1000000.0, 0, 'f', 2)
		.arg(buildFaceDataEdgesMs / 1000000.0, 0, 'f', 2)
		.arg(buildFaceDataInsertNodeMs / 1000000.0, 0, 'f', 2);

	Labels.Clear();

	{
		QElapsedTimer timer;
		timer.start();
		auto log = util::MakeScopeExit([&] {
			qInfo().noquote()
				<< QString("[ImportTiming] BaseIO::Perform::FinalizeFaceMap: %1 ms faces=%2")
				.arg(timer.elapsed())
				.arg(idFacePropertyMap.Size());
		});
		for (Standard_Integer anIter = 1; anIter <= faceFacepropertyMap.Size(); ++anIter)
		{
			idFacePropertyMap.Add(faceFacepropertyMap.FindFromIndex(anIter).id, faceFacepropertyMap.FindFromIndex(anIter));
		}
	}

	faceFacepropertyMap.Clear();
}

inline void BaseIO::DefineDataId()
{
	TDF_LabelSequence Labels;
	ST->GetFreeShapes(Labels);

	for (int idx = 1; idx <= Labels.Length(); ++idx)
	{
		TDF_Label theLabel = Labels.ChangeValue(idx);
		TopoDS_Shape objShape;
		ST->GetShape(theLabel, objShape);

		// �����߻��ظ���������Ҫ�ж�һ�¼�ֵ�Ƿ��Ѿ������ˣ�����һ�������߻���������ͬ��id
		for (TopExp_Explorer edgeExp(objShape, TopAbs_EDGE); edgeExp.More(); edgeExp.Next())
		{
			const TopoDS_Edge& objEdge = TopoDS::Edge(edgeExp.Current());

			int edgeId;
			if (!edgeIdMap.FindFromKey(objEdge, edgeId))
			{
				idEdgeMap.Add(gEdgeId, objEdge);
				edgeIdMap.Add(objEdge, gEdgeId++);
			}
		}

		for (TopExp_Explorer faceExp(objShape, TopAbs_FACE); faceExp.More(); faceExp.Next())
		{
			const TopoDS_Face &objFace = TopoDS::Face(faceExp.Current());

			// ���������subshape������ɫ
			FaceProperty *pFaceProp = faceFacepropertyMap.ChangeSeek(objFace);
			if (pFaceProp != NULL)
			{
				continue;
			}

			FaceProperty faceProp;
			faceProp.faceObj = objFace;
			faceProp.id = gFaceId++;

			faceFacepropertyMap.Add(objFace, faceProp);

			//new add
			vector<int> edgeIds;
			for (TopExp_Explorer edgeExp(objFace, TopAbs_EDGE); edgeExp.More(); edgeExp.Next())
			{
				const TopoDS_Edge& objEdge = TopoDS::Edge(edgeExp.Current());

				int edgeId;
				if (edgeIdMap.FindFromKey(objEdge, edgeId)) { // 只查一次，如果找到，值会直接赋给 edgeId
					edgeIds.push_back(edgeId);
				}
			}
			if (edgeIds.size() != 0)
			{
				faceEdgeMap.Add(faceProp.faceObj, edgeIds);
			}
			else
			{
				std::cout << "empty" << std::endl;
			}
			
			//add end
		}
	}

	// �����������࣬face id��ComponentId�ظ�
	if (gComponentId < gFaceId)
	{
		componentStartId = gFaceId + 1;
		gComponentId = gFaceId + 1;
	}
}

inline void BaseIO::GetFaceMap(NCollection_IndexedDataMap<int, FaceProperty> &_faceMap)
{
	_faceMap = idFacePropertyMap;
}

inline const NCollection_IndexedDataMap<int, FaceProperty>& BaseIO::GetFaceMapRef() const
{
	return idFacePropertyMap;
}

inline void BaseIO::GetTree(CTree& Tree)
{
	Tree = modelTree;
}

inline CTree& BaseIO::GetTreeRef()
{
	return modelTree;
}

inline void BaseIO::sortFaceId(Json::Value& node)
{

	if (node.isArray()) {

		for (auto& element : node) {

			if (element["type"] == "Face")
			{
				gFaceId++;
				element["faceId"] = to_string(gFaceId);

				string tail;

				if (gFaceId < 10)
				{
					tail = "_0000" + to_string(gFaceId);
				}
				else if (gFaceId < 100)
				{
					tail = "_000" + to_string(gFaceId);
				}
				else if (gFaceId < 1000)
				{
					tail = "_00" + to_string(gFaceId);
				}
				else if (gFaceId < 10000)
				{
					tail = "_0" + to_string(gFaceId);
				}
				else
				{
					tail = "_" + to_string(gFaceId);
				}

				element["name"] = "Face" + tail;

			}
			else
			{
				element["faceId"] = "0";
			}
		}

		for (auto& element : node) {
			sortFaceId(element);
		}
	}
	else if (node.isObject()) {

		//if (node["name"] == "Model")
		//{
		//	node["faceId"] = "0";
		//}

		for (auto& key : node.getMemberNames()) {
			sortFaceId(node[key]);
		}
	}
}

inline string BaseIO::GetJson(bool faceFlag)
{
	Json::Value jsonNode;
	Node2Json(&modelTree, jsonNode, faceFlag);
	sortJsonArrays(jsonNode);

	gFaceId = 0;

	//sortFaceId(jsonNode);

	//displayJsonTree(jsonNode);

	Json::StreamWriterBuilder builder;
	builder["commentStyle"] = "None";	
	builder["emitUTF8"] = true; // ֱ����� UTF-8 �ַ�
	builder["indentation"] = "   ";
	//builder["indentation"] = ""; // ѹ����ʽ��û�л��кͲ���Ҫ�Ŀհ��ַ�
	// �������json��������
	if (!jsonPath.empty())
	{
		ofstream outfile(jsonPath.c_str());
		outfile << Json::writeString(builder, jsonNode) << endl;
		outfile.close();
	}
	return Json::writeString(builder, jsonNode);
}

// �ȽϺ��������ڱȽ�����Json::Value����Ԫ�أ���������Ƚϵ�����ֵ����Ԫ�أ���ɰ����޸ıȽ��߼���
inline bool BaseIO::compareJsonValue(const Json::Value& a, const Json::Value& b) {
	if (a.isObject() && b.isObject())
	{
		if (a["name"].isString() && b["name"].isString()) {
			std::string nameA = a["name"].asString();
			std::string nameB = b["name"].asString();
			return nameA < nameB;
		}
	}
	else
	{
		return a < b;
	}
	return false;
}
// �ݹ麯�������ڴ���JSON�ṹ�����е�����Ԫ������
inline void BaseIO::sortJsonArrays(Json::Value& node) {
	if (node.isArray()) {
		std::vector<Json::Value> arrayElements;
		for (auto& element : node) {
			arrayElements.push_back(element);
		}

		std::sort(arrayElements.begin(), arrayElements.end(), [this](const Json::Value& a, const Json::Value& b) {
			return this->compareJsonValue(a, b);
		});

		node.clear();
		for (const auto& element : arrayElements) {
			node.append(element);
		}

		// �ݹ鴦�������е�ÿ��Ԫ�أ����Ԫ���Ƕ���������飩
		for (auto& element : node) {
			sortJsonArrays(element);
		}
	}

	else if (node.isObject()) {
		for (auto& key : node.getMemberNames()) {
			sortJsonArrays(node[key]);
		}
	}
}


inline void BaseIO::displayJsonTree(const Json::Value& node, int indent) {
	if (node.isObject()) {
		bool hasName = false;
		for (const auto& key : node.getMemberNames()) {
			if (key == "name") {
				hasName = true;
			}
			displayJsonTree(node[key], indent + 1);
		}
		if (!hasName) {
			for (const auto& key : node.getMemberNames()) {
				displayJsonTree(node[key], indent + 1);
			}
		}
	}
	else if (node.isArray()) {
		for (const auto& element : node) {
			displayJsonTree(element, indent + 1);
		}
	}
}

inline void BaseIO::BuildFaceData(const TopoDS_Shape& shape, const XCAFPrs_Style& style, CTree* treeNode)
{
	++buildFaceDataCalls;
	if (!parseComponentCodes.Contains(shape))
	{
		return;
	}

	const int shapeColorPriority = ColorPriorityForShape(shape);
	const bool hasStyleSurfaceColor = style.IsSetColorSurf();
	Quantity_Color styleSurfaceColor;
	if (hasStyleSurfaceColor)
	{
		styleSurfaceColor = style.GetColorSurf();
	}
	Quantity_ColorRGBA shapeColor;
	const bool hasShapeColor = !hasStyleSurfaceColor && TryGetXcafColor(shape, shapeColor);

	// ��������Face
	for (TopExp_Explorer faceExp(shape, TopAbs_FACE); faceExp.More(); faceExp.Next())
	{
		++buildFaceDataFaces;
		TopoDS_Face &objFace = const_cast<TopoDS_Face &> (TopoDS::Face(faceExp.Current()));
		TopLoc_Location location;
		opencascade::handle<Poly_Triangulation> triFace;
		{
			QElapsedTimer timer;
			timer.start();
			triFace = BRep_Tool::Triangulation(objFace, location);
			buildFaceDataTriangulationMs += timer.nsecsElapsed();
		}

		if (triFace.IsNull())
		{
			continue;
			
		}		

		// ���������subshape������ɫ
		FaceProperty *pFaceProp = faceFacepropertyMap.ChangeSeek(objFace);

		assert(pFaceProp);

		pFaceProp->faceObj = objFace;
		{
			QElapsedTimer timer;
			timer.start();
			Quantity_ColorRGBA* labelColor = labelShapeColorMap.ChangeSeek(objFace);
			if (labelColor != NULL)
			{
				pFaceProp->SetColor(labelColor->GetRGB(), ColorPriorityForShape(objFace));
			}
			else if (hasStyleSurfaceColor)
			{
				pFaceProp->SetColor(styleSurfaceColor, shapeColorPriority);
			}
			else if (hasShapeColor)
			{
				pFaceProp->SetColor(shapeColor.GetRGB(), shapeColorPriority);
			}
			buildFaceDataColorMs += timer.nsecsElapsed();
		}
		const bool geometryAlreadyBuilt = !pFaceProp->points.empty() && !pFaceProp->elements.empty();
		if (geometryAlreadyBuilt)
		{
			++buildFaceDataSkippedGeometry;
		}
		else
		{
			//pFaceProp->BuildPoints(triFace->Nodes(), location);
			{
				QElapsedTimer timer;
				timer.start();
				pFaceProp->BuildPoints(POLY_TRIGULATION_NODES(triFace), location);
				buildFaceDataPointsMs += timer.nsecsElapsed();
			}
			{
				QElapsedTimer timer;
				timer.start();
				pFaceProp->BuildElements(POLY_TRIGULATION_TRIANGLES(triFace));
				buildFaceDataElementsMs += timer.nsecsElapsed();
			}
			{
				QElapsedTimer timer;
				timer.start();
				// MeshDB derives fast vertex normals from triangles when this stays empty.
				buildFaceDataNormalsMs += timer.nsecsElapsed();
			}

			pFaceProp->edgeProperties.reserve(pFaceProp->edgeProperties.size() + 8);
			QElapsedTimer edgeTimer;
			edgeTimer.start();
			for (TopExp_Explorer edgeExp(pFaceProp->faceObj, TopAbs_EDGE); edgeExp.More(); edgeExp.Next())
			{
				const TopoDS_Edge &objEdge = TopoDS::Edge(edgeExp.Current());
				opencascade::handle<Poly_PolygonOnTriangulation> triEdge = BRep_Tool::PolygonOnTriangulation(objEdge, triFace, location);

				if (triEdge.IsNull())
				{
					continue;
				}		

				Standard_Integer edgeId = edgeIdMap.FindFromKey(objEdge);
				EdgeType _edgeType;
				const unsigned char edgeUseCount = edgeId >= 0 && static_cast<size_t>(edgeId) < edgeFaceUseCount.size()
					? edgeFaceUseCount[edgeId]
					: 0;

				if (edgeUseCount <= 1)
				{
					_edgeType = FreeEdge;
				}
				else if (edgeUseCount == 2)
				{
					_edgeType = InnerEdge;
				}
				else
				{
					_edgeType = ShareEdge;
				}

				EdgeProperty _edgeProperty;
				_edgeProperty.edgeType = _edgeType;
				_edgeProperty.id = edgeId;

				const TColStd_Array1OfInteger& edgeNodes = triEdge->Nodes();
				_edgeProperty.edges.reserve(static_cast<size_t>(edgeNodes.Length()));
				for (Standard_Integer nodeIndex = edgeNodes.Lower(); nodeIndex <= edgeNodes.Upper(); ++nodeIndex)
				{
					_edgeProperty.edges.push_back(edgeNodes.Value(nodeIndex) - 1);
				}
				pFaceProp->edgeProperties.push_back(std::move(_edgeProperty));
				++buildFaceDataEdgeProps;
			}
			buildFaceDataEdgesMs += edgeTimer.nsecsElapsed();
		}

		// ��Face���뵽�ڵ�
		{
			QElapsedTimer timer;
			timer.start();
			TreeLabel _node(objFace, TreeFace);
			_node.id = pFaceProp->id;
			treeNode->insert(_node);
			buildFaceDataInsertNodeMs += timer.nsecsElapsed();
		}
	}
}

// ���������޸���������
inline TopoDS_Face BaseIO::FixFace(const TopoDS_Face& face)
{
	// ����ShapeFix_Shape�������޸���״
	ShapeFix_Shape fixer(face);

	if (fixer.Perform())
	{
		TopoDS_Face _face = TopoDS::Face(fixer.Shape());
		return _face;
	}
	else
	{
		return face;
	}
}

inline void BaseIO::GetEdgeType(const TopoDS_Shape &objShape)
{
	for (TopExp_Explorer faceExp(objShape, TopAbs_FACE); faceExp.More(); faceExp.Next())
	{
		const TopoDS_Face &objFace = TopoDS::Face(faceExp.Current());

		for (TopExp_Explorer edgeExp(objFace, TopAbs_EDGE); edgeExp.More(); edgeExp.Next())
		{
			const TopoDS_Edge &objEdge = TopoDS::Edge(edgeExp.Current());

			int edgeId = edgeIdMap.FindFromKey(objEdge);
			if (edgeId >= 0)
			{
				if (static_cast<size_t>(edgeId) >= edgeFaceUseCount.size())
				{
					edgeFaceUseCount.resize(static_cast<size_t>(edgeId) + 1, 0);
				}
				if (edgeFaceUseCount[edgeId] < 3)
				{
					++edgeFaceUseCount[edgeId];
				}
			}
		}
	}
}

inline TopoDS_Shape BaseIO::SewModel(const TopoDS_Shape& objShape)
{
	BRepBuilderAPI_Sewing aSewingTool;
	aSewingTool.Init(0.5);

	aSewingTool.Load(objShape);
	aSewingTool.Perform();
	TopoDS_Shape aShape = aSewingTool.SewedShape();
	if (aShape.IsNull())
		aShape = objShape;
	return aShape;
}

inline void BaseIO::ClearStepSolidNames()
{
	stepSolidNames.clear();
	stepSolidInfos.clear();
	stepSolidNameCursor = 0;
	stepSolidNamesByRepName.clear();
	stepSolidInfosByRepName.clear();
}

inline void BaseIO::LoadStepSolidNames(const string& fileName)
{
	ClearStepSolidNames();

	ifstream stepFile(fileName.c_str(), ios::in | ios::binary);
	if (!stepFile.is_open())
	{
		return;
	}

	stepFile.seekg(0, ios::end);
	const streamoff fileSize = stepFile.tellg();
	if (fileSize <= 0)
	{
		return;
	}

	stepFile.seekg(0, ios::beg);
	string fileText(static_cast<size_t>(fileSize), '\0');
	stepFile.read(&fileText[0], static_cast<streamsize>(fileSize));

	map<int, string> solidNameByEntity;
	map<int, string> repNameByEntity;
	map<int, vector<int>> advancedRepSolidsByEntity;
	map<int, vector<int>> refsByEntity;
	map<int, Quantity_ColorRGBA> colorByEntity;
	map<int, Quantity_ColorRGBA> solidColorByEntity;
	vector<int> solidOrder;
	vector<pair<int, int>> styledItemLinks;
	vector<pair<int, int>> repToAdvancedRepLinks;

	size_t pos = 0;
	while ((pos = fileText.find('#', pos)) != string::npos)
	{
		size_t idPos = pos + 1;
		if (idPos >= fileText.size() || !std::isdigit(static_cast<unsigned char>(fileText[idPos])))
		{
			++pos;
			continue;
		}

		int entityId = 0;
		while (idPos < fileText.size() && std::isdigit(static_cast<unsigned char>(fileText[idPos])))
		{
			entityId = entityId * 10 + (fileText[idPos] - '0');
			++idPos;
		}

		while (idPos < fileText.size() && std::isspace(static_cast<unsigned char>(fileText[idPos])))
		{
			++idPos;
		}

		if (idPos >= fileText.size() || fileText[idPos] != '=')
		{
			pos = idPos;
			continue;
		}

		const size_t recordStart = idPos + 1;
		const size_t recordEnd = fileText.find(';', recordStart);
		if (recordEnd == string::npos)
		{
			break;
		}

		const string record = fileText.substr(recordStart, recordEnd - recordStart);
		const vector<int> recordRefs = ExtractStepRefs(record);
		if (!recordRefs.empty())
		{
			refsByEntity[entityId] = recordRefs;
		}

		Quantity_ColorRGBA rgbColor;
		if (ReadStepColorRgb(record, rgbColor))
		{
			colorByEntity[entityId] = rgbColor;
		}

		if (record.rfind("MANIFOLD_SOLID_BREP", 0) == 0)
		{
			size_t readPos = 0;
			string solidName;
			if (ReadStepQuotedString(record, readPos, solidName)
				&& !solidName.empty()
				&& !IsAutoOccurrenceName(solidName)
				&& !IsGenericShapeName(solidName))
			{
				solidNameByEntity[entityId] = solidName;
				stepSolidNames.push_back(solidName);
				solidOrder.push_back(entityId);
			}
		}
		else if (record.rfind("STYLED_ITEM", 0) == 0 && recordRefs.size() >= 2)
		{
			const int styledTarget = recordRefs.back();
			for (size_t refIndex = 0; refIndex + 1 < recordRefs.size(); ++refIndex)
			{
				styledItemLinks.push_back(make_pair(recordRefs[refIndex], styledTarget));
			}
		}
		else if (record.rfind("SHAPE_REPRESENTATION(", 0) == 0)
		{
			size_t readPos = 0;
			string repName;
			if (ReadStepQuotedString(record, readPos, repName) && !repName.empty())
			{
				repNameByEntity[entityId] = repName;
			}
		}
		else if (record.rfind("ADVANCED_BREP_SHAPE_REPRESENTATION", 0) == 0)
		{
			size_t readPos = 0;
			string unusedName;
			if (ReadStepQuotedString(record, readPos, unusedName))
			{
				const size_t listStart = record.find('(', readPos);
				const size_t listEnd = listStart == string::npos ? string::npos : record.find(')', listStart + 1);
				if (listStart != string::npos && listEnd != string::npos)
				{
					advancedRepSolidsByEntity[entityId] = ExtractStepRefs(record, listStart);
				}
			}
		}
		else if (record.rfind("SHAPE_REPRESENTATION_RELATIONSHIP", 0) == 0)
		{
			const vector<int> refs = ExtractStepRefs(record);
			if (refs.size() >= 2)
			{
				repToAdvancedRepLinks.push_back(make_pair(refs[0], refs[1]));
			}
		}

		pos = recordEnd + 1;
	}

	for (const pair<int, int>& styledItem : styledItemLinks)
	{
		if (solidNameByEntity.find(styledItem.second) == solidNameByEntity.end())
		{
			continue;
		}

		Quantity_ColorRGBA solidColor;
		if (ResolveStepEntityColor(styledItem.first, refsByEntity, colorByEntity, solidColor))
		{
			solidColorByEntity[styledItem.second] = solidColor;
		}
	}

	for (int solidEntityId : solidOrder)
	{
		stepSolidInfos.push_back(MakeStepSolidInfo(solidEntityId, solidNameByEntity, solidColorByEntity));
	}

	for (const pair<int, int>& link : repToAdvancedRepLinks)
	{
		map<int, string>::const_iterator repNameIt = repNameByEntity.find(link.first);
		map<int, vector<int>>::const_iterator solidIdsIt = advancedRepSolidsByEntity.find(link.second);
		if (repNameIt == repNameByEntity.end() || solidIdsIt == advancedRepSolidsByEntity.end())
		{
			continue;
		}

		vector<string>& repSolidNames = stepSolidNamesByRepName[repNameIt->second];
		vector<StepSolidInfo>& repSolidInfos = stepSolidInfosByRepName[repNameIt->second];
		for (int solidEntityId : solidIdsIt->second)
		{
			map<int, string>::const_iterator solidNameIt = solidNameByEntity.find(solidEntityId);
			if (solidNameIt != solidNameByEntity.end()
				&& !solidNameIt->second.empty()
				&& !IsAutoOccurrenceName(solidNameIt->second)
				&& !IsGenericShapeName(solidNameIt->second))
			{
				repSolidNames.push_back(solidNameIt->second);
				repSolidInfos.push_back(MakeStepSolidInfo(solidEntityId, solidNameByEntity, solidColorByEntity));
			}
		}
	}

	stepSolidNameCursor = 0;
}

inline BaseIO::StepSolidInfo BaseIO::MakeStepSolidInfo(int solidEntityId,
	const map<int, string>& solidNameByEntity,
	const map<int, Quantity_ColorRGBA>& solidColorByEntity)
{
	StepSolidInfo info;
	map<int, string>::const_iterator nameIt = solidNameByEntity.find(solidEntityId);
	if (nameIt != solidNameByEntity.end())
	{
		info.name = nameIt->second;
	}

	map<int, Quantity_ColorRGBA>::const_iterator colorIt = solidColorByEntity.find(solidEntityId);
	if (colorIt != solidColorByEntity.end())
	{
		info.hasColor = true;
		info.color = colorIt->second;
	}

	return info;
}

inline bool BaseIO::ReadStepColorRgb(const string& record, Quantity_ColorRGBA& color)
{
	if (record.rfind("COLOUR_RGB", 0) != 0)
	{
		return false;
	}

	size_t pos = 0;
	string unusedName;
	if (!ReadStepQuotedString(record, pos, unusedName))
	{
		return false;
	}

	double values[3] = { 0.0, 0.0, 0.0 };
	for (int i = 0; i < 3; ++i)
	{
		const size_t valuePos = record.find_first_of("+-0123456789.", pos);
		if (valuePos == string::npos)
		{
			return false;
		}

		char* endPtr = NULL;
		values[i] = std::strtod(record.c_str() + valuePos, &endPtr);
		if (endPtr == record.c_str() + valuePos)
		{
			return false;
		}
		pos = static_cast<size_t>(endPtr - record.c_str());
	}

	color.SetValues(static_cast<float>(values[0]),
		static_cast<float>(values[1]),
		static_cast<float>(values[2]),
		1.0f);
	return true;
}

inline bool BaseIO::ResolveStepEntityColor(int entityId,
	const map<int, vector<int>>& refsByEntity,
	const map<int, Quantity_ColorRGBA>& colorByEntity,
	Quantity_ColorRGBA& color)
{
	vector<int> stack;
	set<int> visited;
	stack.push_back(entityId);

	while (!stack.empty())
	{
		const int current = stack.back();
		stack.pop_back();

		if (visited.find(current) != visited.end())
		{
			continue;
		}
		visited.insert(current);

		map<int, Quantity_ColorRGBA>::const_iterator colorIt = colorByEntity.find(current);
		if (colorIt != colorByEntity.end())
		{
			color = colorIt->second;
			return true;
		}

		map<int, vector<int>>::const_iterator refsIt = refsByEntity.find(current);
		if (refsIt == refsByEntity.end())
		{
			continue;
		}

		for (int ref : refsIt->second)
		{
			if (visited.find(ref) == visited.end())
			{
				stack.push_back(ref);
			}
		}
	}

	return false;
}

inline BaseIO::StepSolidInfo BaseIO::NextStepSolidInfo(const TopoDS_Shape& fallbackShape)
{
	while (stepSolidNameCursor < stepSolidInfos.size())
	{
		const StepSolidInfo info = stepSolidInfos[stepSolidNameCursor++];
		if (!IsAutoOccurrenceName(info.name) && !IsGenericShapeName(info.name))
		{
			return info;
		}
	}

	StepSolidInfo fallback;
	return fallback;
}

inline string BaseIO::NextStepSolidName(const TopoDS_Shape& fallbackShape)
{
	return NextStepSolidInfo(fallbackShape).name;
}

inline int BaseIO::StepHexValue(char ch)
{
	if (ch >= '0' && ch <= '9')
	{
		return ch - '0';
	}
	if (ch >= 'A' && ch <= 'F')
	{
		return ch - 'A' + 10;
	}
	if (ch >= 'a' && ch <= 'f')
	{
		return ch - 'a' + 10;
	}
	return -1;
}

inline void BaseIO::AppendUtf8CodePoint(string& text, unsigned int codePoint)
{
	if (codePoint <= 0x7F)
	{
		text.push_back(static_cast<char>(codePoint));
	}
	else if (codePoint <= 0x7FF)
	{
		text.push_back(static_cast<char>(0xC0 | ((codePoint >> 6) & 0x1F)));
		text.push_back(static_cast<char>(0x80 | (codePoint & 0x3F)));
	}
	else if (codePoint <= 0xFFFF)
	{
		text.push_back(static_cast<char>(0xE0 | ((codePoint >> 12) & 0x0F)));
		text.push_back(static_cast<char>(0x80 | ((codePoint >> 6) & 0x3F)));
		text.push_back(static_cast<char>(0x80 | (codePoint & 0x3F)));
	}
	else
	{
		text.push_back(static_cast<char>(0xF0 | ((codePoint >> 18) & 0x07)));
		text.push_back(static_cast<char>(0x80 | ((codePoint >> 12) & 0x3F)));
		text.push_back(static_cast<char>(0x80 | ((codePoint >> 6) & 0x3F)));
		text.push_back(static_cast<char>(0x80 | (codePoint & 0x3F)));
	}
}

inline string BaseIO::DecodeStepString(const string& value)
{
	string decoded;
	for (size_t pos = 0; pos < value.size(); ++pos)
	{
		if (value.compare(pos, 4, "\\X2\\") == 0 || value.compare(pos, 4, "\\X4\\") == 0)
		{
			const bool isX4 = value[pos + 2] == '4';
			const size_t digitsPerCodePoint = isX4 ? 8 : 4;
			pos += 4;
			while (pos + digitsPerCodePoint <= value.size() && value.compare(pos, 4, "\\X0\\") != 0)
			{
				unsigned int codePoint = 0;
				bool validCodePoint = true;
				for (size_t hexIndex = 0; hexIndex < digitsPerCodePoint; ++hexIndex)
				{
					const int hexValue = StepHexValue(value[pos + hexIndex]);
					if (hexValue < 0)
					{
						validCodePoint = false;
						break;
					}
					codePoint = (codePoint << 4) | static_cast<unsigned int>(hexValue);
				}

				if (!validCodePoint)
				{
					break;
				}

				AppendUtf8CodePoint(decoded, codePoint);
				pos += digitsPerCodePoint;
			}

			if (pos < value.size() && value.compare(pos, 4, "\\X0\\") == 0)
			{
				pos += 3;
			}
			continue;
		}

		decoded.push_back(value[pos]);
	}

	return decoded;
}

inline bool BaseIO::ReadStepQuotedString(const string& text, size_t& pos, string& value)
{
	const size_t quotePos = text.find('\'', pos);
	if (quotePos == string::npos)
	{
		return false;
	}

	string rawValue;
	pos = quotePos + 1;
	while (pos < text.size())
	{
		const char ch = text[pos];
		if (ch == '\'')
		{
			if (pos + 1 < text.size() && text[pos + 1] == '\'')
			{
				rawValue.push_back('\'');
				pos += 2;
				continue;
			}

			++pos;
			value = DecodeStepString(rawValue);
			return true;
		}

		rawValue.push_back(ch);
		++pos;
	}

	return false;
}

inline vector<int> BaseIO::ExtractStepRefs(const string& text, size_t pos)
{
	vector<int> refs;
	while ((pos = text.find('#', pos)) != string::npos)
	{
		++pos;
		int refId = 0;
		bool hasDigits = false;
		while (pos < text.size() && std::isdigit(static_cast<unsigned char>(text[pos])))
		{
			refId = refId * 10 + (text[pos] - '0');
			hasDigits = true;
			++pos;
		}

		if (hasDigits)
		{
			refs.push_back(refId);
		}
	}

	return refs;
}

inline TCollection_ExtendedString BaseIO::GetLabelName(const TDF_Label &label)
{
	if (label.IsNull())
	{
		return "The Label is Null.";
	}

	Handle(TDataStd_Name) anAttribute;

	TCollection_ExtendedString str;

	if (label.FindAttribute(TDataStd_Name::GetID(), anAttribute))
	{
		str = anAttribute->Get();
	}

	return str;
}

inline string BaseIO::GetLabelNameUtf8(const TDF_Label& label)
{
	if (label.IsNull())
	{
		return {};
	}

	Handle(TDataStd_Name) anAttribute;
	if (!label.FindAttribute(TDataStd_Name::GetID(), anAttribute))
	{
		return {};
	}

	TCollection_ExtendedString str = anAttribute->Get();
	if (str == "")
	{
		return {};
	}

	vector<char> ch(str.LengthOfCString() + 1);
	char* utf8 = ch.data();
	str.ToUTF8CString(utf8);
	return string(ch.data());
}

inline bool BaseIO::IsAutoOccurrenceName(const string& name)
{
	if (name.empty())
	{
		return true;
	}

	if (name.rfind("=>[", 0) == 0 || name.rfind("[", 0) == 0)
	{
		return true;
	}

	return false;
}

inline bool BaseIO::IsGenericShapeName(const string& name)
{
	return name == "Shape"
		|| name == "Compound"
		|| name == "CSolid"
		|| name == "Solid"
		|| name == "Shell"
		|| name == "Face"
		|| name == "Wire"
		|| name == "Edge"
		|| name == "Vertex";
}

inline bool BaseIO::HasFaces(const TopoDS_Shape& shape)
{
	for (TopExp_Explorer faceExp(shape, TopAbs_FACE); faceExp.More(); faceExp.Next())
	{
		return true;
	}
	return false;
}

inline bool BaseIO::IsTreeSubshapeCandidate(const TDF_Label& label, const TopoDS_Shape& shape)
{
	if (label.IsNull() || shape.IsNull())
	{
		return false;
	}

	const TopAbs_ShapeEnum shapeType = shape.ShapeType();
	if (shapeType != TopAbs_COMPOUND
		&& shapeType != TopAbs_COMPSOLID
		&& shapeType != TopAbs_SOLID
		&& shapeType != TopAbs_SHELL)
	{
		return false;
	}

	const string name = GetPreferredNodeName(label, TDF_Label(), shape);
	if (IsAutoOccurrenceName(name) || IsGenericShapeName(name))
	{
		return false;
	}

	return HasFaces(shape);
}

inline bool BaseIO::HasStepSolidNamesForNode(const string& nodeName)
{
	map<string, vector<StepSolidInfo>>::const_iterator repInfoIt = stepSolidInfosByRepName.find(nodeName);
	if (repInfoIt != stepSolidInfosByRepName.end())
	{
		return !repInfoIt->second.empty();
	}

	return stepSolidInfosByRepName.empty() && !stepSolidInfos.empty();
}

inline bool BaseIO::AddSolidNameTreeNodes(const TopoDS_Shape& shape,
	const XCAFPrs_Style& style,
	XCAFPrs_IndexedDataMapOfShapeStyle& settings,
	IndexedDataMapOfShapeTreeNode& shapeTreeNodeMapping,
	CTree::iterator parentIter,
	int level)
{
	const string repName = parentIter->Name;
	map<string, vector<StepSolidInfo>>::const_iterator repIt = stepSolidInfosByRepName.find(repName);
	const vector<StepSolidInfo>* repSolidInfos = repIt == stepSolidInfosByRepName.end() ? NULL : &repIt->second;
	if (repSolidInfos != NULL && repSolidInfos->empty())
	{
		return false;
	}
	if (repSolidInfos == NULL && stepSolidNameCursor >= stepSolidInfos.size())
	{
		return false;
	}

	bool added = false;
	size_t repSolidInfoCursor = 0;
	for (TopExp_Explorer solidExp(shape, TopAbs_SOLID); solidExp.More(); solidExp.Next())
	{
		TopoDS_Shape solidShape = solidExp.Current();
		if (solidShape.IsNull() || !HasFaces(solidShape))
		{
			continue;
		}

		string solidName;
		StepSolidInfo solidInfo;
		if (repSolidInfos != NULL)
		{
			while (repSolidInfoCursor < repSolidInfos->size())
			{
				solidInfo = (*repSolidInfos)[repSolidInfoCursor++];
				solidName = solidInfo.name;
				if (!IsAutoOccurrenceName(solidName) && !IsGenericShapeName(solidName))
				{
					break;
				}
				solidName.clear();
				solidInfo = StepSolidInfo();
			}
			if (solidName.empty())
			{
				solidInfo = StepSolidInfo();
			}
		}
		else
		{
			solidInfo = NextStepSolidInfo(solidShape);
			solidName = solidInfo.name;
		}

		if (IsAutoOccurrenceName(solidName) || IsGenericShapeName(solidName))
		{
			solidName.clear();
		}

		XCAFPrs_Style solidStyle = style;
		if (solidInfo.hasColor)
		{
			solidStyle.SetColorSurf(solidInfo.color);
		}
		else
		{
			Quantity_ColorRGBA solidColor;
			if (TryGetXcafColor(solidShape, solidColor))
			{
				solidStyle.SetColorSurf(solidColor);
			}
		}
		BindStylePreservingColor(settings, solidShape, solidStyle);

		if (solidName.empty())
		{
			CTree** treeNode = shapeTreeNodeMapping.ChangeSeek(solidShape);
			if (treeNode == NULL)
			{
				shapeTreeNodeMapping.Add(solidShape, parentIter.node());
			}
			else
			{
				*treeNode = parentIter.node();
			}

			if (!parseComponentCodes.Contains(solidShape))
			{
				parseComponentCodes.Add(solidShape);
			}

			added = true;
			continue;
		}

		TreeLabel treeLabel(solidShape, TreeShape, level + 1);
		treeLabel.id = ++gComponentId;
		treeLabel.Name = solidName;
		CTree::iterator solidIter = parentIter.node()->insert(treeLabel);

		int existingId = 0;
		if (!shapeIdMap.FindFromKey(solidShape, existingId))
		{
			shapeIdMap.Add(solidShape, treeLabel.id);
		}
		idShapeMap.Add(treeLabel.id, solidShape);

		CTree** treeNode = shapeTreeNodeMapping.ChangeSeek(solidShape);
		if (treeNode == NULL)
		{
			shapeTreeNodeMapping.Add(solidShape, solidIter.node());
		}
		else
		{
			*treeNode = solidIter.node();
		}

		if (!parseComponentCodes.Contains(solidShape))
		{
			parseComponentCodes.Add(solidShape);
		}

		added = true;
	}

	return added;
}

inline string BaseIO::GetPreferredNodeName(const TDF_Label& occurrenceLabel,
	const TDF_Label& referredLabel,
	const TopoDS_Shape& fallbackShape)
{
	const string occurrenceName = GetLabelNameUtf8(occurrenceLabel);
	const string referredName = GetLabelNameUtf8(referredLabel);

	if (!occurrenceName.empty() && !IsAutoOccurrenceName(occurrenceName))
	{
		return occurrenceName;
	}
	if (!referredName.empty() && !IsAutoOccurrenceName(referredName))
	{
		return referredName;
	}

	return TreeLabel(fallbackShape, TreeShape).Name;
}

inline void BaseIO::fillStyleColors(XCAFPrs_Style& theStyle, const Handle(XCAFDoc_ColorTool)& theTool, const TDF_Label& theLabel)
{
	Quantity_ColorRGBA aColor;
	Quantity_ColorRGBA aGenColor;
	const Standard_Boolean hasGenColor = theTool->GetColor(theLabel, XCAFDoc_ColorGen, aGenColor);

	if (theTool->GetColor(theLabel, XCAFDoc_ColorSurf, aColor))
	{
		theStyle.SetColorSurf(aColor);
	}
	else if (hasGenColor)
	{
		theStyle.SetColorSurf(aGenColor);
	}

	if (theTool->GetColor(theLabel, XCAFDoc_ColorCurv, aColor))
	{
		theStyle.SetColorCurv(aColor.GetRGB());
	}
	else if (hasGenColor)
	{
		theStyle.SetColorCurv(aGenColor.GetRGB());
	}
}

inline void BaseIO::BindStylePreservingColor(XCAFPrs_IndexedDataMapOfShapeStyle& theSettings,
	const TopoDS_Shape& theShape,
	const XCAFPrs_Style& theStyle)
{
	XCAFPrs_Style* aMapStyle = theSettings.ChangeSeek(theShape);
	if (aMapStyle == NULL)
	{
		theSettings.Add(theShape, theStyle);
		return;
	}

	XCAFPrs_Style aMergedStyle = theStyle;
	if (!aMergedStyle.IsSetColorSurf() && aMapStyle->IsSetColorSurf())
	{
		aMergedStyle.SetColorSurf(aMapStyle->GetColorSurfRGBA());
	}
	if (!aMergedStyle.IsSetColorCurv() && aMapStyle->IsSetColorCurv())
	{
		aMergedStyle.SetColorCurv(aMapStyle->GetColorCurv());
	}
	*aMapStyle = aMergedStyle;
}

inline int BaseIO::ColorPriorityForShape(const TopoDS_Shape& shape)
{
	if (shape.IsNull())
	{
		return 0;
	}

	switch (shape.ShapeType())
	{
	case TopAbs_FACE:
		return 400;
	case TopAbs_SHELL:
	case TopAbs_SOLID:
		return 300;
	case TopAbs_COMPSOLID:
		return 250;
	case TopAbs_COMPOUND:
		return 200;
	default:
		return 100;
	}
}

inline bool BaseIO::TryGetDirectXcafColor(const TopoDS_Shape& shape, Quantity_ColorRGBA& color)
{
	if (shape.IsNull() || CT.IsNull())
	{
		return false;
	}

	return CT->GetColor(shape, XCAFDoc_ColorSurf, color)
		|| CT->GetColor(shape, XCAFDoc_ColorGen, color);
}

inline bool BaseIO::TryGetXcafColor(const TopoDS_Shape& shape, Quantity_ColorRGBA& color)
{
	if (shape.IsNull() || CT.IsNull())
	{
		return false;
	}

	if (CT->GetColor(shape, XCAFDoc_ColorSurf, color)
		|| CT->GetColor(shape, XCAFDoc_ColorGen, color)
		|| CT->GetInstanceColor(shape, XCAFDoc_ColorSurf, color)
		|| CT->GetInstanceColor(shape, XCAFDoc_ColorGen, color))
	{
		return true;
	}

	TDF_Label label;
	if (!ST.IsNull()
		&& ST->Search(shape, label, Standard_True, Standard_True, Standard_True)
		&& !label.IsNull())
	{
		return CT->GetColor(label, XCAFDoc_ColorSurf, color)
			|| CT->GetColor(label, XCAFDoc_ColorGen, color);
	}

	return false;
}

inline void BaseIO::MergeOfficialStyleColors(const TDF_Label& label,
	const TopLoc_Location& loc,
	XCAFPrs_IndexedDataMapOfShapeStyle& settings)
{
	XCAFPrs_IndexedDataMapOfShapeStyle officialSettings;
	XCAFPrs::CollectStyleSettings(label, loc, officialSettings, Quantity_ColorRGBA(Quantity_NOC_WHITE));

	for (Standard_Integer i = 1; i <= settings.Extent(); ++i)
	{
		const TopoDS_Shape& shape = settings.FindKey(i);
		XCAFPrs_Style* style = settings.ChangeSeek(shape);
		XCAFPrs_Style* officialStyle = officialSettings.ChangeSeek(shape);
		if (style == NULL || officialStyle == NULL)
		{
			continue;
		}
		if (!style->IsSetColorSurf() && officialStyle->IsSetColorSurf())
		{
			style->SetColorSurf(officialStyle->GetColorSurfRGBA());
		}
		if (!style->IsSetColorCurv() && officialStyle->IsSetColorCurv())
		{
			style->SetColorCurv(officialStyle->GetColorCurv());
		}
	}

	for (Standard_Integer i = 1; i <= officialSettings.Extent(); ++i)
	{
		const TopoDS_Shape& shape = officialSettings.FindKey(i);
		if (shape.ShapeType() != TopAbs_FACE)
		{
			continue;
		}

		XCAFPrs_Style* officialStyle = officialSettings.ChangeSeek(shape);
		if (officialStyle == NULL || !officialStyle->IsSetColorSurf())
		{
			continue;
		}

		Quantity_ColorRGBA* cachedColor = labelShapeColorMap.ChangeSeek(shape);
		if (cachedColor == NULL)
		{
			labelShapeColorMap.Add(shape, officialStyle->GetColorSurfRGBA());
		}
		else
		{
			*cachedColor = officialStyle->GetColorSurfRGBA();
		}
	}
}

inline Standard_Boolean BaseIO::getShapesOfSHUO(TopLoc_IndexedMapOfLocation& theaPrevLocMap,
	const Handle(XCAFDoc_ShapeTool)& theSTool,
	const TDF_Label& theSHUOlab,
	TopTools_SequenceOfShape& theSHUOShapeSeq)
{
	Handle(XCAFDoc_GraphNode) SHUO;
	TDF_LabelSequence aLabSeq;
	theSTool->GetSHUONextUsage(theSHUOlab, aLabSeq);
	if (aLabSeq.Length() >= 1)
		for (Standard_Integer i = 1; i <= aLabSeq.Length(); i++) {
			TDF_Label aSubCompL = aLabSeq.Value(i);
			TopLoc_Location compLoc = XCAFDoc_ShapeTool::GetLocation(aSubCompL.Father());
			// create new map of laocation (to not merge locations from different shapes)
			TopLoc_IndexedMapOfLocation aNewPrevLocMap;
			for (Standard_Integer m = 1; m <= theaPrevLocMap.Extent(); m++)
				aNewPrevLocMap.Add(theaPrevLocMap.FindKey(m));
			aNewPrevLocMap.Add(compLoc);
			// got for the new sublocations and corresponding shape
			getShapesOfSHUO(aNewPrevLocMap, theSTool, aSubCompL, theSHUOShapeSeq);
		}
	else {
		TopoDS_Shape aSHUO_NUSh = theSTool->GetShape(theSHUOlab.Father());
		if (aSHUO_NUSh.IsNull()) return Standard_False;
		// cause got shape with location already.
		TopLoc_Location nullLoc;
		aSHUO_NUSh.Location(nullLoc);
		// multiply the locations
		Standard_Integer intMapLenght = theaPrevLocMap.Extent();
		if (intMapLenght < 1)
			return Standard_False; // should not be, but to avoid exception...?
		TopLoc_Location SupcompLoc;
		SupcompLoc = theaPrevLocMap.FindKey(intMapLenght);
		if (intMapLenght > 1) {
			Standard_Integer l = intMapLenght - 1;
			while (l >= 1) {
				SupcompLoc = theaPrevLocMap.FindKey(l).Multiplied(SupcompLoc);
				l--;
			}
		}
		aSHUO_NUSh.Location(SupcompLoc);
		theSHUOShapeSeq.Append(aSHUO_NUSh);
	}
	return (theSHUOShapeSeq.Length() > 0);
}


inline void BaseIO::CollectStyleSettings(const TDF_Label& theLabel,	const TopLoc_Location& theLoc, XCAFPrs_IndexedDataMapOfShapeStyle& theSettings,
	IndexedDataMapOfShapeTreeNode& aShapeTreeNodeMapping,
	CTree::iterator iter,
	const Quantity_ColorRGBA& theLayerColor,
	int level)
{
	// ����Ƿ���Face
	{
		TopoDS_Shape _shape = ST->GetShape(theLabel);
		TopExp_Explorer faceExp(_shape, TopAbs_FACE);
		if (!faceExp.More())
		{
			return;
		}
	}

	bool isLowestComponent = true;

	// for references, first collect colors of referred shape
	{
		TDF_Label aLabelRef;
		if (XCAFDoc_ShapeTool::GetReferredShape(theLabel, aLabelRef))
		{
			Quantity_ColorRGBA aLayerColor = theLayerColor;
			Handle(XCAFDoc_LayerTool) aLayerTool = XCAFDoc_DocumentTool::LayerTool(theLabel);
			Handle(TColStd_HSequenceOfExtendedString) aLayerNames = new TColStd_HSequenceOfExtendedString();
			aLayerTool->GetLayers(theLabel, aLayerNames);
			if (aLayerNames->Length() == 1)
			{
				TDF_Label aLayer = aLayerTool->FindLayer(aLayerNames->First());
				Handle(XCAFDoc_ColorTool) aColorTool = XCAFDoc_DocumentTool::ColorTool(theLabel);
				Quantity_ColorRGBA aColor;
				if (aColorTool->GetColor(aLayer, XCAFDoc_ColorGen, aColor))
					aLayerColor = aColor;
			}

			TopLoc_Location aLocSub = theLoc.Multiplied(XCAFDoc_ShapeTool::GetLocation(theLabel));

			TopoDS_Shape referredShape = ST->GetShape(aLabelRef);
			TreeLabel _treeLabel(aLabelRef, referredShape, TreeShape, level);
			_treeLabel.id = iter->id;
			_treeLabel.Name = GetPreferredNodeName(theLabel, aLabelRef, referredShape);
			*iter = _treeLabel;

			shapeIdMap.Add(referredShape, _treeLabel.id);
			(*idShapeMap.ChangeSeek(_treeLabel.id)) = referredShape;

			isLowestComponent = false;

			CollectStyleSettings(aLabelRef, aLocSub, theSettings, aShapeTreeNodeMapping, iter, aLayerColor, level);
		}
	}
	
	// for assemblies, first collect colors defined in components
	{
		TDF_LabelSequence aComponentLabSeq;
		if (XCAFDoc_ShapeTool::GetComponents(theLabel, aComponentLabSeq)
			&& !aComponentLabSeq.IsEmpty())
		{
			for (TDF_LabelSequence::Iterator aComponentIter(aComponentLabSeq); aComponentIter.More(); aComponentIter.Next())
			{
				const TDF_Label& aComponentLab = aComponentIter.Value();

				TopoDS_Shape _shape = ST->GetShape(aComponentLab);
				TopExp_Explorer faceExp(_shape, TopAbs_FACE);
				if (!faceExp.More())
				{
					continue;
				}

				TreeLabel _treeLabel(aComponentLab, ST->GetShape(aComponentLab), TreeShape, level + 1);
				TDF_Label aComponentRef;
				if (XCAFDoc_ShapeTool::GetReferredShape(aComponentLab, aComponentRef))
				{
					_treeLabel.Name = GetPreferredNodeName(aComponentLab, aComponentRef, ST->GetShape(aComponentRef));
				}
				_treeLabel.id = ++gComponentId;
				CTree::iterator it = iter.node()->insert(_treeLabel);

				shapeIdMap.Add(ST->GetShape(aComponentLab), _treeLabel.id);
				idShapeMap.Add(_treeLabel.id, ST->GetShape(aComponentLab));

				isLowestComponent = false;

				CollectStyleSettings(aComponentLab, theLoc, theSettings, aShapeTreeNodeMapping, it, theLayerColor, level + 1);

			}
		}
	}

	// collect settings on subshapes
	Handle(XCAFDoc_ColorTool) aColorTool = XCAFDoc_DocumentTool::ColorTool(theLabel);
	Handle(XCAFDoc_VisMaterialTool) aMatTool = XCAFDoc_DocumentTool::VisMaterialTool(theLabel);

	TDF_LabelSequence aLabSeq;
	XCAFDoc_ShapeTool::GetSubShapes(theLabel, aLabSeq);
	bool hasTreeSubshapeChildren = false;
	for (TDF_LabelSequence::Iterator aScanIter(aLabSeq); aScanIter.More(); aScanIter.Next())
	{
		const TDF_Label& aScanLabel = aScanIter.Value();
		TopoDS_Shape aScanShape = XCAFDoc_ShapeTool::GetShape(aScanLabel);
		if (IsTreeSubshapeCandidate(aScanLabel, aScanShape))
		{
			hasTreeSubshapeChildren = true;
			break;
		}
	}
	const bool splitLowestComponentByStepSolids = isLowestComponent
		&& !hasTreeSubshapeChildren
		&& HasStepSolidNamesForNode(iter->Name);
	// and add the shape itself
	aLabSeq.Append(theLabel);
	//aLabSeq.InsertBefore(1, theLabel);

	for (TDF_LabelSequence::Iterator aLabIter(aLabSeq); aLabIter.More(); aLabIter.Next())
	{
		const TDF_Label& aLabel = aLabIter.Value();
		XCAFPrs_Style aStyle;
		aStyle.SetVisibility(aColorTool->IsVisible(aLabel));
		aStyle.SetMaterial(aMatTool->GetShapeMaterial(aLabel));

		Handle(TColStd_HSequenceOfExtendedString) aLayerNames;
		Handle(XCAFDoc_LayerTool) aLayerTool = XCAFDoc_DocumentTool::LayerTool(aLabel);
		if (aStyle.IsVisible())
		{
			aLayerNames = new TColStd_HSequenceOfExtendedString();
			aLayerTool->GetLayers(aLabel, aLayerNames);
			Standard_Integer aNbHidden = 0;
			for (TColStd_HSequenceOfExtendedString::Iterator aLayerIter(*aLayerNames); aLayerIter.More(); aLayerIter.Next())
			{
				const TCollection_ExtendedString& aLayerName = aLayerIter.Value();
				if (!aLayerTool->IsVisible(aLayerTool->FindLayer(aLayerName)))
				{
					++aNbHidden;
				}
			}
			aStyle.SetVisibility(aNbHidden == 0
				|| aNbHidden != aLayerNames->Length());
		}

		if (aColorTool->IsColorByLayer(aLabel))
		{
			Quantity_ColorRGBA aLayerColor = theLayerColor;
			if (aLayerNames.IsNull())
			{
				aLayerNames = new TColStd_HSequenceOfExtendedString();
				aLayerTool->GetLayers(aLabel, aLayerNames);
			}
			if (aLayerNames->Length() == 1)
			{
				TDF_Label aLayer = aLayerTool->FindLayer(aLayerNames->First());
				Quantity_ColorRGBA aColor;
				if (aColorTool->GetColor(aLayer, XCAFDoc_ColorGen, aColor))
				{
					aLayerColor = aColor;
				}
			}

			aStyle.SetColorCurv(aLayerColor.GetRGB());
			aStyle.SetColorSurf(aLayerColor);
		}
		else
		{
			fillStyleColors(aStyle, aColorTool, aLabel);
		}

		// PTV try to set color from SHUO structure
		const Handle(XCAFDoc_ShapeTool)& aShapeTool = aColorTool->ShapeTool();
		if (aShapeTool->IsComponent(aLabel))
		{
			TDF_AttributeSequence aShuoAttribSeq;
			aShapeTool->GetAllComponentSHUO(aLabel, aShuoAttribSeq);
			for (TDF_AttributeSequence::Iterator aShuoAttribIter(aShuoAttribSeq); aShuoAttribIter.More(); aShuoAttribIter.Next())
			{
				Handle(XCAFDoc_GraphNode) aShuoNode = Handle(XCAFDoc_GraphNode)::DownCast(aShuoAttribIter.Value());
				if (aShuoNode.IsNull())
				{
					continue;
				}

				const TDF_Label aShuolab = aShuoNode->Label();
				{
					TDF_LabelSequence aShuoLabSeq;
					aShapeTool->GetSHUONextUsage(aShuolab, aShuoLabSeq);
					if (aShuoLabSeq.IsEmpty())
					{
						continue;
					}
				}

				XCAFPrs_Style aShuoStyle;
				aShuoStyle.SetMaterial(aMatTool->GetShapeMaterial(aShuolab));
				aShuoStyle.SetVisibility(aColorTool->IsVisible(aShuolab));
				fillStyleColors(aShuoStyle, aColorTool, aShuolab);

				/*
				// may be work, but static it returns excess shapes. It is more faster to use OLD version.
				// PTV 14.02.2003 NEW version using API of ShapeTool
				TopTools_SequenceOfShape aShuoShapeSeq;
				aShapeTool->GetAllStyledComponents (aShuoNode, aShuoShapeSeq);
				for (TopTools_SequenceOfShape::Iterator aShuoShapeIter (aShuoShapeSeq); aShuoShapeIter.More(); aShuoShapeIter.Next())
				{
				  const TopoDS_Shape& aShuoShape = aShuoShapeIter.Value();
				  if (!aShuoShape.IsNull())
					theSettings.Bind (aShuoShape, aShuoStyle);
				}*/
				// OLD version that was written before ShapeTool API, and it FASTER for presentation
				// get TOP location of SHUO component
				TopLoc_Location compLoc = XCAFDoc_ShapeTool::GetLocation(aLabel);
				TopLoc_IndexedMapOfLocation aPrevLocMap;
				// get previous set location
				if (!theLoc.IsIdentity())
				{
					aPrevLocMap.Add(theLoc);
				}
				aPrevLocMap.Add(compLoc);

				// get shapes of SHUO Next_Usage components
				TopTools_SequenceOfShape aShuoShapeSeq;
				getShapesOfSHUO(aPrevLocMap, aShapeTool, aShuolab, aShuoShapeSeq);
				for (TopTools_SequenceOfShape::Iterator aShuoShapeIter(aShuoShapeSeq); aShuoShapeIter.More(); aShuoShapeIter.Next())
				{
					const TopoDS_Shape& aShuoShape = aShuoShapeIter.Value();
					BindStylePreservingColor(theSettings, aShuoShape, aShuoStyle);

					CTree** _treeNode = aShapeTreeNodeMapping.ChangeSeek(aShuoShape);

					if (_treeNode == NULL)
					{
						aShapeTreeNodeMapping.Add(aShuoShape, iter.node());
					}
				}

				continue;
			}
		}

		TopoDS_Shape aSubshape = XCAFDoc_ShapeTool::GetShape(aLabel);

		if (aSubshape.ShapeType() == TopAbs_COMPOUND)
		{
			if (aSubshape.NbChildren() == 0)
			{
				continue;
			}
		}
		aSubshape.Move(theLoc);
		if (aSubshape.ShapeType() == TopAbs_FACE && aStyle.IsSetColorSurf())
		{
			Quantity_ColorRGBA* cachedColor = labelShapeColorMap.ChangeSeek(aSubshape);
			if (cachedColor == NULL)
			{
				labelShapeColorMap.Add(aSubshape, aStyle.GetColorSurfRGBA());
			}
			else
			{
				*cachedColor = aStyle.GetColorSurfRGBA();
			}
		}

		if (splitLowestComponentByStepSolids && !aLabel.IsEqual(theLabel))
		{
			continue;
		}

		BindStylePreservingColor(theSettings, aSubshape, aStyle);

		if (isLowestComponent
			&& aLabel.IsEqual(theLabel)
			&& !hasTreeSubshapeChildren
			&& AddSolidNameTreeNodes(aSubshape, aStyle, theSettings, aShapeTreeNodeMapping, iter, level))
		{
			if (aShapeTreeNodeMapping.ChangeSeek(aSubshape) == NULL)
			{
				aShapeTreeNodeMapping.Add(aSubshape, iter.node());
			}
			continue;
		}

		if (isLowestComponent && !aLabel.IsEqual(theLabel) && IsTreeSubshapeCandidate(aLabel, aSubshape))
		{
			TreeLabel _treeLabel(aLabel, aSubshape, TreeShape, level + 1);
			_treeLabel.id = ++gComponentId;
			_treeLabel.Name = GetPreferredNodeName(aLabel, TDF_Label(), aSubshape);
			CTree::iterator subIt = iter.node()->insert(_treeLabel);

			shapeIdMap.Add(aSubshape, _treeLabel.id);
			idShapeMap.Add(_treeLabel.id, aSubshape);

			CTree** _treeNode = aShapeTreeNodeMapping.ChangeSeek(aSubshape);
			if (_treeNode == NULL)
			{
				aShapeTreeNodeMapping.Add(aSubshape, subIt.node());
			}
			else
			{
				*_treeNode = subIt.node();
			}

			if (!parseComponentCodes.Contains(aSubshape))
			{
				parseComponentCodes.Add(aSubshape);
			}
			continue;
		}

		if (isLowestComponent && hasTreeSubshapeChildren)
		{
			continue;
		}

		CTree** _treeNode = aShapeTreeNodeMapping.ChangeSeek(aSubshape);

		if (_treeNode == NULL)
		{
			aShapeTreeNodeMapping.Add(aSubshape, iter.node());
		}

		// �ж��Ƿ�����ײ��Shape������ǣ��ŵ�parseComponentCodes�У���������Build
		if (isLowestComponent)
		{
			TCollection_ExtendedString nameExt;
			Handle(TDataStd_Name) aNameAttr;
			if (aLabel.FindAttribute(TDataStd_Name::GetID(), aNameAttr)) {
				nameExt = aNameAttr->Get();
				TCollection_AsciiString asciiName(nameExt); // תΪ ASCII �ַ���
				shapeNameMap1.Add(aSubshape, asciiName.ToCString());
			}
			parseComponentCodes.Add(aSubshape);
		}
	}
}

inline void BaseIO::Node2Json(CTree* node, Json::Value &jsonNode, bool faceFlag)
{
	int _id = node->get()->id;

	TreeType NodeType = node->get()->NodeType;

	if (!faceFlag && NodeType == TreeFace && _id != 0)
	{
		return;
	}

	FaceProperty fProp;	

	if (idFacePropertyMap.FindFromKey(_id, fProp))
	{
		//string color16 = rgbToHex(idFacePropertyMap.Seek(_id)->red, idFacePropertyMap.Seek(_id)->green, idFacePropertyMap.Seek(_id)->blue);
		string color16 = rgbToHex(fProp.red, fProp.green, fProp.blue);
		jsonNode["color"] = color16;
		//jsonNode["faceId"] = fProp.faceId;
	}
	else
	{
		jsonNode["color"] = "#FFFFFF";
		//jsonNode["faceId"] = node->get()->faceId;
	}	

	if (NodeType == TreeFace)
	{
		node->get()->id = fProp.id;
		//����ΪСд������DCiP����ʶ��
		jsonNode["name"] = node->get()->GetJsonName();
		jsonNode["type"] = "Face";
	}
	else
	{
		jsonNode["name"] = node->get()->Name;
		jsonNode["type"] = "Shape";
		shapeNameMap.Add(node->get()->Shape, node->get()->Name);//new add
	}

	jsonNode["id"] = node->get()->id;

	Json::Value jsonChildren;

	typename CTree::iterator it = node->begin();

	for (; it != node->end(); it++) {
		Json::Value _jsonNode;
		Node2Json(it.node(), _jsonNode, faceFlag);

		if (!_jsonNode.empty())
		{
			jsonChildren.append(_jsonNode);
		}
	}

	if (!jsonChildren.empty())
	{
		jsonNode["children"] = jsonChildren;
	}
}

inline string BaseIO::rgbToHex(int r, int g, int b)
{
	stringstream ss;
	ss << "#"
		<< std::setfill('0') << std::setw(2) << std::hex << std::uppercase << r
		<< std::setw(2) << g
		<< std::setw(2) << b;

	return ss.str();
}

inline void BaseIO::CreateBrepById(const vector<int> &_hashCode, const string &filePath)
{

	// 初始化 Compound 和 Builder
	TopoDS_Compound compound;
	BRep_Builder builder;
	builder.MakeCompound(compound);

	// 遍历 _hashCode (假设这是存储 ID 的容器，如 vector<int> 或 set<int>)
	for (auto& elem : _hashCode)
	{
		TopoDS_Shape shapeToAdd; // 初始化为空形状 (Null Shape)

		// --- 查找逻辑开始 ---

		// 1. 优先在 idFacePropertyMap 中查找
		if (idFacePropertyMap.Contains(elem))
		{
			// 获取 FaceProperty 对象并提取内部的 TopoDS_Face
			const FaceProperty& prop = idFacePropertyMap.FindFromKey(elem);
			shapeToAdd = prop.faceObj;
		}
		else if (idShapeMap.Contains(elem))
		{
			shapeToAdd = idShapeMap.FindFromKey(elem);
		}
		if (!shapeToAdd.IsNull())
		{
			builder.Add(compound, shapeToAdd);
		}
	}

	// 循环结束后，一次性将所有形状写入文件
	// 即使 compound 为空，这也是合法的，会生成一个空文件而不会崩
	BRepTools::Write(compound, filePath.c_str());
}


inline void BaseIO::GetNormalById(const int& _id, double& nx, double& ny, double& nz)
{
		if (!idFacePropertyMap.Contains(_id)) return;
		cout << "GetNormalById" << endl;
		// 1. 获取 TopoDS_Face
		const TopoDS_Face& face = idFacePropertyMap.FindFromKey(_id).faceObj;

		// 2. 使用 BRepAdaptor_Surface 适配器 (它是处理面几何的标准工具)
		BRepAdaptor_Surface adaptor(face);

		// 3. 获取 UV 范围并计算中点
		// 注意：更严谨的做法是用 BRepClass_FaceClassifier 来找一个确保在面内的点
		// 但为了性能，如果面形状不复杂，取中点通常可以接受。
		Standard_Real umin = adaptor.FirstUParameter();
		Standard_Real umax = adaptor.LastUParameter();
		Standard_Real vmin = adaptor.FirstVParameter();
		Standard_Real vmax = adaptor.LastVParameter();
		Standard_Real midU = (umin + umax) / 2.0;
		Standard_Real midV = (vmin + vmax) / 2.0;

		// 4. 计算该点的几何属性 (P点，法线等)
		// 2 表示需要计算二阶导数以求法线（其实只求一阶导做叉乘也可以，但SLProps封装好了）
		// 1e-7 是精度
		BRepLProp_SLProps props(adaptor, midU, midV, 2, 1e-7);

		if (props.IsNormalDefined())
		{
			// 获取法线
			gp_Dir normalDir = props.Normal(); // gp_Dir 自动是归一化的 (长度为1)

			// 5. 关键：处理拓扑方向 (Orientation)
			// 如果面的定义是反向的，我们需要把法线反过来
			if (face.Orientation() == TopAbs_REVERSED)
			{
				normalDir.Reverse();
			}

			nx = normalDir.X();
			ny = normalDir.Y();
			nz = normalDir.Z();
		}
		else
		{
			// 极少数情况（如奇点），法线未定义，设为默认值
			nx = 0.0; ny = 1.0; nz = 0.0;
		}
}

inline void BaseIO::CreateCenterById(const int &_id, double &x, double &y, double &z)
{
		// ֧��Face����֧��Component
		if (_id >= componentStartId)
		{
			return;
		}

		if (!idFacePropertyMap.Contains(_id))
		{
			return;
		}

		BRepGProp_Face analysisFace(idFacePropertyMap.FindFromKey(_id).faceObj);
		Standard_Real umin, umax, vmin, vmax;
		analysisFace.Bounds(umin, umax, vmin, vmax);
		Standard_Real midU = (umin + umax) / 2;
		Standard_Real midV = (vmin + vmax) / 2;
		gp_Vec norm;
		gp_Pnt midPoint;
		analysisFace.Normal(midU, midV, midPoint, norm);
		x = midPoint.X();
		y = midPoint.Y();
		z = midPoint.Z();
}

inline bool BaseIO::CreateStpById(const int &_id, const string &filePath)
{
		TopoDS_Shape aShape;

		if (_id < componentStartId)
		{
			aShape = idFacePropertyMap.FindFromKey(_id).faceObj;
		}
		else
		{
			aShape = idShapeMap.FindFromKey(_id);
		}

		return GeoAPIUtil::CreateStpByShape(aShape, filePath);
}

inline void BaseIO::GetEdgeMap(map<int, TopoDS_Edge>& edges)
{
	for (NCollection_IndexedDataMap<int, TopoDS_Edge>::Iterator aKeyEdgeIter(idEdgeMap); aKeyEdgeIter.More(); aKeyEdgeIter.Next())
	{
		edges.insert(make_pair(aKeyEdgeIter.Key(), aKeyEdgeIter.Value()));
	}
}

inline void BaseIO::GetDocument(Handle(TDocStd_Document)& document)
{
	document = doc;
}

#ifdef OCCTEST

inline void BaseIO::SetAISInteractiveContext(Handle(AIS_InteractiveContext) _myAISContext)
{
	myAISContext = _myAISContext;
}
inline void BaseIO::Render()
{

	Handle(XCAFDoc_ShapeTool) aShapeTool = XCAFDoc_DocumentTool::ShapeTool(doc->Main());

	NCollection_IndexedDataMap<int, FaceProperty> _faceMap;

	GetFaceMap(_faceMap);

	for (NCollection_IndexedDataMap<int, FaceProperty>::Iterator aKeyFaceIter(_faceMap); aKeyFaceIter.More(); aKeyFaceIter.Next())
	{
		FaceProperty aProp = aKeyFaceIter.Value();
		Handle(AIS_Shape) myAISSurf = ::new AIS_Shape(aProp.faceObj);

		Quantity_Color color(aKeyFaceIter.Value().red / 255.0, aKeyFaceIter.Value().green / 255.0, aKeyFaceIter.Value().blue / 255.0, Quantity_TOC_RGB);

		myAISSurf->SetColor(color);
		myAISContext->Display(myAISSurf, Standard_False);

	}
}
#endif

#endif
