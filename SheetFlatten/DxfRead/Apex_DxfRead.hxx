#pragma once
#ifndef _Apex_DxfRead_hxx
#define _Apex_DxfRead_hxx
#pragma warning(disable : 4996)
#pragma warning(disable : 4819)


#include <vector>
#include <string>
#include <map>
#include <set>
#include <math.h>
#include <cstring>
#include <iostream>
#include <fstream>
#include <string>
#include <locale>
#include <codecvt>
#include <list>
#include <tuple>
#include <algorithm>
#include <limits>
#include <cmath>
#include <fstream>
#include <sstream>

using namespace std;

#include "../DxfCore/dl_dxf.h"
#include "DxfCoreData.hxx"
#include "DxfReaderEx.hxx"

extern dxf::core::TEntityContainer g_objDxfEntityContainer;

using namespace dxf::core;

class Apex_DxfRead
{

public:
    //// ��ǰ������ͼֽ��Ϣ
    // StartPoint, EndPoint, m_strOwnerID, m_strLayerName, m_iColorIndex, mid, sid
    std::vector<std::tuple<point_t, point_t, std::string, std::string, int, int, int>>  vec_LatestLine;
    // Point, m_dRadius, m_strOwnerID, m_strLayerName, m_iColorIndex, mid, sid
    std::vector<std::tuple<point_t, double, std::string, std::string, int, int, int>>  vec_LatestCircle;
    // <StartPoint, EndPoint>, m_strOwnerID, m_strLayerName, m_iColorIndex, mid, sid
    std::vector<std::tuple<std::vector<std::pair<point_t, point_t>>, std::string, std::string, int, int, int>>  vec_LatestPolyline;
    // InsertPoint, m_dHeight, m_dXScaleFactor, m_hJustification, m_vJustification, m_strText.c_str(), m_dRotateAngle, m_ptInsert.angle, m_strOwnerID; m_strLayerName; m_iColorIndex, mid, sid
    std::vector<std::tuple<point_t, double, double, int, int, std::string, double, double, std::string, std::string, int, int, int>> vec_LatestText;
    // InsertPoint, m_dHeight; m_dWidth; m_iAttachmentPoint; m_dDrawingDirection; m_dLineSpacingStyle; m_dLineSpacingFactor; m_strText; m_strStyle; m_dAngle; m_strOwnerID; m_strLayerName; m_iColorIndex, mid, sid
    std::vector<std::tuple<point_t, double, double, int, int, int, double, std::string, std::string, double, std::string, std::string, int, int, int>> vec_LatestMText;
    // StartPoint, EndPoint, Text
    // 增加两个字段：std::string (图层名), int (颜色索引)
    std::vector<std::tuple<point_t, point_t, std::string, std::string, int>> vec_LatestDimAligned;
    // m_ptCenter, m_dRadius, m_dStartAngle, m_dEndAngle, m_strOwnerID, m_strLayerName, m_iColorIndex, mid, sid
    std::vector< std::tuple< point_t, double, double, double, std::string, std::string, int, int, int > > vec_LatestArc;



public:
    //// ��ʼ��Ⱦ
    void Render();

    //// ����һ��DXFͼֽ�õ�ַ��Ȼ���ͼֽ���н���
    void Import( std::string strDxfFilename );

    //// ����ļ�·���ڶ�ȡ��ͼֽ��Ϣ
    void Clear();
};

extern Apex_DxfRead class_Apex_DxfRead;








#endif