#ifndef _DrawDxfResult_hxx
#define _DrawDxfResult_hxx

//////////////////////////////////////////////////////////////////////////////////////
// put your codes here
// 请在此处编写代码
#include <cstring>
#include <iostream>
#include <fstream>
#include <string>
#include <vector>
#include <tuple>


#include "../DxfCore/dl_dxf.h"
#include "DxfCoreData.hxx"
using namespace dxf::core;

// 折弯线条目：(起点, 终点, 图层)  —— 与 m_line 同类型，写入 DASHED 图层
using BendLineEntry = std::tuple<point_t, point_t, std::string>;
// 文字标注条目：(插入点, 文字内容, 字高, 旋转角(rad), 图层)
using TextEntry = std::tuple<point_t, std::string, double, double, std::string>;
// 线性标注：(测量点1, 测量点2, 标注线位置坐标, 角度(0=水平/90=垂直), 图层)
using DimLinearEntry = std::tuple<point_t, point_t, double, double, std::string>;
// 半径标注：(圆心, 圆弧上一点, 半径, 图层)
using DimRadialEntry = std::tuple<point_t, point_t, double, std::string>;

class SaveDxfFile
{
public:

    //// 将展开图形数据容器中所有的数据进行分层保存DXF
    //// vec_bendLine：折弯线（虚线），vec_text：折弯角度文字标注
    //// vec_dimLinear：线性尺寸标注（总长/总宽/折弯段长），vec_dimRadial：圆弧半径标注
    void SaveDxf(const std::vector<std::tuple<point_t, point_t, std::string>>& vec_AllCaseLine,
        const std::vector<std::tuple<point_t, double, std::string>>& vec_AllCaseCircle,
        const std::vector< std::tuple< point_t, double, double, double, std::string > > vec_AllCaseArc,
        const std::vector< std::tuple< point_t, point_t, double, double, double, std::string > > vec_AllEllipse,
        std::vector< std::tuple< int, int, int, int, int, vector<double>, vector<point_t>, std::string > > vec_Allspline,
        const std::string DxfFileName,
        const std::vector<BendLineEntry>& vec_bendLine = {},
        const std::vector<TextEntry>& vec_text = {},
        const std::vector<DimLinearEntry>& vec_dimLinear = {},
        const std::vector<DimRadialEntry>& vec_dimRadial = {}
    );
};
SaveDxfFile class_SaveDxfFile;


//// 将容器中所有的数据进行分层保存DXF
void SaveDxfFile::SaveDxf(const std::vector<std::tuple<point_t, point_t, std::string>>& vec_AllCaseLine,
    const std::vector<std::tuple<point_t, double, std::string>>& vec_AllCaseCircle,
    const std::vector< std::tuple< point_t, double, double, double, std::string > > vec_AllCaseArc,
    const std::vector< std::tuple< point_t, point_t, double, double, double, std::string > > vec_AllEllipse,
    std::vector< std::tuple< int, int, int, int, int, vector<double>, vector<point_t>, std::string > > vec_Allspline,
    const std::string DxfFileName,
    const std::vector<BendLineEntry>& vec_bendLine,
    const std::vector<TextEntry>& vec_text,
    const std::vector<DimLinearEntry>& vec_dimLinear,
    const std::vector<DimRadialEntry>& vec_dimRadial
)
{
    const char* c_file_name = DxfFileName.c_str();

    DL_Dxf dxf;
    DL_WriterA* dw = dxf.out(c_file_name, DL_Codes::AC1015);

    // section header:
    dxf.writeHeader(*dw);
    dw->sectionEnd();

    // section tables:
    dw->sectionTables();

    // VPORT:
    dxf.writeVPort(*dw);

    // LTYPE:
    dw->tableLinetypes(4);
    dxf.writeLinetype(*dw, DL_LinetypeData("CONTINUOUS", "Continuous", 0, 0, 0.0));
    dxf.writeLinetype(*dw, DL_LinetypeData("BYLAYER", "", 0, 0, 0.0));
    dxf.writeLinetype(*dw, DL_LinetypeData("BYBLOCK", "", 0, 0, 0.0));
    // 折弯线虚线线型：dash 3.0mm，gap 1.5mm，循环 4.5mm
    static double s_dashedPattern[] = { 3.0, -1.5 };
    dxf.writeLinetype(*dw, DL_LinetypeData("DASHED", "Dashed _ _ _", 0, 2, 4.5, s_dashedPattern));
    dw->tableEnd();

    // 定义图层
    std::vector<std::tuple<std::string, int, std::string>> layers = {
     {"0", 0x00ff00, "CONTINUOUS"},       // 默认图层，绿色
     {"外轮廓线", 0xffffff, "CONTINUOUS"}, // 外轮廓线图层，白色
     {"中心线", 0xffa500, "CONTINUOUS"},   // 中心线图层，橙色
     {"辅助线", 0xffa500, "CONTINUOUS"},   // 辅助线图层
     {"折弯线", 0xffa500, "DASHED"},       // 折弯线图层，橙色，虚线
     {"折弯标注", 0xffff00, "CONTINUOUS"}, // 折弯角度文字图层，黄色
     {"尺寸标注", 0xff4444, "CONTINUOUS"}, // 尺寸标注图层，红色
    };
    dw->tableLayers(layers.size());
    for (const auto& layer : layers) {
        dxf.writeLayer(
            *dw,
            DL_LayerData(std::get<0>(layer), 0),
            DL_Attributes("", 1, std::get<1>(layer), 15, std::get<2>(layer))
        );
    }
    dw->tableEnd();

    // STYLE:
    dw->tableStyle(1);
    DL_StyleData style("Standard", 0, 0.0, 1.0, 0.0, 0, 2.5, "txt", "");
    style.bold = false;
    style.italic = false;
    dxf.writeStyle(*dw, style);
    dw->tableEnd();

    // VIEW:
    dxf.writeView(*dw);

    // UCS:
    dxf.writeUcs(*dw);

    // APPID:
    dw->tableAppid(1);
    dxf.writeAppid(*dw, "ACAD");
    dw->tableEnd();

    // DIMSTYLE: dimasz=箭头大小, dimexe=引线超出量, dimexo=引线偏移, dimgap=文字间隙, dimtxt=文字高度
    // 原 dimtxt=20 导致标注文字过大互相压叠，统一改为 2.5 与其他文字保持一致
    dxf.writeDimStyle(*dw, 2.5, 0.5, 0.5, 0.5, 2.5);

    // BLOCK_RECORD:
    dxf.writeBlockRecord(*dw);
    dw->tableEnd();

    dw->sectionEnd();

    // BLOCK:
    dw->sectionBlocks();
    dxf.writeBlock(*dw, DL_BlockData("*Model_Space", 0, 0.0, 0.0, 0.0));
    dxf.writeEndBlock(*dw, "*Model_Space");
    dxf.writeBlock(*dw, DL_BlockData("*Paper_Space", 0, 0.0, 0.0, 0.0));
    dxf.writeEndBlock(*dw, "*Paper_Space");
    dxf.writeBlock(*dw, DL_BlockData("*Paper_Space0", 0, 0.0, 0.0, 0.0));
    dxf.writeEndBlock(*dw, "*Paper_Space0");
    dw->sectionEnd();

    // ENTITIES:
    dw->sectionEntities();

    //// 展开图中的直线
    if (vec_AllCaseLine.size() != 0)
        for (size_t i = 0; i <= vec_AllCaseLine.size() - 1; ++i)
        {
            const auto& item = vec_AllCaseLine[i];
            dxf.writeLine(*dw,
                DL_LineData(std::get<0>(item).x, std::get<0>(item).y, 0, std::get<1>(item).x, std::get<1>(item).y, 0),
                DL_Attributes(std::get<2>(item), -1, -1, -1, "BYLAYER")
            );
        }


    //// 写入展开图中的圆弧和样条曲线
    if (vec_AllCaseCircle.size() != 0)
        for (size_t i = 0; i <= vec_AllCaseCircle.size() - 1; ++i)
        {
            const auto& item = vec_AllCaseCircle[i];

            dxf.writeCircle(*dw,
                DL_CircleData(std::get<0>(item).x, std::get<0>(item).y, 0, std::get<1>(item)),
                DL_Attributes(std::get<2>(item), -1, -1, -1.0, "BYLAYER")
            );
        }


    // 写入折叠线  std::vector<std::vector<std::pair<dxf::core::point_t, dxf::core::point_t>>> AllCasePlane
  /*  for(size_t Order0 = 0; Order0 <= AllCasePlane.size() - 1; ++Order0)
    {
        const auto & Element0_0 = AllCasePlane[Order0];

        dxf.writePolyline(  *dw,
                            DL_PolylineData( Element0_0.size() + 1, 0, 0, 0, 0 ),
                            DL_Attributes("外轮廓线", 10, -1, -1, "BYLAYER")
                    );
        for( size_t Order1 = 0; Order1 <= Element0_0.size() - 1; ++Order1 )
        {
            const auto & Element1_0 = Element0_0[Order1];

            if( Order1 == 0 )
            {
                dxf.writeVertex( *dw, DL_VertexData(Element1_0.first.x, Element1_0.first.y, 0) );
                dxf.writeVertex( *dw, DL_VertexData(Element1_0.second.x, Element1_0.second.y, 0) );
            }
            else
            {
                dxf.writeVertex( *dw, DL_VertexData(Element1_0.second.x, Element1_0.second.y, 0) );
            }

        }
    }*/


    //// 写入弧线数据
    if (vec_AllCaseArc.size() != 0)
        for (int Order0 = 0; Order0 <= vec_AllCaseArc.size() - 1; ++Order0)
        {
            dxf.writeArc(*dw,
                DL_ArcData(std::get<0>(vec_AllCaseArc[Order0]).x, std::get<0>(vec_AllCaseArc[Order0]).y, std::get<0>(vec_AllCaseArc[Order0]).z,
                    std::get<1>(vec_AllCaseArc[Order0]), std::get<2>(vec_AllCaseArc[Order0]), std::get<3>(vec_AllCaseArc[Order0])),
                DL_Attributes(std::get<4>(vec_AllCaseArc[Order0]), -1, -1, -1.0, "BYLAYER")
            );
        }

    if (vec_AllEllipse.size() != 0)
        for (int Order0 = 0; Order0 <= vec_AllEllipse.size() - 1; ++Order0)
        {
            dxf.writeEllipse(*dw,
                DL_EllipseData(std::get<0>(vec_AllEllipse[Order0]).x, std::get<0>(vec_AllEllipse[Order0]).y, std::get<0>(vec_AllEllipse[Order0]).z,
                    std::get<1>(vec_AllEllipse[Order0]).x, std::get<1>(vec_AllEllipse[Order0]).y, std::get<1>(vec_AllEllipse[Order0]).z,
                    std::get<2>(vec_AllEllipse[Order0]), std::get<3>(vec_AllEllipse[Order0]), std::get<4>(vec_AllEllipse[Order0])),
                DL_Attributes(std::get<5>(vec_AllEllipse[Order0]), -1, -1, -1.0, "BYLAYER")
            );
        }

    if (vec_Allspline.size() != 0)
        for (size_t i = 0; i <= vec_Allspline.size() - 1; ++i)
        {
            const auto& item = vec_Allspline[i];

            dxf.writeSpline(*dw,
                DL_SplineData(std::get<0>(item), std::get<1>(item), std::get<2>(item), std::get<3>(item), std::get<4>(item), std::get<5>(item), std::get<6>(item)),
                DL_Attributes(std::get<7>(item), -1, -1, -1.0, "BYLAYER")
            );
        }

    //// 写入折弯线（DASHED 线型，"折弯线"图层）
    if (!vec_bendLine.empty())
        for (const auto& item : vec_bendLine)
        {
            dxf.writeLine(
                *dw,
                DL_LineData(std::get<0>(item).x, std::get<0>(item).y, 0,
                    std::get<1>(item).x, std::get<1>(item).y, 0),
                DL_Attributes(std::get<2>(item), -1, -1, -1, "DASHED")
            );
        }

    //// 写入折弯角度文字标注（"折弯标注"图层）
    // TextEntry: (插入点, 文字内容, 字高, 旋转角rad, 图层)
    if (!vec_text.empty())
        for (const auto& item : vec_text)
        {
            const point_t& pos = std::get<0>(item);
            const std::string& txt = std::get<1>(item);
            double height = std::get<2>(item);
            double rotRad = std::get<3>(item);
            const std::string& lyr = std::get<4>(item);

            dxf.writeText(
                *dw,
                DL_TextData(
                    pos.x, pos.y, 0.0,   // 插入点
                    pos.x, pos.y, 0.0,   // 对齐点（与插入点相同，使用左对齐）
                    height,              // 字高
                    1.0,                 // X 缩放因子
                    0,                   // 文字生成标志（正常）
                    0,                   // 水平对齐：0=左
                    0,                   // 垂直对齐：0=基线
                    txt,                 // 文字内容
                    "Standard",          // 字体样式
                    rotRad               // 旋转角（弧度）
                ),
                DL_Attributes(lyr, -1, -1, -1, "BYLAYER")
            );
        }

    //// 写入线性尺寸标注（总长/总宽/折弯段长）
    // DimLinearEntry: (ep1, ep2, dimLineCoord, angleDeg, layer)
    // angleDeg=0 → 水平标注，dimLineCoord 为标注线的 Y 值
    // angleDeg=90 → 垂直标注，dimLineCoord 为标注线的 X 值
    for (const auto& item : vec_dimLinear)
    {
        const point_t& ep1 = std::get<0>(item);
        const point_t& ep2 = std::get<1>(item);
        double coord = std::get<2>(item);
        double angleDeg = std::get<3>(item);
        const std::string& lyr = std::get<4>(item);

        double dpx, dpy, mpx, mpy;
        if (std::fabs(angleDeg) < 1.0) // 水平
        {
            dpx = ep2.x;                    dpy = coord;
            mpx = (ep1.x + ep2.x) / 2.0;   mpy = coord;
        }
        else // 垂直
        {
            dpx = coord;  dpy = ep2.y;
            mpx = coord;  mpy = (ep1.y + ep2.y) / 2.0;
        }

        dxf.writeDimLinear(*dw,
            DL_DimensionData(
                dpx, dpy, 0,     // definition point（标注线上第二引线端）
                mpx, mpy, 0,     // 文字中点
                0,               // type 0 = linear
                5,               // attachment: middle center
                1, 1.0,
                "",              // 空串 = 自动测量值
                "Standard",
                angleDeg),
            DL_DimLinearData(
                ep1.x, ep1.y, 0,
                ep2.x, ep2.y, 0,
                angleDeg, 0.0),
            DL_Attributes(lyr, -1, -1, -1, "BYLAYER")
        );
    }

    //// 写入半径尺寸标注
    // DimRadialEntry: (center, ptOnArc, radius, layer)
    for (const auto& item : vec_dimRadial)
    {
        const point_t& center = std::get<0>(item);
        const point_t& ptOnArc = std::get<1>(item);
        double         radius = std::get<2>(item);
        const std::string& lyr = std::get<3>(item);

        // 文字放在圆心到弧点方向的中段
        double mpx = (center.x + ptOnArc.x) / 2.0;
        double mpy = (center.y + ptOnArc.y) / 2.0;

        dxf.writeDimRadial(*dw,
            DL_DimensionData(
                center.x, center.y, 0,   // definition point = 圆心
                mpx, mpy, 0,             // 文字中点
                4,                       // type 4 = radius
                5, 1, 1.0,
                "",                      // 自动显示 R<radius>
                "Standard",
                0.0),
            DL_DimRadialData(
                ptOnArc.x, ptOnArc.y, 0, // 引线箭头落点（弧上一点）
                radius),                  // 引线长度 = 半径
            DL_Attributes(lyr, -1, -1, -1, "BYLAYER")
        );
    }

    // end section ENTITIES:
    dw->sectionEnd();
    dxf.writeObjects(*dw, "MY_OBJECTS");
    dxf.writeObjectsEnd(*dw);

    dw->dxfEOF();
    dw->close();
    delete dw;
}




#endif