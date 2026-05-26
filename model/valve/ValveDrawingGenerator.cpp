#include "model/valve/ValveDrawingGenerator.h"

#include "SheetFlatten/DxfCore/dl_dxf.h"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <vector>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace valve {

namespace {

struct Pt {
    double x = 0.0;
    double y = 0.0;
};

DL_Attributes Attr(const std::string& layer, int color = 7,
    const std::string& lineType = "BYLAYER")
{
    return DL_Attributes(layer, color, -1, -1, lineType);
}

void Line(DL_Dxf& dxf, DL_WriterA& dw, Pt a, Pt b,
    const std::string& layer = "OUTLINE", int color = 7)
{
    dxf.writeLine(dw, DL_LineData(a.x, a.y, 0.0, b.x, b.y, 0.0), Attr(layer, color));
}

void Rect(DL_Dxf& dxf, DL_WriterA& dw, double x, double y, double w, double h,
    const std::string& layer = "OUTLINE", int color = 7)
{
    Line(dxf, dw, { x, y }, { x + w, y }, layer, color);
    Line(dxf, dw, { x + w, y }, { x + w, y - h }, layer, color);
    Line(dxf, dw, { x + w, y - h }, { x, y - h }, layer, color);
    Line(dxf, dw, { x, y - h }, { x, y }, layer, color);
}

void Circle(DL_Dxf& dxf, DL_WriterA& dw, Pt c, double r,
    const std::string& layer = "OUTLINE", int color = 7)
{
    dxf.writeCircle(dw, DL_CircleData(c.x, c.y, 0.0, r), Attr(layer, color));
}

void Arc(DL_Dxf& dxf, DL_WriterA& dw, Pt c, double r,
    double startDeg, double endDeg,
    const std::string& layer = "OUTLINE", int color = 7)
{
    dxf.writeArc(dw, DL_ArcData(c.x, c.y, 0.0, r, startDeg, endDeg),
        Attr(layer, color));
}

void Polyline(DL_Dxf& dxf, DL_WriterA& dw, const std::vector<Pt>& pts,
    bool closed = false, const std::string& layer = "OUTLINE", int color = 7)
{
    if (pts.size() < 2) return;
    for (size_t i = 1; i < pts.size(); ++i) {
        Line(dxf, dw, pts[i - 1], pts[i], layer, color);
    }
    if (closed) {
        Line(dxf, dw, pts.back(), pts.front(), layer, color);
    }
}

void Text(DL_Dxf& dxf, DL_WriterA& dw, Pt p, const std::string& text,
    double height = 4.0, const std::string& layer = "TEXT",
    int color = 7, double angleRad = 0.0)
{
    dxf.writeText(dw,
        DL_TextData(p.x, p.y, 0.0, p.x, p.y, 0.0,
            height, 1.0, 0, 0, 0, text, "Standard", angleRad),
        Attr(layer, color));
}

void DimLinear(DL_Dxf& dxf, DL_WriterA& dw,
    Pt a, Pt b, double offsetCoord, bool horizontal,
    const std::string& text)
{
    const double angleDeg = horizontal ? 0.0 : 90.0;
    const double dpx = horizontal ? b.x : offsetCoord;
    const double dpy = horizontal ? offsetCoord : b.y;
    const double mpx = horizontal ? (a.x + b.x) * 0.5 : offsetCoord;
    const double mpy = horizontal ? offsetCoord : (a.y + b.y) * 0.5;

    dxf.writeDimLinear(dw,
        DL_DimensionData(dpx, dpy, 0.0, mpx, mpy, 0.0,
            0, 5, 1, 1.0, text, "Standard", angleDeg),
        DL_DimLinearData(a.x, a.y, 0.0, b.x, b.y, 0.0, angleDeg, 0.0),
        Attr("DIM", 1));
}

enum class HatchSlope {
    Slash,
    BackSlash
};

void HatchBand(DL_Dxf& dxf, DL_WriterA& dw,
    double xMin, double yMin, double xMax, double yMax,
    double spacing = 9.0,
    HatchSlope slope = HatchSlope::Slash,
    int color = 8)
{
    const double h = yMax - yMin;
    if (h <= 0.0 || xMax <= xMin) return;
    if (slope == HatchSlope::Slash) {
        for (double x = xMin; x <= xMax; x += spacing) {
            const double x2 = std::min(x + h, xMax);
            Line(dxf, dw, { x, yMin }, { x2, yMin + (x2 - x) }, "HATCH", color);
        }
        for (double y = yMin + spacing; y <= yMax; y += spacing) {
            const double x2 = std::min(xMin + (yMax - y), xMax);
            Line(dxf, dw, { xMin, y }, { x2, y + (x2 - xMin) }, "HATCH", color);
        }
        return;
    }

    for (double x = xMin; x <= xMax; x += spacing) {
        const double x2 = std::min(x + h, xMax);
        Line(dxf, dw, { x, yMax }, { x2, yMax - (x2 - x) }, "HATCH", color);
    }
    for (double y = yMax - spacing; y >= yMin; y -= spacing) {
        const double dx = std::min(y - yMin, xMax - xMin);
        Line(dxf, dw, { xMin, y }, { xMin + dx, y - dx }, "HATCH", color);
    }
}

void Bubble(DL_Dxf& dxf, DL_WriterA& dw, Pt c, const std::string& text)
{
    Circle(dxf, dw, c, 5.0, "TEXT", 7);
    Text(dxf, dw, { c.x - 2.6, c.y - 1.7 }, text, 3.0, "TEXT", 7);
}

void Leader(DL_Dxf& dxf, DL_WriterA& dw, Pt target, Pt bubble,
    const std::string& text)
{
    Line(dxf, dw, target, bubble, "TEXT", 7);
    Bubble(dxf, dw, bubble, text);
}

Pt Map(Pt local, Pt origin, double scale)
{
    return { origin.x + local.x * scale, origin.y + local.y * scale };
}

void LineMapped(DL_Dxf& dxf, DL_WriterA& dw, Pt origin, double scale,
    Pt a, Pt b, const std::string& layer = "OUTLINE", int color = 7)
{
    Line(dxf, dw, Map(a, origin, scale), Map(b, origin, scale), layer, color);
}

void RectMapped(DL_Dxf& dxf, DL_WriterA& dw, Pt origin, double scale,
    double x, double y, double w, double h,
    const std::string& layer = "OUTLINE", int color = 7)
{
    Rect(dxf, dw, origin.x + x * scale, origin.y + y * scale,
        w * scale, h * scale, layer, color);
}

void CircleMapped(DL_Dxf& dxf, DL_WriterA& dw, Pt origin, double scale,
    Pt c, double r, const std::string& layer = "OUTLINE", int color = 7)
{
    Circle(dxf, dw, Map(c, origin, scale), r * scale, layer, color);
}

void WriteCommonTables(DL_Dxf& dxf, DL_WriterA& dw)
{
    dxf.writeHeader(dw);
    dw.sectionEnd();

    dw.sectionTables();
    dxf.writeVPort(dw);

    dw.tableLinetypes(4);
    dxf.writeLinetype(dw, DL_LinetypeData("CONTINUOUS", "Continuous", 0, 0, 0.0));
    dxf.writeLinetype(dw, DL_LinetypeData("BYLAYER", "", 0, 0, 0.0));
    dxf.writeLinetype(dw, DL_LinetypeData("BYBLOCK", "", 0, 0, 0.0));
    static double dashedPattern[] = { 4.0, -2.0 };
    dxf.writeLinetype(dw, DL_LinetypeData("DASHED", "Dashed", 0, 2, 6.0, dashedPattern));
    dw.tableEnd();

    struct LayerDef { std::string name; int color; std::string lineType; };
    const std::vector<LayerDef> layers = {
        { "0", 7, "CONTINUOUS" },
        { "OUTLINE", 7, "CONTINUOUS" },
        { "HIDDEN", 8, "DASHED" },
        { "CENTER", 4, "DASHED" },
        { "DIM", 1, "CONTINUOUS" },
        { "TEXT", 7, "CONTINUOUS" },
        { "BOM", 3, "CONTINUOUS" },
        { "TITLE", 5, "CONTINUOUS" },
        { "HATCH", 8, "CONTINUOUS" }
    };
    dw.tableLayers(static_cast<int>(layers.size()));
    for (const auto& layer : layers) {
        dxf.writeLayer(dw, DL_LayerData(layer.name, 0),
            DL_Attributes("", layer.color, -1, 15, layer.lineType));
    }
    dw.tableEnd();

    dw.tableStyle(1);
    dxf.writeStyle(dw, DL_StyleData("Standard", 0, 0.0, 1.0, 0.0, 0, 2.5, "txt", ""));
    dw.tableEnd();

    dxf.writeView(dw);
    dxf.writeUcs(dw);
    dw.tableAppid(1);
    dxf.writeAppid(dw, "ACAD");
    dw.tableEnd();
    dxf.writeDimStyle(dw, 2.5, 0.5, 0.5, 0.5, 2.5);
    dxf.writeBlockRecord(dw);
    dw.tableEnd();
    dw.sectionEnd();

    dw.sectionBlocks();
    dxf.writeBlock(dw, DL_BlockData("*Model_Space", 0, 0.0, 0.0, 0.0));
    dxf.writeEndBlock(dw, "*Model_Space");
    dxf.writeBlock(dw, DL_BlockData("*Paper_Space", 0, 0.0, 0.0, 0.0));
    dxf.writeEndBlock(dw, "*Paper_Space");
    dxf.writeBlock(dw, DL_BlockData("*Paper_Space0", 0, 0.0, 0.0, 0.0));
    dxf.writeEndBlock(dw, "*Paper_Space0");
    dw.sectionEnd();
}

void WriteSheetFrame(DL_Dxf& dxf, DL_WriterA& dw)
{
    Rect(dxf, dw, -438.0, 232.0, 936.0, 512.0, "TITLE", 5);
    Rect(dxf, dw, -430.0, 224.0, 920.0, 496.0, "TITLE", 5);
    Text(dxf, dw, { -426.0, 214.0 }, "Valve assembly drawing generated by CogniCAE", 2.8, "TEXT", 7);
}

bool IsBodyBonnetDemo(const ValveSpec& spec)
{
    return spec.bom.size() == 2
        && spec.bom[0].itemNo == "1"
        && spec.bom[1].itemNo == "2";
}

bool IsValveCoverDemo(const ValveSpec& spec)
{
    return spec.profileId == "valve_cover_od90_demo"
        || (spec.bom.size() == 1 && spec.bom[0].description == "Valve Cover");
}

void WriteBodyBonnetAssemblyView(DL_Dxf& dxf, DL_WriterA& dw, const ValveSpec& spec)
{
    const double len = spec.DimensionValue("face_to_face", 464.0);
    const double bore = spec.DimensionValue("nominal_bore", 46.04);
    const double flangeR = spec.DimensionValue("end_flange_od", 187.0) * 0.5;
    const double flangeT = spec.DimensionValue("end_flange_thickness", 42.0);
    const double bodyH = spec.DimensionValue("body_height", 170.0);

    const double x0 = -len * 0.5;
    const double x1 = len * 0.5;
    const double bodyTop = bodyH * 0.50;
    const double bodyBot = -bodyH * 0.50;
    const double splitX = 42.0;

    Text(dxf, dw, { -235.0, 214.0 }, "BODY + BONNET DEMO SECTION", 5.0, "TEXT", 7);
    Text(dxf, dw, { -235.0, 204.0 }, "Body hatch /, Bonnet hatch \\", 3.6, "TEXT", 7);

    Line(dxf, dw, { x0 - 22.0, 0.0 }, { x1 + 22.0, 0.0 }, "CENTER", 4);
    Line(dxf, dw, { splitX, bodyBot - 38.0 }, { splitX, bodyTop + 46.0 }, "CENTER", 4);

    Rect(dxf, dw, x0, flangeR, flangeT, flangeR * 2.0, "OUTLINE", 1);
    Rect(dxf, dw, x0 + 7.0, flangeR * 0.67, 8.0, flangeR * 1.34, "OUTLINE", 1);
    Rect(dxf, dw, x1 - flangeT, flangeR, flangeT, flangeR * 2.0, "OUTLINE", 4);
    Rect(dxf, dw, x1 - 15.0, flangeR * 0.67, 8.0, flangeR * 1.34, "OUTLINE", 4);

    Polyline(dxf, dw, {
        { x0 + flangeT, 52.0 }, { -138.0, 52.0 }, { -78.0, bodyTop },
        { -20.0, bodyTop }, { -18.0, 54.0 }, { splitX, 54.0 },
        { splitX, -52.0 }, { 16.0, -52.0 }, { 16.0, -78.0 },
        { 58.0, -96.0 }, { 58.0, -118.0 }, { -118.0, -118.0 },
        { -118.0, -104.0 }, { -170.0, -104.0 }, { -170.0, -52.0 },
        { x0 + flangeT, -52.0 }
        }, true, "OUTLINE", 1);
    HatchBand(dxf, dw, x0 + flangeT + 6.0, 34.0, -75.0, bodyTop - 3.0,
        9.0, HatchSlope::Slash, 1);
    HatchBand(dxf, dw, -68.0, 34.0, 24.0, bodyTop - 3.0,
        9.0, HatchSlope::Slash, 1);
    HatchBand(dxf, dw, -170.0, bodyBot + 3.0, 20.0, -34.0,
        9.0, HatchSlope::Slash, 1);

    Polyline(dxf, dw, {
        { splitX, 54.0 }, { 70.0, 54.0 }, { 91.0, bodyTop },
        { 138.0, bodyTop }, { 138.0, 72.0 }, { 168.0, 72.0 },
        { 184.0, 52.0 }, { x1 - flangeT, 52.0 },
        { x1 - flangeT, flangeR }, { x1, flangeR },
        { x1, -flangeR }, { x1 - flangeT, -flangeR },
        { x1 - flangeT, -52.0 }, { 184.0, -52.0 },
        { 168.0, -72.0 }, { 138.0, -72.0 },
        { 138.0, -bodyTop }, { 91.0, -bodyTop },
        { 70.0, -54.0 }, { splitX, -54.0 }
        }, true, "OUTLINE", 4);
    HatchBand(dxf, dw, 56.0, 34.0, 128.0, bodyTop - 3.0,
        9.0, HatchSlope::BackSlash, 4);
    HatchBand(dxf, dw, 134.0, 34.0, x1 - 6.0, flangeR - 3.0,
        9.0, HatchSlope::BackSlash, 4);
    HatchBand(dxf, dw, 56.0, -bodyTop + 3.0, 128.0, -34.0,
        9.0, HatchSlope::BackSlash, 4);
    HatchBand(dxf, dw, 134.0, -flangeR + 3.0, x1 - 6.0, -34.0,
        9.0, HatchSlope::BackSlash, 4);

    Line(dxf, dw, { x0 - 18.0, bore * 0.5 }, { x1 + 18.0, bore * 0.5 }, "OUTLINE", 7);
    Line(dxf, dw, { x0 - 18.0, -bore * 0.5 }, { x1 + 18.0, -bore * 0.5 }, "OUTLINE", 7);

    Line(dxf, dw, { splitX, 54.0 }, { splitX, -52.0 }, "OUTLINE", 5);
    Text(dxf, dw, { splitX + 8.0, bodyTop + 8.0 }, "joint", 2.8, "TEXT", 7);

    Leader(dxf, dw, { -118.0, 62.0 }, { -180.0, 134.0 }, "1");
    Leader(dxf, dw, { 122.0, 62.0 }, { 190.0, 138.0 }, "2");
    DimLinear(dxf, dw, { x0, bodyBot - 38.0 }, { x1, bodyBot - 38.0 },
        bodyBot - 64.0, true, "464");
    DimLinear(dxf, dw, { x1 + 24.0, -flangeR }, { x1 + 24.0, flangeR },
        x1 + 50.0, false, "OD " + std::to_string(static_cast<int>(flangeR * 2.0)));
    DimLinear(dxf, dw, { -bore * 0.5, -34.0 }, { bore * 0.5, -34.0 },
        -48.0, true, "BORE");
}

void WriteBodyBonnetProjectionViews(DL_Dxf& dxf, DL_WriterA& dw, const ValveSpec& spec)
{
    const double len = spec.DimensionValue("face_to_face", 464.0);
    const double bore = spec.DimensionValue("nominal_bore", 46.04);
    const double flangeR = spec.DimensionValue("end_flange_od", 187.0) * 0.5;
    const double flangeT = spec.DimensionValue("end_flange_thickness", 42.0);
    const double bcd = spec.DimensionValue("bolt_circle_diameter", 151.0) * 0.5;
    const double bodyW = spec.DimensionValue("body_width", 145.0);

    const Pt plan = { -350.0, 112.0 };
    const double ps = 0.40;
    Text(dxf, dw, { plan.x - 78.0, plan.y + 48.0 }, "TOP PROJECTION", 3.6, "TEXT", 7);
    RectMapped(dxf, dw, plan, ps, -len * 0.5, bodyW * 0.34,
        len * 0.5 + 42.0, bodyW * 0.68, "OUTLINE", 1);
    RectMapped(dxf, dw, plan, ps, 38.0, bodyW * 0.34,
        len * 0.5 - 38.0, bodyW * 0.68, "OUTLINE", 4);
    RectMapped(dxf, dw, plan, ps, -len * 0.5, flangeR,
        flangeT, flangeR * 2.0, "OUTLINE", 1);
    RectMapped(dxf, dw, plan, ps, len * 0.5 - flangeT, flangeR,
        flangeT, flangeR * 2.0, "OUTLINE", 4);
    RectMapped(dxf, dw, plan, ps, -72.0, bodyW * 0.48,
        114.0, bodyW * 0.96, "OUTLINE", 1);
    RectMapped(dxf, dw, plan, ps, 38.0, bodyW * 0.48,
        126.0, bodyW * 0.96, "OUTLINE", 4);
    CircleMapped(dxf, dw, plan, ps, { -28.0, 0.0 }, 48.0, "OUTLINE", 1);
    CircleMapped(dxf, dw, plan, ps, { 92.0, 0.0 }, 48.0, "OUTLINE", 4);
    CircleMapped(dxf, dw, plan, ps, { 0.0, 0.0 }, bore * 0.5, "CENTER", 4);
    LineMapped(dxf, dw, plan, ps, { -len * 0.5 - 20.0, 0.0 },
        { len * 0.5 + 20.0, 0.0 }, "CENTER", 4);
    LineMapped(dxf, dw, plan, ps, { 0.0, -bodyW * 0.78 },
        { 0.0, bodyW * 0.78 }, "CENTER", 4);

    const Pt end = { -352.0, -60.0 };
    const double es = 0.62;
    Text(dxf, dw, { end.x - 73.0, end.y + 74.0 }, "END PROJECTION", 3.6, "TEXT", 7);
    CircleMapped(dxf, dw, end, es, { 0.0, 0.0 }, flangeR, "OUTLINE", 7);
    CircleMapped(dxf, dw, end, es, { 0.0, 0.0 }, bcd, "CENTER", 4);
    CircleMapped(dxf, dw, end, es, { 0.0, 0.0 }, bore * 0.5, "OUTLINE", 7);
    CircleMapped(dxf, dw, end, es, { 0.0, 0.0 }, flangeR * 0.70, "OUTLINE", 7);
    LineMapped(dxf, dw, end, es, { -flangeR - 15.0, 0.0 },
        { flangeR + 15.0, 0.0 }, "CENTER", 4);
    LineMapped(dxf, dw, end, es, { 0.0, -flangeR - 15.0 },
        { 0.0, flangeR + 15.0 }, "CENTER", 4);
    for (int i = 0; i < 8; ++i) {
        const double a = 2.0 * M_PI * static_cast<double>(i) / 8.0;
        CircleMapped(dxf, dw, end, es,
            { std::cos(a) * bcd, std::sin(a) * bcd }, 4.0, "OUTLINE", 7);
    }
}

void WriteValveCoverDrawing(DL_Dxf& dxf, DL_WriterA& dw, const ValveSpec& spec)
{
    const double od = spec.DimensionValue("cover_outer_diameter", 90.0);
    const double totalH = spec.DimensionValue("cover_total_height", 35.5);
    const double flangeH = spec.DimensionValue("cover_flange_height", 23.0);
    const double counterboreDepth = spec.DimensionValue("cover_top_recess_depth", 10.0);
    const double bossD = spec.DimensionValue("cover_center_boss_diameter", 31.0);
    const double boreD = spec.DimensionValue("cover_center_bore_diameter", 21.0);
    const double boreEntryDepth = spec.DimensionValue("cover_center_bore_entry_depth", 3.0);
    const double lowerGrooveD = spec.DimensionValue("cover_lower_groove_diameter", 26.2);
    const double lowerGrooveHeight = spec.DimensionValue("cover_lower_groove_height", 4.5);
    const double lowerBoreHeight = spec.DimensionValue("cover_lower_bore_height", 18.0);
    const double padD = spec.DimensionValue("cover_center_pad_diameter", 65.0);
    const double bossH = spec.DimensionValue("cover_boss_height", 18.0);
    const double thruD = spec.DimensionValue("cover_through_hole_diameter", 12.0);
    const double thruCounterD = spec.DimensionValue("cover_through_counterbore_diameter", 18.0);
    const double tappedD = spec.DimensionValue("cover_tapped_hole_diameter", 10.0);
    const double tappedDepth = spec.DimensionValue("cover_tapped_hole_depth", 15.0);
    const int thruCount = std::max(1, static_cast<int>(
        std::round(spec.DimensionValue("cover_through_hole_count", 4.0))));
    const int tappedCount = std::max(1, static_cast<int>(
        std::round(spec.DimensionValue("cover_tapped_hole_count", 2.0))));
    const double pitchD = spec.DimensionValue("cover_bolt_circle_diameter", 65.0);

    const double outerR = od * 0.5;
    const double flangeBottom = totalH - flangeH;
    const double bossR = bossD * 0.5;
    const double boreR = boreD * 0.5;
    const double padR = padD * 0.5;
    const double pitchR = pitchD * 0.5;
    const double recessBottom = totalH - counterboreDepth;
    const double entryBottom = recessBottom - boreEntryDepth;
    const double grooveBottom = entryBottom - lowerGrooveHeight;
    const double lowerGrooveR = lowerGrooveD * 0.5;

    Text(dxf, dw, { -235.0, 214.0 }, "VALVE COVER TRUE GEOMETRY DXF", 5.0, "TEXT", 7);
    Text(dxf, dw, { -235.0, 204.0 }, "Section and top view use the same dimensions as STEP generation", 3.4, "TEXT", 7);

    const Pt sec = { -205.0, 78.0 };
    const double ss = 2.25;
    auto S = [&](double x, double z) { return Map({ x, z }, sec, ss); };
    auto SL = [&](double x1, double z1, double x2, double z2,
                  const std::string& layer = "OUTLINE", int color = 7) {
        Line(dxf, dw, S(x1, z1), S(x2, z2), layer, color);
    };
    auto SPL = [&](const std::vector<Pt>& pts, bool closed,
                   const std::string& layer = "OUTLINE", int color = 7) {
        std::vector<Pt> mapped;
        mapped.reserve(pts.size());
        for (const auto& p : pts) mapped.push_back(S(p.x, p.y));
        Polyline(dxf, dw, mapped, closed, layer, color);
    };

    Text(dxf, dw, { sec.x - 86.0, sec.y + (totalH + 13.0) * ss },
        "SECTION A-A THROUGH OD12 HOLES", 3.6, "TEXT", 7);

    // Exact section of the current STEP construction:
    // OD90 flange from z=12.5 to 35.5, OD31 lower boss from z=0 to 12.5.
    SPL({
        { -outerR, totalH }, { outerR, totalH },
        { outerR, flangeBottom }, { bossR, flangeBottom },
        { bossR, 0.0 },
        { -bossR, 0.0 }, { -bossR, flangeBottom },
        { -outerR, flangeBottom }
        }, true);

    // Center bore stack: D31 H10, D21 H3, D26.2 H4.5, D21 H18.
    SL(-bossR, recessBottom, -bossR, totalH);
    SL(bossR, recessBottom, bossR, totalH);
    SL(-bossR, recessBottom, -boreR, recessBottom);
    SL(boreR, recessBottom, bossR, recessBottom);
    SL(-boreR, entryBottom, -boreR, recessBottom);
    SL(boreR, entryBottom, boreR, recessBottom);
    SL(-lowerGrooveR, grooveBottom, -lowerGrooveR, entryBottom);
    SL(lowerGrooveR, grooveBottom, lowerGrooveR, entryBottom);
    SL(-boreR, 0.0, -boreR, grooveBottom);
    SL(boreR, 0.0, boreR, grooveBottom);
    SL(-lowerGrooveR, entryBottom, -boreR, entryBottom);
    SL(boreR, entryBottom, lowerGrooveR, entryBottom);
    SL(-lowerGrooveR, grooveBottom, -boreR, grooveBottom);
    SL(boreR, grooveBottom, lowerGrooveR, grooveBottom);

    const double sectionHoleX = pitchR;
    for (double x : { -sectionHoleX, sectionHoleX }) {
        SL(x - thruD * 0.5, flangeBottom, x - thruD * 0.5, totalH);
        SL(x + thruD * 0.5, flangeBottom, x + thruD * 0.5, totalH);
        SL(x - thruCounterD * 0.5, totalH - counterboreDepth,
            x - thruCounterD * 0.5, totalH);
        SL(x + thruCounterD * 0.5, totalH - counterboreDepth,
            x + thruCounterD * 0.5, totalH);
        SL(x - thruCounterD * 0.5, totalH - counterboreDepth,
            x + thruCounterD * 0.5, totalH - counterboreDepth);
    }

    HatchBand(dxf, dw, S(-outerR + 1.0, flangeBottom + 1.0).x,
        S(-outerR + 1.0, flangeBottom + 1.0).y,
        S(-sectionHoleX - thruCounterD * 0.5 - 1.0, totalH - 1.0).x,
        S(-sectionHoleX - thruCounterD * 0.5 - 1.0, totalH - 1.0).y,
        8.0, HatchSlope::Slash, 8);
    HatchBand(dxf, dw, S(-sectionHoleX + thruCounterD * 0.5 + 1.0, flangeBottom + 1.0).x,
        S(-sectionHoleX + thruCounterD * 0.5 + 1.0, flangeBottom + 1.0).y,
        S(-bossR - 1.0, totalH - 1.0).x,
        S(-bossR - 1.0, totalH - 1.0).y, 8.0, HatchSlope::Slash, 8);
    HatchBand(dxf, dw, S(bossR + 1.0, flangeBottom + 1.0).x,
        S(bossR + 1.0, flangeBottom + 1.0).y,
        S(sectionHoleX - thruCounterD * 0.5 - 1.0, totalH - 1.0).x,
        S(sectionHoleX - thruCounterD * 0.5 - 1.0, totalH - 1.0).y,
        8.0, HatchSlope::Slash, 8);
    HatchBand(dxf, dw, S(sectionHoleX + thruCounterD * 0.5 + 1.0, flangeBottom + 1.0).x,
        S(sectionHoleX + thruCounterD * 0.5 + 1.0, flangeBottom + 1.0).y,
        S(outerR - 1.0, totalH - 1.0).x,
        S(outerR - 1.0, totalH - 1.0).y, 8.0, HatchSlope::Slash, 8);
    HatchBand(dxf, dw, S(-bossR + 1.0, 0.8).x,
        S(-bossR + 1.0, 0.8).y,
        S(-boreR - 1.0, flangeBottom - 0.8).x,
        S(-boreR - 1.0, flangeBottom - 0.8).y, 8.0, HatchSlope::Slash, 8);
    HatchBand(dxf, dw, S(boreR + 1.0, 0.8).x,
        S(boreR + 1.0, 0.8).y,
        S(bossR - 1.0, flangeBottom - 0.8).x,
        S(bossR - 1.0, flangeBottom - 0.8).y, 8.0, HatchSlope::Slash, 8);

    SL(-outerR - 7.0, 0.0, outerR + 7.0, 0.0, "CENTER", 4);
    SL(0.0, -4.0, 0.0, totalH + 5.0, "CENTER", 4);
    DimLinear(dxf, dw, S(-outerR, totalH + 7.0), S(outerR, totalH + 7.0),
        S(0.0, totalH + 14.0).y, true, "OD90");
    DimLinear(dxf, dw, S(outerR + 8.0, 0.0), S(outerR + 8.0, totalH),
        S(outerR + 18.0, 0.0).x, false, "35.5");
    DimLinear(dxf, dw, S(outerR + 20.0, flangeBottom), S(outerR + 20.0, totalH),
        S(outerR + 30.0, 0.0).x, false, "23");
    DimLinear(dxf, dw, S(-bossR - 7.0, recessBottom), S(-bossR - 7.0, totalH),
        S(-bossR - 16.0, 0.0).x, false, "10");
    DimLinear(dxf, dw, S(-bossR, -5.0), S(bossR, -5.0),
        S(0.0, -11.0).y, true, "OD31");
    Text(dxf, dw, S(-31.0, recessBottom + 3.0), "D31 H10", 2.7, "TEXT", 7);
    Text(dxf, dw, S(-31.0, entryBottom + 1.0), "D21 H3", 2.7, "TEXT", 7);
    Text(dxf, dw, S(lowerGrooveR + 4.0, grooveBottom + 1.5), "D26.2 H4.5", 2.7, "TEXT", 7);
    Text(dxf, dw, S(lowerGrooveR + 4.0, lowerBoreHeight * 0.5), "D21 H18", 2.7, "TEXT", 7);
    Text(dxf, dw, S(sectionHoleX + 12.0, totalH - 5.0), "D18 CBORE H10", 2.4, "TEXT", 7);
    Text(dxf, dw, S(sectionHoleX + 12.0, flangeBottom + 2.0), "D12 THRU", 2.4, "TEXT", 7);

    const Pt top = { -190.0, -118.0 };
    const double ts = 2.15;
    Text(dxf, dw, { top.x - 76.0, top.y + outerR * ts + 26.0 }, "TOP VIEW", 3.6, "TEXT", 7);
    CircleMapped(dxf, dw, top, ts, { 0.0, 0.0 }, outerR);
    CircleMapped(dxf, dw, top, ts, { 0.0, 0.0 }, padR);
    CircleMapped(dxf, dw, top, ts, { 0.0, 0.0 }, bossR);
    CircleMapped(dxf, dw, top, ts, { 0.0, 0.0 }, boreR);
    CircleMapped(dxf, dw, top, ts, { 0.0, 0.0 }, pitchR, "CENTER", 4);
    LineMapped(dxf, dw, top, ts, { -outerR - 8.0, 0.0 }, { outerR + 8.0, 0.0 }, "CENTER", 4);
    LineMapped(dxf, dw, top, ts, { 0.0, -outerR - 8.0 }, { 0.0, outerR + 8.0 }, "CENTER", 4);

    for (int i = 0; i < thruCount; ++i) {
        const double a = M_PI * 0.25 + 2.0 * M_PI * static_cast<double>(i) /
            static_cast<double>(thruCount);
        const Pt c = { std::cos(a) * pitchR, std::sin(a) * pitchR };
        CircleMapped(dxf, dw, top, ts, c, thruD * 0.5);
        CircleMapped(dxf, dw, top, ts, c, thruCounterD * 0.5);
        LineMapped(dxf, dw, top, ts, { c.x - 8.0, c.y - 8.0 },
            { c.x + 8.0, c.y + 8.0 }, "CENTER", 4);
        LineMapped(dxf, dw, top, ts, { c.x - 8.0, c.y + 8.0 },
            { c.x + 8.0, c.y - 8.0 }, "CENTER", 4);
    }

    for (int i = 0; i < tappedCount; ++i) {
        const double a = 2.0 * M_PI * static_cast<double>(i) /
            static_cast<double>(tappedCount);
        const Pt c = { std::cos(a) * pitchR, std::sin(a) * pitchR };
        CircleMapped(dxf, dw, top, ts, c, tappedD * 0.43, "OUTLINE", 7);
        CircleMapped(dxf, dw, top, ts, c, tappedD * 0.5, "HIDDEN", 8);
    }

    Text(dxf, dw, { top.x + 70.0, top.y + 76.0 }, "4-OD12 THRU", 2.8, "TEXT", 7);
    Text(dxf, dw, { top.x + 70.0, top.y + 66.0 }, "OD18 CBORE", 2.8, "TEXT", 7);
    Text(dxf, dw, { top.x + 70.0, top.y + 50.0 }, "2-M10-6H DP15", 2.8, "TEXT", 7);
    Text(dxf, dw, { top.x - 20.0, top.y + 6.0 }, "OD65", 2.5, "TEXT", 7);
    DimLinear(dxf, dw, Map({ -outerR, -outerR - 10.0 }, top, ts),
        Map({ outerR, -outerR - 10.0 }, top, ts),
        top.y + (-outerR - 19.0) * ts, true, "OD90");
}

void WriteAssemblyView(DL_Dxf& dxf, DL_WriterA& dw, const ValveSpec& spec)
{
    const double len = spec.DimensionValue("face_to_face", 464.0);
    const double bore = spec.DimensionValue("nominal_bore", 46.04);
    const double flangeR = spec.DimensionValue("end_flange_od", 187.0) * 0.5;
    const double flangeT = spec.DimensionValue("end_flange_thickness", 42.0);
    const double bodyH = spec.DimensionValue("body_height", 170.0);
    const double stemD = spec.DimensionValue("stem_diameter", 42.0);
    const double ballR = spec.DimensionValue("ball_diameter", 92.0) * 0.5;

    const double x0 = -len * 0.5;
    const double x1 = len * 0.5;
    const double bodyTop = bodyH * 0.50;
    const double bodyBot = -bodyH * 0.50;
    const double shoulderX = 132.0;
    const double chamberX = 78.0;

    Text(dxf, dw, { -235.0, 214.0 }, "A-A SECTIONAL ASSEMBLY VIEW", 5.0, "TEXT", 7);
    Text(dxf, dw, { -235.0, 204.0 }, spec.title + "  " + spec.model, 3.8, "TEXT", 7);

    Line(dxf, dw, { x0 - 22.0, 0.0 }, { x1 + 22.0, 0.0 }, "CENTER", 4);
    Line(dxf, dw, { 0.0, bodyBot - 76.0 }, { 0.0, 220.0 }, "CENTER", 4);

    Rect(dxf, dw, x0, flangeR, flangeT, flangeR * 2.0, "OUTLINE", 7);
    Rect(dxf, dw, x1 - flangeT, flangeR, flangeT, flangeR * 2.0, "OUTLINE", 7);
    Rect(dxf, dw, x0 + 7.0, flangeR * 0.67, 8.0, flangeR * 1.34, "OUTLINE", 7);
    Rect(dxf, dw, x1 - 15.0, flangeR * 0.67, 8.0, flangeR * 1.34, "OUTLINE", 7);
    Line(dxf, dw, { x0 + flangeT, flangeR }, { x0 + flangeT, -flangeR }, "OUTLINE", 7);
    Line(dxf, dw, { x1 - flangeT, flangeR }, { x1 - flangeT, -flangeR }, "OUTLINE", 7);

    Polyline(dxf, dw, {
        { x0 + flangeT, 52.0 }, { -shoulderX, 52.0 },
        { -chamberX, bodyTop }, { chamberX, bodyTop },
        { shoulderX, 52.0 }, { x1 - flangeT, 52.0 },
        { x1 - flangeT, -52.0 }, { shoulderX, -52.0 },
        { chamberX, bodyBot }, { -chamberX, bodyBot },
        { -shoulderX, -52.0 }, { x0 + flangeT, -52.0 }
        }, true, "OUTLINE", 7);

    HatchBand(dxf, dw, x0 + flangeT + 6.0, 34.0, -70.0, bodyTop - 3.0);
    HatchBand(dxf, dw, 70.0, 34.0, x1 - flangeT - 6.0, bodyTop - 3.0);
    HatchBand(dxf, dw, x0 + flangeT + 6.0, bodyBot + 3.0, -70.0, -34.0);
    HatchBand(dxf, dw, 70.0, bodyBot + 3.0, x1 - flangeT - 6.0, -34.0);

    Line(dxf, dw, { x0 - 18.0, bore * 0.5 }, { x1 + 18.0, bore * 0.5 }, "OUTLINE", 7);
    Line(dxf, dw, { x0 - 18.0, -bore * 0.5 }, { x1 + 18.0, -bore * 0.5 }, "OUTLINE", 7);
    Circle(dxf, dw, { 0.0, 0.0 }, ballR, "OUTLINE", 7);
    Arc(dxf, dw, { 0.0, 0.0 }, ballR + 7.0, 30.0, 150.0, "HIDDEN", 8);
    Arc(dxf, dw, { 0.0, 0.0 }, ballR + 7.0, 210.0, 330.0, "HIDDEN", 8);
    Line(dxf, dw, { -ballR - 5.0, bore * 0.5 }, { ballR + 5.0, bore * 0.5 }, "CENTER", 4);
    Line(dxf, dw, { -ballR - 5.0, -bore * 0.5 }, { ballR + 5.0, -bore * 0.5 }, "CENTER", 4);

    Rect(dxf, dw, -70.0, 42.0, 28.0, 84.0, "OUTLINE", 7);
    Rect(dxf, dw, 42.0, 42.0, 28.0, 84.0, "OUTLINE", 7);
    Rect(dxf, dw, -52.0, 31.0, 10.0, 62.0, "OUTLINE", 7);
    Rect(dxf, dw, 42.0, 31.0, 10.0, 62.0, "OUTLINE", 7);
    Circle(dxf, dw, { -59.0, 0.0 }, 29.0, "HIDDEN", 8);
    Circle(dxf, dw, { 59.0, 0.0 }, 29.0, "HIDDEN", 8);

    Polyline(dxf, dw, {
        { -61.0, bodyTop }, { 61.0, bodyTop }, { 47.0, 122.0 },
        { 31.0, 122.0 }, { 31.0, 172.0 }, { -31.0, 172.0 },
        { -31.0, 122.0 }, { -47.0, 122.0 }
        }, true, "OUTLINE", 7);
    HatchBand(dxf, dw, -56.0, bodyTop + 4.0, -33.0, 118.0, 8.0);
    HatchBand(dxf, dw, 33.0, bodyTop + 4.0, 56.0, 118.0, 8.0);
    Rect(dxf, dw, -stemD * 0.5, 178.0, stemD, 108.0, "OUTLINE", 7);
    Rect(dxf, dw, -60.0, 207.0, 120.0, 18.0, "OUTLINE", 7);
    Rect(dxf, dw, -36.0, 190.0, 72.0, 16.0, "OUTLINE", 7);
    Line(dxf, dw, { -stemD * 0.5, 0.0 }, { -stemD * 0.5, 218.0 }, "OUTLINE", 7);
    Line(dxf, dw, { stemD * 0.5, 0.0 }, { stemD * 0.5, 218.0 }, "OUTLINE", 7);
    Rect(dxf, dw, -29.0, 166.0, 58.0, 8.0, "HATCH", 8);
    Rect(dxf, dw, -28.0, 152.0, 56.0, 7.0, "HATCH", 8);

    Rect(dxf, dw, -46.0, bodyBot - 10.0, 92.0, 16.0, "OUTLINE", 7);
    Rect(dxf, dw, -70.0, bodyBot - 98.0, 18.0, 88.0, "OUTLINE", 7);
    Rect(dxf, dw, 52.0, bodyBot - 98.0, 18.0, 88.0, "OUTLINE", 7);
    Rect(dxf, dw, -92.0, bodyBot - 108.0, 62.0, 10.0, "OUTLINE", 7);
    Rect(dxf, dw, 30.0, bodyBot - 108.0, 62.0, 10.0, "OUTLINE", 7);

    for (double y : { -58.0, 58.0 }) {
        Circle(dxf, dw, { x0 + 21.0, y }, 4.4, "OUTLINE", 7);
        Circle(dxf, dw, { x1 - 21.0, y }, 4.4, "OUTLINE", 7);
        Rect(dxf, dw, x0 + 28.0, y + 6.0, 14.0, 12.0, "OUTLINE", 7);
        Rect(dxf, dw, x1 - 42.0, y + 6.0, 14.0, 12.0, "OUTLINE", 7);
    }
    for (int i = 0; i < 8; ++i) {
        const double a = 2.0 * M_PI * static_cast<double>(i) / 8.0;
        const double bx = std::cos(a) * 46.0;
        const double by = 207.0 + std::sin(a) * 9.0;
        Circle(dxf, dw, { bx, by }, 2.2, "OUTLINE", 7);
    }

    DimLinear(dxf, dw, { x0, bodyBot - 116.0 }, { x1, bodyBot - 116.0 },
        bodyBot - 142.0, true, "464");
    DimLinear(dxf, dw, { x1 + 24.0, -flangeR }, { x1 + 24.0, flangeR },
        x1 + 50.0, false, "OD " + std::to_string(static_cast<int>(flangeR * 2.0)));
    DimLinear(dxf, dw, { -stemD * 0.5, 226.0 }, { stemD * 0.5, 226.0 },
        238.0, true, "42");
    DimLinear(dxf, dw, { -bore * 0.5, -34.0 }, { bore * 0.5, -34.0 },
        -48.0, true, "BORE");

    Leader(dxf, dw, { -15.0, 0.0 }, { -122.0, 110.0 }, "4");
    Leader(dxf, dw, { 0.0, 150.0 }, { -95.0, 175.0 }, "5");
    Leader(dxf, dw, { -55.0, 103.0 }, { -150.0, 165.0 }, "2");
    Leader(dxf, dw, { 52.0, 8.0 }, { 155.0, 117.0 }, "7");
    Leader(dxf, dw, { x1 - 22.0, 58.0 }, { 205.0, 142.0 }, "23");
    Leader(dxf, dw, { x1 - 36.0, 64.0 }, { 235.0, 128.0 }, "24");
    Leader(dxf, dw, { -61.0, bodyBot - 54.0 }, { -137.0, -125.0 }, "37");
    Leader(dxf, dw, { -54.0, bodyBot - 10.0 }, { -145.0, -88.0 }, "6");

    Text(dxf, dw, { -55.0, 128.0 }, "A", 4.5, "TEXT", 7);
    Text(dxf, dw, { 81.0, 12.0 }, "B", 4.5, "TEXT", 7);
    Text(dxf, dw, { -12.0, 58.0 }, "C", 4.5, "TEXT", 7);
    Text(dxf, dw, { 165.0, 74.0 }, "D", 4.5, "TEXT", 7);
}

void WriteProjectionViews(DL_Dxf& dxf, DL_WriterA& dw, const ValveSpec& spec)
{
    const double len = spec.DimensionValue("face_to_face", 464.0);
    const double bore = spec.DimensionValue("nominal_bore", 46.04);
    const double flangeR = spec.DimensionValue("end_flange_od", 187.0) * 0.5;
    const double flangeT = spec.DimensionValue("end_flange_thickness", 42.0);
    const double bcd = spec.DimensionValue("bolt_circle_diameter", 151.0) * 0.5;
    const double bodyW = spec.DimensionValue("body_width", 145.0);
    const double bodyH = spec.DimensionValue("body_height", 170.0);

    const Pt plan = { -350.0, 116.0 };
    const double ps = 0.38;
    Text(dxf, dw, { plan.x - 82.0, plan.y + 48.0 }, "TOP PROJECTION", 3.6, "TEXT", 7);
    RectMapped(dxf, dw, plan, ps, -len * 0.5, bodyW * 0.34,
        len, bodyW * 0.68, "OUTLINE", 7);
    RectMapped(dxf, dw, plan, ps, -len * 0.5, flangeR,
        flangeT, flangeR * 2.0, "OUTLINE", 7);
    RectMapped(dxf, dw, plan, ps, len * 0.5 - flangeT, flangeR,
        flangeT, flangeR * 2.0, "OUTLINE", 7);
    RectMapped(dxf, dw, plan, ps, -78.0, bodyW * 0.50,
        156.0, bodyW, "OUTLINE", 7);
    RectMapped(dxf, dw, plan, ps, -46.0, bodyW * 0.22,
        92.0, bodyW * 0.44, "OUTLINE", 7);
    CircleMapped(dxf, dw, plan, ps, { 0.0, 0.0 }, 52.0, "OUTLINE", 7);
    CircleMapped(dxf, dw, plan, ps, { 0.0, 0.0 }, 18.0, "CENTER", 4);
    LineMapped(dxf, dw, plan, ps, { -len * 0.5 - 20.0, 0.0 },
        { len * 0.5 + 20.0, 0.0 }, "CENTER", 4);
    LineMapped(dxf, dw, plan, ps, { 0.0, -bodyW * 0.78 },
        { 0.0, bodyW * 0.78 }, "CENTER", 4);
    RectMapped(dxf, dw, plan, ps, 58.0, -bodyW * 0.55,
        92.0, 30.0, "OUTLINE", 7);
    for (int i = 0; i < 8; ++i) {
        const double a = 2.0 * M_PI * static_cast<double>(i) / 8.0;
        CircleMapped(dxf, dw, plan, ps,
            { std::cos(a) * 118.0, std::sin(a) * 42.0 }, 5.0, "OUTLINE", 7);
    }

    const Pt end = { -352.0, -28.0 };
    const double es = 0.62;
    Text(dxf, dw, { end.x - 73.0, end.y + 74.0 }, "END PROJECTION", 3.6, "TEXT", 7);
    CircleMapped(dxf, dw, end, es, { 0.0, 0.0 }, flangeR, "OUTLINE", 7);
    CircleMapped(dxf, dw, end, es, { 0.0, 0.0 }, bcd, "CENTER", 4);
    CircleMapped(dxf, dw, end, es, { 0.0, 0.0 }, bore * 0.5, "OUTLINE", 7);
    CircleMapped(dxf, dw, end, es, { 0.0, 0.0 }, flangeR * 0.70, "OUTLINE", 7);
    LineMapped(dxf, dw, end, es, { -flangeR - 15.0, 0.0 },
        { flangeR + 15.0, 0.0 }, "CENTER", 4);
    LineMapped(dxf, dw, end, es, { 0.0, -flangeR - 15.0 },
        { 0.0, flangeR + 15.0 }, "CENTER", 4);
    for (int i = 0; i < 8; ++i) {
        const double a = 2.0 * M_PI * static_cast<double>(i) / 8.0;
        CircleMapped(dxf, dw, end, es,
            { std::cos(a) * bcd, std::sin(a) * bcd }, 4.0, "OUTLINE", 7);
    }
    Text(dxf, dw, { end.x - 40.0, end.y - 76.0 }, "8x stud holes on B.C.", 2.8, "TEXT", 7);

    const Pt side = { -350.0, -160.0 };
    const double ss = 0.36;
    Text(dxf, dw, { side.x - 72.0, side.y + 58.0 }, "SIDE PROJECTION", 3.6, "TEXT", 7);
    RectMapped(dxf, dw, side, ss, -bodyH * 0.5, bodyW * 0.5,
        bodyH, bodyW, "OUTLINE", 7);
    RectMapped(dxf, dw, side, ss, -bodyH * 0.65, bodyW * 0.62,
        bodyH * 1.3, 22.0, "OUTLINE", 7);
    RectMapped(dxf, dw, side, ss, -34.0, bodyW * 1.02,
        68.0, 112.0, "OUTLINE", 7);
    RectMapped(dxf, dw, side, ss, -65.0, bodyW * 1.70,
        130.0, 16.0, "OUTLINE", 7);
    CircleMapped(dxf, dw, side, ss, { 0.0, bodyW * 1.33 }, 26.0, "OUTLINE", 7);
    CircleMapped(dxf, dw, side, ss, { 98.0, bodyW * 1.43 }, 70.0, "OUTLINE", 7);
    LineMapped(dxf, dw, side, ss, { 38.0, bodyW * 1.43 },
        { 158.0, bodyW * 1.43 }, "CENTER", 4);
    for (int i = 0; i < 3; ++i) {
        const double a = 2.0 * M_PI * static_cast<double>(i) / 3.0;
        LineMapped(dxf, dw, side, ss, { 98.0, bodyW * 1.43 },
            { 98.0 + std::cos(a) * 62.0,
              bodyW * 1.43 + std::sin(a) * 62.0 }, "OUTLINE", 7);
    }
    RectMapped(dxf, dw, side, ss, -66.0, -bodyW * 0.70,
        18.0, 88.0, "OUTLINE", 7);
    RectMapped(dxf, dw, side, ss, 48.0, -bodyW * 0.70,
        18.0, 88.0, "OUTLINE", 7);
    LineMapped(dxf, dw, side, ss, { -bodyH * 0.75, 0.0 },
        { bodyH * 0.75, 0.0 }, "CENTER", 4);
}

void WriteDetailViews(DL_Dxf& dxf, DL_WriterA& dw)
{
    Rect(dxf, dw, -235.0, -210.0, 145.0, 62.0, "OUTLINE", 7);
    Text(dxf, dw, { -232.0, -222.0 }, "B - SEAT SEAL DETAIL", 3.4);
    Rect(dxf, dw, -222.0, -235.0, 116.0, 22.0, "OUTLINE", 7);
    Rect(dxf, dw, -206.0, -231.0, 19.0, 14.0, "HATCH", 8);
    Rect(dxf, dw, -181.0, -232.0, 12.0, 16.0, "OUTLINE", 7);
    Rect(dxf, dw, -162.0, -232.0, 12.0, 16.0, "OUTLINE", 7);
    Rect(dxf, dw, -137.0, -231.0, 22.0, 14.0, "HATCH", 8);
    Line(dxf, dw, { -216.0, -224.0 }, { -110.0, -224.0 }, "CENTER", 4);
    Bubble(dxf, dw, { -210.0, -251.0 }, "7-1");
    Bubble(dxf, dw, { -181.0, -251.0 }, "7-2");
    Bubble(dxf, dw, { -151.0, -251.0 }, "27");
    Bubble(dxf, dw, { -124.0, -251.0 }, "29");

    Rect(dxf, dw, -55.0, -210.0, 96.0, 62.0, "OUTLINE", 7);
    Text(dxf, dw, { -52.0, -222.0 }, "D - BODY SEAL DETAIL", 3.4);
    Polyline(dxf, dw, {
        { -42.0, -241.0 }, { -23.0, -241.0 }, { -23.0, -229.0 },
        { 24.0, -229.0 }, { 24.0, -216.0 }
        }, false, "OUTLINE", 7);
    Rect(dxf, dw, -20.0, -235.0, 14.0, 12.0, "HATCH", 8);
    Rect(dxf, dw, -3.0, -235.0, 10.0, 12.0, "OUTLINE", 7);
    Rect(dxf, dw, 10.0, -235.0, 10.0, 12.0, "OUTLINE", 7);
    Bubble(dxf, dw, { -27.0, -252.0 }, "12");
    Bubble(dxf, dw, { 1.0, -252.0 }, "13");
    Bubble(dxf, dw, { 28.0, -252.0 }, "14");

    Rect(dxf, dw, 68.0, -210.0, 112.0, 62.0, "OUTLINE", 7);
    Text(dxf, dw, { 71.0, -222.0 }, "C - ANTI-STATIC DETAIL", 3.4);
    Circle(dxf, dw, { 122.0, -232.0 }, 13.0, "OUTLINE", 7);
    Circle(dxf, dw, { 122.0, -232.0 }, 5.0, "OUTLINE", 7);
    Line(dxf, dw, { 89.0, -232.0 }, { 156.0, -232.0 }, "CENTER", 4);
    Line(dxf, dw, { 102.0, -244.0 }, { 142.0, -220.0 }, "HIDDEN", 8);
    Bubble(dxf, dw, { 93.0, -252.0 }, "33");
    Bubble(dxf, dw, { 122.0, -252.0 }, "34");
}

void WriteBom(DL_Dxf& dxf, DL_WriterA& dw, const ValveSpec& spec)
{
    const double x = 292.0;
    const double y = 220.0;
    const double row = 4.75;
    const double wItem = 18.0;
    const double wDesc = 95.0;
    const double wMat = 82.0;

    Rect(dxf, dw, x, y, wItem + wDesc + wMat, row * (spec.bom.size() + 1), "BOM", 3);
    Line(dxf, dw, { x + wItem, y }, { x + wItem, y - row * (spec.bom.size() + 1) }, "BOM", 3);
    Line(dxf, dw, { x + wItem + wDesc, y },
        { x + wItem + wDesc, y - row * (spec.bom.size() + 1) }, "BOM", 3);
    Text(dxf, dw, { x + 2.0, y - 3.6 }, "Item", 2.0, "BOM", 3);
    Text(dxf, dw, { x + wItem + 2.0, y - 3.6 }, "DESCRIPTION", 2.0, "BOM", 3);
    Text(dxf, dw, { x + wItem + wDesc + 2.0, y - 3.6 }, "MATERIAL", 2.0, "BOM", 3);

    for (size_t i = 0; i < spec.bom.size(); ++i) {
        const double yy = y - row * (static_cast<double>(i) + 1.0);
        Line(dxf, dw, { x, yy }, { x + wItem + wDesc + wMat, yy }, "BOM", 3);
        Text(dxf, dw, { x + 2.0, yy - 3.55 }, spec.bom[i].itemNo, 1.9, "BOM", 3);
        Text(dxf, dw, { x + wItem + 2.0, yy - 3.55 }, spec.bom[i].description, 1.9, "BOM", 3);
        Text(dxf, dw, { x + wItem + wDesc + 2.0, yy - 3.55 }, spec.bom[i].material, 1.9, "BOM", 3);
    }
}

void WriteNotesAndTitle(DL_Dxf& dxf, DL_WriterA& dw, const ValveSpec& spec)
{
    double noteY = -20.0;
    Text(dxf, dw, { 292.0, noteY }, "Technical Notes:", 3.2, "TEXT", 7);
    noteY -= 6.0;
    for (size_t i = 0; i < spec.technicalNotes.size(); ++i) {
        std::ostringstream line;
        line << (i + 1) << ". " << spec.technicalNotes[i];
        Text(dxf, dw, { 292.0, noteY }, line.str(), 2.45, "TEXT", 7);
        noteY -= 5.5;
    }

    const double x = 292.0;
    const double y = -175.0;
    Rect(dxf, dw, x, y, 195.0, 82.0, "TITLE", 5);
    Line(dxf, dw, { x, y - 20.0 }, { x + 195.0, y - 20.0 }, "TITLE", 5);
    Line(dxf, dw, { x + 86.0, y }, { x + 86.0, y - 82.0 }, "TITLE", 5);
    Line(dxf, dw, { x, y - 50.0 }, { x + 195.0, y - 50.0 }, "TITLE", 5);
    Text(dxf, dw, { x + 92.0, y - 10.0 }, "TVC,LTD", 6.0, "TITLE", 5);
    Text(dxf, dw, { x + 92.0, y - 32.0 }, spec.title, 5.2, "TITLE", 5);
    Text(dxf, dw, { x + 92.0, y - 44.0 }, spec.model, 4.2, "TITLE", 5);
    Text(dxf, dw, { x + 4.0, y - 11.0 }, "REV. " + spec.revision, 3.0, "TITLE", 5);
    Text(dxf, dw, { x + 4.0, y - 25.0 }, "DATE " + spec.revisionDate, 3.0, "TITLE", 5);
    Text(dxf, dw, { x + 4.0, y - 39.0 }, "PRE. " + spec.preparedBy, 3.0, "TITLE", 5);
    Text(dxf, dw, { x + 4.0, y - 61.0 }, "SCALE " + spec.scale, 3.0, "TITLE", 5);
    Text(dxf, dw, { x + 4.0, y - 74.0 }, "DRAWING No. " + spec.drawingNo, 2.6, "TITLE", 5);
}

} // namespace

bool ValveDrawingGenerator::WriteDxf(const ValveSpec& spec,
    const std::string& filePath,
    std::string* errorMessage)
{
    DL_Dxf dxf;
    DL_WriterA* writer = dxf.out(filePath.c_str(), DL_Codes::AC1015);
    if (!writer) {
        if (errorMessage) *errorMessage = "Failed to open DXF writer.";
        return false;
    }

    WriteCommonTables(dxf, *writer);
    writer->sectionEntities();
    WriteSheetFrame(dxf, *writer);
    if (IsValveCoverDemo(spec)) {
        WriteValveCoverDrawing(dxf, *writer, spec);
    }
    else if (IsBodyBonnetDemo(spec)) {
        WriteBodyBonnetProjectionViews(dxf, *writer, spec);
        WriteBodyBonnetAssemblyView(dxf, *writer, spec);
    }
    else {
        WriteProjectionViews(dxf, *writer, spec);
        WriteAssemblyView(dxf, *writer, spec);
        WriteDetailViews(dxf, *writer);
    }
    WriteBom(dxf, *writer, spec);
    WriteNotesAndTitle(dxf, *writer, spec);
    writer->sectionEnd();
    dxf.writeObjects(*writer, "COGNICAE_VALVE_OBJECTS");
    dxf.writeObjectsEnd(*writer);
    writer->dxfEOF();
    writer->close();
    delete writer;
    return true;
}

} // namespace valve
