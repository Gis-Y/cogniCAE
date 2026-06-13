#include "model/valve/ValveAssemblyBuilder.h"

#include <BinXCAFDrivers.hxx>
#include <BRep_Builder.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <IFSelect_ReturnStatus.hxx>
#include <Interface_Static.hxx>
#include <Message_ProgressRange.hxx>
#include <Quantity_ColorRGBA.hxx>
#include <RWGltf_CafWriter.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <STEPCAFControl_Writer.hxx>
#include <STEPControl_StepModelType.hxx>
#include <Standard_Failure.hxx>
#include <TColStd_IndexedDataMapOfStringString.hxx>
#include <TDataStd_Name.hxx>
#include <TDF_Label.hxx>
#include <TDF_LabelSequence.hxx>
#include <TCollection_ExtendedString.hxx>
#include <TopAbs.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Shape.hxx>
#include <XCAFApp_Application.hxx>
#include <XCAFDoc_ColorTool.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <gp_Ax1.hxx>
#include <gp_Ax2.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <sstream>
#include <vector>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace valve {

namespace {

Quantity_ColorRGBA Color(float r, float g, float b)
{
    Quantity_ColorRGBA color;
    color.SetValues(r, g, b, 1.0f);
    return color;
}

Quantity_ColorRGBA ColorForMaterial(const std::string& material)
{
    if (material.find("AISI 4130") != std::string::npos) return Color(0.48f, 0.58f, 0.70f);
    if (material.find("ASTM A193") != std::string::npos) return Color(0.60f, 0.62f, 0.66f);
    if (material.find("ASTM A194") != std::string::npos) return Color(0.58f, 0.60f, 0.64f);
    if (material.find("ASTM A182") != std::string::npos) return Color(0.64f, 0.64f, 0.72f);
    if (material.find("GRAPHITE") != std::string::npos) return Color(0.08f, 0.08f, 0.08f);
    if (material.find("HNBR") != std::string::npos) return Color(0.02f, 0.02f, 0.02f);
    if (material.find("PTFE") != std::string::npos) return Color(0.92f, 0.92f, 0.82f);
    if (material.find("PEEK") != std::string::npos) return Color(0.88f, 0.72f, 0.36f);
    if (material.find("INCONEL") != std::string::npos) return Color(0.90f, 0.60f, 0.25f);
    if (material.find("SS") != std::string::npos) return Color(0.72f, 0.76f, 0.78f);
    return Color(0.55f, 0.58f, 0.60f);
}

Quantity_ColorRGBA ColorForBomItem(const ValveBomItem& item)
{
    if (item.description == "Valve Cover") return Color(0.62f, 0.66f, 0.70f);
    if (item.itemNo == "1") return Color(0.88f, 0.16f, 0.12f);
    if (item.itemNo == "2") return Color(0.08f, 0.44f, 0.86f);
    return ColorForMaterial(item.material);
}

struct XZPoint {
    double x = 0.0;
    double z = 0.0;
};

TopoDS_Shape CleanBooleanResult(const TopoDS_Shape& shape)
{
    if (shape.IsNull()) return shape;
    try {
        ShapeUpgrade_UnifySameDomain unify(shape, Standard_True, Standard_True, Standard_True);
        unify.Build();
        TopoDS_Shape cleaned = unify.Shape();
        return cleaned.IsNull() ? shape : cleaned;
    }
    catch (const Standard_Failure&) {
        return shape;
    }
}

TopoDS_Shape Fuse(const TopoDS_Shape& a, const TopoDS_Shape& b)
{
    if (a.IsNull()) return b;
    if (b.IsNull()) return a;
    try {
        BRepAlgoAPI_Fuse op(a, b);
        op.SetFuzzyValue(1e-5);
        op.Build();
        if (!op.IsDone()) return a;
        op.SimplifyResult(Standard_True, Standard_True, 1e-5);
        return CleanBooleanResult(op.Shape());
    }
    catch (const Standard_Failure&) {
        return a;
    }
}

TopoDS_Shape Cut(const TopoDS_Shape& a, const TopoDS_Shape& b)
{
    if (a.IsNull() || b.IsNull()) return a;
    try {
        BRepAlgoAPI_Cut op(a, b);
        op.SetFuzzyValue(1e-5);
        op.Build();
        if (!op.IsDone()) return a;
        op.SimplifyResult(Standard_True, Standard_True, 1e-5);
        return CleanBooleanResult(op.Shape());
    }
    catch (const Standard_Failure&) {
        return a;
    }
}

TopoDS_Shape TryFillet(const TopoDS_Shape& shape, double radius)
{
    if (shape.IsNull() || radius <= 0.0) return shape;
    try {
        BRepFilletAPI_MakeFillet fillet(shape);
        for (TopExp_Explorer ex(shape, TopAbs_EDGE); ex.More(); ex.Next()) {
            fillet.Add(radius, TopoDS::Edge(ex.Current()));
        }
        fillet.Build();
        return fillet.IsDone() ? fillet.Shape() : shape;
    }
    catch (const Standard_Failure&) {
        return shape;
    }
}

TopoDS_Shape MakeBoxCentered(double cx, double cy, double cz,
    double lx, double ly, double lz)
{
    return BRepPrimAPI_MakeBox(
        gp_Pnt(cx - lx * 0.5, cy - ly * 0.5, cz - lz * 0.5),
        lx, ly, lz).Shape();
}

TopoDS_Shape MakePrismFromXZProfile(const std::vector<XZPoint>& profile,
    double width)
{
    if (profile.size() < 3 || width <= 0.0) return TopoDS_Shape();
    BRepBuilderAPI_MakePolygon poly;
    for (const auto& p : profile) {
        poly.Add(gp_Pnt(p.x, -width * 0.5, p.z));
    }
    poly.Close();
    if (!poly.IsDone()) return TopoDS_Shape();

    TopoDS_Shape face = BRepBuilderAPI_MakeFace(poly.Wire()).Face();
    return BRepPrimAPI_MakePrism(face, gp_Vec(0.0, width, 0.0)).Shape();
}

TopoDS_Shape MakeRevolvedFromXZProfile(const std::vector<XZPoint>& profile)
{
    if (profile.size() < 3) return TopoDS_Shape();
    BRepBuilderAPI_MakePolygon poly;
    for (const auto& p : profile) {
        poly.Add(gp_Pnt(p.x, 0.0, p.z));
    }
    poly.Close();
    if (!poly.IsDone()) return TopoDS_Shape();

    TopoDS_Shape face = BRepBuilderAPI_MakeFace(poly.Wire()).Face();
    return BRepPrimAPI_MakeRevol(face,
        gp_Ax1(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(1.0, 0.0, 0.0)),
        2.0 * M_PI).Shape();
}

TopoDS_Shape MakeCylinderX(double cx, double radius, double length)
{
    return BRepPrimAPI_MakeCylinder(
        gp_Ax2(gp_Pnt(cx - length * 0.5, 0.0, 0.0), gp_Dir(1.0, 0.0, 0.0)),
        radius, length).Shape();
}

TopoDS_Shape MakeCylinderY(double cy, double radius, double length,
    double cx = 0.0, double cz = 0.0)
{
    return BRepPrimAPI_MakeCylinder(
        gp_Ax2(gp_Pnt(cx, cy - length * 0.5, cz), gp_Dir(0.0, 1.0, 0.0)),
        radius, length).Shape();
}

TopoDS_Shape MakeCylinderZ(double cz, double radius, double height,
    double cx = 0.0, double cy = 0.0)
{
    return BRepPrimAPI_MakeCylinder(
        gp_Ax2(gp_Pnt(cx, cy, cz - height * 0.5), gp_Dir(0.0, 0.0, 1.0)),
        radius, height).Shape();
}

TopoDS_Shape MakeConeX(double cx, double leftRadius, double rightRadius, double length)
{
    return BRepPrimAPI_MakeCone(
        gp_Ax2(gp_Pnt(cx - length * 0.5, 0.0, 0.0), gp_Dir(1.0, 0.0, 0.0)),
        leftRadius, rightRadius, length).Shape();
}

TopoDS_Shape MakeConeZ(double cz, double lowerRadius, double upperRadius, double height,
    double cx = 0.0, double cy = 0.0)
{
    return BRepPrimAPI_MakeCone(
        gp_Ax2(gp_Pnt(cx, cy, cz - height * 0.5), gp_Dir(0.0, 0.0, 1.0)),
        lowerRadius, upperRadius, height).Shape();
}

TopoDS_Shape MakeRingX(double cx, double outerRadius, double innerRadius, double length)
{
    TopoDS_Shape outer = MakeCylinderX(cx, outerRadius, length);
    TopoDS_Shape inner = MakeCylinderX(cx, innerRadius, length + 4.0);
    return Cut(outer, inner);
}

TopoDS_Shape MakeConicRingX(double cx, double leftRadius, double rightRadius,
    double innerRadius, double length)
{
    TopoDS_Shape outer = MakeConeX(cx, leftRadius, rightRadius, length);
    TopoDS_Shape inner = MakeCylinderX(cx, innerRadius, length + 4.0);
    return Cut(outer, inner);
}

TopoDS_Shape MakeRingZ(double cz, double outerRadius, double innerRadius, double height,
    double cx = 0.0, double cy = 0.0)
{
    TopoDS_Shape outer = MakeCylinderZ(cz, outerRadius, height, cx, cy);
    TopoDS_Shape inner = MakeCylinderZ(cz, innerRadius, height + 4.0, cx, cy);
    return Cut(outer, inner);
}

TopoDS_Shape MakeConicRingZ(double cz, double lowerRadius, double upperRadius,
    double innerRadius, double height, double cx = 0.0, double cy = 0.0)
{
    TopoDS_Shape outer = MakeConeZ(cz, lowerRadius, upperRadius, height, cx, cy);
    TopoDS_Shape inner = MakeCylinderZ(cz, innerRadius, height + 4.0, cx, cy);
    return Cut(outer, inner);
}

TopoDS_Shape MakeTorusX(double cx, double majorRadius, double minorRadius)
{
    return BRepPrimAPI_MakeTorus(
        gp_Ax2(gp_Pnt(cx, 0.0, 0.0), gp_Dir(1.0, 0.0, 0.0)),
        majorRadius, minorRadius).Shape();
}

TopoDS_Shape MakeTorusZ(double cz, double majorRadius, double minorRadius,
    double cx = 0.0, double cy = 0.0)
{
    return BRepPrimAPI_MakeTorus(
        gp_Ax2(gp_Pnt(cx, cy, cz), gp_Dir(0.0, 0.0, 1.0)),
        majorRadius, minorRadius).Shape();
}

TopoDS_Shape CutBoltHolesX(TopoDS_Shape shape, double x, double circleRadius,
    double holeRadius, double length, int count)
{
    for (int i = 0; i < count; ++i) {
        const double a = 2.0 * M_PI * static_cast<double>(i) / static_cast<double>(count);
        shape = Cut(shape, BRepPrimAPI_MakeCylinder(
            gp_Ax2(gp_Pnt(x - length * 0.5, std::cos(a) * circleRadius,
                std::sin(a) * circleRadius), gp_Dir(1.0, 0.0, 0.0)),
            holeRadius, length).Shape());
    }
    return shape;
}

TopoDS_Shape CutBoltHolesZ(TopoDS_Shape shape, double z, double circleRadius,
    double holeRadius, double height, int count)
{
    for (int i = 0; i < count; ++i) {
        const double a = 2.0 * M_PI * static_cast<double>(i) / static_cast<double>(count);
        shape = Cut(shape, MakeCylinderZ(z, holeRadius, height,
            std::cos(a) * circleRadius, std::sin(a) * circleRadius));
    }
    return shape;
}

TopoDS_Shape MakeCompound(const std::vector<TopoDS_Shape>& shapes)
{
    BRep_Builder builder;
    TopoDS_Compound result;
    builder.MakeCompound(result);
    for (const auto& shape : shapes) {
        if (!shape.IsNull()) {
            builder.Add(result, shape);
        }
    }
    return result;
}

TopoDS_Shape MakeBoltPatternX(double x, double circleRadius, double boltRadius,
    double boltLength, int count)
{
    std::vector<TopoDS_Shape> bolts;
    for (int i = 0; i < count; ++i) {
        const double a = 2.0 * M_PI * static_cast<double>(i) / static_cast<double>(count);
        const double y = std::cos(a) * circleRadius;
        const double z = std::sin(a) * circleRadius;
        bolts.push_back(BRepPrimAPI_MakeCylinder(
            gp_Ax2(gp_Pnt(x - boltLength * 0.5, y, z), gp_Dir(1.0, 0.0, 0.0)),
            boltRadius, boltLength).Shape());
    }
    return MakeCompound(bolts);
}

TopoDS_Shape MakeHexNutZ(double x, double y, double z, double radius, double height,
    double holeRadius);

TopoDS_Shape MakeStudsZ(double radius, double zBase, double height, int count)
{
    std::vector<TopoDS_Shape> studs;
    for (int i = 0; i < count; ++i) {
        const double a = 2.0 * M_PI * static_cast<double>(i) / static_cast<double>(count);
        const double x = std::cos(a) * radius;
        const double y = std::sin(a) * radius;
        studs.push_back(MakeCylinderZ(zBase + height * 0.5, 3.2, height, x, y));
        studs.push_back(MakeHexNutZ(x, y, zBase + height + 3.0, 6.4, 6.0, 2.2));
    }
    return MakeCompound(studs);
}

TopoDS_Shape MakeHexNutX(double x, double y, double z, double radius, double thickness,
    double holeRadius = 0.0)
{
    BRepBuilderAPI_MakePolygon poly;
    for (int i = 0; i < 6; ++i) {
        const double a = M_PI / 6.0 + 2.0 * M_PI * static_cast<double>(i) / 6.0;
        poly.Add(gp_Pnt(x - thickness * 0.5, y + std::cos(a) * radius,
            z + std::sin(a) * radius));
    }
    poly.Close();
    TopoDS_Shape nut = BRepPrimAPI_MakePrism(
        BRepBuilderAPI_MakeFace(poly.Wire()).Face(), gp_Vec(thickness, 0.0, 0.0)).Shape();
    if (holeRadius > 0.0) {
        nut = Cut(nut, MakeCylinderX(x, holeRadius, thickness + 2.0));
    }
    return nut;
}

TopoDS_Shape MakeHexNutZ(double x, double y, double z, double radius, double height,
    double holeRadius)
{
    BRepBuilderAPI_MakePolygon poly;
    for (int i = 0; i < 6; ++i) {
        const double a = M_PI / 6.0 + 2.0 * M_PI * static_cast<double>(i) / 6.0;
        poly.Add(gp_Pnt(x + std::cos(a) * radius, y + std::sin(a) * radius,
            z - height * 0.5));
    }
    poly.Close();
    TopoDS_Shape nut = BRepPrimAPI_MakePrism(
        BRepBuilderAPI_MakeFace(poly.Wire()).Face(), gp_Vec(0.0, 0.0, height)).Shape();
    if (holeRadius > 0.0) {
        nut = Cut(nut, MakeCylinderZ(z, holeRadius, height + 2.0, x, y));
    }
    return nut;
}

TopoDS_Shape MakeNutPatternX(double x, double circleRadius, double radius,
    double thickness, int count)
{
    std::vector<TopoDS_Shape> nuts;
    for (int i = 0; i < count; ++i) {
        const double a = 2.0 * M_PI * static_cast<double>(i) / static_cast<double>(count);
        nuts.push_back(MakeHexNutX(x, std::cos(a) * circleRadius,
            std::sin(a) * circleRadius, radius, thickness, radius * 0.35));
    }
    return MakeCompound(nuts);
}

TopoDS_Shape MakeValveCover(const ValveSpec& spec)
{
    const double od = spec.DimensionValue("cover_outer_diameter", 90.0);
    const double totalH = spec.DimensionValue("cover_total_height", 35.5);
    const double flangeH = spec.DimensionValue("cover_flange_height", 23.0);
    const double counterboreDepth = spec.DimensionValue("cover_top_recess_depth", 10.0);
    const double centerBossD = spec.DimensionValue("cover_center_boss_diameter", 31.0);
    const double centerBoreD = spec.DimensionValue("cover_center_bore_diameter", 21.0);
    const double centerBoreEntryDepth = spec.DimensionValue("cover_center_bore_entry_depth", 3.0);
    const double lowerGrooveD = spec.DimensionValue("cover_lower_groove_diameter", 26.2);
    const double lowerGrooveHeight = spec.DimensionValue("cover_lower_groove_height", 4.5);
    const double lowerBoreHeight = spec.DimensionValue("cover_lower_bore_height", 18.0);
    const double centerPadD = spec.DimensionValue("cover_center_pad_diameter", 65.0);
    const double bossH = spec.DimensionValue("cover_boss_height", 18.0);
    const double throughD = spec.DimensionValue("cover_through_hole_diameter", 12.0);
    const double throughCounterboreD = spec.DimensionValue("cover_through_counterbore_diameter", 18.0);
    const double tappedD = spec.DimensionValue("cover_tapped_hole_diameter", 10.0);
    const double tappedDepth = spec.DimensionValue("cover_tapped_hole_depth", 15.0);
    const double pitchD = spec.DimensionValue("cover_bolt_circle_diameter", 65.0);

    const double flangeBottom = totalH - flangeH;
    const double pitchR = pitchD * 0.5;
    const double recessBottom = totalH - counterboreDepth;
    const double entryBottom = recessBottom - centerBoreEntryDepth;
    const double grooveBottom = entryBottom - lowerGrooveHeight;
    const double boreR = centerBoreD * 0.5;
    const double lowerGrooveR = lowerGrooveD * 0.5;

    TopoDS_Shape cover = MakeCylinderZ(flangeBottom + flangeH * 0.5,
        od * 0.5, flangeH);
    cover = Fuse(cover, MakeCylinderZ(bossH * 0.5,
        centerBossD * 0.5, bossH));
    cover = Fuse(cover, MakeConeZ((flangeBottom + bossH) * 0.5,
        centerPadD * 0.5, centerBossD * 0.5, bossH - flangeBottom));

    cover = Cut(cover, MakeCylinderZ(totalH - counterboreDepth * 0.5 + 1.0,
        centerBossD * 0.5, counterboreDepth + 2.0));
    cover = Cut(cover, MakeCylinderZ((recessBottom + entryBottom) * 0.5,
        boreR, centerBoreEntryDepth + 0.2));
    cover = Cut(cover, MakeCylinderZ((entryBottom + grooveBottom) * 0.5,
        lowerGrooveR, lowerGrooveHeight + 0.2));
    cover = Cut(cover, MakeCylinderZ(lowerBoreHeight * 0.5,
        boreR, lowerBoreHeight + 0.2));

    for (int i = 0; i < 4; ++i) {
        const double a = M_PI * 0.25 + M_PI * 0.5 * static_cast<double>(i);
        const double x = std::cos(a) * pitchR;
        const double y = std::sin(a) * pitchR;
        cover = Cut(cover, MakeCylinderZ(totalH * 0.5,
            throughD * 0.5, totalH + 8.0, x, y));
        cover = Cut(cover, MakeCylinderZ(totalH - counterboreDepth * 0.5 + 1.0,
            throughCounterboreD * 0.5, counterboreDepth + 2.0, x, y));
    }

    for (int i = 0; i < 2; ++i) {
        const double a = M_PI * static_cast<double>(i);
        const double x = std::cos(a) * pitchR;
        const double y = std::sin(a) * pitchR;
        cover = Cut(cover, MakeCylinderZ(totalH - tappedDepth * 0.5 + 1.0,
            tappedD * 0.43, tappedDepth + 2.0, x, y));
    }

    cover = Cut(cover, MakeTorusZ(totalH - 0.5, centerPadD * 0.5, 0.35));
    cover = Cut(cover, MakeTorusZ(recessBottom, boreR + 0.15, 0.25));
    return TryFillet(cover, 0.25);
}

TopoDS_Shape MakeBody(const ValveSpec& spec)
{
    const double len = spec.DimensionValue("face_to_face", 464.0);
    const double bore = spec.DimensionValue("nominal_bore", 46.04);
    const double bodyWidth = spec.DimensionValue("body_width", 145.0);
    const double bodyHeight = spec.DimensionValue("body_height", 170.0);
    const double flangeRadius = spec.DimensionValue("end_flange_od", 187.0) * 0.5;
    const double flangeLen = spec.DimensionValue("end_flange_thickness", 42.0);
    const double bcd = spec.DimensionValue("bolt_circle_diameter", 151.0) * 0.5;
    const double chamberRadius = bodyHeight * 0.50;
    const double barrelRadius = bodyWidth * 0.36;
    const double seatOuter = spec.DimensionValue("seat_ring_od", 82.0) * 0.5;
    const double x0 = -len * 0.5;
    const double splitX = 42.0;
    const double leftFlangeX = -len * 0.5 + flangeLen * 0.5;

    TopoDS_Shape body = MakePrismFromXZProfile({
        { x0 + flangeLen, 52.0 },
        { -138.0, 52.0 },
        { -78.0, bodyHeight * 0.50 },
        { -20.0, bodyHeight * 0.50 },
        { -18.0, 54.0 },
        { splitX, 54.0 },
        { splitX, -52.0 },
        { 16.0, -52.0 },
        { 16.0, -78.0 },
        { 58.0, -96.0 },
        { 58.0, -118.0 },
        { -118.0, -118.0 },
        { -118.0, -104.0 },
        { -170.0, -104.0 },
        { -170.0, -52.0 },
        { x0 + flangeLen, -52.0 }
        }, bodyWidth * 0.78);

    body = Fuse(body, MakeCylinderX(
        (x0 + flangeLen + splitX) * 0.5,
        barrelRadius,
        splitX - (x0 + flangeLen)));
    body = Fuse(body, MakeCylinderX(-58.0, chamberRadius * 0.72, 150.0));
    body = Fuse(body, MakeConeX(-142.0, barrelRadius, chamberRadius * 0.78, 74.0));
    body = Fuse(body, MakeCylinderX(leftFlangeX, flangeRadius, flangeLen));
    body = Fuse(body, MakeCylinderX(-len * 0.5 + flangeLen + 12.0,
        flangeRadius * 0.72, 24.0));
    body = CutBoltHolesX(body, leftFlangeX, bcd, 5.2, flangeLen + 8.0, 8);

    body = Fuse(body, MakeRingX(splitX - 7.0, chamberRadius * 0.62, bore * 0.52, 14.0));
    body = Fuse(body, MakeBoxCentered(-34.0, 0.0, bodyHeight * 0.55, 92.0, 82.0, 36.0));
    body = Fuse(body, MakeRingZ(89.0, 54.0, bore * 0.58, 24.0, -26.0, 0.0));
    body = CutBoltHolesZ(body, 90.0, 41.0, 3.6, 28.0, 6);

    body = Fuse(body, MakeCylinderZ(-78.0, 45.0, 34.0, -8.0, 0.0));
    body = Fuse(body, MakeBoxCentered(-24.0, 0.0, -102.0, 142.0, 72.0, 18.0));
    body = Fuse(body, MakeBoxCentered(-118.0, 0.0, -104.0, 58.0, 64.0, 48.0));

    body = Cut(body, MakeCylinderX((x0 + splitX) * 0.5, bore * 0.5, splitX - x0 + 60.0));
    body = Cut(body, BRepPrimAPI_MakeSphere(gp_Pnt(0.0, 0.0, 0.0),
        chamberRadius * 0.48).Shape());
    body = Cut(body, MakeCylinderX(-45.0, seatOuter + 8.0, 42.0));
    body = Cut(body, MakeCylinderX(splitX - 8.0, seatOuter + 4.0, 34.0));
    body = Cut(body, MakeCylinderZ(62.0, bore * 0.34, bodyHeight + 80.0, -8.0, 0.0));
    body = Cut(body, MakeTorusX(-56.0, seatOuter + 3.0, 2.0));
    body = Cut(body, MakeTorusX(splitX - 6.0, seatOuter + 5.0, 2.0));
    return body;
}

TopoDS_Shape MakeBall(const ValveSpec& spec)
{
    const double ballDiameter = spec.DimensionValue("ball_diameter", 92.0);
    const double bore = spec.DimensionValue("nominal_bore", 46.04);
    const double stemDia = spec.DimensionValue("stem_diameter", 42.0);
    TopoDS_Shape ball = BRepPrimAPI_MakeSphere(gp_Pnt(0.0, 0.0, 0.0), ballDiameter * 0.5).Shape();
    ball = Cut(ball, MakeCylinderX(0.0, bore * 0.5, ballDiameter + 20.0));
    ball = Cut(ball, MakeCylinderZ(0.0, stemDia * 0.22, ballDiameter + 16.0));
    return ball;
}

TopoDS_Shape MakeBodyCovers(const ValveSpec& spec)
{
    const double bore = spec.DimensionValue("nominal_bore", 46.04);
    const double seatOuter = spec.DimensionValue("seat_ring_od", 82.0) * 0.5;
    const double coverRadius = seatOuter + 27.0;
    const double coverBoltCircle = seatOuter + 17.0;
    TopoDS_Shape covers = MakeCompound({
        MakeRingX(-78.0, coverRadius, bore * 0.5, 34.0),
        MakeRingX(78.0, coverRadius, bore * 0.5, 34.0),
        MakeRingX(-111.0, coverRadius + 9.0, bore * 0.5, 18.0),
        MakeRingX(111.0, coverRadius + 9.0, bore * 0.5, 18.0)
        });
    covers = CutBoltHolesX(covers, -111.0, coverBoltCircle, 3.9, 28.0, 8);
    covers = CutBoltHolesX(covers, 111.0, coverBoltCircle, 3.9, 28.0, 8);
    return covers;
}

TopoDS_Shape MakeBonnet(const ValveSpec& spec)
{
    const double len = spec.DimensionValue("face_to_face", 464.0);
    const double bore = spec.DimensionValue("nominal_bore", 46.04);
    const double bodyHeight = spec.DimensionValue("body_height", 170.0);
    const double flangeRadius = spec.DimensionValue("end_flange_od", 187.0) * 0.5;
    const double flangeLen = spec.DimensionValue("end_flange_thickness", 42.0);
    const double bcd = spec.DimensionValue("bolt_circle_diameter", 151.0) * 0.5;
    const double seatOuter = spec.DimensionValue("seat_ring_od", 82.0) * 0.5;
    const double splitX = 42.0;
    const double x1 = len * 0.5;
    const double rightFlangeX = x1 - flangeLen * 0.5;
    const double flangeStartX = x1 - flangeLen;

    TopoDS_Shape bonnet = MakeRevolvedFromXZProfile({
        { splitX, 0.0 },
        { x1, 0.0 },
        { x1, flangeRadius },
        { flangeStartX, flangeRadius },
        { flangeStartX, 52.0 },
        { 184.0, 52.0 },
        { 168.0, 72.0 },
        { 138.0, 72.0 },
        { 138.0, bodyHeight * 0.50 },
        { 92.0, bodyHeight * 0.50 },
        { 70.0, 56.0 },
        { splitX, 56.0 }
        });

    bonnet = Fuse(bonnet, MakeRingX(splitX + 6.0, seatOuter + 18.0, bore * 0.52, 16.0));
    bonnet = Fuse(bonnet, MakeCylinderX(x1 - flangeLen - 12.0,
        flangeRadius * 0.72, 24.0));
    bonnet = CutBoltHolesX(bonnet, rightFlangeX, bcd, 5.2, flangeLen + 8.0, 8);

    bonnet = Cut(bonnet, MakeCylinderX((splitX + x1) * 0.5, bore * 0.5, x1 - splitX + 60.0));
    bonnet = Cut(bonnet, MakeCylinderX(splitX + 18.0, seatOuter + 9.0, 42.0));
    bonnet = Cut(bonnet, MakeCylinderX(170.0, bore * 0.72, 60.0));
    bonnet = Cut(bonnet, MakeTorusX(splitX + 8.0, seatOuter + 4.0, 2.0));
    bonnet = Cut(bonnet, MakeTorusX(flangeStartX + 5.0, flangeRadius * 0.72, 2.2));
    return bonnet;
}

TopoDS_Shape MakeStem(const ValveSpec& spec)
{
    const double stemDia = spec.DimensionValue("stem_diameter", 42.0);
    return MakeCompound({
        MakeCylinderZ(76.0, stemDia * 0.36, 150.0),
        MakeCylinderZ(155.0, stemDia * 0.28, 92.0),
        MakeBoxCentered(0.0, -stemDia * 0.18, 205.0, stemDia * 0.38, 5.5, 42.0),
        MakeBoxCentered(0.0, 0.0, 4.0, stemDia * 0.36, stemDia * 0.18, 20.0)
        });
}

TopoDS_Shape MakeActuatorFlange(const ValveSpec& spec)
{
    const double actuatorOd = spec.DimensionValue("actuator_flange_od", 120.0);
    const double stemDia = spec.DimensionValue("stem_diameter", 42.0);
    TopoDS_Shape flange = MakeCompound({
        MakeRingZ(207.0, actuatorOd * 0.5, stemDia * 0.55, 18.0),
        MakeRingZ(191.0, actuatorOd * 0.36, stemDia * 0.55, 14.0)
        });
    flange = CutBoltHolesZ(flange, 212.0, 48.0, 3.55, 40.0, 8);
    return flange;
}

TopoDS_Shape MakeTrunnionPlate(const ValveSpec& spec)
{
    const double bore = spec.DimensionValue("nominal_bore", 46.04);
    TopoDS_Shape plate = MakeBoxCentered(0.0, 0.0, -76.0, 92.0, 86.0, 16.0);
    plate = Fuse(plate, MakeCylinderZ(-62.0, bore * 0.44, 34.0));
    return TryFillet(plate, 1.0);
}

TopoDS_Shape MakeSeatRings(const ValveSpec& spec)
{
    const double bore = spec.DimensionValue("nominal_bore", 46.04);
    const double seatOuter = spec.DimensionValue("seat_ring_od", 82.0) * 0.5;
    return MakeCompound({
        MakeRingX(-53.0, seatOuter, bore * 0.5, 20.0),
        MakeRingX(53.0, seatOuter, bore * 0.5, 20.0),
        MakeConicRingX(-65.0, seatOuter + 4.0, seatOuter, bore * 0.5, 12.0),
        MakeConicRingX(65.0, seatOuter, seatOuter + 4.0, bore * 0.5, 12.0)
        });
}

TopoDS_Shape MakeSeatInserts(const ValveSpec& spec)
{
    const double bore = spec.DimensionValue("nominal_bore", 46.04);
    return MakeCompound({
        MakeRingX(-38.0, bore * 0.72, bore * 0.50, 9.0),
        MakeRingX(38.0, bore * 0.72, bore * 0.50, 9.0)
        });
}

TopoDS_Shape MakeSupportLegs(const ValveSpec& spec)
{
    const double spacing = spec.DimensionValue("support_leg_spacing", 126.0);
    const double half = spacing * 0.5;
    return TryFillet(MakeCompound({
        MakeBoxCentered(-half, -48.0, -143.0, 18.0, 18.0, 88.0),
        MakeBoxCentered(half, -48.0, -143.0, 18.0, 18.0, 88.0),
        MakeBoxCentered(-half, -48.0, -191.0, 56.0, 34.0, 8.0),
        MakeBoxCentered(half, -48.0, -191.0, 56.0, 34.0, 8.0),
        MakeBoxCentered(0.0, -48.0, -114.0, spacing + 24.0, 12.0, 10.0)
        }), 0.8);
}

TopoDS_Shape MakeGearDevice(const ValveSpec& spec)
{
    const double stemDia = spec.DimensionValue("stem_diameter", 42.0);
    return MakeCompound({
        MakeBoxCentered(0.0, -84.0, 236.0, 82.0, 48.0, 48.0),
        MakeCylinderZ(214.0, stemDia * 0.62, 22.0, 0.0, -84.0),
        MakeTorusZ(246.0, 58.0, 4.0, 0.0, -145.0),
        MakeCylinderY(-145.0, 3.0, 118.0, 0.0, 246.0),
        MakeCylinderY(-145.0, 2.4, 116.0, 40.0, 246.0),
        MakeCylinderY(-145.0, 2.4, 116.0, -40.0, 246.0),
        MakeCylinderZ(246.0, 8.0, 12.0, 0.0, -145.0)
        });
}

TopoDS_Shape MakePartShape(const ValveSpec& spec, const ValveBomItem& item)
{
    const double len = spec.DimensionValue("face_to_face", 464.0);
    const double bore = spec.DimensionValue("nominal_bore", 46.04);
    const double seatOuter = spec.DimensionValue("seat_ring_od", 82.0) * 0.5;
    const double stemDia = spec.DimensionValue("stem_diameter", 42.0);
    const double actuatorOd = spec.DimensionValue("actuator_flange_od", 120.0);
    const double bcd = spec.DimensionValue("bolt_circle_diameter", 151.0) * 0.5;

    const std::string& no = item.itemNo;
    if (spec.profileId == "valve_cover_od90_demo" || item.description == "Valve Cover") {
        return MakeValveCover(spec);
    }
    if (no == "1") return MakeBody(spec);
    if (no == "2") return MakeBonnet(spec);
    if (no == "3") return MakeBodyCovers(spec);
    if (no == "4") return MakeBall(spec);
    if (no == "5") return MakeStem(spec);
    if (no == "6") return MakeTrunnionPlate(spec);
    if (no == "7-1") return MakeSeatRings(spec);
    if (no == "7-2") return MakeSeatInserts(spec);
    if (no == "8") return MakeActuatorFlange(spec);
    if (no == "9") return MakeCompound({ MakeTorusX(-72.0, 36.0, 2.0), MakeTorusX(72.0, 36.0, 2.0) });
    if (no == "10") return MakeRingZ(49.0, 31.0, stemDia * 0.55, 6.0);
    if (no == "11") return MakeRingZ(-72.0, 28.0, 11.0, 14.0);
    if (no == "12") return MakeCompound({ MakeTorusX(-88.0, 43.0, 2.2), MakeTorusX(88.0, 43.0, 2.2) });
    if (no == "13") return MakeCompound({ MakeTorusX(-92.0, 45.0, 1.6), MakeTorusX(92.0, 45.0, 1.6) });
    if (no == "14") return MakeCompound({ MakeTorusX(-104.0, 48.0, 2.0), MakeTorusX(104.0, 48.0, 2.0) });
    if (no == "15") return MakeCompound({ MakeTorusX(-125.0, 52.0, 2.0), MakeTorusX(125.0, 52.0, 2.0) });
    if (no == "16") return MakeCompound({ MakeTorusX(-129.0, 54.0, 1.6), MakeTorusX(129.0, 54.0, 1.6) });
    if (no == "17") return MakeCompound({ MakeTorusX(-140.0, 57.0, 2.0), MakeTorusX(140.0, 57.0, 2.0) });
    if (no == "18") return MakeRingZ(154.0, 27.0, stemDia * 0.5, 5.0);
    if (no == "19") return MakeRingZ(162.0, 28.0, stemDia * 0.5, 5.0);
    if (no == "20") return MakeRingZ(174.0, 30.0, stemDia * 0.5, 20.0);
    if (no == "21") return MakeRingZ(137.0, 29.0, stemDia * 0.5, 12.0);
    if (no == "22") return MakeRingZ(188.0, 32.0, stemDia * 0.55, 5.0);
    if (no == "23") return MakeCompound({
        MakeBoltPatternX(-len * 0.5 + 32.0, bcd, 4.3, 56.0, 8),
        MakeBoltPatternX(len * 0.5 - 32.0, bcd, 4.3, 56.0, 8)
        });
    if (no == "24") return MakeCompound({
        MakeNutPatternX(-len * 0.5 + 6.0, bcd, 7.4, 9.0, 8),
        MakeNutPatternX(len * 0.5 - 6.0, bcd, 7.4, 9.0, 8)
        });
    if (no == "25") {
        const double coverBoltCircle = seatOuter + 17.0;
        const double coverBoltLength = 28.0;
        return MakeCompound({
            MakeBoltPatternX(-111.0, coverBoltCircle, 3.2, coverBoltLength, 8),
            MakeBoltPatternX(111.0, coverBoltCircle, 3.2, coverBoltLength, 8)
            });
    }
    if (no == "26") return MakeStudsZ(48.0, 184.0, 36.0, 8);
    if (no == "27") return MakeCompound({ MakeTorusX(-35.0, 33.0, 1.8), MakeTorusX(35.0, 33.0, 1.8) });
    if (no == "28") return MakeCompound({ MakeTorusX(-31.0, 35.0, 1.4), MakeTorusX(31.0, 35.0, 1.4) });
    if (no == "29") return MakeCompound({ MakeTorusX(-27.0, 37.0, 1.5), MakeTorusX(27.0, 37.0, 1.5) });
    if (no == "30") return MakeBoxCentered(0.0, 18.0, 205.0, 9.0, 6.0, 36.0);
    if (no == "31") return MakeCylinderY(26.0, 3.0, 32.0, 0.0, 205.0);
    if (no == "32") return MakeCylinderZ(-96.0, 7.0, 32.0, -32.0, -38.0);
    if (no == "33") return MakeCylinderY(32.0, 2.0, 28.0, 34.0, 82.0);
    if (no == "34") return MakeCylinderY(47.0, 1.6, 24.0, 34.0, 82.0);
    if (no == "35") return MakeGearDevice(spec);
    if (no == "36") return MakeCylinderY(-123.0, 3.0, 42.0, 22.0, 226.0);
    if (no == "37") return MakeSupportLegs(spec);
    if (no == "38") return MakeCompound({
        MakeCylinderZ(-88.0, 4.0, 36.0, -70.0, -54.0),
        MakeCylinderZ(-88.0, 4.0, 36.0, 70.0, -54.0)
        });
    if (no == "39") return MakeBoxCentered(-72.0, 0.0, 104.0, 34.0, 10.0, 34.0);
    if (no == "40") return MakeBoxCentered(104.0, -74.0, 48.0, 42.0, 2.0, 24.0);
    if (no == "41") return MakeCompound({
        MakeCylinderY(-76.0, 1.5, 7.0, 94.0, 54.0),
        MakeCylinderY(-76.0, 1.5, 7.0, 114.0, 54.0)
        });

    return MakeBoxCentered(0.0, 0.0, 0.0, 8.0, 8.0, 8.0);
}

void AddPart(const Handle(XCAFDoc_ShapeTool)& shapeTool,
    const Handle(XCAFDoc_ColorTool)& colorTool,
    const ValveBomItem& item,
    const TopoDS_Shape& shape,
    std::vector<std::string>& warnings)
{
    if (shape.IsNull()) {
        warnings.push_back("Skipped null shape for BOM item " + item.itemNo + " " + item.description);
        return;
    }

    BRepCheck_Analyzer analyzer(shape);
    if (!analyzer.IsValid()) {
        warnings.push_back("BRepCheck warning for BOM item " + item.itemNo + " " + item.description);
    }

    TDF_Label label = shapeTool->AddShape(shape, Standard_False);
    const std::string name = item.itemNo + " " + item.description + " [" + item.material + "]";
    TDataStd_Name::Set(label, TCollection_ExtendedString(name.c_str()));
    colorTool->SetColor(label, ColorForBomItem(item), XCAFDoc_ColorSurf);
}

bool MeshDocumentShapes(const Handle(TDocStd_Document)& document,
    const double linearDeflection,
    const double angularDeflection,
    std::string* errorMessage)
{
    Handle(XCAFDoc_ShapeTool) shapeTool =
        XCAFDoc_DocumentTool::ShapeTool(document->Main());
    if (shapeTool.IsNull()) {
        if (errorMessage) *errorMessage = "XCAF shape tool is null.";
        return false;
    }

    TDF_LabelSequence labels;
    shapeTool->GetFreeShapes(labels);
    if (labels.Length() == 0) {
        shapeTool->GetShapes(labels);
    }

    if (labels.Length() == 0) {
        if (errorMessage) *errorMessage = "No XCAF shapes found for GLB export.";
        return false;
    }

    for (Standard_Integer i = 1; i <= labels.Length(); ++i) {
        const TopoDS_Shape shape = XCAFDoc_ShapeTool::GetShape(labels.Value(i));
        if (shape.IsNull()) {
            continue;
        }

        try {
            BRepMesh_IncrementalMesh mesh(shape,
                linearDeflection,
                Standard_False,
                angularDeflection,
                Standard_False);
            if (!mesh.IsDone()) {
                if (errorMessage) *errorMessage = "BRepMesh_IncrementalMesh failed.";
                return false;
            }
        }
        catch (const Standard_Failure& ex) {
            if (errorMessage) {
                std::ostringstream out;
                out << "BRep mesh failed";
                if (ex.GetMessageString()) {
                    out << ": " << ex.GetMessageString();
                }
                out << ".";
                *errorMessage = out.str();
            }
            return false;
        }
    }

    return true;
}

} // namespace

ValveAssemblyResult ValveAssemblyBuilder::Build(const ValveSpec& spec)
{
    ValveAssemblyResult result;
    Handle(XCAFApp_Application) app = XCAFApp_Application::GetApplication();
    BinXCAFDrivers::DefineFormat(app);
    app->NewDocument("BinXCAF", result.document);

    if (result.document.IsNull()) {
        result.warnings.push_back("Failed to create XCAF document.");
        return result;
    }

    Handle(XCAFDoc_ShapeTool) shapeTool =
        XCAFDoc_DocumentTool::ShapeTool(result.document->Main());
    Handle(XCAFDoc_ColorTool) colorTool =
        XCAFDoc_DocumentTool::ColorTool(result.document->Main());

    TDataStd_Name::Set(result.document->Main(),
        TCollection_ExtendedString((spec.title + " " + spec.model).c_str()));

    const bool trace = std::getenv("VALVE_BUILDER_TRACE") != nullptr;
    for (const auto& item : spec.bom) {
        try {
            if (trace) {
                std::cerr << "[VALVE TRACE] building " << item.itemNo
                    << " " << item.description << std::endl;
            }
            AddPart(shapeTool, colorTool, item, MakePartShape(spec, item), result.warnings);
            if (trace) {
                std::cerr << "[VALVE TRACE] built " << item.itemNo << std::endl;
            }
        }
        catch (const Standard_Failure& ex) {
            std::string message = "Failed to build BOM item " + item.itemNo + " "
                + item.description;
            if (ex.GetMessageString()) {
                message += ": ";
                message += ex.GetMessageString();
            }
            result.warnings.push_back(message);
            AddPart(shapeTool, colorTool, item,
                MakeBoxCentered(0.0, 0.0, 0.0, 8.0, 8.0, 8.0), result.warnings);
        }
        catch (...) {
            result.warnings.push_back("Failed to build BOM item " + item.itemNo
                + " " + item.description + ": unknown exception");
            AddPart(shapeTool, colorTool, item,
                MakeBoxCentered(0.0, 0.0, 0.0, 8.0, 8.0, 8.0), result.warnings);
        }
    }

    return result;
}

bool ValveAssemblyBuilder::WriteStep(const Handle(TDocStd_Document)& document,
    const std::string& filePath,
    std::string* errorMessage)
{
    if (document.IsNull()) {
        if (errorMessage) *errorMessage = "OCC document is null.";
        return false;
    }

    Interface_Static::SetCVal("write.step.schema", "AP214");
    STEPCAFControl_Writer writer;
    writer.SetColorMode(true);
    writer.SetNameMode(true);
    writer.SetLayerMode(true);

    if (!writer.Transfer(document, STEPControl_AsIs)) {
        if (errorMessage) *errorMessage = "STEPCAFControl_Writer::Transfer failed.";
        return false;
    }

    const IFSelect_ReturnStatus status = writer.Write(filePath.c_str());
    if (status != IFSelect_RetDone) {
        if (errorMessage) {
            std::ostringstream out;
            out << "STEP write failed with status " << static_cast<int>(status) << ".";
            *errorMessage = out.str();
        }
        return false;
    }

    return true;
}

bool ValveAssemblyBuilder::WriteGlb(const Handle(TDocStd_Document)& document,
    const std::string& filePath,
    std::string* errorMessage)
{
    if (document.IsNull()) {
        if (errorMessage) *errorMessage = "OCC document is null.";
        return false;
    }

    constexpr double linearDeflection = 0.2;
    constexpr double angularDeflection = 0.5;
    if (!MeshDocumentShapes(document, linearDeflection, angularDeflection, errorMessage)) {
        return false;
    }

    try {
        RWGltf_CafWriter writer(TCollection_AsciiString(filePath.c_str()), Standard_True);
        TColStd_IndexedDataMapOfStringString fileInfo;
        fileInfo.Add("Generator", "CogniCAE");
        fileInfo.Add("Format", "glTF 2.0 binary");

        if (!writer.Perform(document, fileInfo, Message_ProgressRange())) {
            if (errorMessage) *errorMessage = "RWGltf_CafWriter::Perform failed.";
            return false;
        }
    }
    catch (const Standard_Failure& ex) {
        if (errorMessage) {
            std::ostringstream out;
            out << "GLB write failed";
            if (ex.GetMessageString()) {
                out << ": " << ex.GetMessageString();
            }
            out << ".";
            *errorMessage = out.str();
        }
        return false;
    }

    return true;
}

} // namespace valve
