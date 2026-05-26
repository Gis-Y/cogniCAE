#include "model/ModelIO/ModelIO.h"

#include <Bnd_Box.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepGProp.hxx>
#include <BRepLProp_SLProps.hxx>
#include <GProp_GProps.hxx>
#include <TopAbs.hxx>

#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>

int main(int argc, char* argv[])
{
    if (argc < 3) {
        std::cerr << "Usage: StepJsonDump <input.step> <output.json> [faceId...]" << std::endl;
        return 1;
    }

    const std::string stepPath = argv[1];
    const std::string jsonPath = argv[2];

    ModelIO io;
    if (!io.Read(stepPath, GeomSTP)) {
        std::cerr << "Failed to read STEP: " << stepPath << std::endl;
        return 2;
    }

    io.Perform();
    const std::string json = io.GetJson();
    if (json.empty()) {
        std::cerr << "ModelIO returned empty JSON for: " << stepPath << std::endl;
        return 3;
    }

    std::ofstream out(jsonPath.c_str(), std::ios::out | std::ios::binary);
    if (!out.is_open()) {
        std::cerr << "Failed to open JSON output: " << jsonPath << std::endl;
        return 4;
    }

    out << json;

    const NCollection_IndexedDataMap<int, FaceProperty>& faces = io.GetFaceMapRef();
    for (int i = 3; i < argc; ++i) {
        const int id = std::atoi(argv[i]);
        if (!faces.Contains(id)) {
            std::cerr << "Face " << id << " not found." << std::endl;
            continue;
        }

        const TopoDS_Face& face = faces.FindFromKey(id).faceObj;
        Bnd_Box box;
        BRepBndLib::Add(face, box);

        double xmin = 0.0;
        double ymin = 0.0;
        double zmin = 0.0;
        double xmax = 0.0;
        double ymax = 0.0;
        double zmax = 0.0;
        box.Get(xmin, ymin, zmin, xmax, ymax, zmax);

        GProp_GProps surfaceProps;
        BRepGProp::SurfaceProperties(face, surfaceProps);
        const gp_Pnt center = surfaceProps.CentreOfMass();

        double nx = 0.0;
        double ny = 0.0;
        double nz = 1.0;
        BRepAdaptor_Surface adaptor(face);
        const double midU = (adaptor.FirstUParameter() + adaptor.LastUParameter()) * 0.5;
        const double midV = (adaptor.FirstVParameter() + adaptor.LastVParameter()) * 0.5;
        BRepLProp_SLProps normalProps(adaptor, midU, midV, 2, 1e-7);
        if (normalProps.IsNormalDefined()) {
            gp_Dir normal = normalProps.Normal();
            if (face.Orientation() == TopAbs_REVERSED) {
                normal.Reverse();
            }
            nx = normal.X();
            ny = normal.Y();
            nz = normal.Z();
        }

        std::cout << std::fixed << std::setprecision(4)
            << "Face " << id
            << " area=" << surfaceProps.Mass()
            << " center=(" << center.X() << ", " << center.Y() << ", " << center.Z() << ")"
            << " normal=(" << nx << ", " << ny << ", " << nz << ")"
            << " bbox=[(" << xmin << ", " << ymin << ", " << zmin << "), ("
            << xmax << ", " << ymax << ", " << zmax << ")]"
            << std::endl;
    }

    return 0;
}
