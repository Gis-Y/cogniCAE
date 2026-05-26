#include "model/valve/ValveProfileRepository.h"

namespace valve {

std::vector<std::string> ValveProfileRepository::AvailableProfileIds()
{
    return { "valve_cover_od90_demo" };
}

ValveSpec ValveProfileRepository::DefaultProfile()
{
    ValveSpec spec;
    spec.profileId = "api6a_trunnion_ball_valve_1_13_16_10000psi";
    spec.title = "Trunnion Mounted Ball Valve";
    spec.model = "1-13/16-10000PSI";
    spec.standardSystem = "API/ASME/ASTM";
    spec.apiSpec = "API 6A PSL3 PR2";
    spec.pressureRating = "10000PSI";
    spec.productSpecificationLevel = "PSL3";
    spec.performanceRequirement = "PR2";
    spec.materialClass = "EE 60K";
    spec.temperatureClass = "-50 deg C to +150 deg C";
    spec.endConnection = "API 6A Type 6BX RTJ";
    spec.fireSafeStandard = "API 6FA";
    spec.designTemperature = "-50 deg C to +150 deg C";
    spec.drawingNo = "0140130010A-1000-PH00-GT130";
    spec.scale = "1:5";
    spec.revision = "0";
    spec.revisionDate = "28/01/2026";
    spec.preparedBy = "QXZ";
    spec.checkedBy = "NHP";

    spec.dimensions = {
        { "face_to_face", "Face to face", 464.0, "mm", false },
        { "nominal_bore", "Nominal bore", 46.04, "mm", true },
        { "body_od", "Body outside diameter", 187.0, "mm", true },
        { "body_length", "Body envelope length", 464.0, "mm", false },
        { "body_width", "Body envelope width", 145.0, "mm", true },
        { "body_height", "Body envelope height", 170.0, "mm", true },
        { "end_flange_od", "API 6BX end flange OD", 187.0, "mm", true },
        { "end_flange_thickness", "End flange thickness", 42.0, "mm", true },
        { "bonnet_height", "Bonnet stack height", 220.0, "mm", true },
        { "actuator_flange_od", "Actuator flange OD", 120.0, "mm", true },
        { "seat_ring_od", "Seat ring OD", 82.0, "mm", true },
        { "ball_diameter", "Ball diameter", 92.0, "mm", true },
        { "stem_diameter", "Stem diameter", 42.0, "mm", false },
        { "bolt_circle_diameter", "End bolt circle", 151.0, "mm", true },
        { "support_leg_spacing", "Supporting leg spacing", 126.0, "mm", true }
    };

    spec.bom = {
        { "1", "Body", "AISI 4130 60K" },
        { "2", "Bonnet", "AISI 4130 60K" },
        { "3", "Body Cover", "ASTM A182 F51" },
        { "4", "Ball", "ASTM A182 F51" },
        { "5", "Stem", "ASTM A182 F51" },
        { "6", "Trunnion Plate", "ASTM A182 F51" },
        { "7-1", "Seat Ring", "ASTM A182 F51" },
        { "7-2", "Seat Insert", "PEEK" },
        { "8", "Actuator Flange", "ASTM A182 F51" },
        { "9", "Seat Spring", "INCONEL 718" },
        { "10", "Thrust Bearing", "SS316L+PTFE" },
        { "11", "Trunnion Bearing", "SS316L+PTFE" },
        { "12", "Body Seal", "HNBR" },
        { "13", "Body Seal Back-up Ring", "PTFE" },
        { "14", "Body Gasket", "SS316+GRAPHITE" },
        { "15", "Body Cover Seal", "HNBR" },
        { "16", "Body Cover Seal Back-up Ring", "PTFE" },
        { "17", "Body Cover Gasket", "SS316+GRAPHITE" },
        { "18", "Stem Seal", "HNBR" },
        { "19", "Stem Seal Back-up Ring", "PTFE" },
        { "20", "Stem Packing", "GRAPHITE" },
        { "21", "Stem Bearing", "SS316+PTFE" },
        { "22", "Thrust Washer", "SS316L+PTFE" },
        { "23", "Body Stud", "ASTM A193 L7M+PTFE" },
        { "24", "Body Nut", "ASTM A194 7M+PTFE" },
        { "25", "Body Cover Bolt", "ASTM A193 L7M+PTFE" },
        { "26", "Actuator Flange Bolt", "ASTM A193 L7M+PTFE" },
        { "27", "Seat Seal", "HNBR" },
        { "28", "Seat Seal Back-up Ring", "PTFE" },
        { "29", "Seat Fire Safe Seal", "GRAPHITE" },
        { "30", "Key", "AISI 1025" },
        { "31", "Dowel Pin", "AISI 1025" },
        { "32", "Drain", "ASTM A182 F51" },
        { "33", "Anti-Static Plunge", "SS316" },
        { "34", "Anti-Static Spring", "INCONEL 718" },
        { "35", "Gear Device", "DI(QT450-10)" },
        { "36", "Gear Screw", "ASTM A193 L7M+PTFE" },
        { "37", "Supporting Leg", "AISI 1025" },
        { "38", "Supporting Leg screw", "ASTM A193 L7M+PTFE" },
        { "39", "Lifting Lug", "CS/GB/T700 Q235" },
        { "40", "Name Plate", "SS316" },
        { "41", "Rivets", "SS316" }
    };

    spec.technicalNotes = {
        "ALL DIMENSIONS ARE IN MILLIMETRES UNLESS NOTED OTHERWISE",
        "DESIGN AND MANUFACTURE SHALL BE AS PER API 6A PSL3 PR2 Class EE 60K.",
        "FACE TO FACE DIMENSION SHALL BE AS PER API 6A",
        "END FLANGE DIMENSION SHALL BE AS PER API 6A Type 6BX RTJ",
        "PRESSURE-TEMPERATURE SHALL BE AS PER API 6A",
        "PRESSURE TEST SHALL BE AS PER API 6A",
        "FIRE-SAFE DESIGN SHALL BE AS PER API 6FA",
        "DESIGN TEMPERATURE: -50 deg C TO +150 deg C"
    };

    // Current demo scope: generate the valve cover single part from the
    // user-provided cover drawing. The larger valve literals above are kept
    // available for later assembly expansion.
    spec.profileId = "valve_cover_od90_demo";
    spec.title = "Valve Cover Demo";
    spec.model = "OD90 valve cover";
    spec.standardSystem = "Metric drawing demo";
    spec.apiSpec = "N/A";
    spec.pressureRating = "N/A";
    spec.productSpecificationLevel = "N/A";
    spec.performanceRequirement = "N/A";
    spec.materialClass = "Unspecified";
    spec.temperatureClass = "N/A";
    spec.endConnection = "N/A";
    spec.fireSafeStandard = "N/A";
    spec.designTemperature = "N/A";
    spec.drawingNo = "VALVE-COVER-OD90-DEMO";
    spec.scale = "1:1";
    spec.dimensions = {
        { "cover_outer_diameter", "Cover outer diameter", 90.0, "mm", false },
        { "cover_total_height", "Cover total height", 35.5, "mm", false },
        { "cover_flange_height", "Outer flange height", 23.0, "mm", false },
        { "cover_top_recess_depth", "Counterbore depth", 10.0, "mm", true },
        { "cover_center_boss_diameter", "Center boss diameter", 31.0, "mm", false },
        { "cover_center_bore_diameter", "Center bore diameter", 21.0, "mm", false },
        { "cover_center_bore_entry_depth", "Center bore entry depth", 3.0, "mm", false },
        { "cover_lower_groove_diameter", "Lower bore groove diameter", 26.2, "mm", false },
        { "cover_lower_groove_height", "Lower bore groove height", 4.5, "mm", false },
        { "cover_lower_bore_height", "Lower bore height", 18.0, "mm", false },
        { "cover_center_pad_diameter", "Top center pad diameter", 65.0, "mm", false },
        { "cover_boss_height", "Lower boss height", 18.0, "mm", false },
        { "cover_through_hole_diameter", "Through hole diameter", 12.0, "mm", false },
        { "cover_through_counterbore_diameter", "Through hole counterbore diameter", 18.0, "mm", true },
        { "cover_through_hole_count", "Through hole count", 4.0, "count", false },
        { "cover_tapped_hole_diameter", "Tapped hole nominal diameter", 10.0, "mm", false },
        { "cover_tapped_hole_depth", "Tapped hole depth", 15.0, "mm", false },
        { "cover_tapped_hole_count", "Tapped hole count", 2.0, "count", false },
        { "cover_bolt_circle_diameter", "Hole pitch circle diameter", 65.0, "mm", true }
    };
    spec.bom = {
        { "1", "Valve Cover", "Unspecified steel" }
    };
    spec.technicalNotes = {
        "ALL DIMENSIONS ARE IN MILLIMETRES UNLESS NOTED OTHERWISE.",
        "DEMO MODEL IS BASED ON THE PROVIDED VALVE COVER DRAWING.",
        "CENTER BORE STACK: D31 H10, D21 H3, D26.2 H4.5, D21 H18.",
        "THREADS ARE REPRESENTED BY TAP-DRILL HOLES IN THIS FIRST DEMO."
    };

    return spec;
}

Json::Value ValveProfileRepository::DefaultProfileJson()
{
    const ValveSpec spec = DefaultProfile();
    Json::Value root;
    root["profileId"] = spec.profileId;
    root["title"] = spec.title;
    root["model"] = spec.model;
    root["standardSystem"] = spec.standardSystem;
    root["apiSpec"] = spec.apiSpec;
    root["pressureRating"] = spec.pressureRating;
    root["endConnection"] = spec.endConnection;
    root["fireSafeStandard"] = spec.fireSafeStandard;
    root["designTemperature"] = spec.designTemperature;

    for (const auto& dim : spec.dimensions) {
        Json::Value item;
        item["key"] = dim.key;
        item["label"] = dim.label;
        item["value"] = dim.value;
        item["unit"] = dim.unit;
        item["requiresConfirmation"] = dim.requiresConfirmation;
        root["dimensions"].append(item);
    }

    for (const auto& bom : spec.bom) {
        Json::Value item;
        item["itemNo"] = bom.itemNo;
        item["description"] = bom.description;
        item["material"] = bom.material;
        root["bom"].append(item);
    }

    for (const auto& note : spec.technicalNotes) {
        root["technicalNotes"].append(note);
    }

    return root;
}

} // namespace valve
