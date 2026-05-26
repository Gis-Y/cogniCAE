#pragma once

#include <map>
#include <string>
#include <vector>

namespace valve {

struct ValveDimension {
    std::string key;
    std::string label;
    double value = 0.0;
    std::string unit = "mm";
    bool requiresConfirmation = false;
};

struct ValveBomItem {
    std::string itemNo;
    std::string description;
    std::string material;
};

struct ValveSpec {
    std::string profileId;
    std::string title;
    std::string model;
    std::string standardSystem;
    std::string apiSpec;
    std::string pressureRating;
    std::string productSpecificationLevel;
    std::string performanceRequirement;
    std::string materialClass;
    std::string temperatureClass;
    std::string endConnection;
    std::string fireSafeStandard;
    std::string designTemperature;
    std::string drawingNo;
    std::string scale;
    std::string revision;
    std::string revisionDate;
    std::string preparedBy;
    std::string checkedBy;

    std::vector<ValveDimension> dimensions;
    std::vector<ValveBomItem> bom;
    std::vector<std::string> technicalNotes;

    double DimensionValue(const std::string& key, double fallback = 0.0) const
    {
        for (const auto& dim : dimensions) {
            if (dim.key == key) {
                return dim.value;
            }
        }
        return fallback;
    }

    bool SetDimensionValue(const std::string& key, double value)
    {
        for (auto& dim : dimensions) {
            if (dim.key == key) {
                dim.value = value;
                return true;
            }
        }
        return false;
    }
};

} // namespace valve
