#include "model/valve/ValveValidator.h"

#include <algorithm>
#include <sstream>

namespace valve {

namespace {

bool Contains(const std::string& text, const std::string& needle)
{
    return text.find(needle) != std::string::npos;
}

bool HasBomItem(const ValveSpec& spec, const std::string& itemNo, const std::string& description)
{
    return std::any_of(spec.bom.begin(), spec.bom.end(),
        [&itemNo, &description](const ValveBomItem& item) {
            return item.itemNo == itemNo && item.description == description;
        });
}

void Add(ValveValidationResult& result,
    ValveValidationSeverity severity,
    const std::string& field,
    const std::string& message)
{
    result.messages.push_back({ severity, field, message });
}

const char* SeverityText(ValveValidationSeverity severity)
{
    switch (severity) {
    case ValveValidationSeverity::Info: return "INFO";
    case ValveValidationSeverity::Warning: return "WARN";
    case ValveValidationSeverity::Error: return "ERROR";
    }
    return "INFO";
}

} // namespace

bool ValveValidationResult::HasErrors() const
{
    return std::any_of(messages.begin(), messages.end(),
        [](const ValveValidationMessage& msg) {
            return msg.severity == ValveValidationSeverity::Error;
        });
}

std::string ValveValidationResult::Summary() const
{
    std::ostringstream out;
    if (messages.empty()) {
        out << "No validation messages.";
        return out.str();
    }

    for (const auto& msg : messages) {
        out << "[" << SeverityText(msg.severity) << "] ";
        if (!msg.field.empty()) {
            out << msg.field << ": ";
        }
        out << msg.message << "\n";
    }
    return out.str();
}

ValveValidationResult ValveValidator::Validate(const ValveSpec& spec)
{
    ValveValidationResult result;
    const bool valveCoverProfile = spec.profileId == "valve_cover_od90_demo"
        || HasBomItem(spec, "1", "Valve Cover");

    if (valveCoverProfile) {
        if (spec.title.empty()) {
            Add(result, ValveValidationSeverity::Error, "title", "Valve cover title is required.");
        }
        if (spec.bom.size() != 1 || !HasBomItem(spec, "1", "Valve Cover")) {
            Add(result, ValveValidationSeverity::Error, "bom",
                "Valve cover demo expects exactly one BOM row: 1 Valve Cover.");
        }
        for (const auto& dim : spec.dimensions) {
            if (dim.value <= 0.0) {
                Add(result, ValveValidationSeverity::Error, dim.key,
                    "Dimension must be greater than zero.");
            }
            if (dim.requiresConfirmation) {
                Add(result, ValveValidationSeverity::Warning, dim.key,
                    "Dimension is read from the raster drawing and should be confirmed before production use.");
            }
        }
        if (result.messages.empty()) {
            Add(result, ValveValidationSeverity::Info, "",
                "Valve cover profile is valid for single-part demo generation.");
        }
        return result;
    }

    if (spec.profileId != "api6a_trunnion_ball_valve_1_13_16_10000psi") {
        Add(result, ValveValidationSeverity::Error, "profileId",
            "Only the API 6A 1-13/16-10000PSI profile is supported in this version.");
    }
    if (spec.title.empty()) {
        Add(result, ValveValidationSeverity::Error, "title", "Valve title is required.");
    }
    if (!Contains(spec.standardSystem, "API")) {
        Add(result, ValveValidationSeverity::Error, "standardSystem",
            "This profile must use the API/ASME/ASTM standard system.");
    }
    if (!Contains(spec.apiSpec, "API 6A")) {
        Add(result, ValveValidationSeverity::Error, "apiSpec",
            "API 6A must be present for this high-pressure valve profile.");
    }
    if (!Contains(spec.apiSpec, "PSL3")) {
        Add(result, ValveValidationSeverity::Error, "apiSpec",
            "The drawing requires PSL3.");
    }
    if (!Contains(spec.apiSpec, "PR2")) {
        Add(result, ValveValidationSeverity::Error, "apiSpec",
            "The drawing requires PR2.");
    }
    if (spec.pressureRating != "10000PSI") {
        Add(result, ValveValidationSeverity::Error, "pressureRating",
            "The first version is locked to 10000PSI.");
    }
    if (!Contains(spec.endConnection, "6BX") || !Contains(spec.endConnection, "RTJ")) {
        Add(result, ValveValidationSeverity::Error, "endConnection",
            "End connection must be API 6A Type 6BX RTJ.");
    }
    if (!Contains(spec.fireSafeStandard, "API 6FA")) {
        Add(result, ValveValidationSeverity::Error, "fireSafeStandard",
            "Fire-safe design must reference API 6FA.");
    }
    if (!Contains(spec.designTemperature, "-50") || !Contains(spec.designTemperature, "150")) {
        Add(result, ValveValidationSeverity::Warning, "designTemperature",
            "Expected design temperature range is -50 deg C to +150 deg C.");
    }

    const bool demoBom = spec.bom.size() == 2
        && HasBomItem(spec, "1", "Body")
        && HasBomItem(spec, "2", "Bonnet");
    const bool referenceBom = spec.bom.size() == 42;
    if (!demoBom && !referenceBom) {
        Add(result, ValveValidationSeverity::Error, "bom",
            "Expected either demo BOM rows 1 Body and 2 Bonnet, or the full 42-row reference BOM.");
    }

    for (const auto& bom : spec.bom) {
        if (bom.itemNo.empty() || bom.description.empty() || bom.material.empty()) {
            Add(result, ValveValidationSeverity::Error, "bom",
                "Every BOM row must have item number, description, and material.");
        }
    }

    for (const auto& dim : spec.dimensions) {
        if (dim.value <= 0.0) {
            Add(result, ValveValidationSeverity::Error, dim.key,
                "Dimension must be greater than zero.");
        }
        if (dim.requiresConfirmation) {
            Add(result, ValveValidationSeverity::Warning, dim.key,
                "Dimension is derived from a raster drawing and should be confirmed before production use.");
        }
    }

    if (result.messages.empty()) {
        Add(result, ValveValidationSeverity::Info, "",
            "Profile is valid for first-version generation.");
    }

    return result;
}

} // namespace valve
