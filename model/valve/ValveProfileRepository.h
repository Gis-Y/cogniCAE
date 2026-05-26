#pragma once

#include "model/valve/ValveSpec.h"
#include "jsoncpp/json/json.h"

#include <string>
#include <vector>

namespace valve {

class ValveProfileRepository {
public:
    static std::vector<std::string> AvailableProfileIds();
    static ValveSpec DefaultProfile();
    static Json::Value DefaultProfileJson();
};

} // namespace valve
