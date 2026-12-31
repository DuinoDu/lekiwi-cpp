#pragma once
#include <string>

#include "lekiwi/types.hpp"

namespace lekiwi {

// Same JSON schema as Python bridge: {"zero_urdf_raw": {motor_name: value, ...}}
bool loadZeroCalib(const std::string& path, QArr& out);
bool saveZeroCalib(const std::string& path, const QArr& zero);

}  // namespace lekiwi
