#include "lekiwi/calibration.hpp"

#include <cstdio>
#include <fstream>
#include <nlohmann/json.hpp>

namespace lekiwi {

using json = nlohmann::json;

bool loadZeroCalib(const std::string& path, QArr& out) {
  std::ifstream in(path);
  if (!in.is_open()) return false;
  try {
    json j = json::parse(in);
    if (!j.contains("zero_urdf_raw") || !j["zero_urdf_raw"].is_object()) return false;
    const auto& z = j["zero_urdf_raw"];
    QArr tmp{};
    for (int i = 0; i < kIkCount; ++i) {
      const auto& k = kIkMotorNames[i];
      if (!z.contains(k) || !z[k].is_number()) return false;
      double v = z[k].get<double>();
      if (v < 0.0 || v > 4095.0) return false;
      tmp[i] = v;
    }
    out = tmp;
    return true;
  } catch (...) {
    return false;
  }
}

bool saveZeroCalib(const std::string& path, const QArr& zero) {
  json z = json::object();
  for (int i = 0; i < kIkCount; ++i) z[kIkMotorNames[i]] = zero[i];
  json root = json::object();
  root["zero_urdf_raw"] = z;

  std::string tmp_path = path + ".tmp";
  {
    std::ofstream out(tmp_path, std::ios::trunc);
    if (!out.is_open()) return false;
    out << root.dump(2) << '\n';
  }
  return std::rename(tmp_path.c_str(), path.c_str()) == 0;
}

}  // namespace lekiwi
