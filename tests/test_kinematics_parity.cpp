#include <cmath>
#include <fstream>
#include <iostream>
#include <vector>

#include <nlohmann/json.hpp>

#include "lekiwi/kinematics.hpp"

using json = nlohmann::json;

static double norm3(const std::array<double, 3>& a, const std::array<double, 3>& b) {
  double dx = a[0] - b[0], dy = a[1] - b[1], dz = a[2] - b[2];
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

int main() {
  std::ifstream in(GOLDEN_JSON_PATH);
  if (!in.is_open()) {
    std::cerr << "Cannot open golden file: " << GOLDEN_JSON_PATH << std::endl;
    return 1;
  }
  json data = json::parse(in);

  lekiwi::ArmKinematics kin;
  lekiwi::QArr z{};
  for (int i = 0; i < 5; ++i) z[i] = data["zeroRaw"][i].get<double>();
  kin.setZeroRaw(z);

  double max_q_err = 0.0, max_t_err = 0.0;
  int fk_count = 0;
  for (const auto& c : data["fkCases"]) {
    std::array<double, 5> raw{};
    lekiwi::QArr q_exp{};
    for (int i = 0; i < 5; ++i) {
      raw[i] = c["raw"][i].get<double>();
      q_exp[i] = c["q"][i].get<double>();
    }
    lekiwi::QArr q_got = kin.rawToQ(raw);
    for (int i = 0; i < 5; ++i) max_q_err = std::max(max_q_err, std::abs(q_got[i] - q_exp[i]));

    auto T_got = kin.forward(q_exp);
    for (int i = 0; i < 16; ++i) {
      max_t_err = std::max(max_t_err, std::abs(T_got[i] - c["T"][i].get<double>()));
    }
    ++fk_count;
  }
  std::cout << "FK cases=" << fk_count << " max q err=" << max_q_err << " max T err=" << max_t_err << std::endl;
  if (max_q_err > 1e-9 || max_t_err > 1e-9) {
    std::cerr << "FK parity FAILED" << std::endl;
    return 1;
  }

  int ik_count = 0, c_ok = 0, py_ok = 0;
  double max_pos_err_cpp = 0.0, max_diff_vs_py_target = 0.0, max_q_diff = 0.0;
  for (const auto& c : data["ikCases"]) {
    lekiwi::QArr seed{};
    for (int i = 0; i < 5; ++i) seed[i] = c["qSeed"][i].get<double>();
    lekiwi::Vec3 target{c["target"][0].get<double>(), c["target"][1].get<double>(), c["target"][2].get<double>()};
    std::array<double, 9> rot{};
    for (int i = 0; i < 9; ++i) rot[i] = c["rotRef"][i].get<double>();
    lekiwi::QArr q_out_py{};
    for (int i = 0; i < 5; ++i) q_out_py[i] = c["qOut"][i].get<double>();
    lekiwi::Vec3 fk_py{c["fkTargetOut"][0].get<double>(), c["fkTargetOut"][1].get<double>(), c["fkTargetOut"][2].get<double>()};

    auto res = kin.ik(target, seed, rot, true, 1.0, 0.025, 0.09, 10, 0.0015);
    auto fk_cpp = kin.forwardPos(res.q);
    double err_to_target = norm3(fk_cpp, target);
    double err_py_to_target = norm3(fk_py, target);
    max_pos_err_cpp = std::max(max_pos_err_cpp, err_to_target);
    max_diff_vs_py_target = std::max(max_diff_vs_py_target, norm3(fk_cpp, fk_py));
    for (int i = 0; i < 5; ++i) max_q_diff = std::max(max_q_diff, std::abs(res.q[i] - q_out_py[i]));
    if (res.ok) ++c_ok;
    if (err_py_to_target <= 0.015) ++py_ok;
    ++ik_count;
  }

  std::cout << "IK cases=" << ik_count << " ok(C++/py)=" << c_ok << "/" << py_ok
            << " max_err_to_target=" << max_pos_err_cpp
            << " max_fk_diff_vs_py=" << max_diff_vs_py_target
            << " max_q_diff_rad=" << max_q_diff << std::endl;

  if (std::abs(c_ok - py_ok) > 1 || max_diff_vs_py_target > 1e-6) {
    std::cerr << "IK parity FAILED" << std::endl;
    return 1;
  }

  std::cout << "[PASS] test_kinematics_parity" << std::endl;
  return 0;
}
