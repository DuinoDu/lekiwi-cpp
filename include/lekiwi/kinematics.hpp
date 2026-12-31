#pragma once
#include <array>

#include "lekiwi/types.hpp"

namespace lekiwi {

struct IkResult {
  QArr q{};
  double pos_err = 0.0;
  bool ok = false;
};

// Pure C++ SO-101 forward kinematics and damped least-squares IK using official URDF table.
class ArmKinematics {
 public:
  ArmKinematics();

  void setZeroRaw(const QArr& z) { zero_raw_ = z; }
  const QArr& getZeroRaw() const { return zero_raw_; }

  static QArr estimateZeroRaw(const std::array<int, 5>& min_lim, const std::array<int, 5>& max_lim);
  QArr rawToQ(const std::array<double, 5>& raw) const;
  std::array<double, 5> qToRaw(const QArr& q) const;

  std::array<double, 16> forward(const QArr& q) const;  // row-major 4x4
  std::array<Vec3, 5> skeleton(const QArr& q) const;
  Vec3 forwardPos(const QArr& q) const;

  IkResult ik(const Vec3& target_pos, const QArr& q_seed, const std::array<double, 9>& rot_ref,
              bool use_rot_ref = true, double pos_weight = 1.0, double rot_weight = 0.025,
              double damping = 0.09, int max_iters = 10, double tol_m = 0.0015) const;

  std::array<double, 5> qMin() const;
  std::array<double, 5> qMax() const;

 private:
  QArr zero_raw_{};
};

}  // namespace lekiwi
