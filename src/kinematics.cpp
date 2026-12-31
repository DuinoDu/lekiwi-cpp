#include "lekiwi/kinematics.hpp"

#include <algorithm>
#include <cmath>

#include "kinematics_table.hpp"

namespace lekiwi {

namespace {

using M4 = std::array<double, 16>;

M4 mul(const M4& a, const M4& b) {
  M4 c{};
  for (int r = 0; r < 4; ++r) {
    for (int col = 0; col < 4; ++col) {
      double s = 0.0;
      for (int k = 0; k < 4; ++k) s += a[r * 4 + k] * b[k * 4 + col];
      c[r * 4 + col] = s;
    }
  }
  return c;
}

M4 fromRaw(const double* p) {
  M4 m{};
  std::copy(p, p + 16, m.begin());
  return m;
}

M4 axisRot(const std::array<double, 3>& ax, double theta) {
  double x = ax[0], y = ax[1], z = ax[2];
  double c = std::cos(theta), s = std::sin(theta), k = 1.0 - c;
  M4 m = {c + x * x * k, x * y * k - z * s, x * z * k + y * s, 0,
          y * x * k + z * s, c + y * y * k, y * z * k - x * s, 0,
          z * x * k - y * s, z * y * k + x * s, c + z * z * k, 0,
          0, 0, 0, 1};
  return m;
}

std::array<double, 3> mulRotVec(const M4& m, const std::array<double, 3>& v) {
  return {m[0] * v[0] + m[1] * v[1] + m[2] * v[2],
          m[4] * v[0] + m[5] * v[1] + m[6] * v[2],
          m[8] * v[0] + m[9] * v[1] + m[10] * v[2]};
}

Vec3 cross3(const Vec3& a, const Vec3& b) {
  return {a[1] * b[2] - a[2] * b[1],
          a[2] * b[0] - a[0] * b[2],
          a[0] * b[1] - a[1] * b[0]};
}

double dot3(const Vec3& a, const Vec3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

std::array<double, 9> mul3x3(const std::array<double, 9>& a, const std::array<double, 9>& b) {
  std::array<double, 9> c{};
  for (int r = 0; r < 3; ++r)
    for (int col = 0; col < 3; ++col)
      for (int k = 0; k < 3; ++k) c[r * 3 + col] += a[r * 3 + k] * b[k * 3 + col];
  return c;
}

std::array<double, 9> transpose3x3(const std::array<double, 9>& a) {
  std::array<double, 9> t{};
  for (int r = 0; r < 3; ++r)
    for (int col = 0; col < 3; ++col) t[col * 3 + r] = a[r * 3 + col];
  return t;
}

Vec3 rotLog(const std::array<double, 9>& rot) {
  double tr = rot[0] + rot[4] + rot[8];
  double ct = std::max(-1.0, std::min(1.0, (tr - 1.0) * 0.5));
  double theta = std::acos(ct);
  if (theta < 1e-7) {
    return {0.5 * (rot[7] - rot[5]), 0.5 * (rot[2] - rot[6]), 0.5 * (rot[3] - rot[1])};
  }
  if (theta > 3.141592653589793 - 1e-4) {
    double d0 = std::max(0.0, (rot[0] + 1.0) * 0.5);
    double d1 = std::max(0.0, (rot[4] + 1.0) * 0.5);
    double d2 = std::max(0.0, (rot[8] + 1.0) * 0.5);
    int i = 0;
    if (d1 > d0) i = 1;
    if ((i == 1 && d2 > d1) || (i == 0 && d2 > d0)) i = 2;
    Vec3 axis{0, 0, 0};
    axis[i] = std::sqrt(i == 0 ? d0 : (i == 1 ? d1 : d2));
    for (int j = 0; j < 3; ++j) {
      if (j != i) axis[j] = rot[i * 3 + j] / (2.0 * axis[i] + 1e-12);
    }
    double n = std::sqrt(dot3(axis, axis));
    if (n > 1e-9) return {axis[0] * theta / n, axis[1] * theta / n, axis[2] * theta / n};
    return axis;
  }
  double s = 2.0 * std::sin(theta);
  double k = theta / s;
  return {(rot[7] - rot[5]) * k, (rot[2] - rot[6]) * k, (rot[3] - rot[1]) * k};
}

bool solve5x5(double A[5][5], double b[5], double x[5]) {
  double M[5][6];
  for (int r = 0; r < 5; ++r) {
    for (int c = 0; c < 5; ++c) M[r][c] = A[r][c];
    M[r][5] = b[r];
  }
  for (int col = 0; col < 5; ++col) {
    int piv = col;
    for (int r = col + 1; r < 5; ++r)
      if (std::abs(M[r][col]) > std::abs(M[piv][col])) piv = r;
    if (std::abs(M[piv][col]) < 1e-14) return false;
    if (piv != col) {
      for (int c = col; c < 6; ++c) std::swap(M[piv][c], M[col][c]);
    }
    double div = M[col][col];
    for (int c = col; c < 6; ++c) M[col][c] /= div;
    for (int r = 0; r < 5; ++r) {
      if (r == col) continue;
      double f = M[r][col];
      for (int c = col; c < 6; ++c) M[r][c] -= f * M[col][c];
    }
  }
  for (int r = 0; r < 5; ++r) x[r] = M[r][5];
  return true;
}

double clampd(double v, double lo, double hi) { return std::max(lo, std::min(hi, v)); }

}  // namespace

ArmKinematics::ArmKinematics() { zero_raw_.fill(2048.0); }

QArr ArmKinematics::estimateZeroRaw(const std::array<int, 5>& min_lim, const std::array<int, 5>& max_lim) {
  QArr z{};
  for (int i = 0; i < 5; ++i) {
    int span = max_lim[i] - min_lim[i];
    z[i] = (span > 3600) ? 2048.0 : (static_cast<double>(min_lim[i] + max_lim[i]) * 0.5);
  }
  return z;
}

QArr ArmKinematics::rawToQ(const std::array<double, 5>& raw) const {
  QArr q{};
  for (int i = 0; i < 5; ++i) {
    q[i] = clampd((raw[i] - zero_raw_[i]) * (kTwoPi / kResolution), kChainSpecs[i].q_min, kChainSpecs[i].q_max);
  }
  return q;
}

std::array<double, 5> ArmKinematics::qToRaw(const QArr& q) const {
  std::array<double, 5> out{};
  for (int i = 0; i < 5; ++i) {
    double qq = clampd(q[i], kChainSpecs[i].q_min, kChainSpecs[i].q_max);
    out[i] = zero_raw_[i] + qq * (kResolution / kTwoPi);
  }
  return out;
}

std::array<double, 16> ArmKinematics::forward(const QArr& q) const {
  M4 t{};
  t[0] = t[5] = t[10] = t[15] = 1.0;
  for (int i = 0; i < 5; ++i) {
    t = mul(t, fromRaw(kChainSpecs[i].T));
    t = mul(t, axisRot({kChainSpecs[i].axis[0], kChainSpecs[i].axis[1], kChainSpecs[i].axis[2]}, q[i]));
  }
  return mul(t, fromRaw(kTipT));
}

std::array<Vec3, 5> ArmKinematics::skeleton(const QArr& q) const {
  M4 t{};
  t[0] = t[5] = t[10] = t[15] = 1.0;
  Vec3 sh{}, el{}, wr{}, tip{};
  for (int i = 0; i < 5; ++i) {
    t = mul(t, fromRaw(kChainSpecs[i].T));
    t = mul(t, axisRot({kChainSpecs[i].axis[0], kChainSpecs[i].axis[1], kChainSpecs[i].axis[2]}, q[i]));
    if (i == 0) sh = {t[3], t[7], t[11]};
    if (i == 2) el = {t[3], t[7], t[11]};
    if (i == 3) wr = {t[3], t[7], t[11]};
  }
  M4 tee = mul(t, fromRaw(kTipT));
  tip = {tee[3], tee[7], tee[11]};
  Vec3 bottom = {sh[0], sh[1], 0.0};
  return {bottom, sh, el, wr, tip};
}

Vec3 ArmKinematics::forwardPos(const QArr& q) const {
  M4 t = forward(q);
  return {t[3], t[7], t[11]};
}

std::array<double, 5> ArmKinematics::qMin() const {
  return {kChainSpecs[0].q_min, kChainSpecs[1].q_min, kChainSpecs[2].q_min, kChainSpecs[3].q_min, kChainSpecs[4].q_min};
}

std::array<double, 5> ArmKinematics::qMax() const {
  return {kChainSpecs[0].q_max, kChainSpecs[1].q_max, kChainSpecs[2].q_max, kChainSpecs[3].q_max, kChainSpecs[4].q_max};
}

IkResult ArmKinematics::ik(const Vec3& target_pos, const QArr& q_seed, const std::array<double, 9>& rot_ref,
                           bool use_rot_ref, double pos_weight, double rot_weight,
                           double damping, int max_iters, double tol_m) const {
  QArr q{};
  for (int i = 0; i < 5; ++i) q[i] = clampd(q_seed[i], kChainSpecs[i].q_min, kChainSpecs[i].q_max);

  for (int it = 0; it < max_iters; ++it) {
    M4 t{};
    t[0] = t[5] = t[10] = t[15] = 1.0;
    std::array<Vec3, 5> origins{}, axes_w{};
    for (int i = 0; i < 5; ++i) {
      M4 to = mul(t, fromRaw(kChainSpecs[i].T));
      origins[i] = {to[3], to[7], to[11]};
      axes_w[i] = mulRotVec(to, {kChainSpecs[i].axis[0], kChainSpecs[i].axis[1], kChainSpecs[i].axis[2]});
      M4 tr = axisRot({kChainSpecs[i].axis[0], kChainSpecs[i].axis[1], kChainSpecs[i].axis[2]}, q[i]);
      t = mul(to, tr);
    }
    M4 tee = mul(t, fromRaw(kTipT));
    Vec3 p_ee{tee[3], tee[7], tee[11]};
    std::array<double, 9> r_ee = {tee[0], tee[1], tee[2], tee[4], tee[5], tee[6], tee[8], tee[9], tee[10]};

    double j_pos[3][5], j_rot[3][5];
    for (int i = 0; i < 5; ++i) {
      Vec3 rel{p_ee[0] - origins[i][0], p_ee[1] - origins[i][1], p_ee[2] - origins[i][2]};
      Vec3 c = cross3(axes_w[i], rel);
      for (int r = 0; r < 3; ++r) {
        j_pos[r][i] = c[r];
        j_rot[r][i] = axes_w[i][r];
      }
    }

    Vec3 err_p{target_pos[0] - p_ee[0], target_pos[1] - p_ee[1], target_pos[2] - p_ee[2]};
    double pos_err = std::sqrt(dot3(err_p, err_p));
    if (pos_err <= tol_m) {
      if (!use_rot_ref) return {q, pos_err, true};
      std::array<double, 9> r_err_m = mul3x3(rot_ref, transpose3x3(r_ee));
      Vec3 er = rotLog(r_err_m);
      if (std::sqrt(dot3(er, er)) < 0.35) return {q, pos_err, true};
    }

    double A[5][5]{};
    double b[5]{};
    if (use_rot_ref) {
      std::array<double, 9> r_err_m = mul3x3(rot_ref, transpose3x3(r_ee));
      Vec3 err_r = rotLog(r_err_m);
      for (int a = 0; a < 5; ++a) {
        for (int c = 0; c < 5; ++c) {
          double s = 0.0;
          for (int r = 0; r < 3; ++r) {
            s += (j_pos[r][a] * pos_weight) * (j_pos[r][c] * pos_weight);
            s += (j_rot[r][a] * rot_weight) * (j_rot[r][c] * rot_weight);
          }
          A[a][c] = s;
        }
        double sb = 0.0;
        for (int r = 0; r < 3; ++r) {
          sb += (j_pos[r][a] * pos_weight) * (err_p[r] * pos_weight);
          sb += (j_rot[r][a] * rot_weight) * (err_r[r] * rot_weight);
        }
        b[a] = sb;
      }
    } else {
      for (int a = 0; a < 5; ++a) {
        for (int c = 0; c < 5; ++c) {
          double s = 0.0;
          for (int r = 0; r < 3; ++r) s += (j_pos[r][a] * pos_weight) * (j_pos[r][c] * pos_weight);
          A[a][c] = s;
        }
        double sb = 0.0;
        for (int r = 0; r < 3; ++r) sb += (j_pos[r][a] * pos_weight) * (err_p[r] * pos_weight);
        b[a] = sb;
      }
    }

    for (int i = 0; i < 5; ++i) A[i][i] += damping * damping;
    double dq[5]{};
    if (!solve5x5(A, b, dq)) continue;
    for (int i = 0; i < 5; ++i) {
      double d = clampd(dq[i], -0.18, 0.18);
      q[i] = clampd(q[i] + d, kChainSpecs[i].q_min, kChainSpecs[i].q_max);
    }
  }

  Vec3 pf = forwardPos(q);
  double dx = target_pos[0] - pf[0], dy = target_pos[1] - pf[1], dz = target_pos[2] - pf[2];
  double err = std::sqrt(dx * dx + dy * dy + dz * dz);
  return {q, err, err <= 0.015};
}

}  // namespace lekiwi
